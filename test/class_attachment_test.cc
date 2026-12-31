#include "gtest/gtest.h"

#include <chrono>
#include <algorithm>
#include <filesystem>
#include <memory>
#include <optional>
#include <string_view>
#include <tuple>
#include <vector>

#include "utl/helpers/algorithm.h"

#include "osr/class_attachment.h"
#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/routing/profiles/car.h"
#include "osr/routing/reachability.h"
#include "osr/routing/route.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace osr {

struct attachment_fixture : testing::Test {
  void load(char const* name, std::string_view const osm) {
    dir_ = std::filesystem::temp_directory_path() / name;
    auto ec = std::error_code{};
    std::filesystem::remove_all(dir_, ec);
    std::filesystem::create_directories(dir_, ec);
    extract(false, osm::raw_reader{test::xml_to_pbf(osm)}, dir_, {});
    w_ = std::make_unique<ways>(dir_, cista::mmap::protection::READ);
    l_ = std::make_unique<lookup>(*w_, dir_, cista::mmap::protection::READ);
  }

  void TearDown() override {
    l_.reset();
    w_.reset();
    auto ec = std::error_code{};
    std::filesystem::remove_all(dir_, ec);
  }

  node_idx_t node(std::uint64_t const osm_id) const {
    return w_->get_node_idx(osm_node_idx_t{osm_id});
  }

  way_idx_t way(std::uint64_t const osm_id) const {
    return *w_->find_way(osm_way_idx_t{osm_id});
  }

  bool is_unreachable(class_attachment const* a, node_idx_t const n) const {
    return utl::none_of(w_->r_->node_ways_[n], [&](way_idx_t const x) {
      return (a->get_flags(*w_, route_end::kDestination, n, x) &
              class_attachment::kIsReachable) != 0U;
    });
  }

  bool is_dead_end(class_attachment const* a, node_idx_t const n) const {
    return utl::all_of(w_->r_->node_ways_[n], [&](way_idx_t const x) {
      return (a->get_flags(*w_, route_end::kOrigin, n, x) &
              class_attachment::kDeadEnd) != 0U;
    });
  }

  std::optional<path> car_route(
      location const& from,
      location const& to,
      double const max_match_distance,
      direction const dir = direction::kForward,
      routing_algorithm const algo = routing_algorithm::kDijkstra,
      std::chrono::seconds const max_duration = std::chrono::seconds{
          3600}) const {
    return route(car::parameters{}, *w_, *l_, search_profile::kCar, from, to,
                 max_duration, dir, max_match_distance, nullptr, nullptr,
                 nullptr, algo);
  }

  // Car candidates of an origin / destination, matched within 25 m.
  match_result car_match(location const& l, route_end const end) const {
    auto m = match_result{};
    l_->match<car>(car::parameters{}, l, end == route_end::kDestination,
                   direction::kForward, 25.0, nullptr, m);
    return m;
  }

  // Ways of the candidates of `m` that can connect to a candidate of the
  // other end (what route() keeps before searching).
  std::vector<way_idx_t> connected_ways(match_result const& m,
                                        route_end const end,
                                        match_result const& other) const {
    auto const c = connected_candidates<car>(
        *w_, nullptr, end, m[match_idx_t{0U}], other[match_idx_t{0U}]);
    return ways_of(c);
  }

  static std::vector<way_idx_t> ways_of(match_result const& m) {
    auto const v = m[match_idx_t{0U}];
    return {v.way_.begin(), v.way_.end()};
  }

  static bool has(std::vector<way_idx_t> const& ways, way_idx_t const x) {
    return std::ranges::find(ways, x) != ways.end();
  }

  std::filesystem::path dir_;
  std::unique_ptr<ways> w_;
  std::unique_ptr<lookup> l_;
};

// A two-way road 1 - 2 - 3 - 4 and, 33 m north of it:
// - a oneway bus loop 2 -> 10 -> 11 -> 3 whose entry (2 -> 10) is closed to
//   cars, like its pieces 10 -> 11 -> 3 should be (motis#1733 follow-up,
//   Bruegge station)
// - a service road 3 - 20 - 21 with a bollard at 20; 21 continues as footway
constexpr auto const kAttachmentOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.0000" lon="8.0000"/>
  <node id="2" lat="49.0000" lon="8.0010"/>
  <node id="3" lat="49.0000" lon="8.0020"/>
  <node id="4" lat="49.0000" lon="8.0030"/>
  <node id="10" lat="49.0003" lon="8.0012"/>
  <node id="11" lat="49.0003" lon="8.0018"/>
  <node id="20" lat="49.0001" lon="8.0024"><tag k="barrier" v="bollard"/></node>
  <node id="21" lat="49.0005" lon="8.0024"/>
  <node id="22" lat="49.0005" lon="8.0030"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/></way>
  <way id="2"><nd ref="2"/><nd ref="10"/><tag k="highway" v="service"/><tag k="oneway" v="yes"/><tag k="vehicle" v="no"/><tag k="psv" v="yes"/></way>
  <way id="3"><nd ref="10"/><nd ref="11"/><tag k="highway" v="service"/><tag k="oneway" v="yes"/><tag k="psv" v="yes"/></way>
  <way id="4"><nd ref="11"/><nd ref="3"/><tag k="highway" v="service"/><tag k="oneway" v="yes"/><tag k="psv" v="yes"/></way>
  <way id="5"><nd ref="3"/><nd ref="20"/><nd ref="21"/><tag k="highway" v="service"/></way>
  <way id="6"><nd ref="21"/><nd ref="22"/><tag k="highway" v="footway"/></way>
</osm>
)";

TEST_F(attachment_fixture, marks_nodes_off_the_main_network) {
  load("osr-class-attachment", kAttachmentOsm);

  auto const* car = w_->r_->get_class_attachment(component_class::kCar);
  ASSERT_NE(car, nullptr);

  // The road is the main network.
  for (auto const n : {2U, 3U}) {
    EXPECT_FALSE(is_unreachable(car, node(n)));
    EXPECT_FALSE(is_dead_end(car, node(n)));
  }
  // The bus loop can be left, but not entered.
  for (auto const n : {10U, 11U}) {
    EXPECT_TRUE(is_unreachable(car, node(n)));
    EXPECT_FALSE(is_dead_end(car, node(n)));
  }
  // Behind the bollard: neither.
  EXPECT_TRUE(is_unreachable(car, node(21U)));
  EXPECT_TRUE(is_dead_end(car, node(21U)));

  // Foot: walks along the oneways in both directions and past the bollard, so
  // everything is attached.
  auto const* foot = w_->r_->get_class_attachment(component_class::kFoot);
  ASSERT_NE(foot, nullptr);
  for (auto const n : {2U, 3U, 10U, 11U, 21U}) {
    EXPECT_FALSE(is_unreachable(foot, node(n)));
    EXPECT_FALSE(is_dead_end(foot, node(n)));
  }
}

constexpr auto const kOnRoad = location{49.0000, 8.0005, kNoLevel};
constexpr auto const kOnBusLoop = location{49.0003, 8.0015, kNoLevel};
constexpr auto const kBehindBollard = location{49.0004, 8.00241, kNoLevel};

// Destination on the bus loop, matched within 25 m: the only car candidate
// there is on the loop, which no car can enter. The match goes on to the road
// 33 m south, which is in the same car component, but attached to the main
// network, so the closer loop candidate does not drop it: the route is a short
// drive on the road plus the way to the stop (forward and backward search).
TEST_F(attachment_fixture, destination_on_a_way_cars_cannot_enter) {
  load("osr-class-attachment-enter", kAttachmentOsm);
  for (auto const dir : {direction::kForward, direction::kBackward}) {
    auto const p = dir == direction::kForward
                       ? car_route(kOnRoad, kOnBusLoop, 25.0, dir)
                       : car_route(kOnBusLoop, kOnRoad, 25.0, dir);
    ASSERT_TRUE(p.has_value());
    EXPECT_LT(p->dist_, 150.0);
  }

  // The same for one-to-many: both destinations (bus loop, behind the
  // bollard) are reached via their road candidates.
  auto const many =
      route(car::parameters{}, *w_, *l_, search_profile::kCar, kOnRoad,
            std::vector<location>{kOnBusLoop, kBehindBollard},
            std::chrono::seconds{3600}, direction::kForward, 25.0);
  ASSERT_EQ(many.size(), 2U);
  EXPECT_TRUE(many[0].has_value());
  EXPECT_TRUE(many[1].has_value());
}

// Destination behind the bollard (closest candidate on the service road between
// the bollard and node 21, 44 m north of the road), matched within 25 m: no car
// passes the bollard, the match goes on to the road and the route stays short.
TEST_F(attachment_fixture, destination_behind_a_bollard) {
  load("osr-class-attachment-bollard", kAttachmentOsm);
  auto const p = car_route(kOnRoad, kBehindBollard, 25.0);
  ASSERT_TRUE(p.has_value());
  EXPECT_LT(p->dist_, 200.0);
}

// Origin on the bus loop, matched within 25 m: leaving the loop works
// (attached as an origin), so the match stays on the loop and the route takes
// the loop exit 11 -> 3 (way 4).
TEST_F(attachment_fixture, origin_on_a_way_cars_can_leave) {
  load("osr-class-attachment-leave", kAttachmentOsm);
  auto const p = car_route(kOnBusLoop, kOnRoad, 25.0);
  ASSERT_TRUE(p.has_value());
  ASSERT_FALSE(p->segments_.empty());
  auto const loop_exit = way(4U);
  EXPECT_TRUE(utl::any_of(p->segments_, [&](path::segment const& s) {
    return s.way_ == loop_exit;
  }));
}

// Origin and destination both on the bus loop, matched within 25 m: the
// destination candidates on the loop are kept next to the road candidates, the
// route stays on the loop (short), and Dijkstra and the bidirectional search
// find the same route.
TEST_F(attachment_fixture, both_ends_off_the_main_network) {
  load("osr-class-attachment-both-ends", kAttachmentOsm);
  auto const further_on_the_loop = location{49.00015, 8.0019, kNoLevel};
  auto const p = car_route(kOnBusLoop, further_on_the_loop, 25.0);
  ASSERT_TRUE(p.has_value());
  EXPECT_LT(p->dist_, 80.0);

  auto const bidirectional =
      car_route(kOnBusLoop, further_on_the_loop, 25.0, direction::kForward,
                routing_algorithm::kAStarBi);
  ASSERT_TRUE(bidirectional.has_value());
  EXPECT_EQ(p->cost_, bidirectional->cost_);
  EXPECT_EQ(p->duration_, bidirectional->duration_);
}

// Before searching, route() drops candidates that cannot connect to any
// candidate of the other end (matched within 25 m, so both ends off the road
// also get a road candidate):
// - destination on the bus loop: everything an origin on the road reaches is
//   reachable from the main network, the loop is not, so the loop candidate
//   is dropped and the road candidate stays
// - origin behind the bollard: it cannot get to the main network, the road
//   destination is entered from it, so the candidate behind the bollard is
//   dropped and the road candidate stays
// - origin on the bus loop: leaving the loop works, its candidate stays
TEST_F(attachment_fixture, drops_candidates_the_other_end_cannot_reach) {
  load("osr-class-attachment-pruning", kAttachmentOsm);
  auto const road = way(1U);
  auto const loop = way(3U);
  auto const behind_bollard = way(5U);

  auto const from_road = car_match(kOnRoad, route_end::kOrigin);
  auto const to_loop = car_match(kOnBusLoop, route_end::kDestination);
  ASSERT_TRUE(has(ways_of(to_loop), loop));
  auto const to_loop_connected =
      connected_ways(to_loop, route_end::kDestination, from_road);
  EXPECT_FALSE(has(to_loop_connected, loop));
  EXPECT_TRUE(has(to_loop_connected, road));
  EXPECT_EQ(ways_of(from_road),
            connected_ways(from_road, route_end::kOrigin, to_loop));

  auto const from_bollard = car_match(kBehindBollard, route_end::kOrigin);
  auto const to_road = car_match(kOnRoad, route_end::kDestination);
  ASSERT_TRUE(has(ways_of(from_bollard), behind_bollard));
  auto const from_bollard_connected =
      connected_ways(from_bollard, route_end::kOrigin, to_road);
  EXPECT_FALSE(has(from_bollard_connected, behind_bollard));
  EXPECT_TRUE(has(from_bollard_connected, road));

  auto const from_loop = car_match(kOnBusLoop, route_end::kOrigin);
  ASSERT_TRUE(has(ways_of(from_loop), loop));
  EXPECT_TRUE(
      has(connected_ways(from_loop, route_end::kOrigin, to_road), loop));
}

// Origin and destination on the loop exit 11 -> 3 (way 4), the origin first:
// the origin gets to the main network at 3, the destination is entered from
// the loop at 11, which the main network does not reach. Between different
// ways that rules the pair out, but on the same way the origin drives along
// it to the destination without passing a node: the destination candidate on
// way 4 stays.
TEST_F(attachment_fixture, keeps_candidates_on_the_same_way) {
  load("osr-class-attachment-same-way", kAttachmentOsm);
  auto const loop_exit = way(4U);
  auto const from =
      car_match(location{49.000225, 8.00185, kNoLevel}, route_end::kOrigin);
  auto const to = car_match(location{49.000075, 8.00195, kNoLevel},
                            route_end::kDestination);
  ASSERT_TRUE(has(ways_of(from), loop_exit));
  ASSERT_TRUE(has(ways_of(to), loop_exit));
  EXPECT_TRUE(
      has(connected_ways(to, route_end::kDestination, from), loop_exit));
}

// A two-way road 1 - 2 - ... - 8 and, 33 m north of it, a two-way side street
// 2 - 10 - 11 - 3. Turn restrictions at 2 and 3 keep cars from entering the
// side street; leaving it is allowed (motis#1733 follow-up, Schwerin
// Marienplatz, Muenchen Bahnhofplatz).
constexpr auto const kTurnRestrictionOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.0000" lon="8.0000"/>
  <node id="2" lat="49.0000" lon="8.0010"/>
  <node id="3" lat="49.0000" lon="8.0020"/>
  <node id="4" lat="49.0000" lon="8.0030"/>
  <node id="5" lat="49.0000" lon="8.0040"/>
  <node id="6" lat="49.0000" lon="8.0050"/>
  <node id="7" lat="49.0000" lon="8.0060"/>
  <node id="8" lat="49.0000" lon="8.0070"/>
  <node id="10" lat="49.0003" lon="8.0012"/>
  <node id="11" lat="49.0003" lon="8.0018"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/></way>
  <way id="4"><nd ref="4"/><nd ref="5"/><tag k="highway" v="residential"/></way>
  <way id="5"><nd ref="5"/><nd ref="6"/><tag k="highway" v="residential"/></way>
  <way id="6"><nd ref="6"/><nd ref="7"/><tag k="highway" v="residential"/></way>
  <way id="7"><nd ref="7"/><nd ref="8"/><tag k="highway" v="residential"/></way>
  <way id="20"><nd ref="2"/><nd ref="10"/><tag k="highway" v="residential"/></way>
  <way id="21"><nd ref="10"/><nd ref="11"/><tag k="highway" v="residential"/></way>
  <way id="22"><nd ref="11"/><nd ref="3"/><tag k="highway" v="residential"/></way>
  <relation id="1"><member type="way" ref="1" role="from"/><member type="node" ref="2" role="via"/><member type="way" ref="20" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_left_turn"/></relation>
  <relation id="2"><member type="way" ref="2" role="from"/><member type="node" ref="2" role="via"/><member type="way" ref="20" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_right_turn"/></relation>
  <relation id="3"><member type="way" ref="2" role="from"/><member type="node" ref="3" role="via"/><member type="way" ref="22" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_left_turn"/></relation>
  <relation id="4"><member type="way" ref="3" role="from"/><member type="node" ref="3" role="via"/><member type="way" ref="22" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_right_turn"/></relation>
</osm>
)";

TEST_F(attachment_fixture, marks_nodes_cars_cannot_turn_to) {
  load("osr-turn-restriction-attachment", kTurnRestrictionOsm);

  auto const* car = w_->r_->get_class_attachment(component_class::kCar);
  ASSERT_NE(car, nullptr);
  for (auto const n : {2U, 3U}) {
    EXPECT_FALSE(is_unreachable(car, node(n)));
    EXPECT_FALSE(is_dead_end(car, node(n)));
  }
  for (auto const n : {10U, 11U}) {
    EXPECT_TRUE(is_unreachable(car, node(n)));
    EXPECT_FALSE(is_dead_end(car, node(n)));
  }

  // Turn restrictions only apply to cars: by bike, the side street is
  // attached.
  auto const* bike = w_->r_->get_class_attachment(component_class::kBike);
  ASSERT_NE(bike, nullptr);
  for (auto const n : {2U, 3U, 10U, 11U}) {
    EXPECT_FALSE(is_unreachable(bike, node(n)));
    EXPECT_FALSE(is_dead_end(bike, node(n)));
  }
}

// Per way at the restricted nodes 2 and 3: both are on the main network, but
// a car coming from the road cannot turn onto the side street there. A
// destination on the side street next to 2 / 3 is not reachable, an origin
// there gets back to the road. The road itself stays reachable both ways.
TEST_F(attachment_fixture, turn_restrictions_per_way) {
  load("osr-turn-restriction-attachment-per-way", kTurnRestrictionOsm);

  auto const* car = w_->r_->get_class_attachment(component_class::kCar);
  auto const* bike = w_->r_->get_class_attachment(component_class::kBike);
  ASSERT_NE(car, nullptr);
  ASSERT_NE(bike, nullptr);
  // Destination on `x` next to n: the main network gets to n and may turn
  // onto x there.
  auto const is_reachable = [&](class_attachment const* a,
                                std::uint64_t const n, std::uint64_t const x) {
    return (a->get_flags(*w_, route_end::kDestination, node(n), way(x)) &
            class_attachment::kIsReachable) != 0U;
  };
  // Origin on `x` next to n: entering n on x, it gets to the main network.
  auto const reaches_main = [&](class_attachment const* a,
                                std::uint64_t const n, std::uint64_t const x) {
    return (a->get_flags(*w_, route_end::kOrigin, node(n), way(x)) &
            class_attachment::kDeadEnd) == 0U;
  };
  for (auto const& [n, side_street, road] :
       {std::tuple{2U, 20U, 1U}, std::tuple{3U, 22U, 3U}}) {
    EXPECT_FALSE(is_reachable(car, n, side_street));
    EXPECT_TRUE(reaches_main(car, n, side_street));

    EXPECT_TRUE(is_reachable(car, n, road));
    EXPECT_TRUE(reaches_main(car, n, road));

    // By bike, the side street is entered without restrictions.
    EXPECT_TRUE(is_reachable(bike, n, side_street));
  }
}

constexpr auto const kOnSideStreet = location{49.0003, 8.0015, kNoLevel};

// Destination on the side street that no car can turn into (Dijkstra and
// bidirectional search):
// - matched within 25 m: the match goes on to the road 33 m south, whose
//   candidate is kept, the route is a short drive on the road
// - matched within 1.5 m: doubling the distance does not reach the road, the
//   side street is the only candidate, no route
// - leaving the side street works: the route back to the road exists
TEST_F(attachment_fixture, destination_cars_cannot_turn_to) {
  load("osr-turn-restriction-attachment-routing", kTurnRestrictionOsm);
  for (auto const algo :
       {routing_algorithm::kDijkstra, routing_algorithm::kAStarBi}) {
    auto const p =
        car_route(kOnRoad, kOnSideStreet, 25.0, direction::kForward, algo);
    ASSERT_TRUE(p.has_value());
    EXPECT_LT(p->dist_, 150.0);

    EXPECT_FALSE(
        car_route(kOnRoad, kOnSideStreet, 1.5, direction::kForward, algo)
            .has_value());

    auto const back =
        car_route(kOnSideStreet, kOnRoad, 1.5, direction::kForward, algo);
    ASSERT_TRUE(back.has_value());
    EXPECT_GT(back->dist_, 80.0);
  }
}

// Destination on the side street next to node 2 (way 20, 10 m north of the
// road; matched within 25 m, so it also gets road candidates): node 2 is on
// the main network, but a car can only enter way 20 there from the side street
// itself, so per way the candidate is not reachable from an origin on the road
// between 2 and 3 (way 2) and is dropped before searching. The road candidates
// stay. Leaving the side street works: an origin there keeps its candidate on
// way 20.
TEST_F(attachment_fixture, drops_candidates_cars_cannot_turn_to) {
  load("osr-turn-restriction-attachment-pruning", kTurnRestrictionOsm);
  auto const side_street = way(20U);
  auto const next_to_2 = location{49.00009, 8.00106, kNoLevel};
  auto const between_2_and_3 = location{49.0000, 8.0015, kNoLevel};

  auto const from_road = car_match(between_2_and_3, route_end::kOrigin);
  auto const to_side_street = car_match(next_to_2, route_end::kDestination);
  ASSERT_TRUE(has(ways_of(to_side_street), side_street));
  auto const connected =
      connected_ways(to_side_street, route_end::kDestination, from_road);
  EXPECT_FALSE(has(connected, side_street));
  EXPECT_TRUE(has(connected, way(1U)));
  EXPECT_TRUE(has(connected, way(2U)));

  auto const from_side_street = car_match(next_to_2, route_end::kOrigin);
  auto const to_road = car_match(between_2_and_3, route_end::kDestination);
  ASSERT_TRUE(has(ways_of(from_side_street), side_street));
  EXPECT_TRUE(has(connected_ways(from_side_street, route_end::kOrigin, to_road),
                  side_street));
}

// A two-way road 1 - 2 - 3 - 4 (2.2 km). North of node 2, behind a bollard at
// 20, a service road 21 - 22 - 23, 100 m away from the road at 21 - 22.
constexpr auto const kFarRoadOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.0000" lon="8.0000"/>
  <node id="2" lat="49.0000" lon="8.0100"/>
  <node id="3" lat="49.0000" lon="8.0200"/>
  <node id="4" lat="49.0000" lon="8.0300"/>
  <node id="20" lat="49.0003" lon="8.0100"><tag k="barrier" v="bollard"/></node>
  <node id="21" lat="49.0009" lon="8.0100"/>
  <node id="22" lat="49.0009" lon="8.0110"/>
  <node id="23" lat="49.0012" lon="8.0110"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/></way>
  <way id="5"><nd ref="2"/><nd ref="20"/><nd ref="21"/><tag k="highway" v="service"/></way>
  <way id="6"><nd ref="21"/><nd ref="22"/><tag k="highway" v="service"/></way>
  <way id="7"><nd ref="22"/><nd ref="23"/><tag k="highway" v="service"/></way>
</osm>
)";

// Destination 6 m north of way 6 (behind the bollard, no car gets there) and
// 106 m north of the road (way 2), matched within 25 m. The match goes on to
// the road. Its matching penalty is measured from the closest attached
// candidate, the road itself, not from way 6: measured from way 6, it would be
// 106 + 20 * 100 = ~2100, far above the 300 the cost limit of the search
// reserves for it, and the drive of ~1.4 km (~4.5 min) would not be found
// within 10 min. Found by both algorithms in both directions and one-to-many,
// with a cost below the 10 min limit.
TEST_F(attachment_fixture, penalty_from_the_closest_attached_candidate) {
  load("osr-class-attachment-penalty", kFarRoadOsm);
  auto const on_road = location{49.0000, 8.0290, kNoLevel};
  auto const behind_bollard = location{49.00095, 8.0105, kNoLevel};
  auto const limit = std::chrono::seconds{600};

  auto const to = car_match(behind_bollard, route_end::kDestination);
  auto const candidates = to[match_idx_t{0U}];
  auto const ways = ways_of(to);
  EXPECT_EQ(way(6U), ways.front());
  auto const road = std::ranges::find(ways, way(2U));
  ASSERT_NE(road, end(ways));
  EXPECT_FLOAT_EQ(candidates.dist_to_way_[static_cast<std::size_t>(
                      std::distance(begin(ways), road))],
                  candidates.penalty_ref_);

  for (auto const algo :
       {routing_algorithm::kDijkstra, routing_algorithm::kAStarBi}) {
    for (auto const dir : {direction::kForward, direction::kBackward}) {
      auto const p =
          dir == direction::kForward
              ? car_route(on_road, behind_bollard, 25.0, dir, algo, limit)
              : car_route(behind_bollard, on_road, 25.0, dir, algo, limit);
      ASSERT_TRUE(p.has_value());
      EXPECT_LT(p->duration_, limit);
      EXPECT_LT(p->cost_, 600U);
    }
  }

  auto const many = route(car::parameters{}, *w_, *l_, search_profile::kCar,
                          on_road, std::vector<location>{behind_bollard}, limit,
                          direction::kForward, 25.0);
  ASSERT_EQ(1U, many.size());
  ASSERT_TRUE(many[0].has_value());
  EXPECT_LT(many[0]->cost_, 600U);
}

// A two-way road 1 - 2 - 3 - 4 and a closed way 20 = 2 - 10 - 11 - 12 - 2,
// driven the other way round (oneway=-1: 2 -> 12 -> 11 -> 10 -> 2), with a
// bollard at 11. Way 20 has two positions at node 2. The turn restrictions
// 1 -> 20 and 2 -> 20 at node 2 only cover the first one (2 - 10), so cars
// drive from the road onto 2 -> 12, the second one.
constexpr auto const kClosedWayOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.0000" lon="8.0000"/>
  <node id="2" lat="49.0000" lon="8.0010"/>
  <node id="3" lat="49.0000" lon="8.0020"/>
  <node id="4" lat="49.0000" lon="8.0030"/>
  <node id="10" lat="49.0010" lon="8.0002"/>
  <node id="11" lat="49.0014" lon="8.0010"><tag k="barrier" v="bollard"/></node>
  <node id="12" lat="49.0010" lon="8.0018"/>
  <node id="13" lat="49.0010" lon="8.0030"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/></way>
  <way id="20"><nd ref="2"/><nd ref="10"/><nd ref="11"/><nd ref="12"/><nd ref="2"/><tag k="highway" v="residential"/><tag k="oneway" v="-1"/></way>
  <way id="21"><nd ref="12"/><nd ref="13"/><tag k="highway" v="footway"/></way>
  <relation id="1"><member type="way" ref="1" role="from"/><member type="node" ref="2" role="via"/><member type="way" ref="20" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_left_turn"/></relation>
  <relation id="2"><member type="way" ref="2" role="from"/><member type="node" ref="2" role="via"/><member type="way" ref="20" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_right_turn"/></relation>
</osm>
)";

// Destination on way 20 between 2 and 12: the search gets there from the road
// through the second position of way 20 at node 2. The flags of (node 2,
// way 20) take all positions of the way into account, so the candidate on
// way 20 counts as attached (the match is not widened) and is not dropped. The
// route drives 37 m on the road and 75 m on way 20, instead of stopping on the
// road.
TEST_F(attachment_fixture, way_with_two_positions_at_a_node) {
  load("osr-class-attachment-closed-way", kClosedWayOsm);
  auto const closed_way = way(20U);
  auto const on_road = location{49.0000, 8.0015, kNoLevel};
  auto const on_closed_way = location{49.0006, 8.00148, kNoLevel};

  auto const* car = w_->r_->get_class_attachment(component_class::kCar);
  ASSERT_NE(car, nullptr);
  EXPECT_NE(car->get_flags(*w_, route_end::kDestination, node(2U), closed_way) &
                class_attachment::kIsReachable,
            0U);

  auto const from = car_match(on_road, route_end::kOrigin);
  auto const to = car_match(on_closed_way, route_end::kDestination);
  ASSERT_TRUE(has(ways_of(to), closed_way));
  EXPECT_TRUE(
      has(connected_ways(to, route_end::kDestination, from), closed_way));

  for (auto const algo :
       {routing_algorithm::kDijkstra, routing_algorithm::kAStarBi}) {
    auto const p =
        car_route(on_road, on_closed_way, 10.0, direction::kForward, algo);
    ASSERT_TRUE(p.has_value());
    EXPECT_NEAR(37.0 + 75.0, p->dist_, 5.0);
  }
}

}  // namespace osr

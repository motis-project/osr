#include "gtest/gtest.h"

#include <chrono>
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

  std::optional<path> car_route(
      location const& from,
      location const& to,
      double const max_match_distance,
      direction const dir = direction::kForward,
      routing_algorithm const algo = routing_algorithm::kDijkstra) const {
    return route(car::parameters{}, *w_, *l_, search_profile::kCar, from, to,
                 std::chrono::seconds{3600}, dir, max_match_distance, nullptr,
                 nullptr, nullptr, algo);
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
    EXPECT_FALSE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }
  // The bus loop can be left, but not entered.
  for (auto const n : {10U, 11U}) {
    EXPECT_TRUE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }
  // Behind the bollard: neither.
  EXPECT_TRUE(car->is_unreachable(node(21U)));
  EXPECT_TRUE(car->is_dead_end(node(21U)));

  // Foot has no directions (no oneways, no turn restrictions): it is not
  // computed, so every foot candidate counts as attached.
  EXPECT_EQ(w_->r_->get_class_attachment(component_class::kFoot), nullptr);
}

constexpr auto const kOnRoad = location{49.0000, 8.0005, kNoLevel};
constexpr auto const kOnBusLoop = location{49.0003, 8.0015, kNoLevel};
constexpr auto const kBehindBollard = location{49.0004, 8.00241, kNoLevel};

// Destination on the bus loop, matched within 50 m: the closest car candidate
// is on the loop, which no car can enter. The road 33 m south is in the same
// car component, but is attached to the main network, so the closer loop
// candidate does not drop it: the route is a short drive on the road plus the
// way to the stop (forward and backward search).
TEST_F(attachment_fixture, destination_on_a_way_cars_cannot_enter) {
  load("osr-class-attachment-enter", kAttachmentOsm);
  for (auto const dir : {direction::kForward, direction::kBackward}) {
    auto const p = dir == direction::kForward
                       ? car_route(kOnRoad, kOnBusLoop, 50.0, dir)
                       : car_route(kOnBusLoop, kOnRoad, 50.0, dir);
    ASSERT_TRUE(p.has_value());
    EXPECT_LT(p->dist_, 150.0);
  }

  // The same for one-to-many: both destinations (bus loop, behind the
  // bollard) are reached via their road candidates.
  auto const many =
      route(car::parameters{}, *w_, *l_, search_profile::kCar, kOnRoad,
            std::vector<location>{kOnBusLoop, kBehindBollard},
            std::chrono::seconds{3600}, direction::kForward, 50.0);
  ASSERT_EQ(many.size(), 2U);
  EXPECT_TRUE(many[0].has_value());
  EXPECT_TRUE(many[1].has_value());
}

// Destination behind the bollard (closest candidate on the service road between
// the bollard and node 21, 44 m north of the road): no car passes the bollard,
// the road candidate is kept and the route stays short.
TEST_F(attachment_fixture, destination_behind_a_bollard) {
  load("osr-class-attachment-bollard", kAttachmentOsm);
  auto const p = car_route(kOnRoad, kBehindBollard, 50.0);
  ASSERT_TRUE(p.has_value());
  EXPECT_LT(p->dist_, 200.0);
}

// Origin on the bus loop: leaving it works (attached as an origin), so the
// loop candidate drops the road candidate 33 m away and the route takes the
// loop exit 11 -> 3 (way 4).
TEST_F(attachment_fixture, origin_on_a_way_cars_can_leave) {
  load("osr-class-attachment-leave", kAttachmentOsm);
  auto const p = car_route(kOnBusLoop, kOnRoad, 50.0);
  ASSERT_TRUE(p.has_value());
  ASSERT_FALSE(p->segments_.empty());
  auto const loop_exit = way(4U);
  EXPECT_TRUE(utl::any_of(p->segments_, [&](path::segment const& s) {
    return s.way_ == loop_exit;
  }));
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
    EXPECT_FALSE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }
  for (auto const n : {10U, 11U}) {
    EXPECT_TRUE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }

  // Turn restrictions only apply to cars: by bike, the side street is
  // attached.
  auto const* bike = w_->r_->get_class_attachment(component_class::kBike);
  ASSERT_NE(bike, nullptr);
  for (auto const n : {2U, 3U, 10U, 11U}) {
    EXPECT_FALSE(bike->is_unreachable(node(n)));
    EXPECT_FALSE(bike->is_dead_end(node(n)));
  }
}

// Per way at the restricted nodes 2 and 3: both are on the main network, but
// a car coming from the road cannot turn onto the side street there. A
// destination on the side street next to 2 / 3 is not reachable, an origin
// there gets back to the road. The road itself stays reachable both ways.
TEST_F(attachment_fixture, turn_restrictions_per_way) {
  load("osr-turn-restriction-attachment-per-way", kTurnRestrictionOsm);

  auto const& w = *w_;
  auto const car = component_class::kCar;
  for (auto const& [n, side_street, road] :
       {std::tuple{2U, 20U, 1U}, std::tuple{3U, 22U, 3U}}) {
    EXPECT_FALSE(
        is_reachable_from_main_network(w, car, node(n), way(side_street)));
    EXPECT_TRUE(reaches_main_network(w, car, node(n), way(side_street)));

    EXPECT_TRUE(is_reachable_from_main_network(w, car, node(n), way(road)));
    EXPECT_TRUE(reaches_main_network(w, car, node(n), way(road)));

    // By bike, the side street is entered without restrictions.
    EXPECT_TRUE(is_reachable_from_main_network(w, component_class::kBike,
                                               node(n), way(side_street)));
  }
}

constexpr auto const kOnSideStreet = location{49.0003, 8.0015, kNoLevel};

// Destination on the side street that no car can turn into (Dijkstra and
// bidirectional search):
// - matched within 50 m: the road candidate 33 m south is kept, the route is
//   a short drive on the road
// - matched within 1.5 m: the side street is the only candidate, no route
// - leaving the side street works: the route back to the road exists
TEST_F(attachment_fixture, destination_cars_cannot_turn_to) {
  load("osr-turn-restriction-attachment-routing", kTurnRestrictionOsm);
  for (auto const algo :
       {routing_algorithm::kDijkstra, routing_algorithm::kAStarBi}) {
    auto const p =
        car_route(kOnRoad, kOnSideStreet, 50.0, direction::kForward, algo);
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

}  // namespace osr

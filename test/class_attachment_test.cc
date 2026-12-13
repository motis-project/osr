#include "gtest/gtest.h"

#include <chrono>
#include <filesystem>
#include <memory>
#include <string_view>
#include <vector>

#include "utl/helpers/algorithm.h"

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profiles/car.h"
#include "osr/routing/route.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace osr {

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

struct class_attachment_test : testing::Test {
  void SetUp() override {
    auto ec = std::error_code{};
    std::filesystem::remove_all(dir_, ec);
    std::filesystem::create_directories(dir_, ec);
    extract(false, test::write_osm_pbf("osr-class-attachment", kAttachmentOsm),
            dir_, {});
    w_ = std::make_unique<ways>(dir_, cista::mmap::protection::READ);
    l_ = std::make_unique<lookup>(*w_, dir_, cista::mmap::protection::READ);
  }

  node_idx_t node(std::uint64_t const osm_id) const {
    return w_->get_node_idx(osm_node_idx_t{osm_id});
  }

  std::optional<path> car_route(location const& from,
                                location const& to,
                                direction const dir = direction::kForward,
                                double const max_match_distance = 25.0) const {
    return route(car::parameters{}, *w_, *l_, search_profile::kCar, from, to,
                 std::chrono::seconds{3600}, dir, max_match_distance);
  }

  std::filesystem::path dir_{std::filesystem::temp_directory_path() /
                             "osr-class-attachment"};
  std::unique_ptr<ways> w_;
  std::unique_ptr<lookup> l_;
};

constexpr auto const kOnRoad = location{49.0000, 8.0005, kNoLevel};
constexpr auto const kOnBusLoop = location{49.0003, 8.0015, kNoLevel};
constexpr auto const kBehindBollard = location{49.0004, 8.00241, kNoLevel};

TEST_F(class_attachment_test, marks_nodes_off_the_main_network) {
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

  // On foot, everything is connected.
  auto const* foot = w_->r_->get_class_attachment(component_class::kFoot);
  ASSERT_NE(foot, nullptr);
  for (auto const n : {2U, 3U, 10U, 11U, 21U}) {
    EXPECT_FALSE(foot->is_unreachable(node(n)));
    EXPECT_FALSE(foot->is_dead_end(node(n)));
  }
}

// The only car candidate within the matching distance cannot be entered: the
// match goes on to the road (33 m).
TEST_F(class_attachment_test, destination_on_a_way_cars_cannot_enter) {
  for (auto const dir : {direction::kForward, direction::kBackward}) {
    auto const p = dir == direction::kForward
                       ? car_route(kOnRoad, kOnBusLoop, dir)
                       : car_route(kOnBusLoop, kOnRoad, dir);
    ASSERT_TRUE(p.has_value());
    // short drive on the road, the rest is the way to the stop
    EXPECT_LT(p->dist_, 150.0);
  }
  auto const many =
      route(car::parameters{}, *w_, *l_, search_profile::kCar, kOnRoad,
            std::vector<location>{kOnBusLoop, kBehindBollard},
            std::chrono::seconds{3600}, direction::kForward, 25.0);
  ASSERT_EQ(many.size(), 2U);
  EXPECT_TRUE(many[0].has_value());
  EXPECT_TRUE(many[1].has_value());
}

TEST_F(class_attachment_test, destination_behind_a_bollard) {
  auto const p = car_route(kOnRoad, kBehindBollard);
  ASSERT_TRUE(p.has_value());
  EXPECT_LT(p->dist_, 200.0);
}

// Leaving the bus loop works, so the candidate on it is the origin.
TEST_F(class_attachment_test, origin_on_a_way_cars_can_leave) {
  auto const p = car_route(kOnBusLoop, kOnRoad);
  ASSERT_TRUE(p.has_value());
  ASSERT_FALSE(p->segments_.empty());
  auto const loop_exit = *w_->find_way(osm_way_idx_t{4U});
  EXPECT_TRUE(utl::any_of(p->segments_, [&](path::segment const& s) {
    return s.way_ == loop_exit;
  }));
}

// A trip that stays on the bus loop still uses the candidates on it. Nothing
// but the loop reaches the destination: the bidirectional search ends there
// and returns the route of the Dijkstra.
TEST_F(class_attachment_test, both_ends_off_the_main_network) {
  auto const further_on_the_loop = location{49.00015, 8.0019, kNoLevel};
  auto const p = car_route(kOnBusLoop, further_on_the_loop);
  ASSERT_TRUE(p.has_value());
  EXPECT_LT(p->dist_, 80.0);

  auto const bidirectional = route(
      car::parameters{}, *w_, *l_, search_profile::kCar, kOnBusLoop,
      further_on_the_loop, std::chrono::seconds{3600}, direction::kForward,
      25.0, nullptr, nullptr, nullptr, routing_algorithm::kAStarBi);
  ASSERT_TRUE(bidirectional.has_value());
  EXPECT_EQ(p->cost_, bidirectional->cost_);
  EXPECT_EQ(p->duration_, bidirectional->duration_);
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

struct turn_restriction_attachment_test : testing::Test {
  void SetUp() override {
    auto ec = std::error_code{};
    std::filesystem::remove_all(dir_, ec);
    std::filesystem::create_directories(dir_, ec);
    extract(false,
            test::write_osm_pbf("osr-turn-restriction-attachment",
                                kTurnRestrictionOsm),
            dir_, {});
    w_ = std::make_unique<ways>(dir_, cista::mmap::protection::READ);
    l_ = std::make_unique<lookup>(*w_, dir_, cista::mmap::protection::READ);
  }

  node_idx_t node(std::uint64_t const osm_id) const {
    return w_->get_node_idx(osm_node_idx_t{osm_id});
  }

  std::optional<path> car_route(location const& from,
                                location const& to,
                                routing_algorithm const algo,
                                double const max_match_distance = 25.0) const {
    return route(car::parameters{}, *w_, *l_, search_profile::kCar, from, to,
                 std::chrono::seconds{3600}, direction::kForward,
                 max_match_distance, nullptr, nullptr, nullptr, algo);
  }

  std::filesystem::path dir_{std::filesystem::temp_directory_path() /
                             "osr-turn-restriction-attachment"};
  std::unique_ptr<ways> w_;
  std::unique_ptr<lookup> l_;
};

constexpr auto const kOnSideStreet = location{49.0003, 8.0015, kNoLevel};

TEST_F(turn_restriction_attachment_test, marks_nodes_cars_cannot_turn_to) {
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

  // Turn restrictions do not apply on foot.
  auto const* foot = w_->r_->get_class_attachment(component_class::kFoot);
  ASSERT_NE(foot, nullptr);
  for (auto const n : {2U, 3U, 10U, 11U}) {
    EXPECT_FALSE(foot->is_unreachable(node(n)));
    EXPECT_FALSE(foot->is_dead_end(node(n)));
  }
}

TEST_F(turn_restriction_attachment_test, destination_cars_cannot_turn_to) {
  for (auto const algo :
       {routing_algorithm::kDijkstra, routing_algorithm::kAStarBi}) {
    // The match goes on to the road.
    auto const p = car_route(kOnRoad, kOnSideStreet, algo);
    ASSERT_TRUE(p.has_value());
    EXPECT_LT(p->dist_, 150.0);

    // No road within reach of the match: the side street stays the only
    // candidate, and no car gets there.
    EXPECT_FALSE(car_route(kOnRoad, kOnSideStreet, algo, 1.5).has_value());

    // Leaving the side street works.
    auto const back = car_route(kOnSideStreet, kOnRoad, algo, 1.5);
    ASSERT_TRUE(back.has_value());
    EXPECT_GT(back->dist_, 80.0);
  }
}

}  // namespace osr

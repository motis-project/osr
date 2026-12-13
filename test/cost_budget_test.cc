#include "gtest/gtest.h"

#include <chrono>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <memory>
#include <random>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "fmt/core.h"

#include "utl/to_vec.h"

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/routing/bidirectional.h"
#include "osr/routing/cost_search_limit.h"
#include "osr/routing/dijkstra.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profiles/foot.h"
#include "osr/routing/route.h"
#include "osr/ways.h"

#include "running_on_valgrind.h"
#include "xml_to_pbf.h"

namespace fs = std::filesystem;

namespace {

// Berlin, Miraustr.: regression query for a 315 s walk that bidirectional A*
// missed with MOTIS's reconstruction limit (leg duration + 5 min).
constexpr auto const kFrom =
    osr::location{52.5863794, 13.3109247, osr::kNoLevel};
constexpr auto const kTo = osr::location{52.5840800, 13.3096810, osr::kNoLevel};

// What MOTIS passes for a 360s access leg (360 + 5min).
constexpr auto const kReconstructionLimit = std::chrono::seconds{660};

constexpr auto const kLongEdgeOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.000000" lon="8.000000"/>
  <node id="2" lat="49.000000" lon="8.001000"/>
  <node id="3" lat="49.080000" lon="8.001000"/>
  <node id="4" lat="49.080000" lon="8.002000"/>
  <way id="1">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="footway"/>
  </way>
  <way id="2">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="footway"/>
  </way>
  <way id="3">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="footway"/>
  </way>
</osm>
)";

// A 10 km footway between two routing nodes whose ends are close together, so
// the edge alone costs more than half of the limit.
constexpr auto const kUShapeOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.000000" lon="8.001000"/>
  <node id="2" lat="49.045000" lon="8.001000"/>
  <node id="3" lat="49.045000" lon="8.004000"/>
  <node id="4" lat="49.000000" lon="8.004000"/>
  <node id="10" lat="49.000000" lon="8.000000"/>
  <node id="11" lat="49.000000" lon="8.005000"/>
  <way id="1">
    <nd ref="10"/>
    <nd ref="1"/>
    <tag k="highway" v="footway"/>
  </way>
  <way id="2">
    <nd ref="1"/>
    <nd ref="2"/>
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="footway"/>
  </way>
  <way id="3">
    <nd ref="4"/>
    <nd ref="11"/>
    <tag k="highway" v="footway"/>
  </way>
</osm>
)";

struct graph {
  graph() {
    dir_ = fs::temp_directory_path() / "osr_cost_budget_test";

    auto ec = std::error_code{};
    fs::remove_all(dir_, ec);
    fs::create_directories(dir_, ec);

    osr::extract(false, "test/miraustr.osm.pbf", dir_, {});
    w_ = std::make_unique<osr::ways>(dir_, cista::mmap::protection::READ);
    l_ =
        std::make_unique<osr::lookup>(*w_, dir_, cista::mmap::protection::READ);
  }

  std::optional<osr::path> route(std::chrono::seconds const max,
                                 osr::routing_algorithm const algo) const {
    return osr::route(osr::foot<false, osr::elevator_tracking>::parameters{},
                      *w_, *l_, osr::search_profile::kFoot, kFrom, kTo, max,
                      osr::direction::kForward, /*max_match_distance=*/25.0,
                      nullptr, nullptr, nullptr, algo);
  }

  fs::path dir_;
  std::unique_ptr<osr::ways> w_;
  std::unique_ptr<osr::lookup> l_;
};

}  // namespace

TEST(cost_budget, duration_policy_is_monotonic) {
  for (auto const profile :
       {osr::search_profile::kFoot, osr::search_profile::kWheelchair,
        osr::search_profile::kBike, osr::search_profile::kBikeFast,
        osr::search_profile::kBikeElevationLow,
        osr::search_profile::kBikeElevationHigh, osr::search_profile::kCar,
        osr::search_profile::kHgv, osr::search_profile::kBikeSharing,
        osr::search_profile::kCarSharing, osr::search_profile::kCarParking,
        osr::search_profile::kCarParkingWheelchair,
        osr::search_profile::kCarDropOff,
        osr::search_profile::kCarDropOffWheelchair, osr::search_profile::kBus,
        osr::search_profile::kRailway, osr::search_profile::kFerry}) {
    auto const params = osr::get_parameters(profile);
    auto prev = osr::cost_t{0U};
    for (auto const t : {0, 1, 60, 900, 3600, 65534}) {
      auto const limit = osr::cost_search_limit(params, osr::duration_t{t});
      EXPECT_GE(limit, prev);
      EXPECT_LT(limit, osr::kMaxDurationSearchCost);
      prev = limit;
    }
  }
}

TEST(cost_budget, duration_filters_the_preferred_route) {
  auto const dir = fs::temp_directory_path() / "osr_duration_limit_test";
  fs::create_directories(dir);
  osr::extract(false, osr::test::write_osm_pbf("osr_duration_limit", R"(
<osm version="0.6">
  <node id="1" lat="49" lon="8"/>
  <node id="2" lat="49" lon="8.001"/>
  <node id="3" lat="49" lon="8.003"/>
  <node id="4" lat="49" lon="8.004"/>
  <node id="5" lat="49.002" lon="8.001"/>
  <node id="6" lat="49.002" lon="8.003"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/><tag k="maxspeed" v="50"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/><tag k="motor_vehicle" v="destination"/><tag k="maxspeed" v="50"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/><tag k="maxspeed" v="50"/></way>
  <way id="4"><nd ref="2"/><nd ref="5"/><tag k="highway" v="residential"/><tag k="maxspeed" v="50"/></way>
  <way id="5"><nd ref="5"/><nd ref="6"/><tag k="highway" v="residential"/><tag k="maxspeed" v="50"/></way>
  <way id="6"><nd ref="6"/><nd ref="3"/><tag k="highway" v="residential"/><tag k="maxspeed" v="50"/></way>
</osm>)"),
               dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const l = osr::lookup{w, dir, cista::mmap::protection::READ};
  auto const params = osr::get_parameters(osr::search_profile::kCar);
  auto const from = osr::location{49, 8.0005};
  auto const to = osr::location{49, 8.0035};
  EXPECT_ANY_THROW(osr::route(params, w, l, osr::search_profile::kCar, from, to,
                              std::chrono::seconds{-1},
                              osr::direction::kForward, 2.0));
  EXPECT_ANY_THROW(osr::route(params, w, l, osr::search_profile::kCar, from, to,
                              std::chrono::seconds{65535},
                              osr::direction::kForward, 2.0));
  auto blocked = osr::bitvec<osr::node_idx_t>{w.n_nodes()};
  blocked.set(*w.find_node_idx(osr::osm_node_idx_t{5U}));
  auto const alternative = osr::route(params, w, l, osr::search_profile::kCar,
                                      from, to, std::chrono::seconds{1000},
                                      osr::direction::kForward, 2.0, &blocked);
  auto const preferred =
      osr::route(params, w, l, osr::search_profile::kCar, from, to,
                 std::chrono::seconds{1000}, osr::direction::kForward, 2.0);
  ASSERT_TRUE(preferred.has_value());
  ASSERT_TRUE(alternative.has_value());
  ASSERT_LT(preferred->cost_, alternative->cost_);
  ASSERT_GT(preferred->duration_, alternative->duration_);

  for (auto const direction :
       {osr::direction::kForward, osr::direction::kBackward}) {
    auto const a = direction == osr::direction::kForward ? from : to;
    auto const b = direction == osr::direction::kForward ? to : from;
    for (auto const algo : {osr::routing_algorithm::kDijkstra,
                            osr::routing_algorithm::kAStarBi}) {
      for (auto const t :
           {alternative->duration_.count(), preferred->duration_.count(),
            static_cast<osr::duration_t::rep>(preferred->duration_.count() +
                                              60U)}) {
        auto const max_duration = std::chrono::seconds{t};
        auto const p = osr::route(params, w, l, osr::search_profile::kCar, a, b,
                                  max_duration, direction, 2.0, nullptr,
                                  nullptr, nullptr, algo);
        if (t < preferred->duration_.count()) {
          EXPECT_FALSE(p.has_value());
        } else {
          ASSERT_TRUE(p.has_value());
          EXPECT_EQ(p->cost_, preferred->cost_);
          EXPECT_EQ(p->duration_, preferred->duration_);
        }
      }
    }
    auto const max_duration =
        std::chrono::seconds{alternative->duration_.count()};
    auto const many =
        osr::route(params, w, l, osr::search_profile::kCar, a,
                   std::vector<osr::location>{b}, max_duration, direction, 2.0);
    ASSERT_EQ(many.size(), 1U);
    EXPECT_FALSE(many.front().has_value());
  }
}

// Way 1 (nodes 1 - 2, the origin is matched to it) and way 2, which leaves
// node 2 at an angle back over the origin's side. The destination lies
// between them, a little nearer to way 2: the cheapest route goes through
// node 2, the piece of way 1 between the two matches is much faster, but
// pays the matching penalty of the farther way. With a limit between those
// two durations, no node is reached in time - the cheapest route still
// decides, for a pair alone as in a one-to-many search.
TEST(cost_budget, pair_and_one_to_many_agree_without_a_node_in_time) {
  auto const dir = fs::temp_directory_path() / "osr_no_node_in_time_test";
  fs::create_directories(dir);
  osr::extract(false, osr::test::write_osm_pbf("osr_no_node_in_time", R"(
<osm version="0.6">
  <node id="1" lat="49" lon="8.007389"/>
  <node id="2" lat="49" lon="8.02"/>
  <node id="3" lat="49.003855" lon="8.016473"/>
  <node id="4" lat="49" lon="8.006"/>
  <node id="5" lat="49.004" lon="8.0155"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="footway"/></way>
  <way id="3"><nd ref="4"/><nd ref="1"/><tag k="highway" v="footway"/></way>
  <way id="4"><nd ref="3"/><nd ref="5"/><tag k="highway" v="footway"/></way>
</osm>)"),
               dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const l = osr::lookup{w, dir, cista::mmap::protection::READ};
  auto const params = osr::get_parameters(osr::search_profile::kFoot);
  auto const from = osr::location{49.00054, 8.015572};
  auto const to = osr::location{49.001619, 8.016121};
  auto const route_pair = [&](std::chrono::seconds const max,
                              osr::routing_algorithm const algo) {
    return osr::route(params, w, l, osr::search_profile::kFoot, from, to, max,
                      osr::direction::kForward, 200.0, nullptr, nullptr,
                      nullptr, algo);
  };

  auto const cheapest =
      route_pair(std::chrono::seconds{3600}, osr::routing_algorithm::kDijkstra);
  ASSERT_TRUE(cheapest.has_value());
  // through node 2: far longer than the 40 m between the two matches
  ASSERT_GT(cheapest->duration_, osr::duration_t{400U});

  for (auto max = std::chrono::seconds{60}; max <= std::chrono::seconds{900};
       max += std::chrono::seconds{10}) {
    auto const many = osr::route(params, w, l, osr::search_profile::kFoot, from,
                                 std::vector<osr::location>{to}, max,
                                 osr::direction::kForward, 200.0);
    ASSERT_EQ(many.size(), 1U);
    EXPECT_EQ(many.front().has_value(), max >= cheapest->duration_);
    for (auto const algo : {osr::routing_algorithm::kDijkstra,
                            osr::routing_algorithm::kAStarBi}) {
      SCOPED_TRACE(testing::Message()
                   << "max=" << max.count() << " bidirectional="
                   << (algo == osr::routing_algorithm::kAStarBi));
      auto const one = route_pair(max, algo);
      ASSERT_EQ(many.front().has_value(), one.has_value());
      if (one.has_value()) {
        EXPECT_EQ(many.front()->cost_, one->cost_);
        EXPECT_EQ(many.front()->duration_, one->duration_);
      }
    }
  }
}

// Way 1 (nodes 1 - 2) passes 398 m south of the destination, way 4 (nodes
// 4 - 5) 320 m north of it; way 2 (around over `detour_lon`) and way 3
// connect them over node 3. The origin is on way 1. The piece of way 1
// between the two matches is fast, but pays the matching penalty of the
// farther way; where the route around over node 3 is cheaper, it takes much
// longer. A search from the origin and one from the destination get to see it
// at different duration limits - the result must not differ: without the
// cheapest route, there is none, for a pair as for a one-to-many search, in
// both search directions.
void expect_search_directions_agree(osr::search_profile const profile,
                                    std::string_view const highway,
                                    double const detour_lon,
                                    osr::duration_t const min_duration,
                                    std::chrono::seconds const first_max,
                                    std::chrono::seconds const step) {
  auto const dir = fs::temp_directory_path() / "osr_search_directions_test";
  fs::create_directories(dir);
  osr::extract(false,
               osr::test::write_osm_pbf("osr_search_directions",
                                        fmt::format(R"(
<osm version="0.6">
  <node id="1" lat="49.0014207" lon="8.0058876"/>
  <node id="2" lat="49.0014207" lon="8.0157574"/>
  <node id="3" lat="49.0069785" lon="8.0157574"/>
  <node id="4" lat="49.0078778" lon="8.0157574"/>
  <node id="5" lat="49.0078778" lon="8.0058876"/>
  <node id="6" lat="49.0014207" lon="{1}"/>
  <node id="7" lat="49.0069785" lon="{1}"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="{0}"/></way>
  <way id="2"><nd ref="2"/><nd ref="6"/><nd ref="7"/><nd ref="3"/><tag k="highway" v="{0}"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="{0}"/></way>
  <way id="4"><nd ref="4"/><nd ref="5"/><tag k="highway" v="{0}"/></way>
</osm>)",
                                                    highway, detour_lon)),
               dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const l = osr::lookup{w, dir, cista::mmap::protection::READ};
  auto const params = osr::get_parameters(profile);
  auto const origin = osr::location{49.0014657, 8.0127416};
  auto const destination = osr::location{49.005, 8.01};
  constexpr auto const kMatchDistance = 400.0;

  auto const cheapest = osr::route(params, w, l, profile, origin, destination,
                                   std::chrono::seconds{7200},
                                   osr::direction::kForward, kMatchDistance);
  ASSERT_TRUE(cheapest.has_value());
  // around over node 3, not the 200 m along way 1
  ASSERT_GT(cheapest->duration_, min_duration);

  for (auto max = first_max;
       max <= std::chrono::seconds{cheapest->duration_.count()} + 10 * step;
       max += step) {
    auto const expect = [&](std::optional<osr::path> const& p,
                            std::string_view const name) {
      SCOPED_TRACE(testing::Message()
                   << to_str(profile) << " detour_lon=" << detour_lon
                   << " max=" << max.count() << " " << name);
      ASSERT_EQ(max >= cheapest->duration_, p.has_value());
      if (p.has_value()) {
        EXPECT_EQ(cheapest->cost_, p->cost_);
        EXPECT_EQ(cheapest->duration_, p->duration_);
      }
    };
    expect(osr::route(params, w, l, profile, origin,
                      std::vector<osr::location>{destination}, max,
                      osr::direction::kForward, kMatchDistance)
               .front(),
           "one-to-many forward");
    expect(osr::route(params, w, l, profile, destination,
                      std::vector<osr::location>{origin}, max,
                      osr::direction::kBackward, kMatchDistance)
               .front(),
           "one-to-many backward");
    // A start time must not change it: nothing here depends on the time.
    for (auto const start_time : {std::optional<osr::routing_time_t>{},
                                  std::optional{osr::routing_time_t{
                                      std::chrono::seconds{1797156000}}}}) {
      for (auto const algo : {osr::routing_algorithm::kDijkstra,
                              osr::routing_algorithm::kAStarBi}) {
        auto const name = fmt::format(
            "{}{}",
            algo == osr::routing_algorithm::kAStarBi ? "bidirectional"
                                                     : "Dijkstra",
            start_time.has_value() ? " with a start time" : "");
        expect(osr::route(params, w, l, profile, origin, destination, max,
                          osr::direction::kForward, kMatchDistance, nullptr,
                          nullptr, nullptr, algo, start_time),
               name + " forward");
        expect(osr::route(params, w, l, profile, destination, origin, max,
                          osr::direction::kBackward, kMatchDistance, nullptr,
                          nullptr, nullptr, algo, start_time),
               name + " backward");
      }
    }
  }
}

TEST(cost_budget, search_directions_agree_on_the_cheapest_route) {
  // 1.3 km around: about four times as long as along way 1
  expect_search_directions_agree(
      osr::search_profile::kFoot, "footway", 8.0204318, osr::duration_t{1500U},
      std::chrono::seconds{300}, std::chrono::seconds{20});
}

// The same for a profile without bidirectional search.
TEST(cost_budget, search_directions_agree_without_bidirectional_search) {
  // 3.5 km around
  expect_search_directions_agree(osr::search_profile::kHgv, "residential", 8.04,
                                 osr::duration_t{60U}, std::chrono::seconds{10},
                                 std::chrono::seconds{5});
}

// motis#1733: a destination-only way costs five times its duration, so the
// only route to the destination costs far more than the budget of its
// duration.
TEST(cost_budget, dijkstra_finds_routes_above_the_budget) {
  auto const dir = fs::temp_directory_path() / "osr_above_budget_test";
  fs::create_directories(dir);
  osr::extract(false, osr::test::write_osm_pbf("osr_above_budget", R"(
<osm version="0.6">
  <node id="1" lat="49" lon="8"/>
  <node id="2" lat="49" lon="8.001"/>
  <node id="3" lat="49" lon="8.041"/>
  <node id="4" lat="49" lon="8.042"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/><tag k="maxspeed" v="50"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/><tag k="motor_vehicle" v="destination"/><tag k="maxspeed" v="50"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/><tag k="maxspeed" v="50"/></way>
</osm>)"),
               dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const l = osr::lookup{w, dir, cista::mmap::protection::READ};
  auto const params = osr::get_parameters(osr::search_profile::kCar);
  auto const from = osr::location{49, 8.0005};
  auto const to = osr::location{49, 8.0415};
  auto const reference =
      osr::route(params, w, l, osr::search_profile::kCar, from, to,
                 std::chrono::seconds{10000}, osr::direction::kForward, 2.0);
  ASSERT_TRUE(reference.has_value());
  ASSERT_GT(reference->cost_,
            osr::cost_search_limit(params, reference->duration_) + 600U);

  for (auto const direction :
       {osr::direction::kForward, osr::direction::kBackward}) {
    auto const a = direction == osr::direction::kForward ? from : to;
    auto const b = direction == osr::direction::kForward ? to : from;
    for (auto const t : {reference->duration_.count(),
                         static_cast<osr::duration_t::rep>(
                             reference->duration_.count() - 1U)}) {
      auto const max_duration = std::chrono::seconds{t};
      auto const single =
          osr::route(params, w, l, osr::search_profile::kCar, a, b,
                     max_duration, direction, 2.0, nullptr, nullptr, nullptr,
                     osr::routing_algorithm::kDijkstra);
      // falls back to the Dijkstra: a pair gets the one-to-many result
      auto const bidirectional =
          osr::route(params, w, l, osr::search_profile::kCar, a, b,
                     max_duration, direction, 2.0, nullptr, nullptr, nullptr,
                     osr::routing_algorithm::kAStarBi);
      auto const many = osr::route(params, w, l, osr::search_profile::kCar, a,
                                   std::vector<osr::location>{b}, max_duration,
                                   direction, 2.0);
      ASSERT_EQ(many.size(), 1U);
      for (auto const* p : {&single, &bidirectional, &many.front()}) {
        if (t < reference->duration_.count()) {
          EXPECT_FALSE(p->has_value());
        } else {
          ASSERT_TRUE(p->has_value());
          EXPECT_EQ((*p)->cost_, reference->cost_);
          EXPECT_EQ((*p)->duration_, reference->duration_);
        }
      }
    }
  }
}

TEST(cost_budget, short_walk_within_budget) {
  auto const g = graph{};

  auto const dijkstra =
      g.route(kReconstructionLimit, osr::routing_algorithm::kDijkstra);
  ASSERT_TRUE(dijkstra.has_value());
  EXPECT_LE(dijkstra->duration_.count(), kReconstructionLimit.count());

  auto const astar_bi =
      g.route(kReconstructionLimit, osr::routing_algorithm::kAStarBi);
  ASSERT_TRUE(astar_bi.has_value())
      << "bidirectional A* found no path within "
      << kReconstructionLimit.count() << " s, but dijkstra routes it at cost "
      << dijkstra->cost_;
  EXPECT_EQ(dijkstra->cost_, astar_bi->cost_);
}

TEST(cost_budget, short_walk_with_generous_budget) {
  auto const g = graph{};

  auto const dijkstra =
      g.route(std::chrono::seconds{3600}, osr::routing_algorithm::kDijkstra);
  auto const astar_bi =
      g.route(std::chrono::seconds{3600}, osr::routing_algorithm::kAStarBi);

  ASSERT_TRUE(dijkstra.has_value());
  ASSERT_TRUE(astar_bi.has_value());
  EXPECT_EQ(dijkstra->cost_, astar_bi->cost_);
}

TEST(cost_budget, internal_edge_longer_than_bidirectional_radius) {
  auto const dir =
      fs::temp_directory_path() / "osr_bidirectional_long_edge_test";
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  osr::extract(
      false,
      osr::test::write_osm_pbf("osr_bidirectional_long_edge", kLongEdgeOsm),
      dir, {});

  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const l = osr::lookup{w, dir, cista::mmap::protection::READ};
  auto const params = osr::foot<false, osr::elevator_tracking>::parameters{};
  auto const from = osr::location{49.000000, 8.000500};
  auto const to = osr::location{49.080000, 8.001500};
  auto constexpr kLimit = std::chrono::seconds{7600};
  auto const route_with = [&](osr::routing_algorithm const algo) {
    return osr::route(params, w, l, osr::search_profile::kFoot, from, to,
                      kLimit, osr::direction::kForward,
                      /*max_match_distance=*/25.0, nullptr, nullptr, nullptr,
                      algo);
  };

  auto const dijkstra = route_with(osr::routing_algorithm::kDijkstra);
  ASSERT_TRUE(dijkstra.has_value());
  ASSERT_LE(dijkstra->duration_.count(), kLimit.count());

  auto const astar_bi = route_with(osr::routing_algorithm::kAStarBi);
  ASSERT_TRUE(astar_bi.has_value());
  EXPECT_EQ(dijkstra->cost_, astar_bi->cost_);
}

TEST(cost_budget, internal_edge_longer_than_half_the_limit) {
  auto const dir = fs::temp_directory_path() / "osr_bidirectional_u_shape_test";
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  osr::extract(
      false, osr::test::write_osm_pbf("osr_bidirectional_u_shape", kUShapeOsm),
      dir, {});

  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const l = osr::lookup{w, dir, cista::mmap::protection::READ};
  auto const params = osr::foot<false, osr::elevator_tracking>::parameters{};
  auto const from = osr::location{49.000050, 8.000300};
  auto const to = osr::location{49.000050, 8.004700};
  auto constexpr kLimit = std::chrono::seconds{9000};
  auto const route_with = [&](osr::routing_algorithm const algo) {
    return osr::route(params, w, l, osr::search_profile::kFoot, from, to,
                      kLimit, osr::direction::kForward,
                      /*max_match_distance=*/25.0, nullptr, nullptr, nullptr,
                      algo);
  };

  auto const dijkstra = route_with(osr::routing_algorithm::kDijkstra);
  ASSERT_TRUE(dijkstra.has_value());

  auto const astar_bi = route_with(osr::routing_algorithm::kAStarBi);
  ASSERT_TRUE(astar_bi.has_value());
  EXPECT_EQ(dijkstra->cost_, astar_bi->cost_);
}

TEST(cost_budget, bidirectional_competing_routes_asymmetric_roots) {
  using P = osr::foot<false, osr::elevator_tracking>;
  auto const dir = fs::temp_directory_path() / "osr_bidir_competing_routes";
  fs::create_directories(dir);
  osr::extract(false, osr::test::write_osm_pbf("osr_bidir_competing_routes", R"(
<osm version="0.6">
  <node id="1" lat="49" lon="7.999"/>
  <node id="2" lat="49" lon="8"/>
  <node id="3" lat="49.04" lon="8"/>
  <node id="4" lat="49.08" lon="8"/>
  <node id="5" lat="49.04" lon="8.04"/>
  <node id="6" lat="49.08" lon="8.001"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="footway"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="footway"/></way>
  <way id="4"><nd ref="2"/><nd ref="5"/><tag k="highway" v="footway"/></way>
  <way id="5"><nd ref="5"/><nd ref="4"/><tag k="highway" v="footway"/></way>
  <way id="6"><nd ref="4"/><nd ref="6"/><tag k="highway" v="footway"/></way>
</osm>)"),
               dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const a =
      P::node{w.get_node_idx(osr::osm_node_idx_t{2U}), osr::kNoLevel};
  auto const z =
      P::node{w.get_node_idx(osr::osm_node_idx_t{4U}), osr::kNoLevel};
  auto blocked = osr::bitvec<osr::node_idx_t>{w.n_nodes()};
  blocked.set(w.get_node_idx(osr::osm_node_idx_t{3U}));
  for (auto const reverse : {false, true}) {
    auto const start = reverse ? z : a;
    auto const goal = reverse ? a : z;
    auto const direction =
        reverse ? osr::direction::kBackward : osr::direction::kForward;
    for (auto const penalties : {std::pair{7U, 311U}, std::pair{6000U, 9000U},
                                 std::pair{9000U, 6000U}}) {
      auto const [start_cost, end_cost] = penalties;
      auto d = osr::dijkstra<P, false>{};
      auto sp = osr::search_params<P::parameters>{
          .w_ = &w,
          .max_ = 60000U,
          .dir_ = direction,
          .start_loc_ = osr::location{w.get_node_pos(start.n_).as_latlng()},
          .end_loc_ = osr::location{w.get_node_pos(goal.n_).as_latlng()}};
      d.reset(sp);
      d.add_start(P::label{start, start_cost}, osr::duration_t{3U});
      d.run();
      auto const expected = d.get_cost(goal) + end_cost;
      auto const duration =
          d.cost_.at(goal.get_key()).duration(goal) + osr::duration_t{11U};
      ASSERT_LT(expected, 60000U);
      ASSERT_GT(d.get_cost(goal) - start_cost,
                2U * osr::bidirectional<P>::kLongestNodeDistance);
      sp.blocked_ = &blocked;
      d.reset(sp);
      d.add_start(P::label{start, start_cost}, osr::duration_t{3U});
      d.run();
      ASSERT_GT(d.get_cost(goal) + end_cost, expected);
      ASSERT_LT(d.get_cost(goal) + end_cost, 60000U);
      sp.blocked_ = nullptr;
      for (auto const max :
           {expected - 1U, expected, expected + 1U, expected * 2U, 60000U}) {
        SCOPED_TRACE(testing::Message()
                     << "reverse=" << reverse << " roots=" << start_cost << ","
                     << end_cost << " max=" << max);
        sp.max_ = max;
        auto b = osr::bidirectional<P>{};
        b.reset(sp);
        ASSERT_TRUE(b.search_bounds_valid_);
        b.add_start(P::label{start, start_cost}, osr::duration_t{3U});
        b.add_end(P::label{goal, end_cost}, osr::duration_t{11U});
        b.run();
        auto const found = b.best_cost_ < max;
        EXPECT_EQ(found, expected < max);
        if (found) {
          EXPECT_EQ(b.best_cost_, expected);
          EXPECT_EQ(b.best_duration(), duration);
        }
      }
    }
  }
}

// A chain 1 - 2 - ... - 40 and, apart from it, 101 - 102 - 103 - 104: the
// search from 102 runs out of labels after a few nodes, and nothing the other
// search can reach is part of a route.
TEST(cost_budget, bidirectional_ends_when_one_search_is_exhausted) {
  using P = osr::foot<false, osr::elevator_tracking>;
  auto const dir = fs::temp_directory_path() / "osr_bidir_exhausted";
  fs::create_directories(dir);
  auto xml = std::string{"<osm version=\"0.6\">\n"};
  for (auto i = 1U; i <= 40U; ++i) {
    xml += fmt::format("  <node id=\"{}\" lat=\"{:.4f}\" lon=\"8\"/>\n", i,
                       49.0 + 0.001 * i);
  }
  for (auto i = 101U; i <= 104U; ++i) {
    xml += fmt::format("  <node id=\"{}\" lat=\"49\" lon=\"{:.4f}\"/>\n", i,
                       8.01 + 0.001 * (i - 100U));
  }
  for (auto const [first, last] : {std::pair{1U, 39U}, std::pair{101U, 103U}}) {
    for (auto i = first; i <= last; ++i) {
      xml += fmt::format(
          "  <way id=\"{}\"><nd ref=\"{}\"/><nd ref=\"{}\"/><tag "
          "k=\"highway\" v=\"footway\"/></way>\n",
          i, i, i + 1U);
    }
  }
  xml += "</osm>";
  osr::extract(false, osr::test::write_osm_pbf("osr_bidir_exhausted", xml), dir,
               {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const get_node = [&](std::uint64_t const osm_id) {
    return P::node{w.get_node_idx(osr::osm_node_idx_t{osm_id}), osr::kNoLevel};
  };
  auto const run = [&](P::node const start, P::node const goal,
                       osr::cost_t const max) {
    auto b = std::make_unique<osr::bidirectional<P>>();
    b->reset({.w_ = &w,
              .max_ = max,
              .dir_ = osr::direction::kForward,
              .start_loc_ = osr::location{w.get_node_pos(start.n_).as_latlng()},
              .end_loc_ = osr::location{w.get_node_pos(goal.n_).as_latlng()}});
    if (b->search_bounds_valid_) {
      b->add_start(P::label{start, 0U}, osr::duration_t{0U});
      b->add_end(P::label{goal, 0U}, osr::duration_t{0U});
      b->run();
    }
    return b;
  };

  // No route: the search along the chain ends long before the budget does.
  auto const apart = run(get_node(2U), get_node(102U), 60000U);
  EXPECT_TRUE(apart->has_no_route_);
  EXPECT_EQ(apart->best_cost_, osr::kInfeasible);
  EXPECT_TRUE(apart->cost1_.contains(get_node(2U).get_key()));
  EXPECT_FALSE(apart->cost1_.contains(get_node(39U).get_key()));

  // A route: found as before.
  auto const connected = run(get_node(2U), get_node(39U), 60000U);
  EXPECT_FALSE(connected->has_no_route_);
  EXPECT_NE(connected->best_cost_, osr::kInfeasible);

  // The same pair with a budget below the route: nothing is known.
  auto const cut = run(get_node(2U), get_node(39U), connected->best_cost_ / 2U);
  EXPECT_FALSE(cut->has_no_route_);
  EXPECT_EQ(cut->best_cost_, osr::kInfeasible);
}

// Wheelchair prices a meter at more than one cost unit, but the connector to a
// match 600 m away only costs its matching penalty (600): without the slack,
// the diameter check rejects a route within the cost cap.
TEST(cost_budget, bidirectional_far_matches_need_connector_slack) {
  using P = osr::foot<true, osr::elevator_tracking>;
  auto const dir = fs::temp_directory_path() / "osr_bidir_connector_slack";
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  osr::extract(false, osr::test::write_osm_pbf("osr_bidir_connector_slack", R"(
<osm version="0.6">
  <node id="1" lat="49" lon="8"/>
  <node id="2" lat="49" lon="8.0014"/>
  <node id="3" lat="49.001" lon="8"/>
  <node id="4" lat="49.001" lon="8.0014"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/></way>
  <way id="2"><nd ref="1"/><nd ref="3"/><tag k="highway" v="footway"/></way>
  <way id="3"><nd ref="2"/><nd ref="4"/><tag k="highway" v="footway"/></way>
</osm>)"),
               dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const params = P::parameters{};
  auto const a =
      P::node{w.get_node_idx(osr::osm_node_idx_t{1U}), osr::kNoLevel};
  auto const z =
      P::node{w.get_node_idx(osr::osm_node_idx_t{2U}), osr::kNoLevel};
  constexpr auto const kConnector = 600.0;
  constexpr auto const kConnectorCost = osr::cost_t{600U};
  auto const lng_offset =
      kConnector / geo::approx_distance_lng_degrees({49, 8});
  auto const from = osr::location{geo::latlng{49, 8 - lng_offset}};
  auto const to = osr::location{geo::latlng{49, 8.0014 + lng_offset}};
  auto const slack = static_cast<osr::cost_t>(std::ceil(
      P::lower_bound_heuristic(params, kConnector) - kConnector + 0.5));
  for (auto const reverse : {false, true}) {
    SCOPED_TRACE(testing::Message() << "reverse=" << reverse);
    auto const direction =
        reverse ? osr::direction::kBackward : osr::direction::kForward;
    auto const start = reverse ? z : a;
    auto const goal = reverse ? a : z;

    auto d = osr::dijkstra<P, false>{};
    auto sp =
        osr::search_params<P::parameters>{.profile_ = params,
                                          .w_ = &w,
                                          .max_ = 60000U,
                                          .dir_ = direction,
                                          .start_loc_ = reverse ? to : from,
                                          .end_loc_ = reverse ? from : to};
    d.reset(sp);
    d.add_start(P::label{start, kConnectorCost});
    d.run();
    auto const expected = d.get_cost(goal) + kConnectorCost;
    ASSERT_LT(expected, P::lower_bound_heuristic(
                            params, geo::distance(from.pos_, to.pos_)));

    sp.max_ = expected + 1U;
    auto b = osr::bidirectional<P>{};
    b.reset(sp);
    EXPECT_FALSE(b.search_bounds_valid_);

    b.reset(sp, slack, slack);
    ASSERT_TRUE(b.search_bounds_valid_);
    b.add_start(P::label{start, kConnectorCost});
    b.add_end(P::label{goal, kConnectorCost});
    b.run();
    EXPECT_EQ(expected, b.best_cost_);
  }
}

// Early stopping must preserve the generous search's preferred route,
// rejecting it if it exceeds the duration limit.
TEST(cost_budget, duration_stop_matches_generous_search) {
  auto const dir = fs::temp_directory_path() / "osr_duration_stop_test";
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  osr::extract(false, "test/miraustr.osm.pbf", dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  auto const l = osr::lookup{w, dir, cista::mmap::protection::READ};

  auto rng = std::mt19937{42U};
  auto random_node = std::uniform_int_distribution<osr::node_idx_t::value_t>{
      0U, w.n_nodes() - 1U};
  auto offset = std::uniform_real_distribution{-0.00015, 0.00015};
  auto const random_location = [&]() {
    auto pos = w.get_node_pos(osr::node_idx_t{random_node(rng)}).as_latlng();
    pos.lat_ += offset(rng);
    pos.lng_ += offset(rng);
    return osr::location{pos, osr::kNoLevel};
  };

  constexpr auto const kGenerousLimit = std::chrono::seconds{30000};
  auto const n_samples = osr::test::running_on_valgrind() ? 4U : 40U;
  auto n_found = 0U;
  auto n_too_slow = 0U;
  for (auto const profile :
       {osr::search_profile::kFoot, osr::search_profile::kBike,
        osr::search_profile::kCar}) {
    auto const params = osr::get_parameters(profile);
    for (auto sample = 0U; sample != n_samples; ++sample) {
      auto const from = random_location();
      auto to = std::vector<osr::location>(4U);
      std::generate(begin(to), end(to), random_location);
      auto const references = utl::to_vec(to, [&](osr::location const& target) {
        return osr::route(params, w, l, profile, from, target, kGenerousLimit,
                          osr::direction::kForward, 25.0, nullptr, nullptr,
                          nullptr, osr::routing_algorithm::kDijkstra);
      });
      for (auto const t : {60, 180, 420}) {
        auto const max_duration = std::chrono::seconds{t};
        auto const cap = osr::cost_search_limit(params, osr::duration_t{t});
        auto const many =
            osr::route(params, w, l, profile, from, to, max_duration,
                       osr::direction::kForward, 25.0);
        ASSERT_EQ(many.size(), to.size());
        for (auto i = 0U; i != to.size(); ++i) {
          SCOPED_TRACE(testing::Message() << "profile=" << osr::to_str(profile)
                                          << " sample=" << sample << " t=" << t
                                          << " destination=" << i);
          auto const& reference = references[i];
          auto const single =
              osr::route(params, w, l, profile, from, to[i], max_duration,
                         osr::direction::kForward, 25.0, nullptr, nullptr,
                         nullptr, osr::routing_algorithm::kDijkstra);
          auto const reference_fits =
              reference.has_value() &&
              static_cast<int>(reference->duration_.count()) <= t;
          for (auto const* p : {&single, &many[i]}) {
            if (p->has_value()) {
              ASSERT_TRUE(reference.has_value());
              EXPECT_EQ((*p)->cost_, reference->cost_);
              EXPECT_EQ((*p)->duration_, reference->duration_);
              EXPECT_TRUE(reference_fits);
            } else {
              EXPECT_FALSE(reference_fits && reference->cost_ < cap)
                  << "missing route with cost " << reference->cost_
                  << " below cap " << cap;
            }
          }
          n_found += single.has_value() ? 1U : 0U;
          n_too_slow += reference.has_value() && !reference_fits ? 1U : 0U;
        }
      }
    }
  }
  EXPECT_GT(n_found, n_samples * 5U / 2U);
  EXPECT_GT(n_too_slow, n_samples * 5U / 2U);
}

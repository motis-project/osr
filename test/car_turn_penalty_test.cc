#include "gtest/gtest.h"

#include <chrono>
#include <filesystem>
#include <optional>

#include "cista/mmap.h"

#include "utl/helpers/algorithm.h"

#include "osr/extract/extract.h"
#include "osr/location.h"
#include "osr/lookup.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profiles/car.h"
#include "osr/routing/route.h"
#include "osr/types.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace fs = std::filesystem;
using namespace osr;

// A block of 100 m x 100 m. The driver comes from the south (node 1) and wants
// to go to node 6 in Living Street, which allows only 10 km/h (all other
// streets: 30 km/h):
//
//   5 --24m-- 6 ------76m------ 3    Living Street (10 km/h)
//   |                           |
//   |                           |    100 m
//   |                           |
//   4 --------- 100m ---------- 2
//                               |
//                               1
//
//   straight on:      1 - 2 - 3 - 6      one turn (left in 3)
//   around the block: 1 - 2 - 4 - 5 - 6  three turns (left, right, right)
//
// Around the block is 6 s faster (24 m instead of 76 m in Living Street, but
// 100 m more at 30 km/h). Nobody would turn three times for that.
constexpr auto const kBlock = R"(
<osm version="0.6">
  <node id="1" lat="47.9980000" lon="9.0000000"/>
  <node id="2" lat="48.0000000" lon="9.0000000"/>
  <node id="3" lat="48.0008993" lon="9.0000000"/>
  <node id="4" lat="48.0000000" lon="8.9986559"/>
  <node id="5" lat="48.0008993" lon="8.9986559"/>
  <node id="6" lat="48.0008993" lon="8.9989785"/>
  <node id="7" lat="48.0020000" lon="8.9989785"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="residential"/><tag k="maxspeed" v="30"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="4"/>
    <tag k="highway" v="residential"/><tag k="maxspeed" v="30"/>
  </way>
  <way id="3">
    <nd ref="4"/><nd ref="5"/>
    <tag k="highway" v="residential"/><tag k="maxspeed" v="30"/>
  </way>
  <way id="4">
    <nd ref="3"/><nd ref="6"/><nd ref="5"/>
    <tag k="highway" v="living_street"/><tag k="maxspeed" v="10"/>
  </way>
  <way id="5">
    <nd ref="6"/><nd ref="7"/>
    <tag k="highway" v="footway"/>
  </way>
</osm>
)";

TEST(car_turn_penalty, one_turn_instead_of_three) {
  auto const dir = fs::temp_directory_path() / "osr_car_turn_penalty_test";
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  extract(false, osm::raw_reader{osr::test::xml_to_pbf(kBlock)}, dir, {});
  auto const w = ways{dir, cista::mmap::protection::READ};
  auto const l = lookup{w, dir, cista::mmap::protection::READ};

  auto const node = [&](std::uint64_t const id) {
    return w.find_node_idx(osm_node_idx_t{id}).value();
  };
  auto const from = location{{47.998, 9.0}, kNoLevel};
  auto const to = location{w.get_node_pos(node(6U)), kNoLevel};

  // Does the route go around the block (through node 4)? Same answer from both
  // search directions and both algorithms.
  auto const is_detour = [&](profile_parameters const& params) {
    auto result = std::optional<bool>{};
    for (auto const algo :
         {routing_algorithm::kDijkstra, routing_algorithm::kAStarBi}) {
      for (auto const search_dir :
           {direction::kForward, direction::kBackward}) {
        auto const is_fwd = search_dir == direction::kForward;
        auto const p =
            route(params, w, l, search_profile::kCar, is_fwd ? from : to,
                  is_fwd ? to : from, std::chrono::seconds{3600}, search_dir,
                  100.0, nullptr, nullptr, nullptr, algo);
        EXPECT_TRUE(p.has_value());
        if (!p.has_value()) {
          continue;
        }
        auto const x = utl::any_of(p->segments_, [&](path::segment const& s) {
          return s.from_ == node(4U) || s.to_ == node(4U);
        });
        EXPECT_EQ(result.value_or(x), x);
        result = x;
      }
    }
    return result;
  };

  // Default for the car: 5 s per turn.
  EXPECT_EQ(false, is_detour(get_parameters(search_profile::kCar)));

  // Without a turn penalty, only the driving time counts.
  EXPECT_EQ(true, is_detour(car::parameters{}));
}

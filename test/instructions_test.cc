#include "gtest/gtest.h"

#include <chrono>
#include <cmath>
#include <array>
#include <filesystem>
#include <iterator>
#include <map>
#include <memory>
#include <numbers>
#include <ostream>
#include <string>
#include <string_view>
#include <system_error>
#include <tuple>
#include <utility>

#include "fmt/format.h"

#include "osm/raw_reader.h"

#include "utl/enumerate.h"
#include "utl/for_each_bit_set.h"

#include "osr/extract/extract.h"
#include "osr/geojson.h"
#include "osr/lookup.h"
#include "osr/routing/instructions/instruction.h"
#include "osr/routing/instructions/junction.h"
#include "osr/routing/parameters.h"
#include "osr/routing/path.h"
#include "osr/routing/route.h"
#include "osr/ways.h"
#include "xml_to_pbf.h"

namespace fs = std::filesystem;
using namespace osr;

struct instructions_dataset {
  explicit instructions_dataset(fs::path const& dir)
      : w_{dir, cista::mmap::protection::READ},
        l_{w_, dir, cista::mmap::protection::READ} {}

  ways w_;
  lookup l_;
};

// One directory per test: tests may run in parallel processes.
fs::path make_instructions_dir() {
  auto const dir =
      fs::temp_directory_path() / "osr_instructions_test" /
      testing::UnitTest::GetInstance()->current_test_info()->name();
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  return dir;
}

std::unique_ptr<instructions_dataset> load_xml(std::string_view const osm) {
  auto const dir = make_instructions_dir();
  extract(false,
          osm::raw_reader{test::xml_to_pbf(
              fmt::format(R"(<osm version="0.6">{}</osm>)", osm))},
          dir, {});
  return std::make_unique<instructions_dataset>(dir);
}

// Lanes from left to right with their arrows, e.g. "left|straight;right", "-"
// if they are not known.
std::string get_turn_lanes(ways const& w,
                           way_idx_t const way,
                           direction const dir) {
  auto const lanes = w.get_turn_lanes(way, dir);
  if (lanes == turn_lanes_idx_t::invalid()) {
    return "-";
  }
  auto out = std::string{};
  for (auto const turns : w.turn_lanes_[lanes]) {
    out += out.empty() ? "" : "|";
    auto is_first = true;
    utl::for_each_set_bit(turns, [&](unsigned const bit) {
      fmt::format_to(std::back_inserter(out), "{}{}", is_first ? "" : ";",
                     to_str(static_cast<relative_direction>(bit + 1U)));
      is_first = false;
    });
  }
  return out;
}

// All instructions of the path except "none" with the OSM node of the junction
// where they are given, e.g. "turn right @3, destination". The node makes sure
// that an instruction is not only the right one but also at the right place.
// The lanes to use come last, e.g. "[xx.]" for the two left ones of three.
std::string get_instructions(instructions_dataset const& d,
                             geo::latlng const& from,
                             geo::latlng const& to,
                             search_profile const profile,
                             level_t const from_level = kNoLevel,
                             level_t const to_level = kNoLevel) {
  auto p = route(get_parameters(profile), d.w_, d.l_, profile,
                 {from, from_level}, {to, to_level}, std::chrono::seconds{3600},
                 direction::kForward, 250.0);
  if (!p.has_value()) {
    return "no route";
  }
  annotate_instructions(d.w_, *p);

  auto out = std::string{};
  for (auto const& s : p->segments_) {
    auto const& i = s.instruction_;
    if (i.maneuver_ == maneuver::kNone) {
      continue;
    }
    fmt::format_to(std::back_inserter(out), "{}{}", out.empty() ? "" : ", ",
                   to_str(i.maneuver_));
    if (i.vertical_direction_ != vertical_direction::kNone) {
      fmt::format_to(std::back_inserter(out), " {}",
                     to_str(i.vertical_direction_));
    }
    if (i.n_floors_ != 0U) {
      fmt::format_to(std::back_inserter(out), " {} floors", i.n_floors_);
    }
    if (i.direction_ != relative_direction::kNone) {
      fmt::format_to(std::back_inserter(out), " {}", to_str(i.direction_));
    }
    if (i.maneuver_ == maneuver::kExitRoundabout) {
      fmt::format_to(std::back_inserter(out), " {}", i.exit_number_);
    }
    if (i.street_ != string_idx_t::invalid()) {
      fmt::format_to(std::back_inserter(out), " {}",
                     d.w_.strings_[i.street_].view());
    }
    if (s.to_ != node_idx_t::invalid()) {
      fmt::format_to(std::back_inserter(out), " @{}",
                     to_idx(d.w_.node_to_osm_[s.to_]));
    }
    if (i.lanes_ != turn_lanes_idx_t::invalid()) {
      out += " [";
      for (auto l = 0U; l != d.w_.turn_lanes_[i.lanes_].size(); ++l) {
        out += ((i.valid_lanes_ >> l) & 1U) != 0U ? "x" : ".";
      }
      out += "]";
    }
  }
  return out;
}

// Main Street runs west -> east (nodes 1, 2, 3, 4, 5), Cross Street runs
// north -> south (6, 3, 7, 8) and crosses it in node 3. The side streets at 2,
// 4 and 7 make these nodes graph nodes. A block is ~150 m (~220 m north-south).
//
//              6
//      9       |       10
//      |       |       |
//  1 --2------ 3 ----- 4 -- 5
//              |
//              7 -- 11
//              |
//              8
std::string get_grid(std::string_view const main_tags,
                     std::string_view const cross_tags,
                     std::string_view const north_tags) {
  return fmt::format(R"(
  <node id="1" lat="48.000" lon="9.000"/>
  <node id="2" lat="48.000" lon="9.002"/>
  <node id="3" lat="48.000" lon="9.004"/>
  <node id="4" lat="48.000" lon="9.006"/>
  <node id="5" lat="48.000" lon="9.008"/>
  <node id="6" lat="48.004" lon="9.004"/>
  <node id="7" lat="47.998" lon="9.004"/>
  <node id="8" lat="47.996" lon="9.004"/>
  <node id="9" lat="48.002" lon="9.002"/>
  <node id="10" lat="48.002" lon="9.006"/>
  <node id="11" lat="47.998" lon="9.006"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="5"/>
    <tag k="name" v="Main Street"/>{}
  </way>
  <way id="2">
    <nd ref="6"/><nd ref="3"/><tag k="name" v="Cross Street"/>{}
  </way>
  <way id="3">
    <nd ref="3"/><nd ref="7"/><nd ref="8"/>
    <tag k="name" v="Cross Street"/>{}
  </way>
  <way id="4"><nd ref="2"/><nd ref="9"/><tag k="highway" v="service"/></way>
  <way id="5"><nd ref="4"/><nd ref="10"/><tag k="highway" v="service"/></way>
  <way id="6"><nd ref="7"/><nd ref="11"/><tag k="highway" v="service"/></way>)",
                     main_tags, north_tags, cross_tags);
}

constexpr auto const kResidential =
    std::string_view{R"(<tag k="highway" v="residential"/>)"};
constexpr auto const kTrunk =
    std::string_view{R"(<tag k="highway" v="trunk"/>)"};

// The turn from Main Street into Cross Street must be announced no matter how
// close the start and the destination are: also if the start segment ends or
// the destination segment starts at the junction.
TEST(instructions, first_and_last_turn) {
  auto const d = load_xml(get_grid(kResidential, kResidential, kResidential));
  auto const far_from = geo::latlng{48.0, 9.001};
  auto const near_from = geo::latlng{48.0, 9.003};
  auto const near_to = geo::latlng{47.999, 9.004};
  auto const far_to = geo::latlng{47.997, 9.004};
  for (auto const& from : {far_from, near_from}) {
    for (auto const& to : {near_to, far_to}) {
      EXPECT_EQ("turn right Cross Street @3, destination",
                get_instructions(*d, from, to, search_profile::kCar));
    }
  }
  // Same turn in the opposite direction.
  EXPECT_EQ("turn left Main Street @3, destination",
            get_instructions(*d, near_to, near_from, search_profile::kCar));
  // Straight on along Main Street: nothing to announce.
  EXPECT_EQ("destination", get_instructions(*d, near_from, {48.0, 9.005},
                                            search_profile::kCar));
}

// The GeoJSON of a path only has instructions if they are requested, so the
// output for everyone else stays as it is. Fields that have no meaning for a
// maneuver are left out (no street, exit or vertical direction for a turn).
TEST(instructions, geojson) {
  auto const d = load_xml(get_grid(kResidential, kResidential, kResidential));
  auto p = route(get_parameters(search_profile::kCar), d->w_, d->l_,
                 search_profile::kCar, {geo::latlng{48.0, 9.003}, kNoLevel},
                 {geo::latlng{47.999, 9.004}, kNoLevel},
                 std::chrono::seconds{3600}, direction::kForward, 250.0);
  ASSERT_TRUE(p.has_value());
  annotate_instructions(d->w_, *p);

  EXPECT_EQ(std::string::npos,
            to_featurecollection(d->w_, p).find("instruction"));
  EXPECT_EQ(std::string::npos,
            to_featurecollection(d->w_, p).find("Main Street"));
  auto const with_instructions = to_featurecollection(d->w_, p, true, true);
  EXPECT_NE(
      std::string::npos,
      with_instructions.find(
          R"("instruction":{"type":"turn","direction":"right","street":"Cross Street"})"));
  EXPECT_NE(std::string::npos,
            with_instructions.find(R"("instruction":{"type":"destination"})"));
  // Each segment also has the name of the street that it is on: Main Street
  // up to the turn, Cross Street behind it.
  EXPECT_NE(std::string::npos,
            with_instructions.find(
                R"("street":"Main Street","instruction":{"type":"turn")"));
  EXPECT_NE(
      std::string::npos,
      with_instructions.find(
          R"("street":"Cross Street","instruction":{"type":"destination"})"));
}

// Lifts have a vertical direction and a number of floors only if they are
// known.
TEST(instructions, geojson_elevator) {
  auto const d = load_xml(get_grid(kResidential, kResidential, kResidential));
  auto const known =
      to_json(d->w_, {.maneuver_ = maneuver::kElevator,
                      .vertical_direction_ = vertical_direction::kDown,
                      .n_floors_ = 2U});
  EXPECT_EQ("elevator", known.at("type").as_string());
  EXPECT_EQ("down", known.at("vertical_direction").as_string());
  EXPECT_EQ(2, known.at("floors").to_number<int>());
  EXPECT_EQ(3U, known.size());

  auto const unknown = to_json(d->w_, {.maneuver_ = maneuver::kElevator});
  EXPECT_EQ("elevator", unknown.at("type").as_string());
  EXPECT_EQ(1U, unknown.size());
}

// Lanes from left to right with their arrows and whether they lead to the
// destination. The road number is given for each segment if the road also has a
// name.
TEST(instructions, geojson_lanes_and_road_number) {
  auto const d = load_xml(R"(
  <node id="1" lat="48.0" lon="9.000"/>
  <node id="2" lat="48.0" lon="9.004"/>
  <node id="3" lat="48.0" lon="9.008"/>
  <node id="4" lat="47.997" lon="9.004"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><tag k="highway" v="primary"/>
    <tag k="name" v="Main Street"/><tag k="ref" v="B 26"/>
    <tag k="turn:lanes:forward" v="through|through;right"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="primary"/><tag k="name" v="Main Street"/>
  </way>
  <way id="3">
    <nd ref="2"/><nd ref="4"/>
    <tag k="highway" v="primary"/><tag k="ref" v="B 45"/>
  </way>)");
  auto p = route(get_parameters(search_profile::kCar), d->w_, d->l_,
                 search_profile::kCar, {geo::latlng{48.0, 9.001}, kNoLevel},
                 {geo::latlng{47.998, 9.004}, kNoLevel},
                 std::chrono::seconds{3600}, direction::kForward, 250.0);
  ASSERT_TRUE(p.has_value());
  annotate_instructions(d->w_, *p);

  auto const json = to_featurecollection(d->w_, p, true, true);
  EXPECT_NE(
      std::string::npos,
      json.find(
          R"("street":"Main Street","road_number":"B 26","instruction":{"type":"turn","direction":"right","street":"B 45","lanes":[{"directions":["straight"],"is_valid":false},{"directions":["straight","right"],"is_valid":true}]})"))
      << json;
  EXPECT_NE(
      std::string::npos,
      json.find(R"("street":"B 45","instruction":{"type":"destination"})"))
      << json;
}

// Main Street (1 - 2), then an unnamed slip road (2 - 3) of ~75 m or ~220 m to
// the right that ends in Side Street (3 - 4). The instruction names the street
// that the turn leads to: also if there is a short unnamed piece in between,
// but not if the named street only starts far behind the turn.
TEST(instructions, street_name_after_unnamed_way) {
  for (auto const& [lat, expected] :
       {std::pair{47.9993, "turn right Side Street @2, destination"},
        std::pair{47.9980, "turn right @2, destination"}}) {
    auto const d = load_xml(fmt::format(R"(
  <node id="1" lat="48.0" lon="9.000"/>
  <node id="2" lat="48.0" lon="9.004"/>
  <node id="3" lat="{0}" lon="9.004"/>
  <node id="4" lat="47.9960" lon="9.004"/>
  <node id="5" lat="48.0" lon="9.008"/>
  <node id="6" lat="{0}" lon="9.008"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><nd ref="5"/>
    <tag k="highway" v="residential"/><tag k="name" v="Main Street"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/>
  </way>
  <way id="3">
    <nd ref="3"/><nd ref="4"/>
    <tag k="highway" v="residential"/><tag k="name" v="Side Street"/>
  </way>
  <way id="4"><nd ref="3"/><nd ref="6"/><tag k="highway" v="service"/></way>)",
                                        lat));
    EXPECT_EQ(expected, get_instructions(*d, {48.0, 9.002}, {47.9965, 9.004},
                                         search_profile::kCar))
        << lat;
  }
}

// Tunnel Street comes from the north (1) and forks in node 2: 40 degrees to the
// left to node 3 and 35 degrees to the right to node 5. In node 3, the left
// branch joins the oneway Side Street (8 -> 3 -> 4), which goes on to the east,
// another 50 degrees to the left. `length` is the distance from 2 to 3 [m],
// `side` = -1 mirrors everything (left <-> right), `last_bearing` is the
// direction in which Side Street leaves node 3.
//
//             1
//             |
//             2 ---- 9 (only with extra::kFork)
//            / \
//           5   7 -- 10 (only with extra::kMiddle)
//                \
//                 3 --- 4
//
TEST(instructions, two_bends_in_a_row) {
  enum class extra { kNone, kFork, kMiddle, kTwoWay };
  auto const get = [](double const length, double const side,
                      double const last_bearing, extra const e) {
    auto const start = geo::latlng{48.002, 9.004};
    auto const fork = geo::latlng{48.0, 9.004};
    auto const move = [&](geo::latlng const& from, double const bearing,
                          double const distance) {
      auto const rad = bearing * std::numbers::pi / 180.0;
      return geo::latlng{
          from.lat() + distance * std::cos(rad) / 111200.0,
          from.lng() + side * distance * std::sin(rad) / 74400.0};
    };
    auto const join = move(fork, 140.0, length);
    auto const nodes =
        std::array{std::pair{1, start},
                   std::pair{2, fork},
                   std::pair{3, join},
                   std::pair{4, move(join, last_bearing, 300.0)},
                   std::pair{5, move(fork, 215.0, 100.0)},
                   std::pair{7, move(fork, 140.0, length / 2.0)},
                   std::pair{8, move(join, last_bearing + 180.0, 300.0)},
                   std::pair{9, move(fork, 90.0, 100.0)},
                   std::pair{10, move(fork, 100.0, 100.0)}};
    auto osm = std::string{};
    for (auto const& [id, pos] : nodes) {
      fmt::format_to(std::back_inserter(osm),
                     R"(<node id="{}" lat="{:.7f}" lon="{:.7f}"/>)", id,
                     pos.lat(), pos.lng());
    }
    constexpr auto const kTunnel =
        R"(<tag k="highway" v="primary"/><tag k="name" v="Tunnel Street"/>)";
    fmt::format_to(std::back_inserter(osm), R"(
  <way id="1"><nd ref="1"/><nd ref="2"/>{0}</way>
  <way id="2"><nd ref="2"/><nd ref="7"/><nd ref="3"/>{0}</way>
  <way id="3"><nd ref="2"/><nd ref="5"/>{0}</way>
  <way id="4">
    <nd ref="8"/><nd ref="3"/><nd ref="4"/><tag k="oneway" v="{1}"/>
    <tag k="highway" v="primary"/><tag k="name" v="Side Street"/>
  </way>)",
                   kTunnel, e == extra::kTwoWay ? "no" : "yes");
    if (e == extra::kFork) {
      osm += R"(
  <way id="5">
    <nd ref="2"/><nd ref="9"/>
    <tag k="highway" v="primary"/><tag k="name" v="Third Street"/>
  </way>)";
    } else if (e == extra::kMiddle) {
      osm += R"(
  <way id="6">
    <nd ref="7"/><nd ref="10"/><tag k="highway" v="service"/>
  </way>)";
    }
    auto const d = load_xml(osm);
    return get_instructions(*d, move(start, 180.0, 50.0),
                            move(join, last_bearing, 200.0),
                            search_profile::kCar);
  };

  // 40 + 50 degrees within 20 m: for the driver this is one turn to the left
  // into Side Street, not "stay left" and then "continue".
  EXPECT_EQ("turn left Side Street @2, destination",
            get(20.0, 1.0, 90.0, extra::kNone));
  EXPECT_EQ("turn right Side Street @2, destination",
            get(20.0, -1.0, 90.0, extra::kNone));

  // The same if a driveway starts between the two bends.
  EXPECT_EQ("turn left Side Street @2, destination",
            get(20.0, 1.0, 90.0, extra::kMiddle));

  // The second bend is 60 m behind the fork: two separate places.
  EXPECT_EQ("stay left Tunnel Street @2, turn left Side Street @3, destination",
            get(60.0, 1.0, 90.0, extra::kNone));

  // The second bend goes back to the right (S-curve, 40 - 40 degrees): in the
  // end, the direction is the same as before the fork. Nothing to decide in
  // node 3, so only the fork is announced.
  EXPECT_EQ("stay left Tunnel Street @2, destination",
            get(20.0, 1.0, 180.0, extra::kNone));

  // Side Street even turns back by 100 degrees (40 - 100 = -60). In the fork it
  // is still the left branch, "turn right" would be wrong there.
  EXPECT_EQ(
      "stay left Tunnel Street @2, turn right Side Street @3, destination",
      get(20.0, 1.0, 240.0, extra::kNone));

  // Third Street goes 90 degrees to the left in the fork: "turn left" would
  // send the driver into the wrong street.
  EXPECT_EQ(
      "turn slight_left Tunnel Street @2, turn left Side Street @3, "
      "destination",
      get(20.0, 1.0, 90.0, extra::kFork));

  // Side Street is open in both directions: in node 3, the driver has to decide
  // between left and right, so this is a turn of its own.
  EXPECT_EQ("stay left Tunnel Street @2, turn left Side Street @3, destination",
            get(20.0, 1.0, 90.0, extra::kTwoWay));
}

// Start and destination between the same two nodes: a single segment.
TEST(instructions, destination_in_the_same_block) {
  auto const d = load_xml(get_grid(kResidential, kResidential, kResidential));
  EXPECT_EQ("destination", get_instructions(*d, {48.0, 9.0025}, {48.0, 9.0035},
                                            search_profile::kCar));
}

// Arriving in node 3 from node 2 and leaving to node 2 again: the exit leg is
// the way the junction was entered on. It is always the first leg.
TEST(instructions, u_turn_on_the_same_way) {
  auto const d = load_xml(get_grid(kResidential, kResidential, kResidential));
  auto const main_street = d->w_.find_way(osm_way_idx_t{1});
  auto const n = d->w_.find_node_idx(osm_node_idx_t{3});
  ASSERT_TRUE(main_street.has_value());
  ASSERT_TRUE(n.has_value());
  auto const j = get_junction(d->w_, *main_street, direction::kForward, *n,
                              *main_street, direction::kBackward, mode::kCar);
  ASSERT_TRUE(j.has_value());
  EXPECT_EQ(0U, j->exit_);

  // The same through a path: annotate_instructions() sees way 1 forward, then
  // way 1 backward.
  auto p = path{};
  p.segments_.resize(2U);
  for (auto& s : p.segments_) {
    s.way_ = *main_street;
    s.mode_ = mode::kCar;
  }
  p.segments_[0].to_ = *n;
  p.segments_[1].from_ = *n;
  p.segments_[1].is_reverse_ = true;
  annotate_instructions(d->w_, p);
  EXPECT_EQ((instruction{maneuver::kTurn, relative_direction::kTurnAround}),
            p.segments_[0].instruction_);
}

// A leg in the wrong direction of a oneway is no possible exit, neither for
// cars nor for trucks. Cross Street north of node 3 leads into the junction:
// with oneway=yes as it is drawn from 6 to 3, with oneway=-1 away from it.
TEST(instructions, oneway_legs) {
  for (auto const& [oneway, can_exit] :
       {std::pair{"yes", false}, std::pair{"-1", true}}) {
    auto const d = load_xml(get_grid(
        kResidential, kResidential,
        fmt::format(R"({}<tag k="oneway" v="{}"/>)", kResidential, oneway)));
    auto const main_street = d->w_.find_way(osm_way_idx_t{1});
    auto const north = d->w_.find_way(osm_way_idx_t{2});
    auto const n = d->w_.find_node_idx(osm_node_idx_t{3});
    for (auto const m : {mode::kCar, mode::kHgv}) {
      auto const j = get_junction(d->w_, *main_street, direction::kForward, *n,
                                  *main_street, direction::kForward, m);
      ASSERT_TRUE(j.has_value());
      // u-turn, north (left), straight on (exit), south (right)
      ASSERT_EQ(4U, j->legs_.size());
      EXPECT_EQ(2U, j->exit_);
      EXPECT_EQ(*north, j->legs_[1].way_);
      EXPECT_EQ(can_exit, j->legs_[1].can_exit_);
      EXPECT_TRUE(j->legs_[3].can_exit_);
    }
  }
}

// only_right_turn from Main Street into Cross Street (south): the turn is the
// only legal way to go on. It still has to be announced because the driver sees
// the other streets, too ("continue" would mean straight on).
TEST(instructions, turn_restriction) {
  auto const d = load_xml(get_grid(kResidential, kResidential, kResidential) +
                          R"(
  <relation id="1">
    <member type="way" ref="1" role="from"/>
    <member type="node" ref="3" role="via"/>
    <member type="way" ref="3" role="to"/>
    <tag k="type" v="restriction"/><tag k="restriction" v="only_right_turn"/>
  </relation>)");
  EXPECT_EQ("turn right Cross Street @3, destination",
            get_instructions(*d, {48.0, 9.001}, {47.997, 9.004},
                             search_profile::kCar));
}

// Two-way trunk roads have normal junctions: 90 degrees are a turn, not "stay
// right" like at a motorway fork.
TEST(instructions, turn_at_two_way_trunk_junction) {
  auto const from = geo::latlng{48.0, 9.001};
  auto const to = geo::latlng{47.997, 9.004};
  // trunk x trunk
  EXPECT_EQ("turn right Cross Street @3, destination",
            get_instructions(*load_xml(get_grid(kTrunk, kTrunk, kTrunk)), from,
                             to, search_profile::kCar));
  // Only the trunk road to the south, nothing else is a trunk road.
  EXPECT_EQ("turn right Cross Street @3, destination",
            get_instructions(*load_xml(get_grid(kTrunk, kTrunk, kResidential)),
                             from, to, search_profile::kCar));
}

// A slip road (2 - 4) leaves a trunk road (1 - 2 - 3) to the right. It is a
// ramp if the trunk road has separate directions (oneway) like a motorway, but
// a normal turn if it is a two-way road.
TEST(instructions, trunk_slip_road) {
  for (auto const& [oneway, expected] :
       {std::pair{"yes", "ramp_off right @2, destination"},
        std::pair{"no", "turn slight_right @2, destination"}}) {
    auto const d = load_xml(fmt::format(R"(
  <node id="1" lat="48.0000" lon="9.000"/>
  <node id="2" lat="48.0000" lon="9.004"/>
  <node id="3" lat="48.0000" lon="9.012"/>
  <node id="4" lat="47.9980" lon="9.009"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="trunk"/><tag k="oneway" v="{}"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="4"/>
    <tag k="highway" v="trunk_link"/><tag k="oneway" v="yes"/>
  </way>)",
                                        oneway));
    EXPECT_EQ(expected, get_instructions(*d, {48.0, 9.002}, {47.999, 9.0065},
                                         search_profile::kCar))
        << oneway;
  }
}

// The oneway trunk road B 1 (1 - 2 - 3) runs to the east. A ramp (2 - 4 - 5)
// leaves it to the right and ends in node 5 on the two-way road B 2, which runs
// north -> south (6 - 5 - 7). The ramp has the numbers of both roads ("B 1;B
// 2"). Both instructions name the road that the ramp leads to, not the ramp
// itself.
//  - merge: the ramp has almost the direction of B 2 when it gets there. There
//    is only one way to go on, but B 2 is a new road: "ramp_on". It is on the
//    left because the traffic on B 2 comes from there.
//  - junction: the ramp ends at a right angle, a normal turn.
// The ramp itself bends in node 4 (55 degrees when merging): no other street
// there, so there is nothing to announce.
TEST(instructions, ramp_to_another_road) {
  for (auto const& [name, ramp, expected] :
       {std::tuple{"merge",
                   R"(<node id="4" lat="47.99969" lon="9.00526"/>
                      <node id="5" lat="47.99882" lon="9.00561"/>
                      <node id="6" lat="48.00300" lon="9.00561"/>
                      <node id="7" lat="47.99500" lon="9.00561"/>)",
                   "ramp_off right B 2 @2, ramp_on left B 2 @5, destination"},
        std::tuple{"junction",
                   R"(<node id="4" lat="47.99880" lon="9.00526"/>
                      <node id="5" lat="47.99880" lon="9.00661"/>
                      <node id="6" lat="48.00300" lon="9.00661"/>
                      <node id="7" lat="47.99500" lon="9.00661"/>)",
                   "ramp_off right B 2 @2, turn right B 2 @5, destination"}}) {
    auto const d = load_xml(fmt::format(R"(
  <node id="1" lat="48.0000" lon="9.000"/>
  <node id="2" lat="48.0000" lon="9.004"/>
  <node id="3" lat="48.0000" lon="9.012"/>
  {}
  <way id="1">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><tag k="highway" v="trunk"/>
    <tag k="ref" v="B 1"/><tag k="oneway" v="yes"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="4"/><nd ref="5"/><tag k="highway" v="trunk_link"/>
    <tag k="ref" v="B 1;B 2"/><tag k="oneway" v="yes"/>
  </way>
  <way id="3">
    <nd ref="6"/><nd ref="5"/><nd ref="7"/>
    <tag k="highway" v="primary"/><tag k="ref" v="B 2"/>
  </way>)",
                                        ramp));
    auto const b2 =
        d->w_.get_node_pos(d->w_.get_node_idx(osm_node_idx_t{5})).as_latlng();
    EXPECT_EQ(expected, get_instructions(*d, {48.0, 9.002}, {47.9965, b2.lng()},
                                         search_profile::kCar))
        << name;
  }
}

// A footway (nodes 1 - 5) crosses a street in node 3. Named streets of every
// class that is more than a path are announced.
TEST(instructions, crossing) {
  auto const get = [](std::string_view const highway) {
    return get_instructions(*load_xml(fmt::format(R"(
  <node id="1" lat="48.003" lon="9.004"/>
  <node id="2" lat="48.001" lon="9.004"/>
  <node id="3" lat="48.000" lon="9.004"/>
  <node id="4" lat="47.999" lon="9.004"/>
  <node id="5" lat="47.997" lon="9.004"/>
  <node id="6" lat="48.000" lon="9.000"/>
  <node id="7" lat="48.000" lon="9.008"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="5"/>
    <tag k="highway" v="footway"/>
  </way>
  <way id="2">
    <nd ref="6"/><nd ref="3"/><nd ref="7"/>
    <tag k="highway" v="{}"/><tag k="name" v="Main Street"/>
  </way>)",
                                                  highway)),
                            {48.002, 9.004}, {47.998, 9.004},
                            search_profile::kFoot);
  };
  for (auto const& highway :
       {"secondary", "tertiary", "unclassified", "residential", "living_street",
        "pedestrian", "service"}) {
    EXPECT_EQ("crossing Main Street @3, destination", get(highway)) << highway;
  }
  EXPECT_EQ("destination", get("path"));
}

// Footway 1 - 2, stairs 2 - 3 - 4 - 5 with a 90 degree bend in 3, footway
// 5 - 6. The side paths at 3 and 4 split the stairs into three segments: still
// announced once, also at the bend. The incline tag tells the direction of the
// stairs, drawn from 2 to 5.
//
//  7
//  |
//  3 == 4 == 5 -- 6
//  ||   |
//  2    8
//  |
//  1
TEST(instructions, stairs_with_intermediate_nodes) {
  auto const from = geo::latlng{48.0005, 9.0};
  auto const to = geo::latlng{48.0012, 9.0011};
  for (auto const& [incline, forward, backward] :
       {std::tuple{"up", "up", "down"}, std::tuple{"down", "down", "up"}}) {
    auto const d = load_xml(fmt::format(R"(
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0010" lon="9.0000"/>
  <node id="3" lat="48.0012" lon="9.0000"/>
  <node id="4" lat="48.0012" lon="9.0003"/>
  <node id="5" lat="48.0012" lon="9.0006"/>
  <node id="6" lat="48.0012" lon="9.0016"/>
  <node id="7" lat="48.0022" lon="9.0000"/>
  <node id="8" lat="48.0002" lon="9.0003"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/></way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/><nd ref="4"/><nd ref="5"/>
    <tag k="highway" v="steps"/><tag k="incline" v="{}"/>
  </way>
  <way id="3"><nd ref="5"/><nd ref="6"/><tag k="highway" v="footway"/></way>
  <way id="4"><nd ref="3"/><nd ref="7"/><tag k="highway" v="footway"/></way>
  <way id="5"><nd ref="4"/><nd ref="8"/><tag k="highway" v="footway"/></way>)",
                                        incline));
    EXPECT_EQ(fmt::format("stairs {} straight @2, destination", forward),
              get_instructions(*d, from, to, search_profile::kFoot));
    EXPECT_EQ(fmt::format("stairs {} straight @5, destination", backward),
              get_instructions(*d, to, from, search_profile::kFoot));
  }
}

level_t to_level(std::string_view const level) {
  return level.empty() ? kNoLevel : level_t{std::stof(std::string{level})};
}

std::string get_level_tag(std::string_view const level) {
  return level.empty() ? std::string{}
                       : fmt::format(R"(<tag k="level" v="{}"/>)", level);
}

// Footway 1 - 2, stairs 2 - 3 (drawn from 2 to 3), footway 3 - 4.
//
// Up or down comes from the incline tag. Without the tag it comes from the
// levels of the footways at both ends, a footway without level is at street
// level. If that does not tell it either, the stairs are announced without up
// or down: the direction they are drawn in says nothing.
TEST(instructions, stairs_up_or_down) {
  for (auto const& [incline, a, stairs, b, forward, backward] :
       {std::tuple{"up", "", "", "", "stairs up", "stairs down"},
        std::tuple{"down", "", "", "", "stairs down", "stairs up"},
        std::tuple{"", "", "", "", "stairs", "stairs"},
        std::tuple{"", "0", "", "0", "stairs", "stairs"},
        std::tuple{"", "0", "0;-1", "-1", "stairs down", "stairs up"},
        std::tuple{"", "1", "1;2", "2", "stairs up", "stairs down"},
        std::tuple{"", "1", "", "2", "stairs up", "stairs down"},
        std::tuple{"", "", "0;-1", "-1", "stairs down", "stairs up"},
        std::tuple{"up", "0", "0;-1", "-1", "stairs up", "stairs down"}}) {
    auto const has_incline = !std::string_view{incline}.empty();
    auto const d = load_xml(fmt::format(
        R"(
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010"/>
  <node id="3" lat="48.0000" lon="9.0011"/>
  <node id="4" lat="48.0000" lon="9.0020"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/>{}
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/><tag k="highway" v="steps"/>{}{}
  </way>
  <way id="3">
    <nd ref="3"/><nd ref="4"/><tag k="highway" v="footway"/>{}
  </way>)",
        get_level_tag(a),
        has_incline ? fmt::format(R"(<tag k="incline" v="{}"/>)", incline) : "",
        get_level_tag(stairs), get_level_tag(b)));
    auto const west = geo::latlng{48.0, 9.0005};
    auto const east = geo::latlng{48.0, 9.0015};
    EXPECT_EQ(fmt::format("{} straight @2, destination", forward),
              get_instructions(*d, west, east, search_profile::kFoot,
                               to_level(a), to_level(b)))
        << incline << ": " << a << " -> " << b;
    EXPECT_EQ(fmt::format("{} straight @3, destination", backward),
              get_instructions(*d, east, west, search_profile::kFoot,
                               to_level(b), to_level(a)))
        << incline << ": " << b << " -> " << a;
  }

  // The path ends on the stairs: the level behind them is not known, so there
  // is no up or down either.
  auto const d = load_xml(R"(
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010"/>
  <node id="3" lat="48.0000" lon="9.0020"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="footway"/><tag k="level" v="1"/>
  </way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="steps"/></way>)");
  EXPECT_EQ("stairs straight @2, destination",
            get_instructions(*d, {48.0, 9.0005}, {48.0, 9.0015},
                             search_profile::kFoot, level_t{1.0F}));
}

// Stairs 2 - 3 - 4 that consist of two ways, a side path at 3. They are
// announced again in the middle only if it is known that they change from up to
// down or the other way round. If the incline of a part is missing it is taken
// as the same stairs.
TEST(instructions, stairs_of_two_ways) {
  for (auto const& [a, b, expected] :
       {std::tuple{"up", "up", "stairs up straight @2, destination"},
        std::tuple{"up", "down",
                   "stairs up straight @2, stairs down straight @3, "
                   "destination"},
        std::tuple{"up", "", "stairs up straight @2, destination"},
        std::tuple{"", "up", "stairs straight @2, destination"},
        std::tuple{"", "", "stairs straight @2, destination"}}) {
    auto const get_incline_tag = [](std::string_view const incline) {
      return incline.empty()
                 ? std::string{}
                 : fmt::format(R"(<tag k="incline" v="{}"/>)", incline);
    };
    auto const d = load_xml(fmt::format(
        R"(
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010"/>
  <node id="3" lat="48.0000" lon="9.0011"/>
  <node id="4" lat="48.0000" lon="9.0012"/>
  <node id="5" lat="48.0000" lon="9.0020"/>
  <node id="6" lat="48.0010" lon="9.0011"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/></way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/><tag k="highway" v="steps"/>{}
  </way>
  <way id="3">
    <nd ref="3"/><nd ref="4"/><tag k="highway" v="steps"/>{}
  </way>
  <way id="4"><nd ref="4"/><nd ref="5"/><tag k="highway" v="footway"/></way>
  <way id="5"><nd ref="3"/><nd ref="6"/><tag k="highway" v="footway"/></way>)",
        get_incline_tag(a), get_incline_tag(b)));
    EXPECT_EQ(expected, get_instructions(*d, {48.0, 9.0005}, {48.0, 9.0016},
                                         search_profile::kFoot))
        << a << ", " << b;
  }
}

// Footway 1 - 2, lift in node 2, footway 2 - 3 - 4 that starts with a 90 degree
// turn in the lift. The side path at 3 makes it a graph node, the one at 2
// makes the turn a real one that is announced if the lift is not used.
//
//       4
//       |
//       3 -- 5
//       |
//  1 -- 2 (lift)
//       |
//       6
//
// The levels of the two footways tell whether the lift is used and where it
// goes, a footway without level is at street level. If no footway has a level,
// the lift is announced without direction. If both have the same level, the
// path only passes the lift: the turn is announced instead. The number of
// floors is only needed if the lift has more than two stops, and only known
// between whole levels.
TEST(instructions, elevator) {
  for (auto const& [lift, a, b, forward, backward] :
       {std::tuple{"-1;0", "0", "-1", "elevator down", "elevator up"},
        std::tuple{"0;3", "0", "3", "elevator up", "elevator down"},
        std::tuple{"0;1;3", "1", "3", "elevator up 2 floors",
                   "elevator down 2 floors"},
        std::tuple{"-1;0;1", "", "-1", "elevator down 1 floors",
                   "elevator up 1 floors"},
        std::tuple{"0;1;1.5", "0", "1.5", "elevator up", "elevator down"},
        std::tuple{"-1;0", "", "-1", "elevator down", "elevator up"},
        std::tuple{"", "", "1", "elevator up", "elevator down"},
        std::tuple{"-1;0", "", "", "elevator", "elevator"},
        std::tuple{"-1;0;1", "", "", "elevator", "elevator"},
        std::tuple{"", "", "", "elevator", "elevator"},
        std::tuple{"-1;0", "-1", "-1", "turn left", "turn right"},
        std::tuple{"-1;0", "", "0", "turn left", "turn right"}}) {
    auto const d = load_xml(fmt::format(
        R"(
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010">
    <tag k="highway" v="elevator"/><tag k="wheelchair" v="yes"/>{}
  </node>
  <node id="3" lat="48.0005" lon="9.0010"/>
  <node id="4" lat="48.0010" lon="9.0010"/>
  <node id="5" lat="48.0005" lon="9.0020"/>
  <node id="6" lat="47.9995" lon="9.0010"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/>{}
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/><nd ref="4"/><tag k="highway" v="footway"/>{}
  </way>
  <way id="3">
    <nd ref="3"/><nd ref="5"/><tag k="highway" v="footway"/>{}
  </way>
  <way id="4">
    <nd ref="2"/><nd ref="6"/><tag k="highway" v="footway"/>{}
  </way>)",
        get_level_tag(lift), get_level_tag(a), get_level_tag(b),
        get_level_tag(b), get_level_tag(b)));
    auto const west = geo::latlng{48.0, 9.0005};
    for (auto const profile :
         {search_profile::kFoot, search_profile::kWheelchair}) {
      // The destination is once right behind the lift and once after node 3.
      for (auto const& north :
           {geo::latlng{48.0002, 9.001}, geo::latlng{48.0008, 9.001}}) {
        EXPECT_EQ(fmt::format("{} @2, destination", forward),
                  get_instructions(*d, west, north, profile, to_level(a),
                                   to_level(b)))
            << lift << ": " << a << " -> " << b;
        EXPECT_EQ(fmt::format("{} @2, destination", backward),
                  get_instructions(*d, north, west, profile, to_level(b),
                                   to_level(a)))
            << lift << ": " << b << " -> " << a;
      }
    }
  }
}

// Lift drawn as an area (2 - 3 - 4 - 5). The footways end at two of its
// corners, the router changes the level in the first node of the area.
// Announced once where the path reaches the area, without any turns inside.
// This must not depend on which corner is the first node.
//
//        5 -- 4 -- 6 (east)
//        |    |
//  1 --- 2 -- 3
//  (west)
//
// The second case is a lift with three stops. The third case is a lift without
// level tag: the levels of the footways count, not the missing one of the lift.
TEST(instructions, elevator_area) {
  for (auto const& [lift, west_level, east_level, forward, backward] :
       {std::tuple{"-1;0", "0", "-1", "elevator down", "elevator up"},
        std::tuple{"-2;-1;0", "0", "-2", "elevator down 2 floors",
                   "elevator up 2 floors"},
        std::tuple{"", "", "1", "elevator up", "elevator down"}}) {
    for (auto const& area : {R"(<nd ref="2"/><nd ref="3"/><nd ref="4"/>
                                <nd ref="5"/><nd ref="2"/>)",
                             R"(<nd ref="3"/><nd ref="4"/><nd ref="5"/>
                                <nd ref="2"/><nd ref="3"/>)",
                             R"(<nd ref="4"/><nd ref="5"/><nd ref="2"/>
                                <nd ref="3"/><nd ref="4"/>)",
                             R"(<nd ref="5"/><nd ref="2"/><nd ref="3"/>
                                <nd ref="4"/><nd ref="5"/>)"}) {
      auto const d = load_xml(fmt::format(
          R"(
  <node id="1" lat="48.00000" lon="9.00000"/>
  <node id="2" lat="48.00000" lon="9.00100"/>
  <node id="3" lat="48.00000" lon="9.00103"/>
  <node id="4" lat="48.00002" lon="9.00103"/>
  <node id="5" lat="48.00002" lon="9.00100"/>
  <node id="6" lat="48.00002" lon="9.00200"/>
  <way id="1">
    {}
    <tag k="highway" v="elevator"/><tag k="wheelchair" v="yes"/>{}
  </way>
  <way id="2">
    <nd ref="1"/><nd ref="2"/><tag k="highway" v="footway"/>{}
  </way>
  <way id="3">
    <nd ref="4"/><nd ref="6"/><tag k="highway" v="footway"/>{}
  </way>)",
          area, get_level_tag(lift), get_level_tag(west_level),
          get_level_tag(east_level)));
      auto const west = geo::latlng{48.0, 9.0005};
      auto const east = geo::latlng{48.00002, 9.0015};
      EXPECT_EQ(fmt::format("{} @2, destination", forward),
                get_instructions(*d, west, east, search_profile::kWheelchair,
                                 to_level(west_level), to_level(east_level)))
          << area;
      EXPECT_EQ(fmt::format("{} @4, destination", backward),
                get_instructions(*d, east, west, search_profile::kWheelchair,
                                 to_level(east_level), to_level(west_level)))
          << area;
    }
  }
}

// The corridor 2 - 3 to the lift (node 3) is on both levels and drawn only
// once. The path goes to the lift and back through the same corridor: this is a
// ride from level 2 to level 0 and not a U-turn.
//
//            3 (lift)
//            |
//  1 ------- 2 ------- 4
//  (level 2)   (level 0)
TEST(instructions, elevator_with_corridor_on_two_levels) {
  auto const d = load_xml(R"(
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010"/>
  <node id="3" lat="48.0002" lon="9.0010">
    <tag k="highway" v="elevator"/><tag k="level" v="0;2"/>
    <tag k="wheelchair" v="yes"/>
  </node>
  <node id="4" lat="48.0000" lon="9.0020"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="footway"/><tag k="level" v="2"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="footway"/><tag k="level" v="0;2"/>
  </way>
  <way id="3">
    <nd ref="2"/><nd ref="4"/>
    <tag k="highway" v="footway"/><tag k="level" v="0"/>
  </way>)");
  EXPECT_EQ("turn left @2, elevator down @3, turn left @2, destination",
            get_instructions(*d, {48.0, 9.0005}, {48.0, 9.0015},
                             search_profile::kWheelchair, level_t{2.0F},
                             level_t{0.0F}));
}

// Stairs (2 - 3) from level 0 end at a lift on level -1 (node 3), the footway
// on level -1 goes on behind it. Whoever takes the stairs only passes the lift.
TEST(instructions, elevator_next_to_stairs) {
  auto const d = load_xml(R"(
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010"/>
  <node id="3" lat="48.0000" lon="9.0011">
    <tag k="highway" v="elevator"/><tag k="level" v="-1;0"/>
  </node>
  <node id="4" lat="48.0000" lon="9.0020"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="footway"/><tag k="level" v="0"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="steps"/><tag k="level" v="-1;0"/>
    <tag k="incline" v="down"/>
  </way>
  <way id="3">
    <nd ref="3"/><nd ref="4"/>
    <tag k="highway" v="footway"/><tag k="level" v="-1"/>
  </way>)");
  auto const west = geo::latlng{48.0, 9.0005};
  auto const east = geo::latlng{48.0, 9.0016};
  EXPECT_EQ("stairs down straight @2, destination",
            get_instructions(*d, west, east, search_profile::kFoot,
                             level_t{0.0F}, level_t{-1.0F}));
  EXPECT_EQ("stairs up straight @3, destination",
            get_instructions(*d, east, west, search_profile::kFoot,
                             level_t{-1.0F}, level_t{0.0F}));
}

// Roundabout 2 - 3 - 4 - 5 (counterclockwise) with arms to the west, south,
// east and north, and a driveway (11 - 12) between south and east. Every street
// that cars may enter counts, so coming from the west these are the exits 1
// (south), 2 (driveway), 3 (east) and 4 (north). The numbers are the same if
// the start is on the arm right before the roundabout.
TEST(instructions, roundabout_exit_number) {
  auto const d = load_xml(R"(
  <node id="1" lat="48.00000" lon="8.9960"/>
  <node id="2" lat="48.00000" lon="8.9995"/>
  <node id="3" lat="47.99967" lon="9.0000"/>
  <node id="4" lat="48.00000" lon="9.0005"/>
  <node id="5" lat="48.00033" lon="9.0000"/>
  <node id="6" lat="47.99600" lon="9.0000"/>
  <node id="7" lat="48.00000" lon="9.0040"/>
  <node id="8" lat="48.00400" lon="9.0000"/>
  <node id="9" lat="48.00000" lon="8.9980"/>
  <node id="10" lat="48.00100" lon="8.9980"/>
  <node id="11" lat="47.99984" lon="9.00025"/>
  <node id="12" lat="47.99700" lon="9.0030"/>
  <way id="1">
    <nd ref="2"/><nd ref="3"/><nd ref="11"/><nd ref="4"/><nd ref="5"/>
    <nd ref="2"/>
    <tag k="highway" v="secondary"/><tag k="junction" v="roundabout"/>
  </way>
  <way id="2">
    <nd ref="1"/><nd ref="9"/><nd ref="2"/>
    <tag k="highway" v="secondary"/><tag k="name" v="West"/>
  </way>
  <way id="3">
    <nd ref="3"/><nd ref="6"/>
    <tag k="highway" v="secondary"/><tag k="name" v="South"/>
  </way>
  <way id="4">
    <nd ref="4"/><nd ref="7"/>
    <tag k="highway" v="secondary"/><tag k="name" v="East"/>
  </way>
  <way id="5">
    <nd ref="5"/><nd ref="8"/>
    <tag k="highway" v="secondary"/><tag k="name" v="North"/>
  </way>
  <way id="6"><nd ref="9"/><nd ref="10"/><tag k="highway" v="service"/></way>
  <way id="7">
    <nd ref="11"/><nd ref="12"/>
    <tag k="highway" v="service"/><tag k="service" v="driveway"/>
  </way>)");
  auto const get = [&](double const from_lng, geo::latlng const& to) {
    return get_instructions(*d, {48.0, from_lng}, to, search_profile::kCar);
  };
  for (auto const from_lng : {8.997, 8.999}) {
    EXPECT_EQ("enter_roundabout @2, exit_roundabout 1 South @3, destination",
              get(from_lng, {47.997, 9.0}));
    EXPECT_EQ("enter_roundabout @2, exit_roundabout 3 East @4, destination",
              get(from_lng, {48.0, 9.003}));
    EXPECT_EQ("enter_roundabout @2, exit_roundabout 4 North @5, destination",
              get(from_lng, {48.003, 9.0}));
    EXPECT_EQ("enter_roundabout @2, exit_roundabout 2 @11, destination",
              get(from_lng, {47.998, 9.002}));
  }
}

// All lanes of a road from left to right, each with its arrows. A lane without
// an arrow (empty, "none", "merge_to_left") goes straight on.
TEST(instructions, turn_lanes) {
  // forward / backward lanes of a road with the given tags
  auto const get_lanes = [](std::string_view const tags) {
    auto const d = load_xml(fmt::format(R"(
  <node id="1" lat="48.0" lon="9.000"/>
  <node id="2" lat="48.0" lon="9.004"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="primary"/>{}
  </way>)",
                                        tags));
    return fmt::format(
        "{} / {}", get_turn_lanes(d->w_, way_idx_t{0U}, direction::kForward),
        get_turn_lanes(d->w_, way_idx_t{0U}, direction::kBackward));
  };
  auto const tag = [](std::string_view const key, std::string_view const val) {
    return fmt::format(R"(<tag k="turn:lanes{}" v="{}"/>)", key, val);
  };
  auto const access = [](std::string_view const key,
                         std::string_view const val) {
    return fmt::format(R"(<tag k="{}" v="{}"/>)", key, val);
  };

  EXPECT_EQ("- / -", get_lanes(""));
  EXPECT_EQ("left / -", get_lanes(tag("", "left")));
  EXPECT_EQ("left|straight / -", get_lanes(tag("", "left|")));
  EXPECT_EQ("straight|straight / -", get_lanes(tag("", "none|merge_to_left")));

  // Every arrow of OSM, several arrows on one lane.
  EXPECT_EQ(
      "turn_around|sharp_left|left|slight_left;straight|slight_right|"
      "right;sharp_right / -",
      get_lanes(tag("",
                    "reverse|sharp_left|left|slight_left;through|"
                    "slight_right|right;sharp_right")));

  // Two-way road: each direction has its own lanes.
  EXPECT_EQ("straight / right",
            get_lanes(tag(":forward", "through") + tag(":backward", "right")));
  EXPECT_EQ("- / left|right", get_lanes(tag(":backward", "left|right")));

  // The lane in the middle that both directions use to turn left is the
  // leftmost one for both of them, a lane to turn right (left-hand traffic) the
  // rightmost one.
  EXPECT_EQ("left|straight|straight / left|right",
            get_lanes(tag(":forward", "through|through") +
                      tag(":backward", "right") + tag(":both_ways", "left")));
  EXPECT_EQ("straight|right / right",
            get_lanes(tag(":forward", "through") + tag(":both_ways", "right")));

  // Lanes only for buses or bicycles are left out: "the right lane" is the
  // right one of those for cars.
  EXPECT_EQ("left|straight / -",
            get_lanes(tag("", "left|through|through") +
                      access("bus:lanes", "yes|yes|designated")));
  EXPECT_EQ("left|right / -",
            get_lanes(tag("", "left|through|right") +
                      access("bicycle:lanes", "|designated|")));
  for (auto const key :
       {"access:lanes", "vehicle:lanes", "motor_vehicle:lanes"}) {
    for (auto const closed : {"no", "bus", "psv"}) {
      EXPECT_EQ("left|straight / -",
                get_lanes(tag("", "left|through|through") +
                          access(key, fmt::format("yes||{}", closed))));
    }
  }
  EXPECT_EQ("- / -",
            get_lanes(tag("", "through") + access("psv:lanes", "designated")));
  // Only the lanes in the same direction.
  EXPECT_EQ(
      "left / left|right",
      get_lanes(tag(":forward", "left|right") + tag(":backward", "left|right") +
                access("bus:lanes:forward", "|designated")));
  // Lists of different length: unclear which lane is closed.
  EXPECT_EQ("left|right / -", get_lanes(tag("", "left|right") +
                                        access("bus:lanes", "||designated")));

  // 16 lanes are possible, a longer list is a mistake in the data.
  auto const n_lanes = [&](std::size_t const n) {
    auto x = std::string{"left"};
    for (auto i = std::size_t{1U}; i != n; ++i) {
      x += "|left";
    }
    return x;
  };
  EXPECT_EQ(n_lanes(16U) + " / -", get_lanes(tag("", n_lanes(16U))));
  EXPECT_EQ("- / -", get_lanes(tag("", n_lanes(17U))));
}

// Main Street goes north to the crossroads in node 2. All other streets there
// are closed for cars: the one straight on is a oneway street in the opposite
// direction, the one to the right is a pedestrian zone. So the only way is to
// the left, but the driver still has to turn there: "continue" would send them
// into the oneway street.
TEST(instructions, turn_without_choice) {
  auto const get = [](std::string_view const left_street,
                      std::string_view const closed_streets) {
    auto const d = load_xml(fmt::format(R"(
  <node id="1" lat="47.998" lon="9.000"/>
  <node id="2" lat="48.000" lon="9.000"/>
  <node id="3" lat="48.000" lon="8.996"/>
  <node id="4" lat="48.002" lon="9.000"/>
  <node id="5" lat="48.000" lon="9.004"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="residential"/><tag k="name" v="Main Street"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="residential"/><tag k="name" v="{}"/>
  </way>{})",
                                        left_street, closed_streets));
    return get_instructions(*d, {47.9985, 9.0}, {48.0, 8.997},
                            search_profile::kCar);
  };
  constexpr auto const kClosedStreets = R"(
  <way id="3">
    <nd ref="4"/><nd ref="2"/><tag k="oneway" v="yes"/>
    <tag k="highway" v="residential"/><tag k="name" v="Main Street"/>
  </way>
  <way id="4">
    <nd ref="2"/><nd ref="5"/>
    <tag k="highway" v="pedestrian"/><tag k="name" v="Left Street"/>
  </way>)";

  EXPECT_EQ("turn left Left Street @2, destination",
            get("Left Street", kClosedStreets));

  // The street keeps its name: the driver just follows it.
  EXPECT_EQ("destination", get("Main Street", kClosedStreets));

  // No other street at all: a bend in the road, even if the name changes.
  EXPECT_EQ("destination", get("Left Street", ""));
}

// Side Street goes north and ends in node 2 at Main Street, a oneway street
// that continues 40 degrees to the right. There is no other way and it is only
// a slight bend, so the arrows on the lanes decide if this is announced.
TEST(instructions, slight_bend_onto_another_street) {
  auto const get = [](std::string_view const side_street_lanes,
                      std::string_view const main_street_lanes) {
    auto const d = load_xml(fmt::format(R"(
  <node id="1" lat="47.998" lon="9.0000"/>
  <node id="2" lat="48.000" lon="9.0000"/>
  <node id="3" lat="47.998" lon="8.9975"/>
  <node id="4" lat="48.002" lon="9.0025"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><tag k="oneway" v="yes"/>
    <tag k="highway" v="secondary"/><tag k="name" v="Side Street"/>
    <tag k="turn:lanes" v="{}"/>
  </way>
  <way id="2">
    <nd ref="3"/><nd ref="2"/><nd ref="4"/><tag k="oneway" v="yes"/>
    <tag k="highway" v="secondary"/><tag k="name" v="Main Street"/>
    <tag k="turn:lanes" v="{}"/>
  </way>)",
                                        side_street_lanes, main_street_lanes));
    return get_instructions(*d, {47.9985, 9.0}, {48.0015, 9.001875},
                            search_profile::kCar);
  };

  // All lanes of Side Street are only for turning right, so both can be used
  // ("[xx]").
  EXPECT_EQ("turn right Main Street @2 [xx], destination",
            get("right|right", "through|through"));

  // The lane also goes straight on: the driver just follows the road.
  EXPECT_EQ("destination", get("through;right", "through|through"));

  // Main Street has lanes to turn right as well, but only next to others: they
  // are for the next junction, the turn in node 2 is still a turn.
  EXPECT_EQ("turn right Main Street @2 [xx], destination",
            get("right|right", "through|right"));

  // Only lanes to turn right in both streets: it is the same turn lane that
  // continues, the turn itself comes later.
  EXPECT_EQ("destination", get("right|right", "right|right"));
}

// Main Street has separate roads for both directions: eastbound 1 - 2 - 5,
// westbound 6 - 3 - 4, with a link of ~13 m in between (2 - 3). In node 3, the
// only way is to the left, since the road from the right is a oneway street
// that ends there. Both turns together are one U-turn.
TEST(instructions, u_turn_without_choice_at_the_second_turn) {
  auto const d = load_xml(R"(
  <node id="1" lat="48.00000" lon="9.000"/>
  <node id="2" lat="48.00000" lon="9.004"/>
  <node id="3" lat="48.00012" lon="9.004"/>
  <node id="4" lat="48.00012" lon="9.000"/>
  <node id="5" lat="48.00000" lon="9.008"/>
  <node id="6" lat="48.00012" lon="9.008"/>
  <way id="1">
    <nd ref="1"/><nd ref="2"/><nd ref="5"/><tag k="oneway" v="yes"/>
    <tag k="highway" v="secondary"/><tag k="name" v="Main Street"/>
  </way>
  <way id="2">
    <nd ref="2"/><nd ref="3"/><tag k="highway" v="secondary"/>
  </way>
  <way id="3">
    <nd ref="6"/><nd ref="3"/><nd ref="4"/><tag k="oneway" v="yes"/>
    <tag k="highway" v="secondary"/><tag k="name" v="Main Street"/>
  </way>)");
  EXPECT_EQ("turn turn_around @2, destination",
            get_instructions(*d, {47.99999, 9.002}, {48.00013, 9.001},
                             search_profile::kCar));
}

// A road from the west ends in node 2, the streets E0, E1, ... start there. An
// angle > 0 is a street to the left, 0 is straight on. The marks behind the
// instruction are the lanes to use, from left to right.
TEST(instructions, valid_lanes) {
  struct street {
    double angle_;
    bool is_oneway_to_junction_{false};
  };
  auto const get = [](std::string_view const lanes,
                      std::vector<street> const& streets, std::size_t const to,
                      search_profile const profile = search_profile::kCar,
                      bool const is_split = true) {
    constexpr auto const kHub = geo::latlng{48.0, 9.0};
    auto const move = [&](double const angle, double const distance) {
      auto const rad = angle * std::numbers::pi / 180.0;
      return geo::latlng{kHub.lat() + distance * std::sin(rad) / 111200.0,
                         kHub.lng() + distance * std::cos(rad) / 74400.0};
    };
    auto const node = [](std::size_t const id, geo::latlng const& pos) {
      return fmt::format(R"(<node id="{}" lat="{:.7f}" lon="{:.7f}"/>)", id,
                         pos.lat(), pos.lng());
    };
    auto osm = node(1U, move(180.0, 300.0)) + node(2U, kHub);
    for (auto const [i, x] : utl::enumerate(streets)) {
      osm += node(10U + i, move(x.angle_, 300.0));
    }
    osm += fmt::format(
        R"(<way id="1"><nd ref="1"/><nd ref="2"/>{}
             <tag k="highway" v="primary"/><tag k="name" v="Main"/>
             <tag k="turn:lanes:forward" v="{}"/></way>)",
        is_split ? "" : R"(<nd ref="10"/>)", lanes);
    for (auto const [i, x] : utl::enumerate(streets)) {
      if (i != 0U || is_split) {
        osm += fmt::format(
            R"(<way id="{0}"><nd ref="{1}"/><nd ref="{2}"/>
                 <tag k="highway" v="primary"/><tag k="name" v="E{3}"/>
                 <tag k="oneway" v="{4}"/></way>)",
            10U + i, x.is_oneway_to_junction_ ? 10U + i : 2U,
            x.is_oneway_to_junction_ ? 2U : 10U + i, i,
            x.is_oneway_to_junction_ ? "yes" : "no");
      }
    }
    return get_instructions(*load_xml(osm), move(180.0, 200.0),
                            move(streets[to].angle_, 200.0), profile);
  };

  // Crossroads: each arrow has its street.
  auto const crossroads = std::vector<street>{{90.0}, {0.0}, {-90.0}};
  EXPECT_EQ("turn left E0 @2 [x...], destination",
            get("left|through|through|right", crossroads, 0U));
  EXPECT_EQ("turn right E2 @2 [...x], destination",
            get("left|through|through|right", crossroads, 2U));
  // A lane can have several arrows.
  EXPECT_EQ("turn left E0 @2 [xx.], destination",
            get("left|left;through|through;right", crossroads, 0U));
  EXPECT_EQ("turn right E2 @2 [..x], destination",
            get("left|left;through|through;right", crossroads, 2U));

  // Lanes for a U-turn are not for the turn to the left.
  EXPECT_EQ("turn left E0 @2 [.x.], destination",
            get("reverse|left|through;right", crossroads, 0U));
  EXPECT_EQ("turn left E0 @2 [x.], destination",
            get("reverse;left|through;right", crossroads, 0U));

  // Fork: no lane has an arrow to the left. The left branch is "through", since
  // the two arrows belong to the two branches in the same order.
  auto const fork = std::vector<street>{{20.0}, {-20.0}};
  EXPECT_EQ("turn slight_left E0 @2 [x..], destination",
            get("through|slight_right|slight_right", fork, 0U));
  EXPECT_EQ("turn slight_right E1 @2 [.xx], destination",
            get("through|slight_right|slight_right", fork, 1U));

  // The same with a lane for U-turns, which does not belong to any branch.
  EXPECT_EQ("turn slight_left E0 @2 [.x.], destination",
            get("reverse|through|slight_right", fork, 0U));

  // The street to the right only comes behind this junction: three arrows but
  // two streets. The arrow to the left is still clear.
  auto const no_right = std::vector<street>{{90.0}, {0.0}};
  EXPECT_EQ("turn left E0 @2 [x..], destination",
            get("left|through|right", no_right, 0U));
  // Two streets to the left but one arrow: it is not clear which one is meant.
  // The arrow to the right is.
  auto const two_left = std::vector<street>{{120.0}, {60.0}, {0.0}, {-90.0}};
  EXPECT_EQ("turn left E0 @2, destination",
            get("left|through|right", two_left, 0U));
  EXPECT_EQ("turn left E1 @2, destination",
            get("left|through|right", two_left, 1U));
  EXPECT_EQ("turn right E3 @2 [..x], destination",
            get("left|through|right", two_left, 3U));

  // Two arrows and two streets, but they do not fit: turning left from the lane
  // "through" is wrong. The arrows are for another junction.
  EXPECT_EQ("turn left E0 @2, destination", get("through|right", no_right, 0U));

  // Main Street goes on behind the junction and still has these lanes: they are
  // for the next junction.
  EXPECT_EQ("turn right E1 @2, destination",
            get("left|through|right", {{0.0}, {-90.0}}, 1U,
                search_profile::kCar, false));

  // Only one street can be entered: no decision, all lanes lead there.
  EXPECT_EQ("turn right E1 @2, destination",
            get("left|right", {{90.0, true}, {-90.0}}, 1U));

  // Lanes are for cars: a cyclist should not go to the left lane of a big road.
  EXPECT_EQ("turn left E0 @2, destination",
            get("left|through|right", crossroads, 0U, search_profile::kBike));
  EXPECT_EQ("turn left E0 @2, destination",
            get("left|through|right", crossroads, 0U, search_profile::kFoot));
}

// Lanes and road numbers are only stored for the few roads that have them. Each
// road has to get its own ones although the import changes the order of the
// roads: the ways are listed from east to west, i.e. against the final order.
TEST(instructions, lanes_and_road_numbers_of_each_road) {
  auto const d = load_xml(R"(
  <node id="1" lat="48.0" lon="9.000"/>
  <node id="2" lat="48.0" lon="9.010"/>
  <node id="3" lat="48.0" lon="9.020"/>
  <node id="4" lat="48.0" lon="9.030"/>
  <node id="5" lat="48.0" lon="9.040"/>
  <way id="1">
    <nd ref="4"/><nd ref="5"/>
    <tag k="highway" v="primary"/><tag k="name" v="A"/><tag k="ref" v="B 26"/>
    <tag k="turn:lanes" v="left|right"/>
  </way>
  <way id="2">
    <nd ref="3"/><nd ref="4"/>
    <tag k="highway" v="primary"/><tag k="name" v="B"/>
  </way>
  <way id="3">
    <nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="primary"/><tag k="ref" v="B 45"/>
    <tag k="turn:lanes" v="through"/>
  </way>
  <way id="4">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="primary"/><tag k="name" v="D"/>
    <tag k="ref" v="B 26;B 45"/><tag k="turn:lanes:backward" v="left|right"/>
  </way>)");
  auto const& w = d->w_;
  auto const get = [&](std::uint64_t const osm_way) {
    auto const way = w.find_way(osm_way_idx_t{osm_way});
    return way.has_value()
               ? fmt::format("{}, {}, {} / {}",
                             w.strings_[w.way_names_[*way]].view(),
                             w.get_road_number(*way).value_or("-"),
                             get_turn_lanes(w, *way, direction::kForward),
                             get_turn_lanes(w, *way, direction::kBackward))
               : "not found";
  };
  EXPECT_EQ("A, B 26, left|right / -", get(1U));
  EXPECT_EQ("B, -, - / -", get(2U));
  // Without a name, the number is the name: it is not stored twice.
  EXPECT_EQ("B 45, -, straight / -", get(3U));
  EXPECT_EQ("D, B 26;B 45, - / left|right", get(4U));

  // Roads with the same lanes share one list.
  EXPECT_EQ(2U, w.turn_lanes_.size());
  EXPECT_EQ(3U, w.way_turn_lanes_.size());
  EXPECT_EQ(2U, w.way_road_numbers_.size());
}

struct route_case {
  friend std::ostream& operator<<(std::ostream& out, route_case const& c) {
    return out << c.dataset_ << ": " << c.name_;
  }

  std::string_view dataset_, name_;
  geo::latlng from_, to_;
  search_profile profile_;
  std::string_view expected_;
};

// Cases of the same map file share the imported data. The directory is named
// after the first test that needs it, so it is unique among parallel processes.
instructions_dataset const& get_dataset(std::string_view const name) {
  static auto datasets =
      std::map<std::string_view, std::unique_ptr<instructions_dataset>>{};
  auto& d = datasets[name];
  if (d == nullptr) {
    auto const dir = make_instructions_dir();
    extract(false, fs::path{"test"} / fmt::format("{}.osm.pbf", name), dir, {});
    d = std::make_unique<instructions_dataset>(dir);
  }
  return *d;
}

std::string get_case_name(testing::TestParamInfo<route_case> const& info) {
  return std::string{info.param.name_};
}

// Routes on real map data. Each number after @ is the OSM node of the junction:
// https://www.openstreetmap.org/node/<number>
struct instruction_routes : public testing::TestWithParam<route_case> {};

TEST_P(instruction_routes, check) {
  auto const& c = GetParam();
  EXPECT_EQ(c.expected_, get_instructions(get_dataset(c.dataset_), c.from_,
                                          c.to_, c.profile_));
}

// Residential streets: single turns, several turns in a row and stairs with
// their direction. No instruction if the route goes straight on at the
// intersection (intersection_continue).
INSTANTIATE_TEST_SUITE_P(
    darmstadt_komponistenviertel,
    instruction_routes,
    testing::Values(
        route_case{"darmstadt-komponistenviertel",
                   "intersection_right_turn",
                   {49.883621, 8.677029},
                   {49.885453, 8.678910},
                   search_profile::kFoot,
                   "turn right Richard-Wagner-Weg @25236004, destination"},
        route_case{"darmstadt-komponistenviertel",
                   "intersection_left_turn",
                   {49.884520, 8.675994},
                   {49.884308, 8.674567},
                   search_profile::kFoot,
                   "turn left Heinz-Heim-Weg @25236006, destination"},
        route_case{"darmstadt-komponistenviertel",
                   "intersection_continue",
                   {49.883621, 8.677029},
                   {49.884755, 8.675667},
                   search_profile::kFoot,
                   "destination"},
        route_case{
            "darmstadt-komponistenviertel",
            "intersection_composition_1",
            {49.882061, 8.679368},
            {49.883765, 8.679143},
            search_profile::kCar,
            "turn left Schumannstraße @25236001, turn left Schumannstraße "
            "@25235996, turn left Mozartweg @25235998, destination"},
        route_case{
            "darmstadt-komponistenviertel",
            "intersection_composition_2",
            {49.880222, 8.673360},
            {49.886988, 8.677882},
            search_profile::kCar,
            "turn left Weberweg @235770773, turn right Richard-Wagner-Weg "
            "@235770333, turn left Graupnerweg @235720310, destination"},
        route_case{"darmstadt-komponistenviertel",
                   "stairs_left",
                   {49.885332, 8.683277},
                   {49.884391, 8.683106},
                   search_profile::kFoot,
                   "stairs up left @312432095, destination"},
        route_case{"darmstadt-komponistenviertel",
                   "stairs_right",
                   {49.884593, 8.681981},
                   {49.884391, 8.683106},
                   search_profile::kFoot,
                   "stairs up right @312432095, destination"},
        route_case{"darmstadt-komponistenviertel",
                   "stairs_down",
                   {49.884459, 8.683079},
                   {49.885269, 8.683191},
                   search_profile::kFoot,
                   "stairs down straight @312432133, turn right Mozartweg "
                   "@312432095, destination"},
        route_case{"darmstadt-komponistenviertel",
                   "stairs_down_and_up",
                   {49.884459, 8.683079},
                   {49.884479, 8.682549},
                   search_profile::kFoot,
                   "stairs down straight @312432133, turn left Mozartweg "
                   "@312432095, stairs up left @316314749, destination"}),
    get_case_name);

// Turns at intersections where traffic islands split the streets into several
// ways: one turn for each change of the street.
INSTANTIATE_TEST_SUITE_P(
    darmstadt_spessartring,
    instruction_routes,
    testing::Values(
        route_case{"darmstadt-spessartring",
                   "turning_at_crossing_islands_1",
                   {49.879340, 8.670534},
                   {49.874378, 8.669650},
                   search_profile::kCar,
                   "turn left Spessartring @382764655, turn right "
                   "Landgraf-Georg-Straße @1629782894 [.x], destination"},
        route_case{"darmstadt-spessartring",
                   "turning_at_crossing_islands_2",
                   {49.879340, 8.670534},
                   {49.875606, 8.671822},
                   search_profile::kCar,
                   "turn left Spessartring @382764655, turn left Erbacher "
                   "Straße @491039400, destination"},
        route_case{"darmstadt-spessartring",
                   "turning_at_crossing_islands_3",
                   {49.877715, 8.670733},
                   {49.876699, 8.671016},
                   search_profile::kCar,
                   "turn left Olbrichweg @616534, destination"}),
    get_case_name);

// Streets that fork into one way per direction before an intersection.
INSTANTIATE_TEST_SUITE_P(
    darmstadt_schloss,
    instruction_routes,
    testing::Values(
        route_case{"darmstadt-schloss",
                   "intersection_with_turn_lanes_1",
                   {49.873222, 8.657689},
                   {49.874557, 8.655040},
                   search_profile::kCar,
                   "turn left Zeughausstraße @301225283, destination"},
        route_case{"darmstadt-schloss",
                   "intersection_with_turn_lanes_2",
                   {49.873222, 8.657689},
                   {49.874872, 8.657660},
                   search_profile::kCar,
                   "turn right Alexanderstraße @365579193 [..x], destination"},
        route_case{
            "darmstadt-schloss",
            "intersection_with_turn_lanes_3",
            {49.872399, 8.657116},
            {49.873199, 8.658650},
            search_profile::kCar,
            "stay right Landgraf-Georg-Straße @257104775 [xx.], destination"}),
    get_case_name);

// Right-hand traffic. Every exit that cars may enter counts, also driveways and
// the oneway street that starts and ends at the roundabout: number 2 passes
// both of them and leaves at the third exit.
INSTANTIATE_TEST_SUITE_P(
    biarritz_roundabouts,
    instruction_routes,
    testing::Values(
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_1",
                   {43.464649, -1.500705},
                   {43.464307, -1.499042},
                   search_profile::kCar,
                   "enter_roundabout @752043824, exit_roundabout 1 Rue du "
                   "Colonel Melville Lynch @752043946, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_2",
                   {43.464704, -1.500571},
                   {43.466150, -1.498909},
                   search_profile::kCar,
                   "enter_roundabout @752043824, exit_roundabout 3 Rue du "
                   "Colonel Melville Lynch @752043954, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_3",
                   {43.465854, -1.499014},
                   {43.467168, -1.497453},
                   search_profile::kCar,
                   "enter_roundabout @752043978, exit_roundabout 1 Route de "
                   "Maignon @752043917, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_4",
                   {43.465854, -1.499014},
                   {43.468324, -1.496590},
                   search_profile::kCar,
                   "enter_roundabout @752043978, exit_roundabout 2 Rue de "
                   "Lestandau @752043952, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_5",
                   {43.467066, -1.498535},
                   {43.468600, -1.497593},
                   search_profile::kCar,
                   "enter_roundabout @752043978, exit_roundabout 3 Avenue de "
                   "Maignon @752044008, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_6",
                   {43.467066, -1.498535},
                   {43.468177, -1.498202},
                   search_profile::kCar,
                   "enter_roundabout @752043978, exit_roundabout 4 @752043947, "
                   "destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_7",
                   {43.466305, -1.496255},
                   {43.466355, -1.493485},
                   search_profile::kCar,
                   "enter_roundabout @253934914, exit_roundabout 2 Avenue du 8 "
                   "Mai 1945 @253934921, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_8",
                   {43.466305, -1.496255},
                   {43.464434, -1.495487},
                   search_profile::kCar,
                   "enter_roundabout @253934914, exit_roundabout 1 Avenue du 8 "
                   "Mai 1945 @1827546146, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_9",
                   {43.466305, -1.496255},
                   {43.467010, -1.494456},
                   search_profile::kCar,
                   "enter_roundabout @253934914, exit_roundabout 3 Boulevard "
                   "d'Aritxague @476312933, destination"},
        route_case{"biarritz-roundabouts",
                   "right_hand_roundabout_10",
                   {43.463749, -1.495617},
                   {43.463359, -1.495574},
                   search_profile::kCar,
                   "enter_roundabout @7626717329, exit_roundabout 4 Avenue du "
                   "8 Mai 1945 @4936526048, destination"}),
    get_case_name);

// The same for left-hand traffic: roundabouts are clockwise.
INSTANTIATE_TEST_SUITE_P(
    milton_keynes_roundabouts,
    instruction_routes,
    testing::Values(route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_1",
                               {52.039355, -0.777293},
                               {52.041241, -0.775971},
                               search_profile::kCar,
                               "enter_roundabout @5498527329, exit_roundabout "
                               "1 V6 Grafton Street @4217102692, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_2",
                               {52.039355, -0.777293},
                               {52.040781, -0.772361},
                               search_profile::kCar,
                               "enter_roundabout @5498527329, exit_roundabout "
                               "2 H5 Portway @7173336455, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_3",
                               {52.039355, -0.777293},
                               {52.038901, -0.773495},
                               search_profile::kCar,
                               "enter_roundabout @5498527329, exit_roundabout "
                               "3 V6 Grafton Gate @10604637, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_4",
                               {52.039355, -0.777293},
                               {52.039494, -0.775935},
                               search_profile::kCar,
                               "enter_roundabout @5498527329, exit_roundabout "
                               "4 H5 Portway @10310126, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_5",
                               {52.040373, -0.774083},
                               {52.043005, -0.766908},
                               search_profile::kCar,
                               "enter_roundabout @4370749432, exit_roundabout "
                               "2 H5 Portway @360013009, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_6",
                               {52.040385, -0.773960},
                               {52.042544, -0.769590},
                               search_profile::kCar,
                               "enter_roundabout @4370749432, exit_roundabout "
                               "1 Hampstead Gate @4370749433, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_7",
                               {52.038365, -0.779735},
                               {52.036358, -0.784769},
                               search_profile::kCar,
                               "enter_roundabout @10310096, exit_roundabout 2 "
                               "H5 Portway @10310088, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_8",
                               {52.038365, -0.779735},
                               {52.038702, -0.784437},
                               search_profile::kCar,
                               "enter_roundabout @10310096, exit_roundabout 3 "
                               "@10310086, destination"},
                    route_case{"milton-keynes-roundabouts",
                               "left_hand_roundabout_9",
                               {52.038365, -0.779735},
                               {52.036112, -0.779488},
                               search_profile::kCar,
                               "enter_roundabout @10310096, exit_roundabout 1 "
                               "@10310095, destination"}),
    get_case_name);

// Motorway interchange: ramps, forks ("stay") and motorway exits. Staying on
// the motorway where others exit is not announced (motorway_through).
INSTANTIATE_TEST_SUITE_P(
    frankfurter_kreuz,
    instruction_routes,
    testing::Values(
        route_case{"frankfurter-kreuz",
                   "motorway_through",
                   {50.032260, 8.594256},
                   {50.066828, 8.611193},
                   search_profile::kCar,
                   "destination"},
        route_case{"frankfurter-kreuz",
                   "motorway_ramp_off_1",
                   {50.032260, 8.594256},
                   {50.052147, 8.615371},
                   search_profile::kCar,
                   "ramp_off right @480638 [...xx], stay right @221411261 "
                   "[.x], destination"},
        route_case{"frankfurter-kreuz",
                   "motorway_ramp_off_2",
                   {50.032260, 8.594256},
                   {50.053402, 8.604830},
                   search_profile::kCar,
                   "ramp_off right @480638 [...xx], stay left @221411261 [x.], "
                   "destination"},
        route_case{"frankfurter-kreuz",
                   "motorway_ramp_off_and_on",
                   {50.032260, 8.594256},
                   {50.053246, 8.573831},
                   search_profile::kCar,
                   "ramp_off right A 3 @480638 [...xx], stay left A 3 "
                   "@221411261 [x.], stay right A 3 @458655 [..x], stay left A "
                   "3 @458914 [x.], stay left A 3 @30249929 [x..], ramp_on "
                   "left A 3 @508215, destination"},
        route_case{"frankfurter-kreuz",
                   "motorway_ramp_on_1",
                   {50.057919, 8.597273},
                   {50.040185, 8.597645},
                   search_profile::kCar,
                   "ramp_off right A 5 @519536, ramp_on left A 5 @467348, "
                   "destination"},
        route_case{"frankfurter-kreuz",
                   "motorway_ramp_on_2",
                   {50.057919, 8.597273},
                   {50.060940, 8.608270},
                   search_profile::kCar,
                   "ramp_off right A 5 @519539 [..x], ramp_on left A 5 "
                   "@480652, destination"},
        route_case{"frankfurter-kreuz",
                   "motorway_through_2",
                   {50.057919, 8.597273},
                   {50.056508, 8.612084},
                   search_profile::kCar,
                   "destination"},
        route_case{
            "frankfurter-kreuz",
            "motorway_through_on_off_with_roundabout",
            {50.059822, 8.607222},
            {50.057735, 8.600300},
            search_profile::kCar,
            "stay right Unterschweinstiege @458729 [..x], stay right "
            "Unterschweinstiege @30249929 [.xx], stay right Unterschweinstiege "
            "@519392 [.x], stay left Unterschweinstiege @218412901 [x.], "
            "enter_roundabout @218404454, exit_roundabout 2 B 43 @11421479387, "
            "ramp_on left B 43 @519532 [xx], destination"},
        route_case{"frankfurter-kreuz",
                   "motorway_off_on_2",
                   {50.053755, 8.584175},
                   {50.043621, 8.599317},
                   search_profile::kCar,
                   "ramp_off right A 5 @30249931 [...x], stay right A 5 "
                   "@458991 [.x], ramp_on left A 5 @465668, destination"},
        route_case{
            "frankfurter-kreuz",
            "motorway_u_turn",
            {50.047443, 8.601199},
            {50.036800, 8.596481},
            search_profile::kCar,
            "ramp_on left A 5 @465668, ramp_off right L 3262 @466026 [...xx], "
            "stay left L 3262 @525752 [x.], stay right L 3262 @458443 [.x], "
            "stay right @525770 [.x], stay left @615974 [x.], destination"}),
    get_case_name);

// Clip of the Hamburg extract. Large intersections with separate ways for the
// turn lanes, u-turn over a short connection between the two directions of a
// street (composite_u_turn_1), two flights of stairs in a row that are
// announced once (double_straight_stairs). A crossing is announced once per
// street, even if the street consists of several ways (crossing_grevenweg).
INSTANTIATE_TEST_SUITE_P(
    hamburg_instructions,
    instruction_routes,
    testing::Values(
        route_case{"hamburg-instructions",
                   "stairs_next_to_elbchaussee",
                   {53.549269, 9.851434},
                   {53.549452, 9.851296},
                   search_profile::kFoot,
                   "turn left @12734596626, stairs up left @7217246331, turn "
                   "left @12877630491, destination"},
        route_case{"hamburg-instructions",
                   "street_crossing_margarete_mrosek",
                   {53.485424, 10.158613},
                   {53.485288, 10.158049},
                   search_profile::kFoot,
                   "crossing Margarete-Mrosek-Bogen @283242175, turn right "
                   "@5474449198, turn left @5474449197, destination"},
        route_case{"hamburg-instructions",
                   "crossing_two_streets",
                   {53.574539, 9.975295},
                   {53.574236, 9.976788},
                   search_profile::kFoot,
                   "turn right @11968147142, crossing Gustav-Falke-Straße "
                   "@11968147141, turn right @11968147140, crossing "
                   "Helene-Lange-Straße @11968147160, turn left @11968147162, "
                   "destination"},
        route_case{"hamburg-instructions",
                   "crossing_separated_street",
                   {53.580828, 9.946933},
                   {53.580727, 9.947554},
                   search_profile::kFoot,
                   "crossing Methfesselstraße @11027904219, destination"},
        route_case{"hamburg-instructions",
                   "crossing_grevenweg_1",
                   {53.555320, 10.040550},
                   {53.555363, 10.041125},
                   search_profile::kFoot,
                   "crossing Grevenweg @2475609282, destination"},
        route_case{"hamburg-instructions",
                   "crossing_grevenweg_2",
                   {53.555346, 10.040344},
                   {53.555363, 10.041125},
                   search_profile::kFoot,
                   "turn left @2027829198, crossing Grevenweg @620388588, "
                   "destination"},
        route_case{"hamburg-instructions",
                   "crossing_grevenweg_3",
                   {53.555346, 10.040344},
                   {53.555322, 10.040759},
                   search_profile::kFoot,
                   "turn left @2027829198, crossing Grevenweg @620388588, "
                   "destination"},
        route_case{"hamburg-instructions",
                   "crossing_grevenweg_4",
                   {53.555321, 10.040550},
                   {53.555331, 10.040880},
                   search_profile::kFoot,
                   "crossing Grevenweg @2475609282, destination"},
        route_case{"hamburg-instructions",
                   "composite_u_turn_1",
                   {53.561103, 10.051513},
                   {53.560989, 10.051236},
                   search_profile::kCar,
                   "turn turn_around @26728460 [x...], destination"},
        route_case{"hamburg-instructions",
                   "stay_left_turn_left",
                   {53.556758, 10.039910},
                   {53.558383, 10.036019},
                   search_profile::kCar,
                   "stay left Burgstraße @1248655227, turn left Bürgerweide "
                   "@10215554107 [x], destination"},
        route_case{"hamburg-instructions",
                   "stay_left_turn_left_2",
                   {53.560623, 10.037865},
                   {53.560321, 10.040985},
                   search_profile::kCar,
                   "stay left Landwehr @10215554086 [xx...], turn left "
                   "Sievekingsallee @21451648 [xx], destination"},
        route_case{"hamburg-instructions",
                   "big_intersection_turn_left_1",
                   {53.574299, 10.036827},
                   {53.574164, 10.034304},
                   search_profile::kCar,
                   "turn left Hamburger Straße @10695527 [x...], turn left "
                   "Richardstraße @26415364, turn left Oberaltenallee "
                   "@127459253, destination"},
        route_case{"hamburg-instructions",
                   "big_intersection_turn_left_2",
                   {53.557272, 10.025469},
                   {53.557330, 10.020487},
                   search_profile::kCar,
                   "turn left Lübeckertordamm @156145292 [x..], destination"},
        route_case{"hamburg-instructions",
                   "big_intersection_turn_left_3",
                   {53.612743, 10.154556},
                   {53.615741, 10.152491},
                   search_profile::kCar,
                   "turn left Berner Straße @2312982790 [xx..], destination"},
        route_case{"hamburg-instructions",
                   "big_intersection_turn_left_4",
                   {53.579080, 10.043865},
                   {53.578700, 10.039238},
                   search_profile::kCar,
                   "turn left Hamburger Straße @19471887, destination"},
        route_case{"hamburg-instructions",
                   "intersection_right_with_link",
                   {53.600030, 10.067684},
                   {53.599332, 10.070250},
                   search_profile::kCar,
                   "turn right Werner-Otto-Straße @10151891359, destination"},
        route_case{"hamburg-instructions",
                   "double_straight_stairs_1",
                   {53.550030, 10.008959},
                   {53.550137, 10.009134},
                   search_profile::kFoot,
                   "turn right @583203508, stairs down straight @10588214318, "
                   "turn right @583203509, destination"},
        route_case{"hamburg-instructions",
                   "double_straight_stairs_2",
                   {53.550201, 10.008965},
                   {53.550196, 10.008780},
                   search_profile::kFoot,
                   "turn left @583204672, stairs up straight @10588214314, "
                   "turn right @583204671, destination"},
        route_case{"hamburg-instructions",
                   "dedicated_left_turn_lane_intersection",
                   {53.471146, 9.942823},
                   {53.477579, 9.927005},
                   search_profile::kCar,
                   "turn right Moorburger Bogen @11232488012 [..x], turn left "
                   "Fürstenmoordamm @2794295939, destination"},
        route_case{"hamburg-instructions",
                   "intersection_left_turn_1",
                   {53.474812, 9.948729},
                   {53.475016, 9.949633},
                   search_profile::kCar,
                   "turn left Moorburger Straße @5758449273 [x.], destination"},
        route_case{"hamburg-instructions",
                   "intersection_left_turn_2",
                   {53.459558, 9.985789},
                   {53.460642, 9.986373},
                   search_profile::kCar,
                   "turn left Buxtehuder Straße @5555104968, destination"},
        route_case{"hamburg-instructions",
                   "turn_right_with_dedicated_turn_lane_1",
                   {53.520023, 9.985767},
                   {53.520907, 9.981935},
                   search_profile::kCar,
                   "stay right @286638441 [.x], turn right "
                   "Reiherstieg-Hauptdeich @286638443, destination"},
        route_case{"hamburg-instructions",
                   "follow_street_with_left_turn",
                   {53.512155, 9.973060},
                   {53.516266, 9.968133},
                   search_profile::kCar,
                   "turn left Köhlbrandbrücke @191535574, destination"}),
    get_case_name);

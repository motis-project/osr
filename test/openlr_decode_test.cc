#include <cstdint>
#include <algorithm>
#include <array>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "gtest/gtest.h"

#include "cista/mmap.h"

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/openlr/decode.h"
#include "osr/openlr/parse.h"
#include "osr/routing/profiles/car.h"
#include "osr/routing/route.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace fs = std::filesystem;

constexpr auto const kStraightRoadOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0050"/>
  <node id="3" lat="0.0000" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
  </way>
</osm>)osm";

constexpr auto const kStraightOneWayRoadOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0050"/>
  <node id="3" lat="0.0000" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
</osm>)osm";

constexpr auto const kBendRoadOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.000000"/>
  <node id="2" lat="0.0000" lon="0.000045"/>
  <node id="3" lat="0.0009" lon="0.000045"/>
  <node id="4" lat="-0.0010" lon="0.000000"/>
  <node id="5" lat="0.0019" lon="0.000045"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="4"/>
    <nd ref="1"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="5"/>
    <tag k="highway" v="primary"/>
  </way>
</osm>)osm";

constexpr auto const kSegmentedRoadOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0020"/>
  <node id="3" lat="0.0000" lon="0.0040"/>
  <node id="4" lat="0.0000" lon="0.0060"/>
  <node id="5" lat="0.0000" lon="0.0080"/>
  <node id="6" lat="0.0000" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="40">
    <nd ref="4"/>
    <nd ref="5"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="50">
    <nd ref="5"/>
    <nd ref="6"/>
    <tag k="highway" v="primary"/>
  </way>
</osm>)osm";

constexpr auto const kRestrictedRoadOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0050"/>
  <node id="3" lat="0.0000" lon="0.0075"/>
  <node id="4" lat="0.0000" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
    <tag k="access" v="private"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
    <tag k="motor_vehicle" v="no"/>
    <tag k="psv" v="yes"/>
  </way>
</osm>)osm";

constexpr auto const kShortSlowLongFastOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0100"/>
  <node id="3" lat="0.0050" lon="0.0000"/>
  <node id="4" lat="0.0050" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="residential"/>
    <tag k="maxspeed" v="5"/>
  </way>
  <way id="20">
    <nd ref="1"/>
    <nd ref="3"/>
    <nd ref="4"/>
    <nd ref="2"/>
    <tag k="highway" v="trunk"/>
    <tag k="maxspeed" v="120"/>
  </way>
</osm>)osm";

constexpr auto const kLowerClassShortcutOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0100"/>
  <node id="3" lat="0.0020" lon="0.0000"/>
  <node id="4" lat="0.0020" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="secondary"/>
  </way>
  <way id="20">
    <nd ref="1"/>
    <nd ref="3"/>
    <nd ref="4"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
</osm>)osm";

constexpr auto const kParallelDnpOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0100"/>
  <node id="3" lat="0.0010" lon="0.0000"/>
  <node id="4" lat="0.0010" lon="0.0120"/>
  <node id="5" lat="0.0010" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="3"/>
    <nd ref="5"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="30">
    <nd ref="1"/>
    <nd ref="3"/>
    <tag k="highway" v="service"/>
  </way>
  <way id="40">
    <nd ref="2"/>
    <nd ref="5"/>
    <tag k="highway" v="service"/>
  </way>
</osm>)osm";

constexpr auto const kAreaOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0050" lon="0.0020"/>
  <node id="2" lat="0.0050" lon="0.0080"/>
  <node id="3" lat="-0.0020" lon="0.0050"/>
  <node id="4" lat="0.0120" lon="0.0050"/>
  <node id="5" lat="0.0200" lon="0.0020"/>
  <node id="6" lat="0.0200" lon="0.0080"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="30">
    <nd ref="5"/>
    <nd ref="6"/>
    <tag k="highway" v="primary"/>
  </way>
</osm>)osm";

constexpr auto const kClosedLineOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0010"/>
  <node id="3" lat="0.0010" lon="0.0010"/>
  <node id="4" lat="0.0010" lon="0.0000"/>
  <node id="5" lat="0.0005" lon="-0.0002"/>
  <node id="6" lat="0.0005" lon="0.0012"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="40">
    <nd ref="4"/>
    <nd ref="1"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="50">
    <nd ref="5"/>
    <nd ref="6"/>
    <tag k="highway" v="primary"/>
  </way>
</osm>)osm";

// A - B - C - D along the equator, E and F 0.003 degrees north of B and C.
constexpr auto const kBinarySampleOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.000" lon="0.000"/>
  <node id="2" lat="0.000" lon="0.003"/>
  <node id="3" lat="0.000" lon="0.006"/>
  <node id="4" lat="0.000" lon="0.009"/>
  <node id="5" lat="0.003" lon="0.003"/>
  <node id="6" lat="0.003" lon="0.006"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="40">
    <nd ref="2"/>
    <nd ref="5"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="50">
    <nd ref="5"/>
    <nd ref="6"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="60">
    <nd ref="6"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
  </way>
</osm>)osm";

fs::path extract_openlr_osm(std::string_view const content) {
  auto const osm_path = osr::test::write_osm_pbf("openlr", content);
  auto const dir = fs::temp_directory_path() / "osr_openlr_decode";
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  osr::extract(false, osm_path.generic_string(), dir, {});
  return dir;
}

osr::openlr::line_reference straight_reference() {
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.001},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc1,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}},
                   .path_ = {.lfrcnp_ = osr::openlr::frc::kFrc1,
                             .dnp_meters_ = {.from_ = 800.0, .to_ = 1100.0}}}},
      .last_ = {.pos_ = {.lat_ = 0.0, .lng_ = 0.009},
                .line_ = {.frc_ = osr::openlr::frc::kFrc1,
                          .fow_ = osr::openlr::fow::kSingleCarriageway,
                          .bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0}}}};
}

osr::openlr::line_reference reverse_straight_reference() {
  auto ref = straight_reference();
  std::swap(ref.points_[0].pos_, ref.last_.pos_);
  ref.points_[0].line_.bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0};
  ref.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};
  return ref;
}

osr::openlr::line_reference three_point_reference() {
  auto const attributes = osr::openlr::line_attributes{
      .frc_ = osr::openlr::frc::kFrc2,
      .fow_ = osr::openlr::fow::kSingleCarriageway,
      .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}};
  auto const path_attributes = osr::openlr::path_attributes{
      .lfrcnp_ = osr::openlr::frc::kFrc2,
      .dnp_meters_ = {.from_ = 400.0, .to_ = 500.0}};
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.001},
                   .line_ = attributes,
                   .path_ = path_attributes},
                  {.pos_ = {.lat_ = 0.0, .lng_ = 0.005},
                   .line_ = attributes,
                   .path_ = path_attributes}},
      .last_ = {.pos_ = {.lat_ = 0.0, .lng_ = 0.009},
                .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                          .fow_ = osr::openlr::fow::kSingleCarriageway,
                          .bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0}}}};
}

osr::openlr::point_along_line_reference point_along_line_reference() {
  auto const line = straight_reference();
  return {
      .point_ = line.points_.front(),
      .last_ = line.last_,
      .positive_offset_ =
          osr::openlr::offset{.format_ = osr::openlr::offset_format::kMeters,
                              .value_ = {.from_ = 100.0, .to_ = 100.0}},
      .side_of_road_ = osr::openlr::side_of_road::kRight,
      .orientation_ = osr::openlr::orientation::kWithLineDirection};
}

osr::openlr::line_reference short_slow_reference() {
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.0005},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc7,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}},
                   .path_ = {.lfrcnp_ = osr::openlr::frc::kFrc7,
                             .dnp_meters_ = {.from_ = 1000.0, .to_ = 1300.0}}}},
      .last_ = {.pos_ = {.lat_ = 0.0, .lng_ = 0.0095},
                .line_ = {.frc_ = osr::openlr::frc::kFrc7,
                          .fow_ = osr::openlr::fow::kSingleCarriageway,
                          .bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0}}}};
}

osr::openlr::line_reference dnp_prefers_long_reference() {
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.0005},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}},
                   .path_ = {.lfrcnp_ = osr::openlr::frc::kFrc2,
                             .dnp_meters_ = {.from_ = 1220.0, .to_ = 1220.0}}}},
      .last_ = {.pos_ = {.lat_ = 0.0, .lng_ = 0.0115},
                .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                          .fow_ = osr::openlr::fow::kSingleCarriageway,
                          .bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0}}}};
}

osr::openlr::line_reference lfrcnp_frc1_reference() {
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.0005},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}},
                   .path_ = {.lfrcnp_ = osr::openlr::frc::kFrc1,
                             .dnp_meters_ = {.from_ = 900.0, .to_ = 1800.0}}}},
      .last_ = {.pos_ = {.lat_ = 0.0, .lng_ = 0.0095},
                .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                          .fow_ = osr::openlr::fow::kSingleCarriageway,
                          .bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0}}}};
}

osr::openlr::closed_line_reference closed_line_reference() {
  auto const path_attributes = osr::openlr::path_attributes{
      .lfrcnp_ = osr::openlr::frc::kFrc2,
      .dnp_meters_ = {.from_ = 180.0, .to_ = 260.0}};
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.0},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}},
                   .path_ = path_attributes},
                  {.pos_ = {.lat_ = 0.001, .lng_ = 0.001},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 270.0,
                                                  .to_ = 270.0}},
                   .path_ = path_attributes}},
      .last_line_ = {.frc_ = osr::openlr::frc::kFrc2,
                     .fow_ = osr::openlr::fow::kSingleCarriageway,
                     .bearing_degrees_ = {.from_ = 0.0, .to_ = 0.0}}};
}

struct openlr_fixture {
  explicit openlr_fixture(std::string_view const osm)
      : dir_{extract_openlr_osm(osm)},
        w_{dir_, cista::mmap::protection::READ},
        l_{w_, dir_, cista::mmap::protection::READ} {}

  auto decode(auto const& ref,
              osr::openlr::decoder_config const& config = {},
              osr::car::parameters const& params = {}) const {
    return osr::openlr::decoder{.w_ = w_,
                                .l_ = l_,
                                .profile_ = osr::search_profile::kCar,
                                .params_ = params,
                                .config_ = config}
        .decode(ref);
  }

  fs::path dir_;
  osr::ways w_;
  osr::lookup l_;
};

std::vector<std::int64_t> get_osm_way_ids(osr::ways const& w,
                                          osr::path const& p) {
  auto ids = std::vector<std::int64_t>{};
  for (auto const& segment : p.segments_) {
    auto const id = w.get_osm_way(segment.way_);
    if (id.has_value() && (ids.empty() || ids.back() != *id)) {
      ids.push_back(*id);
    }
  }
  return ids;
}

TEST(openlr_decode,
     distance_before_reconstruction_excludes_matching_penalties) {
  auto f = openlr_fixture{kSegmentedRoadOsm};
  auto const from = osr::location{{0.0001, 0.001}, osr::kNoLevel};
  auto const to = osr::location{{0.0002, 0.009}, osr::kNoLevel};
  auto const params = osr::car::parameters{};
  auto const dir = osr::direction::kForward;
  auto const match = [&](osr::location const& loc, bool reverse) {
    auto result = osr::match_result{};
    f.l_.match<osr::car>(params, loc, reverse, dir, 50.0, nullptr, result);
    return result;
  };
  auto const origins = match(from, false);
  auto const destinations = match(to, true);
  auto const dirs = std::array{dir};
  auto count = 0U;
  osr::for_each_distance_route(
      params, f.w_, f.l_, osr::search_profile::kCar, from, to, origins, dirs,
      destinations, dirs, 1200U,
      [&](auto, auto, osr::cost_t cost, double dist, auto const& build) {
        ++count;
        auto const path = build();
        EXPECT_DOUBLE_EQ(path.dist_, dist);
        EXPECT_EQ(921U, cost);
        EXPECT_NEAR(888.39, dist, 0.01);
        EXPECT_EQ(path.cost_, cost);
      });
  EXPECT_EQ(1U, count);
}

TEST(openlr_decode, decodes_straight_line) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto const result = f.decode(straight_reference());

  ASSERT_TRUE(result.quality_.ok());
  EXPECT_EQ(2U, result.quality_.lrp_scores_.size());
  ASSERT_EQ(1U, result.quality_.dnp_scores_.size());
  EXPECT_DOUBLE_EQ(1.0, result.quality_.dnp_scores_.front());
  EXPECT_NEAR(1.0, result.quality_.score_, 1e-9);

  ASSERT_FALSE(result.path_.segments_.empty());
  EXPECT_NE(osr::kInfeasible, result.path_.cost_);
  EXPECT_NEAR(889.6, result.path_.dist_, 0.1);
}

TEST(openlr_decode, decodes_against_two_way_osm_way_direction) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto const result = f.decode(reverse_straight_reference());

  ASSERT_FALSE(result.path_.segments_.empty());
  EXPECT_NEAR(889.6, result.path_.dist_, 0.1);
  EXPECT_GT(result.path_.segments_.front().polyline_.front().lng(),
            result.path_.segments_.back().polyline_.back().lng());
}

TEST(openlr_decode, rejects_bearing_against_one_way_direction) {
  auto f = openlr_fixture{kStraightOneWayRoadOsm};
  auto ref = straight_reference();

  EXPECT_TRUE(f.decode(ref).quality_.ok());

  ref.points_[0].line_.bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0};
  EXPECT_EQ(osr::openlr::decode_status::kNoCandidates,
            f.decode(ref).quality_.status_);
}

TEST(openlr_decode, measures_bearing_from_lrp) {
  auto f = openlr_fixture{kBendRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.0};
  ref.points_[0].line_.bearing_degrees_ = {.from_ = 18.0, .to_ = 19.0};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 100.0, .to_ = 110.0};
  ref.last_.pos_ = {.lat_ = 0.0009, .lng_ = 0.000045};
  ref.last_.line_.bearing_degrees_ = {.from_ = 180.0, .to_ = 180.0};
  auto config = osr::openlr::decoder_config{};
  config.max_bearing_deviation_deg_ = 5.0;

  EXPECT_TRUE(f.decode(ref, config).quality_.ok());
}

TEST(openlr_decode, caps_bearing_distance_at_dnp) {
  auto f = openlr_fixture{kBendRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.0};
  ref.points_[0].line_.bearing_degrees_ = {.from_ = 38.0, .to_ = 42.0};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 10.0, .to_ = 11.0};
  ref.last_.pos_ = {.lat_ = 0.00005, .lng_ = 0.000045};
  ref.last_.line_.bearing_degrees_ = {.from_ = 220.0, .to_ = 224.0};
  auto config = osr::openlr::decoder_config{};
  config.max_bearing_deviation_deg_ = 10.0;

  auto const result = f.decode(ref, config);
  ASSERT_TRUE(result.quality_.ok());
  EXPECT_NEAR(10.6, result.path_.dist_, 0.5);

  config.cap_bearing_distance_at_dnp_ = false;
  EXPECT_EQ(osr::openlr::decode_status::kNoCandidates,
            f.decode(ref, config).quality_.status_);
}

TEST(openlr_decode, rejects_bearing_against_two_way_travel_direction) {
  auto f = openlr_fixture{kSegmentedRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.003};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 440.0, .to_ = 450.0};
  ref.last_.pos_ = {.lat_ = 0.0, .lng_ = 0.007};
  EXPECT_TRUE(f.decode(ref).quality_.ok());

  auto wrong_start = ref;
  wrong_start.points_[0].line_.bearing_degrees_ = {.from_ = 270.0,
                                                   .to_ = 270.0};
  EXPECT_EQ(osr::openlr::decode_status::kNoRoute,
            f.decode(wrong_start).quality_.status_);

  auto wrong_end = ref;
  wrong_end.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};
  EXPECT_EQ(osr::openlr::decode_status::kNoRoute,
            f.decode(wrong_end).quality_.status_);
}

TEST(openlr_decode, respects_travel_direction_between_same_nodes) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.008};
  ref.points_[0].line_.bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 215.0, .to_ = 230.0};
  ref.last_.pos_ = {.lat_ = 0.0, .lng_ = 0.006};
  ref.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};

  auto const result = f.decode(ref);
  ASSERT_FALSE(result.path_.segments_.empty());
  EXPECT_NEAR(222.6, result.path_.dist_, 5.0);
  EXPECT_GT(result.path_.segments_.front().polyline_.front().lng(),
            result.path_.segments_.back().polyline_.back().lng());

  std::swap(ref.points_[0].pos_, ref.last_.pos_);
  EXPECT_EQ(osr::openlr::decode_status::kNoRoute,
            f.decode(ref).quality_.status_);
}

TEST(openlr_decode, rejects_u_turns) {
  auto f = openlr_fixture{kSegmentedRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.003};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 660.0, .to_ = 680.0};
  ref.last_.pos_ = {.lat_ = 0.0, .lng_ = 0.007};

  auto turn_after_start = ref;
  turn_after_start.points_[0].line_.bearing_degrees_ = {.from_ = 270.0,
                                                        .to_ = 270.0};
  EXPECT_EQ(osr::openlr::decode_status::kNoRoute,
            f.decode(turn_after_start).quality_.status_);

  auto turn_before_end = ref;
  turn_before_end.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};
  EXPECT_EQ(osr::openlr::decode_status::kNoRoute,
            f.decode(turn_before_end).quality_.status_);
}

TEST(openlr_decode, rates_dnp_deviation) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].path_.dnp_meters_ = {.from_ = 880.0, .to_ = 900.0};
  auto const exact = f.decode(ref);

  ref.points_[0].path_.dnp_meters_ = {.from_ = 800.0, .to_ = 820.0};
  auto const off = f.decode(ref);

  ASSERT_TRUE(exact.quality_.ok());
  ASSERT_TRUE(off.quality_.ok());
  EXPECT_DOUBLE_EQ(1.0, exact.quality_.dnp_scores_.front());
  EXPECT_NEAR(0.379, off.quality_.dnp_scores_.front(), 0.001);
  EXPECT_LT(off.quality_.score_, exact.quality_.score_);
}

TEST(openlr_decode, reports_failing_lrp) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.last_.pos_ = {.lat_ = 0.01, .lng_ = 0.009};

  auto const result = f.decode(ref);
  EXPECT_EQ(osr::openlr::decode_status::kNoCandidates, result.quality_.status_);
  EXPECT_EQ(1U, result.quality_.lrp_idx_);
  EXPECT_EQ(0.0, result.quality_.score_);
}

TEST(openlr_decode, rejects_coincident_projections_without_offsets) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.last_.pos_ = ref.points_.front().pos_;
  ref.points_.front().path_.dnp_meters_ = {0.0, 10.0};
  EXPECT_EQ(osr::openlr::decode_status::kNoRoute,
            f.decode(ref).quality_.status_);
}

TEST(openlr_decode, reports_offsets_exceeding_path) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.offsets_.positive_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kMeters,
                          .value_ = {.from_ = 2000.0, .to_ = 2000.0}};

  EXPECT_EQ(osr::openlr::decode_status::kOffsetsTooLong,
            f.decode(ref).quality_.status_);
}

TEST(openlr_decode, rejects_invalid_dnp_before_routing) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].path_.dnp_meters_ = {0.0, 15001.0};
  EXPECT_THROW(f.decode(ref), std::runtime_error);
  ref.points_[0].path_.dnp_meters_ = {900.0, 800.0};
  EXPECT_THROW(f.decode(ref), std::runtime_error);
}

TEST(openlr_decode, rejects_dnp_mismatch) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].path_.dnp_meters_ = {.from_ = 50.0, .to_ = 60.0};

  EXPECT_EQ(osr::openlr::decode_status::kNoRoute,
            f.decode(ref).quality_.status_);
}

TEST(openlr_decode, scales_meter_offsets_to_decoded_length) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].path_.dnp_meters_ = {.from_ = 850.0, .to_ = 850.0};
  auto const untrimmed = f.decode(ref);

  ref.offsets_.positive_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kMeters,
                          .value_ = {.from_ = 100.0, .to_ = 100.0}};
  ref.offsets_.negative_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kMeters,
                          .value_ = {.from_ = 150.0, .to_ = 150.0}};
  auto const trimmed = f.decode(ref);

  ASSERT_TRUE(trimmed.quality_.ok());
  EXPECT_NEAR(889.6, untrimmed.path_.dist_, 0.1);
  EXPECT_NEAR(untrimmed.path_.dist_ * (1.0 - 250.0 / 850.0),
              trimmed.path_.dist_, 0.01);
}

TEST(openlr_decode, offset_leaves_sub_meter_geometry) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_.lng_ = 0.004022;
  ref.last_.pos_.lng_ = 0.005016;
  ref.points_[0].path_.dnp_meters_ = {111.0, 111.0};
  auto const offset = osr::openlr::offset{
      .format_ = osr::openlr::offset_format::kMeters, .value_ = {110.0, 110.0}};
  for (auto const reverse : {false, true}) {
    if (reverse) {
      std::swap(ref.points_[0].pos_, ref.last_.pos_);
      std::swap(ref.points_[0].line_, ref.last_.line_);
      ref.offsets_ = {.negative_ = offset};
    } else {
      ref.offsets_ = {.positive_ = offset};
    }
    auto const result = f.decode(ref);
    ASSERT_TRUE(result.quality_.ok());
    auto const line = result.path_.polyline();
    ASSERT_EQ(2U, line.size());
    EXPECT_NEAR(1.0, geo::length(line), 0.01);
    EXPECT_NEAR(result.path_.dist_, geo::length(line), 1e-6);
  }
}

TEST(openlr_decode, offsets_update_segment_endpoints_and_totals) {
  auto f = openlr_fixture{kSegmentedRoadOsm};
  auto ref = straight_reference();
  auto const full = f.decode(ref);
  ASSERT_TRUE(full.quality_.ok());
  auto const offset = osr::openlr::offset{
      .format_ = osr::openlr::offset_format::kRelative, .value_ = {0.25, 0.25}};
  ref.offsets_ = {.positive_ = offset, .negative_ = offset};
  auto const result = f.decode(ref);
  ASSERT_TRUE(result.quality_.ok());
  auto const& p = result.path_;
  ASSERT_EQ(3U, p.segments_.size());
  EXPECT_EQ(osr::node_idx_t::invalid(), p.segments_.front().from_);
  EXPECT_EQ(osr::node_idx_t::invalid(), p.segments_.back().to_);
  EXPECT_EQ(p.segments_[1].from_, p.segments_.front().to_);
  EXPECT_EQ(p.segments_[1].to_, p.segments_.back().from_);
  EXPECT_EQ(20, p.duration_.count());
  EXPECT_EQ(40, full.path_.duration_.count());
  EXPECT_EQ(444U, p.cost_);
  EXPECT_EQ(888U, full.path_.cost_);
  EXPECT_EQ(p.cost_,
            p.segments_[0].cost_ + p.segments_[1].cost_ + p.segments_[2].cost_);
  EXPECT_EQ(p.duration_, p.segments_[0].duration_ + p.segments_[1].duration_ +
                             p.segments_[2].duration_);
}

TEST(openlr_decode, positive_offset_keeps_zero_length_connector_at_lrp) {
  auto f = openlr_fixture{kSegmentedRoadOsm};
  auto ref = three_point_reference();
  ref.points_[1].pos_ = {.lat_ = 0.0, .lng_ = 0.004};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 300.0, .to_ = 400.0};
  ref.points_[1].path_.dnp_meters_ = {.from_ = 500.0, .to_ = 600.0};
  ref.offsets_.positive_ = osr::openlr::offset{
      .format_ = osr::openlr::offset_format::kMeters, .value_ = {100.0, 100.0}};
  auto const result = f.decode(ref);
  ASSERT_TRUE(result.quality_.ok());
  auto const& s = result.path_.segments_;
  ASSERT_EQ(6U, s.size());
  EXPECT_EQ(s[3].way_, s[2].way_);
  EXPECT_EQ(s[1].to_, s[2].from_);
  EXPECT_EQ(osr::node_idx_t::invalid(), s[2].to_);
  EXPECT_EQ(0U, s[2].dist_);
  EXPECT_EQ(s[2].polyline_.front(), s[2].polyline_.back());
  EXPECT_NEAR(793.86, result.path_.dist_, 0.01);
}

TEST(openlr_decode, applies_multi_lrp_relative_offsets) {
  auto f = openlr_fixture{kSegmentedRoadOsm};
  auto ref = three_point_reference();
  auto const untrimmed = f.decode(ref);

  ref.offsets_.positive_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kRelative,
                          .value_ = {.from_ = 0.75, .to_ = 0.75}};
  ref.offsets_.negative_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kRelative,
                          .value_ = {.from_ = 0.75, .to_ = 0.75}};
  auto const trimmed = f.decode(ref);

  ASSERT_TRUE(trimmed.quality_.ok());
  EXPECT_NEAR(888.8, untrimmed.path_.dist_, 0.1);
  EXPECT_NEAR(222.4, trimmed.path_.dist_, 0.1);
  auto const polyline = trimmed.path_.polyline();
  EXPECT_NEAR(0.004, polyline.front().lng(), 1e-7);
  EXPECT_NEAR(0.006, polyline.back().lng(), 1e-7);
}

TEST(openlr_decode, uses_distance_metric_for_shortest_path) {
  auto f = openlr_fixture{kShortSlowLongFastOsm};
  auto config = osr::openlr::decoder_config{};
  config.max_bearing_deviation_deg_ = 90.0;

  auto const result = f.decode(short_slow_reference(), config);

  ASSERT_FALSE(result.path_.segments_.empty());
  EXPECT_NEAR(1000.8, result.path_.dist_, 0.1);
}

TEST(openlr_decode, counts_intermediate_candidate_penalty_once) {
  auto f = openlr_fixture{kParallelDnpOsm};
  auto ref = three_point_reference();
  // Both ends favor way 20. The middle point lies on way 10 and would
  // outweigh both ends if its candidate penalty were charged twice.
  ref.points_[0].pos_.lat_ = 0.00085;
  ref.last_.pos_.lat_ = 0.00085;
  auto config = osr::openlr::decoder_config{};
  config.search_radius_m_ = 150.0;
  config.candidate_penalty_ = 3000U;
  auto const result = f.decode(ref, config);
  ASSERT_TRUE(result.quality_.ok());
  EXPECT_EQ((std::vector<std::int64_t>{20}),
            get_osm_way_ids(f.w_, result.path_));
}

TEST(openlr_decode, prefers_path_closer_to_dnp) {
  auto f = openlr_fixture{kParallelDnpOsm};
  auto config = osr::openlr::decoder_config{};
  config.search_radius_m_ = 200.0;
  config.dnp_tolerance_fraction_ = 0.30;
  config.dnp_tolerance_m_ = 50.0;
  config.geo_weight_ = 0.0;
  config.frc_weight_ = 0.4;
  config.fow_weight_ = 0.4;
  config.bearing_weight_ = 0.2;
  config.dnp_penalty_ = 3000U;

  auto const result = f.decode(dnp_prefers_long_reference(), config);

  ASSERT_FALSE(result.path_.segments_.empty());
  EXPECT_NEAR(1223.1, result.path_.dist_, 0.1);
}

TEST(openlr_decode, takes_shortest_path_below_lfrcnp) {
  auto f = openlr_fixture{kLowerClassShortcutOsm};
  auto config = osr::openlr::decoder_config{};
  config.max_bearing_deviation_deg_ = 180.0;

  auto const result = f.decode(lfrcnp_frc1_reference(), config);

  ASSERT_FALSE(result.path_.segments_.empty());
  EXPECT_NEAR(1000.8, result.path_.dist_, 0.1);
}

TEST(openlr_decode, uses_restricted_ways_on_request) {
  auto f = openlr_fixture{kRestrictedRoadOsm};

  auto const car = f.decode(straight_reference());
  EXPECT_EQ(osr::openlr::decode_status::kNoCandidates, car.quality_.status_);
  EXPECT_EQ(1U, car.quality_.lrp_idx_);

  auto const restricted =
      f.decode(straight_reference(), {}, {.use_restricted_ways_ = true});
  ASSERT_TRUE(restricted.quality_.ok());
  EXPECT_NEAR(889.6, restricted.path_.dist_, 0.1);
  EXPECT_EQ((std::vector<std::int64_t>{10, 20, 30}),
            get_osm_way_ids(f.w_, restricted.path_));
}

TEST(openlr_decode, decodes_geo_coordinate_point) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto const result = f.decode(osr::openlr::geo_coordinate_reference{
      .pos_ = {.lat_ = 1.0, .lng_ = 2.0}});

  EXPECT_NEAR(1.0, result.pos_.lat(), 1e-9);
  EXPECT_NEAR(2.0, result.pos_.lng(), 1e-9);
  EXPECT_FALSE(result.access_pos_.has_value());
}

TEST(openlr_decode, decodes_point_along_line) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto const result = f.decode(point_along_line_reference());

  // 100 m offset scaled by decoded length / DNP: 100 * 889.6 / 950 = 93.6 m.
  EXPECT_NEAR(0.0, result.pos_.lat(), 1e-6);
  EXPECT_NEAR(0.0018421, result.pos_.lng(), 1e-7);
  EXPECT_EQ(osr::openlr::side_of_road::kRight, result.side_of_road_);
  EXPECT_EQ(osr::openlr::orientation::kWithLineDirection, result.orientation_);
}

TEST(openlr_decode, decodes_poi_with_access_point) {
  auto f = openlr_fixture{kStraightRoadOsm};
  auto const poi = osr::openlr::poi_with_access_point_reference{
      .access_ = point_along_line_reference(),
      .poi_ = {.lat_ = 0.001, .lng_ = 0.002}};
  auto const result = f.decode(poi);

  EXPECT_NEAR(0.001, result.pos_.lat(), 1e-9);
  EXPECT_NEAR(0.002, result.pos_.lng(), 1e-9);
  ASSERT_TRUE(result.access_pos_.has_value());
  EXPECT_NEAR(0.0, result.access_pos_->lat(), 1e-6);
  EXPECT_NEAR(0.0018421, result.access_pos_->lng(), 1e-7);
}

TEST(openlr_decode, decodes_circle_area_to_affected_way_ids) {
  auto f = openlr_fixture{kAreaOsm};
  auto const result = f.decode(osr::openlr::circle_reference{
      .center_ = {.lat_ = 0.005, .lng_ = 0.005}, .radius_m_ = 500U});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_decode, decodes_rectangle_area_to_affected_way_ids) {
  auto f = openlr_fixture{kAreaOsm};
  auto const result = f.decode(osr::openlr::rectangle_reference{
      .lower_left_ = {.lat_ = 0.001, .lng_ = 0.001},
      .upper_right_ = {.lat_ = 0.009, .lng_ = 0.009}});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_decode, decodes_grid_area_to_affected_way_ids) {
  auto f = openlr_fixture{kAreaOsm};
  auto const result = f.decode(osr::openlr::grid_reference{
      .rectangle_ = {.lower_left_ = {.lat_ = 0.001, .lng_ = 0.001},
                     .upper_right_ = {.lat_ = 0.009, .lng_ = 0.009}},
      .num_columns_ = 2U,
      .num_rows_ = 2U});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_decode, grid_area_covers_all_cells) {
  auto f = openlr_fixture{kAreaOsm};
  auto const result = f.decode(osr::openlr::grid_reference{
      .rectangle_ = {.lower_left_ = {.lat_ = 0.013, .lng_ = 0.001},
                     .upper_right_ = {.lat_ = 0.017, .lng_ = 0.009}},
      .num_columns_ = 2U,
      .num_rows_ = 2U});

  ASSERT_EQ(1U, result.affected_ways_.size());
  EXPECT_EQ(std::optional<std::int64_t>{30},
            f.w_.get_osm_way(result.affected_ways_.front()));
}

TEST(openlr_decode, decodes_polygon_area_to_affected_way_ids) {
  auto f = openlr_fixture{kAreaOsm};
  auto const result = f.decode(osr::openlr::polygon_reference{
      .corners_ = {{.lat_ = 0.001, .lng_ = 0.001},
                   {.lat_ = 0.001, .lng_ = 0.009},
                   {.lat_ = 0.009, .lng_ = 0.009},
                   {.lat_ = 0.009, .lng_ = 0.001}}});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_decode, decodes_closed_line_to_polygon_and_affected_way_ids) {
  auto f = openlr_fixture{kClosedLineOsm};
  auto const result = f.decode(closed_line_reference());

  EXPECT_EQ(5U, result.boundary_.size());
  EXPECT_EQ(result.boundary_.front(), result.boundary_.back());
  EXPECT_EQ(5U, result.affected_ways_.size());
}

// Binary references (FRC2, SINGLE_CARRIAGEWAY, LFRCNP FRC2):
// A -> E -> F: LRPs at A (sector 8, DNP bucket 11), E (sector 8, DNP bucket 5)
// and F (sector 24).
TEST(openlr_decode, decodes_binary_line) {
  auto f = openlr_fixture{kBinarySampleOsm};
  auto const ref = std::get<osr::openlr::line_reference>(
      osr::openlr::parse_binary_base64("CwAAAAAAABNICwEsASwTSAUBLAAAExg="));

  auto const result = f.decode(ref);

  ASSERT_TRUE(result.quality_.ok());
  EXPECT_EQ((std::vector<std::int64_t>{10, 40, 50}),
            get_osm_way_ids(f.w_, result.path_));
  EXPECT_NEAR(1001.2, result.path_.dist_, 0.1);
}

// A -> C: LRPs at A (sector 8, DNP bucket 11) and C (sector 24), positive
// offset bucket 64, negative offset bucket 32.
TEST(openlr_decode, decodes_binary_line_with_offsets) {
  auto f = openlr_fixture{kBinarySampleOsm};
  auto ref = std::get<osr::openlr::line_reference>(
      osr::openlr::parse_binary_base64("CwAAAAAAABNICwJYAAATeEAg"));
  auto const result = f.decode(ref);

  EXPECT_EQ((std::vector<std::int64_t>{10, 20}),
            get_osm_way_ids(f.w_, result.path_));

  ref.offsets_ = {};
  auto const untrimmed = f.decode(ref);
  EXPECT_NEAR(667.2, untrimmed.path_.dist_, 0.1);
  EXPECT_NEAR(414.4, result.path_.dist_, 0.1);
}

// Point along E -> F (orientation and side of road 1), positive offset
// bucket 128.
TEST(openlr_decode, decodes_binary_point_along_line) {
  auto f = openlr_fixture{kBinarySampleOsm};
  auto const ref = std::get<osr::openlr::point_along_line_reference>(
      osr::openlr::parse_binary_base64("KwAAjAAAjFNIBQEsAABTWIA="));

  auto const result = f.decode(ref);

  ASSERT_TRUE(result.quality_.ok());
  EXPECT_NEAR(0.003, result.pos_.lat(), 1e-7);
  EXPECT_NEAR(0.0045025, result.pos_.lng(), 1e-7);
  EXPECT_EQ(osr::openlr::side_of_road::kRight, result.side_of_road_);
  EXPECT_EQ(osr::openlr::orientation::kWithLineDirection, result.orientation_);
}

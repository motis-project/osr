#include <cstdint>
#include <algorithm>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string_view>
#include <vector>

#include "gtest/gtest.h"

#include "cista/mmap.h"

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/openlr_match.h"
#include "osr/routing/profiles/car.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace fs = std::filesystem;

namespace {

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

constexpr auto const kLowerClassConnectorOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0030"/>
  <node id="3" lat="0.0000" lon="0.0070"/>
  <node id="4" lat="0.0000" lon="0.0100"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="secondary"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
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

constexpr auto const kLfrcPenaltyOsm =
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

fs::path extract_osm(std::string_view const name,
                     std::string_view const content) {
  auto const osm_path = osr::test::write_osm_pbf(name, content);
  auto const dir = fs::temp_directory_path() / "osr_openlr_match" / name;
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  osr::extract(false, osm_path.generic_string(), dir, {});
  return dir;
}

osr::openlr::line_location_reference straight_reference() {
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.001},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}},
                   .path_ = {.lfrcnp_ = osr::openlr::frc::kFrc2,
                             .dnp_meters_ = {.from_ = 800.0, .to_ = 1100.0}}}},
      .last_ = {.pos_ = {.lat_ = 0.0, .lng_ = 0.009},
                .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                          .fow_ = osr::openlr::fow::kSingleCarriageway,
                          .bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0}}}};
}

osr::openlr::line_location_reference reverse_straight_reference() {
  auto ref = straight_reference();
  std::swap(ref.points_[0].pos_, ref.last_.pos_);
  ref.points_[0].line_.bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0};
  ref.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};
  return ref;
}

osr::openlr::line_location_reference three_point_reference() {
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
  return {.point_ = line.points_.front(),
          .last_ = line.last_,
          .offsets_ = {.positive_ =
                           osr::openlr::offset{
                               .format_ = osr::openlr::offset_format::kMeters,
                               .value_ = {.from_ = 100.0, .to_ = 100.0}}},
          .side_of_road_ = osr::openlr::side_of_road::kRight,
          .orientation_ = osr::openlr::orientation::kWithLineDirection};
}

osr::openlr::line_location_reference short_slow_reference() {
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

osr::openlr::line_location_reference dnp_prefers_long_reference() {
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

osr::openlr::line_location_reference lfrc_prefers_primary_reference() {
  return {
      .points_ = {{.pos_ = {.lat_ = 0.0, .lng_ = 0.0005},
                   .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                             .fow_ = osr::openlr::fow::kSingleCarriageway,
                             .bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0}},
                   .path_ = {.lfrcnp_ = osr::openlr::frc::kFrc2,
                             .dnp_meters_ = {.from_ = 900.0, .to_ = 1800.0}}}},
      .last_ = {.pos_ = {.lat_ = 0.0, .lng_ = 0.0095},
                .line_ = {.frc_ = osr::openlr::frc::kFrc2,
                          .fow_ = osr::openlr::fow::kSingleCarriageway,
                          .bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0}}}};
}

osr::openlr::closed_line_area_reference closed_line_reference() {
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

struct fixture {
  explicit fixture(std::string_view const osm)
      : dir_{extract_osm("straight.osm", osm)},
        w_{dir_, cista::mmap::protection::READ},
        l_{w_, dir_, cista::mmap::protection::READ} {}

  fs::path dir_;
  osr::ways w_;
  osr::lookup l_;
};

std::vector<std::int64_t> get_osm_way_ids(osr::ways const& w,
                                          osr::matched_route const& route) {
  auto ids = std::vector<std::int64_t>{};
  for (auto const& segment : route.path_.segments_) {
    auto const id = w.get_osm_way(segment.way_);
    if (id.has_value() && (ids.empty() || ids.back() != *id)) {
      ids.push_back(*id);
    }
  }
  return ids;
}

}  // namespace

TEST(openlr_match, dereferences_straight_line) {
  auto f = fixture{kStraightRoadOsm};
  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      straight_reference());

  ASSERT_TRUE(result.quality_.ok());
  EXPECT_EQ(2U, result.quality_.lrp_scores_.size());
  ASSERT_EQ(1U, result.quality_.dnp_scores_.size());
  EXPECT_DOUBLE_EQ(1.0, result.quality_.dnp_scores_.front());
  EXPECT_NEAR(1.0, result.quality_.score_, 1e-9);

  EXPECT_EQ(1U, result.route_.n_routed_);
  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NE(osr::kInfeasible, result.route_.path_.cost_);
  EXPECT_NEAR(889.6, result.route_.path_.dist_, 0.1);
}

TEST(openlr_match, dereferences_against_two_way_osm_way_direction) {
  auto f = fixture{kStraightRoadOsm};
  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      reverse_straight_reference());

  EXPECT_EQ(1U, result.route_.n_routed_);
  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NEAR(889.6, result.route_.path_.dist_, 0.1);
  EXPECT_GT(result.route_.path_.segments_.front().polyline_.front().lng(),
            result.route_.path_.segments_.back().polyline_.back().lng());
}

TEST(openlr_match, rejects_bearing_against_one_way_direction) {
  auto f = fixture{kStraightOneWayRoadOsm};
  auto ref = straight_reference();

  EXPECT_TRUE(osr::openlr::dereference_line(f.w_, f.l_,
                                            osr::search_profile::kCar,
                                            osr::car::parameters{}, ref)
                  .quality_.ok());

  ref.points_[0].line_.bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0};
  EXPECT_EQ(osr::openlr::dereference_status::kNoCandidates,
            osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                          osr::car::parameters{}, ref)
                .quality_.status_);
}

TEST(openlr_match, measures_bearing_from_lrp) {
  auto f = fixture{kBendRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.0};
  ref.points_[0].line_.bearing_degrees_ = {.from_ = 18.0, .to_ = 19.0};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 100.0, .to_ = 110.0};
  ref.last_.pos_ = {.lat_ = 0.0009, .lng_ = 0.000045};
  ref.last_.line_.bearing_degrees_ = {.from_ = 180.0, .to_ = 180.0};
  auto config = osr::openlr::dereference_config{};
  config.max_bearing_deviation_deg_ = 5.0;

  EXPECT_TRUE(osr::openlr::dereference_line(f.w_, f.l_,
                                            osr::search_profile::kCar,
                                            osr::car::parameters{}, ref, config)
                  .quality_.ok());
}

TEST(openlr_match, rejects_bearing_against_two_way_travel_direction) {
  auto f = fixture{kSegmentedRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.003};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 440.0, .to_ = 450.0};
  ref.last_.pos_ = {.lat_ = 0.0, .lng_ = 0.007};
  EXPECT_TRUE(osr::openlr::dereference_line(f.w_, f.l_,
                                            osr::search_profile::kCar,
                                            osr::car::parameters{}, ref)
                  .quality_.ok());

  auto wrong_start = ref;
  wrong_start.points_[0].line_.bearing_degrees_ = {.from_ = 270.0,
                                                   .to_ = 270.0};
  EXPECT_EQ(osr::openlr::dereference_status::kNoRoute,
            osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                          osr::car::parameters{}, wrong_start)
                .quality_.status_);

  auto wrong_end = ref;
  wrong_end.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};
  EXPECT_EQ(osr::openlr::dereference_status::kNoRoute,
            osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                          osr::car::parameters{}, wrong_end)
                .quality_.status_);
}

TEST(openlr_match, respects_travel_direction_between_same_nodes) {
  auto f = fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.008};
  ref.points_[0].line_.bearing_degrees_ = {.from_ = 270.0, .to_ = 270.0};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 215.0, .to_ = 230.0};
  ref.last_.pos_ = {.lat_ = 0.0, .lng_ = 0.006};
  ref.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);
  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NEAR(222.6, result.route_.path_.dist_, 5.0);
  EXPECT_GT(result.route_.path_.segments_.front().polyline_.front().lng(),
            result.route_.path_.segments_.back().polyline_.back().lng());

  std::swap(ref.points_[0].pos_, ref.last_.pos_);
  EXPECT_EQ(osr::openlr::dereference_status::kNoRoute,
            osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                          osr::car::parameters{}, ref)
                .quality_.status_);
}

TEST(openlr_match, rejects_u_turns) {
  auto f = fixture{kSegmentedRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].pos_ = {.lat_ = 0.0, .lng_ = 0.003};
  ref.points_[0].path_.dnp_meters_ = {.from_ = 660.0, .to_ = 680.0};
  ref.last_.pos_ = {.lat_ = 0.0, .lng_ = 0.007};

  auto turn_after_start = ref;
  turn_after_start.points_[0].line_.bearing_degrees_ = {.from_ = 270.0,
                                                        .to_ = 270.0};
  EXPECT_EQ(
      osr::openlr::dereference_status::kNoRoute,
      osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                    osr::car::parameters{}, turn_after_start)
          .quality_.status_);

  auto turn_before_end = ref;
  turn_before_end.last_.line_.bearing_degrees_ = {.from_ = 90.0, .to_ = 90.0};
  EXPECT_EQ(
      osr::openlr::dereference_status::kNoRoute,
      osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                    osr::car::parameters{}, turn_before_end)
          .quality_.status_);
}

TEST(openlr_match, rates_dnp_deviation) {
  auto f = fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].path_.dnp_meters_ = {.from_ = 880.0, .to_ = 900.0};
  auto const exact = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  ref.points_[0].path_.dnp_meters_ = {.from_ = 800.0, .to_ = 820.0};
  auto const off = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  ASSERT_TRUE(exact.quality_.ok());
  ASSERT_TRUE(off.quality_.ok());
  EXPECT_DOUBLE_EQ(1.0, exact.quality_.dnp_scores_.front());
  EXPECT_NEAR(0.379, off.quality_.dnp_scores_.front(), 0.001);
  EXPECT_LT(off.quality_.score_, exact.quality_.score_);
}

TEST(openlr_match, reports_failing_lrp) {
  auto f = fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.last_.pos_ = {.lat_ = 0.01, .lng_ = 0.009};

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);
  EXPECT_EQ(osr::openlr::dereference_status::kNoCandidates,
            result.quality_.status_);
  EXPECT_EQ(1U, result.quality_.lrp_idx_);
  EXPECT_EQ(0.0, result.quality_.score_);
}

TEST(openlr_match, reports_offsets_exceeding_path) {
  auto f = fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.offsets_.positive_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kMeters,
                          .value_ = {.from_ = 2000.0, .to_ = 2000.0}};

  EXPECT_EQ(osr::openlr::dereference_status::kOffsetsTooLong,
            osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                          osr::car::parameters{}, ref)
                .quality_.status_);
}

TEST(openlr_match, rejects_dnp_mismatch) {
  auto f = fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.points_[0].path_.dnp_meters_ = {.from_ = 50.0, .to_ = 60.0};

  EXPECT_EQ(osr::openlr::dereference_status::kNoRoute,
            osr::openlr::dereference_line(f.w_, f.l_, osr::search_profile::kCar,
                                          osr::car::parameters{}, ref)
                .quality_.status_);
}

TEST(openlr_match, allows_lfrcnp_mismatch_when_no_better_path_exists) {
  auto f = fixture{kLowerClassConnectorOsm};

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      straight_reference());

  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NEAR(889.8, result.route_.path_.dist_, 0.1);
}

TEST(openlr_match, applies_offsets) {
  auto f = fixture{kStraightRoadOsm};
  auto ref = straight_reference();
  ref.offsets_.positive_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kMeters,
                          .value_ = {.from_ = 100.0, .to_ = 100.0}};
  ref.offsets_.negative_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kMeters,
                          .value_ = {.from_ = 100.0, .to_ = 100.0}};

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  EXPECT_NEAR(689.6, result.route_.path_.dist_, 0.1);
}

TEST(openlr_match, applies_multi_lrp_relative_offsets) {
  auto f = fixture{kSegmentedRoadOsm};
  auto ref = three_point_reference();
  auto const untrimmed = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  ref.offsets_.positive_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kRelative,
                          .value_ = {.from_ = 0.75, .to_ = 0.75}};
  ref.offsets_.negative_ =
      osr::openlr::offset{.format_ = osr::openlr::offset_format::kRelative,
                          .value_ = {.from_ = 0.75, .to_ = 0.75}};
  auto const trimmed = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  EXPECT_NEAR(untrimmed.route_.path_.dist_ * 0.25, trimmed.route_.path_.dist_,
              2.0);
  ASSERT_EQ(3U, trimmed.route_.segment_offsets_.size());
  EXPECT_EQ(0U, trimmed.route_.segment_offsets_.front());
  EXPECT_EQ(trimmed.route_.path_.segments_.size(),
            trimmed.route_.segment_offsets_.back());
  EXPECT_LT(trimmed.route_.segment_offsets_[1],
            untrimmed.route_.segment_offsets_[1]);
  EXPECT_LT(
      trimmed.route_.segment_offsets_[2] - trimmed.route_.segment_offsets_[1],
      untrimmed.route_.segment_offsets_[2] -
          untrimmed.route_.segment_offsets_[1]);
}

TEST(openlr_match, uses_distance_metric_for_shortest_path) {
  auto f = fixture{kShortSlowLongFastOsm};
  auto config = osr::openlr::dereference_config{};
  config.max_bearing_deviation_deg_ = 90.0;

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      short_slow_reference(), config);

  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NEAR(1000.8, result.route_.path_.dist_, 0.1);
}

TEST(openlr_match, prefers_path_closer_to_dnp) {
  auto f = fixture{kParallelDnpOsm};
  auto config = osr::openlr::dereference_config{};
  config.search_radius_m_ = 200.0;
  config.max_dnp_deviation_ = 0.30;
  config.tolerated_dnp_deviation_m_ = 50.0;
  config.geo_weight_ = 0.0;
  config.frc_weight_ = 0.4;
  config.fow_weight_ = 0.4;
  config.bearing_weight_ = 0.2;
  config.dnp_penalty_scale_ = 3000U;

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      dnp_prefers_long_reference(), config);

  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NEAR(1223.1, result.route_.path_.dist_, 0.1);
}

TEST(openlr_match, applies_lfrcnp_as_soft_routing_penalty) {
  auto f = fixture{kLfrcPenaltyOsm};
  auto config = osr::openlr::dereference_config{};
  config.max_bearing_deviation_deg_ = 180.0;
  config.lfrc_penalty_per_level_ = 2.0;

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      lfrc_prefers_primary_reference(), config);

  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NEAR(1668.2, result.route_.path_.dist_, 0.1);
}

TEST(openlr_match, dereferences_geo_coordinate_point) {
  auto f = fixture{kStraightRoadOsm};
  auto const result = osr::openlr::dereference_point(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::point_location_reference{
          osr::openlr::geo_coordinate_reference{
              .pos_ = {.lat_ = 1.0, .lng_ = 2.0}}});

  EXPECT_NEAR(1.0, result.pos_.lat(), 1e-9);
  EXPECT_NEAR(2.0, result.pos_.lng(), 1e-9);
  EXPECT_FALSE(result.access_pos_.has_value());
}

TEST(openlr_match, dereferences_point_along_line) {
  auto f = fixture{kStraightRoadOsm};
  auto const result = osr::openlr::dereference_point(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::point_location_reference{point_along_line_reference()});

  EXPECT_NEAR(0.0, result.pos_.lat(), 1e-6);
  EXPECT_NEAR(0.0018993, result.pos_.lng(), 1e-7);
  EXPECT_EQ(osr::openlr::side_of_road::kRight, result.side_of_road_);
  EXPECT_EQ(osr::openlr::orientation::kWithLineDirection, result.orientation_);
}

TEST(openlr_match, dereferences_poi_with_access_point) {
  auto f = fixture{kStraightRoadOsm};
  auto const poi = osr::openlr::poi_with_access_point_reference{
      .access_ = point_along_line_reference(),
      .poi_ = {.lat_ = 0.001, .lng_ = 0.002}};
  auto const result = osr::openlr::dereference_point(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::point_location_reference{poi});

  EXPECT_NEAR(0.001, result.pos_.lat(), 1e-9);
  EXPECT_NEAR(0.002, result.pos_.lng(), 1e-9);
  ASSERT_TRUE(result.access_pos_.has_value());
  EXPECT_NEAR(0.0, result.access_pos_->lat(), 1e-6);
  EXPECT_NEAR(0.0018993, result.access_pos_->lng(), 1e-7);
}

TEST(openlr_match, dereferences_circle_area_to_affected_way_ids) {
  auto f = fixture{kAreaOsm};
  auto const result = osr::openlr::dereference_area(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::area_location_reference{osr::openlr::circle_area_reference{
          .center_ = {.lat_ = 0.005, .lng_ = 0.005}, .radius_m_ = 500U}});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_match, dereferences_rectangle_area_to_affected_way_ids) {
  auto f = fixture{kAreaOsm};
  auto const result = osr::openlr::dereference_area(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::area_location_reference{
          osr::openlr::rectangle_area_reference{
              .lower_left_ = {.lat_ = 0.001, .lng_ = 0.001},
              .upper_right_ = {.lat_ = 0.009, .lng_ = 0.009}}});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_match, dereferences_grid_area_to_affected_way_ids) {
  auto f = fixture{kAreaOsm};
  auto const result = osr::openlr::dereference_area(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::area_location_reference{osr::openlr::grid_area_reference{
          .rectangle_ = {.lower_left_ = {.lat_ = 0.001, .lng_ = 0.001},
                         .upper_right_ = {.lat_ = 0.009, .lng_ = 0.009}},
          .num_columns_ = 2U,
          .num_rows_ = 2U}});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_match, grid_area_covers_all_cells) {
  auto f = fixture{kAreaOsm};
  auto const result = osr::openlr::dereference_area(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::area_location_reference{osr::openlr::grid_area_reference{
          .rectangle_ = {.lower_left_ = {.lat_ = 0.013, .lng_ = 0.001},
                         .upper_right_ = {.lat_ = 0.017, .lng_ = 0.009}},
          .num_columns_ = 2U,
          .num_rows_ = 2U}});

  ASSERT_EQ(1U, result.affected_ways_.size());
  EXPECT_EQ(std::optional<std::int64_t>{30},
            f.w_.get_osm_way(result.affected_ways_.front()));
}

TEST(openlr_match, dereferences_polygon_area_to_affected_way_ids) {
  auto f = fixture{kAreaOsm};
  auto const result = osr::openlr::dereference_area(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::area_location_reference{osr::openlr::polygon_area_reference{
          .corners_ = {{.lat_ = 0.001, .lng_ = 0.001},
                       {.lat_ = 0.001, .lng_ = 0.009},
                       {.lat_ = 0.009, .lng_ = 0.009},
                       {.lat_ = 0.009, .lng_ = 0.001}}}});

  EXPECT_EQ(2U, result.affected_ways_.size());
}

TEST(openlr_match, dereferences_closed_line_to_polygon_and_affected_way_ids) {
  auto f = fixture{kClosedLineOsm};
  auto const result = osr::openlr::dereference_area(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::area_location_reference{closed_line_reference()});

  auto const& polygon =
      std::get<osr::openlr::polygon_area_reference>(result.geometry_);
  EXPECT_EQ(4U, polygon.corners_.size());
  EXPECT_NE(polygon.corners_.front(), polygon.corners_.back());
  EXPECT_EQ(5U, result.affected_ways_.size());
}

// Binary references (FRC2, SINGLE_CARRIAGEWAY, LFRCNP FRC2):
// A -> E -> F: LRPs at A (sector 8, DNP bucket 11), E (sector 8, DNP bucket 5)
// and F (sector 24).
TEST(openlr_match, decodes_binary_line) {
  auto f = fixture{kBinarySampleOsm};
  auto const ref = std::get<osr::openlr::line_location_reference>(
      osr::openlr::parse_binary_base64("CwAAAAAAABNICwEsASwTSAUBLAAAExg="));

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  ASSERT_TRUE(result.quality_.ok());
  EXPECT_EQ((std::vector<std::int64_t>{10, 40, 50}),
            get_osm_way_ids(f.w_, result.route_));
  EXPECT_NEAR(1001.2, result.route_.path_.dist_, 0.1);
}

// A -> C: LRPs at A (sector 8, DNP bucket 11) and C (sector 24), positive
// offset bucket 64, negative offset bucket 32.
TEST(openlr_match, decodes_binary_line_with_offsets) {
  auto f = fixture{kBinarySampleOsm};
  auto ref = std::get<osr::openlr::line_location_reference>(
      osr::openlr::parse_binary_base64("CwAAAAAAABNICwJYAAATeEAg"));
  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  EXPECT_EQ((std::vector<std::int64_t>{10, 20}),
            get_osm_way_ids(f.w_, result.route_));

  ref.offsets_ = {};
  auto const untrimmed = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);
  EXPECT_NEAR(667.2, untrimmed.route_.path_.dist_, 0.1);
  EXPECT_NEAR(414.4, result.route_.path_.dist_, 0.1);
}

// Point along E -> F (orientation and side of road 1), positive offset
// bucket 128.
TEST(openlr_match, decodes_binary_point_along_line) {
  auto f = fixture{kBinarySampleOsm};
  auto const ref = std::get<osr::openlr::point_location_reference>(
      osr::openlr::parse_binary_base64("KwAAjAAAjFNIBQEsAABTWIA="));

  auto const result = osr::openlr::dereference_point(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  ASSERT_TRUE(result.quality_.ok());
  EXPECT_NEAR(0.003, result.pos_.lat(), 1e-7);
  EXPECT_NEAR(0.0045025, result.pos_.lng(), 1e-7);
  EXPECT_EQ(osr::openlr::side_of_road::kRight, result.side_of_road_);
  EXPECT_EQ(osr::openlr::orientation::kWithLineDirection, result.orientation_);
}

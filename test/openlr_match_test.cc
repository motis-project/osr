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

// Adapted from the TomTom OpenLR reference implementation usage sample:
// openlr-usage-sample/src/test/resources/geojson-map.json. The source is
// Apache-2.0 licensed and copyright TomTom International B.V. This reduced map
// contains the result links and the roads needed at their boundary junctions.
constexpr auto const kOfficialUsageSampleOsm =
    R"osm(<osm version="0.6" generator="osr-test">
  <node id="12" lat="52.5180374" lon="13.4615934"/>
  <node id="13" lat="52.5173118" lon="13.4655844"/>
  <node id="17" lat="52.5163591" lon="13.4651667"/>
  <node id="18" lat="52.5148252" lon="13.4643860"/>
  <node id="19" lat="52.5166159" lon="13.4637853"/>
  <node id="20" lat="52.5149807" lon="13.4628442"/>
  <node id="23" lat="52.5187508" lon="13.4619511"/>
  <node id="26" lat="52.5182804" lon="13.4660337"/>
  <node id="42" lat="52.5181688" lon="13.4659771"/>
  <node id="43" lat="52.5189155" lon="13.4620337"/>
  <node id="60" lat="52.5159006" lon="13.4605140"/>
  <node id="67" lat="52.5174553" lon="13.4591042"/>
  <node id="68" lat="52.5170944" lon="13.4611206"/>
  <node id="95" lat="52.5167465" lon="13.4630579"/>
  <node id="101" lat="52.5146736" lon="13.4643394"/>
  <node id="102" lat="52.5148339" lon="13.4627936"/>
  <node id="112" lat="52.5147163" lon="13.4654654"/>
  <node id="113" lat="52.5148731" lon="13.4639110"/>
  <node id="115" lat="52.5151437" lon="13.4612277"/>
  <node id="136" lat="52.5161471" lon="13.4663561"/>
  <node id="1001" lat="52.5149463" lon="13.4644354"/>
  <node id="1002" lat="52.5150466" lon="13.4628716"/>
  <node id="1003" lat="52.5188177" lon="13.4619846"/>
  <node id="1004" lat="52.5175015" lon="13.4645410"/>
  <node id="1005" lat="52.5173871" lon="13.4651701"/>
  <node id="1006" lat="52.5172924" lon="13.4600556"/>
  <node id="1007" lat="52.5148056" lon="13.4645799"/>
  <node id="1008" lat="52.5148092" lon="13.4645440"/>
  <node id="1009" lat="52.5149491" lon="13.4631576"/>
  <node id="1010" lat="52.5150239" lon="13.4624159"/>
  <node id="1011" lat="52.5151159" lon="13.4615035"/>
  <way id="109777">
    <nd ref="12"/>
    <nd ref="1004"/>
    <nd ref="1005"/>
    <nd ref="13"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="109781">
    <nd ref="13"/>
    <nd ref="17"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="109782">
    <nd ref="17"/>
    <nd ref="1001"/>
    <nd ref="18"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="109783">
    <nd ref="19"/>
    <nd ref="1002"/>
    <nd ref="20"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="4925291">
    <nd ref="67"/>
    <nd ref="1006"/>
    <nd ref="68"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="1653344">
    <nd ref="42"/>
    <nd ref="43"/>
    <tag k="highway" v="unclassified"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="4997411">
    <nd ref="43"/>
    <nd ref="1003"/>
    <nd ref="23"/>
    <tag k="highway" v="tertiary"/>
  </way>
  <way id="5359424">
    <nd ref="23"/>
    <nd ref="12"/>
    <tag k="highway" v="tertiary"/>
  </way>
  <way id="5359425">
    <nd ref="12"/>
    <nd ref="68"/>
    <tag k="highway" v="tertiary"/>
  </way>
  <way id="5359426">
    <nd ref="68"/>
    <nd ref="60"/>
    <tag k="highway" v="tertiary"/>
  </way>
  <way id="6770339">
    <nd ref="18"/>
    <nd ref="101"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="6770340">
    <nd ref="20"/>
    <nd ref="102"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="7430343">
    <nd ref="112"/>
    <nd ref="1007"/>
    <nd ref="1008"/>
    <nd ref="18"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="7430344">
    <nd ref="18"/>
    <nd ref="113"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="7531948">
    <nd ref="113"/>
    <nd ref="1009"/>
    <nd ref="20"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="7531949">
    <nd ref="20"/>
    <nd ref="1010"/>
    <nd ref="1011"/>
    <nd ref="115"/>
    <tag k="highway" v="primary"/>
    <tag k="oneway" v="yes"/>
  </way>
  <way id="8717174">
    <nd ref="68"/>
    <nd ref="95"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="8717175">
    <nd ref="95"/>
    <nd ref="19"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="8717176">
    <nd ref="19"/>
    <nd ref="17"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="8717177">
    <nd ref="17"/>
    <nd ref="136"/>
    <tag k="highway" v="unclassified"/>
  </way>
  <way id="9497546">
    <nd ref="26"/>
    <nd ref="42"/>
    <tag k="highway" v="unclassified"/>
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
  EXPECT_GT(result.quality_.score_, 0.8);
  EXPECT_LE(result.quality_.score_, 1.0);

  EXPECT_EQ(1U, result.route_.n_routed_);
  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_NE(osr::kInfeasible, result.route_.path_.cost_);
  EXPECT_GT(result.route_.path_.dist_, 800.0);
  EXPECT_LT(result.route_.path_.dist_, 1100.0);
}

TEST(openlr_match, dereferences_against_two_way_osm_way_direction) {
  auto f = fixture{kStraightRoadOsm};
  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      reverse_straight_reference());

  EXPECT_EQ(1U, result.route_.n_routed_);
  ASSERT_FALSE(result.route_.path_.segments_.empty());
  EXPECT_GT(result.route_.path_.dist_, 800.0);
  EXPECT_LT(result.route_.path_.dist_, 1100.0);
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
  EXPECT_GT(off.quality_.dnp_scores_.front(), 0.0);
  EXPECT_LT(off.quality_.dnp_scores_.front(), 0.6);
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
  EXPECT_GT(result.route_.path_.dist_, 800.0);
  EXPECT_LT(result.route_.path_.dist_, 1100.0);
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

  EXPECT_GT(result.route_.path_.dist_, 600.0);
  EXPECT_LT(result.route_.path_.dist_, 900.0);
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
  EXPECT_GT(result.route_.path_.dist_, 1000.0);
  EXPECT_LT(result.route_.path_.dist_, 1300.0);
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
  EXPECT_GT(result.route_.path_.dist_, 1150.0);
  EXPECT_LT(result.route_.path_.dist_, 1280.0);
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
  EXPECT_GT(result.route_.path_.dist_, 1500.0);
  EXPECT_LT(result.route_.path_.dist_, 1800.0);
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
  EXPECT_GT(result.pos_.lng(), 0.0015);
  EXPECT_LT(result.pos_.lng(), 0.0025);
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
  EXPECT_GT(result.access_pos_->lng(), 0.0015);
  EXPECT_LT(result.access_pos_->lng(), 0.0025);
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
  EXPECT_GE(polygon.corners_.size(), 4U);
  EXPECT_NE(polygon.corners_.front(), polygon.corners_.back());
  EXPECT_EQ(5U, result.affected_ways_.size());
}

TEST(openlr_match, decodes_official_usage_sample_line) {
  auto f = fixture{kOfficialUsageSampleOsm};
  auto const location =
      osr::openlr::parse_binary_base64("CwmShiVYczPJBgCs/y0zAQ==");
  auto const& ref = std::get<osr::openlr::line_location_reference>(location);

  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  EXPECT_EQ((std::vector<std::int64_t>{8717174, 8717175, 109783}),
            get_osm_way_ids(f.w_, result.route_));
}

TEST(openlr_match, decodes_official_usage_sample_line_with_offsets) {
  auto f = fixture{kOfficialUsageSampleOsm};
  auto ref = std::get<osr::openlr::line_location_reference>(
      osr::openlr::parse_binary_base64("CwmTaSVYpTPZCP4a/5UjYQUH"));
  auto const result = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);

  EXPECT_EQ((std::vector<std::int64_t>{1653344, 4997411, 5359424, 5359425}),
            get_osm_way_ids(f.w_, result.route_));

  ref.offsets_ = {};
  auto const untrimmed = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, ref);
  EXPECT_NEAR(25.0, untrimmed.route_.path_.dist_ - result.route_.path_.dist_,
              3.0);
}

TEST(openlr_match, decodes_official_usage_sample_point_along_line) {
  auto f = fixture{kOfficialUsageSampleOsm};
  auto const location =
      osr::openlr::parse_binary_base64("KwmTQyVYUDPRA/+y/2czQTk=");
  auto const& point_location =
      std::get<osr::openlr::point_location_reference>(location);
  auto const& point =
      std::get<osr::openlr::point_along_line_reference>(point_location);
  auto const line =
      osr::openlr::line_location_reference{.points_ = {point.point_},
                                           .last_ = point.last_,
                                           .offsets_ = point.offsets_};
  auto const route = osr::openlr::dereference_line(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{}, line);
  EXPECT_EQ((std::vector<std::int64_t>{109782}),
            get_osm_way_ids(f.w_, route.route_));

  auto const result = osr::openlr::dereference_point(
      f.w_, f.l_, osr::search_profile::kCar, osr::car::parameters{},
      osr::openlr::point_location_reference{point});
  EXPECT_NEAR(40.0,
              geo::distance(geo::latlng{.lat_ = 52.5163591, .lng_ = 13.4651667},
                            result.pos_),
              3.0);
}

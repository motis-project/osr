#include <filesystem>

#include "gtest/gtest.h"

#include "cista/mmap.h"

#include "osr/extract/extract.h"
#include "osr/openlr/decode.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace fs = std::filesystem;
namespace ol = osr::openlr;

constexpr auto const kRoadClassOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000"/>
  <node id="2" lat="0.0000" lon="0.0010"/>
  <node id="3" lat="0.0010" lon="0.0010"/>
  <node id="4" lat="0.0010" lon="0.0000"/>
  <node id="5" lat="0.0020" lon="0.0000"/>
  <node id="6" lat="0.0020" lon="0.0010"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="motorway"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="trunk_link"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
    <tag k="junction" v="roundabout"/>
  </way>
  <way id="40">
    <nd ref="4"/>
    <nd ref="1"/>
    <tag k="highway" v="secondary"/>
    <tag k="dual_carriageway" v="yes"/>
  </way>
  <way id="50">
    <nd ref="4"/>
    <nd ref="5"/>
    <tag k="highway" v="residential"/>
  </way>
  <way id="60">
    <nd ref="5"/>
    <nd ref="6"/>
    <tag k="highway" v="service"/>
  </way>
  <way id="70">
    <nd ref="6"/>
    <nd ref="3"/>
    <tag k="railway" v="rail"/>
  </way>
</osm>)osm";

TEST(road_class, extract_and_openlr_attributes) {
  auto const osm = osr::test::write_osm_pbf("road_class", kRoadClassOsm);
  auto const dir = fs::temp_directory_path() / "osr_road_class";
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  osr::extract(false, osm.generic_string(), dir, {});

  auto w = osr::ways{dir, cista::mmap::protection::READ};
  auto const get = [&](std::int64_t const id) {
    return w.way_road_classes_[w.find_way(osr::to_osm_way_idx(id)).value()];
  };

  EXPECT_EQ(osr::road_type::kMotorway, get(10).type());
  EXPECT_EQ(ol::frc::kFrc0, ol::get_frc(get(10).type()));
  EXPECT_EQ(ol::fow::kMotorway, ol::get_fow(get(10)));

  EXPECT_EQ(osr::road_type::kTrunkLink, get(20).type());
  EXPECT_EQ(ol::frc::kFrc2, ol::get_frc(get(20).type()));
  EXPECT_EQ(ol::fow::kSlipRoad, ol::get_fow(get(20)));

  EXPECT_EQ(osr::junction_type::kRoundabout, get(30).junction());
  EXPECT_EQ(ol::frc::kFrc1, ol::get_frc(get(30).type()));
  EXPECT_EQ(ol::fow::kRoundabout, ol::get_fow(get(30)));

  EXPECT_TRUE(get(40).is_dual_carriageway());
  EXPECT_EQ(ol::frc::kFrc2, ol::get_frc(get(40).type()));
  EXPECT_EQ(ol::fow::kMultipleCarriageway, ol::get_fow(get(40)));

  EXPECT_EQ(osr::road_type::kResidential, get(50).type());
  EXPECT_EQ(ol::frc::kFrc4, ol::get_frc(get(50).type()));
  EXPECT_EQ(ol::fow::kSingleCarriageway, ol::get_fow(get(50)));

  EXPECT_EQ(osr::road_type::kService, get(60).type());
  EXPECT_EQ(ol::frc::kFrc5, ol::get_frc(get(60).type()));
  EXPECT_EQ(ol::fow::kOther, ol::get_fow(get(60)));

  EXPECT_EQ(osr::road_type::kRailway, get(70).type());
  EXPECT_EQ(ol::fow::kUndefined, ol::get_fow(get(70)));
}

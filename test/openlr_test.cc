#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

#include "gtest/gtest.h"
#include "pugixml.hpp"

#include "osr/openlr/parse.h"

namespace ol = osr::openlr;

constexpr auto const kLineXml = R"(
<openlr:OpenLR xmlns:openlr="http://www.openlr.org/openlr">
  <openlr:LocationID>TestLocation</openlr:LocationID>
  <openlr:XMLLocationReference>
    <openlr:LineLocationReference>
      <openlr:LocationReferencePoint>
        <openlr:Coordinates>
          <openlr:Longitude>8.65000</openlr:Longitude>
          <openlr:Latitude>49.87000</openlr:Latitude>
        </openlr:Coordinates>
        <openlr:LineAttributes>
          <openlr:FRC>FRC2</openlr:FRC>
          <openlr:FOW>MULTIPLE_CARRIAGEWAY</openlr:FOW>
          <openlr:BEAR>50</openlr:BEAR>
        </openlr:LineAttributes>
        <openlr:PathAttributes>
          <openlr:LFRCNP>FRC3</openlr:LFRCNP>
          <openlr:DNP>610</openlr:DNP>
        </openlr:PathAttributes>
      </openlr:LocationReferencePoint>
      <openlr:LocationReferencePoint>
        <openlr:Coordinates>
          <openlr:Longitude>8.65300</openlr:Longitude>
          <openlr:Latitude>49.87400</openlr:Latitude>
        </openlr:Coordinates>
        <openlr:LineAttributes>
          <openlr:FRC>FRC3</openlr:FRC>
          <openlr:FOW>SINGLE_CARRIAGEWAY</openlr:FOW>
          <openlr:BEAR>230</openlr:BEAR>
        </openlr:LineAttributes>
        <openlr:PathAttributes>
          <openlr:LFRCNP>FRC5</openlr:LFRCNP>
          <openlr:DNP>260</openlr:DNP>
        </openlr:PathAttributes>
      </openlr:LocationReferencePoint>
      <openlr:LastLocationReferencePoint>
        <openlr:Coordinates>
          <openlr:Longitude>8.65500</openlr:Longitude>
          <openlr:Latitude>49.87250</openlr:Latitude>
        </openlr:Coordinates>
        <openlr:LineAttributes>
          <openlr:FRC>FRC5</openlr:FRC>
          <openlr:FOW>SINGLE_CARRIAGEWAY</openlr:FOW>
          <openlr:BEAR>310</openlr:BEAR>
        </openlr:LineAttributes>
      </openlr:LastLocationReferencePoint>
      <openlr:Offsets>
        <openlr:PosOff>120</openlr:PosOff>
        <openlr:NegOff>15</openlr:NegOff>
      </openlr:Offsets>
    </openlr:LineLocationReference>
  </openlr:XMLLocationReference>
</openlr:OpenLR>
)";

// Binary line reference (version 3) with three LRPs and a positive offset:
// (49.87, 8.65) FRC2/MULTIPLE_CARRIAGEWAY, bearing sector 4, LFRCNP FRC3,
// DNP bucket 10; relative (+0.004, +0.003) FRC3/SINGLE_CARRIAGEWAY, sector 20,
// LFRCNP FRC5, DNP bucket 4; relative (-0.0015, +0.002) FRC5, sector 27,
// positive offset bucket 64.
constexpr auto const kLineBase64 = "CwYmryN2jhJkCgEsAZAbtAQAyP9qK1tA";

// Absolute coordinates 49.87 / 8.65 and 49.86 / 8.64 after the 24 bit
// quantization of the binary format.
constexpr auto const kLat1 = 49.86997961997986;
constexpr auto const kLng1 = 8.64998459815979;
constexpr auto const kLat2 = 49.85998034477234;
constexpr auto const kLng2 = 8.63998532295227;

std::vector<std::byte> openlr_bytes(
    std::initializer_list<unsigned> const values) {
  auto result = std::vector<std::byte>{};
  for (auto const v : values) {
    result.push_back(static_cast<std::byte>(v));
  }
  return result;
}

TEST(openlr, parses_xml_line_reference) {
  auto const line = std::get<ol::line_reference>(ol::parse_xml(kLineXml));

  ASSERT_EQ(2U, line.points_.size());
  EXPECT_NEAR(49.87, line.points_[0].pos_.lat(), 1e-9);
  EXPECT_NEAR(8.65, line.points_[0].pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc2, line.points_[0].line_.frc_);
  EXPECT_EQ(ol::fow::kMultipleCarriageway, line.points_[0].line_.fow_);
  EXPECT_DOUBLE_EQ(50.0, line.points_[0].line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(50.0, line.points_[0].line_.bearing_degrees_.to_);
  EXPECT_EQ(ol::frc::kFrc3, line.points_[0].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(610.0, line.points_[0].path_.dnp_meters_.from_);

  EXPECT_NEAR(49.874, line.points_[1].pos_.lat(), 1e-9);
  EXPECT_EQ(ol::fow::kSingleCarriageway, line.points_[1].line_.fow_);
  EXPECT_EQ(ol::frc::kFrc5, line.points_[1].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(260.0, line.points_[1].path_.dnp_meters_.to_);

  EXPECT_NEAR(49.8725, line.last_.pos_.lat(), 1e-9);
  EXPECT_NEAR(8.655, line.last_.pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc5, line.last_.line_.frc_);
  EXPECT_DOUBLE_EQ(310.0, line.last_.line_.bearing_degrees_.from_);
  ASSERT_TRUE(line.offsets_.positive_.has_value());
  EXPECT_EQ(ol::offset_format::kMeters, line.offsets_.positive_->format_);
  EXPECT_DOUBLE_EQ(120.0, line.offsets_.positive_->value_.from_);
  ASSERT_TRUE(line.offsets_.negative_.has_value());
  EXPECT_DOUBLE_EQ(15.0, line.offsets_.negative_->value_.from_);
}

TEST(openlr, parses_xml_with_default_namespace) {
  auto xml = std::string{kLineXml};
  auto const prefixed = std::string{"openlr:"};
  for (auto pos = xml.find(prefixed); pos != std::string::npos;
       pos = xml.find(prefixed, pos)) {
    xml.erase(pos, prefixed.size());
  }
  auto const ns = std::string{"xmlns:openlr"};
  xml.replace(xml.find(ns), ns.size(), "xmlns");

  auto const line = std::get<ol::line_reference>(ol::parse_xml(xml));
  EXPECT_EQ(2U, line.points_.size());
  EXPECT_NEAR(8.655, line.last_.pos_.lng(), 1e-9);
}

TEST(openlr, parses_xml_binary_reference) {
  auto const xml = std::string{R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <BinaryLocationReferences>
    <BinaryLocationReference id="BinaryExample" version="3">
      )"} + kLineBase64 +
                   R"(
    </BinaryLocationReference>
  </BinaryLocationReferences>
</OpenLR>
)";

  auto const line = std::get<ol::line_reference>(ol::parse_xml(xml));
  EXPECT_EQ(2U, line.points_.size());
  EXPECT_NEAR(kLat1, line.points_[0].pos_.lat(), 1e-9);
}

TEST(openlr, parses_xml_geo_coordinate) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference>
      <GeoCoordinate>
        <Coordinates>
          <Longitude>8.66000</Longitude>
          <Latitude>49.88000</Latitude>
        </Coordinates>
      </GeoCoordinate>
    </PointLocationReference>
  </XMLLocationReference>
</OpenLR>
)";

  auto const point = std::get<ol::geo_coordinate_reference>(ol::parse_xml(xml));
  EXPECT_NEAR(49.88, point.pos_.lat(), 1e-9);
  EXPECT_NEAR(8.66, point.pos_.lng(), 1e-9);
}

TEST(openlr, parses_xml_point_along_line) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference>
      <PointAlongLine>
        <LocationReferencePoint>
          <Coordinates><Longitude>8.65000</Longitude><Latitude>49.87000</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>95</BEAR></LineAttributes>
          <PathAttributes><LFRCNP>FRC2</LFRCNP><DNP>120</DNP></PathAttributes>
        </LocationReferencePoint>
        <LastLocationReferencePoint>
          <Coordinates><Longitude>8.65050</Longitude><Latitude>49.87100</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>275</BEAR></LineAttributes>
        </LastLocationReferencePoint>
        <Offsets><PosOff>40</PosOff></Offsets>
        <SideOfRoad>RIGHT</SideOfRoad>
        <Orientation>WITH_LINE_DIRECTION</Orientation>
      </PointAlongLine>
    </PointLocationReference>
  </XMLLocationReference>
</OpenLR>
)";

  auto const point =
      std::get<ol::point_along_line_reference>(ol::parse_xml(xml));
  EXPECT_NEAR(49.87, point.point_.pos_.lat(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc2, point.point_.line_.frc_);
  EXPECT_NEAR(8.6505, point.last_.pos_.lng(), 1e-9);
  ASSERT_TRUE(point.positive_offset_.has_value());
  EXPECT_DOUBLE_EQ(40.0, point.positive_offset_->value_.from_);
  EXPECT_EQ(ol::side_of_road::kRight, point.side_of_road_);
  EXPECT_EQ(ol::orientation::kWithLineDirection, point.orientation_);
}

TEST(openlr, parses_xml_poi_with_access_point) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference>
      <PoiWithAccessPoint>
        <LocationReferencePoint>
          <Coordinates><Longitude>8.65000</Longitude><Latitude>49.87000</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>95</BEAR></LineAttributes>
          <PathAttributes><LFRCNP>FRC2</LFRCNP><DNP>120</DNP></PathAttributes>
        </LocationReferencePoint>
        <LastLocationReferencePoint>
          <Coordinates><Longitude>8.65050</Longitude><Latitude>49.87100</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>275</BEAR></LineAttributes>
        </LastLocationReferencePoint>
        <Offsets><PosOff>40</PosOff></Offsets>
        <Coordinates><Longitude>8.64980</Longitude><Latitude>49.87030</Latitude></Coordinates>
        <SideOfRoad>LEFT</SideOfRoad>
        <Orientation>BOTH</Orientation>
      </PoiWithAccessPoint>
    </PointLocationReference>
  </XMLLocationReference>
</OpenLR>
)";

  auto const poi =
      std::get<ol::poi_with_access_point_reference>(ol::parse_xml(xml));
  EXPECT_NEAR(49.8703, poi.poi_.lat(), 1e-9);
  EXPECT_NEAR(8.6498, poi.poi_.lng(), 1e-9);
  EXPECT_NEAR(49.87, poi.access_.point_.pos_.lat(), 1e-9);
  EXPECT_EQ(ol::side_of_road::kLeft, poi.access_.side_of_road_);
  EXPECT_EQ(ol::orientation::kBoth, poi.access_.orientation_);
}

TEST(openlr, parses_xml_area_references) {
  auto const circle_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><CircleLocationReference>
    <GeoCoordinate><Coordinates><Longitude>8.65000</Longitude><Latitude>49.87000</Latitude></Coordinates></GeoCoordinate>
    <Radius>250</Radius>
  </CircleLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const circle = std::get<ol::circle_reference>(ol::parse_xml(circle_xml));
  EXPECT_NEAR(49.87, circle.center_.lat(), 1e-9);
  EXPECT_NEAR(8.65, circle.center_.lng(), 1e-9);
  EXPECT_EQ(250U, circle.radius_m_);

  auto const rectangle_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><RectangleLocationReference>
    <Rectangle>
      <LowerLeft><Longitude>8.64000</Longitude><Latitude>49.86000</Latitude></LowerLeft>
      <UpperRight><Longitude>8.66000</Longitude><Latitude>49.87000</Latitude></UpperRight>
    </Rectangle>
  </RectangleLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const rectangle =
      std::get<ol::rectangle_reference>(ol::parse_xml(rectangle_xml));
  EXPECT_NEAR(8.64, rectangle.lower_left_.lng(), 1e-9);
  EXPECT_NEAR(49.86, rectangle.lower_left_.lat(), 1e-9);
  EXPECT_NEAR(8.66, rectangle.upper_right_.lng(), 1e-9);
  EXPECT_NEAR(49.87, rectangle.upper_right_.lat(), 1e-9);

  auto const grid_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><GridLocationReference>
    <Rectangle>
      <LowerLeft><Longitude>8.64000</Longitude><Latitude>49.86000</Latitude></LowerLeft>
      <UpperRight><Longitude>8.64300</Longitude><Latitude>49.86200</Latitude></UpperRight>
    </Rectangle>
    <NumColumns>4</NumColumns><NumRows>3</NumRows>
  </GridLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const grid = std::get<ol::grid_reference>(ol::parse_xml(grid_xml));
  EXPECT_NEAR(8.643, grid.rectangle_.upper_right_.lng(), 1e-9);
  EXPECT_NEAR(49.862, grid.rectangle_.upper_right_.lat(), 1e-9);
  EXPECT_EQ(4U, grid.num_columns_);
  EXPECT_EQ(3U, grid.num_rows_);

  auto const polygon_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><PolygonLocationReference>
    <PolygonCorners>
      <Coordinates><Longitude>8.64000</Longitude><Latitude>49.86000</Latitude></Coordinates>
      <Coordinates><Longitude>8.64000</Longitude><Latitude>49.86500</Latitude></Coordinates>
      <Coordinates><Longitude>8.64800</Longitude><Latitude>49.86500</Latitude></Coordinates>
      <Coordinates><Longitude>8.64800</Longitude><Latitude>49.86000</Latitude></Coordinates>
    </PolygonCorners>
  </PolygonLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const polygon =
      std::get<ol::polygon_reference>(ol::parse_xml(polygon_xml));
  ASSERT_EQ(4U, polygon.corners_.size());
  EXPECT_NEAR(8.648, polygon.corners_[2].lng(), 1e-9);
  EXPECT_NEAR(49.865, polygon.corners_[2].lat(), 1e-9);
}

TEST(openlr, parses_xml_closed_line_reference) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><ClosedLineLocationReference>
    <LocationReferencePoint>
      <Coordinates><Longitude>8.65000</Longitude><Latitude>49.87000</Latitude></Coordinates>
      <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>5</BEAR></LineAttributes>
      <PathAttributes><LFRCNP>FRC3</LFRCNP><DNP>300</DNP></PathAttributes>
    </LocationReferencePoint>
    <LocationReferencePoint>
      <Coordinates><Longitude>8.65300</Longitude><Latitude>49.87200</Latitude></Coordinates>
      <LineAttributes><FRC>FRC3</FRC><FOW>SINGLE_CARRIAGEWAY</FOW><BEAR>140</BEAR></LineAttributes>
      <PathAttributes><LFRCNP>FRC7</LFRCNP><DNP>470</DNP></PathAttributes>
    </LocationReferencePoint>
    <LastLine>
      <FRC>FRC2</FRC><FOW>SINGLE_CARRIAGEWAY</FOW><BEAR>240</BEAR>
    </LastLine>
  </ClosedLineLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const closed_line =
      std::get<ol::closed_line_reference>(ol::parse_xml(xml));
  ASSERT_EQ(2U, closed_line.points_.size());
  EXPECT_NEAR(8.65, closed_line.points_[0].pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc3, closed_line.points_[1].line_.frc_);
  EXPECT_EQ(ol::frc::kFrc7, closed_line.points_[1].path_.lfrcnp_);
  EXPECT_EQ(ol::frc::kFrc2, closed_line.last_line_.frc_);
  EXPECT_EQ(ol::fow::kSingleCarriageway, closed_line.last_line_.fow_);
  EXPECT_DOUBLE_EQ(240.0, closed_line.last_line_.bearing_degrees_.from_);
}

// TPEG2-OLR line: first LRP at 24 bit (403119, 2324110) = kLat1 / kLng1,
// intermediates and last relative in 1e-5 degrees. Intermediates follow
// <last> in the document, as in INRIX data.
constexpr auto const kTpegLineXml = R"(
<method xmlns:olr="http://www.tisa.org/TPEG/OLR_1_0">
  <olr:version>1.0</olr:version>
  <olr:locationReference>
    <olr:optionLinearLocationReference>
      <olr:first>
        <olr:coordinate>
          <olr:longitude>403119</olr:longitude>
          <olr:latitude>2324110</olr:latitude>
        </olr:coordinate>
        <olr:lineProperties>
          <olr:frc olr:table="olr001_FunctionalRoadClass" olr:code="2" />
          <olr:fow olr:table="olr002_FormOfWay" olr:code="2" />
          <olr:bearing><olr:value>36</olr:value></olr:bearing>
        </olr:lineProperties>
        <olr:pathProperties>
          <olr:lfrcnp olr:table="olr001_FunctionalRoadClass" olr:code="3" />
          <olr:dnp><olr:value>612</olr:value></olr:dnp>
          <olr:againstDrivingDirection>false</olr:againstDrivingDirection>
        </olr:pathProperties>
      </olr:first>
      <olr:last>
        <olr:coordinate>
          <olr:longitude>100</olr:longitude>
          <olr:latitude>-100</olr:latitude>
        </olr:coordinate>
        <olr:lineProperties>
          <olr:frc olr:table="olr001_FunctionalRoadClass" olr:code="5" />
          <olr:fow olr:table="olr002_FormOfWay" olr:code="3" />
          <olr:bearing><olr:value>0</olr:value></olr:bearing>
        </olr:lineProperties>
      </olr:last>
      <olr:intermediates>
        <olr:coordinate>
          <olr:longitude>300</olr:longitude>
          <olr:latitude>400</olr:latitude>
        </olr:coordinate>
        <olr:lineProperties>
          <olr:frc olr:table="olr001_FunctionalRoadClass" olr:code="3" />
          <olr:fow olr:table="olr002_FormOfWay" olr:code="3" />
          <olr:bearing><olr:value>164</olr:value></olr:bearing>
        </olr:lineProperties>
        <olr:pathProperties>
          <olr:lfrcnp olr:table="olr001_FunctionalRoadClass" olr:code="5" />
          <olr:dnp><olr:value>240</olr:value></olr:dnp>
          <olr:againstDrivingDirection>false</olr:againstDrivingDirection>
        </olr:pathProperties>
      </olr:intermediates>
      <olr:intermediates>
        <olr:coordinate>
          <olr:longitude>100</olr:longitude>
          <olr:latitude>-50</olr:latitude>
        </olr:coordinate>
        <olr:lineProperties>
          <olr:frc olr:table="olr001_FunctionalRoadClass" olr:code="5" />
          <olr:fow olr:table="olr002_FormOfWay" olr:code="3" />
          <olr:bearing><olr:value>200</olr:value></olr:bearing>
        </olr:lineProperties>
        <olr:pathProperties>
          <olr:lfrcnp olr:table="olr001_FunctionalRoadClass" olr:code="5" />
          <olr:dnp><olr:value>130</olr:value></olr:dnp>
          <olr:againstDrivingDirection>false</olr:againstDrivingDirection>
        </olr:pathProperties>
      </olr:intermediates>
      <olr:positiveOffset><olr:value>30</olr:value></olr:positiveOffset>
      <olr:negativeOffset><olr:value>12</olr:value></olr:negativeOffset>
    </olr:optionLinearLocationReference>
  </olr:locationReference>
</method>
)";

TEST(openlr, parses_tpeg_xml_line_reference) {
  auto const line = std::get<ol::line_reference>(ol::parse_xml(kTpegLineXml));

  ASSERT_EQ(3U, line.points_.size());
  EXPECT_NEAR(kLat1, line.points_[0].pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1, line.points_[0].pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc2, line.points_[0].line_.frc_);
  EXPECT_EQ(ol::fow::kMultipleCarriageway, line.points_[0].line_.fow_);
  EXPECT_DOUBLE_EQ(49.921875, line.points_[0].line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(51.328125, line.points_[0].line_.bearing_degrees_.to_);
  EXPECT_EQ(ol::frc::kFrc3, line.points_[0].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(612.0, line.points_[0].path_.dnp_meters_.from_);
  EXPECT_DOUBLE_EQ(612.0, line.points_[0].path_.dnp_meters_.to_);

  EXPECT_NEAR(kLat1 + 0.004, line.points_[1].pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 + 0.003, line.points_[1].pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc3, line.points_[1].line_.frc_);
  EXPECT_EQ(ol::fow::kSingleCarriageway, line.points_[1].line_.fow_);
  EXPECT_DOUBLE_EQ(229.921875, line.points_[1].line_.bearing_degrees_.from_);
  EXPECT_EQ(ol::frc::kFrc5, line.points_[1].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(240.0, line.points_[1].path_.dnp_meters_.from_);

  EXPECT_NEAR(kLat1 + 0.0035, line.points_[2].pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 + 0.004, line.points_[2].pos_.lng(), 1e-9);
  EXPECT_DOUBLE_EQ(130.0, line.points_[2].path_.dnp_meters_.from_);

  EXPECT_NEAR(kLat1 + 0.0025, line.last_.pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 + 0.005, line.last_.pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc5, line.last_.line_.frc_);
  EXPECT_DOUBLE_EQ(-0.703125, line.last_.line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(0.703125, line.last_.line_.bearing_degrees_.to_);

  ASSERT_TRUE(line.offsets_.positive_.has_value());
  EXPECT_EQ(ol::offset_format::kMeters, line.offsets_.positive_->format_);
  EXPECT_DOUBLE_EQ(30.0, line.offsets_.positive_->value_.from_);
  ASSERT_TRUE(line.offsets_.negative_.has_value());
  EXPECT_DOUBLE_EQ(12.0, line.offsets_.negative_->value_.to_);
}

TEST(openlr, parses_tpeg_xml_line_without_offsets) {
  auto xml = std::string{kTpegLineXml};
  for (auto const tag : {"positiveOffset", "negativeOffset"}) {
    auto const from = xml.find(std::string{"<olr:"} + tag);
    auto const end_tag = std::string{"</olr:"} + tag + ">";
    auto const to = xml.find(end_tag) + end_tag.size();
    xml.erase(from, to - from);
  }
  auto const line = std::get<ol::line_reference>(ol::parse_xml(xml));
  EXPECT_EQ(3U, line.points_.size());
  EXPECT_FALSE(line.offsets_.positive_.has_value());
  EXPECT_FALSE(line.offsets_.negative_.has_value());
}

TEST(openlr, parses_individual_dictionary_records) {
  auto const refs = [] {
    auto xml = std::string{"<dictionary><record>"} + kLineXml +
               "</record><record>" + kTpegLineXml + "</record></dictionary>";
    xml.replace(xml.find(">612<"), 5U, "> 612 <");
    auto doc = pugi::xml_document{};
    EXPECT_TRUE(doc.load_string(xml.c_str()));
    auto result = std::vector<ol::line_reference>{};
    for (auto const record : doc.document_element().children("record")) {
      result.push_back(std::get<ol::line_reference>(ol::parse_xml(record)));
    }
    return result;
  }();
  ASSERT_EQ(2U, refs.size());
  EXPECT_DOUBLE_EQ(610, refs[0].points_.front().path_.dnp_meters_.from_);
  EXPECT_DOUBLE_EQ(612, refs[1].points_.front().path_.dnp_meters_.from_);
  EXPECT_THROW(ol::parse_xml(pugi::xml_node{}), std::runtime_error);
}

TEST(openlr, limits_dnp_in_both_xml_formats) {
  auto const check = [](std::string xml, std::string_view const value) {
    auto const pos = xml.find(value);
    ASSERT_NE(std::string::npos, pos);
    xml.replace(pos, value.size(), ">15000<");
    EXPECT_NO_THROW(ol::parse_xml(xml));
    xml.replace(pos, 7U, ">15001<");
    EXPECT_THROW(ol::parse_xml(xml), std::runtime_error);
  };
  check(kLineXml, ">610<");
  check(kTpegLineXml, ">612<");
}

TEST(openlr, rejects_invalid_tpeg_xml_line) {
  auto const replace = [](std::string_view const from,
                          std::string_view const to) {
    auto xml = std::string{kTpegLineXml};
    EXPECT_NE(std::string::npos, xml.find(from));
    for (auto pos = xml.find(from); pos != std::string::npos;
         pos = xml.find(from, pos + to.size())) {
      xml.replace(pos, from.size(), to);
    }
    return xml;
  };
  EXPECT_THROW(ol::parse_xml(replace("olr:code=\"5\"", "olr:code=\"8\"")),
               std::runtime_error);
  EXPECT_THROW(ol::parse_xml(replace("olr:code=\"5\"", "")),
               std::runtime_error);
  EXPECT_THROW(ol::parse_xml(replace("<olr:value>36<", "<olr:value>256<")),
               std::runtime_error);
  EXPECT_THROW(ol::parse_xml(replace(">403119<", ">8388608<")),
               std::runtime_error);
  EXPECT_THROW(ol::parse_xml(replace("<olr:dnp><olr:value>612<",
                                     "<olr:dnp><olr:value>-1<")),
               std::runtime_error);
  EXPECT_THROW(ol::parse_xml(replace("olr:last>", "olr:lastx>")),
               std::runtime_error);
}

TEST(openlr, parses_binary_line_reference) {
  auto const line =
      std::get<ol::line_reference>(ol::parse_binary_base64(kLineBase64));

  ASSERT_EQ(2U, line.points_.size());
  EXPECT_NEAR(kLat1, line.points_[0].pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1, line.points_[0].pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc2, line.points_[0].line_.frc_);
  EXPECT_EQ(ol::fow::kMultipleCarriageway, line.points_[0].line_.fow_);
  EXPECT_DOUBLE_EQ(45.0, line.points_[0].line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(56.25, line.points_[0].line_.bearing_degrees_.to_);
  EXPECT_EQ(ol::frc::kFrc3, line.points_[0].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(585.9375, line.points_[0].path_.dnp_meters_.from_);
  EXPECT_DOUBLE_EQ(644.53125, line.points_[0].path_.dnp_meters_.to_);

  EXPECT_NEAR(kLat1 + 0.004, line.points_[1].pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 + 0.003, line.points_[1].pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc3, line.points_[1].line_.frc_);
  EXPECT_EQ(ol::fow::kSingleCarriageway, line.points_[1].line_.fow_);
  EXPECT_DOUBLE_EQ(225.0, line.points_[1].line_.bearing_degrees_.from_);
  EXPECT_EQ(ol::frc::kFrc5, line.points_[1].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(234.375, line.points_[1].path_.dnp_meters_.from_);

  EXPECT_NEAR(kLat1 + 0.0025, line.last_.pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 + 0.005, line.last_.pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc5, line.last_.line_.frc_);
  EXPECT_EQ(ol::fow::kSingleCarriageway, line.last_.line_.fow_);
  EXPECT_DOUBLE_EQ(303.75, line.last_.line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(315.0, line.last_.line_.bearing_degrees_.to_);

  ASSERT_TRUE(line.offsets_.positive_.has_value());
  EXPECT_EQ(ol::offset_format::kRelative, line.offsets_.positive_->format_);
  EXPECT_DOUBLE_EQ(0.25, line.offsets_.positive_->value_.from_);
  EXPECT_DOUBLE_EQ(0.25390625, line.offsets_.positive_->value_.to_);
  EXPECT_FALSE(line.offsets_.negative_.has_value());
}

TEST(openlr, parses_two_point_binary_line_with_both_offsets) {
  auto const line = std::get<ol::line_reference>(ol::parse_binary(
      openlr_bytes({0x0B, 0x06, 0x26, 0xAF, 0x23, 0x76, 0x8E, 0x1B, 0x68, 0x02,
                    0x00, 0xC8, 0x00, 0x00, 0x1B, 0x78, 0x10, 0x20})));

  ASSERT_EQ(1U, line.points_.size());
  EXPECT_EQ(ol::frc::kFrc3, line.points_[0].line_.frc_);
  EXPECT_EQ(ol::frc::kFrc3, line.points_[0].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(90.0, line.points_[0].line_.bearing_degrees_.from_);
  EXPECT_NEAR(kLng1 + 0.002, line.last_.pos_.lng(), 1e-9);
  EXPECT_DOUBLE_EQ(270.0, line.last_.line_.bearing_degrees_.from_);
  ASSERT_TRUE(line.offsets_.positive_.has_value());
  ASSERT_TRUE(line.offsets_.negative_.has_value());
  EXPECT_DOUBLE_EQ(0.0625, line.offsets_.positive_->value_.from_);
  EXPECT_DOUBLE_EQ(0.125, line.offsets_.negative_->value_.from_);
}

TEST(openlr, parses_binary_geo_coordinate) {
  auto const point = std::get<ol::geo_coordinate_reference>(ol::parse_binary(
      openlr_bytes({0x23, 0x06, 0x28, 0x81, 0x23, 0x78, 0x60})));

  EXPECT_NEAR(49.87997889518738, point.pos_.lat(), 1e-9);
  EXPECT_NEAR(8.65998387336731, point.pos_.lng(), 1e-9);
}

TEST(openlr, reads_signed_coordinates_big_endian) {
  auto const point = std::get<ol::geo_coordinate_reference>(ol::parse_binary(
      openlr_bytes({0x23, 0xFE, 0xDC, 0xBB, 0x01, 0x23, 0x45})));
  EXPECT_DOUBLE_EQ(ol::decode_absolute_coordinate(-0x12345), point.pos_.lng());
  EXPECT_DOUBLE_EQ(ol::decode_absolute_coordinate(0x12345), point.pos_.lat());
}

TEST(openlr, parses_binary_point_along_line) {
  auto const point = std::get<ol::point_along_line_reference>(ol::parse_binary(
      openlr_bytes({0x2B, 0x06, 0x26, 0xAF, 0x23, 0x76, 0x8E, 0x52, 0x48, 0x02,
                    0x00, 0x32, 0x00, 0x64, 0x52, 0x58, 0x80})));

  EXPECT_NEAR(kLat1, point.point_.pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1, point.point_.pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc2, point.point_.line_.frc_);
  EXPECT_DOUBLE_EQ(90.0, point.point_.line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(117.1875, point.point_.path_.dnp_meters_.from_);
  EXPECT_NEAR(kLat1 + 0.001, point.last_.pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 + 0.0005, point.last_.pos_.lng(), 1e-9);
  EXPECT_EQ(ol::orientation::kWithLineDirection, point.orientation_);
  EXPECT_EQ(ol::side_of_road::kRight, point.side_of_road_);
  ASSERT_TRUE(point.positive_offset_.has_value());
  EXPECT_DOUBLE_EQ(0.5, point.positive_offset_->value_.from_);
}

TEST(openlr, parses_binary_poi_with_access_point) {
  auto const poi = std::get<ol::poi_with_access_point_reference>(
      ol::parse_binary(openlr_bytes(
          {0x2B, 0x06, 0x26, 0xAF, 0x23, 0x76, 0x8E, 0x52, 0x48, 0x02, 0x00,
           0x32, 0x00, 0x64, 0x52, 0x58, 0x80, 0xFF, 0xEC, 0x00, 0x1E})));

  EXPECT_NEAR(kLat1, poi.access_.point_.pos_.lat(), 1e-9);
  EXPECT_NEAR(kLat1 + 0.0003, poi.poi_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 - 0.0002, poi.poi_.lng(), 1e-9);
  EXPECT_EQ(ol::side_of_road::kRight, poi.access_.side_of_road_);
}

TEST(openlr, parses_binary_area_references) {
  auto const small_circle = std::get<ol::circle_reference>(ol::parse_binary(
      openlr_bytes({0x03, 0x06, 0x26, 0xAF, 0x23, 0x76, 0x8E, 0xAA})));
  EXPECT_NEAR(kLat1, small_circle.center_.lat(), 1e-9);
  EXPECT_NEAR(kLng1, small_circle.center_.lng(), 1e-9);
  EXPECT_EQ(170U, small_circle.radius_m_);

  auto const circle = std::get<ol::circle_reference>(ol::parse_binary(
      openlr_bytes({0x03, 0x06, 0x26, 0xAF, 0x23, 0x76, 0x8E, 0x01, 0x2C})));
  EXPECT_EQ(300U, circle.radius_m_);

  auto const rectangle =
      std::get<ol::rectangle_reference>(ol::parse_binary(openlr_bytes(
          {0x43, 0x06, 0x24, 0xDD, 0x23, 0x74, 0xBC, 0x07, 0xD0, 0x03, 0xE8})));
  EXPECT_NEAR(kLat2, rectangle.lower_left_.lat(), 1e-9);
  EXPECT_NEAR(kLng2, rectangle.lower_left_.lng(), 1e-9);
  EXPECT_NEAR(kLat2 + 0.01, rectangle.upper_right_.lat(), 1e-9);
  EXPECT_NEAR(kLng2 + 0.02, rectangle.upper_right_.lng(), 1e-9);

  auto const grid = std::get<ol::grid_reference>(ol::parse_binary(
      openlr_bytes({0x43, 0x06, 0x24, 0xDD, 0x23, 0x74, 0xBC, 0x01, 0x2C, 0x00,
                    0xC8, 0x00, 0x04, 0x00, 0x03})));
  EXPECT_NEAR(kLat2 + 0.002, grid.rectangle_.upper_right_.lat(), 1e-9);
  EXPECT_NEAR(kLng2 + 0.003, grid.rectangle_.upper_right_.lng(), 1e-9);
  EXPECT_EQ(4U, grid.num_columns_);
  EXPECT_EQ(3U, grid.num_rows_);

  auto const polygon = std::get<ol::polygon_reference>(ol::parse_binary(
      openlr_bytes({0x13, 0x06, 0x24, 0xDD, 0x23, 0x74, 0xBC, 0x00, 0x00, 0x01,
                    0xF4, 0x03, 0x20, 0x00, 0x00, 0x00, 0x00, 0xFE, 0x0C})));
  ASSERT_EQ(4U, polygon.corners_.size());
  EXPECT_NEAR(kLat2, polygon.corners_[0].lat(), 1e-9);
  EXPECT_NEAR(kLat2 + 0.005, polygon.corners_[1].lat(), 1e-9);
  EXPECT_NEAR(kLng2 + 0.008, polygon.corners_[2].lng(), 1e-9);
  EXPECT_NEAR(kLat2, polygon.corners_[3].lat(), 1e-9);
}

TEST(openlr, parses_binary_closed_line_reference) {
  auto const closed_line = std::get<ol::closed_line_reference>(ol::parse_binary(
      openlr_bytes({0x5B, 0x06, 0x26, 0xAF, 0x23, 0x76, 0x8E, 0x12, 0x60, 0x05,
                    0x01, 0x2C, 0x00, 0xC8, 0x1B, 0xEC, 0x08, 0x13, 0x15})));

  ASSERT_EQ(2U, closed_line.points_.size());
  EXPECT_NEAR(kLat1, closed_line.points_[0].pos_.lat(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc2, closed_line.points_[0].line_.frc_);
  EXPECT_EQ(ol::fow::kMultipleCarriageway, closed_line.points_[0].line_.fow_);
  EXPECT_EQ(ol::frc::kFrc3, closed_line.points_[0].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(292.96875, closed_line.points_[0].path_.dnp_meters_.from_);

  EXPECT_NEAR(kLat1 + 0.002, closed_line.points_[1].pos_.lat(), 1e-9);
  EXPECT_NEAR(kLng1 + 0.003, closed_line.points_[1].pos_.lng(), 1e-9);
  EXPECT_EQ(ol::frc::kFrc3, closed_line.points_[1].line_.frc_);
  EXPECT_EQ(ol::frc::kFrc7, closed_line.points_[1].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(468.75, closed_line.points_[1].path_.dnp_meters_.from_);

  EXPECT_EQ(ol::frc::kFrc2, closed_line.last_line_.frc_);
  EXPECT_EQ(ol::fow::kSingleCarriageway, closed_line.last_line_.fow_);
  EXPECT_DOUBLE_EQ(236.25, closed_line.last_line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(247.5, closed_line.last_line_.bearing_degrees_.to_);
}

TEST(openlr, parses_two_point_binary_closed_line_reference) {
  auto const closed_line = std::get<ol::closed_line_reference>(
      ol::parse_binary(openlr_bytes({0x5B, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                     0x12, 0x48, 0x04, 0x13, 0x18})));
  ASSERT_EQ(1U, closed_line.points_.size());
  EXPECT_EQ(ol::frc::kFrc2, closed_line.points_[0].line_.frc_);
  EXPECT_EQ(ol::frc::kFrc2, closed_line.points_[0].path_.lfrcnp_);
  EXPECT_EQ(ol::frc::kFrc2, closed_line.last_line_.frc_);
  EXPECT_DOUBLE_EQ(270.0, closed_line.last_line_.bearing_degrees_.from_);
}

TEST(openlr, rejects_malformed_xml) {
  EXPECT_THROW(ol::parse_xml("<OpenLR>"), std::runtime_error);
}

TEST(openlr, rejects_unsupported_xml_point_reference) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference/>
  </XMLLocationReference>
</OpenLR>
)";
  EXPECT_THROW(ol::parse_xml(xml), std::runtime_error);
}

TEST(openlr, rejects_invalid_xml_area_reference) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><CircleLocationReference>
    <GeoCoordinate><Coordinates><Longitude>8.65</Longitude><Latitude>49.87</Latitude></Coordinates></GeoCoordinate>
    <Radius>0</Radius>
  </CircleLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  EXPECT_THROW(ol::parse_xml(xml), std::runtime_error);
}

TEST(openlr, parses_xml_coordinates) {
  constexpr auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <PointLocationReference>
    <GeoCoordinate><Coordinates><Longitude>-73.98765</Longitude><Latitude>+40.7128</Latitude></Coordinates></GeoCoordinate>
  </PointLocationReference>
</OpenLR>)";
  auto const point = std::get<ol::geo_coordinate_reference>(ol::parse_xml(xml));
  EXPECT_NEAR(40.7128, point.pos_.lat(), 1e-9);
  EXPECT_NEAR(-73.98765, point.pos_.lng(), 1e-9);
}

TEST(openlr, rejects_invalid_xml_number) {
  constexpr auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <PointLocationReference>
    <GeoCoordinate><Coordinates><Longitude>8,65</Longitude><Latitude>49.87</Latitude></Coordinates></GeoCoordinate>
  </PointLocationReference>
</OpenLR>)";
  EXPECT_THROW(ol::parse_xml(xml), std::runtime_error);
}

TEST(openlr, rejects_out_of_range_xml_integer) {
  constexpr auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <AreaLocationReference>
    <CircleLocationReference>
      <GeoCoordinate><Coordinates><Longitude>8</Longitude><Latitude>49</Latitude></Coordinates></GeoCoordinate>
      <Radius>999999999999999999999999</Radius>
    </CircleLocationReference>
  </AreaLocationReference>
</OpenLR>)";
  EXPECT_THROW(ol::parse_xml(xml), std::runtime_error);
}

TEST(openlr, rejects_xml_closed_line_without_last_line) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><ClosedLineLocationReference>
    <LocationReferencePoint>
      <Coordinates><Longitude>0.0</Longitude><Latitude>0.0</Latitude></Coordinates>
      <LineAttributes><FRC>FRC2</FRC><FOW>SINGLE_CARRIAGEWAY</FOW><BEAR>90</BEAR></LineAttributes>
      <PathAttributes><LFRCNP>FRC2</LFRCNP><DNP>100</DNP></PathAttributes>
    </LocationReferencePoint>
    <LastLocationReferencePoint>
      <Coordinates><Longitude>0.001</Longitude><Latitude>0.0</Latitude></Coordinates>
      <LineAttributes><FRC>FRC2</FRC><FOW>SINGLE_CARRIAGEWAY</FOW><BEAR>270</BEAR></LineAttributes>
    </LastLocationReferencePoint>
  </ClosedLineLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  EXPECT_THROW(ol::parse_xml(xml), std::runtime_error);
}

TEST(openlr, rejects_inconsistent_binary_offset_flags) {
  auto bytes = std::vector<std::byte>(16);
  bytes[0] = std::byte{0x0B};
  bytes[15] = std::byte{0x40};
  EXPECT_THROW(ol::parse_binary(bytes), std::runtime_error);
  bytes[15] = std::byte{0};
  bytes.push_back(std::byte{1});
  EXPECT_THROW(ol::parse_binary(bytes), std::runtime_error);
  bytes.resize(19);
  EXPECT_THROW(ol::parse_binary(bytes), std::runtime_error);
}

TEST(openlr, rejects_short_binary) {
  EXPECT_THROW(ol::parse_binary(openlr_bytes({0x0B})), std::runtime_error);
}

TEST(openlr, rejects_binary_point_along_line_with_negative_offset) {
  EXPECT_THROW(ol::parse_binary(openlr_bytes(
                   {0x2B, 0x06, 0x26, 0xAF, 0x23, 0x76, 0x8E, 0x52, 0x48, 0x02,
                    0x00, 0x32, 0x00, 0x64, 0x52, 0x38})),
               std::runtime_error);
}

TEST(openlr, rejects_unsupported_binary_version) {
  EXPECT_THROW(ol::parse_binary(openlr_bytes({0x0A})), std::runtime_error);
}

TEST(openlr, rejects_invalid_base64_padding) {
  EXPECT_THROW(ol::parse_binary_base64("A=AA"), std::runtime_error);
}

TEST(openlr, rejects_short_binary_closed_line_area) {
  EXPECT_THROW(ol::parse_binary(openlr_bytes({0x5B})), std::runtime_error);
}

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "osr/openlr.h"

using namespace testing;

namespace {

// Physical-format examples from the OpenLR White Paper, version 1.5,
// chapter 13.
constexpr auto const kLineXml = R"(
<openlr:OpenLR xmlns:openlr="http://www.openlr.org/openlr">
  <openlr:LocationID>ExampleLocation</openlr:LocationID>
  <openlr:XMLLocationReference>
    <openlr:LineLocationReference>
      <openlr:LocationReferencePoint>
        <openlr:Coordinates>
          <openlr:Longitude>6.12683</openlr:Longitude>
          <openlr:Latitude>49.60851</openlr:Latitude>
        </openlr:Coordinates>
        <openlr:LineAttributes>
          <openlr:FRC>FRC3</openlr:FRC>
          <openlr:FOW>MULTIPLE_CARRIAGEWAY</openlr:FOW>
          <openlr:BEAR>135</openlr:BEAR>
        </openlr:LineAttributes>
        <openlr:PathAttributes>
          <openlr:LFRCNP>FRC3</openlr:LFRCNP>
          <openlr:DNP>561</openlr:DNP>
        </openlr:PathAttributes>
      </openlr:LocationReferencePoint>
      <openlr:LocationReferencePoint>
        <openlr:Coordinates>
          <openlr:Longitude>6.12838</openlr:Longitude>
          <openlr:Latitude>49.60398</openlr:Latitude>
        </openlr:Coordinates>
        <openlr:LineAttributes>
          <openlr:FRC>FRC3</openlr:FRC>
          <openlr:FOW>SINGLE_CARRIAGEWAY</openlr:FOW>
          <openlr:BEAR>227</openlr:BEAR>
        </openlr:LineAttributes>
        <openlr:PathAttributes>
          <openlr:LFRCNP>FRC5</openlr:LFRCNP>
          <openlr:DNP>274</openlr:DNP>
        </openlr:PathAttributes>
      </openlr:LocationReferencePoint>
      <openlr:LastLocationReferencePoint>
        <openlr:Coordinates>
          <openlr:Longitude>6.12817</openlr:Longitude>
          <openlr:Latitude>49.60305</openlr:Latitude>
        </openlr:Coordinates>
        <openlr:LineAttributes>
          <openlr:FRC>FRC5</openlr:FRC>
          <openlr:FOW>SINGLE_CARRIAGEWAY</openlr:FOW>
          <openlr:BEAR>290</openlr:BEAR>
        </openlr:LineAttributes>
      </openlr:LastLocationReferencePoint>
      <openlr:Offsets>
        <openlr:PosOff>150</openlr:PosOff>
        <openlr:NegOff>20</openlr:NegOff>
      </openlr:Offsets>
    </openlr:LineLocationReference>
  </openlr:XMLLocationReference>
</openlr:OpenLR>
)";

osr::openlr::line_location_reference const& get_line(
    osr::openlr::location_reference const& ref) {
  return std::get<osr::openlr::line_location_reference>(ref);
}

osr::openlr::point_location_reference const& get_point(
    osr::openlr::location_reference const& ref) {
  return std::get<osr::openlr::point_location_reference>(ref);
}

osr::openlr::area_location_reference const& get_area(
    osr::openlr::location_reference const& ref) {
  return std::get<osr::openlr::area_location_reference>(ref);
}

void add_s24(std::vector<std::byte>& bytes, std::int32_t const value) {
  bytes.push_back(static_cast<std::byte>((value >> 16U) & 0xFF));
  bytes.push_back(static_cast<std::byte>((value >> 8U) & 0xFF));
  bytes.push_back(static_cast<std::byte>(value & 0xFF));
}

}  // namespace

TEST(openlr, parses_xml_line_reference) {
  auto const line = get_line(osr::openlr::parse_xml(kLineXml));

  ASSERT_EQ(2U, line.points_.size());
  EXPECT_NEAR(49.60851, line.points_[0].pos_.lat(), 1e-6);
  EXPECT_NEAR(6.12683, line.points_[0].pos_.lng(), 1e-6);
  EXPECT_EQ(osr::openlr::frc::kFrc3, line.points_[0].line_.frc_);
  EXPECT_EQ(osr::openlr::fow::kMultipleCarriageway, line.points_[0].line_.fow_);
  EXPECT_DOUBLE_EQ(135.0, line.points_[0].line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(135.0, line.points_[0].line_.bearing_degrees_.to_);
  EXPECT_EQ(osr::openlr::frc::kFrc3, line.points_[0].path_.lfrcnp_);
  EXPECT_DOUBLE_EQ(561.0, line.points_[0].path_.dnp_meters_.from_);

  EXPECT_NEAR(49.60305, line.last_.pos_.lat(), 1e-6);
  EXPECT_NEAR(6.12817, line.last_.pos_.lng(), 1e-6);
  EXPECT_EQ(osr::openlr::frc::kFrc5, line.last_.line_.frc_);
  EXPECT_EQ(osr::openlr::fow::kSingleCarriageway, line.last_.line_.fow_);
  ASSERT_TRUE(line.offsets_.positive_.has_value());
  EXPECT_EQ(osr::openlr::offset_format::kMeters,
            line.offsets_.positive_->format_);
  EXPECT_DOUBLE_EQ(150.0, line.offsets_.positive_->value_.from_);
  ASSERT_TRUE(line.offsets_.negative_.has_value());
  EXPECT_DOUBLE_EQ(20.0, line.offsets_.negative_->value_.from_);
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

  auto const line = get_line(osr::openlr::parse_xml(xml));
  EXPECT_EQ(2U, line.points_.size());
  EXPECT_NEAR(6.12817, line.last_.pos_.lng(), 1e-6);
}

TEST(openlr, parses_xml_binary_reference) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <BinaryLocationReferences>
    <BinaryLocationReference id="BinaryExample" version="3">
      CwRbWyNG9RpsCQCb/jsbtAT/6/+jK1lE
    </BinaryLocationReference>
  </BinaryLocationReferences>
</OpenLR>
)";

  auto const line = get_line(osr::openlr::parse_xml(xml));
  EXPECT_EQ(2U, line.points_.size());
  EXPECT_NEAR(49.60850, line.points_[0].pos_.lat(), 3e-5);
}

TEST(openlr, parses_xml_geo_coordinate) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference>
      <GeoCoordinate>
        <Coordinates>
          <Longitude>6.12699</Longitude>
          <Latitude>49.60728</Latitude>
        </Coordinates>
      </GeoCoordinate>
    </PointLocationReference>
  </XMLLocationReference>
</OpenLR>
)";

  auto const point = std::get<osr::openlr::geo_coordinate_reference>(
      get_point(osr::openlr::parse_xml(xml)));
  EXPECT_NEAR(49.60728, point.pos_.lat(), 1e-6);
  EXPECT_NEAR(6.12699, point.pos_.lng(), 1e-6);
}

TEST(openlr, parses_xml_point_along_line) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference>
      <PointAlongLine>
        <LocationReferencePoint>
          <Coordinates><Longitude>6.12829</Longitude><Latitude>49.60597</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>202</BEAR></LineAttributes>
          <PathAttributes><LFRCNP>FRC2</LFRCNP><DNP>92</DNP></PathAttributes>
        </LocationReferencePoint>
        <LastLocationReferencePoint>
          <Coordinates><Longitude>6.12779</Longitude><Latitude>49.60521</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>227</BEAR></LineAttributes>
        </LastLocationReferencePoint>
        <Offsets><PosOff>28</PosOff></Offsets>
        <SideOfRoad>LEFT</SideOfRoad>
        <Orientation>NO_ORIENTATION_OR_UNKNOWN</Orientation>
      </PointAlongLine>
    </PointLocationReference>
  </XMLLocationReference>
</OpenLR>
)";

  auto const point = std::get<osr::openlr::point_along_line_reference>(
      get_point(osr::openlr::parse_xml(xml)));
  EXPECT_NEAR(49.60597, point.point_.pos_.lat(), 1e-6);
  EXPECT_EQ(osr::openlr::frc::kFrc2, point.point_.line_.frc_);
  ASSERT_TRUE(point.offsets_.positive_.has_value());
  EXPECT_DOUBLE_EQ(28.0, point.offsets_.positive_->value_.from_);
  EXPECT_EQ(osr::openlr::side_of_road::kLeft, point.side_of_road_);
  EXPECT_EQ(osr::openlr::orientation::kNoOrientationOrUnknown,
            point.orientation_);
}

TEST(openlr, parses_xml_poi_with_access_point) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference>
      <PoiWithAccessPoint>
        <LocationReferencePoint>
          <Coordinates><Longitude>6.12829</Longitude><Latitude>49.60597</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>202</BEAR></LineAttributes>
          <PathAttributes><LFRCNP>FRC2</LFRCNP><DNP>92</DNP></PathAttributes>
        </LocationReferencePoint>
        <LastLocationReferencePoint>
          <Coordinates><Longitude>6.12779</Longitude><Latitude>49.60521</Latitude></Coordinates>
          <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>227</BEAR></LineAttributes>
        </LastLocationReferencePoint>
        <Offsets><PosOff>28</PosOff></Offsets>
        <Coordinates><Longitude>6.12699</Longitude><Latitude>49.60728</Latitude></Coordinates>
        <SideOfRoad>LEFT</SideOfRoad>
        <Orientation>NO_ORIENTATION_OR_UNKNOWN</Orientation>
      </PoiWithAccessPoint>
    </PointLocationReference>
  </XMLLocationReference>
</OpenLR>
)";

  auto const poi = std::get<osr::openlr::poi_with_access_point_reference>(
      get_point(osr::openlr::parse_xml(xml)));
  EXPECT_NEAR(49.60728, poi.poi_.lat(), 1e-6);
  EXPECT_NEAR(6.12699, poi.poi_.lng(), 1e-6);
  EXPECT_EQ(osr::openlr::side_of_road::kLeft, poi.access_.side_of_road_);
  EXPECT_EQ(osr::openlr::orientation::kNoOrientationOrUnknown,
            poi.access_.orientation_);
}

TEST(openlr, parses_xml_area_references) {
  auto const circle_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><CircleLocationReference>
    <GeoCoordinate><Coordinates><Longitude>6.12699</Longitude><Latitude>49.60728</Latitude></Coordinates></GeoCoordinate>
    <Radius>100</Radius>
  </CircleLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const circle = std::get<osr::openlr::circle_area_reference>(
      get_area(osr::openlr::parse_xml(circle_xml)));
  EXPECT_NEAR(49.60728, circle.center_.lat(), 1e-9);
  EXPECT_NEAR(6.12699, circle.center_.lng(), 1e-9);
  EXPECT_EQ(100U, circle.radius_m_);

  auto const rectangle_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><RectangleLocationReference>
    <Rectangle>
      <LowerLeft><Longitude>6.12555</Longitude><Latitude>49.60586</Latitude></LowerLeft>
      <UpperRight><Longitude>6.12875</Longitude><Latitude>49.60711</Latitude></UpperRight>
    </Rectangle>
  </RectangleLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const rectangle = std::get<osr::openlr::rectangle_area_reference>(
      get_area(osr::openlr::parse_xml(rectangle_xml)));
  EXPECT_NEAR(6.12555, rectangle.lower_left_.lng(), 1e-9);
  EXPECT_NEAR(49.60586, rectangle.lower_left_.lat(), 1e-9);
  EXPECT_NEAR(6.12875, rectangle.upper_right_.lng(), 1e-9);
  EXPECT_NEAR(49.60711, rectangle.upper_right_.lat(), 1e-9);

  auto const grid_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><GridLocationReference>
    <Rectangle>
      <LowerLeft><Longitude>6.12555</Longitude><Latitude>49.60586</Latitude></LowerLeft>
      <UpperRight><Longitude>6.126291</Longitude><Latitude>49.606170</Latitude></UpperRight>
    </Rectangle>
    <NumColumns>5</NumColumns><NumRows>3</NumRows>
  </GridLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const grid = std::get<osr::openlr::grid_area_reference>(
      get_area(osr::openlr::parse_xml(grid_xml)));
  EXPECT_NEAR(6.126291, grid.rectangle_.upper_right_.lng(), 1e-9);
  EXPECT_NEAR(49.606170, grid.rectangle_.upper_right_.lat(), 1e-9);
  EXPECT_EQ(5U, grid.num_columns_);
  EXPECT_EQ(3U, grid.num_rows_);

  auto const polygon_xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><PolygonLocationReference>
    <PolygonCorners>
      <Coordinates><Longitude>6.12549</Longitude><Latitude>49.60576</Latitude></Coordinates>
      <Coordinates><Longitude>6.12903</Longitude><Latitude>49.60591</Latitude></Coordinates>
      <Coordinates><Longitude>6.12739</Longitude><Latitude>49.60834</Latitude></Coordinates>
      <Coordinates><Longitude>6.12657</Longitude><Latitude>49.60870</Latitude></Coordinates>
      <Coordinates><Longitude>6.12492</Longitude><Latitude>49.60795</Latitude></Coordinates>
    </PolygonCorners>
  </PolygonLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const polygon = std::get<osr::openlr::polygon_area_reference>(
      get_area(osr::openlr::parse_xml(polygon_xml)));
  ASSERT_EQ(5U, polygon.corners_.size());
  EXPECT_NEAR(6.12739, polygon.corners_[2].lng(), 1e-9);
  EXPECT_NEAR(49.60870, polygon.corners_[3].lat(), 1e-9);
}

TEST(openlr, parses_xml_closed_line_area_reference) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><ClosedLineLocationReference>
    <LocationReferencePoint>
      <Coordinates><Longitude>6.12829</Longitude><Latitude>49.60597</Latitude></Coordinates>
      <LineAttributes><FRC>FRC2</FRC><FOW>MULTIPLE_CARRIAGEWAY</FOW><BEAR>134</BEAR></LineAttributes>
      <PathAttributes><LFRCNP>FRC3</LFRCNP><DNP>246</DNP></PathAttributes>
    </LocationReferencePoint>
    <LocationReferencePoint>
      <Coordinates><Longitude>6.12838</Longitude><Latitude>49.60398</Latitude></Coordinates>
      <LineAttributes><FRC>FRC3</FRC><FOW>SINGLE_CARRIAGEWAY</FOW><BEAR>227</BEAR></LineAttributes>
      <PathAttributes><LFRCNP>FRC7</LFRCNP><DNP>475</DNP></PathAttributes>
    </LocationReferencePoint>
    <LastLine>
      <FRC>FRC2</FRC><FOW>SINGLE_CARRIAGEWAY</FOW><BEAR>239</BEAR>
    </LastLine>
  </ClosedLineLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  auto const closed_line = std::get<osr::openlr::closed_line_area_reference>(
      get_area(osr::openlr::parse_xml(xml)));
  ASSERT_EQ(2U, closed_line.points_.size());
  EXPECT_NEAR(6.12829, closed_line.points_[0].pos_.lng(), 1e-9);
  EXPECT_EQ(osr::openlr::frc::kFrc3, closed_line.points_[1].line_.frc_);
  EXPECT_EQ(osr::openlr::frc::kFrc2, closed_line.last_line_.frc_);
  EXPECT_EQ(osr::openlr::fow::kSingleCarriageway, closed_line.last_line_.fow_);
  EXPECT_DOUBLE_EQ(239.0, closed_line.last_line_.bearing_degrees_.from_);
}

TEST(openlr, parses_binary_line_reference) {
  auto const line = get_line(
      osr::openlr::parse_binary_base64("CwRbWyNG9RpsCQCb/jsbtAT/6/+jK1lE"));

  ASSERT_EQ(2U, line.points_.size());
  EXPECT_NEAR(6.12682, line.points_[0].pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60850, line.points_[0].pos_.lat(), 3e-5);
  EXPECT_EQ(osr::openlr::frc::kFrc3, line.points_[0].line_.frc_);
  EXPECT_EQ(osr::openlr::fow::kMultipleCarriageway, line.points_[0].line_.fow_);
  EXPECT_DOUBLE_EQ(135.0, line.points_[0].line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(146.25, line.points_[0].line_.bearing_degrees_.to_);
  EXPECT_EQ(osr::openlr::frc::kFrc3, line.points_[0].path_.lfrcnp_);
  EXPECT_NEAR(527.34, line.points_[0].path_.dnp_meters_.from_, 0.01);
  EXPECT_NEAR(585.94, line.points_[0].path_.dnp_meters_.to_, 0.01);

  EXPECT_NEAR(6.12838, line.points_[1].pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60397, line.points_[1].pos_.lat(), 3e-5);
  EXPECT_EQ(osr::openlr::frc::kFrc5, line.points_[1].path_.lfrcnp_);

  EXPECT_NEAR(6.12817, line.last_.pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60304, line.last_.pos_.lat(), 3e-5);
  EXPECT_EQ(osr::openlr::frc::kFrc5, line.last_.line_.frc_);
  EXPECT_EQ(osr::openlr::fow::kSingleCarriageway, line.last_.line_.fow_);
  EXPECT_DOUBLE_EQ(281.25, line.last_.line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(292.5, line.last_.line_.bearing_degrees_.to_);

  ASSERT_TRUE(line.offsets_.positive_.has_value());
  EXPECT_EQ(osr::openlr::offset_format::kRelative,
            line.offsets_.positive_->format_);
  EXPECT_NEAR(0.265625, line.offsets_.positive_->value_.from_, 1e-9);
  EXPECT_NEAR(0.26953125, line.offsets_.positive_->value_.to_, 1e-9);
  EXPECT_FALSE(line.offsets_.negative_.has_value());
}

TEST(openlr, parses_binary_geo_coordinate) {
  auto const point = std::get<osr::openlr::geo_coordinate_reference>(
      get_point(osr::openlr::parse_binary_base64("IwRbYyNGuw==")));

  EXPECT_NEAR(6.12699, point.pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60728, point.pos_.lat(), 3e-5);
}

TEST(openlr, parses_binary_point_along_line) {
  auto const point = std::get<osr::openlr::point_along_line_reference>(
      get_point(osr::openlr::parse_binary_base64("KwRboCNGfhJRAf/O/7SSQ00=")));

  EXPECT_NEAR(6.12829, point.point_.pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60597, point.point_.pos_.lat(), 3e-5);
  EXPECT_EQ(osr::openlr::orientation::kNoOrientationOrUnknown,
            point.orientation_);
  EXPECT_EQ(osr::openlr::side_of_road::kLeft, point.side_of_road_);
  ASSERT_TRUE(point.offsets_.positive_.has_value());
  EXPECT_NEAR(0.30078125, point.offsets_.positive_->value_.from_, 1e-9);
}

TEST(openlr, parses_binary_poi_with_access_point) {
  auto const poi =
      std::get<osr::openlr::poi_with_access_point_reference>(get_point(
          osr::openlr::parse_binary_base64("KwRboCNGfhJRAf/O/7SSQ03/fgCD")));

  EXPECT_NEAR(6.12829, poi.access_.point_.pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60597, poi.access_.point_.pos_.lat(), 3e-5);
  EXPECT_NEAR(6.12699, poi.poi_.lng(), 3e-5);
  EXPECT_NEAR(49.60728, poi.poi_.lat(), 3e-5);
  EXPECT_EQ(osr::openlr::side_of_road::kLeft, poi.access_.side_of_road_);
}

TEST(openlr, parses_binary_area_references) {
  auto const circle = std::get<osr::openlr::circle_area_reference>(
      get_area(osr::openlr::parse_binary_base64("AwRbYyNGu6o=")));
  EXPECT_NEAR(6.12699, circle.center_.lng(), 3e-5);
  EXPECT_NEAR(49.60728, circle.center_.lat(), 3e-5);
  EXPECT_EQ(170U, circle.radius_m_);

  auto const rectangle = std::get<osr::openlr::rectangle_area_reference>(
      get_area(osr::openlr::parse_binary_base64("QwRbICNGeQFAAH0=")));
  EXPECT_NEAR(6.12555, rectangle.lower_left_.lng(), 3e-5);
  EXPECT_NEAR(49.60586, rectangle.lower_left_.lat(), 3e-5);
  EXPECT_NEAR(6.12875, rectangle.upper_right_.lng(), 3e-5);
  EXPECT_NEAR(49.60711, rectangle.upper_right_.lat(), 3e-5);

  auto const grid = std::get<osr::openlr::grid_area_reference>(
      get_area(osr::openlr::parse_binary_base64("QwRbICNGeQBKAB8ABQAD")));
  EXPECT_NEAR(6.12629, grid.rectangle_.upper_right_.lng(), 3e-5);
  EXPECT_NEAR(49.60617, grid.rectangle_.upper_right_.lat(), 3e-5);
  EXPECT_EQ(5U, grid.num_columns_);
  EXPECT_EQ(3U, grid.num_rows_);

  auto const polygon = std::get<osr::openlr::polygon_area_reference>(get_area(
      osr::openlr::parse_binary_base64("EwRbHSNGdQFiAA//XADz/64AJP9b/7U=")));
  ASSERT_EQ(5U, polygon.corners_.size());
  EXPECT_NEAR(6.12549, polygon.corners_[0].lng(), 3e-5);
  EXPECT_NEAR(49.60576, polygon.corners_[0].lat(), 3e-5);
  EXPECT_NEAR(6.12739, polygon.corners_[2].lng(), 3e-5);
  EXPECT_NEAR(49.60870, polygon.corners_[3].lat(), 3e-5);
}

TEST(openlr, parses_binary_closed_line_area_reference) {
  auto const closed_line =
      std::get<osr::openlr::closed_line_area_reference>(get_area(
          osr::openlr::parse_binary_base64("WwRboCNGfhJrBAAJ/zkb9AgTFQ==")));

  ASSERT_EQ(2U, closed_line.points_.size());
  EXPECT_NEAR(6.12829, closed_line.points_[0].pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60597, closed_line.points_[0].pos_.lat(), 3e-5);
  EXPECT_EQ(osr::openlr::frc::kFrc2, closed_line.points_[0].line_.frc_);
  EXPECT_EQ(osr::openlr::fow::kMultipleCarriageway,
            closed_line.points_[0].line_.fow_);
  EXPECT_EQ(osr::openlr::frc::kFrc3, closed_line.points_[0].path_.lfrcnp_);
  EXPECT_NEAR(234.38, closed_line.points_[0].path_.dnp_meters_.from_, 0.01);

  EXPECT_NEAR(6.12838, closed_line.points_[1].pos_.lng(), 3e-5);
  EXPECT_NEAR(49.60398, closed_line.points_[1].pos_.lat(), 3e-5);
  EXPECT_EQ(osr::openlr::frc::kFrc3, closed_line.points_[1].line_.frc_);
  EXPECT_EQ(osr::openlr::frc::kFrc7, closed_line.points_[1].path_.lfrcnp_);
  EXPECT_NEAR(468.75, closed_line.points_[1].path_.dnp_meters_.from_, 0.01);

  EXPECT_EQ(osr::openlr::frc::kFrc2, closed_line.last_line_.frc_);
  EXPECT_EQ(osr::openlr::fow::kSingleCarriageway, closed_line.last_line_.fow_);
  EXPECT_DOUBLE_EQ(236.25, closed_line.last_line_.bearing_degrees_.from_);
  EXPECT_DOUBLE_EQ(247.5, closed_line.last_line_.bearing_degrees_.to_);
}

TEST(openlr, parses_two_point_binary_closed_line_area_reference) {
  auto bytes = std::vector<std::byte>{std::byte{0x5B}};
  add_s24(bytes, 0);
  add_s24(bytes, 0);
  bytes.push_back(std::byte{0x13});
  bytes.push_back(std::byte{0x48});
  bytes.push_back(std::byte{0x04});
  bytes.push_back(std::byte{0x13});
  bytes.push_back(std::byte{0x18});

  auto const closed_line = std::get<osr::openlr::closed_line_area_reference>(
      get_area(osr::openlr::parse_binary(bytes)));
  ASSERT_EQ(1U, closed_line.points_.size());
  EXPECT_EQ(osr::openlr::frc::kFrc2, closed_line.points_[0].line_.frc_);
  EXPECT_EQ(osr::openlr::frc::kFrc2, closed_line.points_[0].path_.lfrcnp_);
  EXPECT_EQ(osr::openlr::frc::kFrc2, closed_line.last_line_.frc_);
  EXPECT_DOUBLE_EQ(270.0, closed_line.last_line_.bearing_degrees_.from_);
}

TEST(openlr, parses_two_point_binary_line_with_both_offsets) {
  auto const bytes = std::vector<std::byte>{
      std::byte{0x0B}, std::byte{0x04}, std::byte{0x5B}, std::byte{0x5B},
      std::byte{0x23}, std::byte{0x46}, std::byte{0xF5}, std::byte{0x1A},
      std::byte{0x6C}, std::byte{0x09}, std::byte{0x00}, std::byte{0x9B},
      std::byte{0xFE}, std::byte{0x3B}, std::byte{0x1B}, std::byte{0x74},
      std::byte{0x10}, std::byte{0x20}};
  auto const line = get_line(osr::openlr::parse_binary(bytes));

  ASSERT_EQ(1U, line.points_.size());
  EXPECT_EQ(osr::openlr::frc::kFrc3, line.points_[0].line_.frc_);
  EXPECT_EQ(osr::openlr::frc::kFrc3, line.points_[0].path_.lfrcnp_);
  EXPECT_EQ(osr::openlr::frc::kFrc3, line.last_.line_.frc_);
  ASSERT_TRUE(line.offsets_.positive_.has_value());
  ASSERT_TRUE(line.offsets_.negative_.has_value());
  EXPECT_NEAR(0.0625, line.offsets_.positive_->value_.from_, 1e-9);
  EXPECT_NEAR(0.125, line.offsets_.negative_->value_.from_, 1e-9);
}

TEST(openlr, rejects_malformed_xml) {
  EXPECT_THROW(osr::openlr::parse_xml("<OpenLR>"), std::runtime_error);
}

TEST(openlr, rejects_unsupported_xml_point_reference) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference>
    <PointLocationReference/>
  </XMLLocationReference>
</OpenLR>
)";
  EXPECT_THROW(osr::openlr::parse_xml(xml), std::runtime_error);
}

TEST(openlr, rejects_invalid_xml_area_reference) {
  auto const xml = R"(
<OpenLR xmlns="http://www.openlr.org/openlr">
  <XMLLocationReference><AreaLocationReference><CircleLocationReference>
    <GeoCoordinate><Coordinates><Longitude>6.1</Longitude><Latitude>49.6</Latitude></Coordinates></GeoCoordinate>
    <Radius>0</Radius>
  </CircleLocationReference></AreaLocationReference></XMLLocationReference>
</OpenLR>)";
  EXPECT_THROW(osr::openlr::parse_xml(xml), std::runtime_error);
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
  EXPECT_THROW(osr::openlr::parse_xml(xml), std::runtime_error);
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
  EXPECT_THROW(osr::openlr::parse_xml(xml), std::runtime_error);
}

TEST(openlr, rejects_short_binary) {
  auto const bytes = std::vector<std::byte>{std::byte{0x0B}};
  EXPECT_THROW(osr::openlr::parse_binary(bytes), std::runtime_error);
}

TEST(openlr, rejects_unsupported_binary_version) {
  auto const bytes = std::vector<std::byte>{std::byte{0x0A}};
  EXPECT_THROW(osr::openlr::parse_binary(bytes), std::runtime_error);
}

TEST(openlr, rejects_invalid_base64_padding) {
  EXPECT_THROW(osr::openlr::parse_binary_base64("A=AA"), std::runtime_error);
}

TEST(openlr, rejects_short_binary_closed_line_area) {
  auto const bytes = std::vector<std::byte>{std::byte{0x5B}};
  EXPECT_THROW(osr::openlr::parse_binary(bytes), std::runtime_error);
}

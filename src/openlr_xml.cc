#include "osr/openlr.h"

#include <charconv>
#include <cstdint>
#include <cstdlib>
#include <string_view>
#include <utility>

#include "cista/hash.h"
#include "pugixml.hpp"

#include "utl/verify.h"

#include "openlr_internal.h"

namespace osr::openlr {
namespace {

std::string_view local_name(std::string_view const name) {
  auto const pos = name.find(':');
  return pos == std::string_view::npos ? name : name.substr(pos + 1U);
}

bool is_node(pugi::xml_node const n, std::string_view const name) {
  return local_name(n.name()) == name;
}

pugi::xml_node child(pugi::xml_node const n, std::string_view const name) {
  for (auto const c : n.children()) {
    if (is_node(c, name)) {
      return c;
    }
  }
  return {};
}

pugi::xml_node required_child(pugi::xml_node const n,
                              std::string_view const name) {
  auto const c = child(n, name);
  utl::verify(c, "OpenLR XML: missing <{}>", name);
  return c;
}

std::string_view text(pugi::xml_node const n) { return n.child_value(); }

frc parse_frc(std::string_view const value) {
  utl::verify(value.size() == 4U && value.substr(0U, 3U) == "FRC",
              "OpenLR XML: invalid FRC '{}'", value);
  auto const idx = static_cast<int>(value[3] - '0');
  utl::verify(idx >= 0 && idx <= 7, "OpenLR XML: invalid FRC '{}'", value);
  return static_cast<frc>(idx);
}

fow parse_fow(std::string_view const value) {
  switch (cista::hash(value)) {
    case cista::hash("UNDEFINED"): return fow::kUndefined;
    case cista::hash("MOTORWAY"): return fow::kMotorway;
    case cista::hash("MULTIPLE_CARRIAGEWAY"): return fow::kMultipleCarriageway;
    case cista::hash("SINGLE_CARRIAGEWAY"): return fow::kSingleCarriageway;
    case cista::hash("ROUNDABOUT"): return fow::kRoundabout;
    case cista::hash("TRAFFICSQUARE"): return fow::kTrafficSquare;
    case cista::hash("SLIPROAD"): return fow::kSlipRoad;
    case cista::hash("OTHER"): return fow::kOther;
    default:
      utl::verify(false, "OpenLR XML: invalid FOW '{}'", value);
      std::unreachable();
  }
}

side_of_road parse_side_of_road(std::string_view const value) {
  switch (cista::hash(value)) {
    case cista::hash("ON_ROAD_OR_UNKNOWN"):
      return side_of_road::kOnRoadOrUnknown;
    case cista::hash("RIGHT"): return side_of_road::kRight;
    case cista::hash("LEFT"): return side_of_road::kLeft;
    case cista::hash("BOTH"): return side_of_road::kBoth;
    default:
      utl::verify(false, "OpenLR XML: invalid SideOfRoad '{}'", value);
      std::unreachable();
  }
}

orientation parse_orientation(std::string_view const value) {
  switch (cista::hash(value)) {
    case cista::hash("NO_ORIENTATION_OR_UNKNOWN"):
      return orientation::kNoOrientationOrUnknown;
    case cista::hash("WITH_LINE_DIRECTION"):
      return orientation::kWithLineDirection;
    case cista::hash("AGAINST_LINE_DIRECTION"):
      return orientation::kAgainstLineDirection;
    case cista::hash("BOTH"): return orientation::kBoth;
    default:
      utl::verify(false, "OpenLR XML: invalid Orientation '{}'", value);
      std::unreachable();
  }
}

double parse_double(pugi::xml_node const n) {
  char* end = nullptr;
  auto const value = std::strtod(n.child_value(), &end);
  utl::verify(end != n.child_value() && *end == '\0',
              "OpenLR XML: invalid number '{}'", n.child_value());
  return value;
}

int parse_int(pugi::xml_node const n) {
  auto const raw = text(n);
  auto const input = raw.starts_with('+') ? raw.substr(1U) : raw;
  auto value = int{};
  auto const [end, error] =
      std::from_chars(input.data(), input.data() + input.size(), value);
  utl::verify(error == std::errc{} && end == input.data() + input.size(),
              "OpenLR XML: invalid integer '{}'", n.child_value());
  return value;
}

geo::latlng parse_coordinates(pugi::xml_node const n) {
  auto const lon = parse_double(required_child(n, "Longitude"));
  auto const lat = parse_double(required_child(n, "Latitude"));
  utl::verify(lon >= -180.0 && lon <= 180.0,
              "OpenLR XML: longitude out of range {}", lon);
  utl::verify(lat >= -90.0 && lat <= 90.0,
              "OpenLR XML: latitude out of range {}", lat);
  return {lat, lon};
}

line_attributes parse_line_attributes(pugi::xml_node const n) {
  auto const bearing = parse_int(required_child(n, "BEAR"));
  utl::verify(bearing >= 0 && bearing < 360,
              "OpenLR XML: bearing out of range {}", bearing);
  return {.frc_ = parse_frc(text(required_child(n, "FRC"))),
          .fow_ = parse_fow(text(required_child(n, "FOW"))),
          .bearing_degrees_ = {.from_ = static_cast<double>(bearing),
                               .to_ = static_cast<double>(bearing)}};
}

path_attributes parse_path_attributes(pugi::xml_node const n) {
  auto const dnp = parse_int(required_child(n, "DNP"));
  utl::verify(dnp >= 0, "OpenLR XML: DNP out of range {}", dnp);
  return {.lfrcnp_ = parse_frc(text(required_child(n, "LFRCNP"))),
          .dnp_meters_ = {.from_ = static_cast<double>(dnp),
                          .to_ = static_cast<double>(dnp)}};
}

location_reference_point parse_lrp(pugi::xml_node const n) {
  return {.pos_ = parse_coordinates(required_child(n, "Coordinates")),
          .line_ = parse_line_attributes(required_child(n, "LineAttributes")),
          .path_ = parse_path_attributes(required_child(n, "PathAttributes"))};
}

last_location_reference_point parse_last_lrp(pugi::xml_node const n) {
  return {.pos_ = parse_coordinates(required_child(n, "Coordinates")),
          .line_ = parse_line_attributes(required_child(n, "LineAttributes"))};
}

offsets parse_offsets(pugi::xml_node const n) {
  auto result = offsets{};
  if (auto const pos = child(n, "PosOff"); pos) {
    auto const value = parse_int(pos);
    utl::verify(value >= 0, "OpenLR XML: positive offset out of range {}",
                value);
    result.positive_ = offset{.format_ = offset_format::kMeters,
                              .value_ = {.from_ = static_cast<double>(value),
                                         .to_ = static_cast<double>(value)}};
  }
  if (auto const neg = child(n, "NegOff"); neg) {
    auto const value = parse_int(neg);
    utl::verify(value >= 0, "OpenLR XML: negative offset out of range {}",
                value);
    result.negative_ = offset{.format_ = offset_format::kMeters,
                              .value_ = {.from_ = static_cast<double>(value),
                                         .to_ = static_cast<double>(value)}};
  }
  return result;
}

line_location_reference parse_line_xml(pugi::xml_node const n) {
  auto result = line_location_reference{};
  for (auto const c : n.children()) {
    if (is_node(c, "LocationReferencePoint")) {
      result.points_.push_back(parse_lrp(c));
    } else if (is_node(c, "LastLocationReferencePoint")) {
      result.last_ = parse_last_lrp(c);
    } else if (is_node(c, "Offsets")) {
      result.offsets_ = parse_offsets(c);
    }
  }
  utl::verify(!result.points_.empty(),
              "OpenLR XML: line reference requires at least one LRP");
  utl::verify(child(n, "LastLocationReferencePoint"),
              "OpenLR XML: line reference requires last LRP");
  return result;
}

geo_coordinate_reference parse_geo_coordinate_xml(pugi::xml_node const n) {
  return {.pos_ = parse_coordinates(required_child(n, "Coordinates"))};
}

point_along_line_reference parse_point_along_line_xml(pugi::xml_node const n) {
  auto result = point_along_line_reference{
      .point_ = parse_lrp(required_child(n, "LocationReferencePoint")),
      .last_ = parse_last_lrp(required_child(n, "LastLocationReferencePoint"))};
  if (auto const offset = child(n, "Offsets"); offset) {
    result.offsets_ = parse_offsets(offset);
  }
  if (auto const side = child(n, "SideOfRoad"); side) {
    result.side_of_road_ = parse_side_of_road(text(side));
  }
  if (auto const orient = child(n, "Orientation"); orient) {
    result.orientation_ = parse_orientation(text(orient));
  }
  return result;
}

poi_with_access_point_reference parse_poi_with_access_point_xml(
    pugi::xml_node const n) {
  return {.access_ = parse_point_along_line_xml(n),
          .poi_ = parse_coordinates(required_child(n, "Coordinates"))};
}

point_location_reference parse_point_xml(pugi::xml_node const n) {
  if (auto const geo = child(n, "GeoCoordinate"); geo) {
    return parse_geo_coordinate_xml(geo);
  }
  if (auto const point = child(n, "PointAlongLine"); point) {
    return parse_point_along_line_xml(point);
  }
  if (auto const poi = child(n, "PoiWithAccessPoint"); poi) {
    return parse_poi_with_access_point_xml(poi);
  }
  utl::verify(false, "OpenLR XML: unsupported point location reference");
  std::unreachable();
}

rectangle_area_reference read_rectangle_xml(pugi::xml_node const n) {
  return rectangle_area_reference{
      .lower_left_ = parse_coordinates(required_child(n, "LowerLeft")),
      .upper_right_ = parse_coordinates(required_child(n, "UpperRight"))};
}

circle_area_reference parse_circle_area_xml(pugi::xml_node const n) {
  auto const radius = parse_int(required_child(n, "Radius"));
  utl::verify(radius > 0, "OpenLR XML: circle radius out of range {}", radius);
  return {.center_ =
              parse_geo_coordinate_xml(required_child(n, "GeoCoordinate")).pos_,
          .radius_m_ = static_cast<std::uint32_t>(radius)};
}

polygon_area_reference parse_polygon_area_xml(pugi::xml_node const n) {
  auto result = polygon_area_reference{};
  auto const corners = required_child(n, "PolygonCorners");
  for (auto const c : corners.children()) {
    if (is_node(c, "Coordinates")) {
      result.corners_.push_back(parse_coordinates(c));
    }
  }
  detail::validate_polygon(result);
  return result;
}

rectangle_area_reference parse_rectangle_area_xml(pugi::xml_node const n) {
  auto const result = read_rectangle_xml(required_child(n, "Rectangle"));
  detail::validate_rectangle(result);
  return result;
}

grid_area_reference parse_grid_area_xml(pugi::xml_node const n) {
  auto const num_columns = parse_int(required_child(n, "NumColumns"));
  auto const num_rows = parse_int(required_child(n, "NumRows"));
  utl::verify(num_columns >= 0 && num_columns <= 65535,
              "OpenLR XML: grid column count out of range {}", num_columns);
  utl::verify(num_rows >= 0 && num_rows <= 65535,
              "OpenLR XML: grid row count out of range {}", num_rows);
  auto result = grid_area_reference{
      .rectangle_ = read_rectangle_xml(required_child(n, "Rectangle")),
      .num_columns_ = static_cast<std::uint16_t>(num_columns),
      .num_rows_ = static_cast<std::uint16_t>(num_rows)};
  detail::validate_grid(result);
  return result;
}

closed_line_area_reference parse_closed_line_area_xml(pugi::xml_node const n) {
  auto result = closed_line_area_reference{};
  for (auto const c : n.children()) {
    if (is_node(c, "LocationReferencePoint")) {
      result.points_.push_back(parse_lrp(c));
    }
  }
  utl::verify(!result.points_.empty(),
              "OpenLR XML: closed-line reference requires at least one LRP");
  result.last_line_ = parse_line_attributes(required_child(n, "LastLine"));
  return result;
}

area_location_reference parse_area_xml(pugi::xml_node const n) {
  if (auto const circle = child(n, "CircleLocationReference"); circle) {
    return parse_circle_area_xml(circle);
  }
  if (auto const polygon = child(n, "PolygonLocationReference"); polygon) {
    return parse_polygon_area_xml(polygon);
  }
  if (auto const rectangle = child(n, "RectangleLocationReference");
      rectangle) {
    return parse_rectangle_area_xml(rectangle);
  }
  if (auto const grid = child(n, "GridLocationReference"); grid) {
    return parse_grid_area_xml(grid);
  }
  if (auto const closed_line = child(n, "ClosedLineLocationReference");
      closed_line) {
    return parse_closed_line_area_xml(closed_line);
  }
  utl::verify(false, "OpenLR XML: unsupported area location reference");
  std::unreachable();
}

pugi::xml_node find_descendant(pugi::xml_node const n,
                               std::string_view const name) {
  if (is_node(n, name)) {
    return n;
  }
  for (auto const c : n.children()) {
    if (auto const found = find_descendant(c, name); found) {
      return found;
    }
  }
  return {};
}

}  // namespace

location_reference parse_xml(std::string_view const xml) {
  auto doc = pugi::xml_document{};
  auto const parsed = doc.load_buffer(
      xml.data(), xml.size(), pugi::parse_default | pugi::parse_trim_pcdata);
  utl::verify(parsed, "OpenLR XML parse error: {}", parsed.description());

  auto const line = find_descendant(doc, "LineLocationReference");
  if (line) {
    return parse_line_xml(line);
  }

  auto const point = find_descendant(doc, "PointLocationReference");
  if (point) {
    return parse_point_xml(point);
  }

  auto const area = find_descendant(doc, "AreaLocationReference");
  if (area) {
    return parse_area_xml(area);
  }

  auto const binary = find_descendant(doc, "BinaryLocationReference");
  if (binary) {
    return parse_binary_base64(text(binary));
  }

  utl::verify(false, "OpenLR XML: unsupported location reference");
  std::unreachable();
}

}  // namespace osr::openlr

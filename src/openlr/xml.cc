#include "osr/openlr/parse.h"

#include <charconv>
#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>

#include "cista/hash.h"
#include "pugixml.hpp"

#include "utl/parser/arg_parser.h"
#include "utl/verify.h"

namespace osr::openlr {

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
    default: throw utl::fail("OpenLR XML: invalid FOW '{}'", value);
  }
}

side_of_road parse_side_of_road(std::string_view const value) {
  switch (cista::hash(value)) {
    case cista::hash("ON_ROAD_OR_UNKNOWN"):
      return side_of_road::kOnRoadOrUnknown;
    case cista::hash("RIGHT"): return side_of_road::kRight;
    case cista::hash("LEFT"): return side_of_road::kLeft;
    case cista::hash("BOTH"): return side_of_road::kBoth;
    default: throw utl::fail("OpenLR XML: invalid SideOfRoad '{}'", value);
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
    default: throw utl::fail("OpenLR XML: invalid Orientation '{}'", value);
  }
}

int parse_int(std::string_view const raw) {
  auto const input = raw.starts_with('+') ? raw.substr(1U) : raw;
  auto value = 0;
  auto const [end, error] =
      std::from_chars(input.data(), input.data() + input.size(), value);
  utl::verify(error == std::errc{} && end == input.data() + input.size(),
              "OpenLR XML: invalid integer '{}'", raw);
  return value;
}

int parse_int(pugi::xml_node const n) { return parse_int(text(n)); }

double parse_double(pugi::xml_node const n) {
  auto s = utl::cstr{text(n)};
  auto value = 0.0;
  utl::verify(!s.empty() && utl::parse_arg(s, value),
              "OpenLR XML: invalid number '{}'", text(n));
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
  utl::verify(dnp >= 0 && dnp <= kMaxDnpMeters,
              "OpenLR XML: DNP out of range {}", dnp);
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

std::optional<offset> parse_offset(pugi::xml_node const n,
                                   std::string_view const name) {
  auto const c = child(n, name);
  if (!c) {
    return std::nullopt;
  }
  auto const value = parse_int(c);
  utl::verify(value >= 0, "OpenLR XML: {} out of range {}", name, value);
  return offset{.format_ = offset_format::kMeters,
                .value_ = {.from_ = static_cast<double>(value),
                           .to_ = static_cast<double>(value)}};
}

offsets parse_offsets(pugi::xml_node const n) {
  return {.positive_ = parse_offset(n, "PosOff"),
          .negative_ = parse_offset(n, "NegOff")};
}

line_reference parse_line_xml(pugi::xml_node const n) {
  auto result = line_reference{};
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
  if (auto const offsets = child(n, "Offsets"); offsets) {
    result.positive_offset_ = parse_offset(offsets, "PosOff");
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

location_reference parse_point_xml(pugi::xml_node const n) {
  if (auto const geo = child(n, "GeoCoordinate"); geo) {
    return parse_geo_coordinate_xml(geo);
  }
  if (auto const point = child(n, "PointAlongLine"); point) {
    return parse_point_along_line_xml(point);
  }
  if (auto const poi = child(n, "PoiWithAccessPoint"); poi) {
    return parse_poi_with_access_point_xml(poi);
  }
  throw utl::fail("OpenLR XML: unsupported point location reference");
}

rectangle_reference read_rectangle_xml(pugi::xml_node const n) {
  return rectangle_reference{
      .lower_left_ = parse_coordinates(required_child(n, "LowerLeft")),
      .upper_right_ = parse_coordinates(required_child(n, "UpperRight"))};
}

circle_reference parse_circle_area_xml(pugi::xml_node const n) {
  auto const radius = parse_int(required_child(n, "Radius"));
  utl::verify(radius > 0, "OpenLR XML: circle radius out of range {}", radius);
  return {.center_ =
              parse_geo_coordinate_xml(required_child(n, "GeoCoordinate")).pos_,
          .radius_m_ = static_cast<std::uint32_t>(radius)};
}

polygon_reference parse_polygon_area_xml(pugi::xml_node const n) {
  auto result = polygon_reference{};
  auto const corners = required_child(n, "PolygonCorners");
  for (auto const c : corners.children()) {
    if (is_node(c, "Coordinates")) {
      result.corners_.push_back(parse_coordinates(c));
    }
  }
  utl::verify(result.is_valid(), "OpenLR XML: invalid polygon");
  return result;
}

rectangle_reference parse_rectangle_area_xml(pugi::xml_node const n) {
  auto const result = read_rectangle_xml(required_child(n, "Rectangle"));
  utl::verify(result.is_valid(), "OpenLR XML: invalid rectangle");
  return result;
}

grid_reference parse_grid_area_xml(pugi::xml_node const n) {
  auto const num_columns = parse_int(required_child(n, "NumColumns"));
  auto const num_rows = parse_int(required_child(n, "NumRows"));
  utl::verify(num_columns >= 0 && num_columns <= 65535,
              "OpenLR XML: grid column count out of range {}", num_columns);
  utl::verify(num_rows >= 0 && num_rows <= 65535,
              "OpenLR XML: grid row count out of range {}", num_rows);
  auto result = grid_reference{
      .rectangle_ = read_rectangle_xml(required_child(n, "Rectangle")),
      .num_columns_ = static_cast<std::uint16_t>(num_columns),
      .num_rows_ = static_cast<std::uint16_t>(num_rows)};
  utl::verify(result.is_valid(), "OpenLR XML: invalid grid");
  return result;
}

closed_line_reference parse_closed_line_area_xml(pugi::xml_node const n) {
  auto result = closed_line_reference{};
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

location_reference parse_area_xml(pugi::xml_node const n) {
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
  throw utl::fail("OpenLR XML: unsupported area location reference");
}

// TPEG2-OLR XML (ISO/TS 21219-22), line references only.
constexpr auto const kTpegRelativeCoordinateScale = 100000.0;
constexpr auto const kTpegBearingDegrees = 360.0 / 256.0;

int parse_tpeg_code(pugi::xml_node const n, int const max) {
  for (auto const a : n.attributes()) {
    if (local_name(a.name()) == "code") {
      auto const code = parse_int(std::string_view{a.value()});
      utl::verify(code >= 0 && code <= max,
                  "TPEG-OLR XML: invalid code {} in <{}>", code, n.name());
      return code;
    }
  }
  throw utl::fail("TPEG-OLR XML: missing code in <{}>", n.name());
}

int parse_tpeg_value(pugi::xml_node const n, std::string_view const name) {
  return parse_int(required_child(required_child(n, name), "value"));
}

geo::latlng parse_tpeg_coordinate(pugi::xml_node const n,
                                  std::optional<geo::latlng> const& prev) {
  auto const c = required_child(n, "coordinate");
  auto const lng = parse_int(required_child(c, "longitude"));
  auto const lat = parse_int(required_child(c, "latitude"));
  auto const pos =
      prev.has_value()
          ? geo::latlng{prev->lat() + lat / kTpegRelativeCoordinateScale,
                        prev->lng() + lng / kTpegRelativeCoordinateScale}
          : geo::latlng{decode_absolute_coordinate(lat),
                        decode_absolute_coordinate(lng)};
  utl::verify(pos.lng() >= -180.0 && pos.lng() <= 180.0,
              "TPEG-OLR XML: longitude out of range {}", pos.lng());
  utl::verify(pos.lat() >= -90.0 && pos.lat() <= 90.0,
              "TPEG-OLR XML: latitude out of range {}", pos.lat());
  return pos;
}

line_attributes parse_tpeg_line_properties(pugi::xml_node const n) {
  auto const p = required_child(n, "lineProperties");
  auto const bearing = parse_tpeg_value(p, "bearing");
  utl::verify(bearing >= 0 && bearing < 256,
              "TPEG-OLR XML: bearing out of range {}", bearing);
  return {
      .frc_ = static_cast<frc>(parse_tpeg_code(required_child(p, "frc"), 7)),
      .fow_ = static_cast<fow>(parse_tpeg_code(required_child(p, "fow"), 7)),
      .bearing_degrees_ = {.from_ = (bearing - 0.5) * kTpegBearingDegrees,
                           .to_ = (bearing + 0.5) * kTpegBearingDegrees}};
}

location_reference_point parse_tpeg_lrp(
    pugi::xml_node const n, std::optional<geo::latlng> const& prev) {
  auto const p = required_child(n, "pathProperties");
  auto const dnp = parse_tpeg_value(p, "dnp");
  utl::verify(dnp >= 0 && dnp <= kMaxDnpMeters,
              "TPEG-OLR XML: DNP out of range {}", dnp);
  return {.pos_ = parse_tpeg_coordinate(n, prev),
          .line_ = parse_tpeg_line_properties(n),
          .path_ = {.lfrcnp_ = static_cast<frc>(
                        parse_tpeg_code(required_child(p, "lfrcnp"), 7)),
                    .dnp_meters_ = {.from_ = static_cast<double>(dnp),
                                    .to_ = static_cast<double>(dnp)}}};
}

std::optional<offset> parse_tpeg_offset(pugi::xml_node const n,
                                        std::string_view const name) {
  if (!child(n, name)) {
    return std::nullopt;
  }
  auto const value = parse_tpeg_value(n, name);
  utl::verify(value >= 0, "TPEG-OLR XML: {} out of range {}", name, value);
  return offset{.format_ = offset_format::kMeters,
                .value_ = {.from_ = static_cast<double>(value),
                           .to_ = static_cast<double>(value)}};
}

// Intermediate and last coordinates are relative to the previous LRP in path
// order: first, intermediates (in document order), last.
line_reference parse_tpeg_line(pugi::xml_node const n) {
  auto result = line_reference{};
  result.points_.push_back(
      parse_tpeg_lrp(required_child(n, "first"), std::nullopt));
  for (auto const c : n.children()) {
    if (is_node(c, "intermediates")) {
      result.points_.push_back(parse_tpeg_lrp(c, result.points_.back().pos_));
    }
  }
  auto const last = required_child(n, "last");
  result.last_ = {
      .pos_ = parse_tpeg_coordinate(last, result.points_.back().pos_),
      .line_ = parse_tpeg_line_properties(last)};
  result.offsets_ = {.positive_ = parse_tpeg_offset(n, "positiveOffset"),
                     .negative_ = parse_tpeg_offset(n, "negativeOffset")};
  return result;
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

location_reference parse_xml(std::string_view const xml) {
  auto doc = pugi::xml_document{};
  auto const parsed = doc.load_buffer(
      xml.data(), xml.size(), pugi::parse_default | pugi::parse_trim_pcdata);
  utl::verify(parsed, "OpenLR XML parse error: {}", parsed.description());

  auto const tpeg_line = find_descendant(doc, "optionLinearLocationReference");
  if (tpeg_line) {
    return parse_tpeg_line(tpeg_line);
  }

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

  throw utl::fail("OpenLR XML: unsupported location reference");
}

}  // namespace osr::openlr

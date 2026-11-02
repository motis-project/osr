#pragma once

#include <cstddef>

#include <optional>
#include <span>
#include <string_view>
#include <variant>
#include <vector>

#include "geo/latlng.h"

#include "osr/openlr_types.h"

namespace osr::openlr {

struct interval {
  double from_{};
  double to_{};
};

struct line_attributes {
  frc frc_{};
  fow fow_{};
  interval bearing_degrees_{};
};

struct path_attributes {
  frc lfrcnp_{};  // Lowest Functional Road Class to Next Point
  interval dnp_meters_{};  // Distance to Next Point in meters
};

struct location_reference_point {
  geo::latlng pos_{};
  line_attributes line_{};
  path_attributes path_{};
};

struct last_location_reference_point {
  geo::latlng pos_{};
  line_attributes line_{};
};

enum class offset_format : std::uint8_t {
  kMeters,
  kRelative,
};

struct offset {
  offset_format format_{};
  interval value_{};
};

struct offsets {
  std::optional<offset> positive_{};
  std::optional<offset> negative_{};
};

enum class side_of_road : std::uint8_t {
  kOnRoadOrUnknown,
  kRight,
  kLeft,
  kBoth,
};

enum class orientation : std::uint8_t {
  kNoOrientationOrUnknown,
  kWithLineDirection,
  kAgainstLineDirection,
  kBoth,
};

struct line_location_reference {
  std::vector<location_reference_point> points_{};
  last_location_reference_point last_{};
  offsets offsets_{};
};

struct geo_coordinate_reference {
  geo::latlng pos_{};
};

struct point_along_line_reference {
  location_reference_point point_{};
  last_location_reference_point last_{};
  offsets offsets_{};
  side_of_road side_of_road_{side_of_road::kOnRoadOrUnknown};
  orientation orientation_{orientation::kNoOrientationOrUnknown};
};

struct poi_with_access_point_reference {
  point_along_line_reference access_{};
  geo::latlng poi_{};
};

using point_location_reference = std::variant<geo_coordinate_reference,
                                              point_along_line_reference,
                                              poi_with_access_point_reference>;

struct circle_area_reference {
  geo::latlng center_{};
  std::uint32_t radius_m_{};
};

struct rectangle_area_reference {
  geo::latlng lower_left_{};
  geo::latlng upper_right_{};
};

struct grid_area_reference {
  rectangle_area_reference rectangle_{};
  std::uint16_t num_columns_{};
  std::uint16_t num_rows_{};
};

struct polygon_area_reference {
  std::vector<geo::latlng> corners_{};
};

struct closed_line_area_reference {
  std::vector<location_reference_point> points_{};
  line_attributes last_line_{};
};

using area_location_reference = std::variant<circle_area_reference,
                                             rectangle_area_reference,
                                             grid_area_reference,
                                             polygon_area_reference,
                                             closed_line_area_reference>;

using location_reference = std::variant<line_location_reference,
                                        point_location_reference,
                                        area_location_reference>;

location_reference parse_xml(std::string_view);

location_reference parse_binary(std::span<std::byte const>);

location_reference parse_binary_base64(std::string_view);

}  // namespace osr::openlr

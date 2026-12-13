#pragma once

#include <cstdint>

#include <optional>
#include <variant>
#include <vector>

#include "geo/latlng.h"

namespace osr::openlr {

// Functional Road Class
enum class frc : std::uint8_t {
  kFrc0,
  kFrc1,
  kFrc2,
  kFrc3,
  kFrc4,
  kFrc5,
  kFrc6,
  kFrc7,
};

// Form of Way
enum class fow : std::uint8_t {
  kUndefined,
  kMotorway,
  kMultipleCarriageway,
  kSingleCarriageway,
  kRoundabout,
  kTrafficSquare,
  kSlipRoad,
  kOther,
};

struct interval {
  double from_{};
  double to_{};
};

struct line_attributes {
  frc frc_{};
  fow fow_{};
  interval bearing_degrees_{};
};

// OpenLR 1.5, section 3.4, rule 1.
constexpr auto const kMaxDnpMeters = 15000;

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

struct line_reference {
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
  std::optional<offset> positive_offset_{};
  side_of_road side_of_road_{side_of_road::kOnRoadOrUnknown};
  orientation orientation_{orientation::kNoOrientationOrUnknown};
};

struct poi_with_access_point_reference {
  point_along_line_reference access_{};
  geo::latlng poi_{};
};

struct circle_reference {
  geo::latlng center_{};
  std::uint32_t radius_m_{};
};

struct rectangle_reference {
  bool is_valid() const {
    return lower_left_.lng() < upper_right_.lng() &&
           lower_left_.lat() < upper_right_.lat();
  }

  geo::latlng lower_left_{};
  geo::latlng upper_right_{};
};

// The rectangle is the lower left cell of the grid.
struct grid_reference {
  bool is_valid() const {
    return rectangle_.is_valid() && num_columns_ > 1U && num_rows_ > 1U;
  }

  rectangle_reference rectangle_{};
  std::uint16_t num_columns_{};
  std::uint16_t num_rows_{};
};

struct polygon_reference {
  bool is_valid() const { return corners_.size() >= 3U; }

  std::vector<geo::latlng> corners_{};
};

struct closed_line_reference {
  std::vector<location_reference_point> points_{};
  line_attributes last_line_{};
};

using location_reference = std::variant<line_reference,
                                        geo_coordinate_reference,
                                        point_along_line_reference,
                                        poi_with_access_point_reference,
                                        circle_reference,
                                        rectangle_reference,
                                        grid_reference,
                                        polygon_reference,
                                        closed_line_reference>;

}  // namespace osr::openlr

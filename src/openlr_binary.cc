#include "osr/openlr.h"

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <iterator>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "boost/archive/iterators/binary_from_base64.hpp"
#include "boost/archive/iterators/remove_whitespace.hpp"
#include "boost/archive/iterators/transform_width.hpp"

#include "utl/verify.h"

#include "openlr_internal.h"

namespace osr::openlr {
namespace {

using base64_decode_it = boost::archive::iterators::transform_width<
    boost::archive::iterators::binary_from_base64<
        boost::archive::iterators::remove_whitespace<
            std::string::const_iterator>>,
    8,  // Output byte width in bits
    6>;  // Base64 symbol width in bits

constexpr auto const kOpenLrVersion = std::uint8_t{3U};
constexpr auto const kCoordinateScale =
    static_cast<double>(std::uint64_t{1U} << 24U) / 360.0;
constexpr auto const kRelativeCoordinateScale = 100000.0;
constexpr auto const kBearingSectorDegrees = 11.25;
constexpr auto const kDnpBucketMeters = 15000.0 / 256.0;
constexpr auto const kOffsetBucket = 1.0 / 256.0;

std::string decode_base64(std::string_view const value) {
  auto b64 = std::string{value};
  std::erase_if(b64, [](char const c) {
    return std::isspace(static_cast<unsigned char>(c)) != 0;
  });
  auto const padding = b64.ends_with("==") ? 2U : b64.ends_with('=') ? 1U : 0U;
  utl::verify(b64.size() % 4U == 0U && std::ranges::count(b64, '=') == padding,
              "OpenLR: invalid base64 padding");
  std::ranges::replace(b64, '=', 'A');
  auto result =
      std::string{base64_decode_it{begin(b64)}, base64_decode_it{end(b64)}};
  utl::verify(result.size() >= padding, "OpenLR: invalid base64 payload");
  result.erase(end(result) - static_cast<std::ptrdiff_t>(padding), end(result));
  return result;
}

std::span<std::byte const> as_bytes(std::string const& s) {
  return {reinterpret_cast<std::byte const*>(s.data()), s.size()};
}

std::uint8_t read_u8(std::span<std::byte const> const bytes, std::size_t& pos) {
  utl::verify(pos < bytes.size(), "OpenLR binary: unexpected end of input");
  return static_cast<std::uint8_t>(bytes[pos++]);
}

std::int16_t read_s16(std::span<std::byte const> const bytes,
                      std::size_t& pos) {
  auto const hi = read_u8(bytes, pos);
  auto const lo = read_u8(bytes, pos);
  return static_cast<std::int16_t>(static_cast<std::uint16_t>(hi) << 8U | lo);
}

std::uint16_t read_u16(std::span<std::byte const> const bytes,
                       std::size_t& pos) {
  auto const hi = read_u8(bytes, pos);
  auto const lo = read_u8(bytes, pos);
  return static_cast<std::uint16_t>(static_cast<std::uint16_t>(hi) << 8U | lo);
}

std::int32_t read_s24(std::span<std::byte const> const bytes,
                      std::size_t& pos) {
  auto value = static_cast<std::int32_t>(read_u8(bytes, pos)) << 16U |
               static_cast<std::int32_t>(read_u8(bytes, pos)) << 8U |
               static_cast<std::int32_t>(read_u8(bytes, pos));
  if ((value & 0x800000) != 0) {
    value |= ~0xFFFFFF;
  }
  return value;
}

double decode_absolute_coordinate(std::int32_t const value) {
  if (value == 0) {
    return 0.0;
  }
  auto const correction = value > 0 ? 0.5 : -0.5;
  return (static_cast<double>(value) - correction) / kCoordinateScale;
}

frc decode_frc(std::uint8_t const value) { return static_cast<frc>(value); }

fow decode_fow(std::uint8_t const value) { return static_cast<fow>(value); }

side_of_road decode_side_of_road(std::uint8_t const value) {
  return static_cast<side_of_road>(value);
}

orientation decode_orientation(std::uint8_t const value) {
  return static_cast<orientation>(value);
}

interval decode_bearing(std::uint8_t const value) {
  auto const from = static_cast<double>(value) * kBearingSectorDegrees;
  return {.from_ = from, .to_ = from + kBearingSectorDegrees};
}

interval decode_dnp(std::uint8_t const value) {
  auto const from = static_cast<double>(value) * kDnpBucketMeters;
  return {.from_ = from, .to_ = from + kDnpBucketMeters};
}

offset decode_relative_offset(std::uint8_t const value) {
  auto const from = static_cast<double>(value) * kOffsetBucket;
  return {.format_ = offset_format::kRelative,
          .value_ = {.from_ = from, .to_ = from + kOffsetBucket}};
}

offsets decode_offsets(std::span<std::byte const> const bytes,
                       std::size_t& pos,
                       std::uint8_t const attr4) {
  auto result = offsets{};
  if ((attr4 & (1U << 6U)) != 0U) {
    result.positive_ = decode_relative_offset(read_u8(bytes, pos));
  }
  if ((attr4 & (1U << 5U)) != 0U) {
    result.negative_ = decode_relative_offset(read_u8(bytes, pos));
  }
  return result;
}

std::size_t count_offsets(std::uint8_t const attr4) {
  return ((attr4 & (1U << 6U)) != 0U ? 1U : 0U) +
         ((attr4 & (1U << 5U)) != 0U ? 1U : 0U);
}

std::size_t get_intermediate_count(std::span<std::byte const> const bytes) {
  utl::verify(bytes.size() >= 16U,
              "OpenLR binary: line reference requires at least 16 bytes");

  for (auto n = std::size_t{2U}; 16U + (n - 2U) * 7U <= bytes.size(); ++n) {
    auto const base_size = 16U + (n - 2U) * 7U;
    if (bytes.size() - base_size > 2U) {
      continue;
    }

    auto const attr4_pos = 15U + (n - 2U) * 7U;
    auto const attr4 = static_cast<std::uint8_t>(bytes[attr4_pos]);
    if (bytes.size() - base_size == count_offsets(attr4)) {
      return n - 2U;
    }
  }

  utl::verify(false, "OpenLR binary: invalid line reference size");
  std::unreachable();
}

line_attributes decode_line_attributes(std::uint8_t const attr1,
                                       std::uint8_t const attr2) {
  return {.frc_ = decode_frc((attr1 >> 3U) & 0b111U),
          .fow_ = decode_fow(attr1 & 0b111U),
          .bearing_degrees_ = decode_bearing(attr2 & 0b11111U)};
}

path_attributes decode_path_attributes(std::uint8_t const attr2,
                                       std::uint8_t const attr3) {
  return {.lfrcnp_ = decode_frc((attr2 >> 5U) & 0b111U),
          .dnp_meters_ = decode_dnp(attr3)};
}

line_location_reference parse_binary_line(std::span<std::byte const> bytes,
                                          std::size_t& pos) {
  auto const intermediate_count = get_intermediate_count(bytes);
  auto result = line_location_reference{};
  auto lon = decode_absolute_coordinate(read_s24(bytes, pos));
  auto lat = decode_absolute_coordinate(read_s24(bytes, pos));
  auto attr1 = read_u8(bytes, pos);
  auto attr2 = read_u8(bytes, pos);
  auto attr3 = read_u8(bytes, pos);
  result.points_.push_back({.pos_ = {lat, lon},
                            .line_ = decode_line_attributes(attr1, attr2),
                            .path_ = decode_path_attributes(attr2, attr3)});

  for (auto i = std::size_t{0U}; i != intermediate_count; ++i) {
    lon += static_cast<double>(read_s16(bytes, pos)) / kRelativeCoordinateScale;
    lat += static_cast<double>(read_s16(bytes, pos)) / kRelativeCoordinateScale;
    attr1 = read_u8(bytes, pos);
    attr2 = read_u8(bytes, pos);
    attr3 = read_u8(bytes, pos);
    result.points_.push_back({.pos_ = {lat, lon},
                              .line_ = decode_line_attributes(attr1, attr2),
                              .path_ = decode_path_attributes(attr2, attr3)});
  }

  utl::verify(bytes.size() - pos >= 6U,
              "OpenLR binary: missing last location reference point");
  lon += static_cast<double>(read_s16(bytes, pos)) / kRelativeCoordinateScale;
  lat += static_cast<double>(read_s16(bytes, pos)) / kRelativeCoordinateScale;
  attr1 = read_u8(bytes, pos);
  auto const attr4 = read_u8(bytes, pos);
  result.last_ = {.pos_ = {lat, lon},
                  .line_ = decode_line_attributes(attr1, attr4)};
  result.offsets_ = decode_offsets(bytes, pos, attr4);
  return result;
}

geo_coordinate_reference parse_binary_geo_coordinate(
    std::span<std::byte const> bytes, std::size_t& pos) {
  utl::verify(bytes.size() == 7U,
              "OpenLR binary: GeoCoordinate reference must be 7 bytes");
  auto const lon = decode_absolute_coordinate(read_s24(bytes, pos));
  auto const lat = decode_absolute_coordinate(read_s24(bytes, pos));
  return {.pos_ = {lat, lon}};
}

point_location_reference parse_binary_point(std::span<std::byte const> bytes,
                                            std::size_t& pos,
                                            bool const has_attributes) {
  if (!has_attributes) {
    return parse_binary_geo_coordinate(bytes, pos);
  }

  utl::verify(bytes.size() >= 16U,
              "OpenLR binary: point reference requires at least 16 bytes");
  auto result = point_along_line_reference{};
  auto const first_lon = decode_absolute_coordinate(read_s24(bytes, pos));
  auto const first_lat = decode_absolute_coordinate(read_s24(bytes, pos));
  auto const attr1 = read_u8(bytes, pos);
  auto const attr2 = read_u8(bytes, pos);
  auto const attr3 = read_u8(bytes, pos);
  result.point_ = {.pos_ = {first_lat, first_lon},
                   .line_ = decode_line_attributes(attr1, attr2),
                   .path_ = decode_path_attributes(attr2, attr3)};
  result.orientation_ = decode_orientation((attr1 >> 6U) & 0b11U);

  auto const last_lon = first_lon + static_cast<double>(read_s16(bytes, pos)) /
                                        kRelativeCoordinateScale;
  auto const last_lat = first_lat + static_cast<double>(read_s16(bytes, pos)) /
                                        kRelativeCoordinateScale;
  auto const last_attr1 = read_u8(bytes, pos);
  auto const attr4 = read_u8(bytes, pos);
  result.last_ = {.pos_ = {last_lat, last_lon},
                  .line_ = decode_line_attributes(last_attr1, attr4)};
  result.side_of_road_ = decode_side_of_road((last_attr1 >> 6U) & 0b11U);

  result.offsets_ = decode_offsets(bytes, pos, attr4);

  if (pos == bytes.size()) {
    return result;
  }

  utl::verify(pos + 4U == bytes.size(),
              "OpenLR binary: invalid point reference size");
  auto const poi_lon = first_lon + static_cast<double>(read_s16(bytes, pos)) /
                                       kRelativeCoordinateScale;
  auto const poi_lat = first_lat + static_cast<double>(read_s16(bytes, pos)) /
                                       kRelativeCoordinateScale;
  return poi_with_access_point_reference{.access_ = result,
                                         .poi_ = {poi_lat, poi_lon}};
}

std::uint32_t read_radius(std::span<std::byte const> const bytes,
                          std::size_t& pos) {
  auto radius = std::uint32_t{0U};
  auto shift = 0U;
  while (pos < bytes.size()) {
    radius |= static_cast<std::uint32_t>(read_u8(bytes, pos)) << shift;
    shift += 8U;
  }
  utl::verify(radius > 0U, "OpenLR binary: circle radius out of range");
  return radius;
}

geo::latlng read_absolute_pos(std::span<std::byte const> const bytes,
                              std::size_t& pos) {
  auto const lon = decode_absolute_coordinate(read_s24(bytes, pos));
  auto const lat = decode_absolute_coordinate(read_s24(bytes, pos));
  return {lat, lon};
}

geo::latlng read_relative_pos(std::span<std::byte const> const bytes,
                              std::size_t& pos,
                              geo::latlng const& base) {
  auto const lon = base.lng() + static_cast<double>(read_s16(bytes, pos)) /
                                    kRelativeCoordinateScale;
  auto const lat = base.lat() + static_cast<double>(read_s16(bytes, pos)) /
                                    kRelativeCoordinateScale;
  return {lat, lon};
}

circle_area_reference parse_binary_circle(std::span<std::byte const> bytes,
                                          std::size_t& pos) {
  utl::verify(bytes.size() >= 8U && bytes.size() <= 11U,
              "OpenLR binary: invalid circle reference size");
  return {.center_ = read_absolute_pos(bytes, pos),
          .radius_m_ = read_radius(bytes, pos)};
}

rectangle_area_reference read_binary_rectangle(std::span<std::byte const> bytes,
                                               std::size_t& pos,
                                               bool const large) {
  auto result = rectangle_area_reference{};
  result.lower_left_ = read_absolute_pos(bytes, pos);
  result.upper_right_ = large
                            ? read_absolute_pos(bytes, pos)
                            : read_relative_pos(bytes, pos, result.lower_left_);
  return result;
}

area_location_reference parse_binary_rectangle_or_grid(
    std::span<std::byte const> bytes, std::size_t& pos) {
  switch (bytes.size()) {
    case 11U:
    case 13U: {
      auto const result =
          read_binary_rectangle(bytes, pos, bytes.size() == 13U);
      detail::validate_rectangle(result);
      return result;
    }
    case 15U:
    case 17U: {
      auto result = grid_area_reference{
          .rectangle_ = read_binary_rectangle(bytes, pos, bytes.size() == 17U),
          .num_columns_ = read_u16(bytes, pos),
          .num_rows_ = read_u16(bytes, pos)};
      detail::validate_grid(result);
      return result;
    }
    default:
      utl::verify(false,
                  "OpenLR binary: invalid rectangle/grid reference size");
      std::unreachable();
  }
}

polygon_area_reference parse_binary_polygon(std::span<std::byte const> bytes,
                                            std::size_t& pos) {
  utl::verify(bytes.size() >= 15U && (bytes.size() - 7U) % 4U == 0U,
              "OpenLR binary: invalid polygon reference size");
  auto result = polygon_area_reference{};
  auto point = read_absolute_pos(bytes, pos);
  result.corners_.push_back(point);
  while (pos < bytes.size()) {
    point = read_relative_pos(bytes, pos, point);
    result.corners_.push_back(point);
  }
  detail::validate_polygon(result);
  return result;
}

closed_line_area_reference parse_binary_closed_line(
    std::span<std::byte const> bytes, std::size_t& pos) {
  utl::verify(bytes.size() >= 12U && (bytes.size() - 12U) % 7U == 0U,
              "OpenLR binary: invalid closed-line reference size");

  auto result = closed_line_area_reference{};
  auto point = read_absolute_pos(bytes, pos);
  auto attr1 = read_u8(bytes, pos);
  auto attr2 = read_u8(bytes, pos);
  auto attr3 = read_u8(bytes, pos);
  result.points_.push_back({.pos_ = point,
                            .line_ = decode_line_attributes(attr1, attr2),
                            .path_ = decode_path_attributes(attr2, attr3)});

  while (bytes.size() - pos > 2U) {
    point = read_relative_pos(bytes, pos, point);
    attr1 = read_u8(bytes, pos);
    attr2 = read_u8(bytes, pos);
    attr3 = read_u8(bytes, pos);
    result.points_.push_back({.pos_ = point,
                              .line_ = decode_line_attributes(attr1, attr2),
                              .path_ = decode_path_attributes(attr2, attr3)});
  }

  attr1 = read_u8(bytes, pos);
  auto const attr7 = read_u8(bytes, pos);
  result.last_line_ = decode_line_attributes(attr1, attr7);
  return result;
}

area_location_reference parse_binary_area(std::span<std::byte const> bytes,
                                          std::size_t& pos,
                                          bool const has_attributes,
                                          bool const area0,
                                          bool const area1) {
  utl::verify(has_attributes == (area0 && area1),
              "OpenLR binary: invalid area attributes flag");
  if (!area0 && !area1) {
    return parse_binary_circle(bytes, pos);
  }
  if (area0 && !area1) {
    return parse_binary_polygon(bytes, pos);
  }
  if (!area0 && area1) {
    return parse_binary_rectangle_or_grid(bytes, pos);
  }
  return parse_binary_closed_line(bytes, pos);
}

}  // namespace

location_reference parse_binary(std::span<std::byte const> const bytes) {
  auto pos = std::size_t{0U};
  auto const status = read_u8(bytes, pos);
  auto const version = status & 0b111U;
  auto const has_attributes = (status & (1U << 3U)) != 0U;
  auto const area0 = (status & (1U << 4U)) != 0U;
  auto const is_point = (status & (1U << 5U)) != 0U;
  auto const area1 = (status & (1U << 6U)) != 0U;
  utl::verify(version == kOpenLrVersion,
              "OpenLR binary: unsupported version {}", version);
  utl::verify(!is_point || (!area0 && !area1),
              "OpenLR binary: point references must not set area flags");

  auto const result = [&]() -> location_reference {
    if (is_point) {
      return parse_binary_point(bytes, pos, has_attributes);
    }
    if (!has_attributes || area0 || area1) {
      return parse_binary_area(bytes, pos, has_attributes, area0, area1);
    }
    return parse_binary_line(bytes, pos);
  }();
  utl::verify(pos == bytes.size(), "OpenLR binary: trailing bytes");

  return result;
}

location_reference parse_binary_base64(std::string_view const value) {
  auto const decoded = decode_base64(value);
  return parse_binary(as_bytes(decoded));
}

}  // namespace osr::openlr

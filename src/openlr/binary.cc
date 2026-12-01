#include "osr/openlr/parse.h"

#include <cctype>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "boost/archive/iterators/binary_from_base64.hpp"
#include "boost/archive/iterators/remove_whitespace.hpp"
#include "boost/archive/iterators/transform_width.hpp"

#include "utl/verify.h"

namespace osr::openlr {

using base64_decode_it = boost::archive::iterators::transform_width<
    boost::archive::iterators::binary_from_base64<
        boost::archive::iterators::remove_whitespace<
            std::string::const_iterator>>,
    8,  // Output byte width in bits
    6>;  // Base64 symbol width in bits

constexpr auto const kVersion = std::uint8_t{3U};
constexpr auto const kCoordinateScale =
    static_cast<double>(std::uint64_t{1U} << 24U) / 360.0;
constexpr auto const kRelativeCoordinateScale = 100000.0;
constexpr auto const kBearingSectorDegrees = 11.25;
constexpr auto const kDnpBucketMeters = 15000.0 / 256.0;
constexpr auto const kOffsetBucket = 1.0 / 256.0;
constexpr auto const kPositiveOffsetFlag = std::uint8_t{1U << 6U};
constexpr auto const kNegativeOffsetFlag = std::uint8_t{1U << 5U};

std::string decode_base64(std::string_view const value) {
  auto b64 = std::string{value};
  std::erase_if(b64, [](char const c) {
    return std::isspace(static_cast<unsigned char>(c)) != 0;
  });
  auto const padding = b64.ends_with("==") ? 2U : b64.ends_with('=') ? 1U : 0U;
  utl::verify(b64.size() % 4U == 0U && std::ranges::count(b64, '=') == padding,
              "OpenLR: invalid base64 padding");
  std::ranges::replace(b64, '=', 'A');
  auto decoded =
      std::string{base64_decode_it{begin(b64)}, base64_decode_it{end(b64)}};
  utl::verify(decoded.size() >= padding, "OpenLR: invalid base64 payload");
  decoded.resize(decoded.size() - padding);
  return decoded;
}

std::uint8_t read_u8(std::span<std::byte const> const bytes, std::size_t& pos) {
  utl::verify(pos < bytes.size(), "OpenLR binary: unexpected end of input");
  return static_cast<std::uint8_t>(bytes[pos++]);
}

std::uint16_t read_u16(std::span<std::byte const> const bytes,
                       std::size_t& pos) {
  auto const hi = read_u8(bytes, pos);
  auto const lo = read_u8(bytes, pos);
  return static_cast<std::uint16_t>(hi << 8U | lo);
}

std::int16_t read_s16(std::span<std::byte const> const bytes,
                      std::size_t& pos) {
  return static_cast<std::int16_t>(read_u16(bytes, pos));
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
  auto const sgn = value > 0 ? 1.0 : value < 0 ? -1.0 : 0.0;
  return (static_cast<double>(value) - sgn * 0.5) / kCoordinateScale;
}

geo::latlng read_absolute_pos(std::span<std::byte const> const bytes,
                              std::size_t& pos) {
  auto const lng = decode_absolute_coordinate(read_s24(bytes, pos));
  auto const lat = decode_absolute_coordinate(read_s24(bytes, pos));
  return {lat, lng};
}

geo::latlng read_relative_pos(std::span<std::byte const> const bytes,
                              std::size_t& pos,
                              geo::latlng const& prev) {
  auto const lng = prev.lng() + static_cast<double>(read_s16(bytes, pos)) /
                                    kRelativeCoordinateScale;
  auto const lat = prev.lat() + static_cast<double>(read_s16(bytes, pos)) /
                                    kRelativeCoordinateScale;
  return {lat, lng};
}

interval bucket(std::uint8_t const value, double const size) {
  auto const from = static_cast<double>(value) * size;
  return {.from_ = from, .to_ = from + size};
}

std::optional<offset> read_offset(std::span<std::byte const> const bytes,
                                  std::size_t& pos,
                                  bool const present) {
  if (!present) {
    return std::nullopt;
  }
  return offset{.format_ = offset_format::kRelative,
                .value_ = bucket(read_u8(bytes, pos), kOffsetBucket)};
}

std::uint8_t upper_bits(std::uint8_t const attr) {
  return (attr >> 6U) & 0b11U;
}

line_attributes decode_line_attributes(std::uint8_t const attr1,
                                       std::uint8_t const attr2) {
  return {.frc_ = static_cast<frc>((attr1 >> 3U) & 0b111U),
          .fow_ = static_cast<fow>(attr1 & 0b111U),
          .bearing_degrees_ = bucket(attr2 & 0b11111U, kBearingSectorDegrees)};
}

location_reference_point make_lrp(geo::latlng const& coordinates,
                                  std::uint8_t const attr1,
                                  std::uint8_t const attr2,
                                  std::uint8_t const attr3) {
  return {.pos_ = coordinates,
          .line_ = decode_line_attributes(attr1, attr2),
          .path_ = {.lfrcnp_ = static_cast<frc>((attr2 >> 5U) & 0b111U),
                    .dnp_meters_ = bucket(attr3, kDnpBucketMeters)}};
}

location_reference_point read_lrp(std::span<std::byte const> const bytes,
                                  std::size_t& pos,
                                  geo::latlng const& coordinates) {
  auto const attr1 = read_u8(bytes, pos);
  auto const attr2 = read_u8(bytes, pos);
  auto const attr3 = read_u8(bytes, pos);
  return make_lrp(coordinates, attr1, attr2, attr3);
}

// 16 bytes for first + last LRP, 7 per intermediate LRP and 0-2 offset bytes
// (flagged in the last byte of the last LRP).
std::size_t get_intermediate_count(std::span<std::byte const> const bytes) {
  for (auto n_offsets = 0U; n_offsets <= 2U && 16U + n_offsets <= bytes.size();
       ++n_offsets) {
    auto const rest = bytes.size() - 16U - n_offsets;
    auto const attr4 = static_cast<std::uint8_t>(bytes[15U + rest]);
    auto const flagged = ((attr4 & kPositiveOffsetFlag) != 0U ? 1U : 0U) +
                         ((attr4 & kNegativeOffsetFlag) != 0U ? 1U : 0U);
    if (rest % 7U == 0U && flagged == n_offsets) {
      return rest / 7U;
    }
  }
  throw utl::fail("OpenLR binary: invalid line reference size");
}

line_reference parse_line(std::span<std::byte const> const bytes,
                          std::size_t& pos) {
  auto const intermediate_count = get_intermediate_count(bytes);
  auto ref = line_reference{};
  ref.points_.push_back(read_lrp(bytes, pos, read_absolute_pos(bytes, pos)));
  for (auto i = 0U; i != intermediate_count; ++i) {
    ref.points_.push_back(read_lrp(
        bytes, pos, read_relative_pos(bytes, pos, ref.points_.back().pos_)));
  }
  auto const last_pos = read_relative_pos(bytes, pos, ref.points_.back().pos_);
  auto const attr1 = read_u8(bytes, pos);
  auto const attr4 = read_u8(bytes, pos);
  ref.last_ = {.pos_ = last_pos, .line_ = decode_line_attributes(attr1, attr4)};
  ref.offsets_.positive_ =
      read_offset(bytes, pos, (attr4 & kPositiveOffsetFlag) != 0U);
  ref.offsets_.negative_ =
      read_offset(bytes, pos, (attr4 & kNegativeOffsetFlag) != 0U);
  return ref;
}

point_along_line_reference parse_point_along_line(
    std::span<std::byte const> const bytes, std::size_t& pos) {
  auto const first_pos = read_absolute_pos(bytes, pos);
  auto const attr5 = read_u8(bytes, pos);
  auto const attr2 = read_u8(bytes, pos);
  auto const attr3 = read_u8(bytes, pos);
  auto const last_pos = read_relative_pos(bytes, pos, first_pos);
  auto const attr6 = read_u8(bytes, pos);
  auto const attr4 = read_u8(bytes, pos);
  utl::verify((attr4 & kNegativeOffsetFlag) == 0U,
              "OpenLR binary: point along line with negative offset");
  return {.point_ = make_lrp(first_pos, attr5, attr2, attr3),
          .last_ = {.pos_ = last_pos,
                    .line_ = decode_line_attributes(attr6, attr4)},
          .positive_offset_ =
              read_offset(bytes, pos, (attr4 & kPositiveOffsetFlag) != 0U),
          .side_of_road_ = static_cast<side_of_road>(upper_bits(attr6)),
          .orientation_ = static_cast<orientation>(upper_bits(attr5))};
}

location_reference parse_point(std::span<std::byte const> const bytes,
                               std::size_t& pos,
                               bool const has_attributes) {
  if (!has_attributes) {
    return geo_coordinate_reference{.pos_ = read_absolute_pos(bytes, pos)};
  }
  auto access = parse_point_along_line(bytes, pos);
  if (pos == bytes.size()) {
    return access;
  }
  auto const poi = read_relative_pos(bytes, pos, access.point_.pos_);
  return poi_with_access_point_reference{.access_ = std::move(access),
                                         .poi_ = poi};
}

circle_reference parse_circle(std::span<std::byte const> const bytes,
                              std::size_t& pos) {
  auto const center = read_absolute_pos(bytes, pos);
  utl::verify(bytes.size() - pos >= 1U && bytes.size() - pos <= 4U,
              "OpenLR binary: invalid circle reference size");
  auto radius = std::uint32_t{0U};
  while (pos != bytes.size()) {
    radius = radius << 8U | read_u8(bytes, pos);
  }
  utl::verify(radius > 0U, "OpenLR binary: circle radius out of range");
  return {.center_ = center, .radius_m_ = radius};
}

rectangle_reference read_rectangle(std::span<std::byte const> const bytes,
                                   std::size_t& pos,
                                   bool const large) {
  auto const lower_left = read_absolute_pos(bytes, pos);
  return {.lower_left_ = lower_left,
          .upper_right_ = large ? read_absolute_pos(bytes, pos)
                                : read_relative_pos(bytes, pos, lower_left)};
}

location_reference parse_rectangle_or_grid(
    std::span<std::byte const> const bytes, std::size_t& pos) {
  auto const size = bytes.size();
  utl::verify(size == 11U || size == 13U || size == 15U || size == 17U,
              "OpenLR binary: invalid rectangle/grid reference size");
  auto const rectangle = read_rectangle(bytes, pos, size == 13U || size == 17U);
  if (size == 11U || size == 13U) {
    utl::verify(rectangle.is_valid(), "OpenLR binary: invalid rectangle");
    return rectangle;
  }
  auto const grid = grid_reference{.rectangle_ = rectangle,
                                   .num_columns_ = read_u16(bytes, pos),
                                   .num_rows_ = read_u16(bytes, pos)};
  utl::verify(grid.is_valid(), "OpenLR binary: invalid grid");
  return grid;
}

polygon_reference parse_polygon(std::span<std::byte const> const bytes,
                                std::size_t& pos) {
  utl::verify(bytes.size() >= 15U && (bytes.size() - 7U) % 4U == 0U,
              "OpenLR binary: invalid polygon reference size");
  auto polygon = polygon_reference{};
  polygon.corners_.push_back(read_absolute_pos(bytes, pos));
  while (pos != bytes.size()) {
    polygon.corners_.push_back(
        read_relative_pos(bytes, pos, polygon.corners_.back()));
  }
  return polygon;
}

closed_line_reference parse_closed_line(std::span<std::byte const> const bytes,
                                        std::size_t& pos) {
  utl::verify(bytes.size() >= 12U && (bytes.size() - 12U) % 7U == 0U,
              "OpenLR binary: invalid closed-line reference size");
  auto ref = closed_line_reference{};
  ref.points_.push_back(read_lrp(bytes, pos, read_absolute_pos(bytes, pos)));
  while (bytes.size() - pos > 2U) {
    ref.points_.push_back(read_lrp(
        bytes, pos, read_relative_pos(bytes, pos, ref.points_.back().pos_)));
  }
  auto const attr1 = read_u8(bytes, pos);
  auto const attr7 = read_u8(bytes, pos);
  ref.last_line_ = decode_line_attributes(attr1, attr7);
  return ref;
}

location_reference parse_area(std::span<std::byte const> const bytes,
                              std::size_t& pos,
                              bool const has_attributes,
                              std::uint8_t const area_flags) {
  utl::verify(has_attributes == (area_flags == 0b11U),
              "OpenLR binary: invalid area attributes flag");
  switch (area_flags) {
    case 0b00U: return parse_circle(bytes, pos);
    case 0b01U: return parse_polygon(bytes, pos);
    case 0b10U: return parse_rectangle_or_grid(bytes, pos);
    default: return parse_closed_line(bytes, pos);
  }
}

location_reference parse_binary(std::span<std::byte const> const bytes) {
  auto pos = std::size_t{0U};
  auto const status = read_u8(bytes, pos);
  auto const version = status & 0b111U;
  auto const has_attributes = (status & (1U << 3U)) != 0U;
  auto const is_point = (status & (1U << 5U)) != 0U;
  auto const area_flags = static_cast<std::uint8_t>(((status >> 5U) & 0b10U) |
                                                    ((status >> 4U) & 0b01U));
  utl::verify(version == kVersion, "OpenLR binary: unsupported version {}",
              version);
  utl::verify(!is_point || area_flags == 0U,
              "OpenLR binary: point references must not set area flags");

  auto ref = is_point ? parse_point(bytes, pos, has_attributes)
             : (!has_attributes || area_flags != 0U)
                 ? parse_area(bytes, pos, has_attributes, area_flags)
                 : location_reference{parse_line(bytes, pos)};
  utl::verify(pos == bytes.size(), "OpenLR binary: invalid size");
  return ref;
}

location_reference parse_binary_base64(std::string_view const value) {
  auto const decoded = decode_base64(value);
  return parse_binary(std::as_bytes(std::span{decoded}));
}

}  // namespace osr::openlr

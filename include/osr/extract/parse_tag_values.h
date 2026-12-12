#pragma once

#include <charconv>
#include <cstdint>
#include <algorithm>
#include <string_view>

#include "utl/parser/arg_parser.h"
#include "utl/parser/cstr.h"

#include "osr/types.h"

namespace osr {

// https://wiki.openstreetmap.org/wiki/Key:level, e.g. "0;1" or "-1".
inline level_bits_t parse_level_bits(std::string_view const value) {
  auto level_bits = level_bits_t{0U};
  auto s = utl::cstr{value};
  while (s) {
    auto l = 0.0F;
    utl::parse_arg(s, l);
    auto const lvl = level_t{std::clamp(l, kMinLevel, kMaxLevel)};
    level_bits |= (static_cast<level_bits_t>(1) << to_idx(lvl));
    if (s) {
      ++s;
    }
  }
  return level_bits;
}

// https://wiki.openstreetmap.org/wiki/Key:layer, 0 if not a number. Real
// layers are small: clamped to keep it in a byte.
inline std::int8_t parse_layer(std::string_view const value) {
  constexpr auto kMaxLayer = 100;
  auto layer = 0;
  std::from_chars(value.data(), value.data() + value.size(), layer);
  return static_cast<std::int8_t>(std::clamp(layer, -kMaxLayer, kMaxLayer));
}

}  // namespace osr

#pragma once

#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <limits>
#include <vector>

#if !defined(__SIZEOF_INT128__)
#include "boost/multiprecision/cpp_int.hpp"
#endif

#include "osr/point.h"
#include "osr/types.h"

// Exact integer geometry shared by the area routing code.

struct rtree;

namespace osr {

// Areas are routed in coordinates relative to one of their vertices. With an
// extent below 2^24 fixed-point units (1.6 degrees), all cross products of
// coordinate differences fit into 2^50 and can be summed up over a ring
// without overflow. Larger areas are skipped.
constexpr auto const kMaxAreaExtent = std::int64_t{1} << 24U;

// Cross products of differences of absolute coordinates (up to 2^33) need
// more than 64 bits.
#if defined(__SIZEOF_INT128__)
using wide_int_t = __int128;
#else
using wide_int_t = boost::multiprecision::int128_t;
#endif

struct ivec2 {
  friend constexpr ivec2 operator-(ivec2 const a, ivec2 const b) {
    return {a.x_ - b.x_, a.y_ - b.y_};
  }
  friend constexpr bool operator==(ivec2 const&, ivec2 const&) = default;
  std::int64_t x_, y_;
};

constexpr ivec2 to_ivec2(point const p) { return {p.lat_, p.lng_}; }

template <typename T>
constexpr int sign(T const x) {
  return x > 0 ? 1 : (x < 0 ? -1 : 0);
}

// For coordinate differences below kMaxAreaExtent.
constexpr std::int64_t cross(ivec2 const a, ivec2 const b) {
  return a.x_ * b.y_ - a.y_ * b.x_;
}

constexpr std::int64_t dot(ivec2 const a, ivec2 const b) {
  return a.x_ * b.x_ + a.y_ * b.y_;
}

// > 0: c is left of a->b, < 0: right, 0: collinear.
constexpr int orient(ivec2 const a, ivec2 const b, ivec2 const c) {
  return sign(cross(b - a, c - a));
}

// For any differences of fixed-point coordinates.
inline wide_int_t wide_cross(ivec2 const a, ivec2 const b) {
  return wide_int_t{a.x_} * b.y_ - wide_int_t{a.y_} * b.x_;
}

inline wide_int_t wide_dot(ivec2 const a, ivec2 const b) {
  return wide_int_t{a.x_} * b.x_ + wide_int_t{a.y_} * b.y_;
}

// Ways and areas without level tag are on the ground.
constexpr level_t ground(level_t const l) {
  return l == kNoLevel ? level_t{0.F} : l;
}

// Bounding box in fixed-point coordinates. Empty until extended.
struct point_box {
  bool empty() const { return min_.lat_ > max_.lat_; }

  bool contains(point const p) const {
    return p.lat_ >= min_.lat_ && p.lat_ <= max_.lat_ && p.lng_ >= min_.lng_ &&
           p.lng_ <= max_.lng_;
  }

  void extend(point const p) {
    min_ = {std::min(min_.lat_, p.lat_), std::min(min_.lng_, p.lng_)};
    max_ = {std::max(max_.lat_, p.lat_), std::max(max_.lng_, p.lng_)};
  }

  template <typename Points>
  static point_box of(Points const& points) {
    auto b = point_box{};
    for (point const p : points) {
      b.extend(p);
    }
    return b;
  }

  // Width and height below kMaxAreaExtent.
  bool is_small() const {
    return std::int64_t{max_.lat_} - min_.lat_ < kMaxAreaExtent &&
           std::int64_t{max_.lng_} - min_.lng_ < kMaxAreaExtent;
  }

  point min_{std::numeric_limits<std::int32_t>::max(),
             std::numeric_limits<std::int32_t>::max()};
  point max_{std::numeric_limits<std::int32_t>::min(),
             std::numeric_limits<std::int32_t>::min()};
};

// R-tree over boxes, the items are indices.
struct box_index {
  box_index();
  ~box_index();
  box_index(box_index const&) = delete;
  box_index& operator=(box_index const&) = delete;

  void insert(point_box const&, std::size_t item);

  // Items whose box intersects the given box, in an unspecified order.
  void find(point_box const&, std::vector<std::size_t>& out) const;
  bool intersects(point_box const&) const;

private:
  ::rtree* rtree_;
};

}  // namespace osr

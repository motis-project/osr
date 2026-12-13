#pragma once

#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <limits>
#include <vector>

#include "cista/containers/rtree.h"

#include "osr/extract/area_routing.h"
#include "osr/point.h"
#include "osr/types.h"

namespace osr {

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

// R-tree over boxes, the items are indices. double holds the fixed-point
// coordinates exactly.
struct box_index {
  using rtree_t = cista::raw::rtree<std::size_t, 2U, double>;

  static rtree_t::coord_t to_coord(point const p) {
    return {static_cast<double>(p.lat_), static_cast<double>(p.lng_)};
  }

  void insert(point_box const& b, std::size_t const item) {
    rtree_.insert(to_coord(b.min_), to_coord(b.max_), item);
  }

  // Items whose box intersects the given box, in an unspecified order.
  void find(point_box const& b, std::vector<std::size_t>& out) const {
    out.clear();
    rtree_.search(to_coord(b.min_), to_coord(b.max_),
                  [&](auto const&, auto const&, std::size_t const item) {
                    out.push_back(item);
                    return true;
                  });
  }

  bool intersects(point_box const& b) const {
    auto found = false;
    rtree_.search(to_coord(b.min_), to_coord(b.max_),
                  [&](auto const&, auto const&, std::size_t) {
                    found = true;
                    return false;
                  });
    return found;
  }

  rtree_t rtree_;
};

}  // namespace osr

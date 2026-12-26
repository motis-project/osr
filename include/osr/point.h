#pragma once

#include <ostream>

#include "geo/fixed_latlng.h"
#include "geo/latlng.h"

namespace osr {

struct point {
  friend std::ostream& operator<<(std::ostream& out, point const c) {
    auto const l = c.as_latlng();
    return out << '(' << l.lat() << ", " << l.lng() << ')';
  }

  static point from_latlng(geo::latlng const& x) {
    auto const l = geo::fixed_latlng::from_latlng(x);
    return point{.lat_ = l.x(), .lng_ = l.y()};
  }

  static point from_location(geo::fixed_latlng const l) {
    return {l.x(), l.y()};
  }

  geo::latlng as_latlng() const {
    return {geo::fixed_latlng::fix_to_double(lng_),
            geo::fixed_latlng::fix_to_double(lat_)};
  }

  operator geo::latlng() const { return as_latlng(); }

  double lat() const { return as_latlng().lat_; }
  double lng() const { return as_latlng().lng_; }

  std::int32_t lat_, lng_;
};

inline auto format_as(point const p) { return std::pair{p.lat(), p.lng()}; }

}  // namespace osr
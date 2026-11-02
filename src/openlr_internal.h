#pragma once

#include "utl/verify.h"

#include "osr/openlr.h"

namespace osr::openlr::detail {

inline void validate_rectangle(rectangle_area_reference const& r) {
  utl::verify(r.lower_left_.lng() < r.upper_right_.lng() &&
                  r.lower_left_.lat() < r.upper_right_.lat(),
              "OpenLR: invalid rectangle coordinates");
}

inline void validate_grid(grid_area_reference const& g) {
  validate_rectangle(g.rectangle_);
  utl::verify(g.num_columns_ > 1U && g.num_rows_ > 1U,
              "OpenLR: invalid grid dimensions");
}

inline void validate_polygon(polygon_area_reference const& p) {
  utl::verify(p.corners_.size() >= 3U,
              "OpenLR: polygon requires at least 3 corners");
}

}  // namespace osr::openlr::detail

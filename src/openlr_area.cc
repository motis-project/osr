#include "osr/openlr_match.h"

#include <cmath>
#include <algorithm>
#include <ranges>
#include <type_traits>
#include <variant>
#include <vector>

#include "geo/box.h"
#include "geo/polyline.h"

#include "utl/verify.h"

#include "osr/lookup.h"
#include "osr/ways.h"

namespace osr::openlr {
namespace {

line_location_reference as_line_reference(closed_line_area_reference const& c) {
  utl::verify(!c.points_.empty(),
              "OpenLR closed-line reference requires at least one LRP");
  return {.points_ = c.points_,
          .last_ = {.pos_ = c.points_.front().pos_, .line_ = c.last_line_}};
}

geo::box area_box(circle_area_reference const& c) {
  return {c.center_, static_cast<double>(c.radius_m_)};
}

geo::box area_box(rectangle_area_reference const& r) {
  return {r.lower_left_, r.upper_right_};
}

// The rectangle is the lower left cell of the grid.
rectangle_area_reference grid_rectangle(grid_area_reference const& g) {
  auto const& [lower_left, upper_right] = g.rectangle_;
  return {.lower_left_ = lower_left,
          .upper_right_ = {
              lower_left.lat() +
                  (upper_right.lat() - lower_left.lat()) * g.num_rows_,
              lower_left.lng() +
                  (upper_right.lng() - lower_left.lng()) * g.num_columns_}};
}

geo::box area_box(grid_area_reference const& g) {
  return area_box(grid_rectangle(g));
}

geo::box area_box(polygon_area_reference const& p) {
  auto box = geo::box{};
  for (auto const& c : p.corners_) {
    box.extend(c);
  }
  return box;
}

double cross(geo::latlng const& a, geo::latlng const& b, geo::latlng const& c) {
  return (b.lng() - a.lng()) * (c.lat() - a.lat()) -
         (b.lat() - a.lat()) * (c.lng() - a.lng());
}

bool between(double const a, double const b, double const x) {
  return x >= std::min(a, b) && x <= std::max(a, b);
}

bool segment_intersects(geo::latlng const& a,
                        geo::latlng const& b,
                        geo::latlng const& c,
                        geo::latlng const& d) {
  constexpr auto const kEps = 1e-12;
  auto const ab_c = cross(a, b, c);
  auto const ab_d = cross(a, b, d);
  auto const cd_a = cross(c, d, a);
  auto const cd_b = cross(c, d, b);

  if (std::abs(ab_c) < kEps && between(a.lng(), b.lng(), c.lng()) &&
      between(a.lat(), b.lat(), c.lat())) {
    return true;
  }
  if (std::abs(ab_d) < kEps && between(a.lng(), b.lng(), d.lng()) &&
      between(a.lat(), b.lat(), d.lat())) {
    return true;
  }
  if (std::abs(cd_a) < kEps && between(c.lng(), d.lng(), a.lng()) &&
      between(c.lat(), d.lat(), a.lat())) {
    return true;
  }
  if (std::abs(cd_b) < kEps && between(c.lng(), d.lng(), b.lng()) &&
      between(c.lat(), d.lat(), b.lat())) {
    return true;
  }
  return (ab_c > 0.0) != (ab_d > 0.0) && (cd_a > 0.0) != (cd_b > 0.0);
}

bool polygon_contains(geo::polyline const& polygon, geo::latlng const& p) {
  auto inside = false;
  for (auto i = std::size_t{0U}, j = polygon.size() - 1U; i < polygon.size();
       j = i, ++i) {
    auto const& a = polygon[i];
    auto const& b = polygon[j];
    if (((a.lat() > p.lat()) != (b.lat() > p.lat())) &&
        (p.lng() <
         (b.lng() - a.lng()) * (p.lat() - a.lat()) / (b.lat() - a.lat()) +
             a.lng())) {
      inside = !inside;
    }
  }
  return inside;
}

bool polygon_intersects_segment(geo::polyline const& polygon,
                                geo::latlng const& a,
                                geo::latlng const& b) {
  if (polygon_contains(polygon, a) || polygon_contains(polygon, b)) {
    return true;
  }
  for (auto i = std::size_t{0U}, j = polygon.size() - 1U; i < polygon.size();
       j = i, ++i) {
    if (segment_intersects(a, b, polygon[j], polygon[i])) {
      return true;
    }
  }
  return false;
}

bool affects_polygon(geo::polyline const& polygon, geo::polyline const& line) {
  if (line.empty()) {
    return false;
  }
  if (line.size() == 1U) {
    return polygon_contains(polygon, line.front());
  }
  return std::ranges::any_of(
      std::views::iota(std::size_t{1U}, line.size()), [&](auto const i) {
        return polygon_intersects_segment(polygon, line[i - 1U], line[i]);
      });
}

geo::polyline rectangle_polygon(rectangle_area_reference const& r) {
  return {{r.lower_left_.lat(), r.lower_left_.lng()},
          {r.lower_left_.lat(), r.upper_right_.lng()},
          {r.upper_right_.lat(), r.upper_right_.lng()},
          {r.upper_right_.lat(), r.lower_left_.lng()}};
}

bool affects(circle_area_reference const& area, geo::polyline const& line) {
  if (line.empty()) {
    return false;
  }
  if (line.size() == 1U) {
    return geo::distance(area.center_, line.front()) <=
           static_cast<double>(area.radius_m_);
  }
  return std::ranges::any_of(
      std::views::iota(std::size_t{1U}, line.size()), [&](auto const i) {
        auto const closest =
            geo::closest_on_segment(area.center_, line[i - 1U], line[i]);
        return geo::distance(area.center_, closest) <=
               static_cast<double>(area.radius_m_);
      });
}

bool affects(rectangle_area_reference const& area, geo::polyline const& line) {
  if (line.size() == 1U) {
    return area_box(area).contains(line.front());
  }
  return affects_polygon(rectangle_polygon(area), line);
}

bool affects(grid_area_reference const& area, geo::polyline const& line) {
  return affects(grid_rectangle(area), line);
}

bool affects(polygon_area_reference const& area, geo::polyline const& line) {
  return affects_polygon(area.corners_, line);
}

geo::polyline path_polyline(path const& p) {
  auto result = geo::polyline{};
  for (auto const& segment : p.segments_) {
    for (auto const& pos : segment.polyline_) {
      if (result.empty() || !(result.back() == pos)) {
        result.push_back(pos);
      }
    }
  }
  return result;
}

std::vector<way_idx_t> affected_ways(ways const& w,
                                     lookup const& l,
                                     area_location_reference const& area,
                                     geo::box const& box) {
  auto result = std::vector<way_idx_t>{};
  l.find(box, [&](way_idx_t const way) {
    auto const way_polyline = w.way_polylines_[way];
    auto const line = geo::polyline{begin(way_polyline), end(way_polyline)};
    auto const affected = std::visit(
        [&](auto const& x) {
          using T = std::decay_t<decltype(x)>;
          if constexpr (std::is_same_v<T, closed_line_area_reference>) {
            return false;
          } else {
            return affects(x, line);
          }
        },
        area);
    if (affected) {
      result.push_back(way);
    }
  });
  std::sort(begin(result), end(result));
  result.erase(std::unique(begin(result), end(result)), end(result));
  return result;
}

}  // namespace

dereferenced_area dereference_area(ways const& w,
                                   lookup const& l,
                                   search_profile const profile,
                                   profile_parameters const& params,
                                   area_location_reference const& ref,
                                   dereference_config const& config,
                                   bitvec<node_idx_t> const* blocked,
                                   elevation_storage const* elevations) {
  return std::visit(
      [&](auto const& area) -> dereferenced_area {
        using T = std::decay_t<decltype(area)>;
        if constexpr (std::is_same_v<T, closed_line_area_reference>) {
          auto boundary =
              dereference_line(w, l, profile, params, as_line_reference(area),
                               config, blocked, elevations);
          if (!boundary.quality_.ok()) {
            return {.geometry_ = ref, .quality_ = std::move(boundary.quality_)};
          }
          auto polygon = polygon_area_reference{
              .corners_ = path_polyline(boundary.route_.path_)};
          if (polygon.corners_.empty() ||
              geo::distance(polygon.corners_.front(), polygon.corners_.back()) >
                  config.search_radius_m_) {
            return {
                .geometry_ = ref,
                .quality_ = {.status_ = dereference_status::kInvalidBoundary,
                             .score_ = 0.0}};
          }
          if (polygon.corners_.front() == polygon.corners_.back()) {
            polygon.corners_.pop_back();
          }
          if (polygon.corners_.size() < 3U) {
            return {
                .geometry_ = ref,
                .quality_ = {.status_ = dereference_status::kInvalidBoundary,
                             .score_ = 0.0}};
          }
          auto const resolved = area_location_reference{polygon};
          return {.geometry_ = resolved,
                  .affected_ways_ =
                      affected_ways(w, l, resolved, area_box(polygon)),
                  .quality_ = std::move(boundary.quality_)};
        } else {
          return {.geometry_ = ref,
                  .affected_ways_ = affected_ways(w, l, ref, area_box(area))};
        }
      },
      ref);
}

}  // namespace osr::openlr

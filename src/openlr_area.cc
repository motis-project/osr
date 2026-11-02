#include "osr/openlr_match.h"

#include <algorithm>
#include <memory>
#include <variant>
#include <vector>

#include "tg.h"

#include "geo/box.h"
#include "geo/polyline.h"

#include "utl/overloaded.h"

#include "osr/lookup.h"
#include "osr/ways.h"

namespace osr::openlr {
namespace {

struct ring_deleter {
  void operator()(tg_ring* r) const { tg_ring_free(r); }
};

struct line_deleter {
  void operator()(tg_line* l) const { tg_line_free(l); }
};

std::vector<tg_point> to_tg(auto const& points) {
  auto result = std::vector<tg_point>{};
  result.reserve(points.size());
  for (auto const& p : points) {
    result.push_back({p.lng(), p.lat()});
  }
  return result;
}

std::vector<geo::latlng> corners(rectangle_area_reference const& r) {
  return {r.lower_left_,
          {r.lower_left_.lat(), r.upper_right_.lng()},
          r.upper_right_,
          {r.upper_right_.lat(), r.lower_left_.lng()}};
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

line_location_reference as_line_reference(closed_line_area_reference const& c) {
  return {.points_ = c.points_,
          .last_ = {.pos_ = c.points_.front().pos_, .line_ = c.last_line_}};
}

geo::polyline path_polyline(path const& p) {
  auto result = geo::polyline{};
  for (auto const& segment : p.segments_) {
    for (auto const& pos : segment.polyline_) {
      if (result.empty() || result.back() != pos) {
        result.push_back(pos);
      }
    }
  }
  return result;
}

template <typename Fn>
std::vector<way_idx_t> affected_ways(ways const& w,
                                     lookup const& l,
                                     geo::box const& box,
                                     Fn&& affects) {
  auto result = std::vector<way_idx_t>{};
  l.find(box, [&](way_idx_t const way) {
    if (affects(w.way_polylines_[way])) {
      result.push_back(way);
    }
  });
  std::ranges::sort(result);
  return result;
}

std::vector<way_idx_t> ways_in_polygon(ways const& w,
                                       lookup const& l,
                                       std::vector<geo::latlng> const& c) {
  auto points = to_tg(c);
  points.push_back(points.front());
  auto const ring = std::unique_ptr<tg_ring, ring_deleter>{
      tg_ring_new(points.data(), static_cast<int>(points.size()))};
  auto box = geo::box{};
  for (auto const& x : c) {
    box.extend(x);
  }
  return affected_ways(w, l, box, [&](auto const& polyline) {
    auto const way_points = to_tg(polyline);
    auto const line = std::unique_ptr<tg_line, line_deleter>{
        tg_line_new(way_points.data(), static_cast<int>(way_points.size()))};
    return tg_geom_intersects(reinterpret_cast<tg_geom const*>(line.get()),
                              reinterpret_cast<tg_geom const*>(ring.get()));
  });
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
  auto const invalid_boundary = [&]() {
    return dereferenced_area{
        .geometry_ = ref,
        .quality_ = {.status_ = dereference_status::kInvalidBoundary,
                     .score_ = 0.0}};
  };

  return std::visit(
      utl::overloaded{
          [&](circle_area_reference const& c) -> dereferenced_area {
            auto const radius = static_cast<double>(c.radius_m_);
            return {.geometry_ = ref,
                    .affected_ways_ = affected_ways(
                        w, l, geo::box{c.center_, radius},
                        [&](auto const& polyline) {
                          return geo::distance_to_polyline(c.center_, polyline)
                                     .distance_to_polyline_ <= radius;
                        })};
          },
          [&](rectangle_area_reference const& r) -> dereferenced_area {
            return {.geometry_ = ref,
                    .affected_ways_ = ways_in_polygon(w, l, corners(r))};
          },
          [&](grid_area_reference const& g) -> dereferenced_area {
            return {.geometry_ = ref,
                    .affected_ways_ =
                        ways_in_polygon(w, l, corners(grid_rectangle(g)))};
          },
          [&](polygon_area_reference const& p) -> dereferenced_area {
            return {.geometry_ = ref,
                    .affected_ways_ = ways_in_polygon(w, l, p.corners_)};
          },
          [&](closed_line_area_reference const& c) -> dereferenced_area {
            auto boundary =
                dereference_line(w, l, profile, params, as_line_reference(c),
                                 config, blocked, elevations);
            if (!boundary.quality_.ok()) {
              return {.geometry_ = ref,
                      .quality_ = std::move(boundary.quality_)};
            }
            auto polygon = path_polyline(boundary.route_.path_);
            if (geo::distance(polygon.front(), polygon.back()) >
                config.search_radius_m_) {
              return invalid_boundary();
            }
            if (polygon.front() == polygon.back()) {
              polygon.pop_back();
            }
            if (polygon.size() < 3U) {
              return invalid_boundary();
            }
            auto affected = ways_in_polygon(w, l, polygon);
            return {.geometry_ = polygon_area_reference{std::move(polygon)},
                    .affected_ways_ = std::move(affected),
                    .quality_ = std::move(boundary.quality_)};
          }},
      ref);
}

}  // namespace osr::openlr

#include "osr/openlr/decode.h"

#include <algorithm>
#include <memory>
#include <vector>

#include "tg.h"

#include "geo/box.h"
#include "geo/polyline.h"

#include "osr/lookup.h"
#include "osr/ways.h"

namespace osr::openlr {

struct ring_deleter {
  void operator()(tg_ring* r) const { tg_ring_free(r); }
};

struct line_deleter {
  void operator()(tg_line* l) const { tg_line_free(l); }
};

std::vector<tg_point> to_tg(auto const& points) {
  auto tg_points = std::vector<tg_point>{};
  tg_points.reserve(points.size());
  for (auto const& p : points) {
    tg_points.push_back({p.lng(), p.lat()});
  }
  return tg_points;
}

std::vector<way_idx_t> affected_ways(ways const& w,
                                     lookup const& l,
                                     geo::box const& box,
                                     auto&& affects) {
  auto affected = std::vector<way_idx_t>{};
  l.find(box, [&](way_idx_t const way) {
    if (affects(w.way_polylines_[way])) {
      affected.push_back(way);
    }
  });
  std::ranges::sort(affected);
  return affected;
}

std::vector<way_idx_t> ways_in_polygon(ways const& w,
                                       lookup const& l,
                                       std::vector<geo::latlng> const& ring) {
  auto points = to_tg(ring);
  if (ring.front() != ring.back()) {
    points.push_back(points.front());
  }
  auto const ring_geom = std::unique_ptr<tg_ring, ring_deleter>{
      tg_ring_new(points.data(), static_cast<int>(points.size()))};
  auto box = geo::box{};
  for (auto const& x : ring) {
    box.extend(x);
  }
  return affected_ways(w, l, box, [&](auto const& polyline) {
    auto const way_points = to_tg(polyline);
    auto const line = std::unique_ptr<tg_line, line_deleter>{
        tg_line_new(way_points.data(), static_cast<int>(way_points.size()))};
    return tg_geom_intersects(
        reinterpret_cast<tg_geom const*>(line.get()),
        reinterpret_cast<tg_geom const*>(ring_geom.get()));
  });
}

std::vector<geo::latlng> corners(rectangle_reference const& r) {
  return {r.lower_left_,
          {r.lower_left_.lat(), r.upper_right_.lng()},
          r.upper_right_,
          {r.upper_right_.lat(), r.lower_left_.lng()}};
}

decoded_area decoder::decode(circle_reference const& ref) const {
  auto const radius = static_cast<double>(ref.radius_m_);
  return {.affected_ways_ = affected_ways(
              w_, l_, geo::box{ref.center_, radius}, [&](auto const& line) {
                return geo::distance_to_polyline(ref.center_, line)
                           .distance_to_polyline_ <= radius;
              })};
}

decoded_area decoder::decode(rectangle_reference const& ref) const {
  return {.affected_ways_ = ways_in_polygon(w_, l_, corners(ref))};
}

decoded_area decoder::decode(grid_reference const& ref) const {
  auto const& [lower_left, upper_right] = ref.rectangle_;
  auto const grid = rectangle_reference{
      .lower_left_ = lower_left,
      .upper_right_ = {
          lower_left.lat() +
              (upper_right.lat() - lower_left.lat()) * ref.num_rows_,
          lower_left.lng() +
              (upper_right.lng() - lower_left.lng()) * ref.num_columns_}};
  return {.affected_ways_ = ways_in_polygon(w_, l_, corners(grid))};
}

decoded_area decoder::decode(polygon_reference const& ref) const {
  return {.affected_ways_ = ways_in_polygon(w_, l_, ref.corners_)};
}

decoded_area decoder::decode(closed_line_reference const& ref) const {
  auto line = decode(line_reference{
      .points_ = ref.points_,
      .last_ = {.pos_ = ref.points_.front().pos_, .line_ = ref.last_line_}});
  if (!line.quality_.ok()) {
    return {.quality_ = std::move(line.quality_)};
  }

  auto boundary = line.path_.polyline();
  if (boundary.size() < 4U || geo::distance(boundary.front(), boundary.back()) >
                                  config_.search_radius_m_) {
    return {.quality_ = {.status_ = decode_status::kInvalidBoundary,
                         .score_ = 0.0}};
  }
  boundary.back() = boundary.front();
  return {.affected_ways_ = ways_in_polygon(w_, l_, boundary),
          .boundary_ = std::move(boundary),
          .quality_ = std::move(line.quality_)};
}

}  // namespace osr::openlr

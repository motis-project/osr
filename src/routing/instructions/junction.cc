#include "osr/routing/instructions/junction.h"

#include <cmath>
#include <algorithm>
#include <utility>

#include "geo/latlng.h"

#include "utl/verify.h"

#include "osr/ways.h"

namespace osr {

double normalize_angle(double const angle) {
  auto const x = std::fmod(angle + 180.0, 360.0);
  return (x < 0.0 ? x + 360.0 : x) - 180.0;
}

double get_angle(geo::latlng const& from,
                 geo::latlng const& hub,
                 geo::latlng const& to) {
  // Bearings increase clockwise, but positive turn angles indicate left.
  return normalize_angle(geo::bearing(from, hub) - geo::bearing(hub, to));
}

double get_min_from_distance(road_class const c, mode const m) {
  if (m == mode::kFoot || m == mode::kWheelchair) {
    return 0.0;
  }
  switch (c) {
    case road_class::kMotorway: return 30.0;
    case road_class::kTrunk:
    case road_class::kPrimary:
    case road_class::kSecondary: return 20.0;
    default: return 5.0;
  }
}

double get_min_to_distance(road_class const c, mode const m) {
  if (m == mode::kFoot || m == mode::kWheelchair) {
    return 5.0;
  }
  switch (c) {
    case road_class::kMotorway: return 100.0;
    case road_class::kTrunk: return 80.0;
    case road_class::kPrimary:
    case road_class::kSecondary: return 20.0;
    default: return 10.0;
  }
}

bool is_accessible(way_properties const& p, direction const dir, mode const m) {
  switch (m) {
    case mode::kFoot:
    case mode::kWheelchair: return p.is_foot_accessible();
    case mode::kBike:
      return p.is_bike_accessible() && p.is_bike_direction_allowed(dir);
    case mode::kCar:
    case mode::kHgv:
      return p.is_car_accessible() && p.is_car_direction_allowed(dir);
    case mode::kRailway: return p.is_railway_accessible();
    case mode::kFerry: return p.is_ferry_accessible();
  }
  std::unreachable();
}

std::size_t get_osm_node_pos(ways const& w,
                             way_idx_t const way,
                             std::uint16_t const node_pos) {
  auto const osm_nodes = w.way_osm_nodes_[way];
  auto const nodes = w.r_->way_nodes_[way];
  auto i = 0U;
  for (auto pos = std::size_t{0U}; pos != osm_nodes.size(); ++pos) {
    if (osm_nodes[pos] == w.node_to_osm_[nodes[i]] && i++ == node_pos) {
      return pos;
    }
  }
  throw utl::fail("node {} of way {} not found", node_pos,
                  to_idx(w.way_osm_idx_[way]));
}

geo::latlng get_point_after(ways const& w,
                            way_idx_t const way,
                            std::size_t pos,
                            direction const dir,
                            double const min_distance) {
  auto const line = w.way_polylines_[way];
  auto const is_forward = dir == direction::kForward;
  auto const last = is_forward ? line.size() - 1U : 0U;
  auto distance = 0.0;
  do {
    auto const next = is_forward ? pos + 1U : pos - 1U;
    distance += geo::distance(line[pos], line[next]);
    pos = next;
  } while (pos != last && distance < min_distance);
  return line[pos].as_latlng();
}

std::optional<junction> get_junction(ways const& w,
                                     way_idx_t const from_way,
                                     direction const from_dir,
                                     node_idx_t const n,
                                     way_idx_t const to_way,
                                     direction const to_dir,
                                     mode const m) {
  auto const& r = *w.r_;
  auto const node_ways = r.node_ways_[n];
  auto const node_pos = r.get_node_in_way_idx(n);

  auto const get_class = [&](way_idx_t const way) {
    return w.way_instruction_properties_[way].road_class_;
  };

  auto j = junction{
      .from_way_ = from_way, .from_dir_ = from_dir, .legs_ = {}, .exit_ = 0U};
  auto from = std::optional<geo::latlng>{};
  for (auto i = way_pos_t{0U}; i != node_ways.size(); ++i) {
    auto const pos = get_osm_node_pos(w, node_ways[i], node_pos[i]);
    auto const has_from = from_dir == direction::kForward
                              ? pos != 0U
                              : pos + 1U != w.way_osm_nodes_[from_way].size();
    if (node_ways[i] == from_way && has_from) {
      from = get_point_after(w, from_way, pos, opposite(from_dir),
                             get_min_from_distance(get_class(from_way), m));
      break;
    }
  }
  if (!from.has_value()) {
    return std::nullopt;
  }

  auto const hub = w.get_node_pos(n).as_latlng();
  for (auto i = way_pos_t{0U}; i != node_ways.size(); ++i) {
    auto const way = node_ways[i];
    auto const pos = get_osm_node_pos(w, way, node_pos[i]);
    for (auto const dir : {direction::kForward, direction::kBackward}) {
      if (pos == (dir == direction::kForward ? w.way_osm_nodes_[way].size() - 1U
                                             : 0U)) {
        continue;
      }
      auto const to = get_point_after(w, way, pos, dir,
                                      get_min_to_distance(get_class(way), m));
      j.legs_.push_back(
          {.way_ = way,
           .dir_ = dir,
           .angle_ = get_angle(*from, hub, to),
           .can_exit_ = is_accessible(r.way_properties_[way], dir, m)});
    }
  }

  auto const find_leg = [&](way_idx_t const way, direction const dir) {
    return std::find_if(
        begin(j.legs_), end(j.legs_),
        [&](junction::leg const& l) { return l.way_ == way && l.dir_ == dir; });
  };

  std::iter_swap(begin(j.legs_), find_leg(from_way, opposite(from_dir)));
  std::sort(std::next(begin(j.legs_)), end(j.legs_),
            [](junction::leg const& a, junction::leg const& b) {
              return a.angle_ > b.angle_;
            });

  auto const exit = find_leg(to_way, to_dir);
  if (exit == end(j.legs_)) {
    return std::nullopt;
  }
  exit->can_exit_ = true;
  j.exit_ = static_cast<std::size_t>(std::distance(begin(j.legs_), exit));
  return j;
}

}  // namespace osr

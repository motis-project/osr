#include "osr/routing/parking_matching.h"

#include <concepts>
#include <algorithm>
#include <functional>
#include <iostream>
#include <iterator>
#include <limits>
#include <optional>
#include <ranges>

#include "geo/latlng.h"
#include "utl/enumerate.h"

#include "osr/location.h"
#include "osr/lookup.h"
#include "osr/routing/additional_connection.h"
#include "osr/routing/profile.h"
#include "osr/routing/profiles/bike_parking.h"
#include "osr/routing/profiles/car_parking.h"
#include "osr/routing/profiles/foot.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

namespace {

using offset = ways::routing::full_additional_connection::offset;

using matching_result_t = std::pair<offset, point>;

// Radius for extended bounding box to find nearby ways
constexpr auto const kExtensionDistance = 20.0;

struct connected_way_candidate {
  bool valid() const { return node_ != node_idx_t::invalid(); }
  offset to_offset() const {
    return {
        .left_ = idx_ == 0 ? offset::side{.node_ = node_, .dist_ = 0U}
                           : offset::side{},
        .right_ = idx_ != 0 ? offset::side{.node_ = node_, .dist_ = 0U}
                            : offset::side{},
        .way_ = way_,
    };
  }
  way_idx_t way_{way_idx_t::invalid()};
  node_idx_t node_{node_idx_t::invalid()};
  double dist_{0.0};
  unsigned idx_{0U};
};

struct best_matching_candidate {
  bool valid() const { return component_ != 0U; }

  bool update_component(std::optional<std::uint32_t> const component) {
    if (!component.has_value() || (valid() && component_ < component)) {
      return false;
    }
    if (!valid() || component < component_) {
      component_ = *component;
      score_ = std::numeric_limits<double>::lowest();
    }
    return true;
  }

  void update(way_idx_t const way_idx,
              match_result::view const& match,
              unsigned const j,
              double const score) {
    if (score <= score_) {
      return;
    }
    auto const& left = match.left(j);
    auto const& right = match.right(j);
    utl::verify(left.way_dir_ == opposite(right.way_dir_),
                "expected opposite directions for matching nodes");
    offset_ = {
        .left_ = {.node_ = left.node_,
                  .dist_ = static_cast<std::uint16_t>(left.dist_to_node_)},
        .right_ = {.node_ = right.node_,
                   .dist_ = static_cast<std::uint16_t>(right.dist_to_node_)},
        .way_ = way_idx};
    dir_ = left.way_dir_;
    score_ = score;
  }

  offset offset_{};
  direction dir_{};
  double score_{std::numeric_limits<double>::lowest()};
  std::uint32_t component_{0U};
};

template <component_class C>
bool is_street_accessible(way_properties const&);

template <>
bool is_street_accessible<component_class::kBike>(way_properties const& props) {
  return props.is_bike_accessible();
}

template <>
bool is_street_accessible<component_class::kCar>(way_properties const& props) {
  return props.is_car_accessible();
}

template <component_class C>
bool is_parking(node_properties const&);

template <>
bool is_parking<component_class::kBike>(node_properties const& props) {
  return props.is_bike_parking();
}

template <>
bool is_parking<component_class::kCar>(node_properties const& props) {
  return props.is_parking();
}

template <component_class C>
bool is_parking(way_properties const&);

template <>
bool is_parking<component_class::kBike>(way_properties const& props) {
  return props.is_bike_parking();
}

template <>
bool is_parking<component_class::kCar>(way_properties const& props) {
  return props.is_parking();
}

double score(double const dist_to_way,
             bool const is_preferred,
             double const level_penalty) {
  // Penalize not designated ways
  // Add shift to find nearby preferred ways, like nearest footpath
  // Lower penalty to not match with ways too far away
  return -(
      (1 + ((is_preferred ? 0.0 : 4.0) / (dist_to_way + 1.0)) + level_penalty) *
      (dist_to_way + 2.5));
}

template <component_class C>
double component_way_score(
    ways const&,
    vec_map<way_idx_t, way_extra_properties> const& way_extra,
    double const dist_to_way,
    way_idx_t,
    double const level_penalty);

template <>
double component_way_score<component_class::kBike>(
    ways const& w,
    vec_map<way_idx_t, way_extra_properties> const&,
    double const dist_to_way,
    way_idx_t const way_idx,
    double const level_penalty) {
  return score(dist_to_way, !w.r_->way_properties_[way_idx].is_big_street(),
               level_penalty);
}

template <>
double component_way_score<component_class::kCar>(
    ways const&,
    vec_map<way_idx_t, way_extra_properties> const& way_extra,
    double const dist_to_way,
    way_idx_t const way_idx,
    double const level_penalty) {
  return score(dist_to_way, way_extra[way_idx].is_parking_aisle(),
               level_penalty);
}

template <>
double component_way_score<component_class::kFoot>(
    ways const&,
    vec_map<way_idx_t, way_extra_properties> const& way_extra,
    double const dist_to_way,
    way_idx_t const way_idx,
    double const level_penalty) {
  return score(dist_to_way, way_extra[way_idx].is_preferred_footpath(),
               level_penalty);
}

double level_penalty(level_t const lvl, way_properties const& props) {
  auto const kMatchingLevelsPenalty = 0.0;  // Both with same level
  auto const kNoLevelsPenalty = 0.0;  // Both without any level
  auto const kGroundMatchingPenalty = 5.0;  // No level and level == 0
  auto const kNoGroundMatchingPenalty = 20.0;  // No level and level != 0
  auto const kDifferentLevelsPenalty = 500.0;  // Both with different levels
  auto const target_level = props.from_level();
  if (lvl == kNoLevel) {
    if (target_level == kNoLevel) {
      return kNoLevelsPenalty;
    } else if (target_level == level_t{0.0F}) {
      return kGroundMatchingPenalty;
    } else {
      return kNoGroundMatchingPenalty;
    }
  } else {
    if (target_level == kNoLevel) {
      return kGroundMatchingPenalty;
    } else if (target_level == lvl) {
      return kMatchingLevelsPenalty;
    } else {
      return kDifferentLevelsPenalty;
    }
  }
}

template <Profile P, component_class C>
std::optional<matching_result_t> find_closest_offset(
    ways const& w,
    lookup const& l,
    vec_map<way_idx_t, way_extra_properties> const& way_extra,
    location const& loc,
    direction const dir) {
  auto const params = typename P::parameters{};
  auto const& class_components = w.r_->get_class_components(C);

  auto best = best_matching_candidate{};

  auto matches = match_result{};
  auto const corrected_loc = loc.lvl_ == kNoLevel ? location{loc.pos_, level_t{0.0F}} : loc;
  l.match<P>(params, corrected_loc, false, dir, 250.0, nullptr, matches, std::nullopt);

  for (auto i = match_idx_t{0U}; i < match_idx_t{matches.size()}; ++i) {
    auto const match = matches[i];
    for (auto j = 0U; j < match.size(); ++j) {
      auto const way_idx = match.way_[j];
      auto const way_component = class_components.get(way_idx);
      if (best.update_component(way_component)) {
        // TODO: MK - Check for levels
        auto const s = component_way_score<C>(
            w, way_extra, match.dist_to_way_[j], way_idx,
            level_penalty(loc.lvl_, w.r_->way_properties_[way_idx]));
        best.update(way_idx, match, j, s);
      }
    }
  }

  if (best.valid()) {
    utl::verify(best.offset_.left_.valid() || best.offset_.right_.valid(),
                "match returned without valid nodes");
    auto const use_left = best.offset_.left_.valid();
    auto const path = l.get_node_candidate_path(
        best.offset_.way_,
        use_left ? best.offset_.left_.node_ : best.offset_.right_.node_,
        use_left ? best.dir_ : opposite(best.dir_), false, loc);
    utl::verify(!path.empty(), "Path should not be empty. way: {} query: {}",
                best.offset_.way_, loc.pos_);
    return {{std::move(best.offset_), point::from_latlng(path.front())}};
  } else {

    std::clog << fmt::format(
        "osr: No matching way found for location {} (component_class={})\n",
        loc.pos_, to_str(C));
    return std::nullopt;
  }
}

}  // namespace

template <ParkingProfile P>
void connect_parking_ways(
    ways& w,
    lookup const& l,
    vec_map<way_idx_t, way_extra_properties> const& way_extra) {
  auto const is_foot_accessible = [&](way_properties const& props) {
    return props.is_foot_accessible();
  };

  auto const get_parking_space_center = [&](way_idx_t const way_idx) {
    auto bbox = geo::box{};
    for (auto const pos : w.way_polylines_[way_idx]) {
      bbox.extend(pos);
    }
    bbox.extend(kExtensionDistance);
    return bbox.centroid();
  };

  auto const is_connected = [&](way_idx_t const way_idx,
                                class_components const& components) {
    return components.get(way_idx).has_value();
  };
  auto const is_node_connected = [&](node_idx_t const node_idx,
                                     class_components const& components) {
    return utl::any_of(w.r_->node_ways_[node_idx],
                       [&](way_idx_t const way_idx) {
                         return components.get(way_idx).has_value();
                       });
  };

  auto const get_connected_way =
      [&](node_idx_t const node_idx, geo::latlng const& center,
          std::function<bool(way_properties const&)> const& is_accessible)
      -> std::optional<matching_result_t> {
    for (auto const [way_pos, connecting_way] :
         utl::enumerate(w.r_->node_ways_[node_idx])) {
      auto const way_props = w.r_->way_properties_[connecting_way];
      if (is_accessible(way_props)) {
        return std::optional<matching_result_t>{{connected_way_candidate{
                                                     .way_ = connecting_way,
                                                     .node_ = node_idx,
                                                     .dist_ = 0U,
                                                     .idx_ = 0U,
                                                 }
                                                     .to_offset(),
                                                 point::from_latlng(center)}};
      }
    }
    std::clog << fmt::format(
        "osr: No accessible way connected to way with component size > 1: "
        "Matching failed for parking space {} at {}.\n",
        node_idx, center);
    return std::nullopt;
  };
  auto const get_closest_connected_way =
      [&](way_idx_t const way_idx, geo::latlng const& center,
          double const approx_distance_lng_degrees,
          std::function<bool(way_properties const&)> const& is_accessible)
      -> std::optional<matching_result_t> {
    auto best = connected_way_candidate{};
    for (auto const [i, node_idx] : utl::enumerate(w.r_->way_nodes_[way_idx])) {
      for (auto const [way, connecting_way] :
           utl::enumerate(w.r_->node_ways_[node_idx])) {
        auto const way_props = w.r_->way_properties_[connecting_way];
        if (connecting_way != way_idx && is_accessible(way_props)) {
          auto const dist = geo::approx_squared_distance(
              center, w.r_->node_positions_[node_idx],
              approx_distance_lng_degrees);
          if (best.node_ == node_idx_t::invalid() || dist < best.dist_) {
            best = {
                .way_ = connecting_way,
                .node_ = node_idx,
                .dist_ = dist,
                .idx_ = static_cast<unsigned>(i),
            };
            // We can pick any way using this node as candidate
            break;
          }
        }
      }
    }
    if (!best.valid()) {
      // TODO: MK - Why can inaccessible ways have a non trivial component?
      std::clog << fmt::format(
          "osr: No accessible way connected to way with component size > 1: "
          "Matching failed for parking space {} with center {}.\n",
          way_idx, center);
      return std::nullopt;
    }
    return std::optional<matching_result_t>{
        {best.to_offset(), w.r_->node_positions_[best.node_]}};
  };

  auto const make_node_connection =
      [&](geo::latlng const& center, geo::latlng street_way_point,
          geo::latlng foot_way_point) -> vec<point> {
    auto conn = vec<point>{};
    conn.push_back(point::from_latlng(street_way_point));
    conn.push_back(point::from_latlng(center));
    conn.push_back(point::from_latlng(foot_way_point));
    return conn;
  };
  auto const make_connection =
      [&](geo::latlng const& center, double const approx_distance_lng_degrees,
          geo::latlng street_way_point, geo::latlng street_connection_point,
          geo::latlng foot_connection_point,
          geo::latlng foot_way_point) -> vec<point> {
    auto const is_closer_than_center = [&](geo::latlng const& p,
                                           geo::latlng const& candidate) {
      return geo::approx_squared_distance(p, candidate,
                                          approx_distance_lng_degrees) <
             geo::approx_squared_distance(p, center,
                                          approx_distance_lng_degrees);
    };

    auto conn = vec<point>{};
    auto last = geo::latlng{};
    auto const add_point = [&](geo::latlng const p) {
      if (conn.empty() || p != last) {
        conn.push_back(point::from_latlng(p));
        last = p;
      }
    };
    add_point(street_way_point);
    if (is_closer_than_center(street_way_point, street_connection_point)) {
      add_point(street_connection_point);
    }
    if (is_closer_than_center(foot_way_point, foot_connection_point)) {
      add_point(foot_connection_point);
    }
    add_point(foot_way_point);

    return conn;
  };

  w.r_->has_additional_connections_.resize(w.n_nodes());

  auto const& foot_components =
      w.r_->get_class_components(component_class::kFoot);
  auto const& street_components =
      w.r_->get_class_components(P::kStreetComponentClass);
  // Connect to parking space nodes(nodes)
  for (auto i = 0U; i != w.n_nodes(); ++i) {
    auto const node_idx = node_idx_t{i};
    auto const p = w.r_->node_properties_[node_idx];

    if (!is_parking<P::kStreetComponentClass>(p)) {
      continue;
    }
    auto const is_street_connected =
        is_node_connected(node_idx, street_components);
    auto const is_foot_connected = is_node_connected(node_idx, foot_components);
    if (is_street_connected && is_foot_connected) {
      // Already connected => Nothing to do
      continue;
    }

    // TODO: MK - Use point only?
    auto const center = w.r_->node_positions_[node_idx].as_latlng();
    auto const lvl = w.r_->node_properties_[node_idx].from_level();

    auto const loc = location{.pos_ = center, .lvl_ = lvl};

    auto const street_matching =
        is_street_connected
            ? get_connected_way(node_idx, center,
                                is_street_accessible<P::kStreetComponentClass>)
            : find_closest_offset<typename P::streetp,
                                  P::kStreetComponentClass>(
                  w, l, way_extra, loc, direction::kBackward);
    if (!street_matching.has_value()) {
      std::clog << fmt::format(
          "osr: parking space matching failed for street offset on node {} "
          "(center: {})\n",
          *w.get_osm_node(node_idx), center);
      continue;
    }

    // Assume street accessible ways are usually also foot accessible
    // => matching ways should be in the same (foot) component

    // TODO Get component during 'is_connected' std::find -> ...
    auto const is_same_foot_component = false;
    // foot_components.get(street_matching->first.way_) ==
    // foot_components.get(way_idx);
    auto const foot_matching =
        (is_foot_connected && is_same_foot_component)
            ? get_connected_way(node_idx, center, is_foot_accessible)
            : find_closest_offset<foot<false>, component_class::kFoot>(
                  w, l, way_extra, loc, direction::kForward);
    if (!foot_matching.has_value()) {
      std::clog << fmt::format(
          "osr: parking space matching failed for foot offset on node {} "
          "(center: {})\n",
          *w.get_osm_node(node_idx), center);
      continue;
    }

    auto [foot_offset, foot_way_point] = *foot_matching;
    auto [street_offset, street_way_point] = *street_matching;
    if (!foot_offset.left_.valid() && !foot_offset.right_.valid()) {
      fmt::println("Connected footpath not usable! Way: {}  at: {}",
                   foot_offset.way_, foot_way_point);
      continue;
    }
    if (!street_offset.left_.valid() && !street_offset.right_.valid()) {
      fmt::println("Connected street is not usable! Way: {}  at: {}",
                   street_offset.way_, street_way_point);
      continue;
    }

    auto conn = make_node_connection(center, street_way_point, foot_way_point);
    add_additional_connection(
        w, std::move(street_offset), std::move(foot_offset), std::move(conn),
        P::kStreetComponentClass == component_class::kCar,
        P::kStreetComponentClass == component_class::kBike);
  }
  // Connect to parking spaces (ways)
  for (auto i = 0U; i != w.n_ways(); ++i) {
    auto const way_idx = way_idx_t{i};
    auto const p = w.r_->way_properties_[way_idx];

    if (!is_parking<P::kStreetComponentClass>(p)) {
      continue;
    }
    auto const is_street_connected = is_connected(way_idx, street_components);
    auto const is_foot_connected = is_connected(way_idx, foot_components);
    if (is_street_connected && is_foot_connected) {
      // Already connected => Nothing to do
      continue;
    }

    auto const center = get_parking_space_center(way_idx);
    auto const approx_distance_lng_degrees =
        geo::approx_distance_lng_degrees(center);
    auto const lvl = w.r_->way_properties_[way_idx].from_level();

    auto const loc = location{.pos_ = center, .lvl_ = lvl};

    auto const street_matching =
        is_street_connected
            ? get_closest_connected_way(
                  way_idx, center, approx_distance_lng_degrees,
                  is_street_accessible<P::kStreetComponentClass>)
            : find_closest_offset<typename P::streetp,
                                  P::kStreetComponentClass>(
                  w, l, way_extra, loc, direction::kBackward);
    if (!street_matching.has_value()) {
      std::clog << fmt::format(
          "osr: parking space matching failed for street offset on way {} "
          "(center: {})\n",
          *w.get_osm_way(way_idx), center);
      continue;
    }

    // Assume street accessible ways are usually also foot accessible
    // => matching ways should be in the same (foot) component
    auto const is_same_foot_component =
        foot_components.get(street_matching->first.way_) ==
        foot_components.get(way_idx);
    auto const foot_matching =
        (is_foot_connected && is_same_foot_component)
            ? get_closest_connected_way(way_idx, center,
                                        approx_distance_lng_degrees,
                                        is_foot_accessible)
            : find_closest_offset<foot<false>, component_class::kFoot>(
                  w, l, way_extra, loc, direction::kForward);
    if (!foot_matching.has_value()) {
      std::clog << fmt::format(
          "osr: parking space matching failed for foot offset on way {} "
          "(center: {})\n",
          *w.get_osm_way(way_idx), center);
      continue;
    }

    auto [foot_offset, foot_way_point] = *foot_matching;
    auto [street_offset, street_way_point] = *street_matching;
    if (!foot_offset.left_.valid() && !foot_offset.right_.valid()) {
      fmt::println("Connected footpath not usable! Way: {}  at: {}",
                   foot_offset.way_, foot_way_point);
      continue;
    }
    if (!street_offset.left_.valid() && !street_offset.right_.valid()) {
      fmt::println("Connected street is not usable! Way: {}  at: {}",
                   street_offset.way_, street_way_point);
      continue;
    }

    auto const street_connection_point =
        geo::approx_squared_distance_to_polyline(street_way_point,
                                                 w.way_polylines_[way_idx],
                                                 approx_distance_lng_degrees);
    auto const foot_connection_point = geo::approx_squared_distance_to_polyline(
        foot_way_point, w.way_polylines_[way_idx], approx_distance_lng_degrees);
    auto conn = make_connection(center, approx_distance_lng_degrees,
                                street_way_point, street_connection_point.best_,
                                foot_connection_point.best_, foot_way_point);
    add_additional_connection(
        w, std::move(street_offset), std::move(foot_offset), std::move(conn),
        P::kStreetComponentClass == component_class::kCar,
        P::kStreetComponentClass == component_class::kBike);
  }
}

void connect_parking_ways(
    ways& w,
    lookup const& l,
    vec_map<way_idx_t, way_extra_properties> const& way_extra) {

  connect_parking_ways<bike_parking<true>>(w, l, way_extra);
  connect_parking_ways<car_parking<false, true>>(w, l, way_extra);

  utl::sort(w.r_->additional_node_connections_);
  // Ensure no duplicates are stored
  auto const last = std::unique(begin(w.r_->additional_node_connections_),
                                end(w.r_->additional_node_connections_));
  w.r_->additional_node_connections_.erase(
      last, end(w.r_->additional_node_connections_));
}

}  // namespace osr

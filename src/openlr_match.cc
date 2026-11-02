#include "osr/openlr_match.h"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <array>
#include <iterator>
#include <numeric>
#include <optional>
#include <type_traits>
#include <variant>
#include <vector>

#include "geo/box.h"
#include "geo/polyline.h"

#include "utl/enumerate.h"
#include "utl/to_vec.h"
#include "utl/verify.h"

#include "osr/location.h"
#include "osr/lookup.h"
#include "osr/routing/route.h"
#include "osr/routing/with_profile.h"
#include "osr/ways.h"

namespace osr::openlr {
namespace {

// Heuristic compatibility score between the LRP FOW (row) and candidate way
// FOW (column)
constexpr auto const kFowStandInScore =
    std::array{std::array{0.50, 0.50, 0.50, 0.50, 0.50, 0.50, 0.50, 0.50},
               std::array{0.50, 1.00, 0.75, 0.00, 0.00, 0.00, 0.00, 0.00},
               std::array{0.50, 0.75, 1.00, 0.75, 0.50, 0.00, 0.00, 0.00},
               std::array{0.50, 0.00, 0.75, 1.00, 0.50, 0.50, 0.00, 0.00},
               std::array{0.50, 0.00, 0.50, 0.50, 1.00, 0.50, 0.00, 0.00},
               std::array{0.50, 0.00, 0.00, 0.50, 0.50, 1.00, 0.00, 0.00},
               std::array{0.50, 0.00, 0.00, 0.00, 0.00, 0.00, 1.00, 0.00},
               std::array{0.50, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 1.00}};

// Location Reference Point
struct lrp {
  geo::latlng pos_{};
  line_attributes line_{};
  std::optional<path_attributes> path_{};
  bool is_first_{false};
  bool is_last_{false};
};

struct way_candidate {
  double dist_to_way_{};
  way_idx_t way_{way_idx_t::invalid()};
  candidate_node left_{}, right_{};
  endpoint_state_t state_{kNoEndpointState};
  geo::latlng closest_point_on_way_{};
  std::size_t segment_idx_{};
};

struct scored_candidate {
  way_candidate from_candidate_{};
  way_candidate to_candidate_{};
  direction dir_{direction::kForward};
  double score_{};
  cost_t penalty_{};
};

struct segment_match {
  path path_{};
  std::size_t from_{};
  std::size_t to_{};
  cost_t cost_{};
};

struct best_state {
  cost_t cost_{kInfeasible};
  std::optional<std::size_t> pred_{};
  std::optional<std::size_t> segment_{};
};

std::uint8_t idx(frc const x) { return static_cast<std::uint8_t>(x); }

std::uint8_t idx(fow const x) { return static_cast<std::uint8_t>(x); }

double interval_midpoint(interval const& x) { return (x.from_ + x.to_) / 2.0; }

bool contains_angle(interval const& x, double angle) {
  angle = std::fmod(angle + 360.0, 360.0);
  auto const from = std::fmod(x.from_ + 360.0, 360.0);
  auto const to = std::fmod(x.to_ + 360.0, 360.0);
  if (from <= to) {
    return angle >= from && angle <= to;
  }
  return angle >= from || angle <= to;
}

double angle_difference(double const a, double const b) {
  return std::abs(std::fmod(std::abs(a - b) + 180.0, 360.0) - 180.0);
}

double interval_angle_difference(interval const& x, double const angle) {
  if (contains_angle(x, angle)) {
    return 0.0;
  }
  return std::min(angle_difference(x.from_, angle),
                  angle_difference(x.to_, angle));
}

double score_frc(frc const wanted, frc const actual) {
  return 1.0 - static_cast<double>(std::abs(static_cast<int>(idx(actual)) -
                                            static_cast<int>(idx(wanted)))) /
                   7.0;
}

double score_geo(double const distance, double const radius) {
  return distance < radius ? 1.0 - distance / radius : 0.0;
}

geo::latlng interpolate(geo::latlng const& a,
                        geo::latlng const& b,
                        double const ratio) {
  return {.lat_ = a.lat_ + (b.lat_ - a.lat_) * ratio,
          .lng_ = a.lng_ + (b.lng_ - a.lng_) * ratio};
}

std::optional<double> bearing_from_candidate(ways const& w,
                                             way_candidate const& candidate,
                                             direction const way_dir,
                                             bool const is_last,
                                             double const distance) {
  constexpr auto const kMinBearingLength = 1.0;

  auto const& polyline = w.way_polylines_[candidate.way_];
  assert(polyline.size() >= 2U);

  auto prev = candidate.closest_point_on_way_;
  auto remaining = distance;
  // The last LRP bearing points back along its incoming line.
  auto const geometry_dir = is_last ? opposite(way_dir) : way_dir;
  if (geometry_dir == direction::kBackward) {
    for (auto i = candidate.segment_idx_ + 1U; i-- > 0U;) {
      auto const next = polyline[i];
      auto const d = geo::distance(prev, next);
      if (d >= remaining && d > 0.0) {
        return geo::bearing(prev, interpolate(prev, next, remaining / d));
      }
      remaining -= d;
      prev = next;
      if (i == 0U) {
        break;
      }
    }
  } else {
    for (auto i = candidate.segment_idx_ + 1U; i < polyline.size(); ++i) {
      auto const next = polyline[i];
      auto const d = geo::distance(prev, next);
      if (d >= remaining && d > 0.0) {
        return geo::bearing(prev, interpolate(prev, next, remaining / d));
      }
      remaining -= d;
      prev = next;
    }
  }
  if (distance - remaining < kMinBearingLength) {
    return std::nullopt;
  }
  return geo::bearing(candidate.closest_point_on_way_, prev);
}

cost_t candidate_penalty(double const score, dereference_config const& config) {
  return static_cast<cost_t>(
      std::round((1.0 - std::clamp(score, 0.0, 1.0)) *
                 static_cast<double>(config.candidate_penalty_scale_)));
}

std::vector<lrp> lrps(line_location_reference const& ref) {
  auto points = std::vector<lrp>{};
  points.reserve(ref.points_.size() + 1U);
  for (auto const& p : ref.points_) {
    points.push_back({.pos_ = p.pos_,
                      .line_ = p.line_,
                      .path_ = p.path_,
                      .is_first_ = points.empty(),
                      .is_last_ = false});
  }
  points.push_back({.pos_ = ref.last_.pos_,
                    .line_ = ref.last_.line_,
                    .path_ = std::nullopt,
                    .is_last_ = true});
  return points;
}

void add_match(match_result& out, way_candidate const& c) {
  auto const to_node = [](candidate_node const& n) {
    return match_result::node{
        .node_ = n.node_,
        .dist_to_node_ = static_cast<float>(n.dist_to_node_),
        .cost_ = n.cost_};
  };
  out.start(kNoLevel);
  out.add(static_cast<float>(c.dist_to_way_), c.way_,
          {.left_ = to_node(c.left_), .right_ = to_node(c.right_)}, c.state_);
  out.finish();
}

template <Profile P>
bool is_way_feasible(ways const& w,
                     typename P::parameters const& params,
                     way_idx_t const way,
                     direction const travel_dir,
                     route_end const end,
                     endpoint_state_t const state) {
  return P::endpoint_way_feasible(
      params, endpoint_way_query{.w_ = *w.r_,
                                 .timezones_ = w.timezones_,
                                 .way_ = way,
                                 .props_ = w.r_->way_properties_[way],
                                 .way_dir_ = travel_dir,
                                 .search_dir_ = direction::kForward,
                                 .end_ = end,
                                 .state_ = state,
                                 .start_time_ = std::nullopt});
}

template <Profile P>
std::vector<scored_candidate> find_candidates(
    ways const& w,
    lookup const& l,
    typename P::parameters const& params,
    lrp const& point,
    dereference_config const& config,
    bitvec<node_idx_t> const* blocked) {
  auto candidates = std::vector<scored_candidate>{};
  candidates.reserve(config.max_candidates_per_lrp_);
  auto const min_score_first = [](auto const& a, auto const& b) {
    return a.score_ > b.score_;
  };
  auto const approx_distance_lng_degrees =
      geo::approx_distance_lng_degrees(point.pos_);
  auto const squared_radius = config.search_radius_m_ * config.search_radius_m_;
  auto const loc = location{.pos_ = point.pos_, .lvl_ = kNoLevel};

  l.find(geo::box{point.pos_, config.search_radius_m_}, [&](way_idx_t const
                                                                way) {
    auto const [squared_dist, best, segment_idx] =
        geo::approx_squared_distance_to_polyline<
            std::tuple<double, geo::latlng, size_t>>(
            point.pos_, w.way_polylines_[way], approx_distance_lng_degrees);
    if (squared_dist >= squared_radius) {
      return;
    }

    auto from_wc = way_candidate{.dist_to_way_ = std::sqrt(squared_dist),
                                 .way_ = way,
                                 .closest_point_on_way_ = best,
                                 .segment_idx_ = segment_idx};
    auto const find_nodes = [&](way_candidate& wc, bool const reverse) {
      wc.state_ = endpoint_state_of<P>(
          params, route_end_of(reverse, direction::kForward),
          [&]() { return best; });
      for (auto const dir : {direction::kBackward, direction::kForward}) {
        (dir == direction::kBackward ? wc.left_ : wc.right_) =
            l.find_next_node<P>(params, way, wc.dist_to_way_, loc, dir,
                                loc.lvl_, reverse, direction::kForward, blocked,
                                wc.state_, approx_distance_lng_degrees, best,
                                segment_idx);
      }
    };

    auto to_wc = from_wc;
    if (!point.is_last_) {
      find_nodes(from_wc, false);
    }
    if (!point.is_first_) {
      find_nodes(to_wc, true);
    }

    auto const road_class = w.way_road_classes_[way];
    auto const static_score =
        config.geo_weight_ *
            score_geo(from_wc.dist_to_way_, config.search_radius_m_) +
        config.frc_weight_ * score_frc(point.line_.frc_, get_frc(road_class)) +
        config.fow_weight_ *
            kFowStandInScore[idx(point.line_.fow_)][idx(get_fow(road_class))];

    for (auto const way_dir : {direction::kForward, direction::kBackward}) {
      if ((!point.is_last_ &&
           !is_way_feasible<P>(w, params, way, way_dir, route_end::kOrigin,
                               from_wc.state_)) ||
          (!point.is_first_ &&
           !is_way_feasible<P>(w, params, way, way_dir, route_end::kDestination,
                               to_wc.state_))) {
        continue;
      }

      // Leave the LRP in way_dir (outgoing node ahead), arrive in way_dir
      // (incoming node behind).
      auto const fwd = way_dir == direction::kForward;
      auto from = from_wc;
      (fwd ? from.left_ : from.right_) = candidate_node{};
      auto to = to_wc;
      (fwd ? to.right_ : to.left_) = candidate_node{};

      auto const bearing = bearing_from_candidate(
          w, from_wc, way_dir, point.is_last_, config.bearing_distance_m_);
      if (!bearing.has_value()) {
        continue;
      }
      auto const bearing_diff =
          interval_angle_difference(point.line_.bearing_degrees_, *bearing);
      if (bearing_diff > config.max_bearing_deviation_deg_) {
        continue;
      }

      auto const score =
          static_score + config.bearing_weight_ * (1.0 - bearing_diff / 180.0);
      if (score < config.min_score_) {
        continue;
      }
      if (config.max_candidates_per_lrp_ == 0U) {
        continue;
      }
      auto candidate =
          scored_candidate{.from_candidate_ = from,
                           .to_candidate_ = to,
                           .dir_ = way_dir,
                           .score_ = score,
                           .penalty_ = candidate_penalty(score, config)};
      if (candidates.size() < config.max_candidates_per_lrp_) {
        candidates.push_back(std::move(candidate));
        std::push_heap(begin(candidates), end(candidates), min_score_first);
      } else if (score > candidates.front().score_) {
        std::pop_heap(begin(candidates), end(candidates), min_score_first);
        candidates.back() = std::move(candidate);
        std::push_heap(begin(candidates), end(candidates), min_score_first);
      }
    }
  });

  std::sort(begin(candidates), end(candidates),
            [](auto const& a, auto const& b) { return a.score_ > b.score_; });
  return candidates;
}

double max_dnp(interval const& dnp, dereference_config const& config) {
  return dnp.to_ * (1.0 + config.max_dnp_deviation_) +
         config.tolerated_dnp_deviation_m_;
}

double dnp_score(path const& p,
                 interval const& dnp,
                 dereference_config const& config) {
  auto const below = dnp.from_ - p.dist_;
  auto const above = p.dist_ - dnp.to_;
  auto const tolerance = below > 0.0 ? dnp.from_ * config.max_dnp_deviation_ +
                                           config.tolerated_dnp_deviation_m_
                                     : dnp.to_ * config.max_dnp_deviation_ +
                                           config.tolerated_dnp_deviation_m_;
  auto const outside = std::max({0.0, below, above});
  return tolerance > 0.0 ? std::clamp(1.0 - outside / tolerance, 0.0, 1.0)
                         : (outside > 0.0 ? 0.0 : 1.0);
}

bool satisfies_dnp(path const& p,
                   interval const& dnp,
                   dereference_config const& config) {
  auto const min = std::max(0.0, dnp.from_ * (1.0 - config.max_dnp_deviation_) -
                                     config.tolerated_dnp_deviation_m_);
  return p.dist_ >= min && p.dist_ <= max_dnp(dnp, config);
}

cost_t dnp_penalty(path const& p,
                   interval const& dnp,
                   dereference_config const& config) {
  auto const expected = std::max(1.0, interval_midpoint(dnp));
  auto const normalized = std::abs(p.dist_ - interval_midpoint(dnp)) / expected;
  return static_cast<cost_t>(std::llround(
      normalized * static_cast<double>(config.dnp_penalty_scale_)));
}

cost_t add_cost(cost_t const a, cost_t const b) {
  return clamp_cost(static_cast<std::uint64_t>(a) +
                    static_cast<std::uint64_t>(b));
}

double offset_meters(std::optional<offset> const& offset, double const total) {
  if (!offset.has_value()) {
    return 0.0;
  }
  auto const value = interval_midpoint(offset->value_);
  return offset->format_ == offset_format::kRelative ? value * total : value;
}

geo::polyline trim_polyline_front(geo::polyline line, double remaining) {
  while (line.size() >= 2U && remaining > 0.0) {
    auto const d = geo::distance(line[0], line[1]);
    if (d > remaining) {
      line[0] = interpolate(line[0], line[1], remaining / d);
      return line;
    }
    remaining -= d;
    line.erase(begin(line));
  }
  return line;
}

geo::polyline trim_polyline_back(geo::polyline line, double remaining) {
  while (line.size() >= 2U && remaining > 0.0) {
    auto const d =
        geo::distance(line[line.size() - 1U], line[line.size() - 2U]);
    if (d > remaining) {
      line.back() =
          interpolate(line.back(), line[line.size() - 2U], remaining / d);
      return line;
    }
    remaining -= d;
    line.pop_back();
  }
  return line;
}

path trim_offsets(path p, double positive, double negative) {
  utl::verify(positive + negative < p.dist_,
              "OpenLR offsets exceed path length");

  while (!p.segments_.empty() && positive > 0.0) {
    auto& s = p.segments_.front();
    if (s.dist_ > positive) {
      s.polyline_ = trim_polyline_front(std::move(s.polyline_), positive);
      s.dist_ -= static_cast<distance_t>(positive);
      break;
    }
    positive -= s.dist_;
    p.segments_.erase(begin(p.segments_));
  }

  while (!p.segments_.empty() && negative > 0.0) {
    auto& s = p.segments_.back();
    if (s.dist_ > negative) {
      s.polyline_ = trim_polyline_back(std::move(s.polyline_), negative);
      s.dist_ -= static_cast<distance_t>(negative);
      break;
    }
    negative -= s.dist_;
    p.segments_.pop_back();
  }

  p.dist_ = std::accumulate(begin(p.segments_), end(p.segments_), 0.0,
                            [](auto const sum, auto const& s) {
                              return sum + static_cast<double>(s.dist_);
                            });
  p.cost_ = std::accumulate(
      begin(p.segments_), end(p.segments_), cost_t{0U},
      [](auto const sum, auto const& s) { return add_cost(sum, s.cost_); });
  return p;
}

std::optional<matched_route> make_result(std::vector<path> segments,
                                         offsets const& offsets) {
  utl::verify(!segments.empty(), "OpenLR dereference: matched path is empty");

  auto const positive =
      offset_meters(offsets.positive_, segments.front().dist_);
  auto const negative = offset_meters(offsets.negative_, segments.back().dist_);
  if (positive >= segments.front().dist_ || negative >= segments.back().dist_ ||
      (segments.size() == 1U &&
       positive + negative >= segments.front().dist_)) {
    return std::nullopt;
  }

  if (segments.size() == 1U) {
    segments.front() =
        trim_offsets(std::move(segments.front()), positive, negative);
  } else {
    segments.front() = trim_offsets(std::move(segments.front()), positive, 0.0);
    segments.back() = trim_offsets(std::move(segments.back()), 0.0, negative);
  }

  auto result = matched_route{};
  result.path_.cost_ = 0U;
  result.segment_offsets_.reserve(segments.size() + 1U);
  result.path_.segments_.reserve(
      std::accumulate(begin(segments), end(segments), std::size_t{0U},
                      [](auto const size, auto const& segment) {
                        return size + segment.segments_.size();
                      }));
  result.n_routed_ = static_cast<unsigned>(segments.size());
  for (auto& seg : segments) {
    result.segment_offsets_.push_back(result.path_.segments_.size());
    result.path_.dist_ += seg.dist_;
    result.path_.cost_ = add_cost(result.path_.cost_, seg.cost_);
    result.path_.segments_.insert(end(result.path_.segments_),
                                  std::make_move_iterator(begin(seg.segments_)),
                                  std::make_move_iterator(end(seg.segments_)));
  }
  result.segment_offsets_.push_back(result.path_.segments_.size());
  return result;
}

geo::latlng path_start(path const& p) {
  auto const segment = std::ranges::find_if(
      p.segments_, [](auto const& s) { return !s.polyline_.empty(); });
  utl::verify(segment != end(p.segments_),
              "OpenLR dereference: matched point path is empty");
  return segment->polyline_.front();
}

line_location_reference as_line_reference(point_along_line_reference const& p) {
  return {.points_ = {p.point_}, .last_ = p.last_, .offsets_ = p.offsets_};
}

std::vector<segment_match> find_segment_matches(
    ways const& w,
    lookup const& l,
    search_profile const profile,
    profile_parameters const& all_profile_params,
    geo::latlng const& from_pos,
    geo::latlng const& to_pos,
    std::vector<scored_candidate> const& from,
    std::vector<scored_candidate> const& to,
    path_attributes const& attrs,
    dereference_config const& config,
    bitvec<node_idx_t> const* blocked,
    elevation_storage const* elevations) {
  auto const tolerated = config.tolerated_lfrc_[idx(attrs.lfrcnp_)];
  // Paths longer than the DNP allows get rejected, so their cost (length
  // with FRC penalty + both matching penalties) bounds the search.
  auto const route_max = clamp_cost(static_cast<std::uint64_t>(
      std::ceil(
          max_dnp(attrs.dnp_meters_, config) *
              (1.0 + 7.0 * std::max(0.0, config.lfrc_penalty_per_level_)) +
          2.0 * config.search_radius_m_) +
      1.0));
  auto const frc_penalty = distance_profile_frc_penalty{
      .road_classes_ = {w.way_road_classes_.data(), w.way_road_classes_.size()},
      .tolerated_ = tolerated,
      .penalty_per_level_ = config.lfrc_penalty_per_level_};
  auto matches = std::vector<segment_match>{};
  matches.reserve(from.size() * to.size());
  auto from_matches = match_result{};
  for (auto const& candidate : from) {
    add_match(from_matches, candidate.from_candidate_);
  }
  auto to_matches = match_result{};
  for (auto const& candidate : to) {
    add_match(to_matches, candidate.to_candidate_);
  }
  auto const get_dir = [](scored_candidate const& c) { return c.dir_; };
  auto route_paths = route_distance_matrix(
      all_profile_params, w, l, profile,
      location{.pos_ = from_pos, .lvl_ = kNoLevel},
      location{.pos_ = to_pos, .lvl_ = kNoLevel}, from_matches,
      utl::to_vec(from, get_dir), to_matches, utl::to_vec(to, get_dir),
      route_max, blocked, elevations, frc_penalty);

  for (auto const [from_idx, from_candidate] : utl::enumerate(from)) {
    for (auto const [to_idx, to_candidate] : utl::enumerate(to)) {
      auto& route_path = route_paths[from_idx][to_idx];
      if (!route_path.has_value() ||
          !satisfies_dnp(*route_path, attrs.dnp_meters_, config)) {
        continue;
      }
      auto const cost = add_cost(
          add_cost(route_path->cost_, from_candidate.penalty_),
          add_cost(to_candidate.penalty_,
                   dnp_penalty(*route_path, attrs.dnp_meters_, config)));
      matches.push_back({.path_ = std::move(*route_path),
                         .from_ = from_idx,
                         .to_ = to_idx,
                         .cost_ = cost});
    }
  }
  return matches;
}

struct candidate_chain {
  // first LRP pair without a route continuing the chain
  std::optional<std::size_t> broken_segment_{};
  std::vector<std::size_t> candidates_{};  // per LRP
  std::vector<path> paths_{};  // per LRP pair
};

candidate_chain select_candidate_chain(
    std::vector<std::vector<scored_candidate>> const& candidates,
    std::vector<std::vector<segment_match>>& segment_matches) {
  auto states = std::vector<std::vector<best_state>>(candidates.size());
  states.front().resize(candidates.front().size());
  for (auto& state : states.front()) {
    state.cost_ = 0U;
  }

  for (auto seg_idx = 0U; seg_idx < segment_matches.size(); ++seg_idx) {
    states[seg_idx + 1U].resize(candidates[seg_idx + 1U].size());
    for (auto const [match_idx, match] :
         utl::enumerate(segment_matches[seg_idx])) {
      auto const prev_cost = states[seg_idx][match.from_].cost_;
      if (prev_cost == kInfeasible) {
        continue;
      }
      auto const cost = add_cost(prev_cost, match.cost_);
      auto& state = states[seg_idx + 1U][match.to_];
      if (cost < state.cost_) {
        state = {.cost_ = cost, .pred_ = match.from_, .segment_ = match_idx};
      }
    }
    if (std::ranges::all_of(states[seg_idx + 1U], [](best_state const& x) {
          return x.cost_ == kInfeasible;
        })) {
      return {.broken_segment_ = seg_idx};
    }
  }

  auto const& last_states = states.back();
  auto const best_it = std::ranges::min_element(
      last_states,
      [](auto const& a, auto const& b) { return a.cost_ < b.cost_; });

  auto chain = candidate_chain{
      .candidates_ = std::vector<std::size_t>(candidates.size()),
      .paths_ = std::vector<path>(segment_matches.size())};
  auto candidate_idx =
      static_cast<std::size_t>(std::distance(begin(last_states), best_it));
  chain.candidates_.back() = candidate_idx;
  for (auto seg_idx = segment_matches.size(); seg_idx-- > 0U;) {
    auto const& state = states[seg_idx + 1U][candidate_idx];
    utl::verify(state.segment_.has_value() && state.pred_.has_value(),
                "OpenLR dereference: invalid candidate chain");
    chain.paths_[seg_idx] =
        std::move(segment_matches[seg_idx][*state.segment_].path_);
    candidate_idx = *state.pred_;
    chain.candidates_[seg_idx] = candidate_idx;
  }
  return chain;
}

dereferenced_line failed(dereference_status const status,
                         std::size_t const lrp_idx) {
  return {.quality_ = {.status_ = status, .lrp_idx_ = lrp_idx, .score_ = 0.0}};
}

template <Profile P>
dereferenced_line dereference_line_impl(
    ways const& w,
    lookup const& l,
    search_profile const profile,
    profile_parameters const& all_profile_params,
    typename P::parameters const& profile_params,
    line_location_reference const& ref,
    dereference_config const& config,
    bitvec<node_idx_t> const* blocked,
    elevation_storage const* elevations) {
  auto const points = lrps(ref);
  utl::verify(points.size() >= 2U,
              "OpenLR line reference requires at least 2 LRPs");

  auto candidates = std::vector<std::vector<scored_candidate>>{};
  candidates.reserve(points.size());
  for (auto const [point_idx, point] : utl::enumerate(points)) {
    candidates.push_back(
        find_candidates<P>(w, l, profile_params, point, config, blocked));
    if (candidates.back().empty()) {
      return failed(dereference_status::kNoCandidates, point_idx);
    }
  }

  auto segment_matches =
      std::vector<std::vector<segment_match>>(points.size() - 1U);
  for (auto i = 0U; i + 1U < points.size(); ++i) {
    segment_matches[i] = find_segment_matches(
        w, l, profile, all_profile_params, points[i].pos_, points[i + 1U].pos_,
        candidates[i], candidates[i + 1U], *points[i].path_, config, blocked,
        elevations);
    if (segment_matches[i].empty()) {
      return failed(dereference_status::kNoRoute, i);
    }
  }

  auto chain = select_candidate_chain(candidates, segment_matches);
  if (chain.broken_segment_.has_value()) {
    return failed(dereference_status::kNoRoute, *chain.broken_segment_);
  }

  // Connectors from the LRPs into the graph run along the candidate ways.
  for (auto const [i, p] : utl::enumerate(chain.paths_)) {
    if (p.segments_.empty()) {
      continue;
    }
    auto const set_way = [](path::segment& s, way_idx_t const way) {
      if (s.way_ == way_idx_t::invalid()) {
        s.way_ = way;
      }
    };
    set_way(p.segments_.front(),
            candidates[i][chain.candidates_[i]].from_candidate_.way_);
    set_way(p.segments_.back(),
            candidates[i + 1U][chain.candidates_[i + 1U]].to_candidate_.way_);
  }

  auto quality = dereference_quality{};
  for (auto const [i, candidate_idx] : utl::enumerate(chain.candidates_)) {
    quality.lrp_scores_.push_back(candidates[i][candidate_idx].score_);
  }
  for (auto const [i, p] : utl::enumerate(chain.paths_)) {
    quality.dnp_scores_.push_back(
        dnp_score(p, points[i].path_->dnp_meters_, config));
  }
  quality.score_ = (std::accumulate(begin(quality.lrp_scores_),
                                    end(quality.lrp_scores_), 0.0) +
                    std::accumulate(begin(quality.dnp_scores_),
                                    end(quality.dnp_scores_), 0.0)) /
                   static_cast<double>(quality.lrp_scores_.size() +
                                       quality.dnp_scores_.size());

  auto route = make_result(std::move(chain.paths_), ref.offsets_);
  if (!route.has_value()) {
    return failed(dereference_status::kOffsetsTooLong, 0U);
  }
  return {.route_ = std::move(*route), .quality_ = std::move(quality)};
}

}  // namespace

dereferenced_line dereference_line(ways const& w,
                                   lookup const& l,
                                   search_profile const profile,
                                   profile_parameters const& params,
                                   line_location_reference const& ref,
                                   dereference_config const& config,
                                   bitvec<node_idx_t> const* blocked,
                                   elevation_storage const* elevations) {
  auto const start_time = std::chrono::steady_clock::now();
  auto result = with_profile(profile, [&]<Profile P>(P&&) {
    auto const& profile_params = std::get<typename P::parameters>(params);
    return dereference_line_impl<P>(w, l, profile, params, profile_params, ref,
                                    config, blocked, elevations);
  });
  result.route_.total_duration_ =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - start_time);
  return result;
}

dereferenced_point dereference_point(ways const& w,
                                     lookup const& l,
                                     search_profile const profile,
                                     profile_parameters const& params,
                                     point_location_reference const& ref,
                                     dereference_config const& config,
                                     bitvec<node_idx_t> const* blocked,
                                     elevation_storage const* elevations) {
  return std::visit(
      [&](auto const& point) -> dereferenced_point {
        using T = std::decay_t<decltype(point)>;
        if constexpr (std::is_same_v<T, geo_coordinate_reference>) {
          return {.pos_ = point.pos_};
        } else if constexpr (std::is_same_v<T, point_along_line_reference>) {
          auto line =
              dereference_line(w, l, profile, params, as_line_reference(point),
                               config, blocked, elevations);
          if (!line.quality_.ok()) {
            return {.quality_ = std::move(line.quality_)};
          }
          return {.pos_ = path_start(line.route_.path_),
                  .side_of_road_ = point.side_of_road_,
                  .orientation_ = point.orientation_,
                  .quality_ = std::move(line.quality_)};
        } else {
          auto access = dereference_point(
              w, l, profile, params, point_location_reference{point.access_},
              config, blocked, elevations);
          return {.pos_ = point.poi_,
                  .access_pos_ = access.quality_.ok()
                                     ? std::optional{access.pos_}
                                     : std::nullopt,
                  .side_of_road_ = point.access_.side_of_road_,
                  .orientation_ = point.access_.orientation_,
                  .quality_ = std::move(access.quality_)};
        }
      },
      ref);
}

dereferenced_location dereference(ways const& w,
                                  lookup const& l,
                                  search_profile const profile,
                                  profile_parameters const& params,
                                  location_reference const& ref,
                                  dereference_config const& config,
                                  bitvec<node_idx_t> const* blocked,
                                  elevation_storage const* elevations) {
  if (auto const* line = std::get_if<line_location_reference>(&ref); line) {
    return dereference_line(w, l, profile, params, *line, config, blocked,
                            elevations);
  }
  if (auto const* point = std::get_if<point_location_reference>(&ref); point) {
    return dereference_point(w, l, profile, params, *point, config, blocked,
                             elevations);
  }
  return dereference_area(w, l, profile, params,
                          std::get<area_location_reference>(ref), config,
                          blocked, elevations);
}

}  // namespace osr::openlr

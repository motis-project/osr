#pragma once

#include <optional>
#include <ostream>
#include <span>

#include "cista/containers/rtree.h"
#include "cista/reflection/printable.h"

#include "geo/box.h"
#include "geo/latlng.h"
#include "geo/polyline.h"

#include "utl/cflow.h"
#include "utl/helpers/algorithm.h"
#include "utl/pairwise.h"
#include "utl/to_vec.h"
#include "utl/verify.h"

#include "osr/location.h"
#include "osr/routing/blocked.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profile.h"
#include "osr/routing/profiles/common.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

template <typename T, typename Collection, typename Fn>
void till_the_end(T const& start,
                  Collection const& c,
                  direction const dir,
                  Fn&& fn) {
  if (dir == direction::kForward) {
    for (auto i = start; i != c.size(); ++i) {
      if (fn(c[i]) == utl::cflow::kBreak) {
        break;
      }
    }
  } else {
    for (auto j = 0U; j <= start; ++j) {
      auto i = start - j;
      if (fn(c[i]) == utl::cflow::kBreak) {
        break;
      }
    }
  }
}

struct raw_node_candidate {
  bool valid() const { return node_ != node_idx_t::invalid(); }

  node_idx_t node_{node_idx_t::invalid()};
  float dist_to_node_{0.0};
};

struct raw_way_candidate {
  friend bool operator<(raw_way_candidate const& a,
                        raw_way_candidate const& b) {
    return a.dist_to_way_ < b.dist_to_way_;
  }

  float dist_to_way_;
  way_idx_t way_{way_idx_t::invalid()};
  raw_node_candidate left_{}, right_{};
};

using match_idx_t = cista::strong<std::uint32_t, struct match_idx_>;

// One matched way node, expanded from its stored form.
struct candidate_node {
  bool valid() const { return node_ != node_idx_t::invalid(); }

  node_idx_t node_{node_idx_t::invalid()};
  double dist_to_node_{0.0};
  cost_t cost_{0U};
  direction way_dir_{direction::kForward};
  level_t lvl_{kNoLevel};
};

// All matches of one request, in flat trivially copyable arrays bucketed per
// match. Geometry is deliberately absent - only path reconstruction needs it,
// and it recomputes it via `lookup::get_node_candidate_path()`.
struct match_result {
  // Index into the flat candidate arrays. Internal: callers address whole
  // matches via `match_idx_t`, never individual candidates.
  using way_candidate_idx_t =
      cista::strong<std::uint32_t, struct way_candidate_idx_>;

  struct node {
    bool valid() const { return node_ != node_idx_t::invalid(); }

    node_idx_t node_{node_idx_t::invalid()};
    float dist_to_node_{0.0F};
    cost_t cost_{0U};
  };

  struct nodes {
    node left_{}, right_{};
  };

  // View of a single match (= all way candidates of one query location).
  struct view {
    bool empty() const { return way_.empty(); }
    std::size_t size() const { return way_.size(); }

    candidate_node left(std::size_t const j) const {
      auto const& n = nodes_[j].left_;
      return {n.node_, n.dist_to_node_, n.cost_, direction::kBackward, lvl_};
    }
    candidate_node right(std::size_t const j) const {
      auto const& n = nodes_[j].right_;
      return {n.node_, n.dist_to_node_, n.cost_, direction::kForward, lvl_};
    }

    std::span<float const> dist_to_way_{};
    std::span<way_idx_t const> way_{};
    std::span<nodes const> nodes_{};
    std::span<endpoint_state_t const> state_{};
    level_t lvl_{kNoLevel};

    // Distance the matching penalty is measured from.
    float penalty_ref_{0.0F};
  };

  match_result() { begin_.emplace_back(way_candidate_idx_t{0U}); }

  void clear() {
    begin_.clear();
    begin_.emplace_back(way_candidate_idx_t{0U});
    lvl_.clear();
    penalty_ref_.clear();
    dist_to_way_.clear();
    way_.clear();
    nodes_.clear();
    state_.clear();
  }

  std::size_t size() const { return lvl_.size(); }
  bool empty() const { return lvl_.empty(); }

  // Appending a match: start() -> add()* -> finish().
  void start(level_t const lvl) {
    lvl_.emplace_back(lvl);
    penalty_ref_.emplace_back(-1.0F);
  }

  void add(float const dist_to_way,
           way_idx_t const w,
           nodes const& n,
           endpoint_state_t const state) {
    dist_to_way_.emplace_back(dist_to_way);
    way_.emplace_back(w);
    nodes_.emplace_back(n);
    state_.emplace_back(state);
  }

  void restart() {
    auto const n = to_idx(begin_.back());
    dist_to_way_.resize(n);
    way_.resize(n);
    nodes_.resize(n);
    state_.resize(n);
  }

  void finish() {
    auto const from = begin_.back();
    auto& ref = penalty_ref_.back();
    if (ref < 0.0F) {
      ref = to_idx(from) == way_.size() ? 0.0F : dist_to_way_[from];
    }
    begin_.emplace_back(way_candidate_idx_t{(way_.size())});
  }

  // Appends a copy of one bucket of `src`. Used to gather a scattered subset
  // of precomputed matches into the contiguous form `route()` consumes.
  void append(match_result const& src, match_idx_t const i) {
    append(src[i], [](way_idx_t) { return true; });
  }

  // Appends the candidates of `v` on ways `keep` accepts.
  template <typename Fn>
  void append(view const& v, Fn&& keep) {
    start(v.lvl_);
    for (auto j = std::size_t{0U}; j != v.size(); ++j) {
      if (keep(v.way_[j])) {
        add(v.dist_to_way_[j], v.way_[j], v.nodes_[j], v.state_[j]);
      }
    }
    penalty_ref_.back() = v.penalty_ref_;
    finish();
  }

  view operator[](match_idx_t const i) const {
    utl::verify(to_idx(i) + 1U < begin_.size(),
                "match_result: match {} out of range (size={})", to_idx(i),
                size());

    auto const from = to_idx(begin_[i]);
    auto const to = to_idx(begin_[match_idx_t{to_idx(i) + 1U}]);
    auto const n = static_cast<std::size_t>(to - from);
    auto const at = [&](auto const& v) {
      using value_t = std::decay_t<decltype(v[way_candidate_idx_t{0U}])>;
      return n == 0U ? std::span<value_t const>{}
                     : std::span{&v[way_candidate_idx_t{from}], n};
    };
    return view{.dist_to_way_ = at(dist_to_way_),
                .way_ = at(way_),
                .nodes_ = at(nodes_),
                .state_ = at(state_),
                .lvl_ = lvl_[i],
                .penalty_ref_ = penalty_ref_[i]};
  }

  vec_map<match_idx_t, way_candidate_idx_t> begin_{};  // size() + 1 entries
  vec_map<match_idx_t, level_t> lvl_{};
  vec_map<match_idx_t, float> penalty_ref_{};
  vec_map<way_candidate_idx_t, float> dist_to_way_{};
  vec_map<way_candidate_idx_t, way_idx_t> way_{};
  vec_map<way_candidate_idx_t, nodes> nodes_{};
  vec_map<way_candidate_idx_t, endpoint_state_t> state_{};
};

// One match, borrowed from the `match_result` that owns it.
using match_view_t = match_result::view;

struct road_access {
  node_idx_t island_{node_idx_t::invalid()};
  bool is_certain_{true};
};

struct lookup {
  lookup(ways const&, std::filesystem::path, cista::mmap::protection);

  void build_rtree();

  cista::mmap mm(char const* file) {
    return cista::mmap{(p_ / file).generic_string().c_str(), mode_};
  }

  std::vector<raw_way_candidate> get_raw_match(location const&,
                                               double max_match_distance) const;

  // True if `wc` yields at least one routable node for `P`.
  template <Profile P>
  bool is_raw_usable(P::parameters const& params,
                     raw_way_candidate const& wc,
                     location const& query) const {
    auto n = match_result::nodes{
        .left_ = {.node_ = wc.left_.node_,
                  .dist_to_node_ = wc.left_.dist_to_node_},
        .right_ = {.node_ = wc.right_.node_,
                   .dist_to_node_ = wc.right_.dist_to_node_}};
    auto const state =
        endpoint_state_of<P>(params, route_end_of(direction::kForward),
                             [&]() { return project(wc.way_, query.pos_); });
    apply_node_cost<P>(params, wc.way_, n.left_, direction::kBackward, query,
                       state, false, direction::kForward, {}, std::nullopt);
    apply_node_cost<P>(params, wc.way_, n.right_, direction::kForward, query,
                       state, false, direction::kForward, {}, std::nullopt);
    return n.left_.valid() || n.right_.valid();
  }

  // Turns precomputed (geometric) candidates into profile aware ones and
  // appends them to `out` as one match. Falls back to a fresh geometric match
  // if none of the precomputed candidates is usable.
  template <Profile P>
  void complete_match(P::parameters const& params,
                      location const& query,
                      bool const reverse,
                      direction const search_dir,
                      double max_match_distance,
                      blocked_view const blocked,
                      std::optional<routing_time_t> const start_time,
                      std::span<raw_way_candidate const> raw_way_candidates,
                      match_result& out) const {
    out.start(query.lvl_);
    auto doublings = 0U;
    auto const added =
        append_raw<P>(params, query, reverse, search_dir, max_match_distance,
                      blocked, start_time, raw_way_candidates, doublings, out);
    // Cold path: no precomputed candidate was usable, so run the full match.
    if (!added && doublings < 4U) {
      auto dist = max_match_distance;
      out.restart();
      auto found = get_way_candidates<P>(params, query, reverse, search_dir,
                                         dist, blocked, out, start_time);
      auto i = 0U;
      while (!found && i++ < 4U) {
        dist *= 2U;
        out.restart();
        found = get_way_candidates<P>(params, query, reverse, search_dir, dist,
                                      blocked, out, start_time);
      }
    }
    finish_match<P>(params, out, query, reverse, search_dir, blocked);
  }

  // Converts raw (geometric, profile independent) candidates into profile
  // aware ones, appending them to the match currently being built. Returns
  // whether any candidate was usable.
  template <Profile P>
  bool append_raw(P::parameters const& params,
                  location const& query,
                  bool const reverse,
                  direction const search_dir,
                  double const max_match_distance,
                  blocked_view const blocked,
                  std::optional<routing_time_t> const start_time,
                  std::span<raw_way_candidate const> raw_way_candidates,
                  unsigned& doublings,
                  match_result& out) const {
    auto dist = max_match_distance;
    auto added = false;
    auto const end = route_end_of(reverse, search_dir);
    for (auto const& raw_wc : raw_way_candidates) {
      while (raw_wc.dist_to_way_ >= dist && !added && doublings++ < 4U) {
        dist *= 2U;
      }
      if (raw_wc.dist_to_way_ >= dist) {
        break;
      }
      auto n = match_result::nodes{
          .left_ = {.node_ = raw_wc.left_.node_,
                    .dist_to_node_ = raw_wc.left_.dist_to_node_},
          .right_ = {.node_ = raw_wc.right_.node_,
                     .dist_to_node_ = raw_wc.right_.dist_to_node_}};
      auto const state = endpoint_state_of<P>(
          params, end, [&]() { return project(raw_wc.way_, query.pos_); });
      apply_node_cost<P>(params, raw_wc.way_, n.left_, direction::kBackward,
                         query, state, reverse, search_dir, blocked,
                         start_time);
      apply_node_cost<P>(params, raw_wc.way_, n.right_, direction::kForward,
                         query, state, reverse, search_dir, blocked,
                         start_time);
      if (n.left_.valid() || n.right_.valid()) {
        out.add(raw_wc.dist_to_way_, raw_wc.way_, n, state);
        added = added || is_certain<P>(params, raw_wc.way_, n, query, state,
                                       reverse, search_dir, blocked);
      }
    }
    return added;
  }

  // Applies profile feasibility and cost to a matched way node.
  template <Profile P>
  void apply_node_cost(P::parameters const& params,
                       way_idx_t const way,
                       match_result::node& nc,
                       direction const way_dir,
                       location const& query,
                       endpoint_state_t const state,
                       bool const reverse,
                       direction const search_dir,
                       blocked_view const blocked,
                       std::optional<routing_time_t> const start_time) const {
    if (!nc.valid()) {
      return;
    }
    auto const cost =
        get_candidate_cost<P>(params, way, nc.node_, nc.dist_to_node_, way_dir,
                              query, state, reverse, search_dir, start_time);
    if (!cost.has_value() || blocked.test(nc.node_) ||
        get_connector_state<P>(params, way, nc.node_, nc.dist_to_node_, way_dir,
                               query, state, reverse, search_dir,
                               blocked) == road_state::kBlocked) {
      nc.node_ = node_idx_t::invalid();
      return;
    }
    nc.cost_ = *cost;
  }

  // Recomputes the geometry between the query position and the candidate
  // node. Matches do not cache it: only path reconstruction needs it, and only
  // for the one candidate it actually uses.
  std::vector<geo::latlng> get_node_candidate_path(
      way_idx_t const way,
      node_idx_t const node,
      direction const way_dir,
      bool const reverse,
      location const& query) const {
    auto const approx_distance_lng_degrees =
        geo::approx_distance_lng_degrees(query.pos_);
    auto const [squared_dist, best, segment_idx] =
        geo::approx_squared_distance_to_polyline<
            std::tuple<double, geo::latlng, size_t>>(
            query.pos_, ways_.way_polylines_[way], approx_distance_lng_degrees);
    auto const polyline = ways_.way_polylines_[way];
    auto const osm_nodes = ways_.way_osm_nodes_[way];
    auto path = std::vector<geo::latlng>{best};
    till_the_end(segment_idx + (way_dir == direction::kForward ? 1U : 0U),
                 utl::zip(polyline, osm_nodes), way_dir, [&](auto&& x) {
                   auto const& [pos, osm_node_idx] = x;
                   path.push_back(pos);
                   if (ways_.node_to_osm_[node] == osm_node_idx) {
                     return utl::cflow::kBreak;
                   }
                   return utl::cflow::kContinue;
                 });

    if (reverse) {
      std::reverse(begin(path), end(path));
    }
    return path;
  }

  void match(profile_parameters const& params,
             location const& query,
             bool reverse,
             direction search_dir,
             double max_match_distance,
             blocked_view const blocked,
             search_profile,
             std::span<raw_way_candidate const> raw_way_candidates,
             match_result& out) const;

  // Matches `query` against the street network and appends the result to
  // `out` as one match. If nothing is found, the search is retried at twice
  // the distance, up to four times.
  template <Profile P>
  void match(
      P::parameters const& params,
      location const& query,
      bool const reverse,
      direction const search_dir,
      double max_match_distance,
      blocked_view const blocked,
      match_result& out,
      std::optional<routing_time_t> const start_time = std::nullopt) const {
    out.start(query.lvl_);
    auto found =
        get_way_candidates<P>(params, query, reverse, search_dir,
                              max_match_distance, blocked, out, start_time);
    auto i = 0U;
    while (!found && i++ < 4U) {
      max_match_distance *= 2U;
      out.restart();
      found =
          get_way_candidates<P>(params, query, reverse, search_dir,
                                max_match_distance, blocked, out, start_time);
    }
    finish_match<P>(params, out, query, reverse, search_dir, blocked);
  }

  template <Profile P>
  void finish_match(P::parameters const& params,
                    match_result& out,
                    location const& query,
                    bool const reverse,
                    direction const search_dir,
                    blocked_view const blocked) const {
    auto const end = route_end_of(reverse, search_dir);
    auto const states =
        std::span{out.state_}.subspan(to_idx(out.begin_.back()));
    filter_by_component(
        out, query,
        utl::to_vec(states,
                    [&](endpoint_state_t const state) {
                      return P::endpoint_component_classes(end, state);
                    }),
        get_road_access<P>(params, out, query, reverse, search_dir, blocked));
    set_penalty_reference(out, query.lvl_);
    out.finish();
  }

  // Keeps only the closest candidate (and near-ties) per connected component
  // of each class. `classes` holds the classes of each candidate of the last
  // match.
  void filter_by_component(match_result&,
                           location const& query,
                           std::span<component_classes const> classes,
                           std::span<road_access const> access) const;

  // Without a query level, measures the matching penalty from the closest
  // candidate on the ground: the filter also keeps candidates on other levels
  // (e.g. in an underground station below the query), which would otherwise
  // make every candidate on the street look far away.
  void set_penalty_reference(match_result&, level_t query_lvl) const;

  template <typename Fn>
  void find(geo::box const& b, Fn&& fn) const {
    auto const min = b.min_.lnglat_float();
    auto const max = b.max_.lnglat_float();
    rtree_.search(min, max, [&](auto, auto, way_idx_t const w) {
      fn(w);
      return true;
    });
  }

  hash_set<node_idx_t> find_elevators(geo::box const& b) const;

  void insert(way_idx_t);

  // Appends the geometric+profile matches for `query` to `out` (between start()
  // and finish()) and returns whether any was found.
  template <Profile P>
  bool get_way_candidates(
      P::parameters const& params,
      location const& query,
      bool const reverse,
      direction const search_dir,
      double const max_match_distance,
      blocked_view const blocked,
      match_result& out,
      std::optional<routing_time_t> const start_time = std::nullopt) const {
    struct tmp_candidate {
      double dist_to_way_;
      way_idx_t way_;
      candidate_node left_, right_;
      endpoint_state_t state_;
    };
    auto way_candidates = std::vector<tmp_candidate>{};
    auto const approx_distance_lng_degrees =
        geo::approx_distance_lng_degrees(query.pos_);
    auto const squared_max_dist = std::pow(max_match_distance, 2);
    auto const end = route_end_of(reverse, search_dir);
    find(geo::box{query.pos_, max_match_distance}, [&](way_idx_t const way) {
      auto const [squared_dist, best, segment_idx] =
          geo::approx_squared_distance_to_polyline<
              std::tuple<double, geo::latlng, size_t>>(
              query.pos_, ways_.way_polylines_[way],
              approx_distance_lng_degrees);
      if (squared_dist < squared_max_dist) {
        auto const dist_to_way = std::sqrt(squared_dist);
        auto const state =
            endpoint_state_of<P>(params, end, [&]() { return best; });
        auto const left = find_next_node<P>(
            params, way, dist_to_way, query, direction::kBackward, query.lvl_,
            reverse, search_dir, blocked, state, approx_distance_lng_degrees,
            best, segment_idx, start_time);
        auto const right = find_next_node<P>(
            params, way, dist_to_way, query, direction::kForward, query.lvl_,
            reverse, search_dir, blocked, state, approx_distance_lng_degrees,
            best, segment_idx, start_time);
        if (left.valid() || right.valid()) {
          way_candidates.emplace_back(
              tmp_candidate{dist_to_way, way, left, right, state});
        }
      }
    });
    utl::sort(way_candidates,
              [](tmp_candidate const& a, tmp_candidate const& b) {
                return a.dist_to_way_ < b.dist_to_way_;
              });
    auto found = false;
    for (auto const& wc : way_candidates) {
      auto const n = match_result::nodes{
          .left_ = {.node_ = wc.left_.node_,
                    .dist_to_node_ = static_cast<float>(wc.left_.dist_to_node_),
                    .cost_ = wc.left_.cost_},
          .right_ = {
              .node_ = wc.right_.node_,
              .dist_to_node_ = static_cast<float>(wc.right_.dist_to_node_),
              .cost_ = wc.right_.cost_}};
      out.add(static_cast<float>(wc.dist_to_way_), wc.way_, n, wc.state_);
      found = found || is_certain<P>(params, wc.way_, n, query, wc.state_,
                                     reverse, search_dir, blocked);
    }
    return found;
  }

  template <Profile P>
  std::optional<cost_t> get_candidate_cost(
      P::parameters const& params,
      way_idx_t const way,
      node_idx_t const node_idx,
      double const distance,
      direction const way_dir,
      location const& query,
      endpoint_state_t const state,
      bool const reverse,
      direction const search_dir,
      std::optional<routing_time_t> const start_time) const {
    auto const node_prop = ways_.r_->node_properties_[node_idx];
    auto const way_prop = ways_.r_->way_properties_[way];
    auto const edge_dir = reverse ? opposite(way_dir) : way_dir;
    auto best = std::optional<cost_t>{};
    P::resolve_endpoint(
        *ways_.r_, way, node_idx, query.lvl_, route_end_of(reverse, search_dir),
        endpoint_role::kRoot, state, [&](auto const resolved) {
          if (!P::endpoint_node_cost(params, resolved, node_prop).feasible()) {
            return;
          }
          auto const way_cost = P::endpoint_way_cost(
              params, *ways_.r_, ways_.timezones_, resolved, way, way_prop,
              flip(search_dir, edge_dir), static_cast<distance_t>(distance),
              start_time, duration_t{0}, search_dir);
          if (way_cost.feasible() &&
              (!best.has_value() || way_cost.cost_ < *best)) {
            best = way_cost.cost_;
          }
        });
    return best;
  }

  template <Profile P>
  road_state get_connector_state(P::parameters const& params,
                                 way_idx_t const way,
                                 node_idx_t const node_idx,
                                 double const distance,
                                 direction const way_dir,
                                 location const& query,
                                 endpoint_state_t const state,
                                 bool const reverse,
                                 direction const search_dir,
                                 blocked_view const blocked) const {
    if (!blocked.affects(way)) {
      return road_state::kOpen;
    }

    auto const end = route_end_of(reverse, search_dir);
    auto const travel_dir = flip(travel_dir_of(end), way_dir);
    auto const start_time = blocked.roads_->start_time_;
    auto uses_road = false;
    auto duration = duration_t{0U};
    P::resolve_endpoint(*ways_.r_, way, node_idx, query.lvl_, end,
                        endpoint_role::kRoot, state, [&](auto const resolved) {
                          if (!is_motor_vehicle(resolved.get_mode())) {
                            return;
                          }
                          uses_road = true;
                          duration =
                              P::endpoint_way_cost(
                                  params, *ways_.r_, ways_.timezones_, resolved,
                                  way, ways_.r_->way_properties_[way],
                                  travel_dir, static_cast<distance_t>(distance),
                                  start_time, duration_t{0U}, search_dir)
                                  .duration_;
                        });
    if (!uses_road) {
      return road_state::kOpen;
    }

    return blocked.roads_->template get_stretch_state<P>(
        params, way, get_connector(way, query.pos_, way_dir), travel_dir,
        reverse
            ? std::nullopt
            : get_entry_time(start_time, search_dir, duration_t{0U}, duration));
  }

  template <Profile P>
  bool is_certain(P::parameters const& params,
                  way_idx_t const way,
                  match_result::nodes const& n,
                  location const& query,
                  endpoint_state_t const state,
                  bool const reverse,
                  direction const search_dir,
                  blocked_view const blocked) const {
    auto const is_open = [&](match_result::node const& x,
                             direction const way_dir) {
      return x.valid() &&
             get_connector_state<P>(params, way, x.node_, x.dist_to_node_,
                                    way_dir, query, state, reverse, search_dir,
                                    blocked) == road_state::kOpen;
    };
    return !blocked.affects(way) || is_open(n.left_, direction::kBackward) ||
           is_open(n.right_, direction::kForward);
  }

  template <Profile P>
  std::vector<road_access> get_road_access(P::parameters const& params,
                                           match_result const& out,
                                           location const& query,
                                           bool const reverse,
                                           direction const search_dir,
                                           blocked_view const blocked) const {
    if (blocked.roads_ == nullptr) {
      return {};
    }
    auto access = std::vector<road_access>{};
    for (auto i = out.begin_.back(); i != out.way_.size(); ++i) {
      auto const& n = out.nodes_[i];
      access.push_back({.island_ = blocked.roads_->template get_island<P>(
                            params, *ways_.r_,
                            n.left_.valid() ? n.left_.node_ : n.right_.node_),
                        .is_certain_ = is_certain<P>(
                            params, out.way_[i], n, query, out.state_[i],
                            reverse, search_dir, blocked)});
    }
    return access;
  }

  template <Profile P>
  candidate_node find_next_node(
      P::parameters const& params,
      way_idx_t const way,
      double const dist_to_way,
      location const& query,
      direction const dir,
      level_t const lvl,
      bool const reverse,
      direction const search_dir,
      blocked_view const blocked,
      endpoint_state_t const state,
      double approx_distance_lng_degrees,
      geo::latlng const best,
      size_t segment_idx,
      std::optional<routing_time_t> const start_time = std::nullopt,
      std::vector<geo::latlng>* path = nullptr) const {
    auto const edge_dir = reverse ? opposite(dir) : dir;
    if (!P::endpoint_way_feasible(
            params,
            endpoint_way_query{.w_ = *ways_.r_,
                               .timezones_ = ways_.timezones_,
                               .way_ = way,
                               .props_ = ways_.r_->way_properties_[way],
                               .way_dir_ = flip(search_dir, edge_dir),
                               .search_dir_ = search_dir,
                               .end_ = route_end_of(reverse, search_dir),
                               .state_ = state,
                               .start_time_ = start_time})) {
      return candidate_node{};
    }

    auto c = candidate_node{
        .dist_to_node_ = dist_to_way, .cost_ = 0, .way_dir_ = dir, .lvl_ = lvl};
    if (path != nullptr) {
      *path = {best};
    }
    auto last_path_pos = best;
    auto const polyline = ways_.way_polylines_[way];
    auto const osm_nodes = ways_.way_osm_nodes_[way];

    till_the_end(
        segment_idx + (dir == direction::kForward ? 1U : 0U),
        utl::zip(polyline, osm_nodes), dir, [&](auto&& x) {
          auto const& [pos, osm_node_idx] = x;

          auto const segment_dist = std::sqrt(geo::approx_squared_distance(
              last_path_pos, pos, approx_distance_lng_degrees));
          c.dist_to_node_ += segment_dist;
          last_path_pos = pos;
          if (path != nullptr) {
            path->push_back(pos);
          }

          auto const way_node = ways_.find_node_idx(osm_node_idx);
          if (way_node.has_value()) {
            auto const cost = get_candidate_cost<P>(
                params, way, *way_node, c.dist_to_node_, dir, query, state,
                reverse, search_dir, start_time);
            if (cost.has_value() && !blocked.test(*way_node) &&
                get_connector_state<P>(params, way, *way_node, c.dist_to_node_,
                                       dir, query, state, reverse, search_dir,
                                       blocked) != road_state::kBlocked) {
              c.node_ = *way_node;
              c.cost_ = *cost;
            }
            return utl::cflow::kBreak;
          }

          return utl::cflow::kContinue;
        });

    if (path != nullptr && (reverse ^ (search_dir == direction::kBackward))) {
      std::reverse(begin(*path), end(*path));
    }
    return c;
  }

  // Projection of pos onto way, between the routing nodes of candidate_.
  struct way_stretch {
    raw_way_candidate candidate_;
    geo::latlng projection_;
    std::size_t segment_idx_;
    double offset_;  // distance along the way from candidate_.left_
  };
  way_stretch get_way_stretch(way_idx_t, geo::latlng const& pos) const;

  polyline_range get_connector(way_idx_t,
                               geo::latlng const& pos,
                               direction) const;

  template <Profile P>
  bool is_connector_blocked(P::parameters const& params,
                            blocked_view const blocked,
                            way_idx_t const way,
                            typename P::node const node,
                            geo::latlng const& pos,
                            direction const connector_dir,
                            direction const travel_dir,
                            std::optional<routing_time_t> const t) const {
    return blocked.affects(way) && is_motor_vehicle(node.get_mode()) &&
           blocked.roads_->template get_stretch_state<P>(
               params, way, get_connector(way, pos, connector_dir), travel_dir,
               t) == road_state::kBlocked;
  }

  // Closest point to pos on way.
  geo::latlng project(way_idx_t, geo::latlng const& pos) const;

private:
  std::vector<raw_way_candidate> get_raw_way_candidates(
      location const& query, double const max_match_distance) const;

  raw_way_candidate get_raw_way_candidate(way_idx_t,
                                          double squared_dist,
                                          double approx_distance_lng_degrees,
                                          geo::latlng best,
                                          std::size_t segment_idx) const;

  raw_node_candidate find_raw_next_node(raw_way_candidate const&,
                                        direction const,
                                        double,
                                        geo::latlng const,
                                        size_t) const;

  std::filesystem::path p_;
  cista::mmap::protection mode_;
  cista::mm_rtree<way_idx_t> rtree_;
  ways const& ways_;
};

}  // namespace osr

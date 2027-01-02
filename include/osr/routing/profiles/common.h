#pragma once

#include <cassert>

#include <optional>
#include <utility>

#include "osr/routing/profile.h"
#include "osr/ways.h"

namespace osr {

struct additional_edge;
struct sharing_data;

template <typename FootProfile, typename Node, typename ToNode>
bool is_resolved_foot_state(ways::routing const& w,
                            Node const n,
                            ToNode&& to_node) {
  auto found = false;
  FootProfile::resolve_all(w, n.n_,
                           [&](typename FootProfile::node const foot_state) {
                             found = found || to_node(foot_state) == n;
                           });
  return found;
}

template <Profile P, typename Fn>
void for_each_additional_edge(typename P::parameters const&,
                              ways::routing const&,
                              timezone_cache_t const&,
                              typename P::node,
                              sharing_data const*,
                              std::optional<routing_time_t>,
                              duration_t,
                              direction,
                              Fn&&);

template <WayAwareProfile P,
          direction SearchDir,
          bool WithBlocked,
          bool WithRestrictions,
          bool IsBus,
          typename Fn>
void for_each_adjacent_node(typename P::parameters const&,
                            ways::routing const&,
                            timezone_cache_t const&,
                            typename P::node,
                            blocked_view,
                            cost_t,
                            std::optional<routing_time_t>,
                            duration_t,
                            direction,
                            Fn&&);

template <WayAwareProfile P, direction SearchDir = direction::kForward>
constexpr cost_t get_profile_turn_cost(typename P::parameters const& params,
                                       ways::routing const& w,
                                       typename P::node const n,
                                       way_pos_t const way_pos,
                                       direction const way_dir,
                                       bool const is_u_turn) {
  if (is_u_turn) {
    return 0U;
  }

  if constexpr (SearchDir == direction::kForward) {
    return P::turn_cost(
        params, w.get_turn_angle(n.n_, n.way_, n.dir_, way_pos, way_dir));
  } else {
    return P::turn_cost(
        params, w.get_turn_angle(n.n_, way_pos, way_dir, n.way_, n.dir_));
  }
}

// Cost of continuing from `n` onto `way_pos` in `way_dir`.
template <WayAwareProfile P>
constexpr cost_and_duration get_transition_cost(
    typename P::parameters const& params,
    ways::routing const& w,
    typename P::node const n,
    way_pos_t const way_pos,
    direction const way_dir,
    cost_t const uturn_penalty) {
  auto const is_u_turn = way_pos == n.way_ && way_dir == opposite(n.dir_);
  auto const turn_cost =
      get_profile_turn_cost<P>(params, w, n, way_pos, way_dir, is_u_turn);
  if (turn_cost == kInfeasible) {
    return infeasible_cost_and_duration();
  }
  return {.cost_ = clamp_cost(static_cast<std::uint64_t>(turn_cost) +
                              (is_u_turn ? uturn_penalty : 0U)),
          .duration_ = duration_t{0U}};
}

// A root has no incoming edge, so it has to sit on the endpoint way itself.
// A goal can be reached on any way and pays the joining turn separately.
template <WayAwareProfile P, typename Fn>
void resolve_way_aware_endpoint(ways::routing const& w,
                                way_idx_t const way,
                                node_idx_t const n,
                                endpoint_role const role,
                                Fn&& f) {
  if (role == endpoint_role::kGoal) {
    P::resolve_all(w, n, std::forward<Fn>(f));
    return;
  }
  P::resolve_all(w, n, [&](typename P::node const candidate) {
    if (w.node_ways_[n][candidate.way_] == way) {
      f(candidate);
    }
  });
}

// Cost of continuing from `n` onto the endpoint way. A way can pass through a
// node more than once (loops) and each occurrence is a separate routing state:
// the search would settle the cheapest one, so this has to do the same to stay
// cost-equivalent in both search directions.
template <WayAwareProfile P, typename IsAllowed>
constexpr cost_and_duration get_endpoint_transition_cost(
    typename P::parameters const& params,
    ways::routing const& w,
    typename P::node const n,
    way_idx_t const way,
    direction const way_dir,
    cost_t const uturn_penalty,
    IsAllowed&& is_allowed) {
  auto best = infeasible_cost_and_duration();
  auto const ways = w.node_ways_[n.n_];
  for (auto way_pos = way_pos_t{0U}; way_pos != ways.size(); ++way_pos) {
    if (ways[way_pos] != way || !is_allowed(way_pos)) {
      continue;
    }
    auto const c =
        get_transition_cost<P>(params, w, n, way_pos, way_dir, uturn_penalty);
    if (c.cost_ < best.cost_) {
      best = c;
    }
  }
  return best;
}

template <WayAwareProfile P>
constexpr cost_and_duration get_endpoint_transition_cost(
    typename P::parameters const& params,
    ways::routing const& w,
    typename P::node const n,
    way_idx_t const way,
    direction const way_dir,
    cost_t const uturn_penalty) {
  return get_endpoint_transition_cost<P>(params, w, n, way, way_dir,
                                         uturn_penalty,
                                         [](way_pos_t) { return true; });
}

template <WayAwareProfile P, direction SearchDir, bool IsBus>
bool is_profile_turn_restricted(typename P::parameters const& params,
                                ways::routing const& w,
                                timezone_cache_t const& timezones,
                                node_idx_t const n,
                                std::uint8_t const from,
                                std::uint8_t const to,
                                std::optional<routing_time_t> const start_time,
                                duration_t const current_duration,
                                direction const search_dir) {
  if constexpr (requires {
                  P::template is_restricted<SearchDir>(
                      params, w, timezones, n, from, to, start_time,
                      current_duration, search_dir);
                }) {
    return P::template is_restricted<SearchDir>(params, w, timezones, n, from,
                                                to, start_time,
                                                current_duration, search_dir);
  } else {
    return w.template is_restricted<SearchDir, IsBus>(n, from, to);
  }
}

template <Profile P, typename Fn>
void for_each_additional_edge(typename P::parameters const& params,
                              ways::routing const& w,
                              timezone_cache_t const& timezones,
                              typename P::node const n,
                              sharing_data const* additional,
                              Fn&& fn) {
  for_each_additional_edge<P>(params, w, timezones, n, additional, std::nullopt,
                              duration_t{0}, direction::kForward,
                              std::forward<Fn>(fn));
}

template <Profile P, typename Fn>
void for_each_additional_edge(typename P::parameters const& params,
                              ways::routing const& w,
                              timezone_cache_t const& timezones,
                              typename P::node const n,
                              sharing_data const* additional,
                              std::optional<routing_time_t> const start_time,
                              duration_t const current_duration,
                              direction const search_dir,
                              Fn&& fn) {
  assert(additional != nullptr);
  if (auto const it = additional->additional_edges_.find(n.n_);
      it != end(additional->additional_edges_)) {
    for (auto const& ae : it->second) {
      auto const edge_dir =
          ae.reverse_ ? direction::kBackward : direction::kForward;
      assert(ae.underlying_way_ != way_idx_t::invalid());
      auto const way_props = w.way_properties_[ae.underlying_way_];

      auto const edge_cost = P::way_cost(
          params, w, timezones, ae.underlying_way_, way_props, edge_dir,
          ae.distance_, start_time, current_duration, search_dir);
      if (edge_cost.cost_ == kInfeasible) {
        continue;
      }

      auto const cost_node = search_dir == direction::kForward ? ae.to_ : n.n_;
      if (!additional->is_additional_node(cost_node)) {
        auto const cost_node_prop = w.node_properties_[cost_node];
        if (P::node_cost(params, cost_node_prop).cost_ == kInfeasible) {
          continue;
        }
      }

      fn(ae, edge_cost, edge_dir);
    }
  }
}

template <WayAwareProfile P, direction SearchDir>
std::tuple<typename P::node, cost_t, duration_t> get_adjacent_additional_node(
    typename P::parameters const& params,
    ways::routing const& w,
    typename P::node const n,
    sharing_data const* additional,
    additional_edge const& ae,
    direction const edge_dir,
    cost_and_duration const edge_cost,
    cost_t const uturn_penalty) {
  auto const prev_way = n.get_way(w, additional);

  auto const is_u_turn = prev_way == ae.underlying_way_ && n.dir_ != edge_dir;
  auto const turn_cost =
      additional->is_additional_node(n.n_)
          ? cost_t{0U}
          : get_profile_turn_cost<P, SearchDir>(
                params, w, n,
                additional->get_way_pos(w, n.n_, ae.underlying_way_), edge_dir,
                is_u_turn);
  if (turn_cost == kInfeasible) {
    return {P::node::invalid(), kInfeasible, duration_t{0}};
  }

  auto const target = typename P::node{
      ae.to_, additional->get_way_pos(w, ae.to_, ae.underlying_way_), edge_dir};
  auto total = clamp_add(edge_cost, turn_cost, duration_t{0});

  if (is_u_turn) {
    total = clamp_add(total, uturn_penalty, duration_t{0});
  }

  auto const cost_node = SearchDir == direction::kForward ? ae.to_ : n.n_;
  if (!additional->is_additional_node(cost_node)) {
    total =
        clamp_add(total, P::node_cost(params, w.node_properties_[cost_node]));
  }

  return {target, total.cost_, total.duration_};
}

template <WayAwareProfile P,
          direction SearchDir,
          bool WithBlocked,
          bool WithRestrictions,
          bool IsBus = false,
          typename Fn>
void for_each_adjacent_node(typename P::parameters const& params,
                            ways::routing const& w,
                            timezone_cache_t const& timezones,
                            typename P::node const n,
                            blocked_view const blocked,
                            cost_t const uturn_penalty,
                            Fn&& fn) {
  for_each_adjacent_node<P, SearchDir, WithBlocked, WithRestrictions, IsBus>(
      params, w, timezones, n, blocked, uturn_penalty, std::nullopt,
      duration_t{0}, SearchDir, std::forward<Fn>(fn));
}

template <WayAwareProfile P,
          direction SearchDir,
          bool WithBlocked,
          bool WithRestrictions,
          bool IsBus = false,
          typename Fn>
void for_each_adjacent_node(typename P::parameters const& params,
                            ways::routing const& w,
                            timezone_cache_t const& timezones,
                            typename P::node const n,
                            blocked_view const blocked,
                            cost_t const uturn_penalty,
                            std::optional<routing_time_t> const start_time,
                            duration_t const current_duration,
                            direction const search_dir,
                            Fn&& fn) {
  auto way_pos = way_pos_t{0U};
  for (auto const [way, i] :
       utl::zip_unchecked(w.node_ways_[n.n_], w.get_node_in_way_idx(n.n_))) {
    auto const expand = [&](direction const way_dir, std::uint16_t const from,
                            std::uint16_t const to) {
      // NOLINTNEXTLINE(clang-analyzer-core.CallAndMessage)
      auto const target_node = w.way_nodes_[way][to];
      auto const cost_node =
          SearchDir == direction::kForward ? target_node : n.n_;
      if constexpr (WithBlocked) {
        if (blocked.test(cost_node)) {
          return;
        }
      }

      auto const cost_node_prop = w.node_properties_[cost_node];
      auto const nc = P::node_cost(params, cost_node_prop);
      if (nc.cost_ == kInfeasible) {
        return;
      }

      auto const target_way_prop = w.way_properties_[way];
      if (P::way_cost(params, w, timezones, way, target_way_prop, way_dir, 0U,
                      start_time, current_duration, search_dir)
              .cost_ == kInfeasible) {
        return;
      }

      if constexpr (WithRestrictions) {
        if (is_profile_turn_restricted<P, SearchDir, IsBus>(
                params, w, timezones, n.n_, n.way_, way_pos, start_time,
                current_duration, search_dir)) {
          return;
        }
      }

      auto const is_u_turn = way_pos == n.way_ && way_dir == opposite(n.dir_);
      auto const turn_cost = get_profile_turn_cost<P, SearchDir>(
          params, w, n, way_pos, way_dir, is_u_turn);
      if (turn_cost == kInfeasible) {
        return;
      }

      auto const dist = w.get_way_node_distance(way, std::min(from, to));
      auto const target = typename P::node{
          target_node, w.get_way_pos(target_node, way, to), way_dir};
      auto const wc =
          P::way_cost(params, w, timezones, way, target_way_prop, way_dir, dist,
                      start_time, current_duration, search_dir);
      if (wc.cost_ == kInfeasible) {
        return;
      }

      auto total = clamp_add(clamp_add(wc, nc), turn_cost, duration_t{0});
      if (is_u_turn) {
        total = clamp_add(total, uturn_penalty, duration_t{0});
      }

      if constexpr (WithBlocked && !IsBus &&
                    is_motor_vehicle(P::node::get_mode())) {
        if (blocked.affects(way) &&
            blocked.roads_->template get_edge_state<P>(
                params, way, way_edge_idx_t{std::min(from, to)}, way_dir,
                get_entry_time(start_time, search_dir, current_duration,
                               total.duration_)) == road_state::kBlocked) {
          return;
        }
      }

      fn(target, total.cost_, total.duration_, dist, way, from, to,
         elevation_storage::elevation{}, false);
    };

    if (i != 0U) {
      expand(flip<SearchDir>(direction::kBackward), i, i - 1);
    }
    if (i != w.way_nodes_[way].size() - 1U) {
      expand(flip<SearchDir>(direction::kForward), i, i + 1);
    }

    ++way_pos;
  }
}

}  // namespace osr

#pragma once

#include <algorithm>
#include <optional>
#include <ranges>

#include "osr/elevation_storage.h"
#include "osr/routing/profile.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

// Access rules and durations of BaseProfile, cost = length in meters. A
// shortest path by length never turns back on a way, so U-turns are not
// allowed.
template <Profile BaseProfile>
struct distance_profile : public BaseProfile {
  using base_t = BaseProfile;
  using node = typename base_t::node;

  static constexpr auto const kName = "distance";
  static constexpr auto const kNoUTurns =
      WayAwareProfile<base_t> && requires(node const n) {
        n.way_;
        n.dir_;
      };

  struct parameters : public base_t::parameters {
    using profile_t = distance_profile;
  };

  static cost_and_duration way_cost(
      parameters const& params,
      ways::routing const& w,
      timezone_cache_t const& timezones,
      way_idx_t const way,
      way_properties const& props,
      direction const dir,
      distance_t const dist,
      std::optional<routing_time_t> const start_time,
      duration_t const current_duration,
      direction const search_dir) {
    return with_distance_cost(
        dist, base_t::way_cost(params, w, timezones, way, props, dir, dist,
                               start_time, current_duration, search_dir));
  }

  static cost_and_duration endpoint_way_cost(
      parameters const& params,
      ways::routing const& w,
      timezone_cache_t const& timezones,
      node const n,
      way_idx_t const way,
      way_properties const& props,
      direction const way_dir,
      distance_t const dist,
      std::optional<routing_time_t> const start_time,
      duration_t const current_duration,
      direction const search_dir) {
    return with_distance_cost(
        dist, base_t::endpoint_way_cost(params, w, timezones, n, way, props,
                                        way_dir, dist, start_time,
                                        current_duration, search_dir));
  }

  static cost_and_duration node_cost(parameters const& params,
                                     node_properties const& props) {
    return without_cost(base_t::node_cost(params, props));
  }

  static cost_and_duration endpoint_node_cost(parameters const& params,
                                              node const n,
                                              node_properties const& props) {
    return without_cost(base_t::endpoint_node_cost(params, n, props));
  }

  static cost_and_duration endpoint_transition_cost(
      parameters const& params,
      ways::routing const& w,
      timezone_cache_t const& timezones,
      node const n,
      way_idx_t const way,
      direction const way_dir,
      direction const search_dir,
      std::optional<routing_time_t> const start_time,
      duration_t const current_duration) {
    auto const base = base_t::endpoint_transition_cost(
        params, w, timezones, n, way, way_dir, search_dir, start_time,
        current_duration);
    if constexpr (kNoUTurns) {
      auto const ways = w.node_ways_[n.get_node()];
      auto const without_u_turn = std::ranges::any_of(
          std::views::iota(way_pos_t{0U}, static_cast<way_pos_t>(ways.size())),
          [&](way_pos_t const way_pos) {
            return ways[way_pos] == way && !is_u_turn(n, way_pos, way_dir);
          });
      if (!without_u_turn) {
        return infeasible_cost_and_duration();
      }
    }
    return without_cost(base);
  }

  static constexpr cost_t turn_cost(parameters const&, quantized_angle_t) {
    return 0U;
  }

  static constexpr double lower_bound_heuristic(parameters const&,
                                                double const dist) {
    return dist;
  }

  static constexpr double upper_bound_heuristic(parameters const&,
                                                double const dist) {
    return dist;
  }

  template <direction SearchDir, bool WithBlocked, typename Fn>
  static void adjacent(parameters const& params,
                       ways::routing const& w,
                       timezone_cache_t const& timezones,
                       node const n,
                       duration_t const current_duration,
                       std::optional<routing_time_t> const start_time,
                       bitvec<node_idx_t> const* blocked,
                       sharing_data const* additional,
                       elevation_storage const* elevations,
                       Fn&& fn) {
    base_t::template adjacent<SearchDir, WithBlocked>(
        params, w, timezones, n, current_duration, start_time, blocked,
        additional, elevations,
        [&](node const target, std::uint32_t, duration_t const duration,
            distance_t const dist, way_idx_t const way,
            std::uint16_t const from, std::uint16_t const to,
            elevation_storage::elevation const elevation, bool const track) {
          if constexpr (kNoUTurns) {
            if (way != way_idx_t::invalid() &&
                is_u_turn(n, w.get_way_pos(n.get_node(), way, from),
                          target.dir_)) {
              return;
            }
          }
          fn(target, dist, duration, dist, way, from, to, elevation, track);
        });
  }

  static constexpr bool is_u_turn(node const n,
                                  way_pos_t const way_pos,
                                  direction const way_dir) {
    return way_pos == n.way_ && way_dir == opposite(n.dir_);
  }

  static cost_and_duration with_distance_cost(distance_t const dist,
                                              cost_and_duration const base) {
    return base.feasible()
               ? cost_and_duration{.cost_ = dist, .duration_ = base.duration_}
               : base;
  }

  static cost_and_duration without_cost(cost_and_duration const base) {
    return base.feasible()
               ? cost_and_duration{.cost_ = 0U, .duration_ = base.duration_}
               : base;
  }
};

}  // namespace osr

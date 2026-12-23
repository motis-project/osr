#pragma once

#include <cassert>
#include <array>
#include <functional>
#include <optional>
#include <string_view>
#include <type_traits>

#include "boost/json.hpp"

#include "geo/latlng.h"

#include "utl/helpers/algorithm.h"

#include "osr/elevation_storage.h"
#include "osr/routing/additional_edge.h"
#include "osr/routing/entry_storage_arena.h"
#include "osr/routing/mode.h"
#include "osr/routing/path.h"
#include "osr/routing/profile.h"
#include "osr/routing/profiles/bike.h"
#include "osr/routing/profiles/foot.h"
#include "osr/routing/sharing_data.h"
#include "osr/ways.h"

namespace osr {

struct bike_sharing {
  using footp = foot<false>;
  using bikep = bike<bike_costing::kSafe, kElevationNoCost>;

  // initial foot -> bike
  static constexpr auto const kStartSwitchPenalty = cost_t{30U};
  // bike -> trailing foot
  static constexpr auto const kEndSwitchPenalty = cost_t{30U};

  static constexpr auto const kAdditionalWayProperties =
      way_properties{.is_foot_accessible_ = true,
                     .is_bike_accessible_ = true,
                     .is_car_accessible_ = false,
                     .is_destination_ = false,
                     .is_oneway_car_ = false,
                     .is_oneway_bike_ = false,
                     .is_elevator_ = false,
                     .is_steps_ = false,
                     .speed_limit_ = 0,
                     .is_platform_ = 0,
                     .is_parking_ = false,
                     .is_ramp_ = false,
                     .is_sidewalk_separate_ = false,
                     .motor_vehicle_no_ = false,
                     .from_level_ = 0,
                     .has_toll_ = false,
                     .is_big_street_ = false,
                     .to_level_ = 0,
                     .is_bus_accessible_ = false,
                     .in_route_ = false,
                     .is_railway_accessible_ = false,
                     .is_oneway_bus_psv_ = false,
                     .is_incline_down_ = false,
                     .has_bus_penalty_ = false,
                     .is_ferry_accessible_ = false,
                     .has_railway_penalty_ = false,
                     .has_hgv_info_ = false,
                     .has_conditionals_ = false,
                     .is_in_low_emission_zone_ = false,
                     .is_detour_ = false,
                     .is_oneway_reverse_ = false,
                     .has_foot_penalty_ = false,
                     .has_bike_penalty_ = false};

  static constexpr auto const kAdditionalNodeProperties =
      node_properties{.from_level_ = 0,
                      .is_foot_accessible_ = true,
                      .is_wheelchair_accessible_ = true,
                      .is_bike_accessible_ = true,
                      .is_car_accessible_ = false,
                      .is_bus_accessible_ = false,
                      .is_elevator_ = false,
                      .is_entrance_ = false,
                      .is_multi_level_ = false,
                      .is_parking_ = false,
                      .is_steps_ = false,
                      .to_level_ = 0,
                      .has_bus_penalty_ = false,
                      .has_barrier_cost_ = false};

  enum class node_type : std::uint8_t {
    kInitialFoot,
    kBike,
    kTrailingFoot,
    kInvalid,
  };

  static constexpr std::string_view node_type_to_str(node_type const type) {
    switch (type) {
      case node_type::kInitialFoot: return "initial_foot";
      case node_type::kBike: return "bike";
      case node_type::kTrailingFoot: return "trailing_foot";
      case node_type::kInvalid: return "invalid";
    }
    std::unreachable();
  }

  struct parameters {
    using profile_t = bike_sharing;
    bikep::parameters bike_{};
    footp::parameters foot_{};
    std::function<bool(geo::latlng const&)> vehicle_return_allowed_{};
  };

  struct key {
    friend constexpr bool operator==(key const&, key const&) = default;

    node_idx_t n_{node_idx_t::invalid()};
    level_t lvl_{};
  };

  using hash = footp::hash;

  struct node {
    friend bool operator==(node const a, node const b) {
      return a.n_ == b.n_ && a.type_ == b.type_ && a.lvl_ == b.lvl_;
    }

    friend constexpr bool operator<(node const& a, node const& b) noexcept {
      return std::tie(a.n_, a.type_, a.lvl_) < std::tie(b.n_, b.type_, b.lvl_);
    }

    boost::json::object geojson_properties(ways const& w) const {
      auto properties =
          boost::json::object{{"osm_node_id", to_idx(w.node_to_osm_[n_])},
                              {"level", lvl_.to_float()},
                              {"type", node_type_to_str(type_)}};
      return properties;
    }

    std::ostream& print(std::ostream& out, ways const& w) const {
      return out << "(node="
                 << (n_ >= w.n_nodes() ? osm_node_idx_t{to_idx(n_)}
                                       : w.node_to_osm_[n_])
                 << (n_ >= w.n_nodes() ? "*" : "") << ", level=" << lvl_
                 << ", type=" << node_type_to_str(type_) << ")";
    }

    static constexpr node invalid() noexcept { return {}; }
    constexpr node_idx_t get_node() const noexcept { return n_; }
    constexpr key get_key() const noexcept { return {n_, lvl_}; }

    constexpr std::optional<direction> get_direction() const noexcept {
      return {};
    }

    constexpr mode get_mode() const noexcept {
      return is_bike_node() ? mode::kBike : mode::kFoot;
    }

    constexpr bool is_initial_foot_node() const noexcept {
      return type_ == node_type::kInitialFoot;
    }

    constexpr bool is_bike_node() const noexcept {
      return type_ == node_type::kBike;
    }

    constexpr bool is_rental_node() const noexcept { return is_bike_node(); }

    constexpr bool is_trailing_foot_node() const noexcept {
      return type_ == node_type::kTrailingFoot;
    }

    constexpr bool is_invalid_node() const noexcept {
      return type_ == node_type::kInvalid;
    }

    constexpr bool is_additional_node(
        sharing_data const* sharing) const noexcept {
      return to_idx(n_) >= sharing->additional_node_offset_;
    }

    node_idx_t n_{node_idx_t::invalid()};
    node_type type_{node_type::kInvalid};
    level_t lvl_{};
  };

  struct label {
    constexpr label(node const n, cost_t const c)
        : n_{n.n_}, type_{n.type_}, lvl_{n.lvl_}, cost_{c} {}

    constexpr node get_node() const noexcept {
      return {.n_ = n_, .type_ = type_, .lvl_ = lvl_};
    }

    constexpr cost_t cost() const noexcept { return cost_; }

    void track(
        label const&, ways::routing const&, way_idx_t, node_idx_t, bool) {}

    node_idx_t n_;
    node_type type_;
    level_t lvl_;
    cost_t cost_;
  };

  struct entry {
    static constexpr auto const kN =
        static_cast<std::underlying_type_t<node_type>>(node_type::kInvalid);

    entry() {
      utl::fill(duration_, kMaxDuration);
      utl::fill(pred_, node_idx_t::invalid());
      utl::fill(cost_, kInfeasible);
      utl::fill(pred_lvl_, kNoLevel);
      utl::fill(pred_type_, node_type::kInvalid);
    }

    constexpr std::optional<node> pred(node const n) const noexcept {
      auto const idx = get_index(n);
      return pred_[idx] == node_idx_t::invalid()
                 ? std::nullopt
                 : std::optional{node{.n_ = pred_[idx],
                                      .type_ = pred_type_[idx],
                                      .lvl_ = pred_lvl_[idx]}};
    }

    constexpr cost_t cost(node const n) const noexcept {
      return cost_[get_index(n)];
    }

    constexpr duration_t duration(node const n) const noexcept {
      return duration_[get_index(n)];
    }

    constexpr cost_and_duration cd(std::size_t const idx) const noexcept {
      return {.cost_ = cost_[idx], .duration_ = duration_[idx]};
    }

    constexpr bool update(label const,
                          node const n,
                          cost_and_duration const c,
                          node const pred,
                          ways::routing const&,
                          entry_storage_arena&) noexcept {
      auto const idx = get_index(n);
      if (c < cd(idx)) {
        cost_[idx] = c.cost_;
        duration_[idx] = c.duration_;
        pred_[idx] = pred.n_;
        pred_lvl_[idx] = pred.lvl_;
        pred_type_[idx] = pred.type_;
        return true;
      }
      return false;
    }

    static constexpr std::size_t get_index(node const n) {
      return static_cast<std::size_t>(n.type_);
    }

    void clear_pred(node const n) noexcept {
      pred_[get_index(n)] = node_idx_t::invalid();
    }

    void write(node, path&) const {}

    std::array<node_idx_t, kN> pred_{};
    std::array<cost_t, kN> cost_{};
    std::array<level_t, kN> pred_lvl_{};
    std::array<node_type, kN> pred_type_{};
    std::array<duration_t, kN> duration_;
  };

  static footp::node to_foot(node const n) {
    return {.n_ = n.n_, .lvl_ = n.lvl_};
  }

  static bikep::node to_bike(node const n) {
    return {.n_ = n.n_, .dir_ = direction::kForward /* TODO */};
  }

  static node to_node(footp::node const n, node_type const type) {
    return {.n_ = n.n_, .type_ = type, .lvl_ = n.lvl_};
  }

  static node to_node(bikep::node const n, level_t const lvl) {
    return {.n_ = n.n_, .type_ = node_type::kBike, .lvl_ = lvl};
  }

  static node create_node(node_idx_t const n,
                          level_t const lvl,
                          way_pos_t const,
                          direction const) {
    return node{n, node_type::kInvalid, lvl};
  }

  template <typename Fn>
  static void resolve_all(ways::routing const& w, node_idx_t const n, Fn&& f) {
    footp::resolve_all(w, n, [&](footp::node const neighbor) {
      f(to_node(neighbor, node_type::kInitialFoot));
      f(to_node(neighbor, node_type::kTrailingFoot));
      f(to_node(neighbor, node_type::kBike));
    });
  }

  template <direction SearchDir, bool WithBlocked, typename Fn>
  static void adjacent(parameters const& params,
                       ways::routing const& w,
                       timezone_cache_t const& timezones,
                       node const n,
                       duration_t const current_duration,
                       std::optional<routing_time_t> const start_time,
                       bitvec<node_idx_t> const* blocked,
                       sharing_data const* sharing,
                       elevation_storage const* elevations,
                       Fn&& fn) {
    assert(sharing != nullptr);

    auto const& handle_additional_edge = [&](additional_edge const& ae,
                                             node_type const nt,
                                             cost_and_duration const edge) {
      auto const emit = [&](node const target) {
        fn(target, edge.cost_, edge.duration_, ae.distance_,
           way_idx_t::invalid(), 0, 1, elevation_storage::elevation{}, false);
      };
      if (n.is_additional_node(sharing) &&
          !sharing->is_additional_node(ae.to_) && nt != node_type::kBike) {
        // `n` is the vehicle state at the station, so it carries no level.
        // Leaving the connector on foot - returning the vehicle (forward) or
        // undoing the pickup (backward) - therefore cannot inherit the level
        // from `n`: emit one walking state per level the graph side node
        // actually has. A `kNoLevel` walking state would match any way (see
        // `footp::get_target_level`) and the backward search would never
        // produce it.
        footp::resolve_all(w, ae.to_, [&](footp::node const foot_state) {
          emit(to_node(foot_state, nt));
        });
        return;
      }
      emit(node{.n_ = ae.to_,
                .type_ = nt,
                .lvl_ = nt == node_type::kBike ? kNoLevel : n.lvl_});
    };

    auto const& continue_on_foot = [&](node_type const nt,
                                       bool const include_additional_edges) {
      footp::template adjacent<SearchDir, WithBlocked>(
          params.foot_, w, timezones, to_foot(n), current_duration, start_time,
          blocked, nullptr, elevations,
          [&](footp::node const neighbor, std::uint32_t const cost,
              duration_t const duration, distance_t const dist,
              way_idx_t const way, std::uint16_t const from,
              std::uint16_t const to,
              elevation_storage::elevation const elevation, bool) {
            fn(to_node(neighbor, nt), cost, duration, dist, way, from, to,
               elevation, false);
          });
      // The connector's other end resolves walking states, so only offer it
      // from a level `footp::resolve_all` produces here - otherwise the two
      // search directions use different states.
      if (include_additional_edges &&
          is_resolved_foot_state<footp>(w, n,
                                        [&](footp::node const foot_state) {
                                          return to_node(foot_state, nt);
                                        })) {
        // walk to station or free-floating bike
        if (auto const it = sharing->additional_edges_.find(n.n_);
            it != end(sharing->additional_edges_)) {
          for (auto const& ae : it->second) {
            handle_additional_edge(
                ae, nt,
                footp::way_cost(params.foot_, w, timezones,
                                way_idx_t::invalid(), kAdditionalWayProperties,
                                direction::kForward, ae.distance_, start_time,
                                current_duration, SearchDir));
          }
        }
      }
    };

    auto const& return_bike = [&]() {
      if (!is_allowed(sharing->end_allowed_, n.n_) ||
          bikep::node_cost(params.bike_, w.node_properties_[n.n_]).cost_ ==
              kInfeasible) {
        return;
      }
      auto const emit = [&](node const target) {
        fn(target, kEndSwitchPenalty, duration_from_cost(kEndSwitchPenalty),
           distance_t{0U}, way_idx_t::invalid(), 0U, 0U,
           elevation_storage::elevation{}, false);
      };
      if constexpr (SearchDir == direction::kForward) {
        footp::resolve_all(w, n.n_, [&](footp::node const foot_state) {
          emit(to_node(foot_state, node_type::kTrailingFoot));
        });
      } else if (is_resolved_foot_state<footp>(
                     w, n, [&](footp::node const foot_state) {
                       return to_node(foot_state, n.type_);
                     })) {
        emit(to_node(bikep::node{n.n_, direction::kForward}, kNoLevel));
      }
    };

    auto const& continue_on_bike = [&]() {
      bikep::adjacent<SearchDir, WithBlocked>(
          params.bike_, w, timezones, to_bike(n), current_duration, start_time,
          blocked, nullptr, elevations,
          [&](bikep::node const neighbor, std::uint32_t const cost,
              duration_t const duration, distance_t const dist,
              way_idx_t const way, std::uint16_t const from,
              std::uint16_t const to,
              elevation_storage::elevation const elevation, bool) {
            // the forward orientation of this edge arrives at `neighbor`
            // going forward and at `n` going backward
            if (is_allowed(
                    sharing->through_allowed_,
                    SearchDir == direction::kForward ? neighbor.n_ : n.n_)) {
              fn(to_node(neighbor, kNoLevel), cost, duration, dist, way, from,
                 to, elevation, false);
            }
          });
      // drive to station
      if (auto const it = sharing->additional_edges_.find(n.n_);
          it != end(sharing->additional_edges_)) {
        for (auto const& ae : it->second) {
          handle_additional_edge(
              ae, node_type::kBike,
              bikep::way_cost(params.bike_, w, timezones, way_idx_t::invalid(),
                              kAdditionalWayProperties, direction::kForward,
                              ae.distance_, start_time, current_duration,
                              SearchDir));
        }
      }
    };

    if (SearchDir == direction::kForward) {

      if (n.is_additional_node(sharing)) {
        // additional node - station or free-floating bike
        // switch mode and use additional edge
        if (auto const it = sharing->additional_edges_.find(n.n_);
            it != end(sharing->additional_edges_)) {
          for (auto const& ae : it->second) {
            if (n.is_initial_foot_node() &&
                is_allowed(sharing->start_allowed_, n.n_)) {
              handle_additional_edge(
                  ae, node_type::kBike,
                  clamp_add(bikep::way_cost(
                                params.bike_, w, timezones,
                                way_idx_t::invalid(), kAdditionalWayProperties,
                                direction::kForward, ae.distance_, start_time,
                                current_duration, SearchDir),
                            kStartSwitchPenalty));
            } else if (n.is_bike_node() &&
                       is_allowed(sharing->end_allowed_, n.n_)) {
              handle_additional_edge(
                  ae, node_type::kTrailingFoot,
                  clamp_add(footp::way_cost(
                                params.foot_, w, timezones,
                                way_idx_t::invalid(), kAdditionalWayProperties,
                                direction::kForward, ae.distance_, start_time,
                                current_duration, SearchDir),
                            kEndSwitchPenalty));
            }
          }
        }
      } else {
        if (n.is_initial_foot_node() || n.is_trailing_foot_node()) {
          continue_on_foot(n.type_, n.is_initial_foot_node());
        } else if (n.is_bike_node()) {
          continue_on_bike();
          return_bike();
        }
      }

    } else /* backward */ {

      if (n.is_additional_node(sharing)) {
        // additional node - station or free-floating bike
        // switch mode and use additional edge
        if (auto const it = sharing->additional_edges_.find(n.n_);
            it != end(sharing->additional_edges_)) {
          for (auto const& ae : it->second) {
            if (n.is_trailing_foot_node() &&
                is_allowed(sharing->end_allowed_, n.n_)) {
              handle_additional_edge(
                  ae, node_type::kBike,
                  clamp_add(bikep::way_cost(
                                params.bike_, w, timezones,
                                way_idx_t::invalid(), kAdditionalWayProperties,
                                direction::kForward, ae.distance_, start_time,
                                current_duration, SearchDir),
                            kEndSwitchPenalty));
            } else if (n.is_bike_node() &&
                       is_allowed(sharing->start_allowed_, n.n_)) {
              handle_additional_edge(
                  ae, node_type::kInitialFoot,
                  clamp_add(footp::way_cost(
                                params.foot_, w, timezones,
                                way_idx_t::invalid(), kAdditionalWayProperties,
                                direction::kForward, ae.distance_, start_time,
                                current_duration, SearchDir),
                            kStartSwitchPenalty));
            }
          }
        }
      } else {
        if (n.is_initial_foot_node() || n.is_trailing_foot_node()) {
          continue_on_foot(n.type_, n.is_trailing_foot_node());
          if (n.is_trailing_foot_node()) {
            return_bike();
          }
        } else if (n.is_bike_node()) {
          continue_on_bike();
        }
      }
    }
  }

  static constexpr cost_and_duration way_cost(
      parameters const& params,
      ways::routing const& w,
      timezone_cache_t const& timezones,
      way_idx_t const way,
      way_properties const& e,
      direction const dir,
      distance_t const dist,
      std::optional<routing_time_t> const start_time,
      duration_t const current_duration,
      direction const search_dir) {
    return footp::way_cost(params.foot_, w, timezones, way, e, dir, dist,
                           start_time, current_duration, search_dir);
  }

  static constexpr cost_and_duration node_cost(parameters const& params,
                                               node_properties const n) {
    return footp::node_cost(params.foot_, n);
  }

  static constexpr cost_and_duration endpoint_node_cost(
      parameters const& params,
      node const n,
      node_properties const properties) {
    return n.is_bike_node() ? bikep::node_cost(params.bike_, properties)
                            : footp::node_cost(params.foot_, properties);
  }

  static constexpr auto const kVehicleReturn = endpoint_state_t{1U};

  template <typename PosFn>
  static endpoint_state_t get_endpoint_state(parameters const& params,
                                             route_end const end,
                                             PosFn&& matched_pos) {
    return end == route_end::kDestination && params.vehicle_return_allowed_ &&
                   params.vehicle_return_allowed_(matched_pos())
               ? kVehicleReturn
               : kNoEndpointState;
  }

  static constexpr component_classes endpoint_component_classes(
      route_end, endpoint_state_t const state) noexcept {
    return state == kVehicleReturn ? component_classes{component_class::kFoot,
                                                       component_class::kBike}
                                   : component_classes{component_class::kFoot};
  }

  static constexpr auto kReachabilityClass = std::optional<component_class>{};

  static bool endpoint_way_feasible(parameters const& params,
                                    endpoint_way_query const& q) {
    return q.feasible<footp>(params.foot_) ||
           (q.state_ == kVehicleReturn && q.feasible<bikep>(params.bike_));
  }

  template <typename Fn>
  static void resolve_endpoint(ways::routing const& w,
                               way_idx_t const way,
                               node_idx_t const n,
                               level_t const lvl,
                               route_end const end,
                               endpoint_role const role,
                               endpoint_state_t const state,
                               Fn&& f) {
    footp::resolve_endpoint(
        w, way, n, lvl, end, role, kNoEndpointState,
        [&](footp::node const resolved) {
          if (role == endpoint_role::kRoot) {
            f(to_node(resolved, end == route_end::kOrigin
                                    ? node_type::kInitialFoot
                                    : node_type::kTrailingFoot));
          } else {
            f(to_node(resolved, node_type::kInitialFoot));
            f(to_node(resolved, node_type::kTrailingFoot));
          }
        });
    if (state == kVehicleReturn) {
      bikep::resolve_endpoint(
          w, way, n, kNoLevel, end, role, kNoEndpointState,
          [&](bikep::node const bike) { f(to_node(bike, kNoLevel)); });
    }
  }

  static cost_and_duration endpoint_way_cost(
      parameters const& params,
      ways::routing const& w,
      timezone_cache_t const& timezones,
      node const n,
      way_idx_t const way,
      way_properties const& properties,
      direction const way_dir,
      distance_t const distance,
      std::optional<routing_time_t> const start_time,
      duration_t const current_duration,
      direction const search_dir) {
    if (n.is_bike_node()) {
      return clamp_add(
          bikep::way_cost(params.bike_, w, timezones, way, properties, way_dir,
                          distance, start_time, current_duration, search_dir),
          kEndSwitchPenalty);
    }
    return footp::way_cost(params.foot_, w, timezones, way, properties, way_dir,
                           distance, start_time, current_duration, search_dir);
  }

  // Returning the bike is a transition at the node (see `adjacent`).
  static constexpr bool endpoint_root_allowed(parameters const&,
                                              node const,
                                              direction) {
    return true;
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
    return n.is_bike_node()
               ? bikep::endpoint_transition_cost(
                     params.bike_, w, timezones, to_bike(n), way, way_dir,
                     search_dir, start_time, current_duration)
               : footp::endpoint_transition_cost(
                     params.foot_, w, timezones, to_foot(n), way, way_dir,
                     search_dir, start_time, current_duration);
  }

  static constexpr double lower_bound_heuristic(parameters const& params,
                                                double const dist) {
    return bikep::lower_bound_heuristic(params.bike_, dist);
  }

  static constexpr double upper_bound_heuristic(parameters const& params,
                                                double const dist) {
    return bikep::upper_bound_heuristic(params.bike_, dist);
  }

  static constexpr node get_reverse(node const n) { return n; }
};

}  // namespace osr

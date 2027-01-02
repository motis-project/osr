#pragma once

#include <cstddef>
#include <cstdint>

#include <concepts>
#include <functional>
#include <optional>
#include <ostream>
#include <string_view>
#include <type_traits>
#include <utility>

#include "osr/elevation_storage.h"
#include "osr/routing/blocked.h"
#include "osr/routing/entry_storage_arena.h"
#include "osr/routing/mode.h"
#include "osr/routing/path.h"
#include "osr/routing/sharing_data.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

// which physical end of the route an endpoint is, independent of the search
enum class route_end : std::uint8_t { kOrigin, kDestination };

// how the search uses an endpoint, independent of where the route starts
enum class endpoint_role : std::uint8_t { kRoot, kGoal };

constexpr route_end route_end_of(direction const travel_dir) {
  return travel_dir == direction::kForward ? route_end::kOrigin
                                           : route_end::kDestination;
}

constexpr route_end route_end_of(bool const reverse,
                                 direction const search_dir) {
  return route_end_of(reverse ? opposite(search_dir) : search_dir);
}

constexpr direction travel_dir_of(route_end const end) {
  return end == route_end::kOrigin ? direction::kForward : direction::kBackward;
}

// Profile defined state of one endpoint candidate. lookup computes it once per
// candidate (P::get_endpoint_state, optional) and passes it to the endpoint
// hooks.
using endpoint_state_t = std::uint8_t;

constexpr auto const kNoEndpointState = endpoint_state_t{0U};

template <typename P, typename PosFn>
endpoint_state_t endpoint_state_of(typename P::parameters const& params,
                                   route_end const end,
                                   PosFn&& matched_pos) {
  if constexpr (requires { P::get_endpoint_state(params, end, matched_pos); }) {
    return P::get_endpoint_state(params, end, matched_pos);
  } else {
    return kNoEndpointState;
  }
}

struct endpoint_way_query {
  template <typename M>
  bool feasible(typename M::parameters const& params) const {
    return M::way_cost(params, w_, timezones_, way_, props_, way_dir_, 0U,
                       start_time_, duration_t{0}, search_dir_)
        .feasible();
  }

  ways::routing const& w_;
  timezone_cache_t const& timezones_;
  way_idx_t way_;
  way_properties props_;
  direction way_dir_;
  direction search_dir_;
  route_end end_;
  endpoint_state_t state_;
  std::optional<routing_time_t> start_time_;
};

template <typename P>
struct bidirectional_meet_policy {
  static constexpr auto const kEnumerateStates = false;
};

template <typename Parameters, typename Profile>
concept IsParameters =
    std::is_default_constructible_v<Parameters> &&
    std::is_same_v<typename Parameters::profile_t, Profile> &&
    std::is_same_v<Parameters, typename Profile::parameters>;

template <typename Node, typename NodeKey>
concept IsNode = requires {
  { Node::invalid() } -> std::same_as<Node>;
} && requires(Node const& node, std::ostream& out, ways const& w) {
  { node.get_key() } -> std::same_as<NodeKey>;
  { node.get_node() } -> std::same_as<node_idx_t>;
  { node.get_mode() } -> std::same_as<mode>;
  { node.get_direction() } -> std::same_as<std::optional<direction>>;
  { node == node } -> std::same_as<bool>;
  { node < node } -> std::same_as<bool>;
  { node.print(out, w) } -> std::same_as<decltype(out)>;
};

template <typename Label, typename Node>
concept IsLabel =
    requires {
      { Label(std::declval<Node>(), std::declval<cost_t>()) };
    } &&
    requires(Label const& label) {
      { label.get_node() } -> std::same_as<Node>;
      { label.cost() } -> std::same_as<cost_t>;
    } &&
    requires(Label label,
             Label const& l,
             ways::routing const r,
             way_idx_t const w,
             node_idx_t const n) {
      { label.track(l, r, w, n, std::declval<bool>()) } -> std::same_as<void>;
    };

template <typename Entry, typename Node, typename Label>
concept IsEntry =
    requires(Entry const& entry, Node const node, path& p) {
      { entry.pred(node) } -> std::same_as<std::optional<Node>>;
      { entry.cost(node) } -> std::same_as<cost_t>;
      { entry.duration(node) } -> std::same_as<duration_t>;
      { entry.write(node, p) } -> std::same_as<void>;
    } && requires(Entry entry,
                  Node const node,
                  Label const& label,
                  cost_and_duration const cd,
                  ways::routing const& w,
                  entry_storage_arena& arena,
                  path& p) {
      { entry.update(label, node, cd, node, w, arena) } -> std::same_as<bool>;
      { entry.clear_pred(node) } -> std::same_as<void>;
    };

template <typename Hash, typename NodeKey>
concept IsHash = requires(Hash const& h, NodeKey key) {
  { h(key) };
};

template <typename P>
concept Profile =
    IsParameters<typename P::parameters, P> &&
    IsNode<typename P::node, typename P::key> &&
    IsLabel<typename P::label, typename P::node> &&
    IsEntry<typename P::entry, typename P::node, typename P::label> &&
    IsHash<typename P::hash, typename P::key> &&
    requires(node_idx_t const n,
             level_t const lvl,
             way_pos_t const way,
             direction const dir) {
      { P::create_node(n, lvl, way, dir) } -> std::same_as<typename P::node>;
    } &&
    requires(typename P::node const node,
             ways::routing const& r,
             way_idx_t const w,
             node_idx_t const node_idx,
             level_t const lvl,
             route_end const end,
             endpoint_role const role,
             endpoint_state_t const state,
             std::function<void(typename P::node const)>&& f) {
      { P::resolve_all(r, node_idx, f) } -> std::same_as<void>;
      {
        P::resolve_endpoint(r, w, node_idx, lvl, end, role, state, f)
      } -> std::same_as<void>;
      {
        P::endpoint_component_classes(end, state)
      } -> std::same_as<component_classes>;
      {
        P::kReachabilityClass
      } -> std::convertible_to<std::optional<component_class>>;
    } &&
    requires(typename P::parameters const& params,
             typename P::node const node,
             ways::routing const& r,
             timezone_cache_t const& timezones,
             way_idx_t const w,
             direction const dir,
             std::optional<routing_time_t> const start_time,
             duration_t const current_duration,
             node_properties const n_props,
             way_properties const w_props,
             double const dist) {
      {
        P::way_cost(params, r, timezones, w, w_props, dir,
                    std::declval<distance_t>(), start_time, current_duration,
                    dir)
      } -> std::same_as<cost_and_duration>;
      {
        P::endpoint_way_cost(params, r, timezones, node, w, w_props, dir,
                             std::declval<distance_t>(), start_time,
                             current_duration, dir)
      } -> std::same_as<cost_and_duration>;
      { P::endpoint_root_allowed(params, node, dir) } -> std::same_as<bool>;
      {
        P::endpoint_transition_cost(params, r, timezones, node, w, dir, dir,
                                    start_time, current_duration)
      } -> std::same_as<cost_and_duration>;
      { P::node_cost(params, n_props) } -> std::same_as<cost_and_duration>;
      {
        P::endpoint_node_cost(params, node, n_props)
      } -> std::same_as<cost_and_duration>;
      {
        P::endpoint_way_feasible(params, std::declval<endpoint_way_query>())
      } -> std::same_as<bool>;
      { P::lower_bound_heuristic(params, dist) } -> std::same_as<double>;
      { P::upper_bound_heuristic(params, dist) } -> std::same_as<double>;
      { P::get_reverse(node) } -> std::same_as<typename P::node>;
    } &&
    requires(typename P::parameters const& params,
             typename P::node const n,
             duration_t const current_duration,
             std::optional<routing_time_t> const start_time,
             ways::routing const& r,
             timezone_cache_t const& timezones,
             blocked_view const blocked,
             sharing_data const* sharing,
             elevation_storage const* elevation,
             std::function<void(typename P::node const,
                                std::uint32_t const,
                                duration_t const,
                                distance_t,
                                way_idx_t const,
                                std::uint16_t,
                                std::uint16_t,
                                elevation_storage::elevation,
                                bool const)> f) {
      {
        P::template adjacent<direction::kBackward, false>(
            params, r, timezones, n, current_duration, start_time, blocked,
            sharing, elevation, f)
      } -> std::same_as<void>;
    };

template <typename P>
concept WayAwareProfile = Profile<P> &&
                          std::is_constructible_v<typename P::node,
                                                  node_idx_t,
                                                  way_pos_t,
                                                  direction> &&
                          requires(typename P::parameters const& params,
                                   quantized_angle_t const turn_angle,
                                   typename P::node const node,
                                   ways::routing const& routing,
                                   sharing_data const* sharing) {
                            {
                              P::turn_cost(params, turn_angle)
                            } -> std::same_as<cost_t>;
                            {
                              node.get_way(routing, sharing)
                            } -> std::same_as<way_idx_t>;
                          };

template <typename Parameters>
concept ProfileParameters = Profile<typename Parameters::profile_t>;

enum class search_profile : std::uint8_t {
  kFoot,
  kWheelchair,
  kBike,
  kBikeFast,
  kBikeElevationLow,
  kBikeElevationHigh,
  kCar,
  kHgv,
  kCarDropOff,
  kCarDropOffWheelchair,
  kCarParking,
  kCarParkingWheelchair,
  kBikeSharing,
  kCarSharing,
  kBus,
  kRailway,
  kFerry,
};

constexpr auto const kNumProfiles =
    static_cast<std::underlying_type_t<search_profile>>(17U);

search_profile to_profile(std::string_view);

std::string_view to_str(search_profile);

bool is_rental_profile(search_profile);

bool uses_motor_vehicle(search_profile);

blocked_view get_blocked(search_profile, blocked_view);

blocked_view get_blocked(search_profile,
                         blocked_view,
                         std::optional<routing_time_t> start_time,
                         direction,
                         std::chrono::seconds max_duration);

}  // namespace osr

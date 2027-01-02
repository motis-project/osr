#pragma once

#include <chrono>
#include <cstdint>
#include <algorithm>
#include <optional>
#include <string_view>
#include <vector>

#include "utl/zip.h"

#include "osr/conditional.h"
#include "osr/routing/conditional.h"
#include "osr/routing/mode.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

enum class road_state : std::uint8_t { kOpen, kMaybeBlocked, kBlocked };

struct polyline_range {
  constexpr bool overlaps(polyline_range const o) const {
    return from_ < o.to_ && o.from_ < to_;
  }

  polyline_idx_t from_{0U};
  polyline_idx_t to_{0U};
};

struct way_edge_range {
  constexpr bool contains(way_edge_idx_t const e) const {
    return from_ <= e && e < to_;
  }

  way_edge_idx_t from_{0U};
  way_edge_idx_t to_{0U};
};

constexpr bool is_motor_vehicle(mode const m) {
  return m == mode::kCar || m == mode::kHgv;
}

inline std::optional<routing_time_t> get_entry_time(
    std::optional<routing_time_t> const start_time,
    direction const search_dir,
    duration_t const current_duration,
    duration_t const edge_duration) {
  return current_routing_time(
      start_time, search_dir,
      search_dir == direction::kForward
          ? current_duration
          : clamp_add_duration(current_duration, edge_duration));
}

struct blocked_roads {
  static constexpr auto const kMaxIslandNodes = 4096U;

  struct section {
    way_idx_t way_;
    polyline_range polyline_;
    way_edge_range edges_;
    conditional_osm_direction direction_;
    conditional_condition_set_idx_t condition_;
  };

  explicit blocked_roads(ways const&);

  bool block(ways const&,
             way_idx_t,
             polyline_range,
             conditional_osm_direction = conditional_osm_direction::kNone,
             std::string_view condition = {});

  void finish(ways const&);

  bool affects(way_idx_t const way) const {
    return to_idx(way) < ways_.size() && ways_.test(way);
  }

  template <typename Fn>
  road_state get_state(way_idx_t const way,
                       direction const dir,
                       Fn&& get_section_state) const {
    auto state = road_state::kOpen;
    for (auto it = std::lower_bound(
             begin(sections_), end(sections_), way,
             [](section const& s, way_idx_t const w) { return s.way_ < w; });
         it != end(sections_) && it->way_ == way; ++it) {
      if (conditional_direction_applies(it->direction_, dir)) {
        state = std::max(state, get_section_state(*it));
      }
    }
    return state;
  }

  template <typename IsSplit, typename IsMainland>
  static bool reaches_mainland(ways::routing const& r,
                               node_idx_t const start,
                               hash_set<node_idx_t>& seen,
                               IsSplit&& is_split,
                               IsMainland&& is_mainland) {
    seen.clear();
    seen.emplace(start);
    auto queue = std::vector<node_idx_t>{start};
    while (!queue.empty()) {
      auto const n = queue.back();
      queue.pop_back();
      if (is_mainland(n)) {
        return true;
      }
      auto const visit = [&](way_idx_t const way, std::uint16_t const edge,
                             node_idx_t const target) {
        if (!is_split(way, way_edge_idx_t{edge}) &&
            seen.emplace(target).second) {
          queue.push_back(target);
        }
      };
      for (auto const [way, i] :
           utl::zip_unchecked(r.node_ways_[n], r.get_node_in_way_idx(n))) {
        if (!is_accessible(component_class::kCar, r.way_properties_[way])) {
          continue;
        }
        auto const nodes = r.way_nodes_[way];
        if (i != 0U) {
          auto const prev = static_cast<std::uint16_t>(i - 1U);
          visit(way, prev, nodes[prev]);
        }
        if (i + 1U != nodes.size()) {
          visit(way, i, nodes[i + 1U]);
        }
      }
    }
    return false;
  }

  bitvec<way_idx_t> ways_;
  std::vector<section> sections_;
  ways::routing conditions_;
  timezone_cache_t timezones_;
  hash_set<node_idx_t> cut_off_;
};

struct active_blocked_roads {
  active_blocked_roads(blocked_roads const&,
                       std::optional<routing_time_t> start_time,
                       direction search_dir,
                       std::chrono::seconds max_duration);

  bool has_changes() const { return has_changes_; }

  bool covers(std::optional<routing_time_t> const start_time,
              direction const search_dir,
              std::chrono::seconds const max_duration) const {
    return start_time_ == start_time && search_dir_ == search_dir &&
           max_duration <= max_duration_;
  }

  template <typename P>
  bool applies_to(typename P::parameters const& params,
                  conditional_condition_set_idx_t const idx) const {
    auto const& c = roads_.conditions_;
    auto const range = c.conditional_condition_sets_[to_idx(idx)].conditions_;
    for (auto i = range.begin_; i != range.end_; ++i) {
      auto const& condition = c.conditional_conditions_[i];
      if (condition.type_ == conditional_condition_type::kOpeningHours) {
        continue;
      }
      if constexpr (requires {
                      P::matches_profile_condition(params, condition);
                    }) {
        if (P::matches_profile_condition(params, condition)) {
          continue;
        }
      }
      return false;
    }
    return true;
  }

  bool matches_time(conditional_condition_set_idx_t, routing_time_t) const;

  template <typename P>
  road_state get_state(typename P::parameters const& params,
                       blocked_roads::section const& s,
                       std::optional<routing_time_t> const t) const {
    if (s.condition_ == conditional_condition_set_idx_t::invalid()) {
      return road_state::kBlocked;
    }
    auto const state = states_[s.condition_];
    if (state == road_state::kOpen || !applies_to<P>(params, s.condition_)) {
      return road_state::kOpen;
    }
    if (state == road_state::kBlocked || !t.has_value()) {
      return state;
    }
    return matches_time(s.condition_, *t) ? road_state::kBlocked
                                          : road_state::kOpen;
  }

  template <typename P>
  road_state get_edge_state(typename P::parameters const& params,
                            way_idx_t const way,
                            way_edge_idx_t const edge,
                            direction const dir,
                            std::optional<routing_time_t> const t) const {
    return roads_.get_state(way, dir, [&](blocked_roads::section const& s) {
      return s.edges_.contains(edge) ? get_state<P>(params, s, t)
                                     : road_state::kOpen;
    });
  }

  template <typename P>
  road_state get_stretch_state(typename P::parameters const& params,
                               way_idx_t const way,
                               polyline_range const stretch,
                               direction const dir,
                               std::optional<routing_time_t> const t) const {
    return roads_.get_state(way, dir, [&](blocked_roads::section const& s) {
      return s.polyline_.overlaps(stretch) ? get_state<P>(params, s, t)
                                           : road_state::kOpen;
    });
  }

  template <typename P>
  node_idx_t get_island(typename P::parameters const& params,
                        ways::routing const& r,
                        node_idx_t const n) const {
    if (!roads_.cut_off_.contains(n)) {
      return node_idx_t::invalid();
    }
    auto const is_split = [&](way_idx_t const way, way_edge_idx_t const edge) {
      return affects(way) &&
             get_edge_state<P>(params, way, edge, direction::kForward,
                               std::nullopt) != road_state::kOpen &&
             get_edge_state<P>(params, way, edge, direction::kBackward,
                               std::nullopt) != road_state::kOpen;
    };
    auto seen = hash_set<node_idx_t>{};
    return blocked_roads::reaches_mainland(
               r, n, seen, is_split,
               [&](node_idx_t const x) { return !roads_.cut_off_.contains(x); })
               ? node_idx_t::invalid()
               : *std::min_element(begin(seen), end(seen));
  }

  bool affects(way_idx_t const way) const { return roads_.affects(way); }

  blocked_roads const& roads_;
  std::optional<routing_time_t> start_time_;
  direction search_dir_;
  std::chrono::seconds max_duration_;
  vec_map<conditional_condition_set_idx_t, road_state> states_;
  bool has_changes_{false};
};

struct blocked_view {
  constexpr blocked_view() = default;
  constexpr blocked_view(bitvec<node_idx_t> const* nodes,
                         active_blocked_roads const* roads = nullptr)
      : nodes_{nodes}, roads_{roads} {}

  constexpr bool empty() const {
    return nodes_ == nullptr && roads_ == nullptr;
  }

  bool test(node_idx_t const n) const {
    return nodes_ != nullptr && nodes_->test(n);
  }

  bool affects(way_idx_t const way) const {
    return roads_ != nullptr && roads_->affects(way);
  }

  bool has_changes() const {
    return roads_ != nullptr && roads_->has_changes();
  }

  bitvec<node_idx_t> const* nodes_{nullptr};
  active_blocked_roads const* roads_{nullptr};
};

}  // namespace osr

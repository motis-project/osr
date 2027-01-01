#include "osr/class_attachment.h"

#include <algorithm>
#include <limits>
#include <ranges>
#include <thread>
#include <utility>
#include <vector>

#include "utl/helpers/algorithm.h"
#include "utl/parallel_for.h"

#include "osr/routing/profile.h"
#include "osr/ways.h"

namespace osr {

bool is_impassable(component_class const cls, node_properties const p) {
  switch (cls) {
    case component_class::kFoot:
      return !p.is_walk_accessible() && !p.has_barrier_cost();
    case component_class::kBike:
      return !p.is_bike_accessible() && !p.has_barrier_cost();
    case component_class::kCar: return !p.is_car_accessible();
  }
  return false;
}

class_attachment compute_class_attachment(ways const& w,
                                          component_class const cls) {
  constexpr auto const kNone = std::numeric_limits<std::uint32_t>::max();

  auto const& r = *w.r_;
  auto const n_nodes = static_cast<std::uint32_t>(r.node_ways_.size());
  auto const is_passable = [&](node_idx_t const n) {
    return !is_impassable(cls, r.node_properties_[n]);
  };
  auto const is_in_graph = [&](node_idx_t const n) {
    return is_passable(n) &&
           utl::any_of(r.node_ways_[n], [&](way_idx_t const way) {
             return is_accessible(cls, r.way_properties_[way]);
           });
  };

  // Vertices: a node, or - where turn restrictions apply, as the way a node
  // is entered on decides how it can be left - one per way of the node.
  auto const has_turn_restrictions = [&](node_idx_t const n) {
    return cls == component_class::kCar && !r.node_restrictions_[n].empty();
  };
  auto a = class_attachment{};
  auto split_node = std::vector<node_idx_t>{};
  for (auto n = node_idx_t{0U}; n != node_idx_t{n_nodes}; ++n) {
    if (has_turn_restrictions(n) && is_in_graph(n)) {
      a.split_node_.push_back(n);
      a.split_begin_.push_back(n_nodes +
                               static_cast<std::uint32_t>(split_node.size()));
      split_node.resize(split_node.size() + r.node_ways_[n].size(), n);
    }
  }
  auto const n_vertices =
      n_nodes + static_cast<std::uint32_t>(split_node.size());
  auto const node_of = [&](std::uint32_t const v) {
    return v < n_nodes ? node_idx_t{v} : split_node[v - n_nodes];
  };
  auto const split_vertex = [&](node_idx_t const n, way_pos_t const way_pos) {
    return *a.get_split(n) + way_pos;
  };
  auto const entry_way_pos = [&](std::uint32_t const v) {
    return static_cast<way_pos_t>(v - split_vertex(node_of(v), 0U));
  };
  auto const is_vertex = [&](std::uint32_t const v) {
    return v < n_nodes
               ? !has_turn_restrictions(node_idx_t{v}) &&
                     is_in_graph(node_idx_t{v})
               : is_accessible(cls, r.way_properties_[r.node_ways_[node_of(
                                        v)][entry_way_pos(v)]]);
  };
  auto const n_slots = [&](std::uint32_t const v) {
    return static_cast<std::uint32_t>(r.node_ways_[node_of(v)].size() * 2U);
  };
  // Slot of vertex v: way slot / 2 towards its next (even slot) or previous
  // (odd slot) node.
  auto const get_target = [&](std::uint32_t const v,
                              std::uint32_t const slot) -> std::uint32_t {
    auto const n = node_of(v);
    auto const way_pos = static_cast<way_pos_t>(slot / 2U);
    auto const way_dir =
        slot % 2U == 0U ? direction::kForward : direction::kBackward;
    auto const way = r.node_ways_[n][way_pos];
    auto const props = r.way_properties_[way];
    auto const nodes = r.way_nodes_[way];
    auto const pos = r.get_node_in_way_idx(n)[way_pos];
    if ((v >= n_nodes &&
         r.is_restricted<direction::kForward>(n, entry_way_pos(v), way_pos)) ||
        !is_accessible(cls, props) ||
        !props.is_oneway_direction_allowed(is_oneway(cls, props), way_dir) ||
        (way_dir == direction::kForward ? pos + 1U == nodes.size()
                                        : pos == 0U)) {
      return kNone;
    }
    auto const neighbor_pos = static_cast<std::uint16_t>(
        way_dir == direction::kForward ? pos + 1U : pos - 1U);
    auto const neighbor = nodes[neighbor_pos];
    if (!is_passable(neighbor)) {
      return kNone;
    }
    return has_turn_restrictions(neighbor)
               ? split_vertex(neighbor,
                              r.get_way_pos(neighbor, way, neighbor_pos))
               : to_idx(neighbor);
  };

  // Strongly connected parts (Tarjan). A visited vertex without a part is on
  // the stack.
  struct frame {
    std::uint32_t vertex_, slot_;
  };
  auto index = std::vector<std::uint32_t>(n_vertices, kNone);
  auto low = std::vector<std::uint32_t>(n_vertices);
  auto part = std::vector<std::uint32_t>(n_vertices, kNone);
  auto part_sizes = std::vector<std::uint32_t>{};
  auto part_edges = std::vector<std::pair<std::uint32_t, std::uint32_t>>{};
  auto stack = std::vector<std::uint32_t>{};
  auto frames = std::vector<frame>{};
  auto next_index = 0U;
  auto const visit = [&](std::uint32_t const v) {
    index[v] = low[v] = next_index++;
    stack.push_back(v);
    frames.push_back({v, 0U});
  };
  for (auto root = 0U; root != n_vertices; ++root) {
    if (index[root] != kNone || !is_vertex(root)) {
      continue;
    }
    visit(root);
    while (!frames.empty()) {
      auto const v = frames.back().vertex_;
      auto has_descended = false;
      while (frames.back().slot_ != n_slots(v)) {
        auto const target = get_target(v, frames.back().slot_++);
        if (target == kNone) {
          continue;
        }
        if (index[target] == kNone) {
          visit(target);
          has_descended = true;
          break;
        }
        if (part[target] == kNone) {
          low[v] = std::min(low[v], index[target]);
        } else {
          part_edges.emplace_back(v, part[target]);
        }
      }
      if (has_descended) {
        continue;
      }
      frames.pop_back();
      if (low[v] == index[v]) {
        auto const id = static_cast<std::uint32_t>(part_sizes.size());
        auto size = 0U;
        auto u = kNone;
        do {
          u = stack.back();
          stack.pop_back();
          part[u] = id;
          ++size;
        } while (u != v);
        part_sizes.push_back(size);
      }
      if (!frames.empty()) {
        auto const parent = frames.back().vertex_;
        if (part[v] == kNone) {
          low[parent] = std::min(low[parent], low[v]);
        } else {
          part_edges.emplace_back(parent, part[v]);
        }
      }
    }
  }

  a.is_reachable_.resize(n_vertices);
  a.is_dead_end_.resize(n_vertices);
  if (part_sizes.empty()) {
    return a;
  }

  // Everything the main network reaches / that reaches it.
  auto const largest = static_cast<std::uint32_t>(
      std::distance(begin(part_sizes), std::ranges::max_element(part_sizes)));
  auto reaches = std::vector<bool>(part_sizes.size());
  auto reachable = std::vector<bool>(part_sizes.size());
  for (auto p = 0U; p != part_sizes.size(); ++p) {
    reaches[p] = reachable[p] =
        p == largest || part_sizes[p] >= class_attachment::kMinMainNetworkNodes;
  }
  for (auto const& [v, p] : part_edges) {
    reaches[part[v]] = reaches[part[v]] || reaches[p];
  }
  for (auto const& [v, p] : part_edges | std::views::reverse) {
    reachable[p] = reachable[p] || reachable[part[v]];
  }

  for (auto v = 0U; v != n_vertices; ++v) {
    if (part[v] != kNone) {
      a.is_reachable_.set(v, reachable[part[v]]);
      a.is_dead_end_.set(v, !reaches[part[v]]);
    }
  }
  return a;
}

std::uint8_t class_attachment::get_flags(ways const& w,
                                         route_end const end,
                                         node_idx_t const n,
                                         way_idx_t const way) const {
  auto const get = [&](std::uint32_t const v) {
    return static_cast<std::uint8_t>(
        (is_reachable_.test(v) ? kIsReachable : 0U) |
        (is_dead_end_.test(v) ? kDeadEnd : 0U));
  };
  auto const split = get_split(n);
  if (!split.has_value()) {
    return get(to_idx(n));
  }
  auto const& r = *w.r_;
  auto const node_ways = r.node_ways_[n];
  auto const is_origin = end == route_end::kOrigin;
  auto flags = is_origin ? kAll : std::uint8_t{0U};
  for (auto x = way_pos_t{0U}; x != node_ways.size(); ++x) {
    if (node_ways[x] != way) {
      continue;
    }
    if (is_origin) {
      flags &= get(*split + x);
      continue;
    }
    for (auto from = way_pos_t{0U}; from != node_ways.size(); ++from) {
      if (!r.is_restricted<direction::kForward>(n, from, x)) {
        flags |= get(*split + from);
      }
    }
  }
  return flags;
}

void build_class_attachment(ways& w) {
  w.r_->class_attachment_.clear();
  w.r_->class_attachment_.resize(kNumComponentClasses);
  utl::parallel_for_run(
      kAllComponentClasses.size(),
      [&](std::size_t const i) {
        w.r_->class_attachment_[static_cast<std::uint32_t>(
            kAllComponentClasses[i])] =
            compute_class_attachment(w, kAllComponentClasses[i]);
      },
      utl::noop_progress_update{}, utl::parallel_error_strategy::QUIT_EXEC,
      std::min(static_cast<unsigned>(kAllComponentClasses.size()),
               std::max(1U, std::thread::hardware_concurrency())));
}

}  // namespace osr

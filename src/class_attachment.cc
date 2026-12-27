#include "osr/class_attachment.h"

#include <algorithm>
#include <array>
#include <limits>
#include <ranges>
#include <thread>
#include <utility>
#include <vector>

#include "utl/helpers/algorithm.h"
#include "utl/parallel_for.h"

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
      a.split_begin_.push_back(static_cast<std::uint32_t>(split_node.size()));
      split_node.resize(split_node.size() + r.node_ways_[n].size(), n);
    }
  }
  auto const n_vertices =
      n_nodes + static_cast<std::uint32_t>(split_node.size());
  auto const node_of = [&](std::uint32_t const v) {
    return v < n_nodes ? node_idx_t{v} : split_node[v - n_nodes];
  };
  auto const split_vertex = [&](node_idx_t const n, way_pos_t const way_pos) {
    return n_nodes + *a.get_split(n) + way_pos;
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

  a.unreachable_.resize(n_nodes);
  a.dead_end_.resize(n_nodes);
  a.split_flags_.resize(static_cast<std::uint32_t>(split_node.size()));
  if (part_sizes.empty()) {
    return a;
  }

  // Everything the main network reaches / that reaches it. A node with
  // several vertices is detached if all of them are.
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

  for (auto n = 0U; n != n_nodes; ++n) {
    if (part[n] != kNone) {
      a.unreachable_.set(node_idx_t{n}, !reachable[part[n]]);
      a.dead_end_.set(node_idx_t{n}, !reaches[part[n]]);
    }
  }
  auto const reaches_main = [&](std::uint32_t const v) {
    if (part[v] != kNone) {
      return static_cast<bool>(reaches[part[v]]);
    }
    for (auto slot = 0U; slot != n_slots(v); ++slot) {
      auto const target = get_target(v, slot);
      if (target != kNone && reaches[part[target]]) {
        return true;
      }
    }
    return false;
  };
  for (auto i = 0U; i != a.split_node_.size(); ++i) {
    auto const n = a.split_node_[i];
    auto const first = n_nodes + a.split_begin_[i];
    auto has_vertex = false, is_reachable = false, is_reaching = false;
    for (auto v = first; v != first + r.node_ways_[n].size(); ++v) {
      auto& flags = a.split_flags_[v - n_nodes];
      if (part[v] != kNone && reachable[part[v]]) {
        flags |= class_attachment::kIsReachable;
        is_reachable = true;
      }
      if (reaches_main(v)) {
        flags |= class_attachment::kReachesMain;
        is_reaching = true;
      }
      has_vertex |= part[v] != kNone;
    }
    a.unreachable_.set(n, has_vertex && !is_reachable);
    a.dead_end_.set(n, has_vertex && !is_reaching);
  }
  return a;
}

bool is_reachable_from_main_network(ways const& w,
                                    component_class const cls,
                                    node_idx_t const n,
                                    way_idx_t const way) {
  auto const& r = *w.r_;
  auto const* a = r.get_class_attachment(cls);
  if (a == nullptr) {
    return true;
  }
  auto const split = a->get_split(n);
  if (!split.has_value()) {
    return !a->is_unreachable(n);
  }
  auto const to = r.get_way_pos(n, way);
  for (auto from = way_pos_t{0U}; from != r.node_ways_[n].size(); ++from) {
    if ((a->split_flags_[*split + from] & class_attachment::kIsReachable) !=
            0U &&
        !r.is_restricted<direction::kForward>(n, from, to)) {
      return true;
    }
  }
  return false;
}

bool reaches_main_network(ways const& w,
                          component_class const cls,
                          node_idx_t const n,
                          way_idx_t const way) {
  auto const& r = *w.r_;
  auto const* a = r.get_class_attachment(cls);
  if (a == nullptr) {
    return true;
  }
  auto const split = a->get_split(n);
  return split.has_value() ? (a->split_flags_[*split + r.get_way_pos(n, way)] &
                              class_attachment::kReachesMain) != 0U
                           : !a->is_dead_end(n);
}

void build_class_attachment(ways& w) {
  constexpr auto const kClasses =
      std::array{component_class::kBike, component_class::kCar};
  w.r_->class_attachment_.clear();
  w.r_->class_attachment_.resize(kNumComponentClasses);
  utl::parallel_for_run(
      kClasses.size(),
      [&](std::size_t const i) {
        w.r_->class_attachment_[static_cast<std::uint32_t>(kClasses[i])] =
            compute_class_attachment(w, kClasses[i]);
      },
      utl::noop_progress_update{}, utl::parallel_error_strategy::QUIT_EXEC,
      std::min(static_cast<unsigned>(kClasses.size()),
               std::max(1U, std::thread::hardware_concurrency())));
}

}  // namespace osr

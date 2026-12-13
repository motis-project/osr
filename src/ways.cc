#include "osr/ways.h"

#include <algorithm>
#include <limits>
#include <numeric>
#include <thread>
#include <tuple>

#include "date/tz.h"

#include "utl/helpers/algorithm.h"
#include "utl/parallel_for.h"
#include "utl/to_vec.h"
#include "utl/verify.h"

#include "cista/io.h"

namespace osr {

namespace {

template <typename Polyline>
quantized_angle_t get_prev_bearing(Polyline const& polyline,
                                   std::size_t const idx) {
  if (idx == 0U) {
    return 0U;
  }

  auto const origin = polyline[idx].as_latlng();
  for (auto i = idx; i != 0U; --i) {
    auto const candidate = polyline[i - 1U].as_latlng();
    if (origin != candidate) {
      return quantize_angle(geo::bearing(origin, candidate));
    }
  }

  return 0U;
}

template <typename Polyline>
quantized_angle_t get_next_bearing(Polyline const& polyline,
                                   std::size_t const idx) {
  if (idx + 1U >= polyline.size()) {
    return 0U;
  }

  auto const origin = polyline[idx].as_latlng();
  for (auto i = static_cast<std::size_t>(idx) + 1U; i < polyline.size(); ++i) {
    auto const candidate = polyline[i].as_latlng();
    if (origin != candidate) {
      return quantize_angle(geo::bearing(origin, candidate));
    }
  }

  return 0U;
}

constexpr auto const kNoComponent = std::numeric_limits<std::uint32_t>::max();

std::uint32_t find_component_root(std::vector<std::uint32_t>& parent,
                                  std::uint32_t way) {
  while (parent[way] != way) {
    parent[way] = parent[parent[way]];
    way = parent[way];
  }
  return way;
}

std::vector<std::uint32_t> build_component_forest(ways::routing const& r,
                                                  component_class const cls) {
  auto parent =
      std::vector<std::uint32_t>(r.way_properties_.size(), kNoComponent);
  for (auto i = 0U; i != parent.size(); ++i) {
    if (is_accessible(cls, r.way_properties_[way_idx_t{i}])) {
      parent[i] = i;
    }
  }
  for (auto n = 0U; n != r.node_ways_.size(); ++n) {
    auto anchor = kNoComponent;
    for (auto const w : r.node_ways_[node_idx_t{n}]) {
      if (parent[to_idx(w)] == kNoComponent) {
        continue;
      }
      auto const root = find_component_root(parent, to_idx(w));
      if (anchor == kNoComponent) {
        anchor = root;
      } else {
        auto const a = find_component_root(parent, anchor);
        anchor = std::min(a, root);
        parent[std::max(a, root)] = anchor;
      }
    }
  }
  return parent;
}

// Every non-root points to a smaller index, which is already renumbered.
std::vector<std::uint32_t> number_component_roots(
    std::vector<std::uint32_t>& parent) {
  auto sizes = std::vector<std::uint32_t>{};
  for (auto i = 0U; i != parent.size(); ++i) {
    if (parent[i] == kNoComponent) {
      continue;
    }
    if (parent[i] == i) {
      utl::verify(sizes.size() < kNoComponent, "too many components");
      parent[i] = static_cast<std::uint32_t>(sizes.size());
      sizes.push_back(0U);
    } else {
      parent[i] = parent[parent[i]];
    }
    ++sizes[parent[i]];
  }
  return sizes;
}

}  // namespace

class_components compute_class_components(ways::routing const& r,
                                          component_class const cls) {
  auto parent = build_component_forest(r, cls);
  auto const sizes = number_component_roots(parent);
  return class_components::build(parent, sizes);
}

class_components class_components::build(
    std::span<std::uint32_t const> const comp,
    std::span<std::uint32_t const> const sizes) {
  utl::verify(comp.size() <= std::numeric_limits<std::uint32_t>::max() &&
                  sizes.size() < std::numeric_limits<std::uint32_t>::max(),
              "component graph exceeds index range");
  auto ranked = std::vector<std::uint32_t>(sizes.size());
  std::iota(begin(ranked), end(ranked), 0U);
  std::erase_if(ranked, [&](auto const id) { return sizes[id] < 2U; });
  std::sort(begin(ranked), end(ranked), [&](auto const a, auto const b) {
    return sizes[a] != sizes[b] ? sizes[a] > sizes[b] : a < b;
  });
  auto ids = std::vector<std::uint32_t>(sizes.size(), 0U);
  for (auto i = std::size_t{0U}; i != ranked.size(); ++i) {
    ids[ranked[i]] = static_cast<std::uint32_t>(i + 1U);
  }

  auto out = class_components{};
  out.way_component_.resize(static_cast<std::uint32_t>(comp.size()),
                            kNoComponent);
  auto exception_ways = std::uint64_t{0U};
  for (auto i = std::size_t{kException - 1U}; i < ranked.size(); ++i) {
    exception_ways += sizes[ranked[i]];
  }
  utl::verify(exception_ways <= comp.size(), "invalid component sizes");
  out.exception_way_.reserve(static_cast<std::uint32_t>(exception_ways));
  out.exception_component_.reserve(static_cast<std::uint32_t>(exception_ways));
  for (auto i = std::size_t{0U}; i != comp.size(); ++i) {
    auto const c = comp[i];
    if (c == std::numeric_limits<std::uint32_t>::max()) {
      continue;
    }
    utl::verify(c < sizes.size(), "invalid component id {}", c);
    auto const id = ids[c];
    auto const way = way_idx_t{static_cast<std::uint32_t>(i)};
    if (id < kException) {
      out.way_component_[way] = static_cast<std::uint8_t>(id);
    } else {
      out.way_component_[way] = kException;
      out.exception_way_.push_back(way);
      out.exception_component_.push_back(id);
    }
  }
  return out;
}

ways::ways(std::filesystem::path p, cista::mmap::protection const mode)
    : p_{std::move(p)},
      mode_{mode},
      r_{mode == cista::mmap::protection::READ
             ? routing::read(p_)
             : cista::wrapped<routing>{cista::raw::make_unique<routing>()}},
      timezones_{utl::to_vec(
          r_->timezones_,
          [](auto const& tz) { return date::locate_zone(tz.view()); })},
      node_to_osm_{mm("node_to_osm.bin")},
      way_osm_idx_{mm("way_osm_idx.bin")},
      way_polylines_{mm_vec<point>{mm("way_polylines_data.bin")},
                     mm_vec<std::uint64_t>{mm("way_polylines_index.bin")}},
      way_osm_nodes_{mm_vec<osm_node_idx_t>{mm("way_osm_nodes_data.bin")},
                     mm_vec<std::uint64_t>{mm("way_osm_nodes_index.bin")}},
      strings_{mm_vec<char>(mm("strings_data.bin")),
               mm_vec<std::uint64_t>(mm("strings_idx.bin"))},
      way_names_{mm("way_names.bin")},
      way_has_conditional_access_no_{
          mm_vec<std::uint64_t>(mm("way_has_conditional_access_no"))},
      way_conditional_access_no_{mm("way_conditional_access_no")} {}

void ways::build_class_components() {
  auto pt = utl::get_active_progress_tracker_or_activate("osr");
  pt->status("Build components")
      .in_high(kNumComponentClasses)
      .out_bounds(75, 90);

  r_->class_components_.clear();
  r_->class_components_.resize(kNumComponentClasses);
  auto const threads =
      std::min(static_cast<unsigned>(kNumComponentClasses),
               std::max(1U, std::thread::hardware_concurrency()));
  utl::parallel_for_run(
      kNumComponentClasses,
      [&](std::size_t const i) {
        r_->class_components_[static_cast<std::uint32_t>(i)] =
            compute_class_components(*r_, kAllComponentClasses[i]);
        pt->increment();
      },
      utl::noop_progress_update{}, utl::parallel_error_strategy::QUIT_EXEC,
      threads);
}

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

class_attachment compute_class_attachment(ways::routing const& r,
                                          component_class const cls) {
  constexpr auto const kUnvisited = std::numeric_limits<std::uint32_t>::max();
  constexpr auto const kNoVertex = kUnvisited;

  auto const n_nodes = static_cast<std::uint32_t>(r.node_ways_.size());
  auto const is_passable = [&](node_idx_t const n) {
    return !is_impassable(cls, r.node_properties_[n]);
  };
  auto const is_in_graph = [&](node_idx_t const n) {
    return is_passable(n) &&
           utl::any_of(r.node_ways_[n], [&](way_idx_t const w) {
             return is_accessible(cls, r.way_properties_[w]);
           });
  };

  // Vertices: a node, or - where turn restrictions apply, as the way a node
  // is entered on decides how it can be left - one per way of the node.
  auto const has_turn_restrictions = [&](node_idx_t const n) {
    return cls == component_class::kCar && r.node_is_restricted_[n];
  };
  auto split_begin = hash_map<node_idx_t, std::uint32_t>{};
  auto split_node = std::vector<node_idx_t>{};
  auto split_way_pos = std::vector<way_pos_t>{};
  for (auto i = 0U; i != n_nodes; ++i) {
    auto const n = node_idx_t{i};
    if (!has_turn_restrictions(n) || !is_in_graph(n)) {
      continue;
    }
    split_begin.emplace(
        n, n_nodes + static_cast<std::uint32_t>(split_node.size()));
    for (auto way_pos = way_pos_t{0U}; way_pos != r.node_ways_[n].size();
         ++way_pos) {
      split_node.push_back(n);
      split_way_pos.push_back(way_pos);
    }
  }
  auto const n_vertices =
      n_nodes + static_cast<std::uint32_t>(split_node.size());
  auto const node_of = [&](std::uint32_t const v) {
    return v < n_nodes ? node_idx_t{v} : split_node[v - n_nodes];
  };
  auto const is_vertex = [&](std::uint32_t const v) {
    return v < n_nodes
               ? !has_turn_restrictions(node_idx_t{v}) &&
                     is_in_graph(node_idx_t{v})
               : is_accessible(cls,
                               r.way_properties_
                                   [r.node_ways_[split_node[v - n_nodes]]
                                                [split_way_pos[v - n_nodes]]]);
  };
  auto const is_turn_restricted = [&](node_idx_t const n, way_pos_t const from,
                                      way_pos_t const to) {
    return r.is_restricted<direction::kForward>(n, from, to);
  };

  // Neighbor of n on its way `way_pos` in `way_dir`, if the piece between
  // them can be travelled away from n (is_leaving) / towards n. way_pos_ is
  // set for a neighbor with turn restrictions.
  struct step {
    node_idx_t node_;
    way_pos_t way_pos_;
  };
  auto const get_step = [&](node_idx_t const n, way_pos_t const way_pos,
                            direction const way_dir,
                            bool const is_leaving) -> std::optional<step> {
    auto const way = r.node_ways_[n][way_pos];
    auto const props = r.way_properties_[way];
    if (!is_accessible(cls, props) ||
        !props.is_oneway_direction_allowed(
            is_oneway(cls, props), is_leaving ? way_dir : opposite(way_dir))) {
      return std::nullopt;
    }
    auto const nodes = r.way_nodes_[way];
    auto const pos = r.node_in_way_idx_[n][way_pos];
    if (way_dir == direction::kForward ? pos + 1U == nodes.size() : pos == 0U) {
      return std::nullopt;
    }
    auto const neighbor_pos = static_cast<std::uint16_t>(
        way_dir == direction::kForward ? pos + 1U : pos - 1U);
    auto const neighbor = nodes[neighbor_pos];
    if (!is_passable(neighbor)) {
      return std::nullopt;
    }
    return step{neighbor, has_turn_restrictions(neighbor)
                              ? r.get_way_pos(neighbor, way, neighbor_pos)
                              : way_pos_t{0U}};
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
    if (v >= n_nodes &&
        is_turn_restricted(n, split_way_pos[v - n_nodes], way_pos)) {
      return kNoVertex;
    }
    auto const s = get_step(
        n, way_pos,
        slot % 2U == 0U ? direction::kForward : direction::kBackward, true);
    if (!s.has_value()) {
      return kNoVertex;
    }
    return has_turn_restrictions(s->node_)
               ? split_begin.at(s->node_) + s->way_pos_
               : to_idx(s->node_);
  };
  auto const for_each_source = [&](std::uint32_t const v, auto&& fn) {
    auto const n = node_of(v);
    auto const first = v < n_nodes ? way_pos_t{0U} : split_way_pos[v - n_nodes];
    auto const last = v < n_nodes
                          ? static_cast<way_pos_t>(r.node_ways_[n].size())
                          : static_cast<way_pos_t>(first + 1U);
    for (auto way_pos = first; way_pos != last; ++way_pos) {
      for (auto const way_dir : {direction::kForward, direction::kBackward}) {
        auto const s = get_step(n, way_pos, way_dir, false);
        if (!s.has_value()) {
          continue;
        }
        if (!has_turn_restrictions(s->node_)) {
          fn(to_idx(s->node_));
          continue;
        }
        auto const begin_vertex = split_begin.at(s->node_);
        for (auto from = way_pos_t{0U}; from != r.node_ways_[s->node_].size();
             ++from) {
          if (!is_turn_restricted(s->node_, from, s->way_pos_)) {
            fn(begin_vertex + from);
          }
        }
      }
    }
  };

  // Strongly connected parts (Tarjan). A visited vertex without a part is on
  // the stack.
  struct frame {
    std::uint32_t vertex_, slot_;
  };
  auto index = std::vector<std::uint32_t>(n_vertices, kUnvisited);
  auto low = std::vector<std::uint32_t>(n_vertices);
  auto part = std::vector<std::uint32_t>(n_vertices, kUnvisited);
  auto part_sizes = std::vector<std::uint32_t>{};
  auto stack = std::vector<std::uint32_t>{};
  auto frames = std::vector<frame>{};
  auto next_index = 0U;
  auto const visit = [&](std::uint32_t const v) {
    index[v] = low[v] = next_index++;
    stack.push_back(v);
    frames.push_back({v, 0U});
  };
  for (auto root = 0U; root != n_vertices; ++root) {
    if (index[root] != kUnvisited || !is_vertex(root)) {
      continue;
    }
    visit(root);
    while (!frames.empty()) {
      auto const v = frames.back().vertex_;
      auto has_descended = false;
      while (frames.back().slot_ != n_slots(v)) {
        auto const target = get_target(v, frames.back().slot_++);
        if (target == kNoVertex) {
          continue;
        }
        if (index[target] == kUnvisited) {
          visit(target);
          has_descended = true;
          break;
        }
        if (part[target] == kUnvisited) {
          low[v] = std::min(low[v], index[target]);
        }
      }
      if (has_descended) {
        continue;
      }
      frames.pop_back();
      if (!frames.empty()) {
        low[frames.back().vertex_] =
            std::min(low[frames.back().vertex_], low[v]);
      }
      if (low[v] == index[v]) {
        auto const id = static_cast<std::uint32_t>(part_sizes.size());
        auto size = 0U;
        auto u = kUnvisited;
        do {
          u = stack.back();
          stack.pop_back();
          part[u] = id;
          ++size;
        } while (u != v);
        part_sizes.push_back(size);
      }
    }
  }

  auto a = class_attachment{};
  a.unreachable_.resize(n_nodes);
  a.dead_end_.resize(n_nodes);
  if (part_sizes.empty()) {
    return a;
  }

  auto const largest = static_cast<std::uint32_t>(std::distance(
      begin(part_sizes), std::max_element(begin(part_sizes), end(part_sizes))));
  auto const is_main = [&](std::uint32_t const v) {
    return part[v] != kUnvisited &&
           (part[v] == largest ||
            part_sizes[part[v]] >= class_attachment::kMinMainNetworkNodes);
  };

  for (auto v = n_nodes; v != n_vertices; ++v) {
    if (v == n_nodes ||
        split_node[v - n_nodes] != split_node[v - n_nodes - 1U]) {
      a.split_node_.push_back(split_node[v - n_nodes]);
      a.split_begin_.push_back(v - n_nodes);
    }
  }
  a.split_flags_.resize(n_vertices - n_nodes);

  // Everything the main network reaches (kForward) / that reaches it. A node
  // with several vertices is detached if all of them are.
  auto const mark_detached = [&](direction const dir,
                                 bitvec<node_idx_t>& detached,
                                 std::uint8_t const split_flag) {
    auto is_attached = std::vector<bool>(n_vertices, false);
    auto queue = std::vector<std::uint32_t>{};
    auto const attach = [&](std::uint32_t const v) {
      if (!is_attached[v]) {
        is_attached[v] = true;
        queue.push_back(v);
      }
    };
    for (auto v = 0U; v != n_vertices; ++v) {
      if (is_main(v)) {
        attach(v);
      }
    }
    while (!queue.empty()) {
      auto const v = queue.back();
      queue.pop_back();
      if (dir == direction::kBackward) {
        for_each_source(v, attach);
        continue;
      }
      for (auto slot = 0U; slot != n_slots(v); ++slot) {
        if (auto const target = get_target(v, slot); target != kNoVertex) {
          attach(target);
        }
      }
    }
    for (auto n = 0U; n != n_nodes; ++n) {
      if (part[n] != kUnvisited && !is_attached[n]) {
        detached.set(node_idx_t{n}, true);
      }
    }
    for (auto v = n_nodes; v != n_vertices;) {
      auto const n = split_node[v - n_nodes];
      auto is_any_attached = false;
      auto has_vertex = false;
      for (; v != n_vertices && split_node[v - n_nodes] == n; ++v) {
        has_vertex |= part[v] != kUnvisited;
        is_any_attached |= is_attached[v];
        if (is_attached[v]) {
          a.split_flags_[v - n_nodes] |= split_flag;
        }
      }
      if (has_vertex && !is_any_attached) {
        detached.set(n, true);
      }
    }
  };
  mark_detached(direction::kForward, a.unreachable_,
                class_attachment::kIsReachable);
  mark_detached(direction::kBackward, a.dead_end_,
                class_attachment::kReachesMain);
  return a;
}

bool is_reachable_from_main_network(ways::routing const& r,
                                    component_class const cls,
                                    node_idx_t const n,
                                    way_idx_t const way) {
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

bool reaches_main_network(ways::routing const& r,
                          component_class const cls,
                          node_idx_t const n,
                          way_idx_t const way) {
  auto const* a = r.get_class_attachment(cls);
  if (a == nullptr) {
    return true;
  }
  auto const split = a->get_split(n);
  return split.has_value() ? (a->split_flags_[*split + r.get_way_pos(n, way)] &
                              class_attachment::kReachesMain) != 0U
                           : !a->is_dead_end(n);
}

void ways::build_class_attachment() {
  r_->class_attachment_.clear();
  r_->class_attachment_.resize(kNumComponentClasses);
  utl::parallel_for_run(
      kNumComponentClasses,
      [&](std::size_t const i) {
        r_->class_attachment_[static_cast<std::uint32_t>(i)] =
            compute_class_attachment(*r_, kAllComponentClasses[i]);
      },
      utl::noop_progress_update{}, utl::parallel_error_strategy::QUIT_EXEC,
      std::min(static_cast<unsigned>(kNumComponentClasses),
               std::max(1U, std::thread::hardware_concurrency())));
}

void ways::add_restriction(std::vector<resolved_restriction>& rs) {
  using it_t = std::vector<resolved_restriction>::iterator;
  utl::sort(rs, [](auto&& a, auto&& b) { return a.via_ < b.via_; });
  utl::equal_ranges_linear(
      begin(rs), end(rs), [](auto&& a, auto&& b) { return a.via_ == b.via_; },
      [&](it_t const& lb, it_t const& ub) {
        auto const range = std::span{lb, ub};
        r_->node_restrictions_.resize(to_idx(range.front().via_) + 1U);
        r_->node_is_restricted_.set(range.front().via_, true);

        for (auto const& x : range) {
          if (x.type_ == resolved_restriction::type::kNo) {
            r_->node_restrictions_[x.via_].push_back(restriction{
                r_->get_way_pos(x.via_, x.from_),
                r_->get_way_pos(x.via_, x.to_), x.applies_to_default_,
                x.applies_to_bus_, x.applies_to_hgv_, x.condition_set_});
          } else /* kOnly */ {
            for (auto const [i, from] :
                 utl::enumerate(r_->node_ways_[x.via_])) {
              for (auto const [j, to] :
                   utl::enumerate(r_->node_ways_[x.via_])) {
                if (x.from_ == from && x.to_ != to) {
                  r_->node_restrictions_[x.via_].push_back(restriction{
                      static_cast<way_pos_t>(i), static_cast<way_pos_t>(j),
                      x.applies_to_default_, x.applies_to_bus_,
                      x.applies_to_hgv_, x.condition_set_});
                }
              }
            }
          }
        }
      });
  r_->node_restrictions_.resize(node_to_osm_.size());
}

void ways::compute_big_street_neighbors() {
  struct state {
    hash_set<way_idx_t> done_;
  };

  auto pt = utl::get_active_progress_tracker();

  auto is_orig_big_street = std::vector<bool>(n_ways());
  for (auto const [i, p] : utl::enumerate(r_->way_properties_)) {
    is_orig_big_street[i] = p.is_big_street();
  }

  utl::parallel_for_run_threadlocal<state>(
      n_ways(), [&](state& s, std::size_t const i) {
        auto const way = way_idx_t{i};

        if (is_orig_big_street[to_idx(way)]) {
          pt->update_monotonic(i);
          return;
        }

        s.done_.clear();

        auto const expand = [&](way_idx_t const x, bool const go_further,
                                auto&& recurse) {
          for (auto const& n : r_->way_nodes_[x]) {
            for (auto const& w : r_->node_ways_[n]) {
              if (is_orig_big_street[to_idx(w)]) {
                r_->way_properties_[way].is_big_street_ = true;
                return true;
              }

              if (s.done_.emplace(w).second && go_further) {
                if (recurse(x, false, recurse)) {
                  return true;
                }
              }
            }
          }
          return false;
        };

        s.done_.emplace(way);
        expand(way, true, expand);
        pt->update_monotonic(i);
      });
}

void ways::connect_ways() {
  auto pt = utl::get_active_progress_tracker_or_activate("osr");

  {  // Assign graph node ids to every node with >1 way.
    pt->status("Create graph nodes")
        .in_high(node_way_counter_.size())
        .out_bounds(40, 50);

    auto node_idx = node_idx_t{0U};
    node_way_counter_.for_each_multi([&](std::uint64_t const b_idx) {
      auto const i = osm_node_idx_t{b_idx};
      node_to_osm_.push_back(i);
      ++node_idx;
      pt->update(b_idx);
    });
    r_->node_is_restricted_.resize(to_idx(node_idx));
  }

  // Build edges.
  {
    auto const n_nodes = static_cast<std::size_t>(node_to_osm_.size());
    auto const n_ways = static_cast<std::size_t>(way_osm_nodes_.size());

    pt->status("Connect ways").in_high(n_ways).out_bounds(50, 71);

    // Phase 1: Count number of ways per node (if way visits *N -> counted *N).
    // Phase 2: Reserve node_ways_ / node_in_way_idx_ / node_turn_bearings_
    //          and reset counts to 0.
    // Phase 3: Fill node_ways_ / node_in_way_idx_ / node_turn_bearings_ =
    //          transpose of way_nodes_ / way_bearings.
    //          -> count becomes a fill cursor per node
    auto count = std::vector<std::atomic<std::uint32_t>>(n_nodes);
    auto way_bearings = vecvec<way_idx_t, turn_bearing>{};

    struct way_edges {
      std::vector<node_idx_t> nodes_;
      std::vector<turn_bearing> bearings_;
      std::vector<std::uint16_t> dists_;
      std::vector<routing::long_distance> long_dists_;
    };

    constexpr auto kConnectChunkSize = std::size_t{1024U};
    auto const n_chunks = (n_ways + kConnectChunkSize - 1U) / kConnectChunkSize;
    utl::parallel_ordered_collect_threadlocal<char>(
        n_chunks,
        [&](char&, std::size_t const chunk) {
          auto const chunk_begin = chunk * kConnectChunkSize;
          auto const chunk_end =
              std::min(chunk_begin + kConnectChunkSize, n_ways);
          auto out = std::vector<way_edges>{};
          out.reserve(chunk_end - chunk_begin);
          for (auto way = chunk_begin; way != chunk_end; ++way) {
            auto const way_idx = way_idx_t{way};
            auto c = way_edges{};
            auto pred_pos = std::make_optional<point>();
            auto from = node_idx_t::invalid();
            auto distance = 0.0;
            auto i = std::uint16_t{0U};
            auto const polyline = way_polylines_[way_idx];
            for (auto const [poly_idx, osm_node_idx] :
                 utl::enumerate(way_osm_nodes_[way_idx])) {
              auto const pos = polyline[poly_idx];
              if (pred_pos.has_value()) {
                distance += geo::distance(pos, *pred_pos);
              }

              if (node_way_counter_.is_multi(to_idx(osm_node_idx))) {
                auto const to = get_node_idx(osm_node_idx);
                auto const rank =
                    count[to_idx(to)].fetch_add(1U, std::memory_order_relaxed);
                if (rank >= kMaxWaysPerNode) {
                  pred_pos = pos;
                  continue;
                }

                c.nodes_.push_back(to);
                c.bearings_.push_back(
                    {.to_prev_ = get_prev_bearing(polyline, poly_idx),
                     .to_next_ = get_next_bearing(polyline, poly_idx)});

                if (from != node_idx_t::invalid()) {
                  auto const dist =
                      static_cast<distance_t>(std::round(distance));
                  if (dist < std::numeric_limits<std::uint16_t>::max()) {
                    c.dists_.push_back(static_cast<std::uint16_t>(dist));
                  } else {
                    c.long_dists_.push_back(routing::long_distance{
                        .way_ = way_idx,
                        .node_ = static_cast<std::uint16_t>(i - 1U),
                        .distance_ = dist});
                    c.dists_.push_back(
                        std::numeric_limits<std::uint16_t>::max());
                  }
                }

                distance = 0.0;
                from = to;

                if (i == std::numeric_limits<std::uint16_t>::max()) {
                  fmt::println("error: way {} has too many nodes, truncating",
                               way_osm_idx_[way_idx]);
                  break;
                }

                ++i;
              }

              pred_pos = pos;
            }
            out.push_back(std::move(c));
          }
          return out;
        },
        [&](std::size_t, std::vector<way_edges> const& chunk_out) {
          for (auto const& c : chunk_out) {
            r_->way_nodes_.emplace_back(c.nodes_);
            way_bearings.emplace_back(c.bearings_);
            r_->way_node_dist_.emplace_back(c.dists_);
            for (auto const& x : c.long_dists_) {
              r_->long_way_node_dist_.push_back(x);
            }
          }
        },
        [&](std::size_t) { pt->increment(kConnectChunkSize); });

    utl::sort(r_->long_way_node_dist_);

    pt->status("Connect ways / transpose").in_high(n_ways).out_bounds(71, 74);

    // Reserve node_ways_ / node_in_way_idx_ / node_turn_bearings_ per node.
    for (auto n = std::size_t{0U}; n != n_nodes; ++n) {
      auto const size =
          std::min(count[n].exchange(0U, std::memory_order_relaxed),
                   static_cast<std::uint32_t>(kMaxWaysPerNode));
      r_->node_ways_.add_back_sized(size);
      r_->node_in_way_idx_.add_back_sized(size);
      r_->node_turn_bearings_.add_back_sized(size);
    }

    // Fill node_ways_ / node_in_way_idx_ / node_turn_bearings_ = transpose of
    // way_nodes_ / way_bearings.
    // Threads claims their write slot via the atomic per-node cursor.
    utl::parallel_for_run(
        n_ways,
        [&](std::size_t const way) {
          auto i = std::uint16_t{0U};
          for (auto const [n, bearing] :
               utl::zip(r_->way_nodes_[way_idx_t{way}],
                        way_bearings[way_idx_t{way}])) {
            auto const pos =
                count[to_idx(n)].fetch_add(1U, std::memory_order_relaxed);
            r_->node_ways_[n][pos] = way_idx_t{way};
            r_->node_in_way_idx_[n][pos] = i++;
            r_->node_turn_bearings_[n][pos] = bearing;
          }
        },
        pt->update_fn());
    way_bearings = {};

    // Sort node_ways_ / node_in_way_idx_ / node_turn_bearings_ by
    // (way_idx, node_in_way_idx) for deterministic ordering.
    struct node_way {
      way_idx_t way_;
      std::uint16_t in_way_idx_;
      turn_bearing bearing_;
    };
    pt->status("Connect ways / sort").in_high(n_nodes).out_bounds(74, 75);
    utl::parallel_for_run_threadlocal<std::vector<node_way>>(
        n_nodes,
        [&](std::vector<node_way>& scratch, std::size_t const n) {
          auto ways = r_->node_ways_[node_idx_t{n}];
          auto positions = r_->node_in_way_idx_[node_idx_t{n}];
          auto bearings = r_->node_turn_bearings_[node_idx_t{n}];

          // Copy to scratch + sort.
          scratch.clear();
          for (auto const [w, p, b] : utl::zip(ways, positions, bearings)) {
            scratch.push_back({w, p, b});
          }
          utl::sort(scratch, [](node_way const& a, node_way const& b) {
            return std::tie(a.way_, a.in_way_idx_) <
                   std::tie(b.way_, b.in_way_idx_);
          });

          // Copy back from scratch.
          for (auto const [i, x] : utl::enumerate(scratch)) {
            ways[i] = x.way_;
            positions[i] = x.in_way_idx_;
            bearings[i] = x.bearing_;
          }
        },
        pt->update_fn());
  }

  node_way_counter_ = {};
}

void ways::sync() {
  node_to_osm_.mmap_.sync();
  way_osm_idx_.mmap_.sync();
  way_polylines_.data_.mmap_.sync();
  way_polylines_.bucket_starts_.mmap_.sync();
  way_osm_nodes_.data_.mmap_.sync();
  way_osm_nodes_.bucket_starts_.mmap_.sync();
  strings_.data_.mmap_.sync();
  strings_.bucket_starts_.mmap_.sync();
  way_names_.mmap_.sync();
}

std::optional<std::string_view> ways::get_access_restriction(
    way_idx_t const way) const {
  if (!way_has_conditional_access_no_.test(way)) {
    return std::nullopt;
  }
  auto const it = std::lower_bound(
      begin(way_conditional_access_no_), end(way_conditional_access_no_), way,
      [](auto&& a, auto&& b) { return a.first < b; });
  utl::verify(
      it != end(way_conditional_access_no_) && it->first == way,
      "access restriction for way with access restriction not found way={}",
      way_osm_idx_[way]);
  return strings_[it->second].view();
}

cista::wrapped<ways::routing> ways::routing::read(
    std::filesystem::path const& p) {
  return cista::read<ways::routing>(p / "routing.bin");
}

void ways::routing::write(std::filesystem::path const& p) const {
  return cista::write(p / "routing.bin", *this);
}

}  // namespace osr

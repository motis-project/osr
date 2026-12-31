#include "osr/ways.h"

#include <algorithm>
#include <atomic>
#include <limits>
#include <numeric>
#include <optional>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "date/tz.h"

#include "osr/routing/instructions/meta/visited_junction.h"
#include "osr/routing/instructions/meta/way_segment.h"
#include "osr/types.h"
#include "utl/parallel_for.h"
#include "utl/to_vec.h"
#include "utl/verify.h"

#include "cista/io.h"

#include "osr/platforms.h"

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
      way_instruction_properties_{mm("way_instruction_properties.bin")},
      osm_node_order_{mm("osm_node_order.bin")},
      osm_way_order_{mm("osm_way_order.bin")},
      way_has_conditional_access_no_{
          mm_vec<std::uint64_t>(mm("way_has_conditional_access_no"))},
      way_conditional_access_no_{mm("way_conditional_access_no")},
      elevator_refs_{mm("elevator_refs.bin")} {}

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

void ways::add_restriction(std::vector<resolved_restriction>& rs) {
  using it_t = std::vector<resolved_restriction>::iterator;
  utl::sort(rs, [](auto&& a, auto&& b) { return a.via_ < b.via_; });
  auto node_restrictions = std::vector<restriction>{};
  utl::equal_ranges_linear(
      begin(rs), end(rs), [](auto&& a, auto&& b) { return a.via_ == b.via_; },
      [&](it_t const& lb, it_t const& ub) {
        auto const range = std::span{lb, ub};
        node_restrictions.clear();
        for (auto const& x : range) {
          auto const ways = r_->node_ways_[x.via_];
          if (utl::find(ways, x.from_) == end(ways) ||
              utl::find(ways, x.to_) == end(ways)) {
            continue;  // via node not part of one/both way(s)
          }

          if (x.type_ == resolved_restriction::type::kNo) {
            node_restrictions.push_back(restriction{
                r_->get_way_pos(x.via_, x.from_),
                r_->get_way_pos(x.via_, x.to_), x.applies_to_default_,
                x.applies_to_bus_, x.applies_to_hgv_, x.condition_set_});
          } else /* kOnly */ {
            for (auto const [i, from] :
                 utl::enumerate(r_->node_ways_[x.via_])) {
              for (auto const [j, to] :
                   utl::enumerate(r_->node_ways_[x.via_])) {
                if (x.from_ == from && x.to_ != to) {
                  node_restrictions.push_back(restriction{
                      static_cast<way_pos_t>(i), static_cast<way_pos_t>(j),
                      x.applies_to_default_, x.applies_to_bus_,
                      x.applies_to_hgv_, x.condition_set_});
                }
              }
            }
          }
        }
        r_->node_restrictions_.resize(to_idx(range.front().via_));
        r_->node_restrictions_.emplace_back(node_restrictions);
      });

  r_->node_restrictions_.resize(n_nodes());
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

void ways::morton_sort_ways(platforms* pl) {
  auto pt = utl::get_active_progress_tracker_or_activate("osr");
  pt->status("Order ways").in_high(n_ways()).out_bounds(40, 41);

  // (key, old index): equal keys keep the OSM id order
  auto order = std::vector<std::pair<geo::morton_code_t, way_idx_t>>(n_ways());
  utl::parallel_for_run(
      n_ways(),
      [&](std::size_t const i) {
        auto const way = way_idx_t{i};
        auto const polyline = way_polylines_[way];
        order[i] = {geo::morton_encode(polyline[polyline.size() / 2U]), way};
      },
      pt->update_fn());
  utl::sort(order);

  // Ways were added in OSM id order: the old index is the rank by OSM id.
  osm_way_order_.resize(n_ways());
  for (auto const [i, x] : utl::enumerate(order)) {
    osm_way_order_[to_idx(x.second)] = way_idx_t{i};
  }

  auto const permute = [&](auto& v) {
    auto const old = std::vector(begin(v), end(v));
    for (auto const [i, x] : utl::enumerate(order)) {
      v[way_idx_t{i}] = old[to_idx(x.second)];
    }
  };

  // (way, value) lists, looked up by binary search
  auto const remap = [&](auto& v) {
    for (auto& x : v) {
      x.first = osm_way_order_[to_idx(x.first)];
    }
    utl::sort(v,
              [](auto const& a, auto const& b) { return a.first < b.first; });
  };

  // Rebuilt through temporary files: on Europe both are 8 GB.
  auto const permute_buckets = [&](auto& v) {
    if (order.empty()) {
      return;
    }

    constexpr auto kChunk = std::size_t{1U} << 14U;
    auto const for_each_chunk_parallel = [](std::size_t const n, auto&& f) {
      utl::parallel_for_run((n + kChunk - 1U) / kChunk,
                            [&](std::size_t const c) {
                              f(c * kChunk, std::min(n, (c + 1U) * kChunk));
                            });
    };
    auto const parallel_copy = [&](auto const& from, auto& to) {
      to.resize_uninitialized(from.size());
      for_each_chunk_parallel(
          from.size(), [&](std::size_t const b, std::size_t const e) {
            std::copy(from.begin() + b, from.begin() + e, to.begin() + b);
          });
    };

    {
      auto tmp = std::decay_t<decltype(v)>{
          decltype(v.data_){mm("morton_sort_ways_tmp_data.bin")},
          decltype(v.bucket_starts_){mm("morton_sort_ways_tmp_index.bin")}};
      auto& starts = tmp.bucket_starts_;
      starts.resize_uninitialized(order.size() + 1U);
      starts[0U] = 0U;
      for_each_chunk_parallel(order.size(),
                              [&](std::size_t const b, std::size_t const e) {
                                for (auto i = b; i != e; ++i) {
                                  starts[i + 1U] = v[order[i].second].size();
                                }
                              });
      std::partial_sum(starts.begin(), starts.end(), starts.begin());
      tmp.data_.resize_uninitialized(starts[order.size()]);
      for_each_chunk_parallel(order.size(),
                              [&](std::size_t const b, std::size_t const e) {
                                for (auto i = b; i != e; ++i) {
                                  auto const bucket = v[order[i].second];
                                  std::copy(bucket.begin(), bucket.end(),
                                            tmp.data_.begin() + starts[i]);
                                }
                              });
      parallel_copy(starts, v.bucket_starts_);
      parallel_copy(tmp.data_, v.data_);
    }

    std::filesystem::remove(p_ / "morton_sort_ways_tmp_data.bin");
    std::filesystem::remove(p_ / "morton_sort_ways_tmp_index.bin");
  };

  permute(way_osm_idx_);
  permute(way_names_);
  permute(way_instruction_properties_);
  permute(r_->way_properties_);
  remap(r_->way_hgv_info_);
  remap(r_->way_conditionals_);
  remap(way_conditional_access_no_);
  permute_buckets(way_polylines_);
  permute_buckets(way_osm_nodes_);

  way_has_conditional_access_no_.zero_out();
  for (auto const& [way, _] : way_conditional_access_no_) {
    way_has_conditional_access_no_.set(way, true);
  }

  if (pl != nullptr) {
    for (auto refs : pl->platform_ref_) {
      for (auto& ref : refs) {
        if (is_way(ref)) {
          ref = to_idx(osm_way_order_[ref]);
        }
      }
    }
  }
}

void ways::connect_ways() {
  auto pt = utl::get_active_progress_tracker_or_activate("osr");

  {
    pt->status("Create graph nodes")
        .in_high(way_osm_nodes_.size())
        .out_bounds(40, 50);

    auto osm_ids = std::vector<osm_node_idx_t>{};  // ascending
    node_way_counter_.for_each_multi([&](std::uint64_t const b_idx) {
      osm_ids.emplace_back(osm_node_idx_t{b_idx});
    });

    // (key, rank by OSM id): equal keys keep the OSM id order
    auto const n_nodes = osm_ids.size();
    auto order =
        std::vector<std::pair<geo::morton_code_t, std::uint32_t>>(n_nodes);
    for (auto const [i, x] : utl::enumerate(order)) {
      x.second = static_cast<std::uint32_t>(i);
    }

    auto visits = std::vector<std::atomic<std::uint32_t>>(n_nodes);
    utl::parallel_for_run(
        way_osm_nodes_.size(),
        [&](std::size_t const way) {
          auto const w = way_idx_t{way};
          for (auto const [osm_node_idx, pos] :
               utl::zip(way_osm_nodes_[w], way_polylines_[w])) {
            if (node_way_counter_.is_multi(to_idx(osm_node_idx))) {
              auto const rank = static_cast<std::uint32_t>(
                  std::lower_bound(begin(osm_ids), end(osm_ids), osm_node_idx) -
                  begin(osm_ids));
              if (visits[rank].fetch_add(1U, std::memory_order_relaxed) == 0U) {
                order[rank].first = geo::morton_encode(pos);
              }
            }
          }
        },
        pt->update_fn());
    utl::sort(order);

    osm_node_order_.resize(osm_ids.size());
    for (auto const& [_, rank] : order) {
      osm_node_order_[rank] = node_idx_t{node_to_osm_.size()};
      node_to_osm_.push_back(osm_ids[rank]);
    }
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
    }
    r_->node_in_way_idx_.resize(r_->node_ways_.data_.size());
    r_->node_turn_bearings_.resize(r_->node_ways_.data_.size());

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
            r_->get_node_in_way_idx(n)[pos] = i++;
            r_->get_node_turn_bearings(n)[pos] = bearing;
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
          auto positions = r_->get_node_in_way_idx(node_idx_t{n});
          auto bearings = r_->get_node_turn_bearings(node_idx_t{n});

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
  way_instruction_properties_.mmap_.sync();
  osm_node_order_.mmap_.sync();
  osm_way_order_.mmap_.sync();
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

std::optional<std::string_view> ways::get_elevator_ref(
    node_idx_t const n) const {
  auto const it =
      std::lower_bound(begin(elevator_refs_), end(elevator_refs_), n,
                       [](auto&& a, auto&& b) { return a.first < b; });
  return it != end(elevator_refs_) && it->first == n
             ? std::optional{strings_[it->second].view()}
             : std::nullopt;
}

cista::wrapped<ways::routing> ways::routing::read(
    std::filesystem::path const& p) {
  return cista::read<ways::routing>(p / "routing.bin");
}

void ways::routing::write(std::filesystem::path const& p) const {
  return cista::write(p / "routing.bin", *this);
}

std::optional<way_segment> ways::make_segment(way_idx_t const way_idx,
                                              osm_node_idx_t const from,
                                              osm_node_idx_t const to,
                                              direction const dir) const {
  if (static_cast<size_t>(to_idx(way_idx)) >= way_osm_nodes_.size()) {
    return std::nullopt;
  }

  const auto& osm_nodes = way_osm_nodes_[way_idx];
  const auto is_forward = dir == direction::kForward;

  const auto first_it = std::ranges::find(osm_nodes, is_forward ? from : to);
  if (first_it == osm_nodes.end()) {
    return std::nullopt;
  }

  const auto second_it =
      std::find(first_it, osm_nodes.end(), is_forward ? to : from);
  if (second_it == osm_nodes.end()) {
    return std::nullopt;
  }

  auto const first_idx =
      static_cast<std::uint16_t>(std::distance(osm_nodes.begin(), first_it));
  auto const second_idx =
      static_cast<std::uint16_t>(std::distance(osm_nodes.begin(), second_it));

  return way_segment(way_idx, is_forward ? first_idx : second_idx,
                     is_forward ? second_idx : first_idx);
}

std::optional<way_segment> ways::make_segment(
    way_idx_t const way_idx,
    osm_node_idx_t const from,
    direction const dir,
    distance_t const min_distance) const {
  const auto osm_nodes = way_osm_nodes_[way_idx];
  const auto is_search_forward = dir == direction::kForward;

  auto it = [&] {
    if (is_search_forward) {
      return std::find(osm_nodes.begin(), osm_nodes.end(), from);
    }

    auto rit = std::find(osm_nodes.rbegin(), osm_nodes.rend(), from);
    return rit == osm_nodes.rend() ? osm_nodes.end() : std::prev(rit.base());
  }();

  if (it == osm_nodes.end()) {
    return std::nullopt;
  }

  const auto from_node_idx =
      static_cast<std::uint16_t>(std::distance(osm_nodes.begin(), it));

  if ((is_search_forward && from_node_idx + 1U < osm_nodes.size()) ||
      (!is_search_forward && from_node_idx > 0)) {
    const auto to_node_idx = get_next_osm_way_node_idx_or_last(
        way_idx, from_node_idx, dir, min_distance);
    if (to_node_idx != from_node_idx) {
      return way_segment(way_idx, from_node_idx, to_node_idx);
    }
  }

  return std::nullopt;
}

std::uint16_t ways::get_next_osm_way_node_idx_or_last(
    way_idx_t const way_idx,
    std::uint16_t const node_idx,
    direction const dir,
    distance_t const min_distance = 10) const {
  const auto polyline = way_polylines_[way_idx];

  if (polyline.size() <= 1) {
    return 0;
  }

  if (dir == direction::kForward) {
    double accumulated_dist = 0.0;
    for (std::size_t i = node_idx + 1; i < polyline.size(); ++i) {
      accumulated_dist += geo::distance(polyline[i - 1], polyline[i]);
      if (accumulated_dist >= min_distance) {
        return static_cast<std::uint16_t>(i);
      }
    }
    return static_cast<std::uint16_t>(polyline.size() - 1);
  } else {
    double accumulated_dist = 0.0;
    for (int i = static_cast<int>(node_idx) - 1; i >= 0; --i) {
      accumulated_dist +=
          geo::distance(polyline[static_cast<std::size_t>(i + 1)],
                        polyline[static_cast<std::size_t>(i)]);
      if (accumulated_dist >= min_distance) {
        return static_cast<std::uint16_t>(i);
      }
    }
    return 0;
  }
}

}  // namespace osr

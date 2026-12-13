#include "osr/extract/area_ways.h"

#include <algorithm>
#include <array>
#include <limits>
#include <mutex>
#include <ranges>
#include <tuple>

#include "geo/latlng.h"

#include "utl/erase_duplicates.h"
#include "utl/parallel_for.h"

#include "osr/extract/area_box.h"
#include "osr/extract/point_in_polygon.h"
#include "osr/ways.h"

namespace osr {

// Entries that are not on the outline: nodes of walkable ways strictly inside
// an area. A walker can leave the way there and cross the area freely.
//
// Every node of a walkable way that lies inside the area (on its level) is
// an entry: a footway that crosses the area can be left anywhere, e.g.
// towards an exit on the side. Nodes on an outline segment that are not
// outline nodes are not mapped as connected to the area. Where a way crosses
// the outline without a common node, nothing is connected either - but if it
// ends inside, its end is an entry like any other.
//
// What lies inside the outline on the map is not necessarily on the area:
// ways on another level, in a tunnel or on a bridge are skipped. Steps, ramps
// and elevators connect levels: their nodes inside the area are entries on
// any level, except where a way on another level joins them (the other end).
// Elevator nodes on any way are entries.
//
// One r-tree lookup per way with the bounding boxes of all areas, then the
// exact point-in-polygon test for the nodes of the few ways that are close to
// an area.
area_ways::interior area_ways::find_interior(
    std::vector<bool> const& is_outline) const {
  auto const n_way_areas = way_areas_.size();
  auto const n_areas = n_way_areas + relation_areas_.size();
  auto result = interior{};
  if (n_areas == 0U) {
    return result;
  }

  // Areas that can have interior entries, with level and bounding box.
  struct indexed_area {
    point_box box_;
    level_t level_;
  };
  auto areas = std::vector<indexed_area>(n_areas);
  auto index = box_index{};
  for (auto i = std::size_t{0U}; i != n_areas; ++i) {
    auto& a = areas[i];
    auto p = way_properties{};
    if (i < n_way_areas) {
      auto const way = way_areas_[i];
      p = w_.r_->way_properties_[way];
      if (is_off_ground(way)) {
        continue;
      }
      a.box_ = point_box::of(w_.way_polylines_[way]);
    } else {
      auto const& rel = relation_areas_[i - n_way_areas];
      p = rel.p_;
      if (rel.off_ground_ || rel.rings_.empty()) {
        continue;
      }
      a.box_ = point_box::of(
          rel.rings_.front() |
          std::views::transform([](auto const& x) { return x.second; }));
    }
    a.level_ = ground(p.from_level());
    // Larger areas are skipped by compute_area_ways.
    if (p.from_level_ != p.to_level_ || a.box_.empty() || !a.box_.is_small()) {
      continue;
    }
    index.insert(a.box_, i);
  }

  auto const locate = [&](std::size_t const i, point const p) {
    if (i < n_way_areas) {
      return locate_in_ring(w_.way_polylines_[way_areas_[i]], p);
    } else {
      return locate_in_rings(relation_areas_[i - n_way_areas].rings_, p,
                             [](auto const& x) { return x.second; });
    }
  };

  auto const is_elevator_node = [&](osm_node_idx_t const n) {
    return std::ranges::binary_search(elevator_nodes_, n);
  };
  auto const is_walkable = [&](way_properties const& p) {
    return p.is_foot_accessible() || p.is_bike_accessible();
  };
  auto const search = [&](auto const& polyline, std::vector<std::size_t>& out) {
    index.find(point_box::of(polyline), out);
  };

  // Steps and ramps connect levels: their nodes inside an area are entries
  // whatever their level - except where a way on another level (or off the
  // ground) joins them. That is the other end, e.g. the bottom of steps that
  // lead down into a tunnel, which is inside of the area on the map only.
  // Levels of the other ways at the nodes of steps and ramps close to an
  // area (bit 63: off the ground):
  constexpr auto kOffGroundBit = level_bits_t{1U} << 63U;
  auto connector_nodes = hash_map<osm_node_idx_t, level_bits_t>{};
  {
    auto nearby = std::vector<std::size_t>{};
    for (auto way = way_idx_t{0U}; way != w_.n_ways(); ++way) {
      if (!is_connector(way) || !is_walkable(w_.r_->way_properties_[way])) {
        continue;
      }
      search(w_.way_polylines_[way], nearby);
      if (!nearby.empty()) {
        for (auto const n : w_.way_osm_nodes_[way]) {
          connector_nodes.emplace(n, level_bits_t{0U});
        }
      }
    }
  }
  if (!connector_nodes.empty()) {
    struct levels_scratch {
      std::vector<std::pair<osm_node_idx_t, level_bits_t>> levels_;
    };
    auto levels = std::vector<std::pair<osm_node_idx_t, level_bits_t>>{};
    auto levels_mutex = std::mutex{};
    utl::parallel_for_run_threadlocal<levels_scratch>(
        w_.n_ways(), [&](levels_scratch& s, std::size_t const idx) {
          auto const way = way_idx_t{static_cast<way_idx_t::value_t>(idx)};
          auto const p = w_.r_->way_properties_[way];
          if (is_connector(way) || !is_walkable(p)) {
            return;
          }
          auto const bits =
              is_off_ground(way)
                  ? kOffGroundBit
                  : (level_bits_t{1U} << to_idx(ground(p.from_level()))) |
                        (level_bits_t{1U} << to_idx(ground(p.to_level())));
          s.levels_.clear();
          for (auto const n : w_.way_osm_nodes_[way]) {
            if (connector_nodes.contains(n)) {
              s.levels_.emplace_back(n, bits);
            }
          }
          if (!s.levels_.empty()) {
            auto const lock = std::scoped_lock{levels_mutex};
            levels.insert(end(levels), begin(s.levels_), end(s.levels_));
          }
        });
    for (auto const& [n, bits] : levels) {
      connector_nodes[n] |= bits;
    }
  }

  struct scratch {
    std::vector<std::size_t> areas_;
    std::vector<point_location> location_;
    std::vector<bool> is_entry_;
    std::vector<interior::entry> entries_;
    std::vector<interior::link> links_;
  };
  auto mutex = std::mutex{};
  utl::parallel_for_run_threadlocal<scratch>(
      w_.n_ways(), [&](scratch& s, std::size_t const idx) {
        auto const way = way_idx_t{static_cast<way_idx_t::value_t>(idx)};
        auto const p = w_.r_->way_properties_[way];
        if (is_outline[idx] || !is_walkable(p)) {
          return;
        }

        // On the area: all nodes inside on the level of the area. Steps,
        // ramps, elevators: see above. Other ways (tunnels, other levels):
        // only elevator nodes.
        auto const nodes = w_.way_osm_nodes_[way];
        auto const connector = is_connector(way);
        auto const on_area =
            !connector && !is_off_ground(way) && p.from_level_ == p.to_level_;
        if (!on_area && !connector &&
            std::ranges::none_of(nodes, is_elevator_node)) {
          return;
        }

        auto const polyline = w_.way_polylines_[way];
        if (polyline.size() < 2U) {
          return;
        }
        search(polyline, s.areas_);
        if (s.areas_.empty()) {
          return;
        }

        auto const n = polyline.size();
        s.entries_.clear();
        s.links_.clear();
        for (auto const i : s.areas_) {
          auto const& a = areas[i];
          if (on_area && a.level_ != ground(p.from_level())) {
            continue;
          }

          auto any = false;
          s.location_.assign(n, point_location::kOutside);
          s.is_entry_.assign(n, false);
          for (auto j = 0U; j != n; ++j) {
            auto const pos = point{polyline[j]};
            if (!a.box_.contains(pos)) {
              continue;
            }
            s.location_[j] = locate(i, pos);
            if (s.location_[j] != point_location::kInside) {
              continue;
            }
            auto is_entry = false;
            if (on_area) {
              is_entry = true;
            } else if (p.is_elevator() || is_elevator_node(nodes[j])) {
              is_entry = true;
            } else if (connector) {
              auto const it = connector_nodes.find(nodes[j]);
              auto const own = level_bits_t{1U} << to_idx(a.level_);
              is_entry =
                  it == end(connector_nodes) || (it->second & ~own) == 0U;
            }
            s.is_entry_[j] = is_entry;
            any = any || is_entry;
          }
          if (!any) {
            continue;
          }

          // The way connects each entry to the previous and next entry on
          // it, there is no need to generate a way for these pairs. Nodes on
          // the outline can be entries as well (if they are outline nodes).
          // Not for steps and ramps: they do not replace a flat way.
          auto last = n;
          auto length = 0.0;
          for (auto j = 0U; j != n; ++j) {
            if (j != 0U) {
              length += geo::distance(point{polyline[j - 1U]}.as_latlng(),
                                      point{polyline[j]}.as_latlng());
            }
            if (s.is_entry_[j]) {
              s.entries_.push_back({static_cast<std::uint32_t>(i), nodes[j],
                                    point{polyline[j]}});
            } else if (s.location_[j] != point_location::kBoundary) {
              continue;
            }
            if (on_area && last != n && (s.is_entry_[last] || s.is_entry_[j]) &&
                nodes[last] != nodes[j] && p.is_foot_accessible()) {
              s.links_.push_back({static_cast<std::uint32_t>(i),
                                  std::min(nodes[last], nodes[j]),
                                  std::max(nodes[last], nodes[j]), length});
            }
            last = j;
            length = 0.0;
          }
        }

        if (!s.entries_.empty()) {
          auto const lock = std::scoped_lock{mutex};
          result.entries_.insert(end(result.entries_), begin(s.entries_),
                                 end(s.entries_));
          result.links_.insert(end(result.links_), begin(s.links_),
                               end(s.links_));
        }
      });

  // Deterministic order, independent of the threads. A node is found once
  // for every way it is on.
  auto const key = [](interior::entry const& x) {
    return std::tuple{x.area_, x.node_};
  };
  utl::erase_duplicates(
      result.entries_,
      [&](auto const& a, auto const& b) { return key(a) < key(b); },
      [&](auto const& a, auto const& b) { return key(a) == key(b); });
  std::ranges::sort(result.links_, {}, [](interior::link const& x) {
    return std::tuple{x.area_, x.from_, x.to_, x.length_};
  });
  return result;
}

}  // namespace osr

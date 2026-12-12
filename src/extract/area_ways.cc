#include "osr/extract/area_ways.h"

#include <cstring>
#include <algorithm>
#include <ranges>

#include "fmt/format.h"

#include "utl/parallel_for.h"

#include "osr/extract/area_merge.h"
#include "osr/extract/point_in_polygon.h"
#include "osr/ways.h"

namespace osr {

namespace {

osm_way_idx_t to_area_way_idx(std::uint64_t const encoded_origin,
                              bool const from_relation) {
  constexpr auto kIdMask = kAreaWayNegativeIdBit - 1U;
  return osm_way_idx_t{
      kAreaWayBit | (from_relation ? kAreaWayFromRelationBit : 0U) |
      (is_negative_encoded_osm_id(encoded_origin) ? kAreaWayNegativeIdBit
                                                  : 0U) |
      (encoded_origin & kIdMask)};
}

// A way crossing an area is walked (or cycled) in any direction: it keeps
// the access and the level of the area, everything that describes the
// outline as a street (oneway, steps, vehicle access, ...) does not apply.
way_properties to_area_way_properties(way_properties const& area) {
  auto p = way_properties{};
  p.is_foot_accessible_ = area.is_foot_accessible_;
  p.is_bike_accessible_ = area.is_bike_accessible_;
  p.motor_vehicle_no_ = area.motor_vehicle_no_;
  p.from_level_ = area.from_level_;
  p.to_level_ = area.to_level_;
  return p;
}

// Areas are only merged if the generated ways get the same properties from
// each of them (see to_area_way_properties): a way crossing the union must
// not open one area for a profile that only the other one allows (or drop it
// where it was allowed). This includes the levels. Not compared:
// motor_vehicle_no_, which only changes the costs (the generated ways get it
// if all merged areas have it).
std::uint64_t to_merge_class(way_properties const& area) {
  return (area.is_foot_accessible_ ? 1U : 0U) |
         (area.is_bike_accessible_ ? 2U : 0U) |
         (std::uint64_t{area.from_level_} << 8U) |
         (std::uint64_t{area.to_level_} << 16U);
}

std::pair<osm_node_idx_t, osm_node_idx_t> make_segment(osm_node_idx_t const a,
                                                       osm_node_idx_t const b) {
  return {std::min(a, b), std::max(a, b)};
}

// An area as collected from OSM.
struct input {
  osm_way_idx_t id_;
  way_properties p_;
  string_idx_t name_;
  bool mixed_levels_;
  std::int8_t layer_;
};

// The result for one area (or one group of merged areas).
struct generated {
  osm_way_idx_t id_;
  way_properties p_;
  string_idx_t name_;
  bool mixed_levels_{false};
  std::int8_t layer_{0};
  std::uint32_t n_holes_{0U}, n_lines_{0U};
  area_routing_status status_{area_routing_status::kOk};
  std::uint32_t n_interior_entries_{0U};
  std::vector<area_ways::ring> ways_;
  std::vector<std::uint64_t> junctions_;  // vertex ids, sorted
};

// What is processed at once: one area or a group of merged areas. A group
// that turns out to be too large is processed as separate areas.
struct unit {
  std::vector<generated> out_;
  bool split_{false};
};

// How the nodes of the area outlines are used.
struct node_use {
  // Saturating: only small numbers matter.
  static void inc(std::uint8_t& x) {
    x = static_cast<std::uint8_t>(std::min(254, x + 1));
  }

  // Number of area outlines the node is part of.
  std::uint8_t outline_{0U};
  // Number of other walkable ways: these make a node an entry. Nodes that
  // are only shared between outlines are not entries: adjacent areas are
  // connected through their outlines.
  std::uint8_t other_{0U};
  // Number of generated ways ending at the node.
  std::uint8_t generated_{0U};
};

}  // namespace

// The steps of area_ways::build.
struct area_builder {
  explicit area_builder(area_ways& aw) : aw_{aw}, w_{aw.w_} {}

  area_ways::stats run() {
    count_outline_use();
    find_interior_entries();
    index_obstacles();
    count_other_ways();
    collect_areas();
    merge();
    process();
    append_ways();
    return s_;
  }

  bool is_entry(osm_node_idx_t const n) const {
    auto const it = use_.find(n);
    return it != end(use_) && it->second.other_ != 0U;
  }

  bool is_blocked(osm_node_idx_t const n) const {
    return std::ranges::binary_search(aw_.blocked_nodes_, n);
  }

  area::vertex to_vertex(osm_node_idx_t const n, point const pos) const {
    return {.id_ = to_idx(n),
            .pos_ = pos,
            .entry_ = is_entry(n),
            .blocked_ = is_blocked(n)};
  }

  void count_outline_use() {
    is_outline_.resize(w_.n_ways());
    auto const add_outline = [&](way_idx_t const way) {
      if (is_outline_[to_idx(way)]) {
        return;
      }
      is_outline_[to_idx(way)] = true;
      auto const nodes = w_.way_osm_nodes_[way];
      auto const closed = nodes.size() > 1U && nodes.front() == nodes.back();
      for (auto i = 0U; i != nodes.size() - (closed ? 1U : 0U); ++i) {
        node_use::inc(use_[nodes[i]].outline_);
      }
    };
    for (auto const way : aw_.way_areas_) {
      add_outline(way);
    }
    for (auto const& rel : aw_.relation_areas_) {
      for (auto const way : rel.member_ways_) {
        add_outline(way);
      }
    }
  }

  // Entries that are not on the outline. In use_ for the node limit, their
  // other ways are counted in count_other_ways.
  void find_interior_entries() {
    std::ranges::sort(aw_.elevator_nodes_);
    interior_ = aw_.find_interior(is_outline_);
    for (auto const& e : interior_.entries_) {
      use_[e.node_];
    }
  }

  // Obstacles in a deterministic order. Their nodes can be entries (building
  // entrances, gates).
  void index_obstacles() {
    auto& obstacles = aw_.obstacles_;
    std::ranges::sort(obstacles, {}, &area_ways::obstacle::id_);
    for (auto i = std::size_t{0U}; i != obstacles.size(); ++i) {
      for (auto const& [n, p] : obstacles[i].nodes_) {
        use_[n];
      }
      obstacle_index_.insert(
          point_box::of(
              obstacles[i].nodes_ |
              std::views::transform([](auto const& x) { return x.second; })),
          i);
    }
  }

  // Walkable ways make the nodes they use entries. A way that cannot be
  // walked on (rails, motorway, ...) and runs along an outline is handled
  // like a barrier: no merging across it.
  void count_other_ways() {
    for (auto way = way_idx_t{0U}; way != w_.n_ways(); ++way) {
      if (is_outline_[to_idx(way)]) {
        continue;
      }
      auto const p = w_.r_->way_properties_[way];
      auto const walkable = p.is_foot_accessible() || p.is_bike_accessible();
      auto prev = osm_node_idx_t::invalid();
      for (auto const n : w_.way_osm_nodes_[way]) {
        auto const it = use_.find(n);
        if (it == end(use_)) {
          prev = osm_node_idx_t::invalid();
          continue;
        }
        if (walkable) {
          node_use::inc(it->second.other_);
        } else if (prev != osm_node_idx_t::invalid()) {
          aw_.barrier_segments_.push_back(make_segment(prev, n));
        }
        prev = n;
      }
    }
    std::ranges::sort(aw_.barrier_segments_);
    std::ranges::sort(aw_.blocked_nodes_);
  }

  // The areas with their entries, in parallel.
  void collect_areas() {
    auto const n_way_areas = aw_.way_areas_.size();
    auto const n_areas = n_way_areas + aw_.relation_areas_.size();
    in_.resize(n_areas);
    areas_.resize(n_areas);
    utl::parallel_for_run(n_areas, [&](std::size_t const i) {
      if (i < n_way_areas) {
        collect_way_area(i);
      } else {
        collect_relation_area(i, aw_.relation_areas_[i - n_way_areas]);
      }

      auto& a = areas_[i];
      auto const idx = static_cast<std::uint32_t>(i);
      for (auto const& e :
           std::ranges::equal_range(interior_.entries_, idx, {},
                                    &area_ways::interior::entry::area_)) {
        a.interior_.push_back(
            {.id_ = to_idx(e.node_), .pos_ = e.pos_, .entry_ = true});
      }
      for (auto const& l : std::ranges::equal_range(
               interior_.links_, idx, {}, &area_ways::interior::link::area_)) {
        a.links_.push_back({to_idx(l.from_), to_idx(l.to_), l.length_});
      }
    });
    s_.n_areas_ = n_areas;
  }

  void collect_way_area(std::size_t const i) {
    auto const way = aw_.way_areas_[i];
    auto const nodes = w_.way_osm_nodes_[way];
    auto const polyline = w_.way_polylines_[way];
    auto& x = in_[i];
    x.id_ = to_area_way_idx(to_idx(w_.way_osm_idx_[way]), false);
    x.p_ = w_.r_->way_properties_[way];
    x.name_ = w_.way_names_[way];
    x.mixed_levels_ = x.p_.from_level_ != x.p_.to_level_;
    x.layer_ = aw_.way_area_layers_[i];

    // Stored ways are closed: skip the repeated first node.
    auto& ring = areas_[i].rings_.emplace_back();
    for (auto j = 0U; j + 1U < nodes.size(); ++j) {
      ring.push_back(to_vertex(nodes[j], polyline[j]));
    }
  }

  void collect_relation_area(std::size_t const i,
                             area_ways::relation_area const& rel) {
    auto& x = in_[i];
    x.id_ = to_area_way_idx(encode_osm_id(rel.id_), true);
    x.p_ = rel.p_;
    x.name_ = string_idx_t::invalid();
    x.layer_ = rel.layer_;
    // Member ways can have their own tags (e.g. steps). A generated way must
    // not connect levels that the outline keeps apart.
    x.mixed_levels_ =
        x.p_.from_level_ != x.p_.to_level_ ||
        std::ranges::any_of(rel.member_ways_, [&](way_idx_t const way) {
          auto const p = w_.r_->way_properties_[way];
          return p.from_level_ != x.p_.from_level_ ||
                 p.to_level_ != x.p_.to_level_;
        });
    for (auto const& r : rel.rings_) {
      auto& ring = areas_[i].rings_.emplace_back();
      for (auto const& [node, pos] : r) {
        ring.push_back(to_vertex(node, pos));
      }
    }
  }

  // Adjacent areas: closed ways and multipolygons alike.
  void merge() {
    auto classes = std::vector<std::uint64_t>(in_.size());
    for (auto i = 0U; i != in_.size(); ++i) {
      classes[i] =
          in_[i].mixed_levels_ ? kNoAreaMerge : to_merge_class(in_[i].p_);
    }
    merged_ = merge_areas(
        areas_, classes,
        {.is_blocked_ = [&](std::uint64_t const a, std::uint64_t const b) {
          return std::ranges::binary_search(
              aw_.barrier_segments_,
              make_segment(osm_node_idx_t{a}, osm_node_idx_t{b}));
        }});
  }

  // Groups first, then the areas that are not part of a group, in parallel.
  void process() {
    auto single = std::vector<std::uint32_t>{};
    for (auto i = 0U; i != in_.size(); ++i) {
      if (merged_.group_[i] == area_merge_result::kNoGroup) {
        single.push_back(i);
      }
    }
    auto const n_groups = merged_.merged_.size();
    units_.resize(n_groups + single.size());
    utl::parallel_for_run(units_.size(), [&](std::size_t const i) {
      if (i < n_groups) {
        process_group(merged_.merged_[i], units_[i]);
      } else {
        process_area(single[i - n_groups], units_[i].out_.emplace_back());
      }
    });

    for (auto i = 0U; i != n_groups; ++i) {
      if (!units_[i].split_) {
        ++s_.n_merged_groups_;
        s_.n_merged_areas_ += merged_.merged_[i].members_.size();
      }
    }
  }

  void process_area(std::uint32_t const i, generated& g) {
    g.id_ = in_[i].id_;
    g.p_ = in_[i].p_;
    g.name_ = in_[i].name_;
    g.mixed_levels_ = in_[i].mixed_levels_;
    g.layer_ = in_[i].layer_;
    if (!g.mixed_levels_) {
      mark_touching(areas_[i]);
      route(areas_[i], g);
    }
  }

  void process_group(merged_area& m, unit& u) {
    // Smallest id, common name of the named areas. The properties that
    // matter are the same for all members (see to_merge_class).
    auto g = generated{};
    g.id_ = in_[m.members_.front()].id_;
    g.p_ = in_[m.members_.front()].p_;
    g.layer_ = in_[m.members_.front()].layer_;
    g.name_ = string_idx_t::invalid();
    auto same_name = true;
    for (auto const i : m.members_) {
      g.id_ = std::min(g.id_, in_[i].id_);
      g.p_.in_route_ = g.p_.in_route_ && in_[i].p_.in_route_;
      g.p_.motor_vehicle_no_ =
          g.p_.motor_vehicle_no_ && in_[i].p_.motor_vehicle_no_;
      if (in_[i].name_ != string_idx_t::invalid()) {
        same_name = same_name && (g.name_ == string_idx_t::invalid() ||
                                  g.name_ == in_[i].name_);
        g.name_ = in_[i].name_;
      }
    }
    if (!same_name) {
      g.name_ = string_idx_t::invalid();
    }

    // Entries inside of the members are inside of the union.
    for (auto const i : m.members_) {
      m.area_.interior_.insert(end(m.area_.interior_),
                               begin(areas_[i].interior_),
                               end(areas_[i].interior_));
      m.area_.links_.insert(end(m.area_.links_), begin(areas_[i].links_),
                            end(areas_[i].links_));
    }
    mark_touching(m.area_);
    route(m.area_, g);
    if (g.status_ == area_routing_status::kTooLarge ||
        g.status_ == area_routing_status::kInvalid) {
      u.split_ = true;
      for (auto const i : m.members_) {
        process_area(i, u.out_.emplace_back());
      }
      return;
    }

    // The removed segments are still part of the outline ways: no need for
    // a generated way that only follows them.
    std::erase_if(g.ways_, [&](area_ways::ring const& way) {
      auto const is_junction = [&](osm_node_idx_t const n) {
        return std::ranges::binary_search(g.junctions_, to_idx(n));
      };
      if (is_junction(way.front().first) || is_junction(way.back().first)) {
        return false;  // the outline does not reach junctions
      }
      for (auto i = 1U; i < way.size(); ++i) {
        auto const a = to_idx(way[i - 1U].first);
        auto const b = to_idx(way[i].first);
        if (!std::ranges::binary_search(
                m.removed_, std::pair{std::min(a, b), std::max(a, b)})) {
          return false;
        }
      }
      return true;
    });
    u.out_.emplace_back(std::move(g));
  }

  // Where two areas only touch in a node, this node is the only way from one
  // into the other: an entry of both. It has to be a routing node: used by
  // two stored outlines (members of a relation are not always stored).
  void mark_touching(area& a) const {
    for (auto& ring : a.rings_) {
      for (auto& v : ring) {
        if (v.entry_ || !std::ranges::binary_search(merged_.touch_, v.id_)) {
          continue;
        }
        auto const it = use_.find(osm_node_idx_t{v.id_});
        v.entry_ = it != end(use_) && it->second.outline_ >= 2U;
      }
    }
  }

  void route(area& a, generated& g) const {
    add_obstacles(a, g);
    auto r = compute_area_ways(a, aw_.opt_);
    if (r.status_ == area_routing_status::kTooLarge && !a.interior_.empty()) {
      // The limits must not cost an area that works without them.
      a.interior_.clear();
      a.links_.clear();
      r = compute_area_ways(a, aw_.opt_);
    }
    g.status_ = r.status_;
    g.n_interior_entries_ = r.n_interior_entries_;
    g.junctions_ = std::move(r.junctions_);
    for (auto i = 0U; i != r.ways_.size(); ++i) {
      auto& out = g.ways_.emplace_back();
      for (auto const& v : r.ways_[i]) {
        auto const& x = get_vertex(a, v);
        out.emplace_back(osm_node_idx_t{x.id_}, x.pos_);
      }
      out.front().first = osm_node_idx_t{r.end_ids_[i].first};
      out.back().first = osm_node_idx_t{r.end_ids_[i].second};
    }
  }

  // Buildings that stand on the area (a node strictly inside, on the level
  // of the area) become holes, barrier segments with an end strictly inside
  // (same level and layer) lines. The outline and the holes of the area
  // decide what is inside: overlapping obstacles are not merged, each blocks
  // on its own.
  void add_obstacles(area& a, generated& g) const {
    a.n_routable_rings_ = a.rings_.size();
    auto const& obstacles = aw_.obstacles_;
    if (obstacles.empty() || a.rings_.empty() || a.rings_.front().empty()) {
      return;
    }
    auto const rings = std::span{a.rings_.data(), a.rings_.size()};
    auto const is_inside = [&](point const p) {
      return locate_in_rings(rings, p, &area::vertex::pos_) ==
             point_location::kInside;
    };
    auto const to_vertex = [&](std::pair<osm_node_idx_t, point> const& x) {
      return this->to_vertex(x.first, x.second);
    };

    auto candidates = std::vector<std::size_t>{};
    obstacle_index_.find(
        point_box::of(a.rings_.front() |
                      std::views::transform(&area::vertex::pos_)),
        candidates);
    std::ranges::sort(candidates);

    auto const level = ground(g.p_.from_level());
    auto holes = std::vector<area::ring>{};
    for (auto const i : candidates) {
      auto const& o = obstacles[i];
      auto const on_level = o.has_level_
                                ? ((o.levels_ >> to_idx(level)) & 1U) != 0U
                                : !o.on_pillars_ && level == level_t{0.F};
      if (!on_level) {
        continue;
      }
      auto const& nodes = o.nodes_;
      if (o.kind_ == area_ways::obstacle::kind::kBuilding) {
        auto const closed =
            nodes.size() > 3U && nodes.front().first == nodes.back().first;
        if (!closed || std::ranges::none_of(nodes, [&](auto const& x) {
              return is_inside(x.second);
            })) {
          continue;
        }
        auto& ring = holes.emplace_back();
        for (auto j = 0U; j + 1U < nodes.size(); ++j) {
          ring.push_back(to_vertex(nodes[j]));
        }
        ++g.n_holes_;
      } else if (o.layer_ == g.layer_) {
        // Runs of segments with at least one end inside.
        auto in = std::vector<bool>(nodes.size());
        for (auto j = 0U; j != nodes.size(); ++j) {
          in[j] = is_inside(nodes[j].second);
        }
        auto line = area::ring{};
        for (auto j = 1U; j < nodes.size(); ++j) {
          if (in[j - 1U] || in[j]) {
            if (line.empty()) {
              line.push_back(to_vertex(nodes[j - 1U]));
            }
            line.push_back(to_vertex(nodes[j]));
          } else if (!line.empty()) {
            a.lines_.push_back(std::move(line));
            line = {};
            ++g.n_lines_;
          }
        }
        if (!line.empty()) {
          a.lines_.push_back(std::move(line));
          ++g.n_lines_;
        }
      }
    }
    for (auto& r : holes) {
      a.rings_.push_back(std::move(r));
    }
  }

  // Appends the generated ways in id order to keep way_osm_idx_ sorted.
  void append_ways() {
    auto out = std::vector<generated const*>{};
    for (auto const& u : units_) {
      for (auto const& g : u.out_) {
        out.push_back(&g);
      }
    }
    std::ranges::stable_sort(out, {}, [](auto const* g) { return g->id_; });

    for (auto const* g : out) {
      if (g->mixed_levels_) {
        ++s_.n_mixed_levels_;
        continue;
      }
      s_.n_interior_entries_ += g->n_interior_entries_;
      s_.n_building_holes_ += g->n_holes_;
      s_.n_barrier_lines_ += g->n_lines_;
      switch (g->status_) {
        case area_routing_status::kNoEntries: ++s_.n_no_entries_; continue;
        case area_routing_status::kTooLarge: ++s_.n_too_large_; continue;
        case area_routing_status::kInvalid: ++s_.n_invalid_; continue;
        case area_routing_status::kOk: break;
      }
      ++s_.n_ok_;
      append_ways(*g);
    }
  }

  void append_ways(generated const& g) {
    auto const p = to_area_way_properties(g.p_);
    auto const is_junction = [&](osm_node_idx_t const n) {
      return std::ranges::binary_search(g.junctions_, to_idx(n));
    };

    // Junctions: new routing nodes, one per vertex id of this area.
    auto junction_ids = hash_map<std::uint64_t, osm_node_idx_t>{};
    auto const to_node = [&](std::pair<osm_node_idx_t, point> const& v) {
      if (!is_junction(v.first)) {
        return v.first;
      }
      auto const [it, added] = junction_ids.emplace(
          to_idx(v.first),
          osm_node_idx_t{kAreaNodeBit | aw_.junctions_.size()});
      if (added) {
        aw_.junctions_.push_back({it->second, v.second, p});
        w_.make_routing_node(it->second);
        ++s_.n_junctions_;
      }
      return it->second;
    };

    // ways::connect_ways drops ways at nodes with more than kMaxWaysPerNode
    // ways - which could hit OSM ways as well. Stay below, with room for
    // two more ways. Junctions have at most max_ways_per_node_ ways.
    constexpr auto kNodeLimitMargin = 2;
    auto const is_full = [&](osm_node_idx_t const n) {
      if (is_junction(n)) {
        return false;
      }
      auto const& x = use_.at(n);
      return x.outline_ + x.other_ + x.generated_ + kNodeLimitMargin >=
             kMaxWaysPerNode;
    };

    auto polyline = std::vector<point>{};
    auto nodes = std::vector<osm_node_idx_t>{};
    for (auto const& way : g.ways_) {
      if (is_full(way.front().first) || is_full(way.back().first)) {
        ++s_.n_over_node_limit_;
        continue;
      }
      for (auto const n : {way.front().first, way.back().first}) {
        if (!is_junction(n)) {
          node_use::inc(use_.at(n).generated_);
        }
      }

      // Only the ends are connected to the routing graph. A bend that is a
      // routing node (e.g. the first node of a closed hole outline) would
      // otherwise become a junction - outside of the per node way limit.
      polyline.clear();
      for (auto const& [n, pos] : way) {
        polyline.push_back(pos);
      }
      nodes.assign(way.size(), osm_node_idx_t::invalid());
      nodes.front() = to_node(way.front());
      nodes.back() = to_node(way.back());
      w_.add_generated_way(g.id_, p, polyline, nodes, g.name_);

      // Entries on the outline are routing nodes already (outline + other
      // way). The end of a way inside the area is not: it was counted once
      // and becomes a routing node now, which only extends its way by one
      // edge.
      w_.make_routing_node(nodes.front());
      w_.make_routing_node(nodes.back());
      ++s_.n_ways_;
    }
  }

  area_ways& aw_;
  ways& w_;
  area_ways::stats s_;

  hash_map<osm_node_idx_t, node_use> use_;
  std::vector<bool> is_outline_;
  area_ways::interior interior_;
  box_index obstacle_index_;

  std::vector<input> in_;
  std::vector<area> areas_;
  area_merge_result merged_;
  std::vector<unit> units_;
};

std::string area_ways::stats::summary() const {
  return fmt::format(
      "{} areas, {} ok, {} without two entries, {} too large, {} invalid, {} "
      "with mixed levels, {} merged groups of {} areas -> {} ways, {} "
      "junctions, {} ways over the node limit; {} entries inside, {} "
      "buildings as holes, {} barrier lines",
      n_areas_, n_ok_, n_no_entries_, n_too_large_, n_invalid_, n_mixed_levels_,
      n_merged_groups_, n_merged_areas_, n_ways_, n_junctions_,
      n_over_node_limit_, n_interior_entries_, n_building_holes_,
      n_barrier_lines_);
}

area_ways::area_ways(ways& w, area_routing_options const& opt)
    : w_{w}, opt_{opt} {}

void area_ways::add_blocked_node(osm_node_idx_t const n) {
  blocked_nodes_.push_back(n);
}

void area_ways::add_elevator_node(osm_node_idx_t const n) {
  elevator_nodes_.push_back(n);
}

void area_ways::add_way(way_idx_t const way, std::int8_t const layer) {
  way_areas_.push_back(way);
  way_area_layers_.push_back(layer);
}

void area_ways::set_off_ground(way_idx_t const way) {
  off_ground_.resize(
      std::max(off_ground_.size(), static_cast<std::size_t>(to_idx(way)) + 1U));
  off_ground_[to_idx(way)] = true;
}

void area_ways::set_connector(way_idx_t const way) {
  connector_.resize(
      std::max(connector_.size(), static_cast<std::size_t>(to_idx(way)) + 1U));
  connector_[to_idx(way)] = true;
}

bool area_ways::is_off_ground(way_idx_t const way) const {
  return to_idx(way) < off_ground_.size() && off_ground_[to_idx(way)];
}

bool area_ways::is_connector(way_idx_t const way) const {
  return to_idx(way) < connector_.size() && connector_[to_idx(way)];
}

void area_ways::add_barrier(std::span<osm_node_idx_t const> const nodes) {
  auto const l = std::scoped_lock{barrier_mutex_};
  for (auto i = 1U; i < nodes.size(); ++i) {
    barrier_segments_.push_back(make_segment(nodes[i - 1U], nodes[i]));
  }
}

void area_ways::add_relation(std::int64_t const relation_id,
                             std::vector<ring> rings,
                             std::vector<way_idx_t> member_ways,
                             way_properties const p,
                             bool const off_ground,
                             std::int8_t const layer) {
  relation_areas_.push_back({relation_id, std::move(rings),
                             std::move(member_ways), p, off_ground, layer});
}

void area_ways::index_areas() {
  auto const insert = [&](point_box const& b) {
    if (!b.empty()) {
      area_index_.insert(b, 0U);
    }
  };
  for (auto const way : way_areas_) {
    insert(point_box::of(w_.way_polylines_[way]));
  }
  for (auto const& rel : relation_areas_) {
    if (!rel.rings_.empty()) {
      insert(point_box::of(
          rel.rings_.front() |
          std::views::transform([](auto const& x) { return x.second; })));
    }
  }
}

bool area_ways::is_near_area(point_box const& b) const {
  return area_index_.intersects(b);
}

void area_ways::add_obstacles(std::vector<obstacle>&& obstacles) {
  auto const l = std::scoped_lock{obstacle_mutex_};
  obstacles_.insert(end(obstacles_), std::make_move_iterator(begin(obstacles)),
                    std::make_move_iterator(end(obstacles)));
}

area_ways::stats area_ways::build() { return area_builder{*this}.run(); }

void area_ways::set_junction_nodes() {
  for (auto const& j : junctions_) {
    auto const n = w_.find_node_idx(j.id_);
    if (!n.has_value()) {
      continue;  // all of its ways were dropped
    }
    auto p = node_properties{};
    std::memset(&p, 0, sizeof(node_properties));
    p.is_foot_accessible_ = j.p_.is_foot_accessible_;
    p.is_bike_accessible_ = j.p_.is_bike_accessible_;
    p.from_level_ = j.p_.from_level_;
    p.to_level_ = j.p_.to_level_;
    w_.r_->node_properties_[*n] = p;
    w_.r_->node_positions_[*n] = j.pos_;
  }
}

}  // namespace osr

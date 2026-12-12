#pragma once

#include <cstdint>
#include <mutex>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "osr/extract/area_geometry.h"
#include "osr/extract/area_routing.h"
#include "osr/point.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

// Collects walkable areas during the extract and adds the ways that cross
// them (see compute_area_ways) to the ways, as if they were mapped in OSM.
//
// The entries of an area are the outline nodes that are also used by a way
// which is not an area outline, and the nodes of walkable ways inside of the
// area. Adjacent areas with the same properties are merged first (see
// merge_areas), buildings standing on an area are holes, barriers are lines
// that cannot be crossed.
//
// Lifecycle, in the order of osr::extract:
//  1. Nodes: add_blocked_node, add_elevator_node.
//  2. Ways: add_way for closed ways that are areas, set_off_ground,
//     set_connector and add_barrier for all ways.
//  3. Assembled multipolygons: add_relation.
//  4. collect_area_obstacles (area_obstacles.h): uses index_areas,
//     is_near_area and add_obstacles.
//  5. build: after all ways are stored, before ways::connect_ways.
//  6. set_junction_nodes: after the node properties are set.
struct area_ways {
  struct stats {
    std::string summary() const;

    std::uint64_t n_areas_{0U};
    std::uint64_t n_ok_{0U};
    std::uint64_t n_no_entries_{0U};
    std::uint64_t n_too_large_{0U};
    std::uint64_t n_invalid_{0U};
    std::uint64_t n_mixed_levels_{0U};
    std::uint64_t n_merged_groups_{0U};
    std::uint64_t n_merged_areas_{0U};
    std::uint64_t n_ways_{0U};
    std::uint64_t n_junctions_{0U};
    // Generated ways that are dropped to stay below kMaxWaysPerNode.
    std::uint64_t n_over_node_limit_{0U};
    std::uint64_t n_interior_entries_{0U};
    std::uint64_t n_building_holes_{0U};
    std::uint64_t n_barrier_lines_{0U};
  };

  using ring = std::vector<std::pair<osm_node_idx_t, point>>;

  // A building or a barrier that may stand on an area (see add_obstacles).
  struct obstacle {
    enum class kind : std::uint8_t { kBuilding, kBarrier };
    osm_way_idx_t id_;
    kind kind_;
    // The levels it is on (level tag), the ground level without.
    level_bits_t levels_;
    bool has_level_;
    // building:min_level > 0 or a high min_height: does not block the ground
    // below, only its own levels.
    bool on_pillars_;
    std::int8_t layer_;
    std::vector<std::pair<osm_node_idx_t, point>> nodes_;
  };

  area_ways(ways&, area_routing_options const&);

  // 1. A node that cannot be walked through (e.g. access=private): the
  // outline does not connect the entries on both sides of it.
  void add_blocked_node(osm_node_idx_t);

  // 1. A node with highway=elevator: an entry of the areas around it,
  // whatever their level.
  void add_elevator_node(osm_node_idx_t);

  // 2. A closed way that is an area. Its outline is the stored way.
  void add_way(way_idx_t, std::int8_t layer);

  // 2. The way is not on the ground (tunnel, bridge, layer): what is inside
  // an area on the map is not on the area then, and the other way round.
  void set_off_ground(way_idx_t);

  // 2. Steps, ramps and elevators connect levels: their nodes inside an area
  // are entries whatever their level (see find_interior).
  void set_connector(way_idx_t);

  // 2. A way that is not stored but must not be crossed (wall, fence, ...):
  // areas are not merged across it. Can be called concurrently.
  void add_barrier(std::span<osm_node_idx_t const>);

  // 3. One outer ring of a multipolygon relation with its holes. Rings are
  // open (first node not repeated). `member_ways` are the stored ways the
  // outline is made of. The generated ways get the properties of the
  // relation.
  void add_relation(std::int64_t relation_id,
                    std::vector<ring> rings,
                    std::vector<way_idx_t> member_ways,
                    way_properties,
                    bool off_ground,
                    std::int8_t layer);

  // 4. After all areas are added: is the box close to an area? Obstacles
  // elsewhere are not needed.
  void index_areas();
  bool is_near_area(point_box const&) const;

  // 4. Buildings and barriers close to areas. Buildings with a node strictly
  // inside an area (on its level) are holes, barrier segments with an end
  // strictly inside (same level and layer) are lines that cannot be crossed.
  // Can be called concurrently.
  void add_obstacles(std::vector<obstacle>&&);
  std::size_t n_obstacles() const { return obstacles_.size(); }

  // 5.
  stats build();

  // 6. Positions and properties of the junctions (see compute_area_ways).
  void set_junction_nodes();

private:
  friend struct area_builder;

  struct relation_area {
    std::int64_t id_;
    std::vector<ring> rings_;
    std::vector<way_idx_t> member_ways_;
    way_properties p_;
    bool off_ground_;
    std::int8_t layer_;
  };

  // Entries that are not on the outline (see find_interior). area_ is the
  // index of the area: way areas first, then the relation areas.
  struct interior {
    struct entry {
      std::uint32_t area_;
      osm_node_idx_t node_;
      point pos_;
    };
    struct link {
      std::uint32_t area_;
      osm_node_idx_t from_, to_;
      double length_;
    };
    std::vector<entry> entries_;  // sorted by area_ and node_, unique
    std::vector<link> links_;  // sorted by area_
  };
  interior find_interior(std::vector<bool> const& is_outline) const;

  bool is_off_ground(way_idx_t) const;
  bool is_connector(way_idx_t) const;

  ways& w_;
  area_routing_options opt_;
  std::vector<way_idx_t> way_areas_;
  std::vector<std::int8_t> way_area_layers_;
  std::vector<relation_area> relation_areas_;

  box_index area_index_;

  std::mutex obstacle_mutex_;
  std::vector<obstacle> obstacles_;
  std::vector<bool> off_ground_;
  std::vector<bool> connector_;
  std::vector<osm_node_idx_t> elevator_nodes_;

  // Segments of barriers, smaller node first.
  std::mutex barrier_mutex_;
  std::vector<std::pair<osm_node_idx_t, osm_node_idx_t>> barrier_segments_;

  std::vector<osm_node_idx_t> blocked_nodes_;

  struct junction {
    osm_node_idx_t id_;
    point pos_;
    way_properties p_;
  };
  std::vector<junction> junctions_;
};

}  // namespace osr

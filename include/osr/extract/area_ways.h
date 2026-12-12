#pragma once

#include <cstdint>
#include <mutex>
#include <span>
#include <string>
#include <utility>
#include <vector>

#include "osr/extract/area_routing.h"
#include "osr/point.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

// Collects walkable areas during the extract and adds the ways that cross
// them (see compute_area_ways) to the ways, as if they were mapped in OSM.
//
// The entries of an area are the outline nodes that are also used by a way
// which is not an area outline. Adjacent areas with the same properties are
// merged first (see merge_areas).
//
// Lifecycle, in the order of osr::extract:
//  1. Nodes: add_blocked_node.
//  2. Ways: add_way for closed ways that are areas, add_barrier for all ways.
//  3. Assembled multipolygons: add_relation.
//  4. build: after all ways are stored, before ways::connect_ways.
//  5. set_junction_nodes: after the node properties are set.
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
  };

  using ring = std::vector<std::pair<osm_node_idx_t, point>>;

  area_ways(ways&, area_routing_options const&);

  // 1. A node that cannot be walked through (e.g. access=private): the
  // outline does not connect the entries on both sides of it.
  void add_blocked_node(osm_node_idx_t);

  // 2. A closed way that is an area. Its outline is the stored way.
  void add_way(way_idx_t);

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
                    way_properties);

  // 4.
  stats build();

  // 5. Positions and properties of the junctions (see compute_area_ways).
  void set_junction_nodes();

private:
  friend struct area_builder;

  struct relation_area {
    std::int64_t id_;
    std::vector<ring> rings_;
    std::vector<way_idx_t> member_ways_;
    way_properties p_;
  };

  ways& w_;
  area_routing_options opt_;
  std::vector<way_idx_t> way_areas_;
  std::vector<relation_area> relation_areas_;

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

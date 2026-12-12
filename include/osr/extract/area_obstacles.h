#pragma once

#include <vector>

#include "osm/hnidx/hybrid_node_index.h"
#include "osm/raw_reader.h"

#include "utl/progress_tracker.h"

#include "osr/extract/area_ways.h"

namespace osr {

// One more pass over the OSM blocks: buildings and barriers that stand close
// to one of the walkable areas, for area_ways::add_obstacles. Call after all
// areas are added (lifecycle step 4).
void collect_area_obstacles(std::vector<osm::buf> const& blocks,
                            osm::hybrid_node_idx const&,
                            area_ways&,
                            utl::progress_tracker_ptr const&);

}  // namespace osr

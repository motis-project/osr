#pragma once

#include <memory>
#include <span>
#include <string>
#include <utility>

#include "geo/latlng.h"

#include "osr/conditional.h"

namespace osm {
struct polygon_area;
}  // namespace osm

namespace osr {

struct ways;

struct osm_areas {
  explicit osm_areas(ways&);
  ~osm_areas();

  osm_areas(osm_areas const&) = delete;
  osm_areas& operator=(osm_areas const&) = delete;

  void add_area(osm::polygon_area const& area,
                std::span<std::pair<std::string, std::string> const> tags);

  // Deferred annotation, called once after all areas were added and all ways
  // are stored (areas are assembled in the same pass that extracts the ways,
  // so they cannot be queried during the pass): sets the low-emission-zone
  // bit on every intersecting way and patches the timezone into the condition
  // sets of all conditional restrictions.
  void annotate_ways();

  conditional_timezone_idx_t get_timezone(geo::latlng const&) const;

  struct impl;
  std::unique_ptr<impl> impl_;
};

}  // namespace osr

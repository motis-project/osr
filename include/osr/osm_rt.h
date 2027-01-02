#pragma once

#include <cstdint>
#include <string_view>

#include "geo/latlng.h"

#include "osr/routing/blocked.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

struct lookup;

struct osm_rt_feed {
  struct tag {
    osm_rt_string_idx_t key_, value_;
  };

  vecvec<osm_rt_string_idx_t, char> strings_;
  vecvec<osm_rt_entity_idx_t, tag> tags_;
  vecvec<osm_rt_entity_idx_t, geo::latlng> geometry_;
};

struct osm_rt_stats {
  std::uint32_t n_entities_{0U};
  std::uint32_t n_closures_{0U};
  std::uint32_t n_unmatched_{0U};
  std::uint32_t n_invalid_conditions_{0U};
  std::uint32_t n_without_timezone_{0U};
};

osm_rt_feed read_osm_rt_feed(std::string_view message);

osm_rt_stats block_roads(ways const&,
                         lookup const&,
                         osm_rt_feed const&,
                         blocked_roads&);

}  // namespace osr

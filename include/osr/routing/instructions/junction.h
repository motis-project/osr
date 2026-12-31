#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "osr/routing/mode.h"
#include "osr/types.h"

namespace osr {

struct ways;

double normalize_angle(double);

struct junction {
  struct leg {
    way_idx_t way_;
    direction dir_;
    double angle_;
    bool can_exit_;
  };

  leg const& exit() const { return legs_[exit_]; }

  way_idx_t from_way_;
  direction from_dir_;
  std::vector<leg> legs_;
  std::size_t exit_;
};

std::optional<junction> get_junction(ways const&,
                                     way_idx_t from_way,
                                     direction from_dir,
                                     node_idx_t,
                                     way_idx_t to_way,
                                     direction to_dir,
                                     mode);

}  // namespace osr

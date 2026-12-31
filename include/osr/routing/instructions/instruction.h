#pragma once

#include <cstdint>
#include <string_view>

#include "osr/types.h"

namespace osr {

struct path;
struct ways;

enum class maneuver : std::uint8_t {
  kNone,
  kDestination,
  kContinue,
  kTurn,
  kStay,
  kRampOn,
  kRampOff,
  kEnterRoundabout,
  kExitRoundabout,
  kStairs,
  kCrossing
};

struct instruction {
  bool operator==(instruction const&) const = default;

  maneuver maneuver_{maneuver::kNone};
  relative_direction direction_{relative_direction::kNone};
  bool is_up_{false};
  std::uint16_t exit_number_{0U};
  string_idx_t street_{string_idx_t::invalid()};
  turn_lanes_idx_t lanes_{turn_lanes_idx_t::invalid()};
  std::uint16_t valid_lanes_{0U};
};

std::string_view to_str(maneuver);
std::string_view to_str(relative_direction);

void annotate_instructions(ways const&, path&);

}  // namespace osr

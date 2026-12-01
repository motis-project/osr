#pragma once

#include <cstdint>

#include <array>

namespace osr {

constexpr auto const kRoadTypeBits = 5U;

// https://wiki.openstreetmap.org/wiki/Key:highway
enum class road_type : std::uint8_t {
  kOther,
  kMotorway,
  kMotorwayLink,
  kTrunk,
  kTrunkLink,
  kPrimary,
  kPrimaryLink,
  kSecondary,
  kSecondaryLink,
  kTertiary,
  kTertiaryLink,
  kUnclassified,
  kResidential,
  kLivingStreet,
  kService,
  kRoad,
  kBusway,
  kTrack,
  kPedestrian,
  kFootway,
  kPath,
  kCycleway,
  kBridleway,
  kSteps,
  kCorridor,
  kPlatform,
  kRailway,
  kFerry,
};

// https://wiki.openstreetmap.org/wiki/Key:junction
enum class junction_type : std::uint8_t {
  kNone,
  kRoundabout,
  kCircular,
};

struct road_class {
  constexpr road_type type() const { return static_cast<road_type>(type_); }
  constexpr junction_type junction() const {
    return static_cast<junction_type>(junction_);
  }
  constexpr bool is_dual_carriageway() const { return dual_carriageway_; }

  std::uint8_t type_ : kRoadTypeBits;
  std::uint8_t junction_ : 2;
  std::uint8_t dual_carriageway_ : 1;
};

static_assert(sizeof(road_class) == 1);

// Cost per meter on a way is 1 + the penalty of its road type.
using road_type_penalties = std::array<double, 1U << kRoadTypeBits>;

}  // namespace osr

#pragma once

#include <cstdint>

#include "osr/road_class.h"

namespace osr::openlr {

// Functional Road Class
enum class frc : std::uint8_t {
  kFrc0,
  kFrc1,
  kFrc2,
  kFrc3,
  kFrc4,
  kFrc5,
  kFrc6,
  kFrc7,
};

// Form of Way
enum class fow : std::uint8_t {
  kUndefined,
  kMotorway,
  kMultipleCarriageway,
  kSingleCarriageway,
  kRoundabout,
  kTrafficSquare,
  kSlipRoad,
  kOther,
};

constexpr frc get_frc(road_class const c) {
  switch (c.type()) {
    case road_type::kMotorway: return frc::kFrc0;
    case road_type::kTrunk:
    case road_type::kMotorwayLink:
    case road_type::kTrunkLink: return frc::kFrc1;
    case road_type::kPrimary:
    case road_type::kPrimaryLink: return frc::kFrc2;
    case road_type::kSecondary:
    case road_type::kSecondaryLink: return frc::kFrc3;
    case road_type::kTertiary:
    case road_type::kTertiaryLink: return frc::kFrc4;
    case road_type::kUnclassified: return frc::kFrc6;
    default: return frc::kFrc7;
  }
}

constexpr fow get_fow(road_class const c) {
  auto const type = c.type();
  if (type == road_type::kRailway) {
    return fow::kUndefined;
  }
  if (type != road_type::kMotorway && c.is_dual_carriageway()) {
    return fow::kMultipleCarriageway;
  }
  switch (c.junction()) {
    case junction_type::kRoundabout: return fow::kRoundabout;
    case junction_type::kCircular: return fow::kTrafficSquare;
    case junction_type::kNone: break;
  }
  switch (type) {
    case road_type::kMotorway: return fow::kMotorway;
    case road_type::kMotorwayLink:
    case road_type::kTrunkLink:
    case road_type::kPrimaryLink:
    case road_type::kSecondaryLink:
    case road_type::kTertiaryLink: return fow::kSlipRoad;
    case road_type::kPedestrian:
    case road_type::kService:
    case road_type::kPath:
    case road_type::kFootway: return fow::kOther;
    default: return fow::kSingleCarriageway;
  }
}

}  // namespace osr::openlr

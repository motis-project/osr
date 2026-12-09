#pragma once

#include <cstddef>
#include <cstdint>

#include <optional>
#include <variant>
#include <vector>

#include "geo/latlng.h"
#include "geo/polyline.h"

#include "osr/openlr/location_reference.h"
#include "osr/road_class.h"
#include "osr/routing/parameters.h"
#include "osr/routing/path.h"
#include "osr/types.h"

namespace osr {
struct lookup;
struct ways;
}  // namespace osr

namespace osr::openlr {

constexpr frc get_frc(road_type const t) {
  switch (t) {
    case road_type::kMotorway: return frc::kFrc0;
    case road_type::kTrunk:
    case road_type::kPrimary:
    case road_type::kMotorwayLink: return frc::kFrc1;
    case road_type::kTrunkLink:
    case road_type::kPrimaryLink:
    case road_type::kSecondary:
    case road_type::kSecondaryLink: return frc::kFrc2;
    case road_type::kTertiary:
    case road_type::kTertiaryLink: return frc::kFrc3;
    case road_type::kUnclassified:
    case road_type::kResidential: return frc::kFrc4;
    case road_type::kLivingStreet:
    case road_type::kService:
    case road_type::kRoad:
    case road_type::kTrack: return frc::kFrc5;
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

struct decoder_config {
  double search_radius_m_{50.0};
  double min_score_{0.3};
  std::size_t max_candidates_per_lrp_{16U};
  double max_bearing_deviation_deg_{45.0};
  double bearing_distance_m_{20.0};
  // Measure bearings at most up to the neighbouring LRP: the LRP's line in
  // the encoder map is never longer than the path to it (short-line rule).
  bool cap_bearing_distance_at_dnp_{true};
  double geo_weight_{0.25};
  double frc_weight_{0.25};
  double fow_weight_{0.25};
  double bearing_weight_{0.25};
  double dnp_tolerance_fraction_{0.10};
  double dnp_tolerance_m_{30.0};
  cost_t candidate_penalty_{600U};
  cost_t dnp_penalty_{1000U};
};

enum class decode_status : std::uint8_t {
  kOk,
  kNoCandidates,  // no candidate line for LRP lrp_idx_
  kNoRoute,  // no route from LRP lrp_idx_ to the next one matches the DNP
  kOffsetsTooLong,  // offsets exceed the decoded path
  kInvalidBoundary,  // closed-line boundary does not return to its start
};

struct decode_quality {
  bool ok() const { return status_ == decode_status::kOk; }

  decode_status status_{decode_status::kOk};
  std::size_t lrp_idx_{0U};

  // 0..1, mean of lrp_scores_ and dnp_scores_
  double score_{1.0};

  // rating of the candidate line per LRP (distance, FRC, FOW, bearing)
  std::vector<double> lrp_scores_{};

  // per LRP pair: 1 within the DNP interval, 0 at the tolerance limit
  std::vector<double> dnp_scores_{};
};

struct decoded_line {
  path path_{};
  decode_quality quality_{};
};

struct decoded_point {
  geo::latlng pos_{};
  std::optional<geo::latlng> access_pos_{};
  side_of_road side_of_road_{side_of_road::kOnRoadOrUnknown};
  orientation orientation_{orientation::kNoOrientationOrUnknown};
  decode_quality quality_{};
};

struct decoded_area {
  std::vector<way_idx_t> affected_ways_{};
  geo::polyline boundary_{};  // closed line only
  decode_quality quality_{};
};

using decoded_location =
    std::variant<decoded_line, decoded_point, decoded_area>;

struct decoder {
  decoded_location decode(location_reference const&) const;
  decoded_line decode(line_reference const&) const;
  decoded_point decode(geo_coordinate_reference const&) const;
  decoded_point decode(point_along_line_reference const&) const;
  decoded_point decode(poi_with_access_point_reference const&) const;
  decoded_area decode(circle_reference const&) const;
  decoded_area decode(rectangle_reference const&) const;
  decoded_area decode(grid_reference const&) const;
  decoded_area decode(polygon_reference const&) const;
  decoded_area decode(closed_line_reference const&) const;

  ways const& w_;
  lookup const& l_;
  search_profile profile_;
  profile_parameters params_;
  decoder_config config_{};
};

}  // namespace osr::openlr

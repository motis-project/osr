#pragma once

#include <cstdint>

#include <array>
#include <optional>
#include <variant>
#include <vector>

#include "osr/elevation_storage.h"
#include "osr/openlr.h"
#include "osr/routing/map_matching.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profile.h"
#include "osr/types.h"

namespace osr {

struct lookup;
struct ways;

namespace openlr {

struct dereference_config {
  double search_radius_m_{50.0};
  double max_dnp_deviation_{0.10};
  double tolerated_dnp_deviation_m_{30.0};
  double min_score_{0.3};
  double max_bearing_deviation_deg_{45.0};
  double geo_weight_{0.25};
  double frc_weight_{0.25};
  double fow_weight_{0.25};
  double bearing_weight_{0.25};
  double bearing_distance_m_{20.0};
  cost_t candidate_penalty_scale_{600U};
  cost_t dnp_penalty_scale_{1000U};
  double lfrc_penalty_per_level_{1.0};
  std::size_t max_candidates_per_lrp_{16U};
  std::array<frc, 8> tolerated_lfrc_{frc::kFrc0, frc::kFrc1, frc::kFrc2,
                                     frc::kFrc3, frc::kFrc4, frc::kFrc5,
                                     frc::kFrc6, frc::kFrc7};
};

enum class dereference_status : std::uint8_t {
  kOk,
  kNoCandidates,  // no candidate line for LRP lrp_idx_
  kNoRoute,  // no route from LRP lrp_idx_ to the next one matches the DNP
  kOffsetsTooLong,  // offsets exceed the matched path
  kInvalidBoundary,  // closed-line boundary does not return to its start
};

struct dereference_quality {
  bool ok() const { return status_ == dereference_status::kOk; }

  dereference_status status_{dereference_status::kOk};
  std::size_t lrp_idx_{0U};

  // 0..1, mean of lrp_scores_ and dnp_scores_
  double score_{1.0};

  // rating of the matched line per LRP (distance, FRC, FOW, bearing)
  std::vector<double> lrp_scores_{};

  // per LRP pair: 1 within the DNP interval, 0 at the tolerance limit
  std::vector<double> dnp_scores_{};
};

struct dereferenced_line {
  matched_route route_{};
  dereference_quality quality_{};
};

struct dereferenced_point {
  geo::latlng pos_{};
  std::optional<geo::latlng> access_pos_{};
  side_of_road side_of_road_{side_of_road::kOnRoadOrUnknown};
  orientation orientation_{orientation::kNoOrientationOrUnknown};
  dereference_quality quality_{};
};

struct dereferenced_area {
  area_location_reference geometry_{};
  std::vector<way_idx_t> affected_ways_{};
  dereference_quality quality_{};
};

using dereferenced_location =
    std::variant<dereferenced_line, dereferenced_point, dereferenced_area>;

dereferenced_line dereference_line(ways const&,
                                   lookup const&,
                                   search_profile,
                                   profile_parameters const&,
                                   line_location_reference const&,
                                   dereference_config const& = {},
                                   bitvec<node_idx_t> const* blocked = nullptr,
                                   elevation_storage const* = nullptr);

dereferenced_point dereference_point(
    ways const&,
    lookup const&,
    search_profile,
    profile_parameters const&,
    point_location_reference const&,
    dereference_config const& = {},
    bitvec<node_idx_t> const* blocked = nullptr,
    elevation_storage const* = nullptr);

dereferenced_area dereference_area(ways const&,
                                   lookup const&,
                                   search_profile,
                                   profile_parameters const&,
                                   area_location_reference const&,
                                   dereference_config const& = {},
                                   bitvec<node_idx_t> const* blocked = nullptr,
                                   elevation_storage const* = nullptr);

dereferenced_location dereference(ways const&,
                                  lookup const&,
                                  search_profile,
                                  profile_parameters const&,
                                  location_reference const&,
                                  dereference_config const& = {},
                                  bitvec<node_idx_t> const* blocked = nullptr,
                                  elevation_storage const* = nullptr);

}  // namespace openlr

}  // namespace osr

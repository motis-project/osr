#ifdef _WIN_32
// Otherwise
// winnt.h(169): fatal error C1189: #error:  "No Target Architecture"
#include <windows.h>
#endif

#include <cstdint>

#include <algorithm>
#include <array>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>
#include "osr/extract/extract.h"

#include "boost/thread/tss.hpp"

#include "fmt/core.h"
#include "fmt/std.h"

#include "utl/enumerate.h"
#include "utl/erase.h"
#include "utl/get_or_create.h"
#include "utl/helpers/algorithm.h"
#include "utl/lookup.h"
#include "utl/parser/arg_parser.h"
#include "utl/progress_tracker.h"
#include "utl/to_vec.h"
#include "utl/verify.h"
#include "utl/zip.h"

#include "osm/hnidx/hybrid_node_index.h"
#include "osm/mp_manager.h"
#include "osm/parse_blocks.h"
#include "osm/raw_reader.h"
#include "osm/read_tags.h"
#include "osm/types.h"

#include "geo/box.h"

#include "osr/elevation_storage.h"
#include "osr/extract/conditional_parser.h"
#include "osr/extract/osm_areas.h"
#include "osr/extract/tag_parser.h"
#include "osr/extract/tags.h"
#include "osr/lookup.h"
#include "osr/platforms.h"
#include "osr/preprocessing/elevation/provider.h"
#include "osr/ways.h"

namespace fs = std::filesystem;
using namespace std::string_view_literals;

namespace osr {

struct osm_restriction {
  bool valid() const {
    return from_ != osm_way_idx_t::invalid() &&
           to_ != osm_way_idx_t::invalid() && via_ != osm_node_idx_t::invalid();
  }

  osm_way_idx_t from_{osm_way_idx_t::invalid()};
  osm_way_idx_t to_{osm_way_idx_t::invalid()};
  osm_node_idx_t via_{osm_node_idx_t::invalid()};
};

struct conditional_turn_restriction {
  resolved_restriction::type type_{};
  std::string_view condition_{};
};

bool is_number(std::string_view s) {
  return !s.empty() &&
         utl::all_of(s, [](char const c) { return std::isdigit(c); });
}

std::optional<resolved_restriction::type> parse_turn_restriction_type(
    std::string_view const value) {
  if (value.starts_with("no"sv)) {
    return resolved_restriction::type::kNo;
  }
  if (value.starts_with("only"sv)) {
    return resolved_restriction::type::kOnly;
  }
  return std::nullopt;
}

std::optional<conditional_turn_restriction> parse_conditional_turn_restriction(
    std::string_view const value) {
  auto const at = value.find('@');
  if (at == std::string_view::npos) {
    return std::nullopt;
  }

  auto const type = parse_turn_restriction_type(trim(value.substr(0U, at)));
  auto const condition = trim(value.substr(at + 1U));
  if (!type.has_value() || condition.empty()) {
    return std::nullopt;
  }
  return conditional_turn_restriction{*type, condition};
}

template <typename T, typename Value>
void set_hgv_info_value(hgv_way_info& info,
                        hgv_info_field const field,
                        T hgv_way_info::* member,
                        std::optional<Value> const value) {
  if (!value.has_value()) {
    return;
  }
  info.fields_ |= to_mask(field);
  info.*member = *value;
}

std::string_view pick_hgv_variant(std::string_view base, std::string_view hgv) {
  return hgv.empty() ? base : hgv;
}

std::optional<access_value> get_access_value(std::string_view value) {
  switch (cista::hash(value)) {
    case cista::hash("yes"): return access_value::kYes;
    case cista::hash("designated"): return access_value::kDesignated;
    case cista::hash("permissive"): return access_value::kPermissive;
    case cista::hash("private"): return access_value::kPrivate;
    case cista::hash("delivery"): return access_value::kDelivery;
    case cista::hash("destination"): return access_value::kDestination;
    case cista::hash("no"): return access_value::kNo;
    case cista::hash("discouraged"): return access_value::kDiscouraged;
    default: return std::nullopt;
  }
}

std::optional<hgv_way_info> get_hgv_way_info(tags const& t) {
  auto info = hgv_way_info{};
  // Zero the padding too (all members default to 0 / kUnknown == 0) so the
  // serialized output is byte-reproducible, matching get_way_properties.
  std::memset(&info, 0, sizeof(info));

  auto const hgv_access = get_access_value(t.hgv_);
  auto const hgv_fwd = get_access_value(t.hgv_forward_);
  auto const hgv_bwd = get_access_value(t.hgv_backward_);

  if (hgv_access.has_value()) {
    info.fields_ |= to_mask(hgv_info_field::kAccessFwd);
    info.hgv_access_fwd_ = static_cast<std::uint8_t>(*hgv_access);
    info.fields_ |= to_mask(hgv_info_field::kAccessBwd);
    info.hgv_access_bwd_ = static_cast<std::uint8_t>(*hgv_access);
  }
  if (hgv_fwd.has_value()) {
    info.fields_ |= to_mask(hgv_info_field::kAccessFwd);
    info.hgv_access_fwd_ = static_cast<std::uint8_t>(*hgv_fwd);
  }
  if (hgv_bwd.has_value()) {
    info.fields_ |= to_mask(hgv_info_field::kAccessBwd);
    info.hgv_access_bwd_ = static_cast<std::uint8_t>(*hgv_bwd);
  }

  set_hgv_info_value(
      info, hgv_info_field::kMaxSpeed, &hgv_way_info::maxspeed_km_h_,
      to_integer<std::uint8_t>(parse_speed_km_h(t.max_speed_hgv_)));
  set_hgv_info_value(
      info, hgv_info_field::kMaxLength, &hgv_way_info::maxlength_cm_,
      to_integer<std::uint16_t>(
          parse_length_m(pick_hgv_variant(t.max_length_, t.max_length_hgv_)),
          100.0));
  set_hgv_info_value(info, hgv_info_field::kMaxWeightRating,
                     &hgv_way_info::maxweightrating_100kg_,
                     to_integer<std::uint16_t>(
                         parse_weight_t(pick_hgv_variant(
                             t.max_weightrating_, t.max_weightrating_hgv_)),
                         10.0));
  set_hgv_info_value(
      info, hgv_info_field::kMaxHeight, &hgv_way_info::maxheight_cm_,
      to_integer<std::uint16_t>(parse_length_m(t.max_height_), 100.0));
  set_hgv_info_value(
      info, hgv_info_field::kMaxWidth, &hgv_way_info::maxwidth_cm_,
      to_integer<std::uint16_t>(parse_length_m(t.max_width_), 100.0));
  set_hgv_info_value(
      info, hgv_info_field::kMaxWeight, &hgv_way_info::maxweight_100kg_,
      to_integer<std::uint16_t>(parse_weight_t(t.max_weight_), 10.0));
  set_hgv_info_value(
      info, hgv_info_field::kMaxAxleLoad, &hgv_way_info::maxaxleload_100kg_,
      to_integer<std::uint16_t>(parse_weight_t(t.max_axle_load_), 10.0));
  set_hgv_info_value(info, hgv_info_field::kMaxAxles, &hgv_way_info::maxaxles_,
                     to_integer<std::uint8_t>(parse_unitless(t.max_axles_)));

  if (auto const hazmat = get_access_value(t.hazmat_); hazmat.has_value()) {
    info.fields_ |= to_mask(hgv_info_field::kHazmat);
    info.hazmat_access_ = static_cast<std::uint8_t>(*hazmat);
  }

  if (auto const hazmat_water = get_access_value(t.hazmat_water_);
      hazmat_water.has_value()) {
    info.fields_ |= to_mask(hgv_info_field::kHazmatWater);
    info.hazmat_water_access_ = static_cast<std::uint8_t>(*hazmat_water);
  }

  if (auto const trailer = get_access_value(t.hgv_trailer_);
      trailer.has_value()) {
    info.fields_ |= to_mask(hgv_info_field::kTrailer);
    info.trailer_access_ = static_cast<std::uint8_t>(*trailer);
  }

  return info.fields_ == 0U ? std::nullopt : std::optional{info};
}

bool is_big_street(tags const& t) {
  switch (cista::hash(t.highway_)) {
    case cista::hash("motorway"):
    case cista::hash("motorway_link"):
    case cista::hash("trunk"):
    case cista::hash("trunk_link"):
    case cista::hash("primary"):
    case cista::hash("primary_link"):
    case cista::hash("secondary"):
    case cista::hash("secondary_link"):
    case cista::hash("tertiary"):
    case cista::hash("tertiary_link"):
    case cista::hash("unclassified"): return true;
    default: return false;
  }
}

speed_limit get_speed_limit(tags const& t) {
  if (auto const speed = parse_speed_km_h(t.max_speed_); speed.has_value()) {
    return get_speed_limit(static_cast<unsigned>(speed.value()));
  } else {
    switch (cista::hash(t.highway_)) {
      case cista::hash("motorway"): return get_speed_limit(100);
      case cista::hash("motorway_link"): return get_speed_limit(45);
      case cista::hash("trunk"): return get_speed_limit(85);
      case cista::hash("trunk_link"): return get_speed_limit(40);
      case cista::hash("primary"):
        return t.name_.empty() ? get_speed_limit(80) : get_speed_limit(40);
      case cista::hash("primary_link"): return get_speed_limit(30);
      case cista::hash("secondary"):
        return t.name_.empty() ? get_speed_limit(80) : get_speed_limit(60);
      case cista::hash("secondary_link"): return get_speed_limit(25);
      case cista::hash("tertiary"):
        return t.name_.empty() ? get_speed_limit(60) : get_speed_limit(40);
      case cista::hash("tertiary_link"): return get_speed_limit(20);
      case cista::hash("unclassified"): return get_speed_limit(40);
      case cista::hash("residential"): return get_speed_limit(20);
      case cista::hash("living_street"): return get_speed_limit(10);
      case cista::hash("service"): return get_speed_limit(20);
      case cista::hash("track"): return get_speed_limit(12);
      case cista::hash("path"): return get_speed_limit(13);
      case cista::hash("bus_guideway"):
      case cista::hash("busway"): return get_speed_limit(50);
      default:
        switch (cista::hash(t.railway_)) {
          case cista::hash("rail"):
          case cista::hash("narrow_gauge"): return get_speed_limit(80);
          case cista::hash("light_rail"): return get_speed_limit(50);
          case cista::hash("subway"): return get_speed_limit(50);
          case cista::hash("tram"): return get_speed_limit(30);
          default: return speed_limit::kmh_10;
        }
    }
  }
}

struct rel_way {
  way_properties p_;
  platform_idx_t pl_{platform_idx_t::invalid()};
};

using rel_ways_t = hash_map<osm_way_idx_t, rel_way>;

std::tuple<level_t, level_t, bool> get_levels(tags const& t) {
  return get_levels(t.has_level_, t.level_bits_);
}

std::pair<road_class, bool> get_road_class(tags const& t) {
  switch (cista::hash(t.highway_)) {
    case cista::hash("motorway"): return {road_class::kMotorway, false};
    case cista::hash("motorway_link"): return {road_class::kMotorway, true};
    case cista::hash("trunk"): return {road_class::kTrunk, false};
    case cista::hash("trunk_link"): return {road_class::kTrunk, true};
    case cista::hash("primary"): return {road_class::kPrimary, false};
    case cista::hash("primary_link"): return {road_class::kPrimary, true};
    case cista::hash("secondary"): return {road_class::kSecondary, false};
    case cista::hash("secondary_link"): return {road_class::kSecondary, true};
    case cista::hash("tertiary"): return {road_class::kTertiary, false};
    case cista::hash("tertiary_link"): return {road_class::kTertiary, true};

    case cista::hash("unclassified"):
    case cista::hash("residential"): return {road_class::kResidential, false};

    case cista::hash("living_street"):
    case cista::hash("pedestrian"):
    case cista::hash("service"):
    case cista::hash("track"):
    case cista::hash("busway"):
    case cista::hash("road"): return {road_class::kService, false};

    case cista::hash("footway"):
    case cista::hash("cycleway"):
    case cista::hash("bridleway"):
    case cista::hash("steps"):
    case cista::hash("corridor"):
    case cista::hash("path"):
    case cista::hash("via_ferrata"): return {road_class::kPath, false};

    default: return {road_class::kOther, false};
  }
}

using turn_lanes_t = std::vector<std::uint8_t>;

std::uint8_t get_turns(std::string_view const lane) {
  using enum relative_direction;

  auto turns = std::uint8_t{0U};
  for (auto const turn : std::views::split(lane, ';')) {
    switch (cista::hash(std::string_view{turn})) {
      case cista::hash("reverse"): turns |= to_turn_lane(kTurnAround); break;
      case cista::hash("sharp_left"): turns |= to_turn_lane(kSharpLeft); break;
      case cista::hash("left"): turns |= to_turn_lane(kLeft); break;
      case cista::hash("slight_left"):
        turns |= to_turn_lane(kSlightLeft);
        break;
      case cista::hash("through"): turns |= to_turn_lane(kStraight); break;
      case cista::hash("slight_right"):
        turns |= to_turn_lane(kSlightRight);
        break;
      case cista::hash("right"): turns |= to_turn_lane(kRight); break;
      case cista::hash("sharp_right"):
        turns |= to_turn_lane(kSharpRight);
        break;
      default: break;
    }
  }
  return turns == 0U ? kThroughLane : turns;
}

bool is_closed_for_cars(std::string_view const key,
                        std::string_view const value) {
  switch (cista::hash(key)) {
    case cista::hash("access:lanes"):
    case cista::hash("vehicle:lanes"):
    case cista::hash("motor_vehicle:lanes"):
      return value == "no" || value == "bus" || value == "psv";
    case cista::hash("bus:lanes"):
    case cista::hash("psv:lanes"):
    case cista::hash("bicycle:lanes"): return value == "designated";
    default: return false;
  }
}

turn_lanes_t get_turn_lanes(tags const& t, std::string_view const suffix) {
  constexpr auto const kClosed = std::uint8_t{0U};

  auto const for_each_tag = [&](auto&& fn) {
    for (auto const& [key, value] : t.lane_tags_) {
      auto const name = key.substr(0U, key.find(":lanes") + 6U);
      if (key.substr(name.size()) == suffix) {
        fn(name,
           utl::to_vec(std::views::split(value, '|'), [](auto const& lane) {
             return std::string_view{lane};
           }));
      }
    }
  };

  auto lanes = turn_lanes_t{};
  for_each_tag([&](std::string_view const key, auto const& values) {
    if (key == "turn:lanes") {
      lanes = utl::to_vec(values, get_turns);
    }
  });
  for_each_tag([&](std::string_view const key, auto const& values) {
    if (values.size() == lanes.size()) {
      for (auto const [lane, value] : utl::zip(lanes, values)) {
        lane = is_closed_for_cars(key, value) ? kClosed : lane;
      }
    }
  });
  utl::erase(lanes, kClosed);
  return lanes;
}

std::array<turn_lanes_t, 2U> get_turn_lanes(tags const& t) {
  if (t.lane_tags_.empty()) {
    return {};
  }

  auto const both_ways = get_turn_lanes(t, ":both_ways");
  auto const is_left = utl::any_of(both_ways, [](std::uint8_t const lane) {
    return (lane & kLeftTurnLanes) != 0U;
  });
  auto const add_both_ways = [&](turn_lanes_t lanes) {
    lanes.insert(is_left ? begin(lanes) : end(lanes), begin(both_ways),
                 end(both_ways));
    return lanes.size() <= kMaxTurnLanes ? lanes : turn_lanes_t{};
  };
  auto const all = get_turn_lanes(t, "");
  return {add_both_ways(all.empty() ? get_turn_lanes(t, ":forward") : all),
          add_both_ways(get_turn_lanes(t, ":backward"))};
}

way_instruction_properties get_way_instruction_properties(tags const& t) {
  auto const [c, is_link] = get_road_class(t);
  auto p = way_instruction_properties{};
  p.road_class_ = c;
  p.is_link_ = is_link;
  p.is_roundabout_ = t.is_roundabout_;
  p.has_incline_ = t.has_incline_;
  return p;
}

bool is_foot_fallback(tags const& t,
                      osm_obj_type const type,
                      way_properties const& p) {
  return !p.is_foot_accessible_ && p.is_bike_accessible_ &&
         !p.has_bike_penalty_ && !p.is_railway_accessible_ &&
         foot_profile::explicit_access_override(t, type) !=
             override::kBlacklist;
}

way_properties get_way_properties(
    tags const& t, osm_obj_type const obj_type = osm_obj_type::kWay) {
  auto const [from, to, _] = get_levels(t);
  auto p = way_properties{};
  std::memset(&p, 0, sizeof(way_properties));
  p.has_bike_penalty_ = is_accessible_with_penalty<bike_profile>(t, obj_type);
  p.is_bike_accessible_ =
      p.has_bike_penalty_ || is_accessible<bike_profile>(t, obj_type);
  p.is_car_accessible_ = is_accessible<car_profile>(t, obj_type);
  p.has_bus_penalty_ = is_accessible_with_penalty<bus_profile>(t, obj_type);
  p.is_bus_accessible_ =
      p.has_bus_penalty_ || is_accessible<bus_profile>(t, obj_type);
  p.has_railway_penalty_ =
      is_accessible_with_penalty<railway_profile>(t, obj_type);
  p.is_railway_accessible_ =
      p.has_railway_penalty_ || is_accessible<railway_profile>(t, obj_type);
  auto const foot_trunk = is_accessible_with_penalty<foot_profile>(t, obj_type);
  p.is_foot_accessible_ =
      foot_trunk || is_accessible<foot_profile>(t, obj_type);
  p.has_foot_penalty_ = foot_trunk || is_foot_fallback(t, obj_type, p);
  p.is_destination_ = t.is_destination_;
  p.is_oneway_car_ = t.oneway_;
  p.is_oneway_bike_ = t.oneway_ && !t.not_oneway_bike_;
  p.is_oneway_bus_psv_ = t.oneway_ && !t.not_oneway_bus_psv_;
  p.is_oneway_reverse_ = t.oneway_reverse_;
  p.is_elevator_ = t.is_elevator_;
  p.is_steps_ = is_steps(t, obj_type);
  p.is_parking_ = t.is_parking_;
  p.speed_limit_ = get_speed_limit(t);
  p.from_level_ = to_idx(from);
  p.to_level_ = to_idx(to);
  p.is_incline_down_ = t.is_incline_down_;
  p.is_platform_ = t.is_platform();
  p.is_ramp_ = t.is_ramp_ || (t.highway_ == "footway"sv && t.has_incline_);
  p.is_sidewalk_separate_ = t.sidewalk_separate_;
  p.motor_vehicle_no_ =
      (t.motor_vehicle_ == "no"sv) || (t.vehicle_ == override::kBlacklist);
  p.has_toll_ = t.toll_;
  p.is_big_street_ = is_big_street(t);
  p.in_route_ = t.is_route_ && t.is_public_transport_route();
  p.is_ferry_accessible_ = is_accessible<ferry_profile>(t, obj_type);
  p.is_detour_ = t.is_detour_route();
  return p;
}

tags without_private_access(tags const& t) {
  auto open = t;
  open.access_ = t.private_access_ ? override::kNone : t.access_;
  open.foot_ = t.foot_ == "private" ? std::string_view{} : t.foot_;
  open.bicycle_ = t.bicycle_ == "private" ? std::string_view{} : t.bicycle_;
  return open;
}

// Blocked only by private access for foot and bike (where blocked at all):
// passable at a high cost.
bool is_private_barrier(tags const& t) {
  auto const foot = is_accessible<foot_profile>(t, osm_obj_type::kNode);
  auto const bike = is_accessible<bike_profile>(t, osm_obj_type::kNode);
  if (foot && bike) {
    return false;
  }
  auto const open = without_private_access(t);
  return (foot || is_accessible<foot_profile>(open, osm_obj_type::kNode)) &&
         (bike || is_accessible<bike_profile>(open, osm_obj_type::kNode));
}

std::pair<node_properties, level_bits_t> get_node_properties(tags const& t) {
  auto const [from, to, is_multi] = get_levels(t);
  auto p = node_properties{};
  std::memset(&p, 0, sizeof(node_properties));
  p.from_level_ = to_idx(from);
  p.is_foot_accessible_ = is_accessible<foot_profile>(t, osm_obj_type::kNode);
  // Wheelchairs pass private barriers at a high cost like foot, unless other
  // tags (e.g. kerb=raised) block them.
  auto const is_private = is_private_barrier(t);
  p.is_wheelchair_accessible_ =
      is_private ? is_accessible<wheelchair_profile>(without_private_access(t),
                                                     osm_obj_type::kNode)
                 : is_accessible<wheelchair_profile>(t, osm_obj_type::kNode);
  p.is_bike_accessible_ = is_accessible<bike_profile>(t, osm_obj_type::kNode);
  p.is_car_accessible_ = is_accessible<car_profile>(t, osm_obj_type::kNode);
  // An explicitly allowed bus passes a private gate without the penalty.
  auto const unpenalized = is_accessible<bus_profile>(t, osm_obj_type::kNode);
  auto const with_penalty =
      is_accessible_with_penalty<bus_profile>(t, osm_obj_type::kNode);
  p.is_bus_accessible_ = unpenalized || with_penalty;
  p.has_bus_penalty_ = !unpenalized && with_penalty;
  p.is_elevator_ = t.is_elevator_;
  p.is_entrance_ = t.is_entrance_;
  p.is_multi_level_ = is_multi;
  p.is_parking_ = t.is_parking_;
  p.is_steps_ = is_steps(t, osm_obj_type::kNode);
  p.to_level_ = to_idx(to);
  p.has_barrier_cost_ = t.is_gate() || is_private;
  return {p, t.level_bits_};
}

struct way_handler {
  using is_transparent = void;

  struct strings_hash {
    using is_transparent = void;

    cista::hash_t operator()(string_idx_t const& x) const {
      return (*this)(((*strings_)[x]).view());
    }

    cista::hash_t operator()(std::string_view x) const {
      return cista::hash(x);
    }

    mm_vecvec<string_idx_t, char, std::uint64_t> const* strings_{nullptr};
  };

  struct strings_equals {
    using is_transparent = void;

    bool operator()(string_idx_t const a, string_idx_t const b) const {
      return a == b;
    }

    bool operator()(std::string_view a, string_idx_t const b) const {
      return a == (*strings_)[b].view();
    }

    mm_vecvec<string_idx_t, char, std::uint64_t> const* strings_{nullptr};
  };

  way_handler(ways& w,
              platforms* platforms,
              rel_ways_t const& rel_ways,
              hash_map<osm_node_idx_t, level_bits_t>& elevator_nodes)
      : w_{w},
        platforms_{platforms},
        rel_ways_{rel_ways},
        elevator_nodes_{elevator_nodes} {
    strings_set_.hash_function().strings_ = &w_.strings_;
    strings_set_.key_eq().strings_ = &w_.strings_;
  }

  struct prepared_way {
    tags t_;
    rel_way const* rel_;
    way_properties p_;
    std::optional<hgv_way_info> hgv_info_;
    way_instruction_properties instruction_properties_;
    std::array<turn_lanes_t, 2U> turn_lanes_;
  };

  std::optional<prepared_way> prepare(osm::way const& w,
                                      osm::tag_range auto&& tag_range) const {
    if (w.nodes().size() < 2U) {
      return std::nullopt;
    }

    auto const it = rel_ways_.find(to_osm_way_idx(w.id_));
    auto t = tags{osm_obj_type::kWay, tag_range};

    if (t.is_elevator_ && !w.ends_have_same_id()) {
      return std::nullopt;  // way elevators have to be loops
    }

    if (!t.is_elevator_ &&  // elevators tagged as building would be landuse
        !t.is_parking_ &&
        ((it == end(rel_ways_) && t.highway_.empty() && t.railway_.empty() &&
          !t.is_ferry_route_ && !t.is_platform()) ||
         (t.highway_.empty() && !t.is_platform() && it != end(rel_ways_) &&
          t.landuse_))) {
      return std::nullopt;
    }

    auto const in_route = it != end(rel_ways_) && it->second.p_.in_route_;
    auto const hgv_info = get_hgv_way_info(t);

    auto p = (t.is_platform() || t.is_parking_ || !t.highway_.empty() ||
              (!t.railway_.empty() && (in_route || it == end(rel_ways_))) ||
              t.is_ferry_route_)
                 ? get_way_properties(t)
                 : it->second.p_;
    p.has_hgv_info_ = hgv_info.has_value();

    if (!t.has_level_ && it != end(rel_ways_)) {
      p.from_level_ = it->second.p_.from_level_;
      p.to_level_ = it->second.p_.to_level_;
    }

    if (in_route) {
      p.in_route_ = true;
    }
    if (it != end(rel_ways_) && it->second.p_.is_detour_) {
      p.is_detour_ = true;
    }

    auto const ip = get_way_instruction_properties(t);
    auto turn_lanes = get_turn_lanes(t);
    return prepared_way{.t_ = std::move(t),
                        .rel_ = it == end(rel_ways_) ? nullptr : &it->second,
                        .p_ = p,
                        .hgv_info_ = hgv_info,
                        .instruction_properties_ = ip,
                        .turn_lanes_ = std::move(turn_lanes)};
  }

  void way(osm::way const& w,
           prepared_way const& pw,
           osm::tag_range auto&& tag_range) {
    auto const& t = pw.t_;
    auto p = pw.p_;
    auto const& hgv_info = pw.hgv_info_;
    auto const osm_way_idx = to_osm_way_idx(w.id_);

    if (t.is_elevator_) {
      auto const first_node = to_osm_node_idx(w.nodes().front().ref());
      auto const l = std::scoped_lock{elevator_nodes_mutex_};
      elevator_nodes_.emplace(first_node, t.level_bits_);
    }

    auto const get_point = [](osm::node_ref const& n) {
      return point::from_location(n.location());
    };

    auto const get_node_id = [&](osm::node_ref const& n) {
      auto const idx = to_osm_node_idx(n.ref());
      w_.node_way_counter_.increment(to_idx(idx));
      return idx;
    };

    auto const register_string = [&](std::string_view s) {
      auto str_idx = string_idx_t::invalid();
      if (auto const string_it = strings_set_.find(s);
          string_it != end(strings_set_)) {
        str_idx = *string_it;
      } else {
        str_idx = string_idx_t{w_.strings_.size()};
        w_.strings_.emplace_back(s);
        strings_set_.insert(str_idx);
      }
      return str_idx;
    };

    auto const register_turn_lanes = [&](turn_lanes_t const& lanes) {
      return lanes.empty()
                 ? turn_lanes_idx_t::invalid()
                 : utl::get_or_create(turn_lanes_, lanes, [&]() {
                     auto const idx = w_.turn_lanes_.size();
                     utl::verify(idx < to_idx(turn_lanes_idx_t::invalid()),
                                 "too many different turn lanes");
                     w_.turn_lanes_.emplace_back(lanes);
                     return turn_lanes_idx_t{idx};
                   });
    };

    auto l = std::scoped_lock{mutex_};
    auto const way_idx = way_idx_t{w_.way_osm_idx_.size()};

    // Timezones are not known yet (areas are assembled in the same pass) -
    // they are patched into the condition sets by osm_areas::annotate_ways().
    auto conditional_builder = conditional_storage_builder{.routing_ = *w_.r_};
    for (auto const& [key, value] : t.conditional_tags_) {
      if (!parse_conditional_restriction_tag(key, value, conditional_builder)) {
        std::clog << "osr: ignored unsupported conditional restriction on way "
                  << to_idx(osm_way_idx) << ": " << key << '=' << value << '\n';
      }
    }
    p.has_conditionals_ = !conditional_builder.way_.empty();
    if (!p.is_accessible()) {
      return;
    }

    if (platforms_ != nullptr &&
        (t.is_platform() || p.is_platform_ ||
         (pw.rel_ != nullptr && pw.rel_->p_.is_platform_))) {
      platforms_->way(way_idx, tag_range);
    }

    if (pw.rel_ != nullptr && pw.rel_->pl_ != platform_idx_t::invalid()) {
      platforms_->platform_ref_[pw.rel_->pl_].push_back(to_value(way_idx));
    }

    w_.way_osm_idx_.push_back(osm_way_idx);
    w_.r_->way_properties_.emplace_back(p);
    w_.way_instruction_properties_.push_back(pw.instruction_properties_);
    if (hgv_info.has_value()) {
      w_.r_->way_hgv_info_.emplace_back(way_idx, *hgv_info);
    }
    if (p.has_conditionals()) {
      w_.r_->way_conditionals_.emplace_back(way_idx, conditional_builder.way_);
    }

    w_.way_polylines_.emplace_back(w.nodes() |
                                   std::views::transform(get_point));
    w_.way_osm_nodes_.emplace_back(w.nodes() |
                                   std::views::transform(get_node_id));

    auto const name = t.name_.empty() ? t.ref_ : t.name_;
    if (!name.empty()) {
      w_.way_names_.emplace_back(register_string(name));
    } else {
      w_.way_names_.emplace_back(string_idx_t::invalid());
    }
    if (!t.name_.empty() && !t.ref_.empty()) {
      w_.way_road_numbers_.emplace_back(way_idx, register_string(t.ref_));
    }

    auto const& [forward, backward] = pw.turn_lanes_;
    if (!forward.empty() || !backward.empty()) {
      w_.way_turn_lanes_.emplace_back(
          way_idx, std::array{register_turn_lanes(forward),
                              register_turn_lanes(backward)});
    }

    w_.way_has_conditional_access_no_.resize(to_idx(way_idx) + 1U);
    if (!t.access_conditional_no_.empty()) {
      w_.way_has_conditional_access_no_.set(way_idx, true);
      w_.way_conditional_access_no_.emplace_back(
          way_idx, register_string(t.access_conditional_no_));
    }
  }

  using strings_set_t = hash_set<string_idx_t, strings_hash, strings_equals>;
  strings_set_t strings_set_;
  hash_map<turn_lanes_t, turn_lanes_idx_t> turn_lanes_;

  std::mutex mutex_;
  ways& w_;
  platforms* platforms_;
  rel_ways_t const& rel_ways_;

  std::mutex elevator_nodes_mutex_;
  hash_map<osm_node_idx_t, level_bits_t>& elevator_nodes_;
};

// A turn-restriction relation with its way/node members already resolved,
// captured in the parallel worker and applied serially in the ordered collect
// (so condition-set indices and per-node restriction order stay deterministic).
struct restriction_relation {
  std::int64_t id_;
  std::vector<way_idx_t> from_;
  std::vector<way_idx_t> to_;
  node_idx_t via_{node_idx_t::invalid()};
  bool applies_to_bus_{true};
  bool applies_to_hgv_{true};
  std::string restriction_;
  std::string restriction_hgv_;
  std::string restriction_conditional_;
  std::string restriction_hgv_conditional_;
};

struct node_handler {
  node_handler(ways& w,
               platforms* platforms,
               std::vector<resolved_restriction>& r,
               hash_map<osm_node_idx_t, level_bits_t> const& elevator_nodes)
      : platforms_{platforms}, r_{r}, w_{w}, elevator_nodes_{elevator_nodes} {
    w_.r_->node_properties_.resize(w_.n_nodes());
    w_.r_->node_positions_.resize(w_.n_nodes());
  }

  bool node(node_idx_t const node_idx,
            osm_node_idx_t const osm_node_idx,
            geo::latlng const& pos,
            tags const& t) {
    auto const [p, level_bits] = get_node_properties(t);
    w_.r_->node_properties_[node_idx] = p;
    w_.r_->node_positions_[node_idx] = point::from_latlng(pos);

    if (p.is_elevator() && p.is_multi_level()) {
      auto const l = std::scoped_lock{multi_level_elevators_mutex_};
      w_.r_->multi_level_elevators_.emplace_back(node_idx, level_bits);
    } else if (auto const elevator_level_bits =
                   utl::lookup(elevator_nodes_, osm_node_idx)) {
      auto const [from, to, is_multi] = get_levels(true, *elevator_level_bits);
      auto& x = w_.r_->node_properties_[node_idx];
      x.is_elevator_ = true;
      x.from_level_ = to_idx(from);
      x.to_level_ = to_idx(to);
      x.is_multi_level_ = is_multi;
      if (is_multi) {
        auto const l = std::scoped_lock{multi_level_elevators_mutex_};
        w_.r_->multi_level_elevators_.emplace_back(node_idx,
                                                   *elevator_level_bits);
      }
    }

    return platforms_ != nullptr && t.is_platform();
  }

  void platform_node(node_idx_t const node_idx,
                     geo::fixed_latlng const pos,
                     osm::tag_range auto&& tag_range) {
    platforms_->node(node_idx, pos, tag_range);
  }

  // Applied serially in the ordered collect (see restriction_relation): the
  // members are already resolved; here we only parse the restriction values,
  // build condition sets, and append to `r_`.
  void add_restriction(restriction_relation const& rr) {
    auto conditional_builder = conditional_storage_builder{.routing_ = *w_.r_};

    auto const append_restriction =
        [&](resolved_restriction::type const restriction_type,
            bool const applies_to_default, bool const applies_to_bus_value,
            bool const applies_to_hgv_value,
            conditional_condition_set_idx_t const condition_set) {
          if (!applies_to_default && !applies_to_bus_value &&
              !applies_to_hgv_value) {
            return;
          }
          for (auto const& from : rr.from_) {
            for (auto const& to : rr.to_) {
              r_.emplace_back(resolved_restriction{
                  restriction_type, from, to, rr.via_, applies_to_default,
                  applies_to_bus_value, applies_to_hgv_value, condition_set});
            }
          }
        };

    if (!rr.restriction_.empty()) {
      if (auto const restriction_type =
              parse_turn_restriction_type(rr.restriction_);
          restriction_type.has_value()) {
        append_restriction(*restriction_type, true, rr.applies_to_bus_,
                           rr.applies_to_hgv_,
                           conditional_condition_set_idx_t::invalid());
      }
    }

    if (!rr.restriction_hgv_.empty() && rr.applies_to_hgv_) {
      if (auto const restriction_type =
              parse_turn_restriction_type(rr.restriction_hgv_);
          restriction_type.has_value()) {
        append_restriction(*restriction_type, false, false, true,
                           conditional_condition_set_idx_t::invalid());
      }
    }

    auto const append_conditional = [&](std::string_view const key,
                                        std::string_view const value,
                                        bool const applies_to_hgv_value) {
      if (value.empty() || !applies_to_hgv_value) {
        return;
      }
      auto const parsed = parse_conditional_turn_restriction(value);
      if (!parsed.has_value()) {
        log_conditional_turn_restriction_parse_error(rr.id_, key, value);
        return;
      }
      auto const condition_set = parse_conditional_condition_set(
          parsed->condition_, conditional_builder);
      if (!condition_set.has_value()) {
        log_conditional_turn_restriction_parse_error(rr.id_, key, value);
        return;
      }
      append_restriction(parsed->type_, false, false, true, *condition_set);
    };

    append_conditional("restriction:conditional", rr.restriction_conditional_,
                       rr.applies_to_hgv_);
    append_conditional("restriction:hgv:conditional",
                       rr.restriction_hgv_conditional_, rr.applies_to_hgv_);
  }

  void log_conditional_turn_restriction_parse_error(
      std::int64_t const rel,
      std::string_view const key,
      std::string_view const value) {
    std::clog << "osr: ignored unsupported conditional turn restriction on "
                 "relation "
              << rel << ": " << key << '=' << value << '\n';
  }

  platforms* platforms_;

  std::mutex multi_level_elevators_mutex_;

  std::vector<resolved_restriction>& r_;

  ways& w_;

  hash_map<osm_node_idx_t, level_bits_t> const& elevator_nodes_;
};

struct rel_ways_handler {
  explicit rel_ways_handler(platforms* pl, rel_ways_t& rel_ways)
      : pl_{pl}, rel_ways_{rel_ways} {}

  void relation(osm::owned_relation const& r) {
    auto const p = get_way_properties(tags{osm_obj_type::kRelation, r.tags_},
                                      osm_obj_type::kRelation);
    if (!p.is_accessible() && !p.in_route() && !p.is_detour()) {
      return;
    }

    auto const platform = p.is_platform_ && pl_ != nullptr
                              ? pl_->relation(r.tags_)
                              : platform_idx_t::invalid();

    for (auto const& m : r.members_) {
      if (m.type_ == osm::member_type::kWay) {
        auto rw =
            rel_ways_.emplace(to_osm_way_idx(m.ref_), rel_way{p, platform});
        if (!rw.second) {
          rw.first->second.p_.in_route_ |= p.in_route_;
          rw.first->second.p_.is_detour_ |= p.is_detour_;
        }
      }
    }
  }

  platforms* pl_;
  rel_ways_t& rel_ways_;
};

void extract(bool const with_platforms,
             osm::pbf_file const& pbf,
             fs::path const& out,
             fs::path const& elevation_dir) {
  auto ec = std::error_code{};
  fs::remove_all(out, ec);
  if (!fs::is_directory(out)) {
    fs::create_directories(out);
  }

  auto pt = utl::get_active_progress_tracker_or_activate("osr");

  auto node_idx = osm::hybrid_node_idx{out.generic_string()};
  auto node_idx_merger = osm::hybrid_block_merger{node_idx};

  auto rel_ways = rel_ways_t{};
  auto w = ways{out, cista::mmap::protection::WRITE};
  auto pl = std::unique_ptr<platforms>{};
  if (with_platforms) {
    pl = std::make_unique<platforms>(out, cista::mmap::protection::WRITE);
  }
  auto mp = osm::polygon_manager{/*assemble_way_polygons=*/false};
  auto areas = osm_areas{w};

  auto const is_area_relation = [](osm::tag_range auto&& tag_range) {
    for (auto const& [k, v] : tag_range) {
      if (k == "timezone" || (k == "boundary" && v == "low_emission_zone")) {
        return true;
      }
    }
    return false;
  };

  w.node_way_counter_.reserve(14'000'000'000);
  {  // Pass 1: node index, blocking nodes, relations.
    pt->status("Load OSM / Pass 1")
        .in_high(pbf.blocks_.size())
        .out_bounds(0, 15);

    auto rel_ways_h = rel_ways_handler{pl.get(), rel_ways};

    struct pass1_ctx {
      osm::hybrid_block_encoder enc_;
      osm::hybrid_block nodes_;
      std::vector<std::uint64_t> blocking_nodes_;
      std::vector<osm::owned_relation> rels_;
    };

    osm::parallel_reader{pbf}
        .on_node([&](pass1_ctx& ctx, std::int64_t const id,
                     geo::latlng const& pos, osm::tag_range auto&& tag_range) {
          ctx.enc_.node(osm::node{id, geo::fixed_latlng::from_latlng(pos)});
          if (std::ranges::begin(tag_range) != std::ranges::end(tag_range)) {
            auto const t = tags{osm_obj_type::kNode, tag_range};
            auto const accessible =
                is_accessible<car_profile>(t, osm_obj_type::kNode) &&
                is_accessible<bike_profile>(t, osm_obj_type::kNode) &&
                is_accessible<wheelchair_profile>(t, osm_obj_type::kNode) &&
                is_accessible<foot_profile>(t, osm_obj_type::kNode);
            if (!accessible || t.is_elevator_ || t.is_platform() ||
                t.is_gate()) {
              ctx.blocking_nodes_.push_back(to_idx(to_osm_node_idx(id)));
            }

            // Ensure platform nodes are created
            // even if they are not part of a routable way.
            if (pl != nullptr && t.is_platform()) {
              ctx.blocking_nodes_.push_back(to_idx(to_osm_node_idx(id)));
            }
          }
        })
        .on_rel([&](pass1_ctx& ctx, std::int64_t const id,
                    osm::member_range auto&& members,
                    osm::tag_range auto&& tag_range) {
          if (is_area_relation(tag_range)) {
            mp.save_ways_of_relation(id, members, tag_range);
          }

          auto const p =
              get_way_properties(tags{osm_obj_type::kRelation, tag_range},
                                 osm_obj_type::kRelation);

          if (p.is_accessible() || p.in_route() || p.is_detour()) {
            ctx.rels_.emplace_back(id, members, tag_range);
          }
        })
        .on_flush(
            [&](pass1_ctx& ctx) { ctx.nodes_ = std::move(ctx.enc_).finish(); })
        .collect([&](pass1_ctx&& ctx) {
          node_idx_merger.merge(std::move(ctx.nodes_));
          for (auto const id : ctx.blocking_nodes_) {
            w.node_way_counter_.increment(id);
          }
          for (auto const& rel : ctx.rels_) {
            rel_ways_h.relation(rel);
          }
        })
        .progress(pt->update_fn())
        .run();

    node_idx_merger.finish();
    mp.index_relation_members();
  }

  auto elevator_nodes = hash_map<osm_node_idx_t, level_bits_t>{};
  {  // Pass 2: extract streets, collect area member way geometries.
    pt->status("Load OSM / Ways")
        .in_high(pbf.blocks_.size())
        .out_bounds(15, 39);

    auto h = way_handler{w, pl.get(), rel_ways, elevator_nodes};

    struct pass2_ctx : osm::block_owner {
      std::vector<osm::way> decoded_ways_;
      std::vector<std::vector<std::pair<std::string_view, std::string_view>>>
          decoded_tags_;
      std::vector<std::optional<way_handler::prepared_way>> prepared_;
      std::vector<osm::owned_relation> area_relations_;
      std::vector<osm::polygon_area> assembled_areas_;
    };

    osm::parallel_reader{pbf}
        .on_way([&](pass2_ctx& ctx, std::int64_t const id,
                    osm::ref_range auto&& refs,
                    osm::tag_range auto&& tag_range) {
          ctx.decoded_ways_.emplace_back(id, refs);
          auto& t = ctx.decoded_tags_.emplace_back();
          for (auto const& [k, v] : tag_range) {
            t.emplace_back(k, v);
          }
        })
        .on_rel([&](pass2_ctx& ctx, std::int64_t const id,
                    osm::member_range auto&& members,
                    osm::tag_range auto&& tag_range) {
          if (is_area_relation(tag_range)) {
            auto const& ar =
                ctx.area_relations_.emplace_back(id, members, tag_range);
            ctx.assembled_areas_.emplace_back(
                mp.assemble_area(ar.id_, ar.members_, ar.tags_));
          }
        })
        .on_flush([&](pass2_ctx& ctx) {
          osm::update_locations(node_idx, ctx.decoded_ways_);
          for (auto const [ow, t] :
               utl::zip(ctx.decoded_ways_, ctx.decoded_tags_)) {
            if (mp.is_relation_member(ow.id_)) {
              mp.save_ways(ow);
            }
            ctx.prepared_.emplace_back(h.prepare(ow, t));
          }
        })
        .collect([&](pass2_ctx&& ctx) {
          for (auto const [way, t, prepared] :
               utl::zip(ctx.decoded_ways_, ctx.decoded_tags_, ctx.prepared_)) {
            if (prepared.has_value()) {
              h.way(way, *prepared, t);
            }
          }

          // Add timezone and low emission zone polygons.
          for (auto const [ar, pa] :
               utl::zip(ctx.area_relations_, ctx.assembled_areas_)) {
            if (pa.valid_) {
              areas.add_area(pa, ar.tags_);
            } else {
              std::clog << "osr: area assembly failed for relation " << ar.id_
                        << " (" << ar.members_.size() << " members)\n";
            }
          }
        })
        .progress(pt->update_fn())
        .run<osm::relations::kAfterWays>();
  }

  {  // Set way properties that depend on the assembled areas.
    pt->status("Annotate Areas").in_high(1).out_bounds(39, 40);
    areas.annotate_ways();
    pt->update(pt->in_high_);
  }

  w.morton_sort_ways(pl.get());

  w.r_->write(out);
  w.sync();

  w.connect_ways();
  w.build_class_components();

  auto r = std::vector<resolved_restriction>{};
  {  // Pass 3: node properties + turn restrictions.
    pt->status("Load OSM / Node Properties")
        .in_high(pbf.blocks_.size())
        .out_bounds(90, 95);

    auto h = node_handler{w, pl.get(), r, elevator_nodes};

    struct decoded_platform_node {
      node_idx_t node_;
      geo::fixed_latlng pos_;
      std::vector<std::pair<std::string, std::string>> tags_;
    };

    struct pass3_ctx {
      std::vector<decoded_platform_node> platform_nodes_;
      std::vector<restriction_relation> restrictions_;
      std::vector<std::pair<node_idx_t, std::string>> elevator_refs_;
    };

    osm::parallel_reader{pbf}
        .on_node([&](pass3_ctx& ctx, std::int64_t const id,
                     geo::latlng const& pos, osm::tag_range auto&& tag_range) {
          auto const osm_node_idx = to_osm_node_idx(id);
          auto const n = w.find_node_idx(osm_node_idx);
          if (!n.has_value()) {
            return;
          }
          auto const t = tags{osm_obj_type::kNode, tag_range};
          if (auto const elevator_ref = t.diid_.empty() ? t.ref_ : t.diid_;
              t.is_elevator_ && !elevator_ref.empty()) {
            ctx.elevator_refs_.emplace_back(*n, elevator_ref);
          }
          if (h.node(*n, osm_node_idx, pos, t)) {
            auto& pn = ctx.platform_nodes_.emplace_back(decoded_platform_node{
                .node_ = *n,
                .pos_ = geo::fixed_latlng::from_latlng(pos),
                .tags_ = {}});
            for (auto const& [k, v] : tag_range) {
              pn.tags_.emplace_back(k, v);
            }
          }
        })
        .on_rel([&](pass3_ctx& ctx, std::int64_t const id,
                    osm::member_range auto&& members,
                    osm::tag_range auto&& tag_range) {
          auto const [type, restriction, hgv_restriction,
                      conditional_restriction, hgv_conditional_restriction,
                      except] =
              osm::read_tags(tag_range, "type", "restriction",
                             "restriction:hgv", "restriction:conditional",
                             "restriction:hgv:conditional", "except");
          if (type != "restriction"sv) {
            return;
          }
          if (restriction.empty() && hgv_restriction.empty() &&
              conditional_restriction.empty() &&
              hgv_conditional_restriction.empty()) {
            return;
          }

          auto applies_to_hgv = true;
          auto applies_to_bus = true;
          if (!except.empty()) {
            auto val = except;
            while (!val.empty()) {
              auto const sep = val.find(';');
              auto const token = trim(
                  sep == std::string_view::npos ? val : val.substr(0, sep));
              if (token == "bus"sv || token == "psv"sv) {
                applies_to_bus = false;
              } else if (token == "hgv"sv) {
                applies_to_hgv = false;
              }
              val.remove_prefix(sep == std::string_view::npos ? val.size()
                                                              : sep + 1U);
            }
          }

          // Resolve members here (find_way/find_node_idx are read-only
          // in pass 3, so this parallelizes across workers).
          auto from = std::vector<way_idx_t>{};
          auto to = std::vector<way_idx_t>{};
          auto via = node_idx_t::invalid();
          for (auto const& [ref, role, mtype] : members) {
            switch (cista::hash(std::string_view{role})) {
              case cista::hash("from"):
                if (auto const f = w.find_way(to_osm_way_idx(ref));
                    f.has_value()) {
                  from.emplace_back(*f);
                }
                break;
              case cista::hash("to"):
                if (auto const t = w.find_way(to_osm_way_idx(ref));
                    t.has_value()) {
                  to.emplace_back(*t);
                }
                break;
              case cista::hash("via"):
                if (mtype == osm::member_type::kNode) {
                  if (auto const v = w.find_node_idx(to_osm_node_idx(ref));
                      v.has_value()) {
                    via = *v;
                  }
                }
                break;
            }
          }
          if (via == node_idx_t::invalid() || from.empty() || to.empty()) {
            return;
          }

          ctx.restrictions_.push_back(restriction_relation{
              .id_ = id,
              .from_ = std::move(from),
              .to_ = std::move(to),
              .via_ = via,
              .applies_to_bus_ = applies_to_bus,
              .applies_to_hgv_ = applies_to_hgv,
              .restriction_ = std::string{restriction},
              .restriction_hgv_ = std::string{hgv_restriction},
              .restriction_conditional_ = std::string{conditional_restriction},
              .restriction_hgv_conditional_ =
                  std::string{hgv_conditional_restriction}});
        })
        .collect([&](pass3_ctx&& ctx) {
          for (auto const& pn : ctx.platform_nodes_) {
            h.platform_node(pn.node_, pn.pos_, pn.tags_);
          }
          for (auto const& rr : ctx.restrictions_) {
            h.add_restriction(rr);
          }
          for (auto const& [n, elevator_ref] : ctx.elevator_refs_) {
            w.elevator_refs_.emplace_back(n, string_idx_t{w.strings_.size()});
            w.strings_.emplace_back(elevator_ref);
          }
        })
        .progress(pt->update_fn())
        .run();
  }

  w.add_restriction(r);

  utl::sort(w.r_->multi_level_elevators_);
  utl::sort(w.elevator_refs_);

  if (pl) {
    utl::sort(pl->node_pos_,
              [](auto&& a, auto&& b) { return a.first < b.first; });
  }

  if (!elevation_dir.empty()) {
    auto const provider =
        osr::preprocessing::elevation::provider{elevation_dir};
    if (provider.driver_count() > 0) {
      auto elevations = elevation_storage{out, cista::mmap::protection::WRITE};
      elevations.set_elevations(w, provider);
    }
  }

  pt->status("Big Street Neighbors").in_high(w.n_ways()).out_bounds(95, 99);
  w.compute_big_street_neighbors();
  w.r_->write(out);

  pt->status("Build R-Tree").in_high(1).out_bounds(99, 100);
  lookup{w, out, cista::mmap::protection::WRITE}.build_rtree();
}

void extract(bool const with_platforms,
             fs::path const& in,
             fs::path const& out,
             fs::path const& elevation_dir) {
  utl::verify(fs::exists(in), "load_osm failed [file={}]", in);
  extract(with_platforms, osm::pbf_file{in.generic_string()}, out,
          elevation_dir);
}

void extract(bool const with_platforms,
             osm::raw_reader const pbf,
             fs::path const& out,
             fs::path const& elevation_dir) {
  extract(with_platforms, osm::pbf_file{pbf}, out, elevation_dir);
}

}  // namespace osr

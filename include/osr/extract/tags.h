#pragma once

#include <ranges>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "cista/hash.h"

#include "osr/conditional.h"
#include "osr/types.h"

namespace osr {

enum class osm_obj_type : std::uint8_t { kWay, kNode, kRelation };

enum class override : std::uint8_t { kNone, kWhitelist, kBlacklist };

struct tags {
  template <typename TagRange>
  tags(osm_obj_type const type, TagRange&& tag_range) {
    parse(type == osm_obj_type::kRelation, std::forward<TagRange>(tag_range));
  }

private:
  template <typename TagRange>
  void parse(bool const is_relation, TagRange&& tag_range) {
    auto const add_levels = [](std::string_view const value,
                               level_bits_t& level_bits) {
      auto s = utl::cstr{value};
      while (s) {
        auto l = 0.0F;
        utl::parse_arg(s, l);
        auto const lvl = level_t{std::clamp(l, kMinLevel, kMaxLevel)};
        level_bits |= (static_cast<level_bits_t>(1) << to_idx(lvl));
        if (s) {
          ++s;
        }
      }
    };

    auto circular = false;
    auto oneway_defined = false;
    for (auto const& [k, v] : tag_range) {
      auto const key = std::string_view{k};
      auto const value = std::string_view{v};
      if (is_supported_conditional_restriction_key(key)) {
        conditional_tags_.emplace_back(key, value);
      }

      switch (cista::hash(key)) {
        using namespace std::string_view_literals;
        case cista::hash("ramp"): is_ramp_ |= value != "no"sv; break;
        case cista::hash("type"):
          is_route_ |= is_relation && value == "route"sv;
          break;
        case cista::hash("parking"): is_parking_ = true; break;
        case cista::hash("amenity"):
          is_parking_ |=
              (value == "parking"sv || value == "parking_entrance"sv);
          is_ticket_validator_ = value == "ticket_validator"sv;
          break;
        case cista::hash("building"):
          is_parking_ |= value == "parking"sv;
          landuse_ = true;
          break;
        case cista::hash("landuse"): landuse_ = true; break;
        case cista::hash("railway"):
          railway_ = value;
          landuse_ |= railway_ == "station_area"sv;
          break;
        case cista::hash("oneway"):
          oneway_defined = true;
          oneway_reverse_ |= value == "-1"sv;
          oneway_ |= value == "yes"sv || oneway_reverse_;
          break;
        case cista::hash("junction"):
          junction_ = value;
          oneway_ |= value == "roundabout"sv;
          circular |= value == "circular"sv;
          break;
        case cista::hash("footway"): footway_ = value; break;
        case cista::hash("oneway:bicycle"):
          not_oneway_bike_ = value == "no"sv;
          break;
        case cista::hash("oneway:bus"):
        case cista::hash("oneway:psv"):
          not_oneway_bus_psv_ |= value == "no"sv;
          break;
        case cista::hash("busway"):
        case cista::hash("busway:left"):
        case cista::hash("busway:right"):
        case cista::hash("busway:both"):
          not_oneway_bus_psv_ |= value == "opposite_lane"sv;
          break;
        case cista::hash("motor_vehicle:forward"):
        case cista::hash("motor_vehicle"):
          motor_vehicle_ = value;
          is_destination_ |= motor_vehicle_ == "destination"sv;
          break;
        case cista::hash("hgv:forward"): hgv_forward_ = value; break;
        case cista::hash("hgv:backward"): hgv_backward_ = value; break;
        case cista::hash("hgv"): hgv_ = value; break;
        case cista::hash("hgv:trailer"): hgv_trailer_ = value; break;
        case cista::hash("hazmat"): hazmat_ = value; break;
        case cista::hash("hazmat:water"): hazmat_water_ = value; break;
        case cista::hash("foot"): foot_ = value; break;
        case cista::hash("wheelchair"): wheelchair_ = value; break;
        case cista::hash("bicycle"): bicycle_ = value; break;
        case cista::hash("highway"):
          highway_ = value;
          if (highway_ == "elevator") {
            is_elevator_ = true;
          }
          if (highway_ == "bus_stop") {
            is_platform_ = true;
          }
          break;
        case cista::hash("indoor:level"): [[fallthrough]];
        case cista::hash("level"):
          has_level_ = true;
          add_levels(value, level_bits_);
          break;
        case cista::hash("name"): name_ = value; break;
        case cista::hash("ref"): ref_ = value; break;
        case cista::hash("ref:DIID"): diid_ = value; break;
        case cista::hash("entrance"): is_entrance_ = true; break;
        case cista::hash("sidewalk"):
        case cista::hash("sidewalk:both"):
        case cista::hash("sidewalk:left"): [[fallthrough]];
        case cista::hash("sidewalk:right"):
          switch (cista::hash(std::string_view{value})) {
            case cista::hash("separate"): sidewalk_separate_ = true; break;
            case cista::hash("yes"):
            case cista::hash("both"):
            case cista::hash("left"): [[fallthrough]];
            case cista::hash("right"): sidewalk_ = true; break;
          }
          break;
        case cista::hash("motorroad"): motorroad_ = value == "yes"sv; break;
        case cista::hash("cycleway"): cycleway_ = value; break;
        case cista::hash("motorcar"):
          motorcar_ = value;
          is_destination_ |= motorcar_ == "destination";
          break;
        case cista::hash("barrier"): barrier_ = value; break;
        case cista::hash("kerb"): kerb_ = value; break;
        case cista::hash("platform_edge"): is_platform_ = true; break;
        case cista::hash("public_transport"):
          switch (cista::hash(std::string_view{value})) {
            case cista::hash("platform"):
            case cista::hash("stop_position"): is_platform_ = true;
          }
          break;
        case cista::hash("construction"): is_construction_ = true; break;
        case cista::hash("vehicle"):
          switch (cista::hash(std::string_view{value})) {
            case cista::hash("private"):
            case cista::hash("delivery"):
            case cista::hash("no"): vehicle_ = override::kBlacklist; break;

            case cista::hash("destination"):
              is_destination_ = true;
              [[fallthrough]];
            case cista::hash("permissive"): [[fallthrough]];
            case cista::hash("yes"): vehicle_ = override::kWhitelist; break;
          }
          break;
        case cista::hash("psv"):
          if (bus_ == override::kNone) {
            bus_ =
                value == "no"sv ? override::kBlacklist : override::kWhitelist;
          }
          break;
        case cista::hash("bus"):  // more specific than psv
          bus_ = value == "no"sv ? override::kBlacklist : override::kWhitelist;
          break;
        case cista::hash("access"):
          switch (cista::hash(std::string_view{value})) {
            case cista::hash("no"):
            case cista::hash("agricultural"):
            case cista::hash("forestry"):
            case cista::hash("emergency"): [[fallthrough]];
            case cista::hash("delivery"): access_ = override::kBlacklist; break;

            case cista::hash("private"):
              access_ = override::kBlacklist;
              private_access_ = true;
              break;

            case cista::hash("designated"):
            case cista::hash("dismount"):
            case cista::hash("customers"):
            case cista::hash("permissive"): [[fallthrough]];
            case cista::hash("yes"): access_ = override::kWhitelist; break;

            case cista::hash("psv"):
            case cista::hash("bus"):
              access_ = override::kBlacklist;
              bus_ = override::kWhitelist;
              break;
          }
          break;
        case cista::hash("access:conditional"): {
          constexpr auto const kPrefix = "no @ ("sv;
          constexpr auto const kPostfix = ")"sv;
          if (value.starts_with(kPrefix) && value.ends_with(kPostfix)) {
            access_conditional_no_ =
                value.substr(kPrefix.size(), value.length() - kPrefix.length() -
                                                 kPostfix.length());
          }
        } break;
        case cista::hash("maxspeed"): max_speed_ = value; break;
        case cista::hash("maxspeed:hgv"): max_speed_hgv_ = value; break;
        case cista::hash("maxlength"): max_length_ = value; break;
        case cista::hash("maxlength:hgv"): max_length_hgv_ = value; break;
        case cista::hash("maxweightrating"): max_weightrating_ = value; break;
        case cista::hash("maxweightrating:hgv"):
          max_weightrating_hgv_ = value;
          break;
        case cista::hash("maxheight"): max_height_ = value; break;
        case cista::hash("maxwidth"): max_width_ = value; break;
        case cista::hash("maxweight"): max_weight_ = value; break;
        case cista::hash("maxaxleload"): max_axle_load_ = value; break;
        case cista::hash("maxaxles"): max_axles_ = value; break;
        case cista::hash("toll"): toll_ = value == "yes"sv; break;
        case cista::hash("lanes"): lanes_ = value; break;
        case cista::hash("lanes:forward"): lanes_forward_ = value; break;
        case cista::hash("lanes:backward"): lanes_backward_ = value; break;
        case cista::hash("turn:lanes"): turn_lanes_ = value; break;
        case cista::hash("turn:lanes:forward"):
          turn_lanes_forward_ = value;
          break;
        case cista::hash("turn:lanes:backward"):
          turn_lanes_backward_ = value;
          break;
        case cista::hash("turn:lanes:both_ways"):
          turn_lanes_both_ways_ = value;
          break;
        case cista::hash("incline"): {
          has_incline_ = true;
          is_incline_down_ = value == "down"sv || value.starts_with("-"sv);
        } break;
        case cista::hash("route"):
          route_type_ = value;
          is_ferry_route_ = value == "ferry"sv;
          break;
        case cista::hash("service"): service_ = value; break;
      }
    }
    if (circular && !oneway_defined) {
      oneway_ = true;
    }
  }

public:
  bool is_platform() const { return is_platform_ && !is_construction_; }

  bool is_trunk() const {
    return highway_ == "trunk" || highway_ == "trunk_link";
  }

  // Gate that may have to be opened: no access tags say it is open.
  bool is_gate() const {
    switch (cista::hash(barrier_)) {
      case cista::hash("gate"):
      case cista::hash("swing_gate"):
      case cista::hash("sliding_gate"): [[fallthrough]];
      case cista::hash("hampshire_gate"):
        return access_ == override::kNone && foot_.empty() &&
               !is_ticket_validator_;
      default: return false;
    }
  }

  bool is_public_transport_route() const {
    switch (cista::hash(route_type_)) {
      case cista::hash("bus"):
      case cista::hash("trolleybus"):
      case cista::hash("minibus"):
      case cista::hash("share_taxi"):
      case cista::hash("train"):
      case cista::hash("light_rail"):
      case cista::hash("subway"):
      case cista::hash("tram"):
      case cista::hash("monorail"):
      case cista::hash("ferry"):
      case cista::hash("funicular"): return true;
      default: return false;
    }
  }

  bool is_detour_route() const { return is_route_ && route_type_ == "detour"; }

  // https://wiki.openstreetmap.org/wiki/Relation:route
  bool is_route_{false};

  // https://wiki.openstreetmap.org/wiki/Key:route
  std::string_view route_type_;

  // https://wiki.openstreetmap.org/wiki/Tag:route%3Dferry
  bool is_ferry_route_{false};

  // https://wiki.openstreetmap.org/wiki/Key:oneway
  // https://wiki.openstreetmap.org/wiki/Tag:junction=roundabout
  bool oneway_{false};

  // https://wiki.openstreetmap.org/wiki/Key:oneway
  bool oneway_reverse_{false};

  // https://wiki.openstreetmap.org/wiki/Key:oneway:bicycle
  bool not_oneway_bike_{false};

  // https://wiki.openstreetmap.org/wiki/Key:oneway:psv
  bool not_oneway_bus_psv_{false};

  // https://wiki.openstreetmap.org/wiki/Key:barrier
  std::string_view barrier_;

  // https://wiki.openstreetmap.org/wiki/Key:kerb
  std::string_view kerb_;

  // https://wiki.openstreetmap.org/wiki/Tag:amenity=ticket_validator
  bool is_ticket_validator_{false};

  // https://wiki.openstreetmap.org/wiki/Key:motorcar
  std::string_view motorcar_;

  // https://wiki.openstreetmap.org/wiki/Key:motor_vehicle
  std::string_view motor_vehicle_;

  // https://wiki.openstreetmap.org/wiki/Key:hgv
  std::string_view hgv_;

  // https://wiki.openstreetmap.org/wiki/Key:hgv
  std::string_view hgv_forward_;

  // https://wiki.openstreetmap.org/wiki/Key:hgv
  std::string_view hgv_backward_;

  // https://wiki.openstreetmap.org/wiki/Key:hgv:trailer
  std::string_view hgv_trailer_;

  // https://wiki.openstreetmap.org/wiki/Key:hazmat
  std::string_view hazmat_;

  // https://wiki.openstreetmap.org/wiki/Key:hazmat:water
  std::string_view hazmat_water_;

  // https://wiki.openstreetmap.org/wiki/Key:foot
  std::string_view foot_;

  // https://wiki.openstreetmap.org/wiki/Key:wheelchair
  std::string_view wheelchair_;

  // https://wiki.openstreetmap.org/wiki/Key:bicycle
  std::string_view bicycle_;

  // https://wiki.openstreetmap.org/wiki/DE:Key:highway
  std::string_view highway_;

  // https://wiki.openstreetmap.org/wiki/Key:railway
  std::string_view railway_;

  // https://wiki.openstreetmap.org/wiki/Key:sidewalk
  bool sidewalk_separate_{false};
  bool sidewalk_{false};

  // https://wiki.openstreetmap.org/wiki/Key:motorroad
  bool motorroad_{false};

  // https://wiki.openstreetmap.org/wiki/Key:cycleway
  std::string_view cycleway_;

  // https://wiki.openstreetmap.org/wiki/Key:maxspeed
  std::string_view max_speed_;

  // https://wiki.openstreetmap.org/wiki/Key:maxspeed:hgv
  std::string_view max_speed_hgv_;

  // https://wiki.openstreetmap.org/wiki/Key:maxlength
  std::string_view max_length_;

  // https://wiki.openstreetmap.org/wiki/Key:maxlength:hgv
  std::string_view max_length_hgv_;

  // https://wiki.openstreetmap.org/wiki/Key:maxweightrating
  std::string_view max_weightrating_;

  // https://wiki.openstreetmap.org/wiki/Key:maxweightrating:hgv
  std::string_view max_weightrating_hgv_;

  // https://wiki.openstreetmap.org/wiki/Key:maxheight
  std::string_view max_height_;

  // https://wiki.openstreetmap.org/wiki/Key:maxwidth
  std::string_view max_width_;

  // https://wiki.openstreetmap.org/wiki/Key:maxweight
  std::string_view max_weight_;

  // https://wiki.openstreetmap.org/wiki/Key:maxaxleload
  std::string_view max_axle_load_;

  // https://wiki.openstreetmap.org/wiki/Key:maxaxles
  std::string_view max_axles_;
  // https://wiki.openstreetmap.org/wiki/Key:lanes
  std::string_view lanes_;

  // https://wiki.openstreetmap.org/wiki/Forward_%26_backward,_left_%26_right
  std::string_view lanes_forward_;

  // https://wiki.openstreetmap.org/wiki/Forward_%26_backward,_left_%26_right
  std::string_view lanes_backward_;

  // https://wiki.openstreetmap.org/wiki/Key:turn#Indicated_turns_by_lane
  std::string_view turn_lanes_;
  std::string_view turn_lanes_forward_;
  std::string_view turn_lanes_backward_;
  std::string_view turn_lanes_both_ways_;

  // https://wiki.openstreetmap.org/wiki/Key:name
  std::string_view name_;

  // https://wiki.openstreetmap.org/wiki/Key:ref
  std::string_view ref_;

  // https://wiki.openstreetmap.org/wiki/Key:junction
  std::string_view junction_;

  // https://wiki.openstreetmap.org/wiki/Key:footway
  std::string_view footway_;

  std::string_view diid_;

  // https://wiki.openstreetmap.org/wiki/Key:vehicle
  bool is_destination_{false};
  override vehicle_{override::kNone};

  // https://wiki.openstreetmap.org/wiki/Key:access
  override access_{override::kNone};
  bool private_access_{false};

  // https://wiki.openstreetmap.org/wiki/Key:psv
  // https://wiki.openstreetmap.org/wiki/Key:bus
  override bus_{override::kNone};

  // https://wiki.openstreetmap.org/wiki/Key:landuse
  bool landuse_{false};

  // https://wiki.openstreetmap.org/wiki/Key:construction
  bool is_construction_{false};

  // https://wiki.openstreetmap.org/wiki/Key:public%20transport
  bool is_platform_{false};

  // https://wiki.openstreetmap.org/wiki/Key:ramp
  bool is_ramp_{false};

  // https://wiki.openstreetmap.org/wiki/Tag:highway=elevator
  bool is_elevator_{false};

  // https://wiki.openstreetmap.org/wiki/Key:entrance
  bool is_entrance_{false};

  // https://wiki.openstreetmap.org/wiki/Tag:amenity%3Dparking
  bool is_parking_{false};

  // https://wiki.openstreetmap.org/wiki/Key:level
  bool has_level_{false};
  level_bits_t level_bits_{0U};

  // https://wiki.openstreetmap.org/wiki/Key:incline
  bool has_incline_{false};
  bool is_incline_down_{false};

  // https://wiki.openstreetmap.org/wiki/Key:toll
  bool toll_{false};

  // https://wiki.openstreetmap.org/wiki/Conditional_restrictions
  std::string_view access_conditional_no_;
  std::vector<std::pair<std::string_view, std::string_view>> conditional_tags_;

  // https://wiki.openstreetmap.org/wiki/Key:service
  std::string_view service_;
};

template <typename T>
bool is_accessible(tags const& o, osm_obj_type const type) {
  auto const override = T::access_override(o, type);
  return override == override::kWhitelist ||
         (T::default_access(o, type) && override != override::kBlacklist);
}

template <typename T>
bool is_accessible_with_penalty(tags const& o, osm_obj_type const type) {
  return T::access_with_penalty(o, type);
}

bool is_steps(tags const& t, osm_obj_type const type) {
  using namespace std::string_view_literals;
  switch (type) {
    case osr::osm_obj_type::kWay: return t.highway_ == "steps"sv;
    case osr::osm_obj_type::kNode:
      return !t.kerb_.empty() && (t.kerb_ == "yes"sv || t.kerb_ == "raised"sv);
    default: return false;
  }
}

struct foot_profile {
  static override access_override(tags const& t, osm_obj_type const type) {
    if (t.is_route_ || t.sidewalk_separate_ || t.is_ferry_route_) {
      return override::kBlacklist;
    }
    return explicit_access_override(t, type);
  }

  static override explicit_access_override(tags const& t, osm_obj_type) {
    switch (cista::hash(t.barrier_)) {
      case cista::hash("yes"):
      case cista::hash("wall"):
      case cista::hash("fence"): return override::kBlacklist;
    }

    switch (cista::hash(t.foot_)) {
      case cista::hash("no"):
      case cista::hash("private"): [[fallthrough]];
      case cista::hash("use_sidepath"): return override::kBlacklist;

      case cista::hash("yes"):
      case cista::hash("permissive"): [[fallthrough]];
      case cista::hash("designated"): return override::kWhitelist;
    }

    if (t.motorroad_) {
      return override::kBlacklist;
    }

    if (t.is_platform_ || t.is_parking_) {
      return override::kWhitelist;
    }

    if (t.access_ == override::kBlacklist) {
      return override::kBlacklist;
    }

    return override::kNone;
  }

  static bool default_access(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kWay || type == osm_obj_type::kRelation) {
      if (t.is_elevator_ || t.is_parking_) {
        return true;
      }
      switch (cista::hash(t.highway_)) {
        case cista::hash("primary"):
        case cista::hash("primary_link"):
        case cista::hash("secondary"):
        case cista::hash("secondary_link"):
        case cista::hash("tertiary"):
        case cista::hash("tertiary_link"):
        case cista::hash("unclassified"):
        case cista::hash("residential"):
        case cista::hash("road"):
        case cista::hash("living_street"):
        case cista::hash("service"):
        case cista::hash("track"):
        case cista::hash("path"):
        case cista::hash("steps"):
        case cista::hash("pedestrian"):
        case cista::hash("platform"):
        case cista::hash("corridor"):
        case cista::hash("footway"): [[fallthrough]];
        case cista::hash("pier"): return true;
        case cista::hash("cycleway"):
        case cista::hash("trunk"): [[fallthrough]];
        case cista::hash("trunk_link"): return t.sidewalk_;
        default: return false;
      }
    } else {
      return true;
    }
  }

  // Trunk roads without sidewalk or foot tags: walkable, but avoided.
  static bool access_with_penalty(tags const& t, osm_obj_type const type) {
    return type == osm_obj_type::kWay && t.is_trunk() && !t.sidewalk_ &&
           access_override(t, type) == override::kNone;
  }
};

struct wheelchair_profile {
  static override access_override(tags const& t, osm_obj_type const type) {
    switch (cista::hash(t.wheelchair_)) {
      case cista::hash("yes"):
      case cista::hash("limited"): [[fallthrough]];
      case cista::hash("designated"): return override::kWhitelist;
      case cista::hash("no"): return override::kBlacklist;
    }
    switch (cista::hash(t.kerb_)) {
      case cista::hash("rolled"): return override::kBlacklist;
      case cista::hash("raised"):
        if (!t.is_platform()) {
          return override::kBlacklist;
        }
    }

    return foot_profile::access_override(t, type);
  }

  static bool default_access(tags const& t, osm_obj_type const type) {
    return foot_profile::default_access(t, type);
  }

  static bool access_with_penalty(tags const& t, osm_obj_type const type) {
    return foot_profile::access_with_penalty(t, type);
  }
};

struct bike_profile {
  static override access_override(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kNode && t.highway_ == "crossing" &&
        t.barrier_.empty()) {
      return override::kWhitelist;
    }

    if (t.is_route_ || t.is_ferry_route_) {
      return override::kBlacklist;
    }

    switch (cista::hash(t.barrier_)) {
      case cista::hash("yes"):
      case cista::hash("wall"):
      case cista::hash("fence"): return override::kBlacklist;
    }

    switch (cista::hash(t.bicycle_)) {
      case cista::hash("no"):
      case cista::hash("private"):
      case cista::hash("optional_sidepath"): [[fallthrough]];
      case cista::hash("use_sidepath"): return override::kBlacklist;

      case cista::hash("yes"):
      case cista::hash("permissive"): [[fallthrough]];
      case cista::hash("designated"): return override::kWhitelist;
    }

    if (t.motorroad_) {
      return override::kBlacklist;
    }

    if (t.access_ == override::kBlacklist) {
      return override::kBlacklist;
    }

    return t.vehicle_;
  }

  static bool default_access(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kWay || type == osm_obj_type::kRelation) {
      switch (cista::hash(t.highway_)) {
        case cista::hash("cycleway"):
        case cista::hash("primary"):
        case cista::hash("primary_link"):
        case cista::hash("secondary"):
        case cista::hash("secondary_link"):
        case cista::hash("tertiary"):
        case cista::hash("tertiary_link"):
        case cista::hash("residential"):
        case cista::hash("unclassified"):
        case cista::hash("living_street"):
        case cista::hash("road"):
        case cista::hash("service"):
        case cista::hash("track"):
        case cista::hash("path"): return true;
        default: return false;
      }
    } else {
      return true;
    }
  }

  // Trunk roads without bicycle tags: rideable, but avoided.
  static bool access_with_penalty(tags const& t, osm_obj_type const type) {
    return type == osm_obj_type::kWay && t.is_trunk() &&
           access_override(t, type) == override::kNone;
  }
};

struct car_profile {
  static override access_override(tags const& t, osm_obj_type const type) {
    if (t.access_ == override::kBlacklist || t.is_route_ || t.is_ferry_route_ ||
        (type == osm_obj_type::kWay && t.highway_.empty())) {
      return override::kBlacklist;
    }

    if (t.access_ == override::kWhitelist) {
      return override::kWhitelist;
    }

    if (!t.barrier_.empty()) {
      switch (cista::hash(t.barrier_)) {
        case cista::hash("cattle_grid"):
        case cista::hash("border_control"):
        case cista::hash("toll_booth"):
        case cista::hash("sally_port"):
        case cista::hash("gate"):
        case cista::hash("lift_gate"):
        case cista::hash("no"):
        case cista::hash("entrance"):
        case cista::hash("coupure"):
        case cista::hash("height_restrictor"): [[fallthrough]];
        case cista::hash("arch"): break;
        case cista::hash("kerb"):
          if (t.kerb_.empty() || is_steps(t, type)) {
            return override::kBlacklist;
          }
          break;
        default: return override::kBlacklist;
      }
    }

    auto const get_override = [](std::string_view tag) {
      switch (cista::hash(tag)) {
        case cista::hash("private"):
        case cista::hash("optional_sidepath"):
        case cista::hash("agricultural"):
        case cista::hash("forestry"):
        case cista::hash("agricultural;forestry"):
        case cista::hash("permit"):
        case cista::hash("customers"):
        case cista::hash("delivery"): [[fallthrough]];
        case cista::hash("no"): return override::kBlacklist;

        case cista::hash("designated"):
        case cista::hash("permissive"): [[fallthrough]];
        case cista::hash("yes"): return override::kWhitelist;
        default: return override::kNone;
      }
    };

    if (auto mv = get_override(t.motor_vehicle_); mv != override::kNone) {
      return mv;
    } else if (auto mc = get_override(t.motorcar_); mc != override::kNone) {
      return mc;
    }

    if (t.is_parking_) {
      return override::kWhitelist;
    }

    return t.vehicle_;
  }

  static bool default_access(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kWay || type == osm_obj_type::kRelation) {
      return possible_highway(t);
    } else {
      return true;
    }
  }

  static bool access_with_penalty(tags const&, osm_obj_type const) {
    return false;
  }

  static bool possible_highway(tags const& t) {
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
      case cista::hash("residential"):
      case cista::hash("living_street"):
      case cista::hash("unclassified"):
      case cista::hash("service"): return true;
      default: return false;
    }
  }
};

struct bus_profile {
  static override access_override(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kRelation ||
        (type == osm_obj_type::kWay && !possible_highway(t))) {
      return override::kBlacklist;
    } else if (t.bus_ != override::kNone && type != osm_obj_type::kRelation) {
      return t.bus_;
    } else if (t.access_ == override::kWhitelist) {
      return override::kWhitelist;
    } else if (t.access_ == override::kBlacklist || t.is_route_ ||
               t.is_ferry_route_) {
      return override::kBlacklist;
    } else if (t.barrier_ == "bus_trap") {
      return override::kWhitelist;
    }

    return car_profile::access_override(t, type);
  }

  static bool default_access(tags const& t, osm_obj_type const type) {
    return t.highway_ == "busway" || t.highway_ == "bus_guideway" ||
           car_profile::default_access(t, type);
  }

  static bool access_with_penalty(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kNode) {
      if (t.private_access_) {
        switch (cista::hash(t.barrier_)) {
          case cista::hash("gate"):
          case cista::hash("lift_gate"):
          case cista::hash("swing_gate"): return true;
          default: return false;
        }
      }
      return false;
    } else if (type == osm_obj_type::kWay) {
      return (t.private_access_ && default_access(t, type)) ||
             ((t.bus_ == override::kWhitelist ||
               t.access_ != override::kBlacklist) &&
              t.highway_ == "track");
    } else {
      return false;
    }
  }

  static bool possible_highway(tags const& t) {
    if (car_profile::possible_highway(t)) {
      return true;
    }
    switch (cista::hash(t.highway_)) {
      case cista::hash("busway"):
      case cista::hash("bus_guideway"):
      case cista::hash("pedestrian"):
      case cista::hash("track"): return true;
      default: return false;
    }
  }
};

struct railway_profile {
  static override access_override(tags const&, osm_obj_type const type) {
    if (type == osm_obj_type::kRelation) {
      return override::kBlacklist;
    }
    return override::kNone;
  }

  static bool default_access(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kWay) {
      if (!possible_railway(t)) {
        return false;
      }
      switch (cista::hash(t.service_)) {
        case cista::hash("yard"):
        case cista::hash("spur"): return false;
        default: break;
      }
      return true;
    } else {
      return true;
    }
  }

  static bool access_with_penalty(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kWay) {
      if (t.railway_ == "construction") {
        return true;
      }
      if (possible_railway(t)) {
        switch (cista::hash(t.service_)) {
          case cista::hash("yard"):
          case cista::hash("spur"):
          case cista::hash("crossover"): return true;
          default: break;
        }
      }
    }
    return false;
  }

  static bool possible_railway(tags const& t) {
    switch (cista::hash(t.railway_)) {
      case cista::hash("rail"):
      case cista::hash("light_rail"):
      case cista::hash("monorail"):
      case cista::hash("narrow_gauge"):
      case cista::hash("subway"):
      case cista::hash("tram"):
      case cista::hash("funicular"): return true;
      default: return false;
    }
  }
};

struct ferry_profile {
  static override access_override(tags const&, osm_obj_type) {
    return override::kNone;
  }

  static bool default_access(tags const& t, osm_obj_type const type) {
    if (type == osm_obj_type::kWay || type == osm_obj_type::kRelation) {
      return t.is_ferry_route_;
    } else {
      return true;
    }
  }

  static bool access_with_penalty(tags const&, osm_obj_type const) {
    return false;
  }
};

}  // namespace osr

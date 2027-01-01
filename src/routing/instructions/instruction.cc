#include "osr/routing/instructions/instruction.h"

#include <cmath>
#include <algorithm>
#include <array>
#include <bit>
#include <optional>
#include <ranges>
#include <span>
#include <utility>
#include <vector>

#include "utl/enumerate.h"
#include "utl/erase_if.h"
#include "utl/for_each_bit_set.h"
#include "utl/helpers/algorithm.h"

#include "osr/routing/instructions/junction.h"
#include "osr/routing/path.h"
#include "osr/ways.h"

namespace osr {

std::string_view to_str(maneuver const m) {
  switch (m) {
    case maneuver::kNone: return "none";
    case maneuver::kDestination: return "destination";
    case maneuver::kContinue: return "continue";
    case maneuver::kTurn: return "turn";
    case maneuver::kStay: return "stay";
    case maneuver::kRampOn: return "ramp_on";
    case maneuver::kRampOff: return "ramp_off";
    case maneuver::kEnterRoundabout: return "enter_roundabout";
    case maneuver::kExitRoundabout: return "exit_roundabout";
    case maneuver::kStairs: return "stairs";
    case maneuver::kElevator: return "elevator";
    case maneuver::kCrossing: return "crossing";
  }
  std::unreachable();
}

std::string_view to_str(relative_direction const d) {
  switch (d) {
    case relative_direction::kNone: return "none";
    case relative_direction::kTurnAround: return "turn_around";
    case relative_direction::kSharpLeft: return "sharp_left";
    case relative_direction::kLeft: return "left";
    case relative_direction::kSlightLeft: return "slight_left";
    case relative_direction::kStraight: return "straight";
    case relative_direction::kSlightRight: return "slight_right";
    case relative_direction::kRight: return "right";
    case relative_direction::kSharpRight: return "sharp_right";
  }
  std::unreachable();
}

std::string_view to_str(vertical_direction const d) {
  switch (d) {
    case vertical_direction::kNone: return "none";
    case vertical_direction::kUp: return "up";
    case vertical_direction::kDown: return "down";
  }
  std::unreachable();
}

relative_direction get_relative_direction(double const angle) {
  auto const is_left = angle > 0.0;
  auto const abs_angle = std::abs(angle);
  if (abs_angle <= 10.0) {
    return relative_direction::kStraight;
  } else if (abs_angle <= 45.0) {
    return is_left ? relative_direction::kSlightLeft
                   : relative_direction::kSlightRight;
  } else if (abs_angle <= 135.0) {
    return is_left ? relative_direction::kLeft : relative_direction::kRight;
  } else {
    return is_left ? relative_direction::kSharpLeft
                   : relative_direction::kSharpRight;
  }
}

bool is_turn(double const angle) { return std::abs(angle) > 45.0; }

bool is_straight(double const angle) { return std::abs(angle) <= 10.0; }

instruction get_turn(double const angle) {
  return is_straight(angle)
             ? instruction{maneuver::kContinue}
             : instruction{maneuver::kTurn, get_relative_direction(angle)};
}

instruction stay(relative_direction const d) { return {maneuver::kStay, d}; }

bool is_pedestrian(mode const m) {
  return m == mode::kFoot || m == mode::kWheelchair;
}

way_instruction_properties const& get_props(ways const& w,
                                            way_idx_t const way) {
  return w.way_instruction_properties_[way];
}

bool has_same_name(ways const& w, way_idx_t const a, way_idx_t const b) {
  return w.way_names_[a] != string_idx_t::invalid() &&
         w.way_names_[a] == w.way_names_[b];
}

bool is_more_important(road_class const a,
                       road_class const b,
                       unsigned const min_diff) {
  return static_cast<unsigned>(a) + min_diff <= static_cast<unsigned>(b);
}

bool is_motorway_like(ways const& w, way_idx_t const way) {
  auto const c = get_props(w, way).road_class_;
  return c == road_class::kMotorway ||
         (c == road_class::kTrunk &&
          w.r_->way_properties_[way].is_oneway_car());
}

bool is_ramp(ways const& w, way_idx_t const way) {
  auto const& p = get_props(w, way);
  return p.is_link_ && (p.road_class_ == road_class::kMotorway ||
                        p.road_class_ == road_class::kTrunk);
}

way_idx_t get_way(path::segment const& s) {
  return s.way_ == way_idx_t::invalid() ? s.endpoint_way_ : s.way_;
}

direction get_dir(path::segment const& s) {
  return s.is_reverse_ ? direction::kBackward : direction::kForward;
}

std::optional<instruction> get_roundabout_instruction(ways const& w,
                                                      junction const& j) {
  auto const from = get_props(w, j.from_way_).is_roundabout_;
  auto const to = get_props(w, j.exit().way_).is_roundabout_;
  if (!from && !to) {
    return std::nullopt;
  }
  return instruction{from && to ? maneuver::kNone
                     : to       ? maneuver::kEnterRoundabout
                                : maneuver::kExitRoundabout};
}

instruction get_fork_instruction(ways const& w,
                                 junction const& j,
                                 std::span<std::size_t const> legs) {
  using enum relative_direction;

  auto const angle = [&](std::size_t const i) {
    return j.legs_[legs[i]].angle_;
  };
  auto const get_class = [&](std::size_t const i) {
    return get_props(w, j.legs_[legs[i]].way_).road_class_;
  };

  if (legs.size() == 2U) {
    auto const is_left = legs[0] == j.exit_;
    auto const is_exit_straight = is_straight(angle(is_left ? 0U : 1U));
    auto const is_other_straight = is_straight(angle(is_left ? 1U : 0U));
    auto const is_other_more_important = is_more_important(
        get_class(is_left ? 1U : 0U), get_class(is_left ? 0U : 1U), 1U);
    return is_exit_straight && !is_other_straight && !is_other_more_important
               ? instruction{}
               : stay(is_left ? kLeft : kRight);
  } else if (legs.size() == 3U) {
    auto const i = static_cast<std::size_t>(
        std::distance(begin(legs), std::find(begin(legs), end(legs), j.exit_)));
    if (is_straight(angle(0U))) {
      return stay(std::array{kStraight, kSlightRight, kRight}[i]);
    } else if (is_straight(angle(2U))) {
      return stay(std::array{kLeft, kSlightLeft, kStraight}[i]);
    } else {
      return stay(std::array{kLeft, kStraight, kRight}[i]);
    }
  } else {
    return {};
  }
}

std::optional<instruction> get_from_motorway_instruction(ways const& w,
                                                         junction const& j) {
  auto const& from = get_props(w, j.from_way_);

  auto continue_idx = std::optional<std::size_t>{};
  auto is_continue_same_road = false;
  auto exits = std::vector<std::size_t>{};
  auto motorways = std::vector<std::size_t>{};
  for (auto i = std::size_t{1U}; i != j.legs_.size(); ++i) {
    auto const& l = j.legs_[i];
    if (!l.can_exit_) {
      continue;
    }
    exits.push_back(i);

    auto const& to = get_props(w, l.way_);
    if (to.is_link_ || !is_motorway_like(w, l.way_)) {
      continue;
    }
    motorways.push_back(i);

    auto const is_same_road = has_same_name(w, j.from_way_, l.way_) &&
                              from.road_class_ == to.road_class_;
    if (!continue_idx.has_value() || (is_same_road && !is_continue_same_road) ||
        (is_same_road == is_continue_same_road && !is_same_road &&
         std::abs(l.angle_) < std::abs(j.legs_[*continue_idx].angle_))) {
      continue_idx = i;
      is_continue_same_road = is_same_road;
    }
  }

  if (!continue_idx.has_value()) {
    return exits.size() <= 3U ? std::optional{get_fork_instruction(w, j, exits)}
                              : std::nullopt;
  } else if (get_props(w, j.exit().way_).is_link_) {
    return instruction{maneuver::kRampOff, j.exit_ > *continue_idx
                                               ? relative_direction::kRight
                                               : relative_direction::kLeft};
  } else if (motorways.size() > 1U) {
    return get_fork_instruction(w, j, motorways);
  } else {
    return std::nullopt;
  }
}

std::optional<instruction> get_from_ramp_instruction(ways const& w,
                                                     junction const& j) {
  auto const n_legs = j.legs_.size();
  auto const n_exits = utl::count_if(
      j.legs_, [](junction::leg const& l) { return l.can_exit_; });
  auto const side =
      j.exit_ == 1U ? relative_direction::kLeft : relative_direction::kRight;
  if (n_legs == 2U && n_exits == 1U) {
    return instruction{};
  } else if (n_legs == 3U && n_exits == 1U &&
             !get_props(w, j.exit().way_).is_link_) {
    return instruction{maneuver::kRampOn, j.exit_ == 2U
                                              ? relative_direction::kLeft
                                              : relative_direction::kRight};
  } else if (n_legs == 3U && n_exits == 2U) {
    return stay(side);
  } else {
    return std::nullopt;
  }
}

std::optional<instruction> get_motorway_instruction(ways const& w,
                                                    junction const& j) {
  auto const& to = get_props(w, j.exit().way_);
  auto const is_at_grade_turn = to.road_class_ == road_class::kTrunk &&
                                !to.is_link_ && is_turn(j.exit().angle_);
  if (!is_motorway_like(w, j.from_way_) ||
      !is_motorway_like(w, j.exit().way_) || is_at_grade_turn) {
    return std::nullopt;
  }
  return get_props(w, j.from_way_).is_link_
             ? get_from_ramp_instruction(w, j)
             : get_from_motorway_instruction(w, j);
}

vertical_direction get_vertical_direction(ways const& w,
                                          way_idx_t const way,
                                          direction const dir) {
  if (!get_props(w, way).has_incline_) {
    return vertical_direction::kNone;
  }
  return (dir == direction::kForward) !=
                 w.r_->way_properties_[way].is_incline_down_
             ? vertical_direction::kUp
             : vertical_direction::kDown;
}

vertical_direction get_vertical_direction(level_t const from,
                                          level_t const to) {
  auto const diff = to.to_float() - from.to_float();
  return diff > 0.0F   ? vertical_direction::kUp
         : diff < 0.0F ? vertical_direction::kDown
                       : vertical_direction::kNone;
}

std::optional<instruction> get_stairs_instruction(ways const& w,
                                                  junction const& j) {
  using enum vertical_direction;

  auto const& exit = j.exit();
  if (!w.r_->way_properties_[exit.way_].is_steps()) {
    return std::nullopt;
  }

  auto const vertical_dir = get_vertical_direction(w, exit.way_, exit.dir_);
  if (w.r_->way_properties_[j.from_way_].is_steps()) {
    auto const from = get_vertical_direction(w, j.from_way_, j.from_dir_);
    if (from == vertical_dir || from == kNone || vertical_dir == kNone) {
      return instruction{};
    }
  }
  return instruction{.maneuver_ = maneuver::kStairs,
                     .direction_ = get_relative_direction(exit.angle_),
                     .vertical_direction_ = vertical_dir};
}

std::optional<instruction> get_crossing_instruction(ways const& w,
                                                    junction const& j) {
  auto const is_path = [&](way_idx_t const way) {
    return get_props(w, way).road_class_ == road_class::kPath;
  };
  auto const is_street = [&](junction::leg const& l) {
    return is_more_important(get_props(w, l.way_).road_class_,
                             road_class::kPath, 1U);
  };

  if (!is_path(j.from_way_) || !is_path(j.exit().way_)) {
    return std::nullopt;
  }

  auto const legs = std::span{j.legs_};
  auto street = string_idx_t::invalid();
  for (auto const& left : legs.subspan(1U, j.exit_ - 1U)) {
    for (auto const& right : legs.subspan(j.exit_ + 1U)) {
      if (!is_street(left) || !is_street(right) ||
          !has_same_name(w, left.way_, right.way_)) {
        continue;
      }
      if (street != string_idx_t::invalid() &&
          street != w.way_names_[left.way_]) {
        // crossing multiple streets, cannot give definitive answer
        return std::nullopt;
      }
      street = w.way_names_[left.way_];
    }
  }
  return street == string_idx_t::invalid()
             ? std::nullopt
             : std::optional{instruction{.maneuver_ = maneuver::kCrossing,
                                         .street_ = street}};
}

template <typename Fn>
void for_each_other_exit(junction const& j, Fn&& fn) {
  for (auto i = std::size_t{1U}; i != j.legs_.size(); ++i) {
    if (i != j.exit_ && j.legs_[i].can_exit_) {
      fn(j.legs_[i]);
    }
  }
}

bool has_other_exit(junction const& j) {
  auto has_other = false;
  for_each_other_exit(j, [&](junction::leg const&) { has_other = true; });
  return has_other;
}

bool is_faster_than_others(ways const& w,
                           junction const& j,
                           unsigned const factor) {
  auto const get_speed = [&](junction::leg const& l) {
    return static_cast<unsigned>(
        w.r_->way_properties_[l.way_].max_speed_km_per_h());
  };
  auto is_faster = true;
  for_each_other_exit(j, [&](junction::leg const& l) {
    is_faster &= get_speed(l) * factor < get_speed(j.exit());
  });
  return is_faster;
}

std::uint8_t get_turns(ways const& w, turn_lanes_idx_t const lanes) {
  auto turns = std::uint8_t{0U};
  if (lanes != turn_lanes_idx_t::invalid()) {
    for (auto const lane : w.turn_lanes_[lanes]) {
      turns |= lane;
    }
  }
  return turns;
}

bool leaves_turn_lane(ways const& w,
                      junction const& j,
                      std::uint8_t const lane,
                      bool const is_dedicated) {
  auto const is_turn_lane = [&](way_idx_t const way, direction const dir) {
    auto const lanes = get_turns(w, w.get_turn_lanes(way, dir)) &
                       ~to_turn_lane(relative_direction::kTurnAround);
    return (lanes & lane) != 0U && (!is_dedicated || (lanes & ~lane) == 0U);
  };
  return is_turn_lane(j.from_way_, j.from_dir_) &&
         !is_turn_lane(j.exit().way_, j.exit().dir_);
}

bool is_merging_onto_through_street(ways const& w, junction const& j) {
  auto const legs = std::span{j.legs_};
  auto const side = j.exit().angle_ > 0.0 ? legs.subspan(j.exit_ + 1U)
                                          : legs.subspan(1U, j.exit_ - 1U);
  return utl::any_of(side, [&](junction::leg const& l) {
    return has_same_name(w, l.way_, j.exit().way_) &&
           std::abs(normalize_angle(j.exit().angle_ - l.angle_ + 180.0)) < 20.0;
  });
}

instruction get_real_turn_instruction(ways const& w, junction const& j) {
  auto const is_same_street = has_same_name(w, j.from_way_, j.exit().way_);
  if (j.legs_.size() <= 2U ||
      (is_same_street && is_faster_than_others(w, j, 2U))) {
    return {};
  }
  return get_turn(j.exit().angle_);
}

instruction get_slight_turn_instruction(ways const& w, junction const& j) {
  constexpr auto const kMaxContinueAngle = 50.0;

  auto const& exit = j.exit();
  auto const is_same_street = has_same_name(w, j.from_way_, exit.way_);

  auto other = std::optional<junction::leg>{};
  for_each_other_exit(j, [&](junction::leg const& l) {
    if (std::abs(l.angle_) <= kMaxContinueAngle &&
        (!other.has_value() || std::abs(l.angle_) < std::abs(other->angle_))) {
      other = l;
    }
  });

  if (!other.has_value()) {
    if (is_merging_onto_through_street(w, j)) {
      if (!is_same_street && leaves_turn_lane(w, j, kLeftTurnLanes, true)) {
        return {maneuver::kTurn, relative_direction::kLeft};
      } else if (!is_same_street &&
                 leaves_turn_lane(w, j, kRightTurnLanes, true)) {
        return {maneuver::kTurn, relative_direction::kRight};
      } else if (is_ramp(w, j.from_way_) && !get_props(w, exit.way_).is_link_) {
        return {maneuver::kRampOn, exit.angle_ > 0.0
                                       ? relative_direction::kRight
                                       : relative_direction::kLeft};
      }
    }
    return {};
  }

  if (is_same_street && std::abs(exit.angle_) < std::abs(other->angle_)) {
    return {};
  }

  if (has_same_name(w, other->way_, j.from_way_)) {
    auto const is_left = other->angle_ < exit.angle_;
    auto const next = is_left ? j.exit_ - 1U : j.exit_ + 1U;
    auto const has_relevant_next =
        next != 0U && next != j.legs_.size() &&
        !is_more_important(get_props(w, exit.way_).road_class_,
                           get_props(w, j.legs_[next].way_).road_class_, 2U);
    if (!has_relevant_next &&
        (is_same_street ||
         leaves_turn_lane(w, j, is_left ? kLeftTurnLanes : kRightTurnLanes,
                          false))) {
      return stay(is_left ? relative_direction::kLeft
                          : relative_direction::kRight);
    }
  }

  return get_turn(exit.angle_);
}

instruction get_instruction(ways const& w,
                            junction const& j,
                            mode const next_mode) {
  if (j.exit_ == 0U) {
    return {maneuver::kTurn, relative_direction::kTurnAround};
  }
  if (auto const i = get_roundabout_instruction(w, j); i.has_value()) {
    return *i;
  }
  if (auto const i = get_motorway_instruction(w, j); i.has_value()) {
    return *i;
  }
  if (is_pedestrian(next_mode)) {
    if (auto const i = get_stairs_instruction(w, j); i.has_value()) {
      return *i;
    }
    if (auto const i = get_crossing_instruction(w, j); i.has_value()) {
      return *i;
    }
  }
  return is_turn(j.exit().angle_) ? get_real_turn_instruction(w, j)
                                  : get_slight_turn_instruction(w, j);
}

std::uint8_t get_matching_turn(std::uint8_t const turns,
                               std::span<double const> const exits,
                               std::size_t const exit) {
  constexpr auto const kMaxDiff = 90.0;

  if (static_cast<std::size_t>(std::popcount(turns)) != exits.size()) {
    return 0U;
  }

  auto matching = std::uint8_t{0U};
  auto is_plausible = true;
  auto i = std::size_t{0U};
  utl::for_each_set_bit(turns, [&](unsigned const bit) {
    auto const angle = 45.0 * (4.0 - bit);
    is_plausible &= std::abs(angle - exits[i]) < kMaxDiff;
    if (i++ == exit) {
      matching = static_cast<std::uint8_t>(1U << bit);
    }
  });
  return is_plausible ? matching : std::uint8_t{0U};
}

void set_lanes(ways const& w, junction const& j, instruction& x) {
  auto const lanes = w.get_turn_lanes(j.from_way_, j.from_dir_);
  if (lanes == turn_lanes_idx_t::invalid() || j.exit_ == 0U ||
      x.maneuver_ == maneuver::kNone) {
    return;
  }

  auto exits = std::vector<double>{};
  auto exit = std::size_t{0U};
  for (auto i = std::size_t{1U}; i != j.legs_.size(); ++i) {
    auto const& l = j.legs_[i];
    if (i == j.exit_) {
      exit = exits.size();
    } else if (!l.can_exit_) {
      continue;
    }
    if (w.get_turn_lanes(l.way_, l.dir_) == lanes) {
      return;
    }
    exits.push_back(l.angle_);
  }

  auto const turns = static_cast<std::uint8_t>(
      get_turns(w, lanes) & ~to_turn_lane(relative_direction::kTurnAround));
  auto turn = get_matching_turn(turns, exits, exit);
  if (turn == 0U && exits.size() > 1U) {
    auto const get_side = [](double const angle) {
      return is_straight(angle) ? kThroughLane
             : angle > 0.0      ? kLeftTurnLanes
                                : kRightTurnLanes;
    };
    auto const side = get_side(exits[exit]);
    auto const is_other_side = [&](double const angle) {
      return get_side(angle) != side;
    };
    exit -= static_cast<std::size_t>(
        std::count_if(begin(exits), begin(exits) + exit, is_other_side));
    utl::erase_if(exits, is_other_side);
    turn = get_matching_turn(turns & side, exits, exit);
  }

  if (turn == 0U) {
    return;
  }
  x.lanes_ = lanes;
  for (auto const [i, lane] : utl::enumerate(w.turn_lanes_[lanes])) {
    if ((lane & turn) != 0U) {
      x.valid_lanes_ |= 1U << i;
    }
  }
}

using junctions_t = std::vector<std::optional<junction>>;

void count_roundabout_exits(ways const& w,
                            path& p,
                            junctions_t const& junctions) {
  auto n_exits = std::uint16_t{0U};
  for (auto i = 0U; i != junctions.size(); ++i) {
    auto const& j = junctions[i];
    if (!j.has_value() || !get_props(w, j->from_way_).is_roundabout_) {
      n_exits = 0U;
      continue;
    }

    n_exits += utl::any_of(j->legs_, [&](junction::leg const& l) {
      return l.can_exit_ && !get_props(w, l.way_).is_roundabout_;
    });

    auto& x = p.segments_[i].instruction_;
    if (x.maneuver_ == maneuver::kExitRoundabout) {
      x.exit_number_ = n_exits;
    }
  }
}

void merge_u_turns(ways const& w, path& p, junctions_t const& junctions) {
  constexpr auto const kMaxBridgeLength = distance_t{15U};
  constexpr auto const kMinAngle = 170.0;

  for (auto i = 0U; i + 1U < junctions.size(); ++i) {
    auto& a = p.segments_[i];
    auto& b = p.segments_[i + 1U];
    if (a.instruction_.maneuver_ == maneuver::kTurn &&
        b.instruction_.maneuver_ == maneuver::kTurn &&
        b.dist_ <= kMaxBridgeLength &&
        std::abs(junctions[i]->exit().angle_ +
                 junctions[i + 1U]->exit().angle_) >= kMinAngle &&
        has_same_name(w, junctions[i]->from_way_,
                      junctions[i + 1U]->exit().way_)) {
      a.instruction_.direction_ = relative_direction::kTurnAround;
      b.instruction_ = {};
    }
  }
}

bool is_slight_turn(instruction const& i) {
  using enum relative_direction;
  return (i.maneuver_ == maneuver::kStay &&
          (i.direction_ == kLeft || i.direction_ == kRight)) ||
         (i.maneuver_ == maneuver::kTurn &&
          (i.direction_ == kSlightLeft || i.direction_ == kSlightRight));
}

void merge_bends(ways const& w, path& p, junctions_t const& junctions) {
  constexpr auto const kMaxLength = distance_t{25U};

  for (auto i = 0U; i != junctions.size(); ++i) {
    auto& a = p.segments_[i].instruction_;
    if (!is_slight_turn(a)) {
      continue;
    }

    auto const is_left = a.direction_ == relative_direction::kLeft ||
                         a.direction_ == relative_direction::kSlightLeft;
    auto const is_same_side = [&](junction::leg const& l) {
      return !is_straight(l.angle_) && (l.angle_ > 0.0) == is_left;
    };
    auto has_other_on_same_side = false;
    for_each_other_exit(*junctions[i], [&](junction::leg const& l) {
      has_other_on_same_side |= is_same_side(l);
    });
    if (has_other_on_same_side || !is_same_side(junctions[i]->exit())) {
      continue;
    }

    auto angle = junctions[i]->exit().angle_;
    auto distance = distance_t{0U};
    auto last = i;
    for (auto j = i + 1U; j != junctions.size(); ++j) {
      auto const m = p.segments_[j].instruction_.maneuver_;
      distance += p.segments_[j].dist_;
      if (distance > kMaxLength || !junctions[j].has_value() ||
          (m != maneuver::kNone && m != maneuver::kContinue &&
           (m != maneuver::kTurn || has_other_exit(*junctions[j])))) {
        break;
      }
      angle += junctions[j]->exit().angle_;
      last = j;
    }

    if (last != i && is_turn(angle) && (angle > 0.0) == is_left) {
      a.maneuver_ = maneuver::kTurn;
      a.direction_ = get_relative_direction(angle);
      a.street_ = w.way_names_[junctions[last]->exit().way_];
      for (auto j = i + 1U; j <= last; ++j) {
        p.segments_[j].instruction_ = {};
      }
    }
  }
}

void merge_crossings(path& p) {
  constexpr auto const kMaxDistance = distance_t{25U};

  auto prev = std::optional<string_idx_t>{};
  auto distance = distance_t{0U};
  for (auto& s : p.segments_) {
    distance += s.dist_;
    if (s.instruction_.maneuver_ != maneuver::kCrossing) {
      continue;
    }
    if (prev == s.instruction_.street_ && distance <= kMaxDistance) {
      s.instruction_ = {};
    } else {
      prev = s.instruction_.street_;
      distance = 0U;
    }
  }
}

void merge_stairs(ways const& w, path& p, junctions_t const& junctions) {
  constexpr auto const kMaxLandingLength = distance_t{10U};

  auto prev = std::optional<vertical_direction>{};
  auto landing = distance_t{0U};
  for (auto i = 0U; i != junctions.size(); ++i) {
    auto& s = p.segments_[i];
    auto const way = get_way(s);
    auto const is_on_stairs =
        way != way_idx_t::invalid() && w.r_->way_properties_[way].is_steps();
    landing = is_on_stairs ? distance_t{0U} : landing + s.dist_;

    auto& x = s.instruction_;
    if (x.maneuver_ == maneuver::kStairs) {
      if (prev == x.vertical_direction_ && landing <= kMaxLandingLength &&
          x.direction_ == relative_direction::kStraight) {
        x = {};
      } else {
        prev = x.vertical_direction_;
      }
    } else if (x.maneuver_ != maneuver::kNone) {
      prev = std::nullopt;
    }
  }
}

bool is_elevator(ways const& w, path::segment const& s) {
  auto const way = get_way(s);
  return way != way_idx_t::invalid() &&
         w.r_->way_properties_[way].is_elevator();
}

std::optional<level_t> get_level(ways const& w,
                                 path::segment const& s,
                                 bool const is_end) {
  auto const way = get_way(s);
  if (way == way_idx_t::invalid() || is_elevator(w, s)) {
    return std::nullopt;
  }

  auto const& p = w.r_->way_properties_[way];
  if (p.from_level() == p.to_level()) {
    return p.is_steps() ? std::nullopt : std::optional{p.from_level()};
  }

  auto const dir = get_vertical_direction(w, way, get_dir(s));
  if ((!p.is_steps() && !p.is_ramp()) || dir == vertical_direction::kNone) {
    return std::nullopt;
  }
  return (dir == vertical_direction::kUp) == is_end ? p.to_level()
                                                    : p.from_level();
}

std::pair<std::optional<level_t>, std::optional<level_t>> get_levels(
    ways const& w,
    std::span<path::segment const> segments,
    std::size_t const i) {
  auto const find_level = [&](auto&& range,
                              bool const is_end) -> std::optional<level_t> {
    for (auto const& s : range) {
      if (auto const level = get_level(w, s, is_end); level.has_value()) {
        return level;
      }
    }
    return std::nullopt;
  };
  return {find_level(segments.first(i + 1U) | std::views::reverse, true),
          find_level(segments.subspan(i + 1U), false)};
}

void set_stairs_directions(ways const& w, path& p) {
  for (auto i = 0U; i != p.segments_.size(); ++i) {
    auto& x = p.segments_[i].instruction_;
    if (x.maneuver_ != maneuver::kStairs ||
        x.vertical_direction_ != vertical_direction::kNone) {
      continue;
    }
    auto const [from, to] = get_levels(w, p.segments_, i);
    if (from.has_value() && to.has_value()) {
      x.vertical_direction_ = get_vertical_direction(*from, *to);
    }
  }
}

std::uint8_t get_n_floors(ways const& w,
                          node_idx_t const elevator,
                          level_t const from,
                          level_t const to) {
  auto const diff = std::abs(to.to_float() - from.to_float());
  return w.r_->node_properties_[elevator].is_multi_level() &&
                 diff == std::floor(diff)
             ? static_cast<std::uint8_t>(diff)
             : std::uint8_t{0U};
}

void set_elevators(ways const& w, path& p, junctions_t const& junctions) {
  auto const segments = std::span{p.segments_};
  for (auto i = 0U; i != junctions.size(); ++i) {
    if (!junctions[i].has_value() || is_elevator(w, segments[i])) {
      continue;
    }

    auto const& next = segments[i + 1U];
    auto const elevator = is_elevator(w, next)
                              ? w.r_->way_nodes_[get_way(next)].front()
                              : segments[i].to_;
    if (!w.r_->node_properties_[elevator].is_elevator()) {
      continue;
    }

    auto const levels = get_levels(w, segments, i);
    auto const from = levels.first.value_or(kNoLevel);
    auto const to = levels.second.value_or(kNoLevel);
    auto const dir = get_vertical_direction(from, to);
    if (dir == vertical_direction::kNone &&
        (from != kNoLevel || to != kNoLevel)) {
      continue;
    }

    segments[i].instruction_ = {
        .maneuver_ = maneuver::kElevator,
        .vertical_direction_ = dir,
        .n_floors_ = get_n_floors(w, elevator, from, to)};
    for (auto j = i + 1U; j != junctions.size() && is_elevator(w, segments[j]);
         ++j) {
      segments[j].instruction_ = {};
    }
  }
}

bool leads_to_street(instruction const& i) {
  switch (i.maneuver_) {
    case maneuver::kContinue:
    case maneuver::kTurn:
    case maneuver::kStay:
    case maneuver::kRampOn:
    case maneuver::kRampOff:
    case maneuver::kExitRoundabout:
      return i.direction_ != relative_direction::kTurnAround;
    default: return false;
  }
}

void set_street_names(ways const& w, path& p) {
  constexpr auto const kMaxUnnamedLength = distance_t{100U};

  for (auto i = 0U; i != p.segments_.size(); ++i) {
    auto& x = p.segments_[i].instruction_;
    if (!leads_to_street(x) || x.street_ != string_idx_t::invalid()) {
      continue;
    }
    auto distance = distance_t{0U};
    for (auto j = i + 1U;
         j != p.segments_.size() && distance <= kMaxUnnamedLength; ++j) {
      auto const& next = p.segments_[j];
      auto const way = get_way(next);
      auto const is_on_ramp = way != way_idx_t::invalid() && is_ramp(w, way);
      if (!is_on_ramp && way != way_idx_t::invalid() &&
          w.way_names_[way] != string_idx_t::invalid()) {
        x.street_ = w.way_names_[way];
        break;
      }
      if (!is_on_ramp && next.instruction_.maneuver_ != maneuver::kNone) {
        break;
      }
      distance += is_on_ramp ? distance_t{0U} : next.dist_;
    }
  }
}

std::optional<junction> get_junction(ways const& w,
                                     path::segment const& from,
                                     path::segment const& to) {
  if (from.to_ == node_idx_t::invalid() || from.to_ != to.from_ ||
      get_way(from) == way_idx_t::invalid() ||
      get_way(to) == way_idx_t::invalid()) {
    return std::nullopt;
  }
  return get_junction(w, get_way(from), get_dir(from), from.to_, get_way(to),
                      get_dir(to), from.mode_);
}

void annotate_instructions(ways const& w, path& p) {
  if (p.segments_.empty()) {
    return;
  }

  auto junctions = junctions_t(p.segments_.size() - 1U);
  for (auto i = 0U; i != junctions.size(); ++i) {
    auto& s = p.segments_[i];
    auto const& next = p.segments_[i + 1U];
    junctions[i] = get_junction(w, s, next);
    s.instruction_ = junctions[i].has_value()
                         ? get_instruction(w, *junctions[i], next.mode_)
                         : instruction{};
    if (junctions[i].has_value() &&
        (s.mode_ == mode::kCar || s.mode_ == mode::kHgv)) {
      set_lanes(w, *junctions[i], s.instruction_);
    }
  }
  p.segments_.back().instruction_ = {maneuver::kDestination};

  set_elevators(w, p, junctions);
  set_stairs_directions(w, p);
  count_roundabout_exits(w, p, junctions);
  merge_u_turns(w, p, junctions);
  merge_bends(w, p, junctions);
  merge_crossings(p);
  merge_stairs(w, p, junctions);
  set_street_names(w, p);
}

}  // namespace osr

#pragma once

#include <optional>
#if defined(_WIN32) || defined(_WIN64)
#include "windows.h"

#include "Memoryapi.h"
#define mlock(addr, size) VirtualLock((LPVOID)addr, (SIZE_T)size)
#else
#include <sys/mman.h>
#endif
#include <algorithm>
#include <array>
#include <filesystem>
#include <initializer_list>
#include <optional>
#include <ranges>
#include <span>
#include <utility>
#include <vector>

#include "fmt/ranges.h"
#include "fmt/std.h"

#include "cista/memory_holder.h"
#include "cista/reflection/comparable.h"

#include "utl/enumerate.h"
#include "utl/equal_ranges_linear.h"
#include "utl/helpers/algorithm.h"
#include "utl/progress_tracker.h"
#include "utl/timer.h"
#include "utl/verify.h"
#include "utl/zip.h"

#include "osr/conditional.h"
#include "osr/point.h"
#include "osr/routing/instructions/meta/visited_junction.h"
#include "osr/routing/instructions/meta/way_segment.h"
#include "osr/routing/mode.h"
#include "osr/routing/turns.h"
#include "osr/types.h"
#include "osr/util/multi_counter.h"

namespace date {
class time_zone;
}

namespace osr {

using timezone_cache_t = std::vector<date::time_zone const*>;

struct resolved_restriction {
  enum class type { kNo, kOnly } type_;
  way_idx_t from_, to_;
  node_idx_t via_;
  bool applies_to_default_{true};
  bool applies_to_bus_{true};
  bool applies_to_hgv_{true};
  conditional_condition_set_idx_t condition_set_{
      conditional_condition_set_idx_t::invalid()};
};

struct restriction {
  friend bool operator==(restriction, restriction) = default;

  template <std::size_t NMaxTypes>
  friend constexpr auto static_type_hash(
      restriction const*, cista::hash_data<NMaxTypes> h) noexcept {
    return h.combine(cista::hash("restriction v1.1"));
  }

  template <typename Ctx>
  friend void serialize(Ctx&, restriction const*, cista::offset_t) {}

  template <typename Ctx>
  friend void deserialize(Ctx const&, restriction*) {}

  static_assert(kMaxWaysPerNode <= 32U, "from_ / to_ hold a way position");

  way_pos_t from_ : 5;
  way_pos_t to_ : 5;
  way_pos_t applies_to_default_ : 1;
  way_pos_t applies_to_bus_ : 1;
  way_pos_t applies_to_hgv_ : 1;
  conditional_condition_set_idx_t condition_set_{
      conditional_condition_set_idx_t::invalid()};
};

static_assert(sizeof(restriction) == 8U);

enum class hgv_info_field : std::uint16_t {
  kAccessFwd = 1U << 0U,
  kAccessBwd = 1U << 1U,
  kMaxSpeed = 1U << 2U,
  kMaxLength = 1U << 3U,
  kMaxWeightRating = 1U << 4U,
  kMaxHeight = 1U << 5U,
  kMaxWidth = 1U << 6U,
  kMaxWeight = 1U << 7U,
  kMaxAxleLoad = 1U << 8U,
  kMaxAxles = 1U << 9U,
  kHazmat = 1U << 10U,
  kHazmatWater = 1U << 11U,
  kTrailer = 1U << 12U,
};

constexpr std::uint16_t to_mask(hgv_info_field const field) {
  return static_cast<std::uint16_t>(field);
}

struct hgv_way_info {
  friend bool operator==(hgv_way_info, hgv_way_info) = default;

  template <std::size_t NMaxTypes>
  friend constexpr auto static_type_hash(
      hgv_way_info const*, cista::hash_data<NMaxTypes> h) noexcept {
    return h.combine(cista::hash("hgv_way_info v1"));
  }

  template <typename Ctx>
  friend void serialize(Ctx&, hgv_way_info const*, cista::offset_t) {}

  template <typename Ctx>
  friend void deserialize(Ctx const&, hgv_way_info*) {}

  constexpr bool has(hgv_info_field const field) const {
    return (fields_ & to_mask(field)) != 0U;
  }

  constexpr access_value hgv_access_fwd() const {
    return static_cast<access_value>(hgv_access_fwd_);
  }

  constexpr access_value hgv_access_bwd() const {
    return static_cast<access_value>(hgv_access_bwd_);
  }

  constexpr access_value hazmat_access() const {
    return static_cast<access_value>(hazmat_access_);
  }

  constexpr access_value hazmat_water_access() const {
    return static_cast<access_value>(hazmat_water_access_);
  }

  constexpr access_value trailer_access() const {
    return static_cast<access_value>(trailer_access_);
  }

  std::uint16_t fields_{0U};
  std::uint8_t hgv_access_fwd_{
      static_cast<std::uint8_t>(access_value::kUnknown)};
  std::uint8_t hgv_access_bwd_{
      static_cast<std::uint8_t>(access_value::kUnknown)};
  std::uint8_t hazmat_access_{
      static_cast<std::uint8_t>(access_value::kUnknown)};
  std::uint8_t hazmat_water_access_{
      static_cast<std::uint8_t>(access_value::kUnknown)};
  std::uint8_t trailer_access_{
      static_cast<std::uint8_t>(access_value::kUnknown)};
  std::uint8_t maxspeed_km_h_{0U};
  std::uint8_t maxaxles_{0U};
  std::uint16_t maxlength_cm_{0U};
  std::uint16_t maxweightrating_100kg_{0U};
  std::uint16_t maxheight_cm_{0U};
  std::uint16_t maxwidth_cm_{0U};
  std::uint16_t maxweight_100kg_{0U};
  std::uint16_t maxaxleload_100kg_{0U};
};

struct way_instruction_properties {

  template <std::size_t NMaxTypes>
  friend constexpr auto static_type_hash(
      way_instruction_properties const*,
      cista::hash_data<NMaxTypes> h) noexcept {
    return h.combine(cista::hash("way_instruction_properties v1"));
  }

  template <typename Ctx>
  friend void serialize(Ctx&,
                        way_instruction_properties const*,
                        cista::offset_t) {}

  template <typename Ctx>
  friend void deserialize(Ctx const&, way_instruction_properties*) {}

  constexpr highway get_highway() const {
    return static_cast<highway>(highway_);
  }

  constexpr junction get_junction() const {
    return static_cast<junction>(junction_);
  }

  constexpr bool is_link() const { return is_link_ == 1U; }

  constexpr bool is_footway_crossing() const {
    return is_footway_crossing_ == 1U;
  }

  constexpr std::uint8_t lanes_forward() const { return lanes_forward_; }

  constexpr std::uint8_t lanes_backward() const { return lanes_backward_; }

  constexpr bool has_lanes() const {
    return lanes_forward_ != 0 || lanes_backward_ != 0;
  }

  constexpr bool is_stairs() const {
    return is_stairs_up_ == 1U || is_stairs_down_ == 1U;
  }

  constexpr bool is_stairs_up() const { return is_stairs_up_ == 1U; }

  constexpr bool is_stairs_down() const { return is_stairs_down_ == 1U; }

  constexpr bool has_left_turn_lane(direction const dir) const {
    return (static_cast<std::uint8_t>(dir == direction::kForward
                                          ? turn_lanes_forward_
                                          : turn_lanes_backward_) &
            1U) != 0;
  }

  constexpr bool has_through_lane(direction const dir) const {
    return (static_cast<std::uint8_t>(dir == direction::kForward
                                          ? turn_lanes_forward_
                                          : turn_lanes_backward_) &
            2U) != 0;
  }

  constexpr bool has_right_turn_lane(direction const dir) const {
    return (static_cast<std::uint8_t>(dir == direction::kForward
                                          ? turn_lanes_forward_
                                          : turn_lanes_backward_) &
            4U) != 0;
  }

  std::uint8_t highway_ : 3;
  std::uint8_t is_link_ : 1;
  std::uint8_t junction_ : 2;
  std::uint8_t is_footway_crossing_ : 1;
  std::uint8_t is_stairs_down_ : 1;
  std::uint8_t is_stairs_up_ : 1;

  /*
   * Bitmask representations for turn lane configurations mapping from OSM keys:
   * (turn:lanes, turn:lanes:forward, turn:lanes:backward, turn:lanes:both_ways)
   *
   * Each 3-bit field uses the following layout:
   * [ Bit 2 ] [ Bit 1 ] [ Bit 0 ]
   * |         |         |
   * |         |         +-- Leftish turn lane exists (e.g., left, sharp_left,
   * slight_left) |         +------------ Through lane exists    (e.g., through)
   * +---------------------- Rightish turn lane exists (e.g., right,
   * sharp_right, slight_right)
   *
   * Example: 0b101 (5) means there are left and right turn lanes, but no
   * through lane.
   */
  std::uint8_t turn_lanes_forward_ : 3;
  std::uint8_t turn_lanes_backward_ : 3;

  std::uint8_t reserved_ : 1;
  std::uint8_t lanes_forward_ : 4;
  std::uint8_t lanes_backward_ : 4;
};

static_assert(sizeof(way_instruction_properties) == 3);

struct way_properties {
  constexpr bool is_accessible() const {
    return is_car_accessible() || is_bike_accessible() ||
           is_foot_accessible() || is_bus_accessible() ||
           is_railway_accessible() || is_ferry_accessible() || has_hgv_info() ||
           has_conditionals();
  }
  constexpr bool is_car_accessible() const { return is_car_accessible_; }
  constexpr bool is_bike_accessible() const { return is_bike_accessible_; }
  constexpr bool has_bike_penalty() const { return has_bike_penalty_; }
  constexpr bool is_foot_accessible() const { return is_foot_accessible_; }
  constexpr bool has_foot_penalty() const { return has_foot_penalty_; }
  constexpr bool is_bus_accessible() const { return is_bus_accessible_; }
  constexpr bool has_bus_penalty() const { return has_bus_penalty_; }
  constexpr bool is_railway_accessible() const {
    return is_railway_accessible_;
  }
  constexpr bool has_railway_penalty() const { return has_railway_penalty_; }
  constexpr bool is_ferry_accessible() const { return is_ferry_accessible_; }
  constexpr bool is_big_street() const { return is_big_street_; }
  constexpr bool is_destination() const { return is_destination_; }
  constexpr bool is_oneway_car() const { return is_oneway_car_; }
  constexpr bool is_oneway_bike() const { return is_oneway_bike_; }
  constexpr bool is_oneway_bus_psv() const { return is_oneway_bus_psv_; }
  constexpr bool is_oneway_reverse() const { return is_oneway_reverse_; }
  constexpr bool is_oneway_direction_allowed(bool const is_oneway,
                                             direction const dir) const {
    return !is_oneway || dir == (is_oneway_reverse_ ? direction::kBackward
                                                    : direction::kForward);
  }
  constexpr bool is_car_direction_allowed(direction const dir) const {
    return is_oneway_direction_allowed(is_oneway_car(), dir);
  }
  constexpr bool is_bike_direction_allowed(direction const dir) const {
    return is_oneway_direction_allowed(is_oneway_bike(), dir);
  }
  constexpr bool is_bus_psv_direction_allowed(direction const dir) const {
    return is_oneway_direction_allowed(is_oneway_bus_psv(), dir);
  }
  constexpr bool is_elevator() const { return is_elevator_; }
  constexpr bool is_steps() const { return is_steps_; }
  constexpr bool is_ramp() const { return is_ramp_; }
  constexpr bool is_parking() const { return is_parking_; }
  constexpr bool has_toll() const { return has_toll_; }
  constexpr bool is_sidewalk_separate() const { return is_sidewalk_separate_; }
  constexpr bool in_route() const { return in_route_; }
  constexpr bool has_hgv_info() const { return has_hgv_info_; }
  constexpr bool has_conditionals() const { return has_conditionals_; }
  constexpr bool is_in_low_emission_zone() const {
    return is_in_low_emission_zone_;
  }
  constexpr bool is_detour() const { return is_detour_; }
  constexpr std::uint16_t max_speed_km_per_h() const {
    return to_kmh(static_cast<speed_limit>(speed_limit_));
  }
  constexpr float max_speed_s_per_m() const {
    return to_seconds_per_meter(static_cast<speed_limit>(speed_limit_));
  }
  constexpr level_t from_level() const { return level_t{from_level_}; }
  constexpr level_t to_level() const { return level_t{to_level_}; }

  template <std::size_t NMaxTypes>
  friend constexpr auto static_type_hash(
      way_properties const*, cista::hash_data<NMaxTypes> h) noexcept {
    return h.combine(cista::hash("way_properties v1.4"));
  }

  template <typename Ctx>
  friend void serialize(Ctx&, way_properties const*, cista::offset_t) {}

  template <typename Ctx>
  friend void deserialize(Ctx const&, way_properties*) {}

  std::uint8_t is_foot_accessible_ : 1;
  std::uint8_t is_bike_accessible_ : 1;
  std::uint8_t is_car_accessible_ : 1;
  std::uint8_t is_destination_ : 1;
  std::uint8_t is_oneway_car_ : 1;
  std::uint8_t is_oneway_bike_ : 1;
  std::uint8_t is_elevator_ : 1;
  std::uint8_t is_steps_ : 1;

  std::uint8_t speed_limit_ : 3;
  std::uint8_t is_platform_ : 1;  // only used during extract
  std::uint8_t is_parking_ : 1;
  std::uint8_t is_ramp_ : 1;
  std::uint8_t is_sidewalk_separate_ : 1;
  std::uint8_t motor_vehicle_no_ : 1;

  std::uint8_t from_level_ : 6;
  std::uint8_t has_toll_ : 1;
  std::uint8_t is_big_street_ : 1;

  std::uint8_t to_level_ : 6;
  std::uint8_t is_bus_accessible_ : 1;
  std::uint8_t in_route_ : 1;

  std::uint8_t is_railway_accessible_ : 1;
  std::uint8_t is_oneway_bus_psv_ : 1;
  std::uint8_t is_incline_down_ : 1;
  std::uint8_t has_bus_penalty_ : 1;
  std::uint8_t is_ferry_accessible_ : 1;
  std::uint8_t has_railway_penalty_ : 1;
  std::uint8_t has_hgv_info_ : 1;
  std::uint8_t has_conditionals_ : 1;
  std::uint8_t is_in_low_emission_zone_ : 1;
  std::uint8_t is_detour_ : 1;
  std::uint8_t is_oneway_reverse_ : 1;
  std::uint8_t has_foot_penalty_ : 1;
  std::uint8_t has_bike_penalty_ : 1;
};

static_assert(sizeof(way_properties) == 6);

struct node_properties {
  constexpr bool is_car_accessible() const { return is_car_accessible_; }
  constexpr bool is_bike_accessible() const { return is_bike_accessible_; }
  constexpr bool is_walk_accessible() const { return is_foot_accessible_; }
  constexpr bool is_wheelchair_accessible() const {
    return is_wheelchair_accessible_;
  }
  constexpr bool is_bus_accessible() const { return is_bus_accessible_; }
  constexpr bool has_bus_penalty() const { return has_bus_penalty_; }
  constexpr bool is_elevator() const { return is_elevator_; }
  constexpr bool is_multi_level() const { return is_multi_level_; }
  constexpr bool is_entrance() const { return is_entrance_; }
  constexpr bool is_parking() const { return is_parking_; }
  constexpr bool is_steps() const { return is_steps_; }
  // Passable: a gate without access tags. Not passable: a private barrier,
  // passable at a high cost.
  constexpr bool has_barrier_cost() const { return has_barrier_cost_; }

  constexpr level_t from_level() const { return level_t{from_level_}; }
  constexpr level_t to_level() const { return level_t{to_level_}; }

  template <std::size_t NMaxTypes>
  friend constexpr auto static_type_hash(
      node_properties const*, cista::hash_data<NMaxTypes> h) noexcept {
    return h.combine(cista::hash("node_properties v2"));
  }

  template <typename Ctx>
  friend void serialize(Ctx&, node_properties const*, cista::offset_t) {}

  template <typename Ctx>
  friend void deserialize(Ctx const&, node_properties*) {}

  std::uint8_t from_level_ : 6;
  std::uint8_t is_foot_accessible_ : 1;
  std::uint8_t is_wheelchair_accessible_ : 1;

  std::uint8_t is_bike_accessible_ : 1;
  std::uint8_t is_car_accessible_ : 1;
  std::uint8_t is_bus_accessible_ : 1;
  std::uint8_t is_elevator_ : 1;
  std::uint8_t is_entrance_ : 1;
  std::uint8_t is_multi_level_ : 1;
  std::uint8_t is_parking_ : 1;
  std::uint8_t is_steps_ : 1;

  std::uint8_t to_level_ : 6;
  std::uint8_t has_bus_penalty_ : 1;
  std::uint8_t has_barrier_cost_ : 1;
};

static_assert(sizeof(node_properties) == 3);

enum class component_class : std::uint8_t { kFoot, kBike, kCar };

// In enum order
constexpr auto kAllComponentClasses = std::array{
    component_class::kFoot, component_class::kBike, component_class::kCar};

constexpr auto kNumComponentClasses = kAllComponentClasses.size();

constexpr char const* to_str(component_class const c) {
  switch (c) {
    case component_class::kFoot: return "foot";
    case component_class::kBike: return "bike";
    case component_class::kCar: return "car";
  }
  std::unreachable();
}

constexpr bool is_accessible(component_class const c, way_properties const& p) {
  switch (c) {
    case component_class::kFoot:
      return p.is_foot_accessible() || p.has_foot_penalty();
    case component_class::kBike: return p.is_bike_accessible();
    case component_class::kCar: return p.is_car_accessible();
  }
  return false;
}

constexpr bool is_accessible_without_penalty(component_class const c,
                                             way_properties const& p) {
  switch (c) {
    case component_class::kFoot:
      return p.is_foot_accessible() && !p.has_foot_penalty();
    case component_class::kBike:
      return p.is_bike_accessible() && !p.has_bike_penalty();
    case component_class::kCar: return p.is_car_accessible();
  }
  return false;
}

constexpr bool has_penalty(component_class const c, way_properties const& p) {
  switch (c) {
    case component_class::kFoot:
      return p.is_foot_accessible() && p.has_foot_penalty();
    case component_class::kBike: return p.has_bike_penalty();
    case component_class::kCar: return false;
  }
  return false;
}

// Trunk roads up to this speed limit (in towns) count like other big streets.
inline constexpr auto kSlowTrunkMaxSpeed = 50U;

constexpr double trunk_cost_factor(way_properties const& p,
                                   double const factor) {
  return p.max_speed_km_per_h() > kSlowTrunkMaxSpeed ? factor : 1.0;
}

constexpr bool is_oneway(component_class const c, way_properties const& p) {
  switch (c) {
    case component_class::kFoot: return false;
    case component_class::kBike: return p.is_oneway_bike();
    case component_class::kCar: return p.is_oneway_car();
  }
  return false;
}

// Ways without a level count as level 0.
constexpr bool touches_ground(way_properties const& p) {
  auto const a = p.from_level().to_float();
  auto const b = p.to_level().to_float();
  return std::min(a, b) <= 0.0F && std::max(a, b) >= 0.0F;
}

constexpr bool is_on_level(way_properties const& p, level_t const lvl) {
  return p.from_level() == lvl || p.to_level() == lvl ||
         (lvl == level_t{0.F} && p.from_level() == kNoLevel &&
          p.to_level() == kNoLevel);
}

struct component_classes {
  constexpr component_classes() = default;
  constexpr component_classes(std::initializer_list<component_class> const cs) {
    for (auto const c : cs) {
      insert(c);
    }
  }

  constexpr void insert(component_class const c) { bits_ |= bit(c); }
  constexpr bool empty() const { return bits_ == 0U; }
  constexpr bool contains(component_class const c) const {
    return (bits_ & bit(c)) != 0U;
  }

private:
  static constexpr std::uint8_t bit(component_class const c) {
    return static_cast<std::uint8_t>(1U << static_cast<unsigned>(c));
  }

  std::uint8_t bits_{0U};
};

struct class_components {
  static constexpr auto kNoComponent = std::uint8_t{0U};
  static constexpr auto kException = std::uint8_t{255U};

  static class_components build(std::span<std::uint32_t const>,
                                std::span<std::uint32_t const>);

  // nullopt: single-way component or a way the class cannot use.
  std::optional<std::uint32_t> get(way_idx_t const w) const {
    auto const code = way_component_[w];
    if (code == kNoComponent) {
      return std::nullopt;
    }
    if (code != kException) {
      return code;
    }
    auto const it =
        std::lower_bound(begin(exception_way_), end(exception_way_), w);
    if (it == end(exception_way_) || *it != w) {
      return std::nullopt;
    }
    return exception_component_[static_cast<std::uint32_t>(
        std::distance(begin(exception_way_), it))];
  }

  bool is_connected(way_idx_t const a, way_idx_t const b) const {
    auto const id = get(a);
    return id.has_value() ? id == get(b) : a == b;
  }

  vec_map<way_idx_t, std::uint8_t> way_component_{};
  vec<way_idx_t> exception_way_{};  // sorted
  vec<std::uint32_t> exception_component_{};  // parallel to exception_way_
};

struct platforms;

struct ways {
  ways(std::filesystem::path, cista::mmap::protection);

  void add_restriction(std::vector<resolved_restriction>&);
  void compute_big_street_neighbors();
  void connect_ways();
  void build_class_components();

  std::optional<string_idx_t> find_string(std::string const& s) const {
    const auto it =
        std::find_if(begin(strings_), end(strings_),
                     [&s](const auto& str) { return str.view() == s; });
    if (it != end(strings_)) {
      return std::optional{string_idx_t{std::distance(begin(strings_), it)}};
    }

    return std::nullopt;
  }

  void morton_sort_ways(platforms*);

  std::optional<way_idx_t> find_way(osm_way_idx_t const i) const {
    auto const it =
        std::lower_bound(begin(osm_way_order_), end(osm_way_order_), i,
                         [&](way_idx_t const a, osm_way_idx_t const b) {
                           return osm_id_less(way_osm_idx_[a], b);
                         });
    return it != end(osm_way_order_) && way_osm_idx_[*it] == i
               ? std::optional{*it}
               : std::nullopt;
  }

  bool is_additional_node(osr::node_idx_t const n) const {
    return n != node_idx_t::invalid() && n >= n_nodes();
  }

  std::optional<node_idx_t> find_node_idx(osm_node_idx_t const i) const {
    auto const it =
        std::lower_bound(begin(osm_node_order_), end(osm_node_order_), i,
                         [&](node_idx_t const a, osm_node_idx_t const b) {
                           return node_to_osm_[a] < b;
                         });
    if (it == end(osm_node_order_) || node_to_osm_[*it] != i) {
      return std::nullopt;
    }
    return *it;
  }

  node_idx_t get_node_idx(osm_node_idx_t const i) const {
    auto const j = find_node_idx(i);
    utl::verify(j.has_value(), "osm node {} not found", i);
    return *j;
  }

  point get_node_pos(node_idx_t const i) const {
    return r_->node_positions_.at(i);
  }

  std::optional<std::int64_t> get_osm_node(node_idx_t const n) const {
    return n != node_idx_t::invalid() && n < n_nodes()
               ? std::optional{decode_osm_id(node_to_osm_[n])}
               : std::nullopt;
  }

  std::optional<std::int64_t> get_osm_way(way_idx_t const way) const {
    return way != way_idx_t::invalid()
               ? std::optional{decode_osm_id(way_osm_idx_[way])}
               : std::nullopt;
  }

  cista::mmap mm(char const* file) {
    return cista::mmap{(p_ / file).generic_string().c_str(), mode_};
  }

  void sync();

  way_idx_t::value_t n_ways() const { return way_osm_idx_.size(); }
  node_idx_t::value_t n_nodes() const { return node_to_osm_.size(); }

  std::optional<std::string_view> get_access_restriction(way_idx_t) const;
  std::optional<std::string_view> get_elevator_ref(node_idx_t) const;

  std::filesystem::path p_;
  cista::mmap::protection mode_;

  struct routing {
    static constexpr auto const kMode =
        cista::mode::WITH_INTEGRITY | cista::mode::WITH_STATIC_VERSION;

    std::span<std::uint16_t const> get_node_in_way_idx(
        node_idx_t const n) const {
      return {node_in_way_idx_.data() + node_ways_.bucket_starts_[to_idx(n)],
              node_ways_[n].size()};
    }

    std::span<turn_bearing const> get_node_turn_bearings(
        node_idx_t const n) const {
      return {node_turn_bearings_.data() + node_ways_.bucket_starts_[to_idx(n)],
              node_ways_[n].size()};
    }

    std::span<std::uint16_t> get_node_in_way_idx(node_idx_t const n) {
      return {node_in_way_idx_.data() + node_ways_.bucket_starts_[to_idx(n)],
              node_ways_[n].size()};
    }

    std::span<turn_bearing> get_node_turn_bearings(node_idx_t const n) {
      return {node_turn_bearings_.data() + node_ways_.bucket_starts_[to_idx(n)],
              node_ways_[n].size()};
    }

    way_pos_t get_way_pos(node_idx_t const node, way_idx_t const way) const {
      auto const ways = node_ways_[node];
      for (auto i = way_pos_t{0U}; i != ways.size(); ++i) {
        if (ways[i] == way) {
          return i;
        }
      }
      return 0U;
    }

    way_pos_t get_way_pos(node_idx_t const node,
                          way_idx_t const way,
                          std::uint16_t const node_in_way_idx) const {
      auto const ways = node_ways_[node];
      for (auto i = way_pos_t{0U}; i != ways.size(); ++i) {
        if (ways[i] == way &&
            (i + 1U == ways.size() || ways[i] != ways[i + 1U] ||
             get_node_in_way_idx(node)[i] == node_in_way_idx)) {
          return i;
        }
      }
      return 0U;
    }

    template <direction SearchDir, bool IsBus = false, bool IsHgv = false>
    bool is_restricted(node_idx_t const n,
                       std::uint8_t const from,
                       std::uint8_t const to) const {
      auto const r = node_restrictions_[n];
      if (r.empty()) {
        return false;
      }

      auto const from_way =
          SearchDir == direction::kForward ? way_pos_t{from} : way_pos_t{to};
      auto const to_way =
          SearchDir == direction::kForward ? way_pos_t{to} : way_pos_t{from};

      return utl::any_of(r, [&](restriction const& x) {
        if constexpr (IsBus) {
          return x.from_ == from_way && x.to_ == to_way && x.applies_to_bus_ &&
                 x.condition_set_ == conditional_condition_set_idx_t::invalid();
        } else if constexpr (IsHgv) {
          return x.from_ == from_way && x.to_ == to_way && x.applies_to_hgv_ &&
                 x.condition_set_ == conditional_condition_set_idx_t::invalid();
        } else {
          return x.from_ == from_way && x.to_ == to_way &&
                 x.applies_to_default_ &&
                 x.condition_set_ == conditional_condition_set_idx_t::invalid();
        }
      });
    }

    template <bool IsBus = false, bool IsHgv = false>
    bool is_restricted(node_idx_t const n,
                       std::uint8_t const from,
                       std::uint8_t const to,
                       direction const search_dir) const {
      return search_dir == direction::kForward
                 ? is_restricted<direction::kForward, IsBus, IsHgv>(n, from, to)
                 : is_restricted<direction::kBackward, IsBus, IsHgv>(n, from,
                                                                     to);
    }

    bool is_loop(way_idx_t const w) const {
      return way_nodes_[w].back() == way_nodes_[w].front();
    }

    distance_t get_way_node_distance(way_idx_t const way,
                                     std::uint16_t const node) const {
      auto const v = way_node_dist_[way][node];
      if (v != std::numeric_limits<std::uint16_t>::max()) {
        [[likely]] return distance_t{v};
      } else {
        auto const it = std::lower_bound(begin(long_way_node_dist_),
                                         end(long_way_node_dist_),
                                         long_distance{way, node, 0U});
        if (it != end(long_way_node_dist_) && it->way_ == way &&
            it->node_ == node) {
          return it->distance_;
        }
        throw utl::fail("long distance not found for way {} node {}",
                        to_idx(way), node);
      }
    }

    quantized_angle_t get_turn_angle(node_idx_t const n,
                                     way_pos_t const from,
                                     direction const from_dir,
                                     way_pos_t const to,
                                     direction const to_dir) const {
      auto const bearings = get_node_turn_bearings(n);
      return osr::get_turn_angle(bearings[from], from_dir, bearings[to],
                                 to_dir);
    }

    static cista::wrapped<routing> read(std::filesystem::path const&);
    void write(std::filesystem::path const&) const;

    hgv_way_info const* get_hgv_info(way_idx_t const way) const {
      if (!way_properties_[way].has_hgv_info()) {
        return nullptr;
      }
      auto const it = std::lower_bound(
          begin(way_hgv_info_), end(way_hgv_info_), way,
          [](auto const& entry, auto const& key) { return entry.first < key; });
      utl::verify(it != end(way_hgv_info_) && it->first == way,
                  "missing HGV info for way {}", way);
      return &it->second;
    }

    way_conditional_restrictions const* get_conditional_restrictions(
        way_idx_t const way) const {
      if (!way_properties_[way].has_conditionals()) {
        return nullptr;
      }
      auto const it = std::lower_bound(
          begin(way_conditionals_), end(way_conditionals_), way,
          [](auto const& entry, auto const& key) { return entry.first < key; });
      utl::verify(it != end(way_conditionals_) && it->first == way,
                  "missing conditional restrictions for way {}", way);
      return &it->second;
    }

    struct long_distance {
      CISTA_COMPARABLE()

      way_idx_t way_{};
      std::uint16_t node_{};
      distance_t distance_{};
    };

    vec_map<node_idx_t, node_properties> node_properties_;
    vec_map<way_idx_t, way_properties> way_properties_;
    vec<pair<way_idx_t, hgv_way_info>> way_hgv_info_;

    vec<pair<way_idx_t, way_conditional_restrictions>> way_conditionals_;
    vec<conditional_access_restriction> conditional_access_;
    vec<conditional_oneway_restriction> conditional_oneway_;
    vec<conditional_numeric_restriction> conditional_numeric_;

    vec<conditional_condition_set> conditional_condition_sets_;
    vec<conditional_condition> conditional_conditions_;
    vec<opening_hours> opening_hours_;
    vec<opening_hours_rule> opening_hours_rules_;
    vec<opening_hours_year_range> opening_hours_year_ranges_;
    vec<opening_hours_week_range> opening_hours_week_ranges_;
    vec<opening_hours_monthday_range> opening_hours_monthday_ranges_;
    vec<opening_hours_weekday_range> opening_hours_weekday_ranges_;
    vec<opening_hours_time_span> opening_hours_time_spans_;
    vecvec<conditional_timezone_idx_t, char> timezones_;

    vecvec<way_idx_t, node_idx_t> way_nodes_;
    vecvec<way_idx_t, std::uint16_t> way_node_dist_;
    vec<long_distance> long_way_node_dist_;

    vecvec<node_idx_t, way_idx_t> node_ways_;
    vec<std::uint16_t> node_in_way_idx_;
    vec<turn_bearing> node_turn_bearings_;

    sparse_vecvec<node_idx_t, restriction> node_restrictions_{
        decltype(node_restrictions_)::with_default({})};

    vec_map<node_idx_t, point> node_positions_;

    vec<pair<node_idx_t, level_bits_t>> multi_level_elevators_;

    class_components const& get_class_components(
        component_class const c) const {
      return class_components_[static_cast<std::uint32_t>(c)];
    }

    vec<class_components> class_components_;
  };

  std::optional<way_segment> make_segment(way_idx_t const way_idx,
                                          osm_node_idx_t const from,
                                          osm_node_idx_t const to,
                                          direction const dir) const;

  std::optional<way_segment> make_segment(way_idx_t const way_idx,
                                          osm_node_idx_t const from,
                                          direction const dir,
                                          distance_t const min_distance) const;

  std::uint16_t get_next_osm_way_node_idx_or_last(
      way_idx_t const way_idx,
      std::uint16_t const node_idx,
      direction const dir,
      distance_t const min_distance) const;

  std::optional<visited_junction> make_visited_junction(
      node_idx_t prev_node,
      way_idx_t arrive_way,
      node_idx_t hub_node,
      way_idx_t depart_way,
      node_idx_t next_node,
      bool is_arrive_way_aligned,
      bool is_exit_way_aligned,
      mode m);

  cista::wrapped<routing> r_;
  timezone_cache_t timezones_;

  mm_vec_map<node_idx_t, osm_node_idx_t> node_to_osm_;
  mm_vec_map<way_idx_t, osm_way_idx_t> way_osm_idx_;
  mm_vecvec<way_idx_t, point, std::uint64_t> way_polylines_;
  mm_vecvec<way_idx_t, osm_node_idx_t, std::uint64_t> way_osm_nodes_;
  mm_vecvec<string_idx_t, char, std::uint64_t> strings_;
  mm_vec_map<way_idx_t, string_idx_t> way_names_;
  mm_vec_map<way_idx_t, way_instruction_properties> way_instruction_properties_;

  // nodes and ways in OSM order
  mm_vec<node_idx_t> osm_node_order_;
  mm_vec<way_idx_t> osm_way_order_;

  mm_bitvec<way_idx_t> way_has_conditional_access_no_;
  mm_vec<pair<way_idx_t, string_idx_t>> way_conditional_access_no_;

  mm_vec<pair<node_idx_t, string_idx_t>> elevator_refs_;

  multi_counter<> node_way_counter_;
};

class_components compute_class_components(ways::routing const&,
                                          component_class);

}  // namespace osr

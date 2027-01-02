#include "gtest/gtest.h"

#include <chrono>
#include <array>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "fmt/format.h"

#include "utl/helpers/algorithm.h"
#include "utl/to_vec.h"
#include "utl/zip.h"

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/routing/blocked.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profiles/hgv.h"
#include "osr/routing/route.h"
#include "osr/ways.h"
#include "xml_to_pbf.h"

namespace fs = std::filesystem;
using namespace std::chrono_literals;
using namespace std::string_view_literals;

namespace osr::test {

struct blocked_roads_osm {
  std::string to_xml() const {
    auto const way = [](int const id, std::vector<int> const& nodes,
                        std::string_view const tags) {
      auto xml = fmt::format(R"(<way id="{}" version="1">)", id);
      for (auto const n : nodes) {
        xml += fmt::format(R"(<nd ref="{}"/>)", n);
      }
      return xml + R"(<tag k="highway" v="residential"/>)" + std::string{tags} +
             "</way>\n";
    };
    return R"(<osm version="0.6" generator="test">
  <node id="1" version="1" lat="48.0000" lon="9.0000"/>
  <node id="2" version="1" lat="48.0000" lon="9.0020"/>
  <node id="3" version="1" lat="48.0000" lon="9.0080"/>
  <node id="4" version="1" lat="48.0020" lon="9.0020"/>
  <node id="5" version="1" lat="48.0020" lon="9.0080"/>
  <node id="6" version="1" lat="48.0000" lon="9.0040"/>
  <node id="7" version="1" lat="48.0000" lon="9.0060"/>
  <node id="8" version="1" lat="48.0000" lon="9.0100"/>
  <node id="9" version="1" lat="47.9960" lon="9.0040"/>
  <node id="10" version="1" lat="47.9980" lon="9.0040"/>
  <node id="11" version="1" lat="47.9998" lon="9.0048"/>
  <node id="12" version="1" lat="47.9960" lon="9.0048"/>
  <node id="21" version="1" lat="47.9900" lon="8.9900"/>
  <node id="22" version="1" lat="47.9900" lon="9.0200"/>
  <node id="23" version="1" lat="48.0100" lon="9.0200"/>
  <node id="24" version="1" lat="48.0100" lon="8.9900"/>
)" + way(10, {1, 2}, {}) +
           way(11, {2, 6, 7, 3}, tags_11_) + way(12, {3, 8}, {}) +
           way(20, {2, 4, 5, 3}, {}) + way(30, {6, 10, 9}, tags_30_) +
           way(40, {3, 11, 12}, {}) +
           (timezone_.empty() ? std::string{}
                              : fmt::format(R"(
  <way id="100" version="1">
    <nd ref="21"/><nd ref="22"/><nd ref="23"/><nd ref="24"/><nd ref="21"/>
  </way>
  <relation id="1000" version="1">
    <member type="way" ref="100" role="outer"/>
    <tag k="type" v="boundary"/>
    <tag k="boundary" v="administrative"/>
    <tag k="admin_level" v="2"/>
    <tag k="timezone" v="{}"/>
  </relation>
)",
                                            timezone_)) +
           "</osm>";
  }

  std::string tags_11_, tags_30_, timezone_;
};

constexpr auto const kNoMotorVehicle = R"(<tag k="motor_vehicle" v="no"/>)"sv;

constexpr auto const kNoMotorcar = R"(<tag k="motorcar" v="no"/>)"sv;

constexpr auto const kWest = location{48.0, 9.0005, kNoLevel};
constexpr auto const kEast = location{48.0, 9.0095, kNoLevel};

struct blocked_roads_test : ::testing::Test {
  struct graph {
    std::unique_ptr<ways> w_;
    std::unique_ptr<lookup> l_;
  };

  static graph import(std::string_view const name,
                      blocked_roads_osm const& osm) {
    auto const dir =
        fs::temp_directory_path() / fmt::format("osr_blocked_roads_{}", name);
    auto ec = std::error_code{};
    fs::remove_all(dir, ec);
    fs::create_directories(dir, ec);
    extract(false, osm::raw_reader{xml_to_pbf(osm.to_xml())}, dir, {});
    auto g = graph{};
    g.w_ = std::make_unique<ways>(dir, cista::mmap::protection::READ);
    g.l_ = std::make_unique<lookup>(*g.w_, dir, cista::mmap::protection::READ);
    return g;
  }

  static way_idx_t way(graph const& g, std::uint64_t const osm) {
    return g.w_->find_way(osm_way_idx_t{osm}).value();
  }

  static polyline_range range(unsigned const from, unsigned const to) {
    return {polyline_idx_t{from}, polyline_idx_t{to}};
  }

  static bool uses_way(path const& p, graph const& g, std::uint64_t const osm) {
    return utl::any_of(p.segments_, [&](path::segment const& s) {
      return s.way_ != way_idx_t::invalid() &&
             g.w_->way_osm_idx_[s.way_] == osm_way_idx_t{osm};
    });
  }

  static std::optional<path> route(
      graph const& g,
      blocked_roads const* roads,
      search_profile const profile,
      location const& from,
      location const& to,
      direction const dir = direction::kForward,
      routing_algorithm const algo = routing_algorithm::kDijkstra,
      std::optional<routing_time_t> const t = std::nullopt,
      double const max_match_distance = 100.0) {
    auto const active = roads == nullptr
                            ? std::nullopt
                            : std::optional<active_blocked_roads>{
                                  std::in_place, *roads, t, dir, 3600s};
    return osr::route(get_parameters(profile), *g.w_, *g.l_, profile, from, to,
                      3600s, dir, max_match_distance,
                      {nullptr, active.has_value() ? &*active : nullptr},
                      nullptr, nullptr, algo, t);
  }

  static std::string to_str(graph const& g, std::optional<path> const& p) {
    if (!p.has_value()) {
      return "no route";
    }
    auto s = fmt::format("cost={} duration={} dist={:.2f}", p->cost_,
                         p->duration_.count(), p->dist_);
    for (auto const& x : p->segments_) {
      s += fmt::format(" {}:{}",
                       x.way_ == way_idx_t::invalid()
                           ? 0U
                           : to_idx(g.w_->way_osm_idx_[x.way_]),
                       x.cost_);
      for (auto const& pos : x.polyline_) {
        s += fmt::format(" ({:.7f},{:.7f})", pos.lat(), pos.lng());
      }
    }
    return s;
  }

  struct variant {
    graph const& g_;
    blocked_roads const* roads_;
  };

  static void expect_same(variant const& expected,
                          variant const& actual,
                          std::vector<search_profile> const& profiles,
                          std::optional<routing_time_t> const t) {
    auto locations = std::vector<location>{};
    for (auto lat = 47.9955; lat < 48.0030; lat += 0.0011) {
      for (auto lng = 8.9995; lng < 9.0110; lng += 0.0013) {
        locations.push_back({lat, lng, kNoLevel});
      }
    }

    auto n_routes = 0U;
    auto const compare = [&](search_profile const profile,
                             routing_algorithm const algo, direction const dir,
                             location const& from, location const& to) {
      auto const get = [&](variant const& v) {
        return to_str(v.g_,
                      route(v.g_, v.roads_, profile, from, to, dir, algo, t));
      };
      auto const e = get(expected);
      n_routes += e != "no route" ? 1U : 0U;
      EXPECT_EQ(e, get(actual))
          << "profile=" << osr::to_str(profile) << " dir=" << osr::to_str(dir)
          << " algo=" << static_cast<int>(algo) << " from=" << from.pos_
          << " to=" << to.pos_;
    };
    constexpr auto const kStride = std::size_t{10U};
    for (auto i = std::size_t{0U}; i != locations.size(); ++i) {
      for (auto j = i % kStride; j < locations.size(); j += kStride) {
        for (auto const dir : {direction::kForward, direction::kBackward}) {
          for (auto const p : profiles) {
            compare(p, routing_algorithm::kDijkstra, dir, locations[i],
                    locations[j]);
            if (p == search_profile::kCar) {
              compare(p, routing_algorithm::kAStarBi, dir, locations[i],
                      locations[j]);
            }
          }
        }
      }
    }
    EXPECT_GT(n_routes, 1000U);
  }

  static routing_time_t at(unsigned const hour, unsigned const minute = 0U) {
    return std::chrono::sys_days{2027y / 3 / 1} + std::chrono::hours{hour} +
           std::chrono::minutes{minute};
  }
};

TEST_F(blocked_roads_test, whole_way_is_the_same_as_an_import) {
  auto const g = import("whole", {});
  auto const no_motor_vehicle =
      import("whole_import", {.tags_11_ = std::string{kNoMotorVehicle}});
  auto const no_motorcar =
      import("whole_import_motorcar", {.tags_11_ = std::string{kNoMotorcar}});

  auto roads = blocked_roads{*g.w_};
  EXPECT_TRUE(roads.block(*g.w_, way(g, 11U), range(0U, 3U)));
  roads.finish(*g.w_);

  ASSERT_EQ(1U, roads.sections_.size());
  EXPECT_EQ(way_edge_idx_t{0U}, roads.sections_[0].edges_.from_);
  EXPECT_EQ(way_edge_idx_t{2U}, roads.sections_[0].edges_.to_);

  expect_same({no_motor_vehicle, nullptr}, {g, &roads},
              {search_profile::kCar, search_profile::kHgv}, std::nullopt);
  expect_same({no_motorcar, nullptr}, {g, &roads},
              {search_profile::kCarDropOff}, std::nullopt);
}

TEST_F(blocked_roads_test, dead_end_is_the_same_as_an_import) {
  auto const g = import("dead_end", {});
  auto const no_motor_vehicle =
      import("dead_end_import", {.tags_30_ = std::string{kNoMotorVehicle}});
  auto const no_motorcar = import("dead_end_import_motorcar",
                                  {.tags_30_ = std::string{kNoMotorcar}});

  auto roads = blocked_roads{*g.w_};
  EXPECT_TRUE(roads.block(*g.w_, way(g, 30U), range(0U, 2U)));
  roads.finish(*g.w_);
  EXPECT_EQ(roads.sections_[0].edges_.from_, roads.sections_[0].edges_.to_);

  expect_same({no_motor_vehicle, nullptr}, {g, &roads},
              {search_profile::kCar, search_profile::kHgv}, std::nullopt);
  expect_same({no_motorcar, nullptr}, {g, &roads},
              {search_profile::kCarDropOff}, std::nullopt);
}

TEST_F(blocked_roads_test, only_cars_and_trucks_take_the_detour) {
  auto const g = import("modes", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 11U), range(0U, 3U));
  roads.finish(*g.w_);

  for (auto const p : {search_profile::kCar, search_profile::kHgv}) {
    auto const open = route(g, nullptr, p, kWest, kEast);
    auto const blocked = route(g, &roads, p, kWest, kEast);
    ASSERT_TRUE(open.has_value());
    ASSERT_TRUE(blocked.has_value());
    EXPECT_TRUE(uses_way(*open, g, 11U));
    EXPECT_FALSE(uses_way(*blocked, g, 11U));
    EXPECT_TRUE(uses_way(*blocked, g, 20U));
  }
  for (auto const p :
       {search_profile::kFoot, search_profile::kBike, search_profile::kBus}) {
    EXPECT_EQ(to_str(g, route(g, nullptr, p, kWest, kEast)),
              to_str(g, route(g, &roads, p, kWest, kEast)));
  }
}

TEST_F(blocked_roads_test, constant_times_are_the_same_as_no_times) {
  auto const g = import("constant", {});
  auto const block = [&](std::string_view const condition) {
    auto roads = blocked_roads{*g.w_};
    for (auto const& [osm, r] :
         {std::pair{11U, range(1U, 3U)}, std::pair{30U, range(0U, 2U)}}) {
      EXPECT_TRUE(roads.block(*g.w_, way(g, osm), r,
                              conditional_osm_direction::kNone, condition));
    }
    roads.finish(*g.w_);
    return roads;
  };
  auto const timed = block("(Mo-Su 08:00-20:00)");
  auto const permanent = block({});
  auto const profiles =
      std::vector<search_profile>{search_profile::kCar, search_profile::kHgv};

  expect_same({g, &permanent}, {g, &timed}, profiles, at(12));
  expect_same({g, nullptr}, {g, &timed}, profiles, at(22));
}

TEST_F(blocked_roads_test, changes_during_the_trip_are_found) {
  auto const block = [](graph const& g) {
    auto roads = blocked_roads{*g.w_};
    for (auto const* condition :
         {"(Mo-Su 08:00-20:00)", "(22:00-06:00)", "(Mo-Fr 07:15-09:45)",
          "(Sa,Su)", "(2027 Mar 28)", "(2027 Mar 28 02:00-04:00)",
          "(Mar 27-Mar 29 23:30-00:30)", "(06:00-07:00,18:00-19:00)"}) {
      EXPECT_TRUE(roads.block(*g.w_, way(g, 11U), range(0U, 3U),
                              conditional_osm_direction::kNone, condition))
          << condition;
    }
    roads.finish(*g.w_);
    return roads;
  };
  auto const utc = block(import("changes_utc", {}));
  auto const berlin =
      block(import("changes_berlin", {.timezone_ = "Europe/Berlin"}));

  auto const first = routing_time_t{std::chrono::sys_days{2027y / 3 / 25}};
  auto const last = routing_time_t{std::chrono::sys_days{2027y / 3 / 31}};
  auto const count_blocked_minutes = [&](blocked_roads const& roads) {
    auto const active =
        active_blocked_roads{roads, first, direction::kForward, 0s};
    return utl::to_vec(roads.sections_, [&](blocked_roads::section const& s) {
      auto sums = std::vector<unsigned>{0U};
      for (auto t = first; t <= last; t += 60s) {
        sums.push_back(sums.back() +
                       (active.matches_time(s.condition_, t) ? 1U : 0U));
      }
      return sums;
    });
  };
  auto const utc_minutes = count_blocked_minutes(utc);
  auto const berlin_minutes = count_blocked_minutes(berlin);
  auto const get_minute = [&](routing_time_t const t) {
    return static_cast<std::size_t>((t - first) / 60s);
  };

  auto n = std::array<unsigned, 3U>{};
  for (auto t = routing_time_t{std::chrono::sys_days{2027y / 3 / 26}};
       t < std::chrono::sys_days{2027y / 3 / 30}; t += 17min) {
    for (auto const duration : {0s, 60s, 1800s, 3600s, 36000s}) {
      for (auto const dir : {direction::kForward, direction::kBackward}) {
        auto const from = dir == direction::kForward ? t : t - duration;
        auto const begin_minute = get_minute(from);
        auto const end_minute = get_minute(from + duration) + 1U;
        for (auto const& [roads, minutes] :
             {std::pair{&utc, &utc_minutes},
              std::pair{&berlin, &berlin_minutes}}) {
          auto const active = active_blocked_roads{*roads, t, dir, duration};
          for (auto const& [s, sums] : utl::zip(roads->sections_, *minutes)) {
            auto const n_blocked = sums[end_minute] - sums[begin_minute];
            auto const expected = n_blocked == 0U ? road_state::kOpen
                                  : n_blocked == end_minute - begin_minute
                                      ? road_state::kBlocked
                                      : road_state::kMaybeBlocked;
            ASSERT_EQ(expected, active.states_[s.condition_])
                << "condition " << to_idx(s.condition_) << " at "
                << t.time_since_epoch().count() << " for " << duration.count()
                << "s " << osr::to_str(dir);
            ++n[static_cast<unsigned>(expected)];
          }
        }
      }
    }
  }
  for (auto const x : n) {
    EXPECT_GT(x, 1000U);
  }
}

TEST_F(blocked_roads_test, car_drop_off_walks_on_the_blocked_road) {
  auto const g = import("drop_off", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 11U), range(0U, 3U));
  roads.finish(*g.w_);

  auto const destination = location{47.9970, 9.0040, kNoLevel};
  auto const get_mode_on_road = [&](blocked_roads const* r) {
    auto const p = route(g, r, search_profile::kCarDropOff, kWest, destination);
    EXPECT_TRUE(p.has_value());
    auto const it = utl::find_if(p->segments_, [&](path::segment const& s) {
      return s.way_ == way(g, 11U);
    });
    EXPECT_NE(end(p->segments_), it);
    return it->mode_;
  };
  EXPECT_EQ(mode::kFoot, get_mode_on_road(&roads));
  EXPECT_EQ(mode::kCar, get_mode_on_road(nullptr));
}

TEST_F(blocked_roads_test, open_part_of_a_blocked_edge_can_be_left) {
  auto const g = import("partial", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 11U), range(2U, 3U));
  roads.finish(*g.w_);

  auto const through = route(g, &roads, search_profile::kCar, kWest, kEast);
  ASSERT_TRUE(through.has_value());
  EXPECT_TRUE(uses_way(*through, g, 20U));

  auto const on_open_part = location{48.0, 9.0050, kNoLevel};
  auto const p = route(g, &roads, search_profile::kCar, on_open_part, kEast);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(9.0050, p->segments_.front().polyline_.front().lng(), 1e-6);
  EXPECT_TRUE(uses_way(*p, g, 20U));
}

TEST_F(blocked_roads_test, direction_is_respected) {
  auto const g = import("direction", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 11U), range(0U, 3U),
              conditional_osm_direction::kForward);
  roads.finish(*g.w_);

  for (auto const dir : {direction::kForward, direction::kBackward}) {
    auto const fwd = dir == direction::kForward;
    for (auto const algo :
         {routing_algorithm::kDijkstra, routing_algorithm::kAStarBi}) {
      auto const east =
          route(g, &roads, search_profile::kCar, fwd ? kWest : kEast,
                fwd ? kEast : kWest, dir, algo);
      auto const west =
          route(g, &roads, search_profile::kCar, fwd ? kEast : kWest,
                fwd ? kWest : kEast, dir, algo);
      ASSERT_TRUE(east.has_value());
      ASSERT_TRUE(west.has_value());
      EXPECT_FALSE(uses_way(*east, g, 11U));
      EXPECT_TRUE(uses_way(*west, g, 11U));
    }
  }
}

TEST_F(blocked_roads_test, time_is_checked_when_the_road_is_entered) {
  auto const g = import("time", {});
  auto roads = blocked_roads{*g.w_};
  EXPECT_TRUE(roads.block(*g.w_, way(g, 11U), range(0U, 3U),
                          conditional_osm_direction::kNone,
                          "(Mo-Su 08:00-09:00)"));
  roads.finish(*g.w_);

  auto const uses_road = [&](direction const dir, routing_time_t const t) {
    auto const fwd = dir == direction::kForward;
    auto const p =
        route(g, &roads, search_profile::kCar, fwd ? kWest : kEast,
              fwd ? kEast : kWest, dir, routing_algorithm::kAStarBi, t);
    EXPECT_TRUE(p.has_value());
    return uses_way(*p, g, 11U);
  };

  EXPECT_TRUE(uses_road(direction::kForward, at(7)));
  EXPECT_FALSE(uses_road(direction::kForward, at(8, 30)));
  EXPECT_TRUE(uses_road(direction::kForward, at(9)));

  auto const open = route(g, nullptr, search_profile::kCar, kWest, kEast);
  ASSERT_TRUE(open.has_value());
  ASSERT_EQ(4U, open->segments_.size());
  auto const to_junction = open->segments_[0].duration_;
  auto const first_edge = open->segments_[1].duration_;
  auto const total = open->duration_;
  ASSERT_GT(to_junction, duration_t{1U});

  auto const secs = [](duration_t const d) {
    return std::chrono::seconds{d.count()};
  };

  auto const until_last = secs(to_junction) + secs(first_edge);
  EXPECT_TRUE(uses_road(direction::kForward, at(8) - until_last - 1s));
  EXPECT_FALSE(uses_road(direction::kForward, at(8) - until_last));

  EXPECT_TRUE(
      uses_road(direction::kBackward, at(8) - until_last - 1s + secs(total)));
  EXPECT_FALSE(
      uses_road(direction::kBackward, at(8) - until_last + secs(total)));

  EXPECT_FALSE(uses_road(direction::kForward, at(9) - secs(to_junction) - 1s));
  EXPECT_TRUE(uses_road(direction::kForward, at(9) - secs(to_junction)));
  EXPECT_FALSE(uses_road(direction::kBackward,
                         at(9) - secs(to_junction) - 1s + secs(total)));
  EXPECT_TRUE(
      uses_road(direction::kBackward, at(9) - secs(to_junction) + secs(total)));
}

TEST_F(blocked_roads_test, times_are_local) {
  auto const g = import("timezone", {.timezone_ = "Europe/Berlin"});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 11U), range(0U, 3U),
              conditional_osm_direction::kNone, "(Mo-Su 08:00-09:00)");
  roads.finish(*g.w_);

  auto const uses_road = [&](routing_time_t const t) {
    auto const p = route(g, &roads, search_profile::kCar, kWest, kEast,
                         direction::kForward, routing_algorithm::kDijkstra, t);
    return p.has_value() && uses_way(*p, g, 11U);
  };
  EXPECT_FALSE(uses_road(at(7, 30)));
  EXPECT_TRUE(uses_road(at(8, 30)));
}

TEST_F(blocked_roads_test, vehicle_conditions_only_apply_to_hgv) {
  auto const g = import("weight", {});
  auto roads = blocked_roads{*g.w_};
  EXPECT_TRUE(roads.block(*g.w_, way(g, 11U), range(0U, 3U),
                          conditional_osm_direction::kNone, "weight>7.5"));
  roads.finish(*g.w_);

  auto const uses_road = [&](profile_parameters const& params,
                             search_profile const profile) {
    auto const active =
        active_blocked_roads{roads, at(12), direction::kForward, 3600s};
    auto const p =
        osr::route(params, *g.w_, *g.l_, profile, kWest, kEast, 3600s,
                   direction::kForward, 100.0, {nullptr, &active}, nullptr,
                   nullptr, routing_algorithm::kDijkstra, at(12));
    return p.has_value() && uses_way(*p, g, 11U);
  };
  EXPECT_TRUE(uses_road(car::parameters{}, search_profile::kCar));
  EXPECT_TRUE(
      uses_road(hgv::parameters{.weight_100kg_ = 75U}, search_profile::kHgv));
  EXPECT_FALSE(
      uses_road(hgv::parameters{.weight_100kg_ = 76U}, search_profile::kHgv));
}

TEST_F(blocked_roads_test, matching_radius_grows_in_a_blocked_area) {
  auto const g = import("radius", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 30U), range(0U, 2U));
  roads.finish(*g.w_);

  auto const active =
      active_blocked_roads{roads, std::nullopt, direction::kForward, 3600s};
  auto const pos = location{47.9970, 9.0040, kNoLevel};
  auto const match = [&](blocked_view const blocked, bool const reverse) {
    auto m = match_result{};
    g.l_->match<car>(car::parameters{}, pos, reverse, direction::kForward, 20.0,
                     blocked, m);
    return utl::to_vec(m[match_idx_t{0U}].way_, [&](way_idx_t const w) {
      return to_idx(g.w_->way_osm_idx_[w]);
    });
  };
  for (auto const reverse : {false, true}) {
    EXPECT_EQ((std::vector<std::uint64_t>{30U}), match({}, reverse));
    EXPECT_EQ((std::vector<std::uint64_t>{40U}),
              match({nullptr, &active}, reverse));
  }

  auto m = match_result{};
  g.l_->match(get_parameters(search_profile::kFoot), pos, false,
              direction::kForward, 20.0, {nullptr, &active},
              search_profile::kFoot, g.l_->get_raw_match(pos, 20.0), m);
  ASSERT_EQ(1U, m[match_idx_t{0U}].size());
  EXPECT_EQ(way(g, 30U), m[match_idx_t{0U}].way_[0]);
}

TEST_F(blocked_roads_test, destination_is_checked_at_arrival) {
  auto const g = import("arrival", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 30U), range(0U, 2U),
              conditional_osm_direction::kNone, "(Mo-Su 08:00-09:00)");
  roads.finish(*g.w_);

  auto const destination = location{47.9970, 9.0040, kNoLevel};
  auto const end = [&](routing_time_t const t) {
    auto const p =
        route(g, &roads, search_profile::kCar, kWest, destination,
              direction::kForward, routing_algorithm::kDijkstra, t, 20.0);
    EXPECT_TRUE(p.has_value());
    return p->segments_.back().polyline_.back().lng();
  };
  EXPECT_NEAR(9.0040, end(at(7)), 1e-6);
  EXPECT_NEAR(9.0048, end(at(8, 30)), 1e-6);

  EXPECT_NEAR(9.0048, end(at(8) - 1s), 1e-6);
}

TEST_F(blocked_roads_test, cut_off_road_does_not_hide_others) {
  auto const g = import("island", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 11U), range(0U, 3U));
  roads.finish(*g.w_);

  auto const nodes = g.w_->r_->way_nodes_[way(g, 11U)];
  ASSERT_EQ(3U, nodes.size());
  auto const active =
      active_blocked_roads{roads, std::nullopt, direction::kForward, 3600s};
  auto const get_island = [&](unsigned const i) {
    return active.get_island<car>(car::parameters{}, *g.w_->r_, nodes[i]);
  };
  EXPECT_NE(get_island(1U), get_island(0U));
  EXPECT_EQ(get_island(0U), get_island(2U));

  auto const from = location{47.9970, 9.0041, kNoLevel};
  EXPECT_TRUE(route(g, nullptr, search_profile::kCar, from, kEast).has_value());
  auto const p = route(g, &roads, search_profile::kCar, from, kEast);
  ASSERT_TRUE(p.has_value());
  EXPECT_NEAR(9.0048, p->segments_.front().polyline_.front().lng(), 1e-6);
}

TEST_F(blocked_roads_test, one_to_many_with_precomputed_matches) {
  auto const g = import("one_to_many", {});
  auto roads = blocked_roads{*g.w_};
  roads.block(*g.w_, way(g, 11U), range(0U, 3U),
              conditional_osm_direction::kNone, "(Mo-Su 08:00-09:00)");
  roads.block(*g.w_, way(g, 30U), range(0U, 2U));
  roads.finish(*g.w_);

  auto const to = std::vector<location>{kEast, {47.9970, 9.0040, kNoLevel}};
  auto const params = get_parameters(search_profile::kCar);
  auto const run = [&](routing_time_t const t) {
    auto const active =
        active_blocked_roads{roads, t, direction::kForward, 3600s};
    auto const blocked = blocked_view{nullptr, &active};
    auto from_match = match_result{};
    g.l_->match(params, kWest, false, direction::kForward, 20.0, blocked,
                search_profile::kCar, g.l_->get_raw_match(kWest, 20.0),
                from_match);
    auto to_match = match_result{};
    for (auto const& x : to) {
      g.l_->match(params, x, true, direction::kForward, 20.0, blocked,
                  search_profile::kCar, g.l_->get_raw_match(x, 20.0), to_match);
    }
    return route_one_to_many(
               params, *g.w_, *g.l_, search_profile::kCar, kWest, to,
               from_match[match_idx_t{0U}], to_match, 3600s,
               direction::kForward, blocked, nullptr, nullptr,
               [](path const&) { return true; }, t)
        ->results();
  };

  auto const open = run(at(7));
  auto const closed = run(at(8, 30));
  ASSERT_TRUE(open[0].has_value() && open[1].has_value());
  ASSERT_TRUE(closed[0].has_value() && closed[1].has_value());
  EXPECT_TRUE(uses_way(*open[0], g, 11U));
  EXPECT_FALSE(uses_way(*closed[0], g, 11U));

  EXPECT_NEAR(9.0048, open[1]->segments_.back().polyline_.back().lng(), 1e-6);
  EXPECT_NEAR(9.0048, closed[1]->segments_.back().polyline_.back().lng(), 1e-6);
}

TEST_F(blocked_roads_test, invalid_input) {
  auto const g = import("invalid", {});
  auto roads = blocked_roads{*g.w_};

  EXPECT_ANY_THROW(roads.block(*g.w_, way(g, 11U), range(0U, 4U)));
  EXPECT_ANY_THROW(roads.block(*g.w_, way(g, 11U), range(1U, 1U)));

  EXPECT_FALSE(roads.block(*g.w_, way(g, 11U), range(0U, 3U),
                           conditional_osm_direction::kNone, "(abc 99:00)"));
  EXPECT_TRUE(roads.sections_.empty());

  EXPECT_TRUE(roads.block(*g.w_, way(g, 11U), range(0U, 3U),
                          conditional_osm_direction::kNone, "(08:00-09:00)"));
  roads.finish(*g.w_);
  EXPECT_ANY_THROW(
      (active_blocked_roads{roads, std::nullopt, direction::kForward, 3600s}));
  auto const active =
      active_blocked_roads{roads, at(8), direction::kForward, 3600s};
  auto const query = [&](routing_time_t const t, direction const dir,
                         std::chrono::seconds const max) {
    return osr::route(car::parameters{}, *g.w_, *g.l_, search_profile::kCar,
                      kWest, kEast, max, dir, 100.0, {nullptr, &active},
                      nullptr, nullptr, routing_algorithm::kDijkstra, t);
  };
  EXPECT_TRUE(query(at(8), direction::kForward, 3600s).has_value());
  EXPECT_TRUE(query(at(8), direction::kForward, 600s).has_value());
  EXPECT_ANY_THROW(query(at(9), direction::kForward, 3600s));
  EXPECT_ANY_THROW(query(at(8), direction::kBackward, 3600s));
  EXPECT_ANY_THROW(query(at(8), direction::kForward, 7200s));
}

}  // namespace osr::test

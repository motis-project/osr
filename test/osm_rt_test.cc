#include "gtest/gtest.h"

#include <chrono>
#include <cmath>
#include <algorithm>
#include <filesystem>
#include <memory>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include "fmt/format.h"

#include "protozero/pbf_writer.hpp"

#include "geo/polyline.h"

#include "utl/to_vec.h"

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/osm_rt.h"
#include "osr/routing/blocked.h"
#include "osr/routing/profiles/car.h"
#include "osr/ways.h"
#include "xml_to_pbf.h"

namespace fs = std::filesystem;
using namespace std::chrono_literals;
using namespace std::string_view_literals;

namespace osr::test {

constexpr auto const kOsmRtNetwork = R"(<osm version="0.6" generator="test">
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0020"/>
  <node id="3" lat="48.0000" lon="9.0040"/>
  <node id="4" lat="48.0000" lon="9.0060"/>
  <node id="5" lat="48.0000" lon="9.0080"/>
  <node id="6" lat="47.9980" lon="9.0020"/>
  <node id="7" lat="48.0000" lon="9.1000"/>
  <node id="8" lat="48.0000" lon="9.1020"/>
  <node id="21" lat="47.9900" lon="8.9900"/>
  <node id="22" lat="47.9900" lon="9.0200"/>
  <node id="23" lat="48.0100" lon="9.0200"/>
  <node id="24" lat="48.0100" lon="8.9900"/>
  <way id="10"><nd ref="1"/><nd ref="2"/><tag k="highway" v="primary"/></way>
  <way id="11"><nd ref="2"/><nd ref="3"/><nd ref="4"/><tag k="highway" v="primary"/></way>
  <way id="12"><nd ref="4"/><nd ref="5"/><tag k="highway" v="primary"/></way>
  <way id="20"><nd ref="2"/><nd ref="6"/><tag k="highway" v="primary"/></way>
  <way id="30"><nd ref="7"/><nd ref="8"/><tag k="highway" v="primary"/></way>
  <way id="100"><nd ref="21"/><nd ref="22"/><nd ref="23"/><nd ref="24"/><nd ref="21"/></way>
  <relation id="1000">
    <member type="way" ref="100" role="outer"/>
    <tag k="type" v="boundary"/>
    <tag k="boundary" v="administrative"/>
    <tag k="admin_level" v="2"/>
    <tag k="timezone" v="Europe/Berlin"/>
  </relation>
</osm>)"sv;

constexpr auto const k1 = geo::latlng{48.0, 9.0};
constexpr auto const k2 = geo::latlng{48.0, 9.002};
constexpr auto const k3 = geo::latlng{48.0, 9.004};
constexpr auto const k4 = geo::latlng{48.0, 9.006};
constexpr auto const k5 = geo::latlng{48.0, 9.008};
constexpr auto const k6 = geo::latlng{47.998, 9.002};
constexpr auto const k7 = geo::latlng{48.0, 9.1};
constexpr auto const k8 = geo::latlng{48.0, 9.102};

struct osm_rt_test : ::testing::Test {
  struct entity {
    std::vector<std::pair<std::string, std::string>> tags_;
    geo::polyline geometry_;
  };

  using closed =
      std::tuple<std::uint64_t, unsigned, unsigned, conditional_osm_direction>;

  void SetUp() override {
    auto const dir =
        fs::temp_directory_path() /
        fmt::format(
            "osr_osm_rt_{}",
            ::testing::UnitTest::GetInstance()->current_test_info()->name());
    auto ec = std::error_code{};
    fs::remove_all(dir, ec);
    fs::create_directories(dir, ec);
    extract(false, osm::raw_reader{xml_to_pbf(kOsmRtNetwork)}, dir, {});
    w_ = std::make_unique<ways>(dir, cista::mmap::protection::READ);
    l_ = std::make_unique<lookup>(*w_, dir, cista::mmap::protection::READ);
  }

  static std::string write(std::vector<entity> const& entities,
                           unsigned const compat_version = 1U) {
    auto strings = std::vector<std::string>{""};
    auto const add = [&](std::string const& s) {
      if (s.empty()) {
        return 0U;
      }
      strings.push_back(s);
      return static_cast<unsigned>(strings.size() - 1U);
    };

    auto data = std::string{};
    auto msg = protozero::pbf_writer{data};
    {
      auto header = protozero::pbf_writer{msg, 1U};
      header.add_uint32(1U, compat_version);
      header.add_uint32(2U, compat_version);
      header.add_uint64(3U, 1798848000U);
      header.add_uint32(4U, 60U);
    }
    for (auto const& [tags, geometry] : entities) {
      auto keys = std::vector<unsigned>{};
      auto vals = std::vector<unsigned>{};
      for (auto const& [k, v] : tags) {
        keys.push_back(add(k));
        vals.push_back(add(v));
      }
      auto lat = std::vector<std::int64_t>{};
      auto lng = std::vector<std::int64_t>{};
      auto prev = std::pair<std::uint64_t, std::uint64_t>{};
      for (auto const& p : geometry) {
        auto const curr =
            std::pair{static_cast<std::uint64_t>(std::llround(p.lat_ * 1e7)),
                      static_cast<std::uint64_t>(std::llround(p.lng_ * 1e7))};
        lat.push_back(static_cast<std::int64_t>(curr.first - prev.first));
        lng.push_back(static_cast<std::int64_t>(curr.second - prev.second));
        prev = curr;
      }
      auto e = protozero::pbf_writer{msg, 2U};
      e.add_int64(1U, 1);
      e.add_packed_uint32(2U, begin(keys), end(keys));
      e.add_packed_uint32(3U, begin(vals), end(vals));
      e.add_packed_sint64(8U, begin(lat), end(lat));
      e.add_packed_sint64(9U, begin(lng), end(lng));
    }
    {
      auto table = protozero::pbf_writer{msg, 3U};
      for (auto const& s : strings) {
        table.add_bytes(1U, s);
      }
    }
    return data;
  }

  blocked_roads block(std::vector<entity> const& entities) {
    auto roads = blocked_roads{*w_};
    stats_ = block_roads(*w_, *l_, read_osm_rt_feed(write(entities)), roads);
    roads.finish(*w_);
    return roads;
  }

  std::vector<closed> get_closed(std::vector<entity> const& entities) {
    return utl::to_vec(block(entities).sections_,
                       [&](blocked_roads::section const& s) {
                         return closed{to_idx(w_->way_osm_idx_[s.way_]),
                                       to_idx(s.polyline_.from_),
                                       to_idx(s.polyline_.to_), s.direction_};
                       });
  }

  road_state get_state(std::string const& key,
                       std::string const& value,
                       routing_time_t const t) {
    auto const roads = block({{{{key, value}}, {k2, k3, k4}}});
    if (roads.sections_.empty()) {
      return road_state::kOpen;
    }
    auto const active = active_blocked_roads{roads, t, direction::kForward, 0s};
    return active.get_edge_state<car>(
        {}, w_->find_way(osm_way_idx_t{11U}).value(), way_edge_idx_t{0U},
        direction::kForward, t);
  }

  std::unique_ptr<ways> w_;
  std::unique_ptr<lookup> l_;
  osm_rt_stats stats_;
};

constexpr auto const kBoth = conditional_osm_direction::kNone;
constexpr auto const kFwd = conditional_osm_direction::kForward;
constexpr auto const kBwd = conditional_osm_direction::kBackward;

TEST(osm_rt, reads_protobuf_message) {
  constexpr auto const kHex =
      "0a0c080110011880fce0d906203c121b0807120201051a020200420680e0e1c903004a07"
      "c0e2ec55c0b802122608f8ffffffffffffffff011201031a01044208c0a7dfc903bfb802"
      "4a05809bef550052020102120208091a4e0a000a0d6d6f746f725f76656869636c650a02"
      "6e6f0a196d6f746f725f76656869636c653a636f6e646974696f6e616c0a126e6f204020"
      "2830383a30302d31303a3030290a086d61787370656564221008011201011a0102420201"
      "024a020708"sv;
  auto msg = std::string{};
  for (auto i = 0U; i != kHex.size(); i += 2U) {
    msg.push_back(static_cast<char>(
        std::stoi(std::string{kHex.substr(i, 2U)}, nullptr, 16)));
  }

  auto const feed = read_osm_rt_feed(msg);
  auto const tags = utl::to_vec(feed.tags_, [&](auto const entity_tags) {
    return utl::to_vec(entity_tags, [&](osm_rt_feed::tag const& t) {
      return std::pair{std::string{feed.strings_[t.key_].view()},
                       std::string{feed.strings_[t.value_].view()}};
    });
  });
  using tags_t = std::vector<std::pair<std::string, std::string>>;
  EXPECT_EQ((std::vector<tags_t>{
                {{"motor_vehicle", "no"}, {"maxspeed", ""}},
                {{"motor_vehicle:conditional", "no @ (08:00-10:00)"}},
                {}}),
            tags);

  auto const geometry = utl::to_vec(feed.geometry_, [](auto const points) {
    return utl::to_vec(points, [](geo::latlng const& p) {
      return std::pair{std::llround(p.lat_ * 1e7), std::llround(p.lng_ * 1e7)};
    });
  });
  using points_t = std::vector<std::pair<long long, long long>>;
  EXPECT_EQ(
      (std::vector<points_t>{{{480000000, 90020000}, {480000000, 90040000}},
                             {{479980000, 90040000}, {479960000, 90040000}},
                             {}}),
      geometry);

  for (auto i = std::size_t{0U}; i != msg.size(); ++i) {
    try {
      auto const copy = std::make_unique<std::string>(msg.substr(0U, i));
      EXPECT_LE(read_osm_rt_feed(*copy).tags_.size(), 3U);
    } catch (std::exception const&) {
    }
  }
}

TEST_F(osm_rt_test, invalid_messages) {
  auto const valid = write({{{{"motor_vehicle", "no"}}, {k2, k3}}});
  EXPECT_NO_THROW(read_osm_rt_feed(valid));
  EXPECT_NO_THROW(read_osm_rt_feed(write({})));

  EXPECT_ANY_THROW(read_osm_rt_feed(""));
  EXPECT_ANY_THROW(read_osm_rt_feed("not a feed message"));
  EXPECT_ANY_THROW(read_osm_rt_feed("<html>404</html>"));
  EXPECT_ANY_THROW(read_osm_rt_feed(valid.substr(0U, valid.size() - 1U)));

  EXPECT_ANY_THROW(read_osm_rt_feed(write({}, 2U)));

  auto const read = [&](std::vector<unsigned> const& keys,
                        std::vector<unsigned> const& vals,
                        std::vector<std::int64_t> const& lat,
                        std::vector<std::int64_t> const& lng) {
    auto msg = write({});
    auto writer = protozero::pbf_writer{msg};
    auto e = protozero::pbf_writer{writer, 2U};
    e.add_packed_uint32(2U, begin(keys), end(keys));
    e.add_packed_uint32(3U, begin(vals), end(vals));
    e.add_packed_sint64(8U, begin(lat), end(lat));
    e.add_packed_sint64(9U, begin(lng), end(lng));
    e.commit();
    return read_osm_rt_feed(msg);
  };
  EXPECT_NO_THROW(read({0U}, {0U}, {1, 2}, {3, 4}));
  EXPECT_ANY_THROW(read({0U}, {}, {1, 2}, {3, 4}));
  EXPECT_ANY_THROW(read({0U}, {1U}, {1, 2}, {3, 4}));
  EXPECT_ANY_THROW(read({0U}, {0U}, {1, 2}, {3}));
}

TEST_F(osm_rt_test, keys_and_values) {
  auto const get = [&](std::string const& key, std::string const& value,
                       geo::polyline const& geometry) {
    return get_closed({{{{key, value}}, geometry}});
  };
  auto const with_way = geo::polyline{k2, k3, k4};
  auto const against_way = geo::polyline{k4, k3, k2};

  using v = std::vector<closed>;
  EXPECT_EQ((v{{11U, 0U, 2U, kBoth}}), get("motor_vehicle", "no", with_way));
  EXPECT_EQ((v{{11U, 0U, 2U, kBoth}}), get("motor_vehicle", "no", against_way));
  EXPECT_EQ((v{{11U, 0U, 2U, kFwd}}),
            get("motor_vehicle:forward", "no", with_way));
  EXPECT_EQ((v{{11U, 0U, 2U, kBwd}}),
            get("motor_vehicle:forward", "no", against_way));
  EXPECT_EQ((v{{11U, 0U, 2U, kBwd}}),
            get("motor_vehicle:backward", "no", with_way));
  EXPECT_EQ((v{{11U, 0U, 2U, kFwd}}),
            get("motor_vehicle:backward", "no", against_way));
  for (auto const* key : {"motor_vehicle:conditional:forward",
                          "motor_vehicle:forward:conditional"}) {
    EXPECT_EQ((v{{11U, 0U, 2U, kFwd}}),
              get(key, "no @ (08:00-10:00)", with_way))
        << key;
  }

  EXPECT_EQ(
      (v{{11U, 0U, 2U, kFwd}, {11U, 0U, 2U, kBwd}}),
      get_closed({{{{"motor_vehicle:conditional:forward", "no @ (08:00-10:00)"},
                    {"motor_vehicle:conditional:backward", "no @ (Sa)"}},
                   with_way}}));

  for (auto const& [key, value] :
       std::vector<std::pair<std::string, std::string>>{
           {"maxspeed", "30"},
           {"hgv", "no"},
           {"access", "no"},
           {"motor_vehicle", "destination"},
           {"motor_vehicle", ""},
           {"", "no"},
           {"motor_vehicle:lanes", "no"},
           {"motor_vehicle:conditional", "no"},
           {"motor_vehicle:conditional", "no @ "},
           {"motor_vehicle:conditional", "destination @ (08:00-10:00)"}}) {
    EXPECT_EQ(v{}, get(key, value, with_way)) << key << "=" << value;
    EXPECT_EQ(0U, stats_.n_closures_);
    EXPECT_EQ(1U, stats_.n_entities_);
  }
}

TEST_F(osm_rt_test, geometry) {
  auto const get = [&](geo::polyline const& geometry) {
    return get_closed({{{{"motor_vehicle", "no"}}, geometry}});
  };
  using v = std::vector<closed>;

  EXPECT_EQ((v{{11U, 0U, 1U, kBoth}}), get({k2, k3}));
  EXPECT_EQ((v{{11U, 1U, 2U, kBoth}}), get({k3, k4}));
  EXPECT_EQ((v{{11U, 0U, 2U, kBoth}}), get({k2, k4}));

  auto sections = get({k1, k2, k3, k4, k5});
  std::sort(begin(sections), end(sections));
  EXPECT_EQ(
      (v{{10U, 0U, 1U, kBoth}, {11U, 0U, 2U, kBoth}, {12U, 0U, 1U, kBoth}}),
      sections);
  sections = get({k3, k2, k6});
  std::sort(begin(sections), end(sections));
  EXPECT_EQ((v{{11U, 0U, 1U, kBoth}, {20U, 0U, 1U, kBoth}}), sections);

  auto const shift = [](double const lat) {
    return geo::polyline{{k2.lat_ + lat, k2.lng_}, {k3.lat_ + lat, k3.lng_}};
  };
  EXPECT_EQ((v{{11U, 0U, 1U, kBoth}}), get(shift(0.00001)));
  EXPECT_EQ(v{}, get(shift(0.00006)));
  EXPECT_EQ(1U, stats_.n_unmatched_);

  for (auto const& geometry : std::vector<geo::polyline>{
           {},
           {k2},
           {k2, k2},
           {k6, k3},
           {{k2.lng_, k2.lat_}, {k3.lng_, k3.lat_}},
           {{5316595.0, 500000.0}, {5316595.0, 500149.0}},
           {{9e11, 9e11}, {-9e11, -9e11}}}) {
    EXPECT_EQ(v{}, get(geometry));
    EXPECT_EQ(1U, stats_.n_closures_);
    EXPECT_EQ(1U, stats_.n_unmatched_);
  }
}

TEST_F(osm_rt_test, conditions) {
  constexpr auto const kKey = "motor_vehicle:conditional";
  auto const at = [](std::chrono::minutes const berlin) {
    return routing_time_t{std::chrono::sys_days{2027y / 6 / 2}} + berlin - 2h;
  };
  auto const check = [&](std::string const& value, road_state const at_0830,
                         road_state const at_0930, road_state const at_1030) {
    EXPECT_EQ(at_0830, get_state(kKey, value, at(8h + 30min))) << value;
    EXPECT_EQ(at_0930, get_state(kKey, value, at(9h + 30min))) << value;
    EXPECT_EQ(at_1030, get_state(kKey, value, at(10h + 30min))) << value;
  };
  constexpr auto const kOpen = road_state::kOpen;
  constexpr auto const kClosed = road_state::kBlocked;

  check("no @ (08:00-10:00)", kClosed, kClosed, kOpen);
  check("no @ 08:00-10:00", kClosed, kClosed, kOpen);
  check("no@(08:00-10:00)", kClosed, kClosed, kOpen);

  check("no @ Mo-Tu 08:00-09:00; We 09:00-10:00", kOpen, kClosed, kOpen);

  check("no @ (08:00-09:00); no @ (We 10:00-11:00)", kClosed, kOpen, kClosed);

  check("destination @ (08:00-09:00); no @ (09:00-10:00)", kOpen, kClosed,
        kOpen);
  check("no @ (08:00-09:00); destination @ (09:00-10:00)", kClosed, kOpen,
        kOpen);
}

TEST_F(osm_rt_test, unusable_closures) {
  auto const conditional = [](std::string const& value,
                              geo::polyline const& geometry) {
    return entity{{{"motor_vehicle:conditional", value}}, geometry};
  };
  auto const sections = get_closed({
      conditional("no @ (not a time)", {k1, k2}),
      conditional("no @ (08:00-10:00)", {k2, k3}),
      conditional("no @ (08:00-10:00)", {k7, k8}),
      {{{"motor_vehicle", "no"}}, {k8, k7}},
      conditional("no @ (not a time); no @ (08:00-10:00)", {k4, k5}),
      {{{"maxspeed", "30"}}, {k2, k6}},
  });
  EXPECT_EQ(
      (std::vector<closed>{
          {11U, 0U, 1U, kBoth}, {12U, 0U, 1U, kBoth}, {30U, 0U, 1U, kBoth}}),
      [&]() {
        auto copy = sections;
        std::sort(begin(copy), end(copy));
        return copy;
      }());
  EXPECT_EQ(6U, stats_.n_entities_);
  EXPECT_EQ(5U, stats_.n_closures_);
  EXPECT_EQ(0U, stats_.n_unmatched_);
  EXPECT_EQ(2U, stats_.n_invalid_conditions_);
  EXPECT_EQ(1U, stats_.n_without_timezone_);
}

}  // namespace osr::test

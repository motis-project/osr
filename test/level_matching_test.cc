#include "gtest/gtest.h"

#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <set>

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/routing/parameters.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace fs = std::filesystem;

namespace osr {

// Surface parking spot at kQuery (level 0) above an underground passage:
// - way 10: steps from level -1 (node 1) up to level 0 (node 2), ~2 m west
//   of kQuery
// - way 11: underground footway on level -1, continuing from the bottom of
//   the steps to the west
// - way 12: untagged surface footway from the top of the steps to the east,
//   ~17 m north of kQuery
// - way 13: untagged surface footway, ~29 m east of kQuery
// All ways are connected (one foot component).
constexpr auto const kOsm = R"(
<osm version="0.6" generator="osr-test">
  <node id="1" lat="48.999850" lon="7.999970"/>
  <node id="2" lat="49.000150" lon="7.999970"/>
  <node id="3" lat="48.999850" lon="7.999500"/>
  <node id="4" lat="49.000150" lon="8.000400"/>
  <node id="5" lat="48.999850" lon="8.000400"/>
  <way id="10">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="steps"/><tag k="level" v="-1;0"/>
  </way>
  <way id="11">
    <nd ref="1"/><nd ref="3"/>
    <tag k="highway" v="footway"/><tag k="level" v="-1"/>
  </way>
  <way id="12">
    <nd ref="2"/><nd ref="4"/>
    <tag k="highway" v="footway"/>
  </way>
  <way id="13">
    <nd ref="4"/><nd ref="5"/>
    <tag k="highway" v="footway"/>
  </way>
</osm>
)";

constexpr auto const kQuery = geo::latlng{49.0, 8.0};

struct level_matching_test : ::testing::Test {
  static void SetUpTestSuite() {
    dir_ = fs::temp_directory_path() / "osr-level-matching";
    auto ec = std::error_code{};
    fs::remove_all(dir_, ec);
    fs::create_directories(dir_, ec);
    extract(false, test::write_osm_pbf("osr-level-matching", kOsm), dir_, {});
    w_ = std::make_unique<ways>(dir_, cista::mmap::protection::READ);
    l_ = std::make_unique<lookup>(*w_, dir_, cista::mmap::protection::READ);
  }

  static void TearDownTestSuite() {
    l_.reset();
    w_.reset();
    auto ec = std::error_code{};
    fs::remove_all(dir_, ec);
  }

  struct matches {
    std::map<std::uint64_t, float> dist_;  // OSM way -> distance
    float penalty_ref_;
  };

  static matches match(level_t const lvl) {
    auto out = match_result{};
    l_->match(get_parameters(search_profile::kFoot), location{kQuery, lvl},
              false, direction::kForward, 100.0, nullptr, search_profile::kFoot,
              {}, out);
    auto const m = out[match_idx_t{0U}];
    auto res = matches{.penalty_ref_ = m.penalty_ref_};
    for (auto i = 0U; i != m.size(); ++i) {
      res.dist_[to_idx(w_->way_osm_idx_[m.way_[i]])] = m.dist_to_way_[i];
    }
    return res;
  }

  static std::set<std::uint64_t> osm_ways(matches const& m) {
    auto ways = std::set<std::uint64_t>{};
    for (auto const& [osm_way, _] : m.dist_) {
      ways.insert(osm_way);
    }
    return ways;
  }

  static inline fs::path dir_;
  static inline std::unique_ptr<ways> w_;
  static inline std::unique_ptr<lookup> l_;
};

// The closer steps only touch level 0 at their top end and must not shadow
// the surface way (way 12 shadows the farther way 13).
TEST_F(level_matching_test, steps_do_not_shadow_surface_way_on_level_0) {
  auto const m = match(level_t{0.F});
  EXPECT_EQ((std::set<std::uint64_t>{10U, 12U}), osm_ways(m));
  EXPECT_EQ(m.dist_.at(12U), m.penalty_ref_);
}

TEST_F(level_matching_test, steps_do_not_shadow_surface_way_without_level) {
  auto const m = match(kNoLevel);
  EXPECT_EQ((std::set<std::uint64_t>{10U, 12U}), osm_ways(m));
  EXPECT_EQ(m.dist_.at(12U), m.penalty_ref_);
}

TEST_F(level_matching_test,
       steps_do_not_shadow_underground_way_on_level_minus_1) {
  auto const m = match(level_t{-1.F});
  EXPECT_EQ((std::set<std::uint64_t>{10U, 11U}), osm_ways(m));
  EXPECT_EQ(m.dist_.at(11U), m.penalty_ref_);
}

}  // namespace osr

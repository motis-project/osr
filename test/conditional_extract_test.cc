#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <utility>

#include "cista/mmap.h"

#include "gtest/gtest.h"

#include "fmt/format.h"

#include "osr/extract/extract.h"

#include "osr/geojson.h"
#include "osr/ways.h"
#include "xml_to_pbf.h"

namespace fs = std::filesystem;

namespace {

constexpr auto const kConditionalRestrictionsOsm =
    R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010"/>
  <node id="3" lat="48.0000" lon="9.0020"/>
  <node id="4" lat="47.9990" lon="8.9990"/>
  <node id="5" lat="47.9990" lon="9.0030"/>
  <node id="6" lat="48.0010" lon="9.0030"/>
  <node id="7" lat="48.0010" lon="8.9990"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
    <tag k="access:conditional" v="no @ (Mo-Fr 06:00-10:00)"/>
    <tag k="maxheight:hgv:conditional" v="3.8 @ (weight &gt; 7.5)"/>
    <tag k="hazmat:water:conditional" v="no @ (trailer)"/>
    <tag k="vehicle:conditional" v="no @ (Mo-Fr 06:00-10:00)"/>
    <tag k="maxstay:conditional" v="30 @ (Mo-Fr 06:00-10:00)"/>
    <tag k="opening_hours:conditional" v="closed @ (Mo-Fr 06:00-10:00)"/>
  </way>
  <way id="20">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
    <tag k="access:conditional" v="no @ (PH)"/>
  </way>
  <way id="100">
    <nd ref="4"/>
    <nd ref="5"/>
    <nd ref="6"/>
    <nd ref="7"/>
    <nd ref="4"/>
  </way>
  <relation id="1000">
    <member type="way" ref="100" role="outer"/>
    <tag k="type" v="boundary"/>
    <tag k="boundary" v="administrative"/>
    <tag k="admin_level" v="4"/>
    <tag k="timezone" v="Europe/Berlin"/>
  </relation>
</osm>)osm";

constexpr auto const kHgvAccessOsm = R"osm(<osm version="0.6" generator="test">
  <node id="1" lat="48.0000" lon="9.0000"/>
  <node id="2" lat="48.0000" lon="9.0010"/>
  <node id="3" lat="48.0000" lon="9.0020"/>
  <node id="4" lat="48.0000" lon="9.0030"/>
  <node id="5" lat="48.0000" lon="9.0040"/>
  <node id="6" lat="48.0000" lon="9.0050"/>
  <way id="10">
    <nd ref="1"/>
    <nd ref="2"/>
    <tag k="highway" v="primary"/>
    <tag k="hgv" v="yes"/>
  </way>
  <way id="20">
    <nd ref="2"/>
    <nd ref="3"/>
    <tag k="highway" v="primary"/>
    <tag k="hgv" v="designated"/>
  </way>
  <way id="30">
    <nd ref="3"/>
    <nd ref="4"/>
    <tag k="highway" v="primary"/>
    <tag k="hgv" v="delivery"/>
  </way>
  <way id="40">
    <nd ref="4"/>
    <nd ref="5"/>
    <tag k="highway" v="primary"/>
    <tag k="hgv" v="destination"/>
  </way>
  <way id="50">
    <nd ref="5"/>
    <nd ref="6"/>
    <tag k="highway" v="primary"/>
    <tag k="hgv" v="no"/>
  </way>
</osm>)osm";

fs::path prepare_extract_dir(std::string_view const name) {
  auto const dir = fs::temp_directory_path() / name;
  auto ec = std::error_code{};
  fs::remove_all(dir, ec);
  fs::create_directories(dir, ec);
  return dir;
}

}  // namespace

TEST(conditional_extract, stores_parseable_conditional_restrictions) {
  auto const dir = prepare_extract_dir("osr_conditionals_dir");

  osr::extract(
      false,
      osm::raw_reader{osr::test::xml_to_pbf(kConditionalRestrictionsOsm)}, dir,
      {});

  auto w = osr::ways{dir, cista::mmap::protection::READ};
  auto const way = w.find_way(osr::osm_way_idx_t{10});
  ASSERT_TRUE(way.has_value());

  auto const props = w.r_->way_properties_[*way];
  ASSERT_TRUE(props.has_conditionals());
  auto const* conditionals = w.r_->get_conditional_restrictions(*way);
  ASSERT_NE(nullptr, conditionals);

  ASSERT_EQ(2U, conditionals->access_.size());
  ASSERT_EQ(1U, conditionals->numeric_.size());
  auto const& access = w.r_->conditional_access_[conditionals->access_.begin_];
  EXPECT_EQ(osr::access_value::kNo, access.value_);
  EXPECT_EQ(osr::conditional_restriction_field::kAccess, access.field_);
  auto const& hazmat =
      w.r_->conditional_access_[conditionals->access_.begin_ + 1U];
  EXPECT_EQ(osr::conditional_restriction_field::kHazmatWater, hazmat.field_);
  EXPECT_EQ(osr::access_value::kNo, hazmat.value_);

  auto const& maxheight =
      w.r_->conditional_numeric_[conditionals->numeric_.begin_];
  EXPECT_EQ(osr::conditional_restriction_field::kMaxHeight, maxheight.field_);
  EXPECT_EQ(osr::conditional_transport_mode::kHgv, maxheight.mode_);
  EXPECT_EQ(osr::conditional_numeric_unit::kCentimeter, maxheight.value_.unit_);
  EXPECT_EQ(380U, maxheight.value_.value_);

  ASSERT_EQ(3U, w.r_->conditional_condition_sets_.size());
  ASSERT_EQ(1U, w.r_->opening_hours_weekday_ranges_.size());
  EXPECT_EQ(1U, w.r_->opening_hours_weekday_ranges_[0].from_);
  EXPECT_EQ(5U, w.r_->opening_hours_weekday_ranges_[0].to_);
  ASSERT_EQ(1U, w.r_->opening_hours_time_spans_.size());
  EXPECT_EQ(6U * 60U, w.r_->opening_hours_time_spans_[0].from_minutes_);
  EXPECT_EQ(10U * 60U, w.r_->opening_hours_time_spans_[0].to_minutes_);
}

TEST(conditional_extract, every_way_has_a_timezone) {
  auto nodes = std::string{};
  auto ways = std::string{};
  auto relations = std::string{};
  auto const add_area = [&](int const id, double const from, double const to,
                            int const admin_level,
                            std::string_view const timezone) {
    ways += fmt::format(R"(<way id="{}">)", id);
    auto n = id * 10;
    for (auto const [lat, lon] :
         {std::pair{47.0, from}, {47.0, to}, {49.0, to}, {49.0, from}}) {
      nodes += fmt::format(R"(<node id="{}" lat="{}" lon="{}"/>)", n, lat, lon);
      ways += fmt::format(R"(<nd ref="{}"/>)", n);
      ++n;
    }
    ways += fmt::format(R"(<nd ref="{}"/></way>)", id * 10);
    relations += fmt::format(R"(<relation id="{}">
  <member type="way" ref="{}" role="outer"/>
  <tag k="type" v="boundary"/>
  <tag k="boundary" v="administrative"/>
  <tag k="admin_level" v="{}"/>
  <tag k="timezone" v="{}"/>
</relation>)",
                             id, id, admin_level, timezone);
  };
  auto const n_ways = 300;
  for (auto i = 0; i != n_ways; ++i) {
    nodes += fmt::format(
        R"(<node id="{}" lat="48.0" lon="{}"/><node id="{}" lat="48.001" lon="{}"/>)",
        2 * i + 1, 8.005 + i * 0.01, 2 * i + 2, 8.005 + i * 0.01);
  }
  add_area(100, 8.0, 9.0, 2, "Europe/Berlin");
  add_area(101, 8.4, 8.6, 8, "Europe/Busingen");
  add_area(102, 10.0, 11.0, 2, "Europe/Vienna");
  for (auto i = 0; i != n_ways; ++i) {
    ways += fmt::format(
        R"(<way id="{}"><nd ref="{}"/><nd ref="{}"/><tag k="highway" v="primary"/></way>)",
        1000 + i, 2 * i + 1, 2 * i + 2);
  }

  auto const dir = prepare_extract_dir("osr_way_timezones_dir");
  osr::extract(false,
               osm::raw_reader{osr::test::xml_to_pbf(
                   R"(<osm version="0.6" generator="test">)" + nodes + ways +
                   relations + "</osm>")},
               dir, {});

  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  ASSERT_EQ(n_ways, w.n_ways());
  for (auto i = 0; i != n_ways; ++i) {
    auto const way = w.find_way(osr::osm_way_idx_t{1000U + i});
    ASSERT_TRUE(way.has_value());
    auto const tz = w.r_->get_timezone(*way);
    auto const name = tz == osr::conditional_timezone_idx_t::invalid()
                          ? std::string_view{}
                          : w.r_->timezones_[tz].view();
    EXPECT_EQ(i < 40    ? "Europe/Berlin"
              : i < 60  ? "Europe/Busingen"
              : i < 100 ? "Europe/Berlin"
              : i < 200 ? ""
                        : "Europe/Vienna",
              name)
        << i;
  }
  EXPECT_LT(w.r_->way_timezones_.size(), 30U);
}

TEST(conditional_extract, no_timezone_areas) {
  auto const dir = prepare_extract_dir("osr_no_timezones_dir");
  osr::extract(false, osm::raw_reader{osr::test::xml_to_pbf(kHgvAccessOsm)},
               dir, {});
  auto const w = osr::ways{dir, cista::mmap::protection::READ};
  for (auto i = osr::way_idx_t{0U}; i != w.n_ways(); ++i) {
    EXPECT_EQ(osr::conditional_timezone_idx_t::invalid(),
              w.r_->get_timezone(i));
  }
}

TEST(conditional_extract, writes_conditionals_to_geojson_debug_output) {
  auto const dir = prepare_extract_dir("osr_conditionals_geojson_dir");

  osr::extract(
      false,
      osm::raw_reader{osr::test::xml_to_pbf(kConditionalRestrictionsOsm)}, dir,
      {});

  auto w = osr::ways{dir, cista::mmap::protection::READ};
  auto const way = w.find_way(osr::osm_way_idx_t{10});
  ASSERT_TRUE(way.has_value());

  auto writer = osr::geojson_writer{w};
  writer.write_way(*way);
  auto const json = writer.string();

  EXPECT_NE(std::string::npos, json.find("\"has_conditionals\":true"));
  EXPECT_NE(std::string::npos, json.find("\"timezone\":\"Europe/Berlin\""));
  EXPECT_NE(std::string::npos,
            json.find("access:conditional = no @ (Mo-Fr 06:00-10:00)"));
  EXPECT_NE(std::string::npos,
            json.find("maxheight:hgv:conditional = 3.8 m @ (weight > 7.5 t)"));
  EXPECT_NE(std::string::npos,
            json.find("hazmat:water:conditional = no @ (trailer)"));
  EXPECT_EQ(std::string::npos, json.find("vehicle:conditional"));
  EXPECT_EQ(std::string::npos, json.find("maxstay:conditional"));
  EXPECT_EQ(std::string::npos, json.find("opening_hours:conditional"));
}

TEST(conditional_extract, ignores_unsupported_conditionals) {
  auto const dir = prepare_extract_dir("osr_conditionals_unsupported_dir");

  osr::extract(
      false,
      osm::raw_reader{osr::test::xml_to_pbf(kConditionalRestrictionsOsm)}, dir,
      {});

  auto w = osr::ways{dir, cista::mmap::protection::READ};
  auto const way = w.find_way(osr::osm_way_idx_t{20});
  ASSERT_TRUE(way.has_value());

  EXPECT_FALSE(w.r_->way_properties_[*way].has_conditionals());
  EXPECT_EQ(nullptr, w.r_->get_conditional_restrictions(*way));
}

TEST(conditional_extract, stores_hgv_access_values_separately) {
  auto const dir = prepare_extract_dir("osr_hgv_access_dir");

  osr::extract(false, osm::raw_reader{osr::test::xml_to_pbf(kHgvAccessOsm)},
               dir, {});

  auto w = osr::ways{dir, cista::mmap::protection::READ};
  auto const get_hgv_access = [&](osr::osm_way_idx_t const osm_way) {
    auto const way = w.find_way(osm_way);
    if (!way.has_value()) {
      return osr::access_value::kUnknown;
    }
    auto const* info = w.r_->get_hgv_info(*way);
    if (info == nullptr || !info->has(osr::hgv_info_field::kAccessFwd)) {
      return osr::access_value::kUnknown;
    }
    return info->hgv_access_fwd();
  };

  EXPECT_EQ(osr::access_value::kYes, get_hgv_access(osr::osm_way_idx_t{10}));
  EXPECT_EQ(osr::access_value::kDesignated,
            get_hgv_access(osr::osm_way_idx_t{20}));
  EXPECT_EQ(osr::access_value::kDelivery,
            get_hgv_access(osr::osm_way_idx_t{30}));
  EXPECT_EQ(osr::access_value::kDestination,
            get_hgv_access(osr::osm_way_idx_t{40}));
  EXPECT_EQ(osr::access_value::kNo, get_hgv_access(osr::osm_way_idx_t{50}));
}

#include "gtest/gtest.h"

#include <filesystem>
#include <memory>
#include <string_view>
#include <tuple>

#include "osr/class_attachment.h"
#include "osr/extract/extract.h"
#include "osr/ways.h"

#include "xml_to_pbf.h"

namespace osr {

struct attachment_fixture : testing::Test {
  void load(char const* name, std::string_view const osm) {
    dir_ = std::filesystem::temp_directory_path() / name;
    auto ec = std::error_code{};
    std::filesystem::remove_all(dir_, ec);
    std::filesystem::create_directories(dir_, ec);
    extract(false, osm::raw_reader{test::xml_to_pbf(osm)}, dir_, {});
    w_ = std::make_unique<ways>(dir_, cista::mmap::protection::READ);
  }

  void TearDown() override {
    w_.reset();
    auto ec = std::error_code{};
    std::filesystem::remove_all(dir_, ec);
  }

  node_idx_t node(std::uint64_t const osm_id) const {
    return w_->get_node_idx(osm_node_idx_t{osm_id});
  }

  way_idx_t way(std::uint64_t const osm_id) const {
    return *w_->find_way(osm_way_idx_t{osm_id});
  }

  std::filesystem::path dir_;
  std::unique_ptr<ways> w_;
};

// A two-way road 1 - 2 - 3 - 4 and, 33 m north of it:
// - a oneway bus loop 2 -> 10 -> 11 -> 3 whose entry (2 -> 10) is closed to
//   cars, like its pieces 10 -> 11 -> 3 should be (motis#1733 follow-up,
//   Bruegge station)
// - a service road 3 - 20 - 21 with a bollard at 20; 21 continues as footway
constexpr auto const kAttachmentOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.0000" lon="8.0000"/>
  <node id="2" lat="49.0000" lon="8.0010"/>
  <node id="3" lat="49.0000" lon="8.0020"/>
  <node id="4" lat="49.0000" lon="8.0030"/>
  <node id="10" lat="49.0003" lon="8.0012"/>
  <node id="11" lat="49.0003" lon="8.0018"/>
  <node id="20" lat="49.0001" lon="8.0024"><tag k="barrier" v="bollard"/></node>
  <node id="21" lat="49.0005" lon="8.0024"/>
  <node id="22" lat="49.0005" lon="8.0030"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/></way>
  <way id="2"><nd ref="2"/><nd ref="10"/><tag k="highway" v="service"/><tag k="oneway" v="yes"/><tag k="vehicle" v="no"/><tag k="psv" v="yes"/></way>
  <way id="3"><nd ref="10"/><nd ref="11"/><tag k="highway" v="service"/><tag k="oneway" v="yes"/><tag k="psv" v="yes"/></way>
  <way id="4"><nd ref="11"/><nd ref="3"/><tag k="highway" v="service"/><tag k="oneway" v="yes"/><tag k="psv" v="yes"/></way>
  <way id="5"><nd ref="3"/><nd ref="20"/><nd ref="21"/><tag k="highway" v="service"/></way>
  <way id="6"><nd ref="21"/><nd ref="22"/><tag k="highway" v="footway"/></way>
</osm>
)";

TEST_F(attachment_fixture, marks_nodes_off_the_main_network) {
  load("osr-class-attachment", kAttachmentOsm);

  auto const* car = w_->r_->get_class_attachment(component_class::kCar);
  ASSERT_NE(car, nullptr);

  // The road is the main network.
  for (auto const n : {2U, 3U}) {
    EXPECT_FALSE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }
  // The bus loop can be left, but not entered.
  for (auto const n : {10U, 11U}) {
    EXPECT_TRUE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }
  // Behind the bollard: neither.
  EXPECT_TRUE(car->is_unreachable(node(21U)));
  EXPECT_TRUE(car->is_dead_end(node(21U)));

  // On foot, everything is connected.
  auto const* foot = w_->r_->get_class_attachment(component_class::kFoot);
  ASSERT_NE(foot, nullptr);
  for (auto const n : {2U, 3U, 10U, 11U, 21U}) {
    EXPECT_FALSE(foot->is_unreachable(node(n)));
    EXPECT_FALSE(foot->is_dead_end(node(n)));
  }
}

// A two-way road 1 - 2 - ... - 8 and, 33 m north of it, a two-way side street
// 2 - 10 - 11 - 3. Turn restrictions at 2 and 3 keep cars from entering the
// side street; leaving it is allowed (motis#1733 follow-up, Schwerin
// Marienplatz, Muenchen Bahnhofplatz).
constexpr auto const kTurnRestrictionOsm = R"(
<osm version="0.6">
  <node id="1" lat="49.0000" lon="8.0000"/>
  <node id="2" lat="49.0000" lon="8.0010"/>
  <node id="3" lat="49.0000" lon="8.0020"/>
  <node id="4" lat="49.0000" lon="8.0030"/>
  <node id="5" lat="49.0000" lon="8.0040"/>
  <node id="6" lat="49.0000" lon="8.0050"/>
  <node id="7" lat="49.0000" lon="8.0060"/>
  <node id="8" lat="49.0000" lon="8.0070"/>
  <node id="10" lat="49.0003" lon="8.0012"/>
  <node id="11" lat="49.0003" lon="8.0018"/>
  <way id="1"><nd ref="1"/><nd ref="2"/><tag k="highway" v="residential"/></way>
  <way id="2"><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/></way>
  <way id="3"><nd ref="3"/><nd ref="4"/><tag k="highway" v="residential"/></way>
  <way id="4"><nd ref="4"/><nd ref="5"/><tag k="highway" v="residential"/></way>
  <way id="5"><nd ref="5"/><nd ref="6"/><tag k="highway" v="residential"/></way>
  <way id="6"><nd ref="6"/><nd ref="7"/><tag k="highway" v="residential"/></way>
  <way id="7"><nd ref="7"/><nd ref="8"/><tag k="highway" v="residential"/></way>
  <way id="20"><nd ref="2"/><nd ref="10"/><tag k="highway" v="residential"/></way>
  <way id="21"><nd ref="10"/><nd ref="11"/><tag k="highway" v="residential"/></way>
  <way id="22"><nd ref="11"/><nd ref="3"/><tag k="highway" v="residential"/></way>
  <relation id="1"><member type="way" ref="1" role="from"/><member type="node" ref="2" role="via"/><member type="way" ref="20" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_left_turn"/></relation>
  <relation id="2"><member type="way" ref="2" role="from"/><member type="node" ref="2" role="via"/><member type="way" ref="20" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_right_turn"/></relation>
  <relation id="3"><member type="way" ref="2" role="from"/><member type="node" ref="3" role="via"/><member type="way" ref="22" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_left_turn"/></relation>
  <relation id="4"><member type="way" ref="3" role="from"/><member type="node" ref="3" role="via"/><member type="way" ref="22" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="no_right_turn"/></relation>
</osm>
)";

TEST_F(attachment_fixture, marks_nodes_cars_cannot_turn_to) {
  load("osr-turn-restriction-attachment", kTurnRestrictionOsm);

  auto const* car = w_->r_->get_class_attachment(component_class::kCar);
  ASSERT_NE(car, nullptr);
  for (auto const n : {2U, 3U}) {
    EXPECT_FALSE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }
  for (auto const n : {10U, 11U}) {
    EXPECT_TRUE(car->is_unreachable(node(n)));
    EXPECT_FALSE(car->is_dead_end(node(n)));
  }

  // Turn restrictions do not apply on foot.
  auto const* foot = w_->r_->get_class_attachment(component_class::kFoot);
  ASSERT_NE(foot, nullptr);
  for (auto const n : {2U, 3U, 10U, 11U}) {
    EXPECT_FALSE(foot->is_unreachable(node(n)));
    EXPECT_FALSE(foot->is_dead_end(node(n)));
  }
}

// Per way at the restricted nodes 2 and 3: both are on the main network, but
// a car coming from the road cannot turn onto the side street there. A
// destination on the side street next to 2 / 3 is not reachable, an origin
// there gets back to the road. The road itself stays reachable both ways.
TEST_F(attachment_fixture, turn_restrictions_per_way) {
  load("osr-turn-restriction-attachment-per-way", kTurnRestrictionOsm);

  auto const& w = *w_;
  auto const car = component_class::kCar;
  for (auto const [n, side_street, road] :
       {std::tuple{2U, 20U, 1U}, std::tuple{3U, 22U, 3U}}) {
    EXPECT_FALSE(
        is_reachable_from_main_network(w, car, node(n), way(side_street)));
    EXPECT_TRUE(reaches_main_network(w, car, node(n), way(side_street)));

    EXPECT_TRUE(is_reachable_from_main_network(w, car, node(n), way(road)));
    EXPECT_TRUE(reaches_main_network(w, car, node(n), way(road)));

    // On foot, the side street is entered without restrictions.
    EXPECT_TRUE(is_reachable_from_main_network(w, component_class::kFoot,
                                               node(n), way(side_street)));
  }
}

}  // namespace osr

#include "osr/extract/area_obstacles.h"

#include <charconv>
#include <array>
#include <span>
#include <string>
#include <string_view>
#include <utility>

#include "cista/hash.h"

#include "osm/parse_blocks.h"
#include "osm/types.h"

#include "utl/zip.h"

#include "osr/extract/parse_tag_values.h"

namespace osr {

namespace {

using namespace std::string_view_literals;

// Buildings on pillars (e.g. a roof over a platform) do not block the ground
// below. min_height above this is a passage, not a building wall.
constexpr auto kPillarMinHeight = 2.5;  // meters

// Barriers that are walls: lines inside of an area that cannot be crossed.
// Gates, chains, bollards and the like can be passed, they are not obstacles
// (but see way_handler: most of them stop the merging of adjacent areas).
bool is_area_obstacle_barrier(std::string_view const barrier) {
  switch (cista::hash(barrier)) {
    case cista::hash("yes"):
    case cista::hash("wall"):
    case cista::hash("fence"):
    case cista::hash("hedge"):
    case cista::hash("retaining_wall"):
    case cista::hash("city_wall"):
    case cista::hash("guard_rail"): return true;
    default: return false;
  }
}

bool is_area_obstacle_building(std::string_view const building) {
  return !building.empty() && building != "no"sv && building != "roof"sv;
}

double parse_number(std::string_view const value) {
  auto number = 0.0;
  std::from_chars(value.data(), value.data() + value.size(), number);
  return number;
}

}  // namespace

void collect_area_obstacles(std::vector<osm::buf> const& blocks,
                            osm::hybrid_node_idx const& node_idx,
                            area_ways& areas,
                            utl::progress_tracker_ptr const& pt) {
  areas.index_areas();

  struct obstacle_ctx {
    std::vector<osm::way> ways_;
    std::vector<area_ways::obstacle> obstacles_;
    // level and layer tags, parsed for the obstacles close to an area only
    std::vector<std::pair<std::string, std::string>> level_layer_;
  };
  osm::parse_osm_block_parallel_collect<obstacle_ctx>(
      blocks, osm::skip{},
      [&](obstacle_ctx& ctx, std::int64_t const id, auto&& refs,
          auto&& tag_range) {
        auto building = std::string_view{};
        auto barrier = std::string_view{};
        auto level = std::string_view{};
        auto layer = std::string_view{};
        auto on_pillars = false;
        for (auto const& [k, v] : tag_range) {
          auto const value = std::string_view{v};
          switch (cista::hash(std::string_view{k})) {
            case cista::hash("building"): building = value; break;
            case cista::hash("barrier"): barrier = value; break;
            case cista::hash("level"): level = value; break;
            case cista::hash("indoor:level"):
              level = level.empty() ? value : level;
              break;
            case cista::hash("layer"): layer = value; break;
            case cista::hash("building:min_level"):
              on_pillars |= parse_number(value) > 0.0;
              break;
            case cista::hash("min_height"):
              on_pillars |= parse_number(value) > kPillarMinHeight;
              break;
            default: break;
          }
        }
        auto const is_building = is_area_obstacle_building(building);
        if (!is_building && !is_area_obstacle_barrier(barrier)) {
          return;
        }
        ctx.obstacles_.push_back(
            {.id_ = to_osm_way_idx(id),
             .kind_ = is_building ? area_ways::obstacle::kind::kBuilding
                                  : area_ways::obstacle::kind::kBarrier,
             .levels_ = 0U,
             .has_level_ = false,
             .on_pillars_ = is_building && on_pillars,
             .layer_ = 0,
             .nodes_ = {}});
        ctx.level_layer_.emplace_back(level, layer);
        auto& ow = ctx.ways_.emplace_back();
        ow.id = id;
        for (auto const ref : refs) {
          ow.node_refs.emplace_back(osm::node_ref{ref, {}});
        }
      },
      osm::skip{},
      [&](obstacle_ctx& ctx) {
        osm::update_locations(node_idx, ctx.ways_);
        auto nearby = std::vector<area_ways::obstacle>{};
        for (auto const [ow, o, ll] :
             utl::zip(ctx.ways_, ctx.obstacles_, ctx.level_layer_)) {
          if (ow.node_refs.size() < 2U) {
            continue;
          }
          auto box = point_box{};
          auto valid = true;
          for (auto const& n : ow.node_refs) {
            valid = valid && n.location().is_set();
            auto const pos = point::from_fixed(n.location());
            o.nodes_.emplace_back(to_osm_node_idx(n.ref()), pos);
            box.extend(pos);
          }
          if (valid && areas.is_near_area(box)) {
            auto const& [level, layer] = ll;
            o.has_level_ = !level.empty();
            o.levels_ = parse_level_bits(level);
            o.layer_ = parse_layer(layer);
            nearby.push_back(std::move(o));
          }
        }
        ctx.obstacles_ = std::move(nearby);
        ctx.ways_.clear();
        ctx.level_layer_.clear();
      },
      [&](std::size_t, obstacle_ctx&& ctx) {
        areas.add_obstacles(std::move(ctx.obstacles_));
      },
      pt->update_fn());
}

}  // namespace osr

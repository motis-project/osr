#include "osr/extract/osm_areas.h"

#include <cassert>
#include <charconv>
#include <cstdint>
#include <algorithm>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "cista/containers/rtree.h"

#include "date/tz.h"

#include "geo/box.h"

#include "osm/assembler/assembler_types.h"

#include "utl/lookup.h"
#include "utl/parallel_for.h"
#include "utl/parser/arg_parser.h"
#include "utl/verify.h"

#include "tg.h"

#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

namespace {

struct geom_deleter {
  void operator()(tg_geom* geom) const { tg_geom_free(geom); }
};

using geom_ptr = std::unique_ptr<tg_geom, geom_deleter>;

geom_ptr make_line_geom(std::vector<tg_point> const& points) {
  assert(points.size() >= 2U);

  auto* line = tg_line_new_ix(points.data(), static_cast<int>(points.size()),
                              TG_NATURAL);
  if (line == nullptr) {
    return nullptr;
  }
  auto* geom = tg_geom_new_linestring(line);
  tg_line_free(line);
  return geom_ptr{geom};
}

tg_ring* make_ring(std::vector<tg_point>& tmp,
                   std::span<osm::node_ref const> const ring) {
  tmp.clear();
  for (auto const& n : ring) {
    tmp.emplace_back(tg_point{n.location().lng(), n.location().lat()});
  }
  return tg_ring_new_ix(tmp.data(), static_cast<int>(tmp.size()), TG_YSTRIPES);
}

geom_ptr make_area_geom(osm::polygon_area const& area) {
  auto polys = std::vector<tg_poly*>{};
  auto inner_rings = std::vector<tg_ring*>{};
  auto ring_points = std::vector<tg_point>{};

  for (auto const& part : area.area_) {
    inner_rings.clear();
    for (auto i = 0U; i + 1U < part.offsets_.size(); ++i) {
      if (auto* inner = make_ring(ring_points, part.get_inner_at(i));
          inner != nullptr) {
        inner_rings.emplace_back(inner);
      }
    }

    auto* outer = make_ring(ring_points, part.get_outer());
    if (outer != nullptr) {
      polys.emplace_back(tg_poly_new(outer, inner_rings.data(),
                                     static_cast<int>(inner_rings.size())));
      tg_ring_free(outer);
    }

    for (auto* inner : inner_rings) {
      tg_ring_free(inner);
    }
  }

  auto* geom =
      tg_geom_new_multipolygon(polys.data(), static_cast<int>(polys.size()));
  for (auto* poly : polys) {
    tg_poly_free(poly);
  }
  return geom_ptr{geom};
}

constexpr auto const kTimezoneAdminLevel = std::uint8_t{13U};

std::optional<std::string_view> find_tag(
    std::span<std::pair<std::string, std::string> const> tags,
    std::string_view const key) {
  for (auto const& [k, v] : tags) {
    if (k == key) {
      return v;
    }
  }
  return std::nullopt;
}

std::optional<std::uint8_t> get_admin_level(
    std::int64_t const id,
    std::span<std::pair<std::string, std::string> const> tags) {
  auto const value = find_tag(tags, "admin_level");
  if (!value.has_value()) {
    return kTimezoneAdminLevel;
  }

  auto const level = utl::parse<std::uint8_t>(*value);
  if (level < 2U || level > 11U) {
    std::clog << "osr: ignored timezone area " << id
              << " with invalid admin_level=" << *value << '\n';
    return std::nullopt;
  }
  return level;
}

}  // namespace

struct osm_areas::impl {
  using area_idx_t = cista::strong<std::uint32_t, struct area_idx_>;

  struct area {
    tg_geom* geom_{nullptr};
    conditional_timezone_idx_t timezone_{conditional_timezone_idx_t::invalid()};
    std::uint8_t admin_level_{0U};
  };

  explicit impl(ways& w) : w_{w} {}

  ~impl() {
    for (auto const& area : areas_) {
      tg_geom_free(area.geom_);
    }
  }

  std::optional<conditional_timezone_idx_t> register_timezone(
      std::int64_t const id, std::string_view const name) {
    if (auto const tz = utl::lookup(timezone_idx_by_name_, name)) {
      return tz;
    }

    try {
      date::locate_zone(name);
    } catch (std::runtime_error const&) {
      std::clog << "osr: ignored timezone area " << id
                << " with unknown timezone=" << name << '\n';
      return std::nullopt;
    }

    utl::verify(
        w_.r_->timezones_.size() < std::numeric_limits<std::uint16_t>::max(),
        "too many timezones");
    auto const idx = conditional_timezone_idx_t{
        static_cast<std::uint16_t>(w_.r_->timezones_.size())};
    w_.r_->timezones_.emplace_back(name);
    timezone_idx_by_name_.emplace(std::string{name}, idx);
    return idx;
  }

  void add_area(osm::polygon_area const& osm_area,
                std::span<std::pair<std::string, std::string> const> tags) {
    auto const is_low_emission_zone =
        find_tag(tags, "boundary") == "low_emission_zone";
    auto const timezone_name = find_tag(tags, "timezone");
    auto const has_timezone =
        timezone_name.has_value() && timezone_name->empty() == false;
    if (!is_low_emission_zone && !has_timezone) {
      return;
    }

    auto admin_level = std::optional<std::uint8_t>{};
    auto timezone = std::optional<conditional_timezone_idx_t>{};
    if (has_timezone) {
      admin_level = get_admin_level(osm_area.origin_id_, tags);
      if (admin_level.has_value()) {
        timezone = register_timezone(osm_area.origin_id_, *timezone_name);
      }
    }

    if (!is_low_emission_zone && !timezone.has_value()) {
      return;
    }

    auto geom = make_area_geom(osm_area);
    if (geom == nullptr || tg_geom_error(geom.get()) != nullptr ||
        tg_geom_is_empty(geom.get())) {
      return;
    }

    auto const idx = area_idx_t{areas_.size()};
    areas_.emplace_back(area{
        .geom_ = geom.release(),
        .timezone_ = timezone.value_or(conditional_timezone_idx_t::invalid()),
        .admin_level_ = admin_level.value_or(0U),
    });

    for (auto const& part : osm_area.area_) {
      auto env = geo::box{};
      auto env_valid = false;
      for (auto const& n : part.get_outer()) {
        if (n.location().valid()) {
          env.extend(geo::latlng{n.location().lat(), n.location().lng()});
          env_valid = true;
        }
      }
      if (!env_valid) {
        continue;
      }
      auto const min = env.min_.lnglat_float();
      auto const max = env.max_.lnglat_float();
      if (is_low_emission_zone) {
        low_emission_zone_rtree_.insert(min, max, idx);
      }
      if (timezone.has_value()) {
        timezone_rtree_.insert(min, max, idx);
      }
    }
  }

  ways& w_;
  cista::raw::rtree<area_idx_t> low_emission_zone_rtree_;
  cista::raw::rtree<area_idx_t> timezone_rtree_;
  vec_map<area_idx_t, area> areas_;
  hash_map<std::string, conditional_timezone_idx_t> timezone_idx_by_name_;
};

osm_areas::osm_areas(ways& w) : impl_{std::make_unique<impl>(w)} {}

osm_areas::~osm_areas() = default;

void osm_areas::add_area(
    osm::polygon_area const& area,
    std::span<std::pair<std::string, std::string> const> tags) {
  impl_->add_area(area, tags);
}

void osm_areas::annotate_ways() {
  auto& w = impl_->w_;

  if (impl_->low_emission_zone_rtree_.m_.count_ != 0U) {
    utl::parallel_for_run_threadlocal<std::vector<tg_point>>(
        w.n_ways(), [&](std::vector<tg_point>& tmp, std::size_t const i) {
          auto const way = way_idx_t{static_cast<way_idx_t::value_t>(i)};
          auto const polyline = w.way_polylines_[way];
          if (polyline.size() < 2U) {
            return;
          }

          auto b = geo::box{};
          tmp.clear();
          for (auto const& p : polyline) {
            auto const pos = p.as_latlng();
            tmp.emplace_back(tg_point{pos.lng(), pos.lat()});
            b.extend(pos);
          }

          auto way_geom = geom_ptr{};
          auto intersects = false;
          impl_->low_emission_zone_rtree_.search(
              b.min_.lnglat_float(), b.max_.lnglat_float(),
              [&](auto const&, auto const&, impl::area_idx_t const idx) {
                // Build way geometry lazily and only once.
                if (way_geom == nullptr) {
                  way_geom = make_line_geom(tmp);
                  if (way_geom == nullptr) {
                    return false;
                  }
                }

                // Intersects with at least one LEZ -> stop
                if (tg_geom_intersects(impl_->areas_[idx].geom_,
                                       way_geom.get())) {
                  intersects = true;
                  return false;
                }

                // No intersection -> continue
                return true;
              });

          if (intersects) {
            w.r_->way_properties_[way].is_in_low_emission_zone_ = true;
          }
        });
  }

  if (impl_->timezone_rtree_.m_.count_ != 0U) {
    constexpr auto kChunk = std::size_t{1U} << 14U;
    auto const add = [](auto& timezones, way_idx_t const way,
                        conditional_timezone_idx_t const tz) {
      if (timezones.empty() || timezones.back().second != tz) {
        timezones.push_back({way, tz});
      }
    };
    auto chunks =
        std::vector<std::vector<pair<way_idx_t, conditional_timezone_idx_t>>>(
            (w.n_ways() + kChunk - 1U) / kChunk);
    utl::parallel_for_run(chunks.size(), [&](std::size_t const c) {
      auto const to = std::min<std::size_t>(w.n_ways(), (c + 1U) * kChunk);
      for (auto i = c * kChunk; i != to; ++i) {
        auto const way = way_idx_t{static_cast<way_idx_t::value_t>(i)};
        auto b = geo::box{};
        for (auto const& p : w.way_polylines_[way]) {
          b.extend(p.as_latlng());
        }
        add(chunks[c], way, get_timezone(b.centroid()));
      }
    });
    for (auto const& chunk : chunks) {
      for (auto const& [way, tz] : chunk) {
        add(w.r_->way_timezones_, way, tz);
      }
    }

    for (auto& [way, restrictions] : w.r_->way_conditionals_) {
      auto const tz = w.r_->get_timezone(way);
      if (tz == conditional_timezone_idx_t::invalid()) {
        continue;
      }

      auto const patch = [&](conditional_range const& r, auto const& v) {
        for (auto i = r.begin_; i != r.end_; ++i) {
          auto const cs = v[i].condition_set_;
          if (cs != conditional_condition_set_idx_t::invalid()) {
            w.r_->conditional_condition_sets_[to_idx(cs)].timezone_ = tz;
          }
        }
      };
      patch(restrictions.access_, w.r_->conditional_access_);
      patch(restrictions.oneway_, w.r_->conditional_oneway_);
      patch(restrictions.numeric_, w.r_->conditional_numeric_);
    }
  }
}

conditional_timezone_idx_t osm_areas::get_timezone(
    geo::latlng const& pos) const {
  if (impl_->timezone_rtree_.m_.count_ == 0U) {
    return conditional_timezone_idx_t::invalid();
  }

  auto best = impl::area_idx_t::invalid();
  auto const point = pos.lnglat_float();
  impl_->timezone_rtree_.search(
      point, point, [&](auto const&, auto const&, impl::area_idx_t const idx) {
        auto const& candidate = impl_->areas_[idx];
        if (!tg_geom_intersects_xy(candidate.geom_, pos.lng(), pos.lat())) {
          return true;
        }
        if (best == impl::area_idx_t::invalid()) {
          best = idx;
          return true;
        }
        auto const& current = impl_->areas_[best];
        if (candidate.admin_level_ > current.admin_level_ ||
            (candidate.admin_level_ == current.admin_level_ && idx < best)) {
          best = idx;
        }
        return true;
      });
  return best == impl::area_idx_t::invalid()
             ? conditional_timezone_idx_t::invalid()
             : impl_->areas_[best].timezone_;
}

}  // namespace osr

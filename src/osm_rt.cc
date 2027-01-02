#include "osr/osm_rt.h"

#include <cmath>
#include <algorithm>
#include <limits>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "geo/box.h"
#include "geo/polyline.h"

#include "protozero/pbf_reader.hpp"

#include "utl/concat.h"
#include "utl/helpers/algorithm.h"
#include "utl/parser/cstr.h"
#include "utl/verify.h"
#include "utl/zip.h"

#include "osr/lookup.h"

namespace osr {

constexpr auto const kOsmRtVersion = 1U;

constexpr auto const kMaxMatchDistance = 3.0;

struct road_closure {
  conditional_osm_direction direction_;
  std::string_view condition_;
};

struct way_section {
  friend bool operator<(way_section const& a, way_section const& b) {
    return std::tie(a.way_, a.dir_, a.from_, a.to_) <
           std::tie(b.way_, b.dir_, b.from_, b.to_);
  }

  way_idx_t way_;
  direction dir_;
  polyline_idx_t from_, to_;
};

std::vector<road_closure> get_road_closures(std::string_view const key,
                                            std::string_view const val) {
  auto is_conditional = false;
  auto dir = conditional_osm_direction::kNone;
  auto is_supported = false;
  auto is_first = true;
  utl::for_each_token(key, ':', [&](utl::cstr const token) {
    auto const t = token.view();
    if (std::exchange(is_first, false)) {
      is_supported = t == "motor_vehicle";
    } else if (t == "conditional") {
      is_conditional = true;
    } else if (t == "forward") {
      dir = conditional_osm_direction::kForward;
    } else if (t == "backward") {
      dir = conditional_osm_direction::kBackward;
    } else {
      is_supported = false;
    }
  });

  auto closures = std::vector<road_closure>{};
  if (!is_supported) {
    return closures;
  }
  if (!is_conditional) {
    if (val == "no") {
      closures.push_back({dir, {}});
    }
    return closures;
  }

  auto const trim = [](std::string_view const s) {
    return utl::cstr{s}.trim().view();
  };
  auto rest = val;
  for (auto at = rest.find('@'); at != std::string_view::npos;
       at = rest.find('@')) {
    auto const value = trim(rest.substr(0U, at));
    rest = rest.substr(at + 1U);
    auto const next = rest.find('@');
    auto const clause_end = next == std::string_view::npos
                                ? rest.size()
                                : std::min(rest.rfind(';', next), rest.size());
    auto const condition = trim(rest.substr(0U, clause_end));
    if (value == "no" && !condition.empty()) {
      closures.push_back({dir, condition});
    }
    rest = rest.substr(std::min(clause_end + 1U, rest.size()));
  }
  return closures;
}

std::optional<way_section> match_segment(ways const& w,
                                         way_idx_t const way,
                                         geo::latlng const& from,
                                         geo::latlng const& to) {
  auto const polyline = w.way_polylines_[way];
  auto const near_from = geo::box{from, kMaxMatchDistance};
  auto const near_to = geo::box{to, kMaxMatchDistance};
  auto const length = geo::distance(from, to);
  auto best = std::optional<way_section>{};
  auto best_error = std::numeric_limits<double>::max();
  auto const size = static_cast<int>(polyline.size());
  for (auto i = 0; i != size; ++i) {
    auto const a = polyline[static_cast<unsigned>(i)].as_latlng();
    if (!near_from.contains(a) || geo::distance(a, from) > kMaxMatchDistance) {
      continue;
    }
    for (auto const dir : {direction::kForward, direction::kBackward}) {
      auto const step = dir == direction::kForward ? 1 : -1;
      auto section_length = 0.0;
      auto pred = a;
      for (auto j = i + step; j >= 0 && j < size; j += step) {
        auto const b = polyline[static_cast<unsigned>(j)].as_latlng();
        section_length += geo::distance(pred, b);
        if (section_length > length + 2.0 * kMaxMatchDistance) {
          break;
        }
        pred = b;
        if (!near_to.contains(b) || geo::distance(b, to) > kMaxMatchDistance) {
          continue;
        }
        auto const error = geo::distance(a, from) + geo::distance(b, to) +
                           std::abs(section_length - length);
        if (error < best_error) {
          best_error = error;
          best = way_section{.way_ = way,
                             .dir_ = dir,
                             .from_ = polyline_idx_t{std::min(i, j)},
                             .to_ = polyline_idx_t{std::max(i, j)}};
        }
      }
    }
  }
  return best;
}

std::vector<way_section> match_geometry(ways const& w,
                                        lookup const& l,
                                        geo::polyline const& geometry) {
  auto sections = std::vector<way_section>{};
  for (auto i = 1U; i < geometry.size(); ++i) {
    l.find(geo::box{geometry[i - 1U], kMaxMatchDistance},
           [&](way_idx_t const way) {
             auto const s =
                 match_segment(w, way, geometry[i - 1U], geometry[i]);
             if (s.has_value()) {
               sections.push_back(*s);
             }
           });
  }

  utl::sort(sections);
  auto merged = std::vector<way_section>{};
  for (auto const& s : sections) {
    if (!merged.empty() && merged.back().way_ == s.way_ &&
        merged.back().dir_ == s.dir_ && s.from_ <= merged.back().to_) {
      merged.back().to_ = std::max(merged.back().to_, s.to_);
    } else {
      merged.push_back(s);
    }
  }
  return merged;
}

conditional_osm_direction to_way_direction(conditional_osm_direction const d,
                                           direction const way_dir) {
  if (d == conditional_osm_direction::kNone) {
    return d;
  }
  return (d == conditional_osm_direction::kForward) ==
                 (way_dir == direction::kForward)
             ? conditional_osm_direction::kForward
             : conditional_osm_direction::kBackward;
}

void read_osm_rt_header(protozero::pbf_reader header) {
  auto compat_version = std::optional<std::uint32_t>{};
  while (header.next()) {
    switch (header.tag_and_type()) {
      case tag_and_type(2U, protozero::pbf_wire_type::varint):
        compat_version = header.get_uint32();
        break;
      default: header.skip();
    }
  }
  utl::verify(compat_version.has_value(), "OSM-RT: compat_version missing");
  utl::verify(*compat_version <= kOsmRtVersion,
              "OSM-RT: unsupported compat_version={}", *compat_version);
}

void read_osm_rt_strings(protozero::pbf_reader table, osm_rt_feed& feed) {
  while (table.next()) {
    switch (table.tag_and_type()) {
      case tag_and_type(1U, protozero::pbf_wire_type::length_delimited): {
        auto const s = table.get_view();
        feed.strings_.emplace_back(std::string_view{s.data(), s.size()});
        break;
      }
      default: table.skip();
    }
  }
}

void read_osm_rt_entity(protozero::pbf_reader entity, osm_rt_feed& feed) {
  auto keys = std::vector<osm_rt_string_idx_t>{};
  auto values = std::vector<osm_rt_string_idx_t>{};
  auto lat = std::vector<double>{};
  auto lng = std::vector<double>{};
  auto const read_strings = [&](std::vector<osm_rt_string_idx_t>& to) {
    for (auto const i : entity.get_packed_uint32()) {
      to.push_back(osm_rt_string_idx_t{i});
    }
  };
  auto const read_coordinates = [&](std::vector<double>& to) {
    auto sum = std::uint64_t{0U};
    for (auto const delta : entity.get_packed_sint64()) {
      sum += static_cast<std::uint64_t>(delta);
      to.push_back(static_cast<double>(static_cast<std::int64_t>(sum)) * 1e-7);
    }
  };
  while (entity.next()) {
    switch (entity.tag_and_type()) {
      case tag_and_type(2U, protozero::pbf_wire_type::length_delimited):
        read_strings(keys);
        break;
      case tag_and_type(3U, protozero::pbf_wire_type::length_delimited):
        read_strings(values);
        break;
      case tag_and_type(8U, protozero::pbf_wire_type::length_delimited):
        read_coordinates(lat);
        break;
      case tag_and_type(9U, protozero::pbf_wire_type::length_delimited):
        read_coordinates(lng);
        break;
      default: entity.skip();
    }
  }
  utl::verify(keys.size() == values.size(),
              "OSM-RT: {} keys but {} values in an entity", keys.size(),
              values.size());
  utl::verify(lat.size() == lng.size(),
              "OSM-RT: {} latitudes but {} longitudes in an entity", lat.size(),
              lng.size());

  auto tags = std::vector<osm_rt_feed::tag>{};
  for (auto const [key, value] : utl::zip(keys, values)) {
    tags.push_back({key, value});
  }
  auto geometry = geo::polyline{};
  for (auto const [y, x] : utl::zip(lat, lng)) {
    geometry.emplace_back(y, x);
  }
  feed.tags_.emplace_back(tags);
  feed.geometry_.emplace_back(geometry);
}

osm_rt_feed read_osm_rt_feed(std::string_view const message) {
  auto feed = osm_rt_feed{};
  auto has_header = false;
  auto msg = protozero::pbf_reader{message.data(), message.size()};
  while (msg.next()) {
    switch (msg.tag_and_type()) {
      case tag_and_type(1U, protozero::pbf_wire_type::length_delimited):
        read_osm_rt_header(msg.get_message());
        has_header = true;
        break;
      case tag_and_type(2U, protozero::pbf_wire_type::length_delimited):
        read_osm_rt_entity(msg.get_message(), feed);
        break;
      case tag_and_type(3U, protozero::pbf_wire_type::length_delimited):
        read_osm_rt_strings(msg.get_message(), feed);
        break;
      default: msg.skip();
    }
  }
  utl::verify(has_header, "OSM-RT: header missing");
  for (auto const tags : feed.tags_) {
    for (auto const& t : tags) {
      utl::verify(
          t.key_ < feed.strings_.size() && t.value_ < feed.strings_.size(),
          "OSM-RT: string index out of range");
    }
  }
  return feed;
}

osm_rt_stats block_roads(ways const& w,
                         lookup const& l,
                         osm_rt_feed const& feed,
                         blocked_roads& roads) {
  auto stats = osm_rt_stats{};
  auto closures = std::vector<road_closure>{};
  for (auto e = osm_rt_entity_idx_t{0U}; e != feed.tags_.size(); ++e) {
    ++stats.n_entities_;

    closures.clear();
    for (auto const& t : feed.tags_[e]) {
      utl::concat(closures, get_road_closures(feed.strings_[t.key_].view(),
                                              feed.strings_[t.value_].view()));
    }
    if (closures.empty()) {
      continue;
    }
    ++stats.n_closures_;

    auto const geometry = feed.geometry_[e];
    auto const sections =
        match_geometry(w, l, geo::polyline(begin(geometry), end(geometry)));
    if (sections.empty()) {
      ++stats.n_unmatched_;
      continue;
    }

    auto is_valid = true;
    auto has_timezone = true;
    for (auto const& c : closures) {
      for (auto const& s : sections) {
        if (!c.condition_.empty() &&
            w.r_->get_timezone(s.way_) ==
                conditional_timezone_idx_t::invalid()) {
          has_timezone = false;
        } else if (!roads.block(w, s.way_, {s.from_, s.to_},
                                to_way_direction(c.direction_, s.dir_),
                                c.condition_)) {
          is_valid = false;
        }
      }
    }
    if (!is_valid) {
      ++stats.n_invalid_conditions_;
    }
    if (!has_timezone) {
      ++stats.n_without_timezone_;
    }
  }
  return stats;
}

}  // namespace osr

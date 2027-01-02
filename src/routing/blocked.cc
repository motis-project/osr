#include "osr/routing/blocked.h"

#include "date/tz.h"

#include "utl/erase_duplicates.h"
#include "utl/helpers/algorithm.h"
#include "utl/verify.h"

#include "osr/extract/conditional_parser.h"

using namespace std::chrono_literals;

namespace osr {

bool is_time_matching(ways::routing const& conditions,
                      timezone_cache_t const& timezones,
                      conditional_condition_set_idx_t const idx,
                      routing_time_t const t) {
  return matches_conditional_condition_set_utc(
      conditions, timezones, idx, t,
      [](conditional_condition const&) { return true; });
}

std::vector<std::chrono::minutes> get_times_of_day(
    ways::routing const& c, conditional_condition_set const& set) {
  constexpr auto const kDay = 24U * 60U;
  auto times = std::vector<std::chrono::minutes>{0min};
  for (auto i = set.conditions_.begin_; i != set.conditions_.end_; ++i) {
    auto const& condition = c.conditional_conditions_[i];
    if (condition.type_ != conditional_condition_type::kOpeningHours) {
      continue;
    }
    auto const rules = c.opening_hours_[condition.selector_].rules_;
    for (auto r = rules.begin_; r != rules.end_; ++r) {
      auto const spans = c.opening_hours_rules_[r].times_;
      for (auto s = spans.begin_; s != spans.end_; ++s) {
        auto const& span = c.opening_hours_time_spans_[s];
        times.push_back(std::chrono::minutes{span.from_minutes_ % kDay});
        times.push_back(std::chrono::minutes{span.to_minutes_ % kDay});
      }
    }
  }
  utl::erase_duplicates(times);
  return times;
}

road_state get_window_state(ways::routing const& conditions,
                            timezone_cache_t const& timezones,
                            conditional_condition_set_idx_t const idx,
                            routing_time_t const from,
                            routing_time_t const to) {
  auto const& set = conditions.conditional_condition_sets_[to_idx(idx)];
  auto const times_of_day = get_times_of_day(conditions, set);
  auto const is_blocked = is_time_matching(conditions, timezones, idx, from);
  auto const is_change = [&](routing_time_t const t) {
    return is_time_matching(conditions, timezones, idx, t) != is_blocked;
  };

  for (auto t = from; t <= to;) {
    auto offset = 0s;
    auto last = to;
    if (set.timezone_ != conditional_timezone_idx_t::invalid()) {
      auto const info = timezones[to_idx(set.timezone_)]->get_info(t);
      offset = info.offset;
      last = std::min(to, routing_time_t{info.end - 1s});
    }
    if (is_change(t)) {
      return road_state::kMaybeBlocked;
    }
    for (auto day = std::chrono::floor<std::chrono::days>(t + offset);
         day <= last + offset; day += std::chrono::days{1}) {
      for (auto const time_of_day : times_of_day) {
        auto const x = routing_time_t{day + time_of_day - offset};
        if (x > t && x <= last && is_change(x)) {
          return road_state::kMaybeBlocked;
        }
      }
    }
    t = last + 1s;
  }
  return is_blocked ? road_state::kBlocked : road_state::kOpen;
}

blocked_roads::blocked_roads(ways const& w) : timezones_{w.timezones_} {
  ways_.resize(w.n_ways());
}

bool blocked_roads::block(ways const& w,
                          way_idx_t const way,
                          polyline_range const range,
                          conditional_osm_direction const dir,
                          std::string_view const condition) {
  auto const osm_nodes = w.way_osm_nodes_[way];
  utl::verify(range.from_ < range.to_ && to_idx(range.to_) < osm_nodes.size(),
              "blocked_roads: invalid range [{}, {}) on way {} with {} nodes",
              to_idx(range.from_), to_idx(range.to_),
              to_idx(w.way_osm_idx_[way]), osm_nodes.size());

  auto condition_set = conditional_condition_set_idx_t::invalid();
  if (!condition.empty()) {
    auto builder = conditional_storage_builder{
        .routing_ = conditions_, .timezone_ = w.r_->get_timezone(way)};
    auto const parsed = parse_conditional_condition_set(condition, builder);
    if (!parsed.has_value()) {
      return false;
    }
    condition_set = *parsed;
  }

  auto edges = way_edge_range{};
  auto const nodes = w.r_->way_nodes_[way];
  auto n_seen = std::uint16_t{0U};
  auto prev = polyline_idx_t{0U};
  for (auto i = std::uint16_t{0U};
       i != osm_nodes.size() && n_seen != nodes.size(); ++i) {
    if (w.node_to_osm_[nodes[n_seen]] != osm_nodes[i]) {
      continue;
    }
    auto const pos = polyline_idx_t{i};
    if (n_seen != 0U && range.overlaps({prev, pos})) {
      if (edges.from_ == edges.to_) {
        edges.from_ = way_edge_idx_t{static_cast<std::uint16_t>(n_seen - 1U)};
      }
      edges.to_ = way_edge_idx_t{n_seen};
    }
    prev = pos;
    ++n_seen;
  }

  sections_.push_back(section{.way_ = way,
                              .polyline_ = range,
                              .edges_ = edges,
                              .direction_ = dir,
                              .condition_ = condition_set});
  ways_.set(way, true);
  return true;
}

void blocked_roads::finish(ways const& w) {
  utl::sort(sections_,
            [](section const& a, section const& b) { return a.way_ < b.way_; });

  cut_off_.clear();
  auto const is_split = [&](way_idx_t const way, way_edge_idx_t const edge) {
    auto const is_in_section = [&](direction const dir) {
      return get_state(way, dir, [&](section const& s) {
               return s.edges_.contains(edge) ? road_state::kBlocked
                                              : road_state::kOpen;
             }) == road_state::kBlocked;
    };
    return affects(way) && is_in_section(direction::kForward) &&
           is_in_section(direction::kBackward);
  };

  auto mainland = hash_set<node_idx_t>{};
  auto seen = hash_set<node_idx_t>{};
  auto const add = [&](node_idx_t const n) {
    if (cut_off_.contains(n) || mainland.contains(n)) {
      return;
    }
    auto& target = reaches_mainland(*w.r_, n, seen, is_split,
                                    [&](node_idx_t const x) {
                                      return mainland.contains(x) ||
                                             seen.size() > kMaxIslandNodes;
                                    })
                       ? mainland
                       : cut_off_;
    target.insert(begin(seen), end(seen));
  };

  for (auto const& s : sections_) {
    auto const nodes = w.r_->way_nodes_[s.way_];
    for (auto e = s.edges_.from_; e != s.edges_.to_; ++e) {
      if (is_split(s.way_, e)) {
        add(nodes[to_idx(e)]);
        add(nodes[to_idx(e) + 1U]);
      }
    }
  }
}

active_blocked_roads::active_blocked_roads(
    blocked_roads const& roads,
    std::optional<routing_time_t> const start_time,
    direction const search_dir,
    std::chrono::seconds const max_duration)
    : roads_{roads},
      start_time_{start_time},
      search_dir_{search_dir},
      max_duration_{max_duration} {
  auto const& sets = roads.conditions_.conditional_condition_sets_;
  if (sets.empty()) {
    return;
  }

  utl::verify(start_time.has_value(),
              "blocked roads with conditions need a start time");
  auto const from = search_dir == direction::kForward
                        ? *start_time
                        : *start_time - max_duration;
  auto const to = from + max_duration;
  for (auto i = conditional_condition_set_idx_t{0U}; i != sets.size(); ++i) {
    states_.push_back(
        get_window_state(roads.conditions_, roads.timezones_, i, from, to));
  }
  has_changes_ = utl::any_of(states_, [](road_state const s) {
    return s == road_state::kMaybeBlocked;
  });
}

bool active_blocked_roads::matches_time(
    conditional_condition_set_idx_t const idx, routing_time_t const t) const {
  return is_time_matching(roads_.conditions_, roads_.timezones_, idx, t);
}

}  // namespace osr

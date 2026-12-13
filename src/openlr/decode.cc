#include "osr/openlr/decode.h"

#include <chrono>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <array>
#include <functional>
#include <limits>
#include <numeric>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "geo/box.h"
#include "geo/polyline.h"

#include "utl/enumerate.h"
#include "utl/to_vec.h"
#include "utl/verify.h"

#include "osr/location.h"
#include "osr/lookup.h"
#include "osr/routing/route.h"
#include "osr/routing/with_profile.h"
#include "osr/ways.h"

namespace osr::openlr {

// Heuristic score for a candidate line with FOW (column) at an LRP with FOW
// (row)
constexpr auto const kFowScore =
    std::array{std::array{0.50, 0.50, 0.50, 0.50, 0.50, 0.50, 0.50, 0.50},
               std::array{0.50, 1.00, 0.75, 0.00, 0.00, 0.00, 0.00, 0.00},
               std::array{0.50, 0.75, 1.00, 0.75, 0.50, 0.00, 0.00, 0.00},
               std::array{0.50, 0.00, 0.75, 1.00, 0.50, 0.50, 0.00, 0.00},
               std::array{0.50, 0.00, 0.50, 0.50, 1.00, 0.50, 0.00, 0.00},
               std::array{0.50, 0.00, 0.00, 0.50, 0.50, 1.00, 0.00, 0.00},
               std::array{0.50, 0.00, 0.00, 0.00, 0.00, 0.00, 1.00, 0.00},
               std::array{0.50, 0.00, 0.00, 0.00, 0.00, 0.00, 0.00, 1.00}};

// Location Reference Point
struct lrp {
  bool is_last() const { return !path_.has_value(); }

  geo::latlng pos_{};
  line_attributes line_{};
  std::optional<path_attributes> path_{};
  bool is_first_{false};
  double max_bearing_distance_{std::numeric_limits<double>::infinity()};
};

// Candidate line: the LRP projected onto a way travelled in direction dir_.
struct candidate {
  way_idx_t way_{way_idx_t::invalid()};
  direction dir_{direction::kForward};
  double dist_to_way_{};
  geo::latlng pos_on_way_{};
  std::size_t segment_idx_{};
  double score_{};
  cost_t penalty_{};

  // graph nodes to leave the LRP towards (not for the last LRP) and to arrive
  // from (not for the first LRP)
  candidate_node ahead_{};
  candidate_node behind_{};
  endpoint_state_t origin_state_{kNoEndpointState};
  endpoint_state_t destination_state_{kNoEndpointState};
};

// Route from candidate from_ of an LRP to candidate to_ of the next LRP.
struct route_candidate {
  std::size_t from_{};
  std::size_t to_{};
  cost_t cost_{};
  path path_{};
};

cost_t add_cost(cost_t const a, cost_t const b) {
  return clamp_cost(static_cast<std::uint64_t>(a) +
                    static_cast<std::uint64_t>(b));
}

geo::latlng interpolate(geo::latlng const& a,
                        geo::latlng const& b,
                        double const ratio) {
  return {a.lat_ + (b.lat_ - a.lat_) * ratio,
          a.lng_ + (b.lng_ - a.lng_) * ratio};
}

double bearing_deviation(interval const& bearing, double const angle) {
  auto const normalize = [](double const x) {
    return std::fmod(std::fmod(x, 360.0) + 360.0, 360.0);
  };
  auto const from = normalize(bearing.from_);
  auto const to = normalize(bearing.to_);
  auto const x = normalize(angle);
  if (from <= to ? (x >= from && x <= to) : (x >= from || x <= to)) {
    return 0.0;
  }
  auto const diff = [](double const a, double const b) {
    return std::abs(std::fmod(std::abs(a - b) + 180.0, 360.0) - 180.0);
  };
  return std::min(diff(from, x), diff(to, x));
}

double frc_score(frc const wanted, frc const actual) {
  return 1.0 -
         std::abs(std::to_underlying(actual) - std::to_underlying(wanted)) /
             7.0;
}

// Bearing from start to the point `distance` meters further along the
// polyline in direction dir (spec: BEARDIST, or the end of the line if it is
// shorter).
std::optional<double> line_bearing(auto const& line,
                                   geo::latlng const& start,
                                   std::size_t const segment_idx,
                                   direction const dir,
                                   double const distance) {
  constexpr auto const kMinBearingLength = 1.0;

  auto const fwd = dir == direction::kForward;
  auto prev = start;
  auto remaining = distance;
  for (auto i = static_cast<std::int64_t>(fwd ? segment_idx + 1U : segment_idx);
       i >= 0 && i < static_cast<std::int64_t>(line.size());
       i += fwd ? 1 : -1) {
    auto const next = line[static_cast<std::size_t>(i)];
    auto const d = geo::distance(prev, next);
    if (d >= remaining && d > 0.0) {
      return geo::bearing(start, interpolate(prev, next, remaining / d));
    }
    remaining -= d;
    prev = next;
  }
  if (distance - remaining < kMinBearingLength) {
    return std::nullopt;
  }
  return geo::bearing(start, prev);
}

std::vector<lrp> get_lrps(line_reference const& ref) {
  utl::verify(!ref.points_.empty(), "OpenLR: line reference without LRPs");
  auto points = utl::to_vec(ref.points_, [](location_reference_point const& p) {
    auto const& dnp = p.path_.dnp_meters_;
    utl::verify(
        dnp.from_ >= 0.0 && dnp.from_ <= dnp.to_ && dnp.to_ <= kMaxDnpMeters,
        "OpenLR: invalid DNP interval [{}, {}]", dnp.from_, dnp.to_);
    return lrp{.pos_ = p.pos_,
               .line_ = p.line_,
               .path_ = p.path_,
               .max_bearing_distance_ = dnp.to_};
  });
  points.front().is_first_ = true;
  // The last LRP looks back along the preceding path.
  points.push_back(
      {.pos_ = ref.last_.pos_,
       .line_ = ref.last_.line_,
       .max_bearing_distance_ = points.back().max_bearing_distance_});
  return points;
}

double bearing_distance(lrp const& point, decoder_config const& config) {
  if (!config.cap_bearing_distance_at_dnp_) {
    return config.bearing_distance_m_;
  }
  return std::max(
      1.0, std::min(config.bearing_distance_m_, point.max_bearing_distance_));
}

template <Profile P>
std::vector<candidate> find_candidates(ways const& w,
                                       lookup const& l,
                                       typename P::parameters const& params,
                                       lrp const& point,
                                       decoder_config const& config) {
  auto const approx_distance_lng_degrees =
      geo::approx_distance_lng_degrees(point.pos_);
  auto const state_of = [&](route_end const end, geo::latlng const& pos) {
    return endpoint_state_of<P>(params, end, [&]() { return pos; });
  };
  auto const is_feasible = [&](way_idx_t const way, direction const dir,
                               route_end const end, geo::latlng const& pos) {
    return P::endpoint_way_feasible(
        params, endpoint_way_query{.w_ = *w.r_,
                                   .timezones_ = w.timezones_,
                                   .way_ = way,
                                   .props_ = w.r_->way_properties_[way],
                                   .way_dir_ = dir,
                                   .search_dir_ = direction::kForward,
                                   .end_ = end,
                                   .state_ = state_of(end, pos),
                                   .start_time_ = std::nullopt});
  };

  auto candidates = std::vector<candidate>{};
  l.find(
      geo::box{point.pos_, config.search_radius_m_}, [&](way_idx_t const way) {
        auto const [squared_dist, pos_on_way, segment_idx] =
            geo::approx_squared_distance_to_polyline<
                std::tuple<double, geo::latlng, std::size_t>>(
                point.pos_, w.way_polylines_[way], approx_distance_lng_degrees);
        auto const dist_to_way = std::sqrt(squared_dist);
        if (dist_to_way >= config.search_radius_m_) {
          return;
        }

        auto const road_class = w.way_road_classes_[way];
        auto const attribute_score =
            config.geo_weight_ * (1.0 - dist_to_way / config.search_radius_m_) +
            config.frc_weight_ *
                frc_score(point.line_.frc_, get_frc(road_class.type())) +
            config.fow_weight_ *
                kFowScore[std::to_underlying(point.line_.fow_)]
                         [std::to_underlying(get_fow(road_class))];

        for (auto const dir : {direction::kForward, direction::kBackward}) {
          if ((!point.is_last() &&
               !is_feasible(way, dir, route_end::kOrigin, pos_on_way)) ||
              (!point.is_first_ &&
               !is_feasible(way, dir, route_end::kDestination, pos_on_way))) {
            continue;
          }

          // The last LRP's bearing points back along the line.
          auto const bearing =
              line_bearing(w.way_polylines_[way], pos_on_way, segment_idx,
                           point.is_last() ? opposite(dir) : dir,
                           bearing_distance(point, config));
          if (!bearing.has_value()) {
            continue;
          }
          auto const deviation =
              bearing_deviation(point.line_.bearing_degrees_, *bearing);
          if (deviation > config.max_bearing_deviation_deg_) {
            continue;
          }

          auto const score = attribute_score +
                             config.bearing_weight_ * (1.0 - deviation / 180.0);
          if (score < config.min_score_) {
            continue;
          }
          candidates.push_back(
              {.way_ = way,
               .dir_ = dir,
               .dist_to_way_ = dist_to_way,
               .pos_on_way_ = pos_on_way,
               .segment_idx_ = segment_idx,
               .score_ = score,
               .penalty_ = static_cast<cost_t>(std::lround(
                   (1.0 - std::clamp(score, 0.0, 1.0)) *
                   static_cast<double>(config.candidate_penalty_)))});
        }
      });

  std::ranges::sort(candidates, std::greater{}, &candidate::score_);
  candidates.resize(
      std::min(candidates.size(), config.max_candidates_per_lrp_));

  auto const loc = location{.pos_ = point.pos_, .lvl_ = kNoLevel};
  for (auto& c : candidates) {
    auto const next_node = [&](route_end const end, direction const node_dir,
                               endpoint_state_t const state) {
      return l.find_next_node<P>(
          params, c.way_, c.dist_to_way_, loc, node_dir, loc.lvl_,
          end == route_end::kDestination, direction::kForward, nullptr, state,
          approx_distance_lng_degrees, c.pos_on_way_, c.segment_idx_);
    };
    if (!point.is_last()) {
      c.origin_state_ = state_of(route_end::kOrigin, c.pos_on_way_);
      c.ahead_ = next_node(route_end::kOrigin, c.dir_, c.origin_state_);
    }
    if (!point.is_first_) {
      c.destination_state_ = state_of(route_end::kDestination, c.pos_on_way_);
      c.behind_ = next_node(route_end::kDestination, opposite(c.dir_),
                            c.destination_state_);
    }
  }
  return candidates;
}

void add_match(match_result& out, candidate const& c, route_end const end) {
  auto const leave = end == route_end::kOrigin;
  auto const& n = leave ? c.ahead_ : c.behind_;
  auto const node =
      match_result::node{.node_ = n.node_,
                         .dist_to_node_ = static_cast<float>(n.dist_to_node_),
                         .cost_ = n.cost_};
  auto const node_dir = leave ? c.dir_ : opposite(c.dir_);
  out.start(kNoLevel);
  out.add(static_cast<float>(c.dist_to_way_), c.way_,
          node_dir == direction::kForward ? match_result::nodes{.right_ = node}
                                          : match_result::nodes{.left_ = node},
          leave ? c.origin_state_ : c.destination_state_);
  out.finish();
}

double dnp_tolerance(double const dnp, decoder_config const& config) {
  return dnp * config.dnp_tolerance_fraction_ + config.dnp_tolerance_m_;
}

// 1 within the DNP interval, decreasing to 0 at the tolerance limit and below
// 0 outside of it.
double dnp_score(double const dist,
                 interval const& dnp,
                 decoder_config const& config) {
  if (dist < dnp.from_) {
    return 1.0 - (dnp.from_ - dist) / dnp_tolerance(dnp.from_, config);
  }
  if (dist > dnp.to_) {
    return 1.0 - (dist - dnp.to_) / dnp_tolerance(dnp.to_, config);
  }
  return 1.0;
}

bool has_geometry(path const& p) {
  return std::ranges::any_of(p.segments_, [](path::segment const& s) {
    return std::ranges::adjacent_find(s.polyline_, std::not_equal_to{}) !=
           end(s.polyline_);
  });
}

std::vector<route_candidate> find_routes(decoder const& d,
                                         lrp const& from_lrp,
                                         lrp const& to_lrp,
                                         std::vector<candidate> const& from,
                                         std::vector<candidate> const& to) {
  auto const& attrs = *from_lrp.path_;
  auto const& config = d.config_;

  // Paths longer than the DNP tolerance are rejected. Their cost (length +
  // connectors) bounds the search.
  auto const max_dnp =
      attrs.dnp_meters_.to_ + dnp_tolerance(attrs.dnp_meters_.to_, config);
  auto const max_cost = clamp_cost(static_cast<std::uint64_t>(
      std::ceil(max_dnp + 2.0 * config.search_radius_m_) + 1.0));

  auto from_matches = match_result{};
  for (auto const& c : from) {
    add_match(from_matches, c, route_end::kOrigin);
  }
  auto to_matches = match_result{};
  for (auto const& c : to) {
    add_match(to_matches, c, route_end::kDestination);
  }
  auto const get_dir = [](candidate const& c) { return c.dir_; };
  auto paths =
      route_distance_matrix(d.params_, d.w_, d.l_, d.profile_,
                            location{.pos_ = from_lrp.pos_, .lvl_ = kNoLevel},
                            location{.pos_ = to_lrp.pos_, .lvl_ = kNoLevel},
                            from_matches, utl::to_vec(from, get_dir),
                            to_matches, utl::to_vec(to, get_dir), max_cost);

  auto routes = std::vector<route_candidate>{};
  for (auto from_idx = 0U; from_idx != from.size(); ++from_idx) {
    for (auto const [to_idx, to_candidate] : utl::enumerate(to)) {
      auto& p = paths[from_idx][to_idx];
      if (!p.has_value()) {
        continue;
      }
      auto const score = dnp_score(p->dist_, attrs.dnp_meters_, config);
      if (score < 0.0 || !has_geometry(*p)) {
        continue;
      }
      auto const dnp_penalty = static_cast<cost_t>(std::lround(
          (1.0 - score) * static_cast<double>(config.dnp_penalty_)));
      routes.push_back(
          {.from_ = from_idx,
           .to_ = to_idx,
           .cost_ =
               add_cost(p->cost_, add_cost(to_candidate.penalty_, dnp_penalty)),
           .path_ = std::move(*p)});
    }
  }
  return routes;
}

struct chain {
  // first LRP pair without a route continuing the chain
  std::optional<std::size_t> broken_pair_{};
  std::vector<std::size_t> candidates_{};  // per LRP
  std::vector<path> paths_{};  // per LRP pair
};

// Cheapest sequence of candidates (one per LRP) connected by routes.
chain select_chain(std::vector<std::vector<candidate>> const& candidates,
                   std::vector<std::vector<route_candidate>>& routes) {
  struct state {
    cost_t cost_{kInfeasible};
    std::size_t pred_{};
    std::size_t route_{};
  };

  auto states = std::vector<std::vector<state>>(candidates.size());
  // Charge each LRP once, on arrival, including the initial candidates.
  states.front() = utl::to_vec(candidates.front(), [](candidate const& c) {
    return state{.cost_ = c.penalty_};
  });
  for (auto const [pair, pair_routes] : utl::enumerate(routes)) {
    auto& next = states[pair + 1U];
    next.resize(candidates[pair + 1U].size());
    for (auto const [route_idx, r] : utl::enumerate(pair_routes)) {
      auto const prev_cost = states[pair][r.from_].cost_;
      if (prev_cost == kInfeasible) {
        continue;
      }
      auto const cost = add_cost(prev_cost, r.cost_);
      if (cost < next[r.to_].cost_) {
        next[r.to_] = {.cost_ = cost, .pred_ = r.from_, .route_ = route_idx};
      }
    }
    if (std::ranges::all_of(
            next, [](state const& s) { return s.cost_ == kInfeasible; })) {
      return {.broken_pair_ = pair};
    }
  }

  auto c = chain{.candidates_ = std::vector<std::size_t>(candidates.size()),
                 .paths_ = std::vector<path>(routes.size())};
  auto const best =
      std::ranges::min_element(states.back(), std::less{}, &state::cost_);
  auto candidate_idx =
      static_cast<std::size_t>(std::distance(begin(states.back()), best));
  c.candidates_.back() = candidate_idx;
  for (auto pair = routes.size(); pair-- != 0U;) {
    auto const& s = states[pair + 1U][candidate_idx];
    c.paths_[pair] = std::move(routes[pair][s.route_].path_);
    candidate_idx = s.pred_;
    c.candidates_[pair] = candidate_idx;
  }
  return c;
}

double mid(interval const& x) { return (x.from_ + x.to_) / 2.0; }

// Offsets refer to the encoder's path between the first / last LRP pair. Path
// lengths differ between maps, so metre offsets are scaled by decoded / DNP.
double offset_meters(std::optional<offset> const& o,
                     double const decoded_length,
                     interval const& dnp) {
  if (!o.has_value()) {
    return 0.0;
  }
  auto const value = mid(o->value_);
  if (o->format_ == offset_format::kRelative) {
    return value * decoded_length;
  }
  auto const encoded_length = mid(dnp);
  return encoded_length > 0.0 ? value / encoded_length * decoded_length : value;
}

double geometry_length(path const& p) {
  auto length = 0.0;
  for (auto const& s : p.segments_) {
    length += geo::length(s.polyline_);
  }
  return length;
}

void trim_front(geo::polyline& line, double remaining) {
  for (auto i = 1U; i < line.size(); ++i) {
    auto const d = geo::distance(line[i - 1U], line[i]);
    if (d > remaining) {
      line[i - 1U] = interpolate(line[i - 1U], line[i], remaining / d);
      line.erase(begin(line), begin(line) + (i - 1U));
      return;
    }
    remaining -= d;
  }
  line.clear();
}

// Use geometry throughout: rounded segment distances lose sub-metre connectors.
void trim(path& p, double const front, double const end_dist) {
  auto distance = 0.0;
  auto first = 0U;
  auto last = 0U;
  for (auto& s : p.segments_) {
    auto& line = s.polyline_;
    auto const length = geo::length(line);
    auto const start = distance;
    distance += length;
    if (start >= end_dist) {
      break;
    }
    ++last;
    if (distance <= front) {
      ++first;
      continue;
    }
    if (start >= front && distance <= end_dist) {
      continue;
    }
    if (start < front) {
      trim_front(line, front - start);
      s.from_ = node_idx_t::invalid();
    }
    if (distance > end_dist) {
      std::ranges::reverse(line);
      trim_front(line, distance - end_dist);
      std::ranges::reverse(line);
      s.to_ = node_idx_t::invalid();
    }
    auto const kept = geo::length(line);
    // Prorate once, even when both offsets cut the same segment.
    auto const fraction = std::min(1.0, kept / length);
    s.dist_ = static_cast<distance_t>(std::round(kept));
    s.cost_ = static_cast<cost_t>(std::round(s.cost_ * fraction));
    s.duration_ = std::chrono::round<duration_t>(s.duration_ * fraction);
  }
  p.segments_.resize(last);
  p.segments_.erase(begin(p.segments_), begin(p.segments_) + first);
  p.dist_ = geometry_length(p);
}

// Concatenates the paths between the LRPs and applies the offsets.
std::optional<path> concatenate(std::vector<path>& paths,
                                std::vector<lrp> const& points,
                                offsets const& o) {
  auto p = path{.cost_ = 0U};
  for (auto const [i, x] : utl::enumerate(paths)) {
    auto const positive = i == 0U ? o.positive_ : std::nullopt;
    auto const negative = i + 1U == paths.size() ? o.negative_ : std::nullopt;
    if (positive || negative) {
      auto const length = geometry_length(x);
      auto const& dnp = points[i].path_->dnp_meters_;
      auto const front = offset_meters(positive, length, dnp);
      auto const back = offset_meters(negative, length, dnp);
      if (front + back >= length) {
        return std::nullopt;
      }
      trim(x, front, length - back);
      if (x.dist_ <= 0.0) {
        return std::nullopt;
      }
    }
    for (auto const& s : x.segments_) {
      p.cost_ = add_cost(p.cost_, s.cost_);
      p.duration_ = clamp_add_duration(p.duration_, s.duration_);
      p.elevation_ += s.elevation_;
    }
    p.uses_elevator_ |= x.uses_elevator_;
    p.dist_ += x.dist_;
    p.segments_.insert(end(p.segments_),
                       std::make_move_iterator(begin(x.segments_)),
                       std::make_move_iterator(end(x.segments_)));
  }
  return p;
}

decoded_line failed(decode_status const status, std::size_t const lrp_idx) {
  return {.quality_ = {.status_ = status, .lrp_idx_ = lrp_idx, .score_ = 0.0}};
}

decoded_line decode_line(decoder const& d,
                         std::vector<lrp> const& points,
                         offsets const& o) {
  auto candidates = std::vector<std::vector<candidate>>{};
  for (auto const [i, point] : utl::enumerate(points)) {
    candidates.push_back(with_profile(d.profile_, [&]<Profile P>(P&&) {
      return find_candidates<P>(d.w_, d.l_,
                                std::get<typename P::parameters>(d.params_),
                                point, d.config_);
    }));
    if (candidates.back().empty()) {
      return failed(decode_status::kNoCandidates, i);
    }
  }

  auto routes = std::vector<std::vector<route_candidate>>{};
  for (auto i = 0U; i + 1U != points.size(); ++i) {
    routes.push_back(find_routes(d, points[i], points[i + 1U], candidates[i],
                                 candidates[i + 1U]));
    if (routes.back().empty()) {
      return failed(decode_status::kNoRoute, i);
    }
  }

  auto c = select_chain(candidates, routes);
  if (c.broken_pair_.has_value()) {
    return failed(decode_status::kNoRoute, *c.broken_pair_);
  }

  auto quality = decode_quality{};
  for (auto const [i, candidate_idx] : utl::enumerate(c.candidates_)) {
    quality.lrp_scores_.push_back(candidates[i][candidate_idx].score_);
  }
  for (auto const [i, p] : utl::enumerate(c.paths_)) {
    quality.dnp_scores_.push_back(
        dnp_score(p.dist_, points[i].path_->dnp_meters_, d.config_));

    // Connectors from the LRPs into the graph run along the candidate ways.
    auto const set_way = [](path::segment& s, way_idx_t const way) {
      if (s.way_ == way_idx_t::invalid()) {
        s.way_ = way;
      }
    };
    set_way(p.segments_.front(), candidates[i][c.candidates_[i]].way_);
    set_way(p.segments_.back(), candidates[i + 1U][c.candidates_[i + 1U]].way_);
  }
  auto const sum = [](std::vector<double> const& x) {
    return std::accumulate(begin(x), end(x), 0.0);
  };
  quality.score_ = (sum(quality.lrp_scores_) + sum(quality.dnp_scores_)) /
                   static_cast<double>(quality.lrp_scores_.size() +
                                       quality.dnp_scores_.size());

  auto p = concatenate(c.paths_, points, o);
  if (!p.has_value()) {
    return failed(decode_status::kOffsetsTooLong, 0U);
  }
  return {.path_ = std::move(*p), .quality_ = std::move(quality)};
}

geo::latlng path_start(path const& p) {
  auto const s = std::ranges::find_if(
      p.segments_, [](path::segment const& x) { return !x.polyline_.empty(); });
  utl::verify(s != end(p.segments_), "OpenLR: decoded path is empty");
  return s->polyline_.front();
}

decoded_location decoder::decode(location_reference const& ref) const {
  return std::visit(
      [&](auto const& x) -> decoded_location { return decode(x); }, ref);
}

decoded_line decoder::decode(line_reference const& ref) const {
  return decode_line(*this, get_lrps(ref), ref.offsets_);
}

decoded_point decoder::decode(geo_coordinate_reference const& ref) const {
  return {.pos_ = ref.pos_};
}

decoded_point decoder::decode(point_along_line_reference const& ref) const {
  auto line =
      decode(line_reference{.points_ = {ref.point_},
                            .last_ = ref.last_,
                            .offsets_ = {.positive_ = ref.positive_offset_}});
  if (!line.quality_.ok()) {
    return {.quality_ = std::move(line.quality_)};
  }
  return {.pos_ = path_start(line.path_),
          .side_of_road_ = ref.side_of_road_,
          .orientation_ = ref.orientation_,
          .quality_ = std::move(line.quality_)};
}

decoded_point decoder::decode(
    poi_with_access_point_reference const& ref) const {
  auto access = decode(ref.access_);
  return {.pos_ = ref.poi_,
          .access_pos_ =
              access.quality_.ok() ? std::optional{access.pos_} : std::nullopt,
          .side_of_road_ = ref.access_.side_of_road_,
          .orientation_ = ref.access_.orientation_,
          .quality_ = std::move(access.quality_)};
}

}  // namespace osr::openlr

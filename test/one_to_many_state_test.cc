#include "gtest/gtest.h"

#include <chrono>
#include <filesystem>
#include <memory>
#include <random>
#include <string>

#include "osr/extract/extract.h"
#include "osr/lookup.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profiles/bike.h"
#include "osr/routing/profiles/bike_sharing.h"
#include "osr/routing/profiles/car_sharing.h"
#include "osr/routing/profiles/foot.h"
#include "osr/routing/route.h"
#include "osr/routing/sharing_data.h"
#include "osr/ways.h"

namespace fs = std::filesystem;
using namespace osr;

namespace {

constexpr auto const kMaxMatchDistance = 100.0;
constexpr auto const kMax = std::chrono::seconds{900};
constexpr auto const kNumDestinations = 200U;

struct graph {
  graph() {
    dir_ = fs::temp_directory_path() / "osr_one_to_many_state_test";
    auto ec = std::error_code{};
    fs::remove_all(dir_, ec);
    fs::create_directories(dir_, ec);
    extract(false, "test/miraustr.osm.pbf", dir_, {});
    w_ = std::make_unique<ways>(dir_, cista::mmap::protection::READ);
    l_ = std::make_unique<lookup>(*w_, dir_, cista::mmap::protection::READ);
  }

  fs::path dir_;
  std::unique_ptr<ways> w_;
  std::unique_ptr<lookup> l_;
};

cost_t segment_cost_sum(path const& p) {
  auto sum = cost_t{0U};
  for (auto const& s : p.segments_) {
    sum += s.cost_;
  }
  return sum;
}

// The segments have to form one chain from start to destination. A direct
// path (`try_direct`, from ~ to) is a single segment and trivially one chain.
void expect_contiguous(path const& p) {
  ASSERT_FALSE(p.segments_.empty());
  for (auto i = 1U; i < p.segments_.size(); ++i) {
    if (p.segments_[i - 1U].to_ != node_idx_t::invalid() &&
        p.segments_[i].from_ != node_idx_t::invalid()) {
      EXPECT_EQ(p.segments_[i - 1U].to_, p.segments_[i].from_) << i;
    }
    EXPECT_FALSE(p.segments_[i].polyline_.empty()) << i;
  }
}

// Compare route totals and segment structure.
bool same_path(path const& a, path const& b) {
  if (a.cost_ != b.cost_ || a.duration_ != b.duration_ || a.dist_ != b.dist_ ||
      a.segments_.size() != b.segments_.size()) {
    return false;
  }
  for (auto i = 0U; i != a.segments_.size(); ++i) {
    if (a.segments_[i].from_ != b.segments_[i].from_ ||
        a.segments_[i].to_ != b.segments_[i].to_ ||
        a.segments_[i].way_ != b.segments_[i].way_ ||
        a.segments_[i].cost_ != b.segments_[i].cost_ ||
        a.segments_[i].polyline_.size() != b.segments_[i].polyline_.size()) {
      return false;
    }
  }
  return true;
}

// Immediate and deferred reconstruction must agree in both directions.
template <typename P>
void check(graph const& g,
           search_profile const profile,
           direction const dir,
           unsigned const seed) {
  auto const& w = *g.w_;
  auto const& l = *g.l_;
  auto const params = profile_parameters{typename P::parameters{}};

  auto prng = std::mt19937{seed};
  auto distr = std::uniform_int_distribution<std::uint32_t>{0, w.n_nodes() - 1};
  auto const from = location{w.get_node_pos(node_idx_t{distr(prng)})};
  auto to = std::vector<location>{};
  for (auto i = 0U; i != kNumDestinations; ++i) {
    to.push_back(location{w.get_node_pos(node_idx_t{distr(prng)})});
  }

  // Include a direct path in the deferred reconstruction checks.
  to.push_back(from);

  auto const& pp = std::get<typename P::parameters>(params);
  auto from_m = match_result{};
  l.match<P>(pp, from, false, dir, kMaxMatchDistance, nullptr, from_m,
             std::nullopt);
  auto to_m = match_result{};
  for (auto const& x : to) {
    l.match<P>(pp, x, true, dir, kMaxMatchDistance, nullptr, to_m,
               std::nullopt);
  }
  auto const from_match = from_m[match_idx_t{0U}];
  ASSERT_FALSE(from_match.empty());

  auto const expected =
      route_one_to_many(params, w, l, profile, from, to, from_match, to_m, kMax,
                        dir, nullptr, nullptr, nullptr,
                        [](path const&) { return true; })
          ->results();
  auto const state = route_one_to_many(params, w, l, profile, from, to,
                                       from_match, to_m, kMax, dir);

  ASSERT_EQ(expected.size(), state->results().size());
  auto n_found = 0U;
  for (auto k = 0U; k != to.size(); ++k) {
    ASSERT_EQ(expected[k].has_value(), state->results()[k].has_value()) << k;
    auto const reconstructed = state->reconstruct(w, l, k, nullptr);
    ASSERT_EQ(expected[k].has_value(), reconstructed.has_value()) << k;
    if (!expected[k].has_value()) {
      continue;
    }
    ++n_found;
    EXPECT_EQ(expected[k]->cost_, state->results()[k]->cost_) << k;
    EXPECT_EQ(expected[k]->cost_, reconstructed->cost_) << k;
    EXPECT_EQ(expected[k]->duration_, reconstructed->duration_) << k;
    EXPECT_TRUE(same_path(*expected[k], *reconstructed)) << k;
    // Catch a wrong start candidate, e.g. the far side of a loop way.
    EXPECT_LE(segment_cost_sum(*reconstructed), reconstructed->cost_) << k;
    expect_contiguous(*reconstructed);
    EXPECT_LE(segment_cost_sum(*reconstructed), segment_cost_sum(*expected[k]))
        << k;
    // Reconstructing twice is fine (the state is not consumed).
    EXPECT_TRUE(
        same_path(*reconstructed, *state->reconstruct(w, l, k, nullptr)))
        << k;
  }
  EXPECT_GT(n_found, 10U);
}

// Rentals: kNumVehicles free-floating vehicles at random nodes on ways the
// vehicle can use, returnable everywhere. Cars are boarded at street nodes
// (GTFS-Flex zones), bikes at stations: additional nodes tied to their street
// node by zero-length edges.
constexpr auto const kRentalMax = std::chrono::seconds{1800};
constexpr auto const kNumVehicles = 30U;
constexpr auto const kNumSearches = 4U;

// A random node on a way usable with `m` (any node for kFoot).
node_idx_t random_node(ways const& w, std::mt19937& prng, mode const m) {
  while (true) {
    auto const n = node_idx_t{static_cast<std::uint32_t>(prng() % w.n_nodes())};
    for (auto const way : w.r_->node_ways_[n]) {
      auto const p = w.r_->way_properties_[way];
      if (m == mode::kFoot ||
          (m == mode::kCar ? p.is_car_accessible() : p.is_bike_accessible())) {
        return n;
      }
    }
  }
}

struct vehicles {
  vehicles(ways const& w, std::mt19937& prng, mode const m) {
    auto const stations = m == mode::kBike;
    auto const size = static_cast<bitvec<node_idx_t>::size_type>(
        w.n_nodes() + (stations ? kNumVehicles : 0U));
    start_allowed_.resize(size);
    end_allowed_.resize(size);
    through_allowed_.resize(size);
    start_allowed_.zero_out();
    end_allowed_.one_out();
    through_allowed_.one_out();
    for (auto i = 0U; i != kNumVehicles; ++i) {
      auto const n = random_node(w, prng, m);
      if (stations) {
        auto const a = node_idx_t{w.n_nodes() + i};
        start_allowed_.set(a, true);
        additional_node_coordinates_.push_back(w.get_node_pos(n).as_latlng());
        additional_edges_[n].push_back({.to_ = a, .distance_ = 0U});
        additional_edges_[a].push_back({.to_ = n, .distance_ = 0U});
      } else {
        start_allowed_.set(n, true);
      }
    }
  }

  sharing_data view(ways const& w) const {
    return {.start_allowed_ = &start_allowed_,
            .end_allowed_ = &end_allowed_,
            .through_allowed_ = &through_allowed_,
            .additional_node_offset_ = w.n_nodes(),
            .additional_node_coordinates_ = additional_node_coordinates_,
            .additional_edges_ = additional_edges_};
  }

  bitvec<node_idx_t> start_allowed_{};
  bitvec<node_idx_t> end_allowed_{};
  bitvec<node_idx_t> through_allowed_{};
  std::vector<geo::latlng> additional_node_coordinates_{};
  hash_map<node_idx_t, std::vector<additional_edge>> additional_edges_{};
};

// The ride as the path shows it: duration from the start of the path (travel
// order) to the start of the first and to the end of the last segment with `m`.
std::optional<rental_duration_info> ride_from_segments(path const& p,
                                                       mode const m) {
  auto ride = std::optional<rental_duration_info>{};
  auto at = duration_t{0U};
  for (auto const& s : p.segments_) {
    if (s.mode_ == m) {
      if (!ride.has_value()) {
        ride = rental_duration_info{.ride_start_ = at, .ride_end_ = at};
      }
      ride->ride_end_ = at + s.duration_;
    }
    at += s.duration_;
  }
  return ride;
}

struct rides_seen {
  unsigned rides_{0U}, walks_{0U}, returned_at_destination_{0U};
};

// From a random position to random destinations: rental_durations() has to
// report exactly the ride of the reconstructed path, nothing for walks and
// unreached destinations.
void check_rides(graph const& g,
                 search_profile const profile,
                 profile_parameters const& params,
                 mode const m,
                 bool const return_at_destination,
                 direction const dir,
                 unsigned const seed,
                 rides_seen& seen) {
  auto const& w = *g.w_;
  auto const& l = *g.l_;
  auto prng = std::mt19937{seed};
  auto const veh = vehicles{w, prng, m};
  auto const sharing = veh.view(w);

  // Backward, the search start is the travel destination, where the vehicle
  // may be returned: it is on a way the vehicle can use.
  auto const from = location{w.get_node_pos(random_node(w, prng, m))};
  auto to = std::vector<location>{};
  for (auto i = 0U; i != kNumDestinations; ++i) {
    to.push_back(location{w.get_node_pos(random_node(w, prng, mode::kFoot))});
  }
  auto from_m = match_result{};
  l.match(params, from, false, dir, kMaxMatchDistance, nullptr, profile, {},
          from_m);
  auto to_m = match_result{};
  for (auto const& x : to) {
    l.match(params, x, true, dir, kMaxMatchDistance, nullptr, profile, {},
            to_m);
  }
  auto const from_match = from_m[match_idx_t{0U}];
  ASSERT_FALSE(from_match.empty());

  auto const state =
      route_one_to_many(params, w, l, profile, from, to, from_match, to_m,
                        kRentalMax, dir, nullptr, &sharing);
  EXPECT_FALSE(state->rental_durations(to.size()).has_value());
  for (auto k = 0U; k != to.size(); ++k) {
    auto const rc = state->rental_durations(k);
    auto const p = state->reconstruct(w, l, k, &sharing);
    auto const ride = p.has_value() ? ride_from_segments(*p, m) : std::nullopt;
    ASSERT_EQ(ride.has_value(), rc.has_value()) << k;
    if (!ride.has_value()) {
      seen.walks_ += p.has_value() ? 1U : 0U;
      continue;
    }
    ++seen.rides_;
    EXPECT_EQ(ride->ride_start_, rc->ride_start_) << k;
    EXPECT_EQ(ride->ride_end_, rc->ride_end_) << k;
    // Returned at the destination coordinate (only where allowed): the last
    // segment is ridden, the ride lasts until the end of the path.
    if (p->segments_.back().mode_ == m) {
      EXPECT_TRUE(return_at_destination) << k;
      EXPECT_EQ(p->duration_, rc->ride_end_) << k;
      ++seen.returned_at_destination_;
    }
  }
}

// Both directions, several searches each: rides, walks and - exactly if
// allowed - returns at the destination all have to occur.
void check_rentals(graph const& g,
                   search_profile const profile,
                   profile_parameters const& params,
                   mode const m,
                   bool const return_at_destination,
                   unsigned const seed) {
  for (auto const dir : {direction::kForward, direction::kBackward}) {
    SCOPED_TRACE(std::string{to_str(dir)} +
                 (return_at_destination ? ", return at destination" : ""));
    auto seen = rides_seen{};
    for (auto i = 0U; i != kNumSearches; ++i) {
      check_rides(g, profile, params, m, return_at_destination, dir, seed + i,
                  seen);
    }
    EXPECT_GT(seen.rides_, 5U);
    EXPECT_GT(seen.walks_, 5U);
    EXPECT_EQ(return_at_destination, seen.returned_at_destination_ != 0U);
  }
}

constexpr auto const kReturnAnywhere = [](geo::latlng const&) { return true; };

}  // namespace

TEST(one_to_many_state, foot_forward) {
  auto const g = graph{};
  check<foot<false, elevator_tracking>>(g, search_profile::kFoot,
                                        direction::kForward, 1U);
}

TEST(one_to_many_state, foot_backward) {
  auto const g = graph{};
  check<foot<false, elevator_tracking>>(g, search_profile::kFoot,
                                        direction::kBackward, 2U);
}

TEST(one_to_many_state, bike_forward) {
  auto const g = graph{};
  check<bike<bike_costing::kSafe, kElevationNoCost>>(g, search_profile::kBike,
                                                     direction::kForward, 3U);
}

TEST(one_to_many_state, bike_backward) {
  auto const g = graph{};
  check<bike<bike_costing::kSafe, kElevationNoCost>>(g, search_profile::kBike,
                                                     direction::kBackward, 4U);
}

TEST(one_to_many_state, empty_from_match) {
  auto const g = graph{};
  auto const params =
      profile_parameters{foot<false, elevator_tracking>::parameters{}};
  auto const to =
      std::vector<location>{location{g.w_->get_node_pos(node_idx_t{0U})}};
  auto to_m = match_result{};
  g.l_->match<foot<false, elevator_tracking>>(
      std::get<foot<false, elevator_tracking>::parameters>(params), to[0], true,
      direction::kForward, kMaxMatchDistance, nullptr, to_m, std::nullopt);
  auto const state =
      route_one_to_many(params, *g.w_, *g.l_, search_profile::kFoot, to[0], to,
                        match_view_t{}, to_m, kMax, direction::kForward);
  ASSERT_EQ(1U, state->results().size());
  EXPECT_FALSE(state->results()[0].has_value());
  EXPECT_FALSE(state->reconstruct(*g.w_, *g.l_, 0U, nullptr).has_value());
  EXPECT_FALSE(state->reconstruct(*g.w_, *g.l_, 5U, nullptr).has_value());
}

TEST(one_to_many_state, car_sharing_rental_durations) {
  auto const g = graph{};
  auto params = car_sharing<track_node_tracking>::parameters{};
  check_rentals(g, search_profile::kCarSharing, params, mode::kCar, false, 1U);
  params.vehicle_return_allowed_ = kReturnAnywhere;
  check_rentals(g, search_profile::kCarSharing, params, mode::kCar, true, 1U);
}

TEST(one_to_many_state, bike_sharing_rental_durations) {
  auto const g = graph{};
  auto params = bike_sharing::parameters{};
  check_rentals(g, search_profile::kBikeSharing, params, mode::kBike, false,
                2U);
  params.vehicle_return_allowed_ = kReturnAnywhere;
  check_rentals(g, search_profile::kBikeSharing, params, mode::kBike, true, 2U);
}

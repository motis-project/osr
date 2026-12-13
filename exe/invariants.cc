#include <chrono>
#include <cmath>
#include <atomic>
#include <filesystem>
#include <iostream>
#include <mutex>
#include <numbers>
#include <optional>
#include <random>
#include <string_view>
#include <thread>
#include <vector>

#include "fmt/core.h"
#include "fmt/std.h"

#include "conf/options_parser.h"

#include "osr/location.h"
#include "osr/lookup.h"
#include "osr/routing/parameters.h"
#include "osr/routing/profile.h"
#include "osr/routing/route.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace fs = std::filesystem;
using namespace osr;

// Checks on random queries that a trip a -> b gets the same result (found,
// cost, duration) from every search that can compute it:
// - one-to-many(a, b) == one-to-one(a, b) (Dijkstra and bidirectional)
// - fwd(a, b) == bwd(b, a) (one-to-many and one-to-one)
// The truck profile (the only one that uses it) is checked with a start time
// as well: every search gets it, a search from the other end the time at
// which the trip arrives there.
// Exit code 1 if a pair differs.

class settings : public conf::configuration {
public:
  explicit settings() : configuration("Options") {
    param(data_dir_, "data,d", "Data directory");
    param(n_queries_, ",n", "Number of queries per profile and limit");
    param(n_destinations_, "destinations,k", "Destinations per query");
    param(max_match_distance_, "matching,m", "Matching distance (meters)");
    param(seed_, "seed,s", "Random seed");
    param(threads_, "threads,t", "Number of routing threads");
  }

  fs::path data_dir_{"osr"};
  unsigned n_queries_{100U};
  unsigned n_destinations_{16U};
  double max_match_distance_{250.0};
  unsigned seed_{1U};
  unsigned threads_{std::thread::hardware_concurrency()};
};

struct cell {
  search_profile profile_;
  std::chrono::seconds max_;
  double speed_;  // m/s, destinations are within max * speed (beeline)
  std::optional<routing_time_t> start_time_{};
};

struct query {
  location from_;
  std::vector<location> to_;
};

// Position `distance` meters from `pos` in direction `bearing` (radians).
geo::latlng offset(geo::latlng const& pos,
                   double const distance,
                   double const bearing) {
  constexpr auto const kMetersPerDegree = 111'320.0;
  return {pos.lat_ + distance * std::cos(bearing) / kMetersPerDegree,
          pos.lng_ + distance * std::sin(bearing) /
                         (kMetersPerDegree *
                          std::cos(pos.lat_ * std::numbers::pi / 180.0))};
}

// Origin: up to 50 m from a random node. Destinations: random points within
// the radius - close to several ways, far from all of them, off the network.
std::vector<query> generate_queries(ways const& w,
                                    settings const& opt,
                                    double const radius) {
  auto rng = std::mt19937_64{opt.seed_};
  auto node =
      std::uniform_int_distribution<node_idx_t::value_t>{0U, w.n_nodes() - 1U};
  auto unit = std::uniform_real_distribution<double>{0.0, 1.0};
  // Uniform distance: more points close by than with a uniform distribution
  // over the area, where most would be too far for the duration limit.
  auto const random_offset = [&](geo::latlng const& pos, double const max) {
    return offset(pos, max * unit(rng), unit(rng) * 2.0 * std::numbers::pi);
  };

  auto queries = std::vector<query>(opt.n_queries_);
  for (auto& q : queries) {
    auto const center = w.get_node_pos(node_idx_t{node(rng)}).as_latlng();
    q.from_ = {random_offset(center, 50.0), kNoLevel};
    q.to_.resize(opt.n_destinations_);
    for (auto& to : q.to_) {
      to = {random_offset(center, radius), kNoLevel};
    }
  }
  return queries;
}

struct result {
  friend bool operator==(result const&, result const&) = default;

  bool found_{false};
  cost_t cost_{0U};
  duration_t duration_{0U};
};

result to_result(std::optional<path> const& p) {
  return p.has_value() ? result{true, p->cost_, p->duration_} : result{};
}

int main(int argc, char const* argv[]) {
  auto opt = settings{};
  auto parser = conf::options_parser({&opt});
  parser.read_command_line_args(argc, argv);

  if (parser.help()) {
    parser.print_help(std::cout);
    return 0;
  } else if (parser.version()) {
    return 0;
  }

  parser.read_configuration_file();
  parser.print_unrecognized(std::cout);
  parser.print_used(std::cout);

  if (!fs::is_directory(opt.data_dir_)) {
    fmt::println("directory not found: {}", opt.data_dir_);
    return 1;
  }

  auto const w = ways{opt.data_dir_, cista::mmap::protection::READ};
  auto const l = lookup{w, opt.data_dir_, cista::mmap::protection::READ};

  // Sharing profiles need sharing data, the elevation profiles elevations.
  constexpr auto const kFootSpeed = 1.2;
  constexpr auto const kWheelchairSpeed = 0.8;
  constexpr auto const kBikeSpeed = 4.2;
  constexpr auto const kCarSpeed = 28.0;
  // Sunday 2026-12-13 10:00 UTC: Sunday truck restrictions apply.
  constexpr auto const kStartTime =
      routing_time_t{std::chrono::seconds{1'797'156'000}};
  auto const cells = std::vector<cell>{
      {search_profile::kFoot, std::chrono::seconds{300}, kFootSpeed},
      {search_profile::kFoot, std::chrono::seconds{900}, kFootSpeed},
      {search_profile::kWheelchair, std::chrono::seconds{300},
       kWheelchairSpeed},
      {search_profile::kBike, std::chrono::seconds{300}, kBikeSpeed},
      {search_profile::kBike, std::chrono::seconds{900}, kBikeSpeed},
      {search_profile::kBikeFast, std::chrono::seconds{900}, kBikeSpeed},
      {search_profile::kCar, std::chrono::seconds{300}, kCarSpeed},
      {search_profile::kCar, std::chrono::seconds{900}, kCarSpeed},
      {search_profile::kBus, std::chrono::seconds{900}, kCarSpeed},
      {search_profile::kHgv, std::chrono::seconds{300}, kCarSpeed},
      {search_profile::kHgv, std::chrono::seconds{900}, kCarSpeed},
      {search_profile::kHgv, std::chrono::seconds{300}, kCarSpeed, kStartTime},
      {search_profile::kHgv, std::chrono::seconds{900}, kCarSpeed, kStartTime},
      {search_profile::kCarParking, std::chrono::seconds{900}, kCarSpeed},
      {search_profile::kCarDropOff, std::chrono::seconds{900}, kCarSpeed}};

  auto n_different_total = std::uint64_t{0U};
  for (auto const& c : cells) {
    auto const params = get_parameters(c.profile_);
    auto const queries = generate_queries(
        w, opt, static_cast<double>(c.max_.count()) * c.speed_);
    auto const name =
        fmt::format("{} max={}{}", to_str(c.profile_), c.max_.count(),
                    c.start_time_.has_value() ? " with a start time" : "");
    auto const one_to_many =
        [&](location const& from, std::vector<location> const& to,
            direction const dir, std::optional<routing_time_t> const t) {
          return route(
              params, w, l, c.profile_, from, to, c.max_, dir,
              opt.max_match_distance_, nullptr, nullptr, nullptr,
              [](path const&) { return false; }, t);
        };
    auto const one_to_one = [&](location const& from, location const& to,
                                direction const dir,
                                routing_algorithm const algo,
                                std::optional<routing_time_t> const t) {
      return route(params, w, l, c.profile_, from, to, c.max_, dir,
                   opt.max_match_distance_, nullptr, nullptr, nullptr, algo, t);
    };

    auto next = std::atomic_size_t{0U};
    auto n_pairs = std::atomic_uint64_t{0U};
    auto n_found = std::atomic_uint64_t{0U};
    auto n_different = std::atomic_uint64_t{0U};
    auto mutex = std::mutex{};
    auto threads = std::vector<std::thread>(std::max(1U, opt.threads_));
    for (auto& t : threads) {
      t = std::thread{[&]() {
        while (true) {
          auto const i = next.fetch_add(1U);
          if (i >= queries.size()) {
            break;
          }
          auto const& q = queries[i];
          auto const forward =
              one_to_many(q.from_, q.to_, direction::kForward, c.start_time_);
          for (auto j = std::size_t{0U}; j != q.to_.size(); ++j) {
            auto const expected = to_result(forward[j]);
            auto const& to = q.to_[j];
            auto const expect = [&](std::string_view const search,
                                    std::optional<path> const& p) {
              auto const actual = to_result(p);
              if (actual == expected) {
                return;
              }
              ++n_different;
              auto const lock = std::scoped_lock{mutex};
              fmt::println(
                  "DIFFERENT {} from={},{} to={},{}: forward one-to-many "
                  "found={} cost={} duration={}, {} found={} cost={} "
                  "duration={}",
                  name, q.from_.pos_.lat_, q.from_.pos_.lng_, to.pos_.lat_,
                  to.pos_.lng_, expected.found_, expected.cost_,
                  expected.duration_.count(), search, actual.found_,
                  actual.cost_, actual.duration_.count());
            };

            // one-to-many(a, b) == one-to-one(a, b)
            expect("forward one-to-one Dijkstra",
                   one_to_one(q.from_, to, direction::kForward,
                              routing_algorithm::kDijkstra, c.start_time_));
            expect("forward one-to-one bidirectional",
                   one_to_one(q.from_, to, direction::kForward,
                              routing_algorithm::kAStarBi, c.start_time_));

            // fwd(a, b) == bwd(b, a)
            auto const arrival_time =
                c.start_time_.transform([&](routing_time_t const start) {
                  return start + (expected.found_
                                      ? std::chrono::seconds{expected.duration_}
                                      : c.max_);
                });
            expect(
                "backward one-to-many",
                one_to_many(to, {q.from_}, direction::kBackward, arrival_time)
                    .front());
            expect("backward one-to-one Dijkstra",
                   one_to_one(to, q.from_, direction::kBackward,
                              routing_algorithm::kDijkstra, arrival_time));
            expect("backward one-to-one bidirectional",
                   one_to_one(to, q.from_, direction::kBackward,
                              routing_algorithm::kAStarBi, arrival_time));

            ++n_pairs;
            n_found += expected.found_ ? 1U : 0U;
          }
        }
      }};
    }
    for (auto& t : threads) {
      t.join();
    }

    fmt::println("{}: {} pairs, {} with a route, {} different results", name,
                 n_pairs.load(), n_found.load(), n_different.load());
    n_different_total += n_different.load();
  }

  fmt::println("{} different results", n_different_total);
  return n_different_total == 0U ? 0 : 1;
}

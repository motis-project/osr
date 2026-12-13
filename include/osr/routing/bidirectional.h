#pragma once

#include <limits>
#include <optional>

#include "utl/verify.h"

#include "geo/constants.h"
#include "geo/latlng.h"

#include "osr/elevation_storage.h"
#include "osr/location.h"
#include "osr/routing/additional_edge.h"
#include "osr/routing/dial.h"
#include "osr/routing/entry_storage_arena.h"
#include "osr/routing/profile.h"
#include "osr/routing/search_params.h"
#include "osr/routing/sharing_data.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

struct sharing_data;

template <Profile P>
struct bidirectional {
  using profile_t = P;
  using key = typename P::key;
  using label = typename P::label;
  using node = typename P::node;
  using entry = typename P::entry;
  using hash = typename P::hash;
  using cost_map = typename ankerl::unordered_dense::map<key, entry, hash>;
  using params_t = search_params<typename P::parameters>;

  constexpr static auto const kDebug = false;
  constexpr static auto const kDistanceLatDegrees =
      geo::kEarthRadiusMeters * geo::kPI / 180;
  constexpr static auto const kLongestNodeDistance = cost_t{1800};

  // Edge costs and lengths are rounded, so an edge can be slightly cheaper than
  // the heuristic assumes. The stopping criterion allows for that.
  constexpr static auto const kStopSlack = cost_t{10};

  struct get_bucket {
    cost_t operator()(label const& l) { return l.cost(); }
  };

  void clear_mp() {
    meet_point_1_ = meet_point_1_.invalid();
    meet_point_2_ = meet_point_2_.invalid();
    best_cost_ = kInfeasible;
    best_transition_ = {};
  }

  // The heuristic may overestimate the connector to a match by up to
  // start_slack / end_slack: the diameter is reduced by both, and keys may
  // exceed the cost cap by half of them.
  void reset(params_t const& p,
             cost_t const start_slack = 0U,
             cost_t const end_slack = 0U) {
    params_ = p;
    auto const max = params_.max_;
    auto const slack_1 = static_cast<cost_t>((end_slack + 1U) / 2U);
    auto const slack_2 = static_cast<cost_t>((start_slack + 1U) / 2U);
    pq1_.clear();
    pq2_.clear();
    pq1_.n_buckets(max + slack_1 + 1U);
    pq2_.n_buckets(max + slack_2 + 1U);
    cost1_.clear();
    cost2_.clear();
    arena_.reset();
    clear_mp();
    start_pos_ = params_.start_loc_.pos_;
    end_pos_ = params_.end_loc_.pos_;
    distance_lon_degrees_ = geo::approx_distance_lng_degrees(
        std::abs(start_pos_.lat()) > std::abs(end_pos_.lat()) ? start_pos_
                                                              : end_pos_);
    auto const diameter =
        std::max(0.0, P::lower_bound_heuristic(
                          params_.profile_, distapprox(start_pos_, end_pos_)) -
                          start_slack - end_slack);
    search_bounds_valid_ =
        diameter < max &&
        max + std::max(slack_1, slack_2) +
                std::max(diameter, kLongestNodeDistance * 2.0) <
            std::numeric_limits<cost_t>::max();
    draining_ = false;
    drain_key_1_ = kInfeasible;
    drain_key_2_ = kInfeasible;
    has_hit_budget_1_ = false;
    has_hit_budget_2_ = false;
    has_no_route_ = false;
    stop_below_ = 0U;
    external_cost1_ = nullptr;
  }

  void add(label l,
           direction const dir,
           cost_map& cost_map,
           dial<label, get_bucket>& d,
           duration_t const duration) {
    auto const& w = params_.w();
    auto const heur =
        heuristic(params_.profile_, w, l.n_, dir, params_.sharing());
    if (!(l.cost() + heur < d.n_buckets() - 1U)) {
      (dir == direction::kForward ? has_hit_budget_1_ : has_hit_budget_2_) =
          true;
      return;
    }
    if (cost_map[l.get_node().get_key()].update(
            l, l.get_node(), {.cost_ = l.cost(), .duration_ = duration},
            node::invalid(), *w.r_, arena_)) {
      l.cost_ = static_cast<cost_t>(l.cost() + heur);
      d.push(std::move(l));
    }
  }

  void add_start(label const l) { add_start(l, duration_from_cost(l.cost())); }

  void add_start(label const l, duration_t const duration) {
    if (kDebug) {
      l.get_node().print(std::cout, params_.w());
      std::cout << "starting" << l.get_node().n_ << std::endl;
    }
    add(l, direction::kForward, cost1_, pq1_, duration);
  }

  void add_end(label const l) { add_end(l, duration_from_cost(l.cost())); }

  void add_end(label const l, duration_t const duration) {
    if (kDebug) {
      l.get_node().print(std::cout, params_.w());
      std::cout << "ending" << l.get_node().n_ << std::endl;
    }
    add(l, direction::kBackward, cost2_, pq2_, duration);
  }

  // The labels of the search from the start: its own, or those of another
  // search (external_cost1_).
  cost_map const& costs1() const {
    return external_cost1_ != nullptr ? *external_cost1_ : cost1_;
  }

  template <direction SearchDir>
  cost_t get_cost(node const n) const {
    if (SearchDir == direction::kForward) {
      auto const it = costs1().find(n.get_key());
      return it != end(costs1()) ? it->second.cost(n) : kInfeasible;
    } else {
      auto const it = cost2_.find(n.get_key());
      return it != end(cost2_) ? it->second.cost(n) : kInfeasible;
    }
  }

  double distapprox(geo::latlng const& p1, geo::latlng const& p2) const {
    auto const y = std::abs(p1.lat() - p2.lat()) * kDistanceLatDegrees;
    auto const xdiff = std::abs(p1.lng() - p2.lng());
    auto const x =
        (xdiff > 180.0 ? (360 - xdiff) : xdiff) * distance_lon_degrees_;
    return std::max(std::max(y, x), (y + x) / 1.42);
  }

  double heuristic(P::parameters const& params,
                   ways const& w,
                   node_idx_t idx,
                   direction const dir,
                   sharing_data const* sharing) const {
    if (external_cost1_ != nullptr) {
      return 0.0;  // the search from the end runs in the order of its cost
    }
    auto const get_node_pos = [&](node_idx_t const n) -> geo::latlng {
      if (n == node_idx_t::invalid()) {
        return {};
      } else if (w.is_additional_node(n)) {
        return sharing->get_additional_node_coordinates(n);
      } else {
        return w.get_node_pos(n).as_latlng();
      }
    };
    auto const p = get_node_pos(idx);
    auto const dist = distapprox(p, end_pos_);
    auto const other_dist = distapprox(p, start_pos_);
    return 0.5 *
           (P::lower_bound_heuristic(params, dist) -
            P::lower_bound_heuristic(params, other_dist)) *
           (dir == direction::kForward ? 1 : -1);
  }

  duration_t get_duration_to_mp(node const n1, node const n2) const {
    auto const f = costs1().find(n1.get_key());
    auto const b = cost2_.find(n2.get_key());
    if (f == end(costs1()) || b == end(cost2_)) {
      return kMaxDuration;
    }
    return clamp_add_duration(f->second.duration(n1), b->second.duration(n2));
  }

  duration_t best_duration() const {
    return best_cost_ == kInfeasible
               ? kMaxDuration
               : clamp_add_duration(
                     get_duration_to_mp(meet_point_1_, meet_point_2_),
                     best_transition_.duration_);
  }

  static cost_t next_key(dial<label, get_bucket> const& pq) {
    return static_cast<cost_t>(pq.get_next_bucket());
  }

  static bool bucket_drained(dial<label, get_bucket> const& pq,
                             cost_t const key) {
    return pq.empty() || next_key(pq) > key;
  }

  template <direction SearchDir, bool WithBlocked, direction PathDir>
  bool run_single(dial<label, get_bucket>& pq, cost_map& costs) {
    auto const& params = params_.profile_;
    auto const& w = params_.w();
    auto const& r = params_.r();
    auto const max = params_.max_;
    auto const* blocked = params_.blocked_;
    auto const* sharing = params_.sharing();
    auto const* elevations = params_.elevations_;

    auto const is_fwd = PathDir == direction::kForward;

    auto const l = pq.pop();
    auto const curr = l.get_node();
    auto const curr_cost = get_cost<PathDir>(curr);
    auto const curr_duration = costs.at(curr.get_key()).duration(curr);
    if (static_cast<std::int64_t>(curr_cost) <
        static_cast<std::int64_t>(l.cost()) -
            static_cast<std::int64_t>(
                heuristic(params, w, l.n_, PathDir, sharing))) {
      return true;
    }

    // A search that ran out of labels without dropping one for the budget
    // holds every state a route can pass: the other one skips the rest.
    auto const& other_costs = is_fwd ? cost2_ : costs1();
    auto const is_other_complete = is_fwd ? pq2_.empty() && !has_hit_budget_2_
                                          : pq1_.empty() && !has_hit_budget_1_;
    auto& has_hit_budget = is_fwd ? has_hit_budget_1_ : has_hit_budget_2_;
    if (is_other_complete && !other_costs.contains(curr.get_key())) {
      return true;
    }
    if constexpr (kDebug) {
      std::cout << "EXTRACT ";
      l.get_node().print(std::cout, w);
      std::cout << "\n";
    }

    auto best_duration_now = kMaxDuration;
    auto best_duration_known = false;
    auto const tie_break_duration = [&]() {
      if (!best_duration_known) {
        best_duration_now = best_duration();
        best_duration_known = true;
      }
      return best_duration_now;
    };

    auto const evaluate_meetpoint =
        [&](cost_t cost, cost_t other_cost, node meetpoint1, node meetpoint2,
            cost_and_duration const transition = cost_and_duration{}) {
          if constexpr (kDebug) {
            std::cout << "  potential MEETPOINT found by start ";
            meetpoint1.print(std::cout, w);
          }
          auto const tentative = static_cast<std::uint64_t>(cost) +
                                 static_cast<std::uint64_t>(other_cost) +
                                 static_cast<std::uint64_t>(transition.cost_);
          if (tentative > static_cast<std::uint64_t>(best_cost_)) {
            if constexpr (kDebug) {
              std::cout << " -> DOMINATED\n";
            }
            return;
          }
          auto const tentative_duration = clamp_add_duration(
              get_duration_to_mp(meetpoint1, meetpoint2), transition.duration_);
          if (tentative < static_cast<std::uint64_t>(best_cost_) ||
              tentative_duration < tie_break_duration()) {
            meet_point_1_ = meetpoint1;
            meet_point_2_ = meetpoint2;
            best_cost_ = clamp_cost(tentative);
            best_transition_ = transition;
            best_duration_now = tentative_duration;
            best_duration_known = true;

            if constexpr (kDebug) {
              std::cout << " with cost " << best_cost_ << " -> ACCEPTED\n";
            }
          } else if constexpr (kDebug) {
            std::cout << " -> DOMINATED\n";
          }
        };

    // A state of this search (the one just extracted, or a neighbor that
    // may not even be queued) and the labels of the other search at its node.
    auto const evaluate_meets = [&](node const state, cost_t const state_cost) {
      auto const opposite_cost_map = is_fwd ? &cost2_ : &costs1();
      auto const opposite_candidate = opposite_cost_map->find(state.get_key());
      if (opposite_candidate != end(*opposite_cost_map)) {
        if constexpr (bidirectional_meet_policy<P>::kEnumerateStates) {
          P::resolve_all(r, state.get_node(), [&](node const other) {
            auto const other_cost = opposite_candidate->second.cost(other);
            if (other_cost == kInfeasible) {
              return;
            }
            // Which of the two states arrives at and which one leaves the
            // meet point depends on the edge direction this search expands,
            // not on which of the two queues it belongs to.
            constexpr auto const kCurrArrives =
                SearchDir == direction::kForward;
            auto const transition = P::bidirectional_meet_cost(
                params, r, kCurrArrives ? state : other,
                kCurrArrives ? other : state, sharing);
            if (!transition.feasible()) {
              return;
            }
            evaluate_meetpoint(state_cost, other_cost, is_fwd ? state : other,
                               is_fwd ? other : state, transition);
          });
        } else {
          auto const other_cost = opposite_candidate->second.cost(state);
          if (other_cost != kInfeasible) {
            evaluate_meetpoint(state_cost, other_cost, state, state);
          }
        }
      }
    };

    P::template adjacent<SearchDir, WithBlocked>(
        params, r, w.timezones_, curr, curr_duration, std::nullopt, blocked,
        sharing, elevations,
        [&](node const neighbor, std::uint32_t const cost,
            duration_t const duration, distance_t, way_idx_t const way,
            std::uint16_t, std::uint16_t, elevation_storage::elevation const,
            bool const track) {
          if constexpr (kDebug) {
            std::cout << "  NEIGHBOR ";
            neighbor.print(std::cout, w);
          }
          auto const total =
              clamp_cost(static_cast<std::uint64_t>(curr_cost) + cost);
          auto const next_cd = cost_and_duration{
              .cost_ = total,
              .duration_ = clamp_add_duration(curr_duration, duration)};
          auto const heur =
              clamp_cost(static_cast<std::int64_t>(total) +
                         static_cast<std::int64_t>(heuristic(
                             params, w, neighbor.n_, PathDir, sharing)));
          if (is_other_complete && !other_costs.contains(neighbor.get_key())) {
            return;
          }
          if (external_cost1_ != nullptr) {
            // The search ends at `max`, the routes looked for do not: they
            // go on over the labels of the other search.
            evaluate_meets(neighbor, total);
          }
          if (total >= max) {
            has_hit_budget = true;
            return;
          }
          auto const updated = [&]() {
            if (heur >= pq.n_buckets() - 1U) {
              has_hit_budget = true;
              return false;
            }
            auto next = label{neighbor, static_cast<cost_t>(heur)};
            next.track(l, r, way, neighbor.get_node(), track);
            if (!costs[neighbor.get_key()].update(next, neighbor, next_cd, curr,
                                                  r, arena_)) {
              return false;
            }
            pq.push(std::move(next));
            return true;
          }();
          if (updated) {

            if constexpr (kDebug) {
              std::cout << " -> PUSH\n";
            }
          } else {
            if constexpr (kDebug) {
              std::cout << " -> DOMINATED\n";
            }
          }
        });

    evaluate_meets(curr, curr_cost);

    if (best_cost_ != kInfeasible && external_cost1_ == nullptr) {
      auto const top_f =
          pq1_.empty() ? get_cost<direction::kForward>(meet_point_1_)
                       : pq1_.buckets_[pq1_.get_next_bucket()].back().cost();
      auto const top_r =
          pq2_.empty() ? get_cost<direction::kBackward>(meet_point_2_)
                       : pq2_.buckets_[pq2_.get_next_bucket()].back().cost();
      if (static_cast<std::uint64_t>(top_f) + top_r >
          static_cast<std::uint64_t>(best_cost_) +
              static_cast<std::uint64_t>(kStopSlack)) {
        // Re-evaluate equal-cost meeting states with shorter durations before
        // stopping: their labels may still be in either queue's current bucket.
        if (!draining_) {
          draining_ = true;
          drain_key_1_ = pq1_.empty() ? kInfeasible : next_key(pq1_);
          drain_key_2_ = pq2_.empty() ? kInfeasible : next_key(pq2_);
        }
        if (bucket_drained(pq1_, drain_key_1_) &&
            bucket_drained(pq2_, drain_key_2_)) {
          if (kDebug) {
            std::cout << "stopping criterion met " << top_f << " " << top_r
                      << " " << best_cost_ << " " << kStopSlack << std::endl;
          }
          return false;
        }
      } else {
        draining_ = false;
      }
    }
    return true;
  }

  template <direction SearchDir, bool WithBlocked>
  void run() {
    if (!search_bounds_valid_) {
      return;
    }
    while (!pq1_.empty() || !pq2_.empty()) {
      if (!pq1_.empty() &&
          !run_single<SearchDir, WithBlocked, direction::kForward>(pq1_,
                                                                   cost1_)) {
        break;
      }
      if (!pq2_.empty() &&
          !run_single<opposite(SearchDir), WithBlocked, direction::kBackward>(
              pq2_, cost2_)) {
        break;
      }
      if (best_cost_ < stop_below_) {
        break;
      }
    }
    has_no_route_ = best_cost_ == kInfeasible && pq1_.empty() && pq2_.empty() &&
                    !has_hit_budget_1_ && !has_hit_budget_2_;
    if (best_cost_ != kInfeasible && best_cost_ > params_.max_ &&
        external_cost1_ == nullptr) {
      clear_mp();
    }
  }

  void run() {
    if (params_.blocked_ == nullptr) {
      if (params_.dir_ == direction::kForward) {
        run<direction::kForward, false>();
      } else {
        run<direction::kBackward, false>();
      }
    } else {
      if (params_.dir_ == direction::kForward) {
        run<direction::kForward, true>();
      } else {
        run<direction::kBackward, true>();
      }
    }
  }

  params_t params_;

  dial<label, get_bucket> pq1_{get_bucket{}};
  dial<label, get_bucket> pq2_{get_bucket{}};
  node meet_point_1_;
  node meet_point_2_;
  cost_t best_cost_;
  cost_and_duration best_transition_;
  ankerl::unordered_dense::map<key, entry, hash> cost1_;
  ankerl::unordered_dense::map<key, entry, hash> cost2_;
  entry_storage_arena arena_;
  geo::latlng start_pos_;
  geo::latlng end_pos_;
  double distance_lon_degrees_;
  bool search_bounds_valid_{};
  bool draining_{false};
  cost_t drain_key_1_{kInfeasible};
  cost_t drain_key_2_{kInfeasible};
  // A search dropped a label because of the cost budget.
  bool has_hit_budget_1_{false};
  bool has_hit_budget_2_{false};
  // After run(): both searches ended without a meeting point and without
  // having dropped a label, i.e. no budget would find a route.
  bool has_no_route_{false};
  // Set after reset(): run() ends with the first route that costs less. For
  // callers that ask whether such a route exists, not for the cheapest one.
  cost_t stop_below_{0U};
  // Set after reset(): the labels of a search from the start that has been
  // run already (e.g. a one-to-many search). Then only the search from the
  // end runs, without heuristic, up to params_.max_ from the end - and every
  // state it reaches or generates is combined with those labels, so that
  // best_cost_ may exceed params_.max_.
  cost_map const* external_cost1_{nullptr};
};

}  // namespace osr

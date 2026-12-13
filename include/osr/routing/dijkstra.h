#pragma once

#include <cstdint>

#include <algorithm>
#include <limits>
#include <optional>
#include <vector>

#include "utl/verify.h"

#include "osr/elevation_storage.h"
#include "osr/routing/additional_edge.h"
#include "osr/routing/dial.h"
#include "osr/routing/entry_storage_arena.h"
#include "osr/routing/profile.h"
#include "osr/routing/search_params.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

struct sharing_data;

template <Profile P, bool EarlyTermination = false>
struct dijkstra {
  using profile_t = P;
  using key = typename P::key;
  using label = typename P::label;
  using node = typename P::node;
  using entry = typename P::entry;
  using hash = typename P::hash;
  using params_t = search_params<typename P::parameters>;

  static constexpr auto const kDebug = false;

  struct get_bucket {
    cost_t operator()(label const& l) { return l.cost(); }
  };

  void reset(params_t const& p) {
    params_ = p;
    pq_.clear();
    pq_.n_buckets(params_.max_ + 1U);
    cost_.clear();
    arena_.reset();
    over_duration_.clear();
    is_settling_ = false;
    expand_only_ = nullptr;
    if constexpr (EarlyTermination) {
      destinations_.clear();
      settled_.clear();
      remaining_destinations_ = 0U;
      early_termination_max_cost_ = kInfeasible;
      all_settled_key_ = kInfeasible;
      terminated_early_max_cost_ = false;
    }
  }

  void add_start(label const l) { add_start(l, duration_from_cost(l.cost())); }

  void add_start(label const l, duration_t const duration) {
    auto const& w = params_.w();
    if (cost_[l.get_node().get_key()].update(
            l, l.get_node(), {.cost_ = l.cost(), .duration_ = duration},
            node::invalid(), *w.r_, arena_)) {
      if constexpr (kDebug) {
        std::cout << "START ";
        l.get_node().print(std::cout, w);
        std::cout << "\n";
      }
      utl::verify(l.cost() < pq_.n_buckets(),
                  "dijkstra::add_start: label cost exceeds max: {} >= {}",
                  l.cost(), pq_.n_buckets());
      push(l, duration);
    }
  }

  void add_destination(node const n) {
    if constexpr (EarlyTermination) {
      auto it = std::lower_bound(begin(destinations_), end(destinations_), n);
      if (it == end(destinations_) || *it != n) {
        settled_.insert(
            begin(settled_) + std::distance(begin(destinations_), it), false);
        destinations_.insert(it, n);
        ++remaining_destinations_;
      }
    }
  }

  bool settle_destination(node const n) {
    auto const it =
        std::lower_bound(begin(destinations_), end(destinations_), n);
    if (it == end(destinations_) || *it != n) {
      return false;
    }
    auto const idx =
        static_cast<std::size_t>(std::distance(begin(destinations_), it));
    if (settled_[idx]) {
      // equal-cost labels with shorter durations can re-enter the queue, so the
      // same destination can be popped more than once and must only be counted
      // once
      return false;
    }
    settled_[idx] = true;
    --remaining_destinations_;
    return true;
  }

  cost_t get_cost(node const n) const {
    auto const it = cost_.find(n.get_key());
    return it != end(cost_) ? it->second.cost(n) : kInfeasible;
  }

  // A label beyond the duration limit cannot be part of a result, and neither
  // can its successors. It is kept for the rule that the duration limit
  // filters the cheapest route (instead of selecting a costlier route that is
  // fast enough):
  // - stored, it keeps a costlier label within the limit out of its state
  // - set aside, it is where settle_up_to() continues to find the states
  //   behind it whose cheapest label is beyond the limit as well
  void push(label l, duration_t const duration) {
    if (duration > params_.max_duration_ && !is_settling_) {
      over_duration_.push_back(std::move(l));
    } else {
      pq_.push(std::move(l));
    }
  }

  struct settled {
    cost_t final_below_;  // every state that costs less is final
    bool has_expanded_;  // false: no label has changed
  };

  // run() finds the cheapest label of every state that it reaches within the
  // duration limit, unless a cheaper label beyond the limit exists. This
  // expands the labels beyond the limit with a cost <= `settle_cost`, which
  // makes every state with a cost <= `settle_cost` final. Labels costlier than
  // `cost` (>= `settle_cost`) are dropped from here on, so a search can only
  // be settled once. The cost below which every state is final exceeds
  // `settle_cost` where no label follows right after it.
  settled settle_up_to(cost_t const cost, cost_t const settle_cost) {
    is_settling_ = true;
    params_.max_ = static_cast<cost_t>(std::min<std::uint64_t>(
        params_.max_, static_cast<std::uint64_t>(cost) + 1U));
    for (auto const& l : over_duration_) {
      if (l.cost() <= cost && get_cost(l.get_node()) == l.cost()) {
        pq_.push(l);
      }
    }
    over_duration_.clear();
    auto const max_cost = std::min(cost, settle_cost);
    auto const has_expanded = !pq_.empty() && pq_.get_next_bucket() <= max_cost;
    run(max_cost);
    return {
        .final_below_ = pq_.empty() || pq_.get_next_bucket() > cost
                            ? clamp_cost(static_cast<std::uint64_t>(cost) + 1U)
                            : static_cast<cost_t>(pq_.get_next_bucket()),
        .has_expanded_ = has_expanded};
  }

  // Continues after settle_up_to() with the labels at `nodes` (up to `cost`),
  // which makes the states final that are only reached through `nodes` from
  // what has been final before. The labels at other nodes are dropped.
  void settle_at(hash_set<node_idx_t> const& nodes, cost_t const cost) {
    expand_only_ = &nodes;
    run(cost);
    expand_only_ = nullptr;
  }

  template <direction SearchDir, bool WithBlocked>
  void run(
      cost_t const max_cost = kInfeasible,
      std::size_t const max_labels = std::numeric_limits<std::size_t>::max()) {
    auto const& params = params_.profile_;
    auto const& w = params_.w();
    auto const& r = params_.r();
    auto const max = params_.max_;
    auto const start_time = params_.start_time_;
    auto const* const blocked = params_.blocked_;
    auto const* const sharing = params_.sharing();
    auto const* const elevations = params_.elevations_;

    for (auto n = std::size_t{0U};
         n != max_labels && !pq_.empty() && pq_.get_next_bucket() <= max_cost;
         ++n) {
      auto l = pq_.pop();

      if (expand_only_ != nullptr &&
          !expand_only_->contains(l.get_node().get_node())) {
        continue;
      }

      if (get_cost(l.get_node()) < l.cost()) {
        continue;
      }

      if constexpr (EarlyTermination) {
        // Settling a destination fixes its cost, but not yet its duration:
        // The queue can still contain equal-cost entries with shorter
        // durations, and these could reach a destination using 0-cost edges.
        // Therefore, we can only terminate once the current queue bucket is
        // empty.
        if (all_settled_key_ == kInfeasible) {
          if (settle_destination(l.get_node())) {
            auto const curr_cost = get_cost(l.get_node());
            early_termination_max_cost_ = std::min(
                early_termination_max_cost_,
                static_cast<cost_t>(std::min(
                    {static_cast<std::uint64_t>(curr_cost) * 2 +
                         static_cast<std::uint64_t>(
                             P::upper_bound_heuristic(params, 1500U)),
                     static_cast<std::uint64_t>(
                         curr_cost + P::upper_bound_heuristic(params, 10000U)),
                     static_cast<std::uint64_t>(kInfeasible - 1U)})));
            if (remaining_destinations_ == 0U) {
              all_settled_key_ = l.cost();
            }
          }
          if (all_settled_key_ == kInfeasible &&
              l.cost() > early_termination_max_cost_) {
            terminated_early_max_cost_ = true;
            break;
          }
        } else if (l.cost() > all_settled_key_) {
          break;
        }
      }

      if constexpr (kDebug) {
        std::cout << "EXTRACT ";
        l.get_node().print(std::cout, w);
        std::cout << "\n";
      }

      auto const curr = l.get_node();
      auto const curr_duration = cost_.at(curr.get_key()).duration(curr);
      P::template adjacent<SearchDir, WithBlocked>(
          params, r, w.timezones_, curr, curr_duration, start_time, blocked,
          sharing, elevations,
          [&](node const neighbor, std::uint32_t const cost,
              duration_t const duration, distance_t, way_idx_t const way,
              std::uint16_t, std::uint16_t, elevation_storage::elevation,
              bool const track) {
            if constexpr (kDebug) {
              std::cout << "  NEIGHBOR ";
              neighbor.print(std::cout, w);
            }

            auto const total = static_cast<std::uint64_t>(l.cost()) + cost;
            if (total >= max) {
              return;
            }
            auto const next_cd = cost_and_duration{
                .cost_ = static_cast<cost_t>(total),
                .duration_ = clamp_add_duration(curr_duration, duration)};
            auto next = label{neighbor, next_cd.cost_};
            next.track(l, r, way, neighbor.get_node(), track);
            if (cost_[neighbor.get_key()].update(next, neighbor, next_cd, curr,
                                                 r, arena_)) {
              push(std::move(next), next_cd.duration_);

              if constexpr (kDebug) {
                std::cout << " -> PUSH\n";
              }
            } else {
              if constexpr (kDebug) {
                std::cout << " -> DOMINATED\n";
              }
            }
          });
    }
  }

  // Stops at the first label costlier than `max_cost` or after `max_labels`
  // labels.
  void run(
      cost_t const max_cost = kInfeasible,
      std::size_t const max_labels = std::numeric_limits<std::size_t>::max()) {
    if (params_.blocked_ == nullptr) {
      if (params_.dir_ == direction::kForward) {
        run<direction::kForward, false>(max_cost, max_labels);
      } else {
        run<direction::kBackward, false>(max_cost, max_labels);
      }
    } else {
      if (params_.dir_ == direction::kForward) {
        run<direction::kForward, true>(max_cost, max_labels);
      } else {
        run<direction::kBackward, true>(max_cost, max_labels);
      }
    }
  }

  params_t params_;

  dial<label, get_bucket> pq_{get_bucket{}};
  ankerl::unordered_dense::map<key, entry, hash> cost_;
  entry_storage_arena arena_;

  // Labels beyond the duration limit: set aside until settle_up_to(),
  // expanded like all others from then on.
  std::vector<label> over_duration_;
  bool is_settling_{false};

  // settle_at(): the nodes whose labels are expanded.
  hash_set<node_idx_t> const* expand_only_{nullptr};

  // for early termination
  std::vector<node> destinations_;
  std::vector<bool> settled_;
  std::size_t remaining_destinations_{0U};
  cost_t early_termination_max_cost_{kInfeasible};
  cost_t all_settled_key_{kInfeasible};
  bool terminated_early_max_cost_{false};
};

}  // namespace osr

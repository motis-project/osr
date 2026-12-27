#pragma once

#include <cstdint>
#include <algorithm>
#include <optional>

#include "osr/types.h"

namespace osr {

struct ways;
enum class component_class : std::uint8_t;

// Nodes of a class that are not attached to its main network: the strongly
// connected parts with at least kMinMainNetworkNodes nodes (or the largest
// one), where oneways count and nodes the class cannot pass split the graph.
struct class_attachment {
  static constexpr auto const kMinMainNetworkNodes = 250U;

  // No way from the main network to the node.
  bool is_unreachable(node_idx_t const n) const {
    return to_idx(n) < unreachable_.size() && unreachable_.test(n);
  }

  // No way from the node to the main network.
  bool is_dead_end(node_idx_t const n) const {
    return to_idx(n) < dead_end_.size() && dead_end_.test(n);
  }

  // Start of the split_flags_ of a node with turn restrictions.
  std::optional<std::uint32_t> get_split(node_idx_t const n) const {
    auto const it = std::lower_bound(begin(split_node_), end(split_node_), n);
    return it != end(split_node_) && *it == n
               ? std::optional{split_begin_[static_cast<std::uint32_t>(
                     std::distance(begin(split_node_), it))]}
               : std::nullopt;
  }

  static constexpr auto const kIsReachable = std::uint8_t{1U};
  static constexpr auto const kReachesMain = std::uint8_t{2U};

  // Nodes with turn restrictions count as unreachable / dead end if that
  // holds for each way they are entered on.
  bitvec<node_idx_t> unreachable_;
  bitvec<node_idx_t> dead_end_;

  // Nodes with turn restrictions (sorted). How such a node can be left
  // depends on the way it is entered on, so there is one entry per way of
  // the node in split_flags_: kIsReachable = the main network gets to the
  // node on this way, kReachesMain = entered on this way, the main network
  // can be reached.
  vec<node_idx_t> split_node_;
  vec<std::uint32_t> split_begin_;
  vec<std::uint8_t> split_flags_;
};

// A destination on `way` next to node n: whether the main network of the
// class gets to n and may turn onto the way there.
bool is_reachable_from_main_network(ways const&,
                                    component_class,
                                    node_idx_t,
                                    way_idx_t);

// An origin on `way` next to node n: whether it gets from n to the main
// network of the class.
bool reaches_main_network(ways const&, component_class, node_idx_t, way_idx_t);

class_attachment compute_class_attachment(ways const&, component_class);

void build_class_attachment(ways&);  // needs the node properties

}  // namespace osr

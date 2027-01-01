#pragma once

#include <cstdint>
#include <algorithm>
#include <optional>

#include "osr/types.h"

namespace osr {

struct ways;
enum class component_class : std::uint8_t;
enum class route_end : std::uint8_t;

// Nodes of a class that are not attached to its main network: the strongly
// connected parts with at least kMinMainNetworkNodes nodes (or the largest
// one), where oneways count and nodes the class cannot pass split the graph.
struct class_attachment {
  static constexpr auto const kMinMainNetworkNodes = 250U;

  static constexpr auto const kIsReachable = std::uint8_t{1U};
  static constexpr auto const kDeadEnd = std::uint8_t{2U};
  static constexpr auto const kAll = std::uint8_t{kIsReachable | kDeadEnd};

  std::optional<std::uint32_t> get_split(node_idx_t const n) const {
    auto const it = std::lower_bound(begin(split_node_), end(split_node_), n);
    return it != end(split_node_) && *it == n
               ? std::optional{split_begin_[static_cast<std::uint32_t>(
                     std::distance(begin(split_node_), it))]}
               : std::nullopt;
  }

  std::uint8_t get_flags(ways const&, route_end, node_idx_t, way_idx_t) const;

  bitvec<std::uint32_t> is_reachable_;
  bitvec<std::uint32_t> is_dead_end_;
  vec<node_idx_t> split_node_;
  vec<std::uint32_t> split_begin_;
};

class_attachment compute_class_attachment(ways const&, component_class);

void build_class_attachment(ways&);  // needs the node properties

}  // namespace osr

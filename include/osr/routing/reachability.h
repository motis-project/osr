#pragma once

#include <optional>
#include <ranges>
#include <utility>
#include <vector>

#include "utl/to_vec.h"

#include "osr/class_attachment.h"
#include "osr/lookup.h"
#include "osr/routing/profile.h"
#include "osr/routing/sharing_data.h"
#include "osr/types.h"
#include "osr/ways.h"

namespace osr {

template <Profile P>
bool mark_connected(ways const& w,
                    sharing_data const* sharing,
                    route_end const end,
                    match_view_t const& m,
                    match_view_t const& other,
                    std::vector<bool>& connected) {
  auto const c = sharing == nullptr ? P::kReachabilityClass : std::nullopt;
  if (!c.has_value()) {
    connected.assign(m.size(), true);
    return true;
  }
  auto const& components = w.r_->get_class_components(*c);
  auto const other_end =
      end == route_end::kOrigin ? route_end::kDestination : route_end::kOrigin;
  auto const attachment = utl::to_vec(
      std::views::iota(std::size_t{0U}, m.size()), [&](std::size_t const j) {
        return get_attachment(w, *c, end, m.way_[j], m.nodes_[j]);
      });
  auto is_connected = false;
  for (auto k = std::size_t{0U}; k != other.size(); ++k) {
    auto const other_attachment =
        get_attachment(w, *c, other_end, other.way_[k], other.nodes_[k]);
    for (auto j = std::size_t{0U}; j != m.size(); ++j) {
      auto const [origin, destination] =
          end == route_end::kOrigin
              ? std::pair{attachment[j], other_attachment}
              : std::pair{other_attachment, attachment[j]};
      if (components.is_connected(m.way_[j], other.way_[k]) &&
          (m.way_[j] == other.way_[k] || (origin & ~destination) == 0)) {
        connected[j] = true;
        is_connected = true;
      }
    }
  }
  return is_connected;
}

template <Profile P>
match_result connected_candidates(ways const& w,
                                  sharing_data const* sharing,
                                  route_end const end,
                                  match_view_t const& m,
                                  match_view_t const& other) {
  auto connected = std::vector<bool>(m.size());
  mark_connected<P>(w, sharing, end, m, other, connected);
  auto out = match_result{};
  out.append(m, [&](std::size_t const j) { return connected[j]; });
  return out;
}

}  // namespace osr

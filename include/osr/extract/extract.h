#pragma once

#include <filesystem>
#include <optional>

#include "osr/extract/area_routing.h"

namespace osr {

// areas: generate ways across walkable areas (pedestrian squares, platforms,
// ...), see area_ways.h. Without, the extract is the same as before.
void extract(bool with_platforms,
             std::filesystem::path const& in,
             std::filesystem::path const& out,
             std::filesystem::path const& elevation_dir,
             std::optional<area_routing_options> const& areas = std::nullopt);

}  // namespace osr

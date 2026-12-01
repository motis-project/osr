#pragma once

#include <cstddef>

#include <span>
#include <string_view>

#include "osr/openlr/location_reference.h"

namespace osr::openlr {

// Throw on invalid input.
location_reference parse_binary(std::span<std::byte const>);
location_reference parse_binary_base64(std::string_view);
location_reference parse_xml(std::string_view);

}  // namespace osr::openlr

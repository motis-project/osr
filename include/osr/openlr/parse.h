#pragma once

#include <cstddef>
#include <cstdint>

#include <span>
#include <string_view>

#include "osr/openlr/location_reference.h"

namespace pugi {
class xml_node;
}

namespace osr::openlr {

// Throw on invalid input.
location_reference parse_binary(std::span<std::byte const>);
location_reference parse_binary_base64(std::string_view);

// Parse a single openlr.org reference or TPEG2-OLR line. For dictionaries,
// pass each record separately. The returned reference owns its data.
location_reference parse_xml(std::string_view);
location_reference parse_xml(pugi::xml_node);

// 24 bit coordinate of the binary and TPEG2-OLR formats, in degrees.
double decode_absolute_coordinate(std::int32_t);

}  // namespace osr::openlr

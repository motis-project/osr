#pragma once

#include <cstddef>
#include <cstdint>

#include <span>
#include <string_view>

#include "osr/openlr/location_reference.h"

namespace osr::openlr {

// Throw on invalid input. parse_xml reads openlr.org XML and TPEG2-OLR XML
// (line references only).
location_reference parse_binary(std::span<std::byte const>);
location_reference parse_binary_base64(std::string_view);
location_reference parse_xml(std::string_view);

// 24 bit coordinate of the binary and TPEG2-OLR formats, in degrees.
double decode_absolute_coordinate(std::int32_t);

}  // namespace osr::openlr

// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// Decodes block-compressed images on the CPU, for the few values an import reads itself.

#ifndef USD_MITSUBA_BLOCKS_H
#define USD_MITSUBA_BLOCKS_H

#include <array>
#include <cstdint>

namespace usd_mitsuba {

// 4 by 4 texels of red, green, blue and alpha, row by row.
using BlockTexels = std::array<std::array<uint8_t, 4>, 16>;

// A BC7 block of 16 bytes. A block of the reserved mode decodes to zeros.
BlockTexels DecodeBc7(const uint8_t* block);

// A BC4 block of 8 bytes, as gray.
BlockTexels DecodeBc4(const uint8_t* block);

}  // namespace usd_mitsuba

#endif  // USD_MITSUBA_BLOCKS_H

// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// The decoder of block-compressed images.

#include <cstdint>

#include "mitsuba/blocks.h"
#include "test_support.h"

using namespace usd_mitsuba;

TEST(Bc7BlocksDecodeAsInPillow) {
  // FNV-1a of the texels of 500 pseudorandom blocks of each mode, as Pillow decodes them.
  constexpr uint64_t kExpected[8] = {
      0x21126a70e61deeda, 0x65e62282770d7890,
      0x1b8a7702a2eaaae0, 0x8d2c7f55c0569700,
      0x18c3ce6fe7d35e52, 0x386baa124dd7fbc0,
      0xeaa116f8178c7f24, 0xf978ae7c0282e016};
  uint32_t random = 1;
  for (int mode = 0; mode < 8; ++mode) {
    uint64_t hash = 0xcbf29ce484222325u;
    for (int i = 0; i < 500; ++i) {
      uint8_t block[16];
      for (uint8_t& byte : block) {
        random = (random * 1103515245u + 12345u) & 0x7fffffffu;
        byte = static_cast<uint8_t>(random >> 16);
      }
      // A mode is as many zeros as its number, and a one.
      block[0] = static_cast<uint8_t>((block[0] & ~((2 << mode) - 1)) | 1 << mode);
      for (const auto& texel : DecodeBc7(block))
        for (uint8_t v : texel) hash = (hash ^ v) * 0x100000001b3u;
    }
    CHECK_EQ(hash, kExpected[mode]);
  }
}

TEST(Bc4BlocksBlendTheirTwoValues) {
  // Texels of indices 0, 1, 2 and 7, then 0: the last is a blend only where the first is larger.
  const uint8_t down[8] = {210, 0, 0x88, 0x0e, 0, 0, 0, 0};
  const uint8_t up[8] = {0, 210, 0x88, 0x0e, 0, 0, 0, 0};
  BlockTexels t = DecodeBc4(down);
  CHECK_EQ(int(t[0][0]), 210);
  CHECK_EQ(int(t[1][0]), 0);
  CHECK_EQ(int(t[2][0]), 180);
  CHECK_EQ(int(t[3][0]), 30);
  t = DecodeBc4(up);
  CHECK_EQ(int(t[2][0]), 42);
  CHECK_EQ(int(t[3][0]), 255);
}

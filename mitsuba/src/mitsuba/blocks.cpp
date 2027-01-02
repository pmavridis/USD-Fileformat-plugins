// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0

#include "mitsuba/blocks.h"

#include <utility>

namespace usd_mitsuba {

namespace {

// BC7's tables and modes are those of Microsoft's "BC7 Format" documentation.
struct Mode {
  int subsets, partition_bits, rotation_bits, selector_bits, color_bits, alpha_bits, endpoint_pbits,
      shared_pbits, index_bits, second_index_bits;
};
constexpr Mode kModes[8] = {
    {3, 4, 0, 0, 4, 0, 1, 0, 3, 0}, {2, 6, 0, 0, 6, 0, 0, 1, 3, 0},
    {3, 6, 0, 0, 5, 0, 0, 0, 2, 0}, {2, 6, 0, 0, 7, 0, 1, 0, 2, 0},
    {1, 0, 2, 1, 5, 6, 0, 0, 2, 3}, {1, 0, 2, 0, 7, 8, 0, 0, 2, 2},
    {1, 0, 0, 0, 7, 7, 1, 0, 4, 0}, {2, 6, 0, 0, 5, 5, 1, 0, 2, 0},
};

// The subset of each texel: one bit each for two subsets, two for three.
constexpr uint16_t kTwoSubsets[64] = {
    0xcccc, 0x8888, 0xeeee, 0xecc8, 0xc880, 0xfeec, 0xfec8, 0xec80, 0xc800, 0xffec, 0xfe80,
    0xe800, 0xffe8, 0xff00, 0xfff0, 0xf000, 0xf710, 0x008e, 0x7100, 0x08ce, 0x008c, 0x7310,
    0x3100, 0x8cce, 0x088c, 0x3110, 0x6666, 0x366c, 0x17e8, 0x0ff0, 0x718e, 0x399c, 0xaaaa,
    0xf0f0, 0x5a5a, 0x33cc, 0x3c3c, 0x55aa, 0x9696, 0xa55a, 0x73ce, 0x13c8, 0x324c, 0x3bdc,
    0x6996, 0xc33c, 0x9966, 0x0660, 0x0272, 0x04e4, 0x4e40, 0x2720, 0xc936, 0x936c, 0x39c6,
    0x639c, 0x9336, 0x9cc6, 0x817e, 0xe718, 0xccf0, 0x0fcc, 0x7744, 0xee22};
constexpr uint32_t kThreeSubsets[64] = {
    0xaa685050, 0x6a5a5040, 0x5a5a4200, 0x5450a0a8, 0xa5a50000, 0xa0a05050, 0x5555a0a0,
    0x5a5a5050, 0xaa550000, 0xaa555500, 0xaaaa5500, 0x90909090, 0x94949494, 0xa4a4a4a4,
    0xa9a59450, 0x2a0a4250, 0xa5945040, 0x0a425054, 0xa5a5a500, 0x55a0a0a0, 0xa8a85454,
    0x6a6a4040, 0xa4a45000, 0x1a1a0500, 0x0050a4a4, 0xaaa59090, 0x14696914, 0x69691400,
    0xa08585a0, 0xaa821414, 0x50a4a450, 0x6a5a0200, 0xa9a58000, 0x5090a0a8, 0xa8a09050,
    0x24242424, 0x00aa5500, 0x24924924, 0x24499224, 0x50a50a50, 0x500aa550, 0xaaaa4444,
    0x66660000, 0xa5a0a5a0, 0x50a050a0, 0x69286928, 0x44aaaa44, 0x66666600, 0xaa444444,
    0x54a854a8, 0x95809580, 0x96969600, 0xa85454a8, 0x80959580, 0xaa141414, 0x96960000,
    0xaaaa1414, 0xa05050a0, 0xa0a5a5a0, 0x96000000, 0x40804080, 0xa9a8a9a8, 0xaaaaaa44,
    0x2a4a5254};
// The texel of a later subset whose index has an implied first bit; the first subset's is 0.
constexpr uint8_t kAnchorOfTwo[64] = {
    15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 2,  8,  2, 2, 8,
    8,  15, 2,  8,  2,  2,  8,  8,  2,  2,  15, 15, 6,  8,  2,  8,  15, 15, 2,  8, 2, 2,
    2,  15, 15, 6,  6,  2,  6,  8,  15, 15, 2,  2,  15, 15, 15, 15, 15, 2,  2,  15};
constexpr uint8_t kAnchorsOfThree[2][64] = {
    {3, 3,  15, 15, 8, 3,  15, 15, 8,  8,  6,  6,  6, 5,  3, 3,  3, 3, 8,  15, 3,  3,
     6, 10, 5,  8,  8, 6,  8,  5,  15, 15, 8,  15, 3, 5,  6, 10, 8, 15, 15, 3, 15, 5,
     15, 15, 15, 15, 3, 15, 5, 5,  5,  8,  5,  10, 5, 10, 8, 13, 15, 12, 3, 3},
    {15, 8, 8,  3,  15, 15, 3,  8,  15, 15, 15, 15, 15, 15, 15, 8,  15, 8,  15, 3,  15, 8,
     15, 8, 3,  15, 6,  10, 15, 15, 10, 8,  15, 3,  15, 10, 10, 8,  9,  10, 6,  15, 8,  15,
     3,  6, 6,  8,  15, 3,  15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 3,  15, 15, 8}};
constexpr uint8_t kWeights2[4] = {0, 21, 43, 64};
constexpr uint8_t kWeights3[8] = {0, 9, 18, 27, 37, 46, 55, 64};
constexpr uint8_t kWeights4[16] = {0, 4, 9, 13, 17, 21, 26, 30, 34, 38, 43, 47, 51, 55, 60, 64};

// The bits of a block, the lowest first.
class Bits {
 public:
  explicit Bits(const uint8_t* block) : block_(block) {}
  int Take(int count) {
    int out = 0;
    for (int i = 0; i < count; ++i, ++at_) out |= (block_[at_ / 8] >> (at_ % 8) & 1) << i;
    return out;
  }

 private:
  const uint8_t* block_;
  int at_ = 0;
};

int Blend(int a, int b, int index, int bits) {
  const int w = bits == 2 ? kWeights2[index] : bits == 3 ? kWeights3[index] : kWeights4[index];
  return ((64 - w) * a + w * b + 32) >> 6;
}

}  // namespace

BlockTexels DecodeBc7(const uint8_t* block) {
  BlockTexels out{};
  Bits in(block);
  int number = 0;
  while (number < 8 && !in.Take(1)) ++number;
  if (number == 8) return out;
  const Mode& m = kModes[number];
  const int partition = in.Take(m.partition_bits);
  const int rotation = in.Take(m.rotation_bits), selector = in.Take(m.selector_bits);

  int ends[6][4];
  const int count = 2 * m.subsets;
  for (int c = 0; c < 4; ++c)
    for (int e = 0; e < count; ++e)
      ends[e][c] = c < 3 ? in.Take(m.color_bits) : m.alpha_bits ? in.Take(m.alpha_bits) : 255;
  int low_bit[6] = {};
  if (m.endpoint_pbits)
    for (int e = 0; e < count; ++e) low_bit[e] = in.Take(1);
  if (m.shared_pbits)
    for (int s = 0; s < m.subsets; ++s) low_bit[2 * s] = low_bit[2 * s + 1] = in.Take(1);
  const int extra = m.endpoint_pbits || m.shared_pbits ? 1 : 0;
  for (int e = 0; e < count; ++e) {
    for (int c = 0; c < (m.alpha_bits ? 4 : 3); ++c) {
      const int bits = (c < 3 ? m.color_bits : m.alpha_bits) + extra;
      int v = extra ? ends[e][c] << 1 | low_bit[e] : ends[e][c];
      v <<= 8 - bits;
      ends[e][c] = v | v >> bits;
    }
  }

  const auto subset = [&](int texel) {
    return m.subsets == 1   ? 0
           : m.subsets == 2 ? kTwoSubsets[partition] >> texel & 1
                            : static_cast<int>(kThreeSubsets[partition] >> (2 * texel) & 3);
  };
  const auto anchor = [&](int texel) {
    if (texel == 0) return true;
    if (m.subsets == 2) return texel == kAnchorOfTwo[partition];
    return m.subsets == 3 && (texel == kAnchorsOfThree[0][partition] ||
                              texel == kAnchorsOfThree[1][partition]);
  };
  int first[16], second[16] = {};
  for (int i = 0; i < 16; ++i) first[i] = in.Take(m.index_bits - (anchor(i) ? 1 : 0));
  if (m.second_index_bits)
    for (int i = 0; i < 16; ++i) second[i] = in.Take(m.second_index_bits - (i == 0 ? 1 : 0));

  for (int i = 0; i < 16; ++i) {
    const int* a = ends[2 * subset(i)];
    const int* b = ends[2 * subset(i) + 1];
    int color = first[i], color_bits = m.index_bits, alpha = first[i], alpha_bits = m.index_bits;
    if (m.second_index_bits) alpha = second[i], alpha_bits = m.second_index_bits;
    if (selector) std::swap(color, alpha), std::swap(color_bits, alpha_bits);
    auto& texel = out[static_cast<size_t>(i)];
    for (size_t c = 0; c < 3; ++c)
      texel[c] = static_cast<uint8_t>(Blend(a[c], b[c], color, color_bits));
    texel[3] = static_cast<uint8_t>(Blend(a[3], b[3], alpha, alpha_bits));
    if (rotation) std::swap(texel[3], texel[static_cast<size_t>(rotation - 1)]);
  }
  return out;
}

BlockTexels DecodeBc4(const uint8_t* block) {
  const int a = block[0], b = block[1];
  int values[8] = {a, b};
  const int steps = a > b ? 7 : 5;
  for (int i = 1; i < steps; ++i) values[i + 1] = ((steps - i) * a + i * b + steps / 2) / steps;
  if (steps == 5) values[6] = 0, values[7] = 255;
  Bits in(block + 2);
  BlockTexels out{};
  for (auto& texel : out) {
    const uint8_t v = static_cast<uint8_t>(values[in.Take(3)]);
    texel = {v, v, v, 255};
  }
  return out;
}

}  // namespace usd_mitsuba

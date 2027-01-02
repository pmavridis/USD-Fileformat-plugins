// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// The tables of Mitsuba 3's `lut` texture, looked up, fitted by a formula that
// a texture graph can compute, or read by it as an image.

#ifndef USD_MITSUBA_LUT_H
#define USD_MITSUBA_LUT_H

#include <string>
#include <vector>

#include "usd_scene_import/io/math.h"
#include "usd_scene_import/io/surface_spec.h"

namespace usd_mitsuba {

// The entries of a table, evenly spaced over its input range.
struct LutTable {
  std::vector<usd_scene_import::Vec3> entries;
  bool color = false;  // the channels differ
  bool srgb = false;   // its file is sRGB-encoded; the entries are linear

  // The entries around `t` in [0, 1] blended, or the nearest one, for each channel's own `t`.
  usd_scene_import::Vec3 Lookup(const usd_scene_import::Vec3& t, bool nearest) const;
};

// Reads the first row of an image, as linear values. False, with the reason, when it cannot.
bool ReadLutTable(const std::string& path, LutTable* table, std::string* error);

// A ratio of two polynomials of x in [0, 1], whose denominator is positive there.
struct LutFit {
  // By power of x; the first denominator is 1.
  std::vector<usd_scene_import::Vec3> numerator, denominator;
  // The largest difference from the table, of sRGB-encoded values.
  double error = 0;

  usd_scene_import::Vec3 Evaluate(double x) const;
};

// The cheapest formula close to the table, and within `max_error` of it, or the closest one where
// none is.
LutFit FitLut(const LutTable& table, double max_error = 1);

// `fit` of `x`, whose values must lie in [0, 1].
usd_scene_import::TexturePtr LutTexture(const LutFit& fit, const LutTable& table,
                                        const usd_scene_import::TexturePtr& x);

// The table itself, read from `image` at each channel of `x`. Exact, for a texture read a channel.
usd_scene_import::TexturePtr LutImage(usd_scene_import::ImageSource image, const LutTable& table,
                                      bool nearest, const usd_scene_import::TexturePtr& x);

}  // namespace usd_mitsuba

#endif  // USD_MITSUBA_LUT_H

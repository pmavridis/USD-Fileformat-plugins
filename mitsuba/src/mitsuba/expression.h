// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// The expressions of Mitsuba 3's `math` texture, evaluated or turned into a
// texture graph.

#ifndef USD_MITSUBA_EXPRESSION_H
#define USD_MITSUBA_EXPRESSION_H

#include <string>
#include <string_view>
#include <vector>

#include "usd_scene_import/io/math.h"
#include "usd_scene_import/io/surface_spec.h"

namespace usd_mitsuba {

// What Blender's Hue/Saturation/Value node does to a color.
struct HsvAdjust {
  double hue = 0;  // added, in turns
  double saturation = 1, value = 1;  // factors
};

// The saturation and value of `adjust` applied to `color`, its hue shift left out. A saturation
// raised past its limit is clamped by channel, which moves the middle one a little.
usd_scene_import::TexturePtr HsvTexture(const usd_scene_import::TexturePtr& color,
                                        const HsvAdjust& adjust);

// Blender's overlay blend of `over` on `base`, by `amount`.
usd_scene_import::TexturePtr OverlayTexture(const usd_scene_import::TexturePtr& base,
                                            const usd_scene_import::TexturePtr& over,
                                            double amount);

// `texture` limited to [0, 1], itself where its values are known to lie there.
usd_scene_import::TexturePtr UnitRangeTexture(const usd_scene_import::TexturePtr& texture);

class MathExpression {
 public:
  // False, with the reason, for text that is not in Mitsuba's language.
  bool Parse(std::string_view text, std::string* error);

  // The number of inputs it reads: the highest in[i], plus one.
  size_t InputCount() const { return inputs_; }

  // Whether it moves values between channels. Mitsuba then evaluates it in
  // color even where a number is needed.
  bool UsesColor() const { return color_; }

  usd_scene_import::Vec3 Evaluate(const std::vector<usd_scene_import::Vec3>& in) const;

  // The expression over `in`, simplified where constants and the range of an
  // image's values allow it. Null, with the reason, for an operation that the
  // graph has no node for.
  usd_scene_import::TexturePtr ToTexture(const std::vector<usd_scene_import::TexturePtr>& in,
                                         std::string* error) const;

  // Whether the value is in[0], whatever it is, and nothing else is read.
  bool IsInput() const;

  // Whether it scales the slope of the normal map in[0], as Blender's Normal
  // Map node does with its strength.
  bool IsNormalStrength(double* strength) const;

  // Whether it adjusts the hue, saturation and value of in[0].
  bool IsHsvAdjust(HsvAdjust* adjust) const;

  // Whether it is the overlay blend of in[1] on in[0].
  bool IsOverlay(double* amount) const;

 private:
  enum class Op {
    kConstant, kInput, kAdd, kSubtract, kMultiply, kDivide, kLess, kLessEqual, kEqual, kNotEqual,
    kSelect, kMin, kMax, kLerp, kChannel, kMean, kLuminance, kRgb, kUnary, kBinary, kConvert
  };
  // An operation on the results of earlier steps.
  struct Step {
    Op op = Op::kConstant;
    double value = 0;  // kConstant
    int index = 0;     // the input, the channel or the function
    int args[3] = {-1, -1, -1};
  };
  struct Parser;

  usd_scene_import::Vec3 Apply(const Step& step, const usd_scene_import::Vec3* args) const;
  // As IsInput and IsNormalStrength ask: whether it gives what `expected` does, at a set of values.
  template <typename Fn>
  bool Matches(const Fn& expected) const;

  std::vector<Step> steps_;  // the last one is the result
  size_t inputs_ = 0;
  bool color_ = false;
};

}  // namespace usd_mitsuba

#endif  // USD_MITSUBA_EXPRESSION_H

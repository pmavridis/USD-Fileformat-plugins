// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0

#include "mitsuba/expression.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

#include "usd_scene_import/io/number.h"
#include "usd_scene_import/io/radiometry.h"

namespace usd_mitsuba {

namespace {

using usd_scene_import::BinaryTexture;
using usd_scene_import::ConstantColor;
using usd_scene_import::ConstantFloat;
using usd_scene_import::TextureNode;
using usd_scene_import::TexturePtr;
using usd_scene_import::ValueType;
using usd_scene_import::Vec3;

constexpr size_t kMaxSteps = 1000;
constexpr int kMaxDepth = 64;

// Channel by channel functions of one and of two values.
struct Unary {
  const char* name;
  double (*fn)(double);
};
const Unary kUnary[] = {
    {"abs", std::fabs},
    {"sign", [](double x) { return x < 0 ? -1.0 : 1.0; }},
    {"sqrt", std::sqrt}, {"cbrt", std::cbrt},
    {"rcp", [](double x) { return 1 / x; }},
    {"rsqrt", [](double x) { return 1 / std::sqrt(x); }},
    {"erf", std::erf},   {"sin", std::sin},     {"cos", std::cos},     {"tan", std::tan},
    {"asin", std::asin}, {"acos", std::acos},   {"atan", std::atan},   {"sinh", std::sinh},
    {"cosh", std::cosh}, {"tanh", std::tanh},   {"asinh", std::asinh}, {"acosh", std::acosh},
    {"atanh", std::atanh}, {"exp", std::exp},   {"log", std::log},     {"exp2", std::exp2},
    {"log2", std::log2}, {"round", std::nearbyint}, {"trunc", std::trunc},
    {"floor", std::floor}, {"ceil", std::ceil},
};
struct Binary {
  const char* name;
  double (*fn)(double, double);
};
const Binary kBinary[] = {{"pow", std::pow}, {"atan2", std::atan2}, {"fmod", std::fmod}};
constexpr int kPow = 0;

enum Conversion { kRgbToHsv, kHsvToRgb, kRgbToHsl, kHslToRgb };
const char* const kConversions[] = {"rgb_to_hsv", "hsv_to_rgb", "rgb_to_hsl", "hsl_to_rgb"};

Vec3 Convert(int conversion, const Vec3& c) {
  if (conversion == kRgbToHsv || conversion == kRgbToHsl) {
    const double high = std::max({c[0], c[1], c[2]}), low = std::min({c[0], c[1], c[2]});
    const double range = high - low;
    double hue = 0;
    if (range > 0) {
      if (high == c[0]) hue = (c[1] - c[2]) / range;
      else if (high == c[1]) hue = 2 + (c[2] - c[0]) / range;
      else hue = 4 + (c[0] - c[1]) / range;
      hue /= 6;
      hue -= std::floor(hue);
    }
    if (conversion == kRgbToHsv) return {hue, high > 0 ? range / high : 0, high};
    const double l = (high + low) / 2, span = 1 - std::fabs(2 * l - 1);
    return {hue, span > 0 ? range / span : 0, l};
  }
  const double chroma =
      conversion == kHsvToRgb ? c[1] * c[2] : c[1] * (1 - std::fabs(2 * c[2] - 1));
  const double low = conversion == kHsvToRgb ? c[2] - chroma : c[2] - chroma / 2;
  auto channel = [&](double shift) {
    const double h = c[0] + shift;
    const double x = std::fabs((h - std::floor(h)) * 6 - 3) - 1;
    return low + chroma * std::clamp(x, 0.0, 1.0);
  };
  return {channel(0), channel(2.0 / 3), channel(1.0 / 3)};
}

}  // namespace

// Recursive descent; each rule returns the step of its value, or -1.
struct MathExpression::Parser {
  std::string_view text;
  MathExpression* out;
  std::map<int, int> temporaries;
  std::string error;
  int depth = 0;

  int Fail(const char* message) {
    if (error.empty()) error = message;
    return -1;
  }

  void SkipSpace() {
    while (!text.empty() && (text[0] == ' ' || (text[0] >= '\t' && text[0] <= '\r')))
      text.remove_prefix(1);
  }
  bool Take(std::string_view token) {
    SkipSpace();
    if (text.substr(0, token.size()) != token) return false;
    text.remove_prefix(token.size());
    return true;
  }

  int Add(Op op, int a = -1, int b = -1, int c = -1, int index = 0, double value = 0) {
    if (out->steps_.size() >= kMaxSteps) return Fail("it is too long");
    Step s;
    s.op = op;
    s.value = value;
    s.index = index;
    s.args[0] = a;
    s.args[1] = b;
    s.args[2] = c;
    out->steps_.push_back(s);
    return static_cast<int>(out->steps_.size()) - 1;
  }
  int Constant(double value) { return Add(Op::kConstant, -1, -1, -1, 0, value); }

  std::string_view Word() {
    SkipSpace();
    size_t n = 0;
    while (n < text.size() && (std::isalnum(static_cast<unsigned char>(text[n])) || text[n] == '_'))
      ++n;
    const std::string_view word = text.substr(0, n);
    text.remove_prefix(n);
    return word;
  }

  // The number in the brackets of in[0] or tmp[0], or -1.
  int Subscript() {
    if (!Take("[")) return Fail("a '[' is missing");
    SkipSpace();
    int index = 0;
    size_t n = 0;
    for (; n < text.size() && n < 4 && text[n] >= '0' && text[n] <= '9'; ++n)
      index = index * 10 + (text[n] - '0');
    text.remove_prefix(n);
    if (n == 0 || index > 255 || !Take("]")) return Fail("an index is malformed");
    return index;
  }

  int Primary() {
    SkipSpace();
    if (text.empty()) return Fail("it ends early");
    if (Take("(")) {
      const int inner = Ternary();
      return inner < 0 || Take(")") ? inner : Fail("a ')' is missing");
    }
    if ((text[0] >= '0' && text[0] <= '9') || text[0] == '.') {
      double value = 0;
      size_t used = 0;
      if (!usd_scene_import::ParseCNumber(text, &value, &used)) return Fail("a number is malformed");
      text.remove_prefix(used);
      return Constant(value);
    }
    const std::string_view word = Word();
    if (word.empty()) return Fail("a character is not expected");
    if (word == "pi") return Constant(3.14159265358979323846);
    if (word == "e") return Constant(2.71828182845904523536);
    if (word == "in") {
      const int index = Subscript();
      if (index < 0) return -1;
      out->inputs_ = std::max(out->inputs_, static_cast<size_t>(index) + 1);
      return Add(Op::kInput, -1, -1, -1, index);
    }
    if (word == "tmp") {
      const int index = Subscript();
      if (index < 0) return -1;
      const auto it = temporaries.find(index);
      return it == temporaries.end() ? Fail("a temporary is read before it is set") : it->second;
    }
    return Call(word);
  }

  int Call(std::string_view name) {
    if (!Take("(")) return Fail("a name is not known");
    int a[3] = {-1, -1, -1};
    int count = 0;
    do {
      if (count == 3) return Fail("a function has too many arguments");
      if ((a[count++] = Ternary()) < 0) return -1;
    } while (Take(","));
    if (!Take(")")) return Fail("a ')' is missing");
    if (count == 1) {
      for (size_t i = 0; i < std::size(kUnary); ++i)
        if (name == kUnary[i].name) return Add(Op::kUnary, a[0], -1, -1, static_cast<int>(i));
      for (size_t i = 0; i < std::size(kConversions); ++i)
        if (name == kConversions[i]) {
          out->color_ = true;
          return Add(Op::kConvert, a[0], -1, -1, static_cast<int>(i));
        }
      if (name == "mean" || name == "luminance") {
        out->color_ = true;
        return Add(name == "mean" ? Op::kMean : Op::kLuminance, a[0]);
      }
    } else if (count == 2) {
      if (name == "min") return Add(Op::kMin, a[0], a[1]);
      if (name == "max") return Add(Op::kMax, a[0], a[1]);
      for (size_t i = 0; i < std::size(kBinary); ++i)
        if (name == kBinary[i].name) return Add(Op::kBinary, a[0], a[1], -1, static_cast<int>(i));
    } else {
      if (name == "lerp") return Add(Op::kLerp, a[0], a[1], a[2]);
      if (name == "clip") {
        const int low = Add(Op::kMax, a[0], a[1]);
        return low < 0 ? -1 : Add(Op::kMin, low, a[2]);
      }
      if (name == "fma") {
        const int product = Add(Op::kMultiply, a[0], a[1]);
        return product < 0 ? -1 : Add(Op::kAdd, product, a[2]);
      }
      if (name == "rgb") {
        out->color_ = true;
        return Add(Op::kRgb, a[0], a[1], a[2]);
      }
    }
    return Fail("a function is not known or has the wrong number of arguments");
  }

  int Postfix() {
    int value = Primary();
    while (value >= 0 && Take(".")) {
      const std::string_view channel = Word();
      const size_t index = std::string_view("rgb").find(channel);
      if (channel.size() != 1 || index == std::string_view::npos)
        return Fail("a channel is not r, g or b");
      out->color_ = true;
      value = Add(Op::kChannel, value, -1, -1, static_cast<int>(index));
    }
    return value;
  }

  int Prefix() {
    if (++depth > kMaxDepth) return Fail("it is nested too deeply");
    int value = -1;
    if (Take("-")) {
      const int zero = Constant(0), operand = Prefix();
      if (zero >= 0 && operand >= 0) value = Add(Op::kSubtract, zero, operand);
    } else if (Take("!")) {
      const int zero = Constant(0), operand = Prefix();
      if (zero >= 0 && operand >= 0) value = Add(Op::kEqual, operand, zero);
    } else {
      value = Postfix();
    }
    --depth;
    return value;
  }

  // The operators of one precedence, from the loosest: 0 is ||.
  int Operators(int level) {
    struct Operator {
      const char* token;
      int level;
      Op op;
      bool swapped;
    };
    static const Operator operators[] = {
        {"||", 0, Op::kMax, false},      {"&&", 1, Op::kMultiply, false},
        {"==", 2, Op::kEqual, false},    {"!=", 2, Op::kNotEqual, false},
        {"<=", 2, Op::kLessEqual, false}, {">=", 2, Op::kLessEqual, true},
        {"<", 2, Op::kLess, false},      {">", 2, Op::kLess, true},
        {"+", 3, Op::kAdd, false},       {"-", 3, Op::kSubtract, false},
        {"*", 4, Op::kMultiply, false},  {"/", 4, Op::kDivide, false}};
    if (level > 4) return Prefix();
    int value = Operators(level + 1);
    while (value >= 0) {
      const Operator* found = nullptr;
      for (const Operator& o : operators)
        if (!found && o.level == level && Take(o.token)) found = &o;
      if (!found) break;
      int right = Operators(level + 1);
      if (right < 0) return -1;
      if (level < 2) {  // any value but 0 is true
        value = Truth(value);
        right = Truth(right);
        if (value < 0 || right < 0) return -1;
      }
      value = found->swapped ? Add(found->op, right, value) : Add(found->op, value, right);
    }
    return value;
  }
  int Truth(int value) {
    const int zero = Constant(0);
    return value < 0 || zero < 0 ? -1 : Add(Op::kNotEqual, value, zero);
  }

  int Ternary() {
    if (++depth > kMaxDepth) return Fail("it is nested too deeply");
    int value = Operators(0);
    if (value >= 0 && Take("?")) {
      const int yes = Ternary();
      if (yes >= 0 && !Take(":")) return Fail("a ':' is missing");
      const int no = yes < 0 ? -1 : Ternary();
      value = no < 0 ? -1 : Add(Op::kSelect, value, yes, no);
    }
    --depth;
    return value;
  }

  int Program() {
    for (;;) {
      const std::string_view start = text;
      int target = -1;
      if (Take("tmp") && (target = Subscript()) >= 0 && Take("=") && text.substr(0, 1) != "=") {
        const int value = Ternary();
        if (value < 0) return -1;
        if (!temporaries.emplace(target, value).second) return Fail("a temporary is set twice");
        if (!Take(";")) return Fail("a ';' is missing");
        continue;
      }
      text = start;
      error.clear();
      const int value = Ternary();
      SkipSpace();
      return value < 0 || text.empty() ? value : Fail("there is text after its end");
    }
  }
};

bool MathExpression::Parse(std::string_view text, std::string* error) {
  *this = MathExpression();
  Parser parser{text, this, {}, {}, 0};
  const int result = parser.Program();
  if (result < 0) {
    *error = parser.error;
    return false;
  }
  steps_.resize(static_cast<size_t>(result) + 1);
  return true;
}

Vec3 MathExpression::Apply(const Step& step, const Vec3* a) const {
  auto each = [&](auto fn) { return Vec3{fn(0), fn(1), fn(2)}; };
  switch (step.op) {
    case Op::kConstant: return {step.value, step.value, step.value};
    case Op::kInput: break;
    case Op::kAdd: return each([&](int i) { return a[0][i] + a[1][i]; });
    case Op::kSubtract: return each([&](int i) { return a[0][i] - a[1][i]; });
    case Op::kMultiply: return each([&](int i) { return a[0][i] * a[1][i]; });
    case Op::kDivide: return each([&](int i) { return a[0][i] / a[1][i]; });
    case Op::kLess: return each([&](int i) { return a[0][i] < a[1][i] ? 1.0 : 0.0; });
    case Op::kLessEqual: return each([&](int i) { return a[0][i] <= a[1][i] ? 1.0 : 0.0; });
    case Op::kEqual: return each([&](int i) { return a[0][i] == a[1][i] ? 1.0 : 0.0; });
    case Op::kNotEqual: return each([&](int i) { return a[0][i] != a[1][i] ? 1.0 : 0.0; });
    case Op::kSelect: return each([&](int i) { return a[0][i] != 0 ? a[1][i] : a[2][i]; });
    case Op::kMin: return each([&](int i) { return std::min(a[0][i], a[1][i]); });
    case Op::kMax: return each([&](int i) { return std::max(a[0][i], a[1][i]); });
    case Op::kLerp: return each([&](int i) { return a[0][i] + (a[1][i] - a[0][i]) * a[2][i]; });
    case Op::kChannel: return each([&](int) { return a[0][step.index]; });
    case Op::kMean: return each([&](int) { return (a[0][0] + a[0][1] + a[0][2]) / 3; });
    case Op::kLuminance: return each([&](int) { return usd_scene_import::Luminance(a[0]); });
    case Op::kRgb: return each([&](int i) { return a[i][i]; });
    case Op::kUnary: return each([&](int i) { return kUnary[step.index].fn(a[0][i]); });
    case Op::kBinary: return each([&](int i) { return kBinary[step.index].fn(a[0][i], a[1][i]); });
    case Op::kConvert: return Convert(step.index, a[0]);
  }
  return {0, 0, 0};
}

Vec3 MathExpression::Evaluate(const std::vector<Vec3>& in) const {
  std::vector<Vec3> values;
  values.reserve(steps_.size());
  for (const Step& s : steps_) {
    if (s.op == Op::kInput) {
      values.push_back(in[static_cast<size_t>(s.index)]);
      continue;
    }
    Vec3 args[3]{};
    for (int i = 0; i < 3; ++i)
      if (s.args[i] >= 0) args[i] = values[static_cast<size_t>(s.args[i])];
    values.push_back(Apply(s, args));
  }
  return values.back();
}

template <typename Fn>
bool MathExpression::Matches(const Fn& expected) const {
  if (inputs_ != 1) return false;
  for (double r : {0.0, 0.13, 0.5, 0.82, 1.0})
    for (double g : {0.0, 0.29, 0.5, 0.71, 1.0})
      for (double b : {0.0, 0.41, 0.5, 0.93, 1.0}) {
        const Vec3 in{r, g, b}, value = Evaluate({in}), want = expected(in);
        for (int i = 0; i < 3; ++i)
          if (!(std::fabs(value[i] - want[i]) < 1e-6)) return false;
      }
  return true;
}

bool MathExpression::IsInput() const {
  return Matches([](const Vec3& in) { return in; });
}

bool MathExpression::IsNormalStrength(double* strength) const {
  if (inputs_ != 1) return false;
  const double s = 2 * Evaluate({{1, 0.5, 1}})[0] - 1;
  *strength = s;
  return Matches([s](const Vec3& in) {
    return Vec3{(in[0] * 2 - 1) * s * 0.5 + 0.5, (in[1] * 2 - 1) * s * 0.5 + 0.5,
                (1 + s * (in[2] * 2 - 2)) * 0.5 + 0.5};
  });
}

bool MathExpression::IsHsvAdjust(HsvAdjust* adjust) const {
  if (inputs_ != 1 || !color_) return false;
  HsvAdjust a;
  a.value = Evaluate({{1, 1, 1}})[0];
  if (!(a.value > 0) || !std::isfinite(a.value)) return false;
  // A pale red keeps its saturation's factor below the limit, and its hue is 0.
  constexpr double kPale = 0.05;
  const Vec3 pale = Convert(kRgbToHsv, Evaluate({{1, 1 - kPale, 1 - kPale}}));
  a.saturation = pale[1] / kPale;
  a.hue = a.saturation > 0 ? pale[0] : 0;
  const auto near = [](double v, double target) { return std::fabs(v - target) < 1e-6; };
  for (double* v : {&a.saturation, &a.value})
    if (near(*v, 1)) *v = 1;
  if (near(a.saturation, 0)) a.saturation = 0;
  if (near(a.hue, 0) || near(a.hue, 1) || a.saturation == 0) a.hue = 0;
  *adjust = a;
  return Matches([a](const Vec3& in) {
    const Vec3 hsv = Convert(kRgbToHsv, in);
    return Convert(kHsvToRgb, {hsv[0] + a.hue, std::clamp(hsv[1] * a.saturation, 0.0, 1.0),
                               hsv[2] * a.value});
  });
}

bool MathExpression::IsOverlay(double* amount) const {
  if (inputs_ != 2 || color_) return false;
  // 0.5 is unchanged by 0.5, and by 0 it loses half the amount.
  const double t = 1 - 2 * Evaluate({{0.5, 0.5, 0.5}, {0, 0, 0}})[0];
  *amount = t;
  for (double a : {0.0, 0.2, 0.49, 0.5, 0.7, 1.0})
    for (double b : {0.0, 0.3, 0.5, 0.8, 1.0}) {
      const double overlay = 2 * a * b + std::max(2 * a - 1, 0.0) * (1 - 2 * b);
      const double value = Evaluate({{a, a, a}, {b, b, b}})[0];
      if (!(std::fabs(value - (a + (overlay - a) * t)) < 1e-6)) return false;
    }
  return true;
}

// ---- the texture graph

namespace {

// A graph with the range its values lie in.
struct Ranged {
  TexturePtr texture;
  double low = -std::numeric_limits<double>::infinity();
  double high = std::numeric_limits<double>::infinity();

  bool IsConstant() const { return texture->kind == TextureNode::Kind::kConstant; }
  bool IsColor() const { return texture->type == ValueType::kColor; }
  bool Is(double v) const { return IsConstant() && low == v && high == v; }
};

Ranged FromConstant(const Vec3& v, bool color) {
  if (!color) return {ConstantFloat(v[0]), v[0], v[0]};
  return {ConstantColor(v), std::min({v[0], v[1], v[2]}), std::max({v[0], v[1], v[2]})};
}

// A color for each number: an operation's first operand has the type of its result.
TexturePtr AsColor(const Ranged& a) {
  if (a.IsColor()) return a.texture;
  if (a.IsConstant()) return ConstantColor({a.low, a.low, a.low});
  return BinaryTexture(TextureNode::Op::kMultiply, ConstantColor({1, 1, 1}), a.texture);
}

Ranged Combine(TextureNode::Op op, const Ranged& a, const Ranged& b) {
  using Op = TextureNode::Op;
  Ranged out;
  switch (op) {
    case Op::kAdd:
      if (a.Is(0)) return b;
      if (b.Is(0)) return a;
      out.low = a.low + b.low;
      out.high = a.high + b.high;
      break;
    case Op::kSubtract:
      if (b.Is(0)) return a;
      out.low = a.low - b.high;
      out.high = a.high - b.low;
      break;
    case Op::kMultiply:
      if (a.Is(1) || b.Is(0)) return b;
      if (b.Is(1) || a.Is(0)) return a;
      if (std::isfinite(a.low + a.high + b.low + b.high)) {
        out.low = std::min({a.low * b.low, a.low * b.high, a.high * b.low, a.high * b.high});
        out.high = std::max({a.low * b.low, a.low * b.high, a.high * b.low, a.high * b.high});
      }
      break;
    case Op::kDivide:
      if (b.Is(1)) return a;
      break;
    case Op::kPower:
      if (b.Is(1)) return a;
      if (a.low >= 0 && b.low > 0) {
        out.low = 0;
        if (a.high <= 1) out.high = 1;
      }
      break;
    case Op::kMin:
      if (a.high <= b.low) return a;
      if (b.high <= a.low) return b;
      out.low = std::min(a.low, b.low);
      out.high = std::min(a.high, b.high);
      break;
    case Op::kMax:
      if (a.low >= b.high) return a;
      if (b.low >= a.high) return b;
      out.low = std::max(a.low, b.low);
      out.high = std::max(a.high, b.high);
      break;
  }
  const bool swaps = op == Op::kAdd || op == Op::kMultiply || op == Op::kMin || op == Op::kMax;
  if (b.IsColor() && !a.IsColor()) {
    out.texture = swaps ? BinaryTexture(op, b.texture, a.texture)
                        : BinaryTexture(op, AsColor(a), b.texture);
  } else {
    out.texture = BinaryTexture(op, a.texture, b.texture);
  }
  return out;
}

// `texture` with what its nodes tell of its values. `known` holds the nodes done, because a graph
// reaches one by many paths.
Ranged RangeOf(const TexturePtr& texture, std::map<const TextureNode*, Ranged>* known) {
  if (const auto it = known->find(texture.get()); it != known->end()) return it->second;
  Ranged r;
  r.texture = texture;
  if (r.IsConstant()) {
    r = FromConstant(texture->value, r.IsColor());
  } else if (texture->unit_range ||
             (texture->kind == TextureNode::Kind::kImage && texture->image.unit_range)) {
    r.low = 0;
    r.high = 1;
  } else if (texture->kind == TextureNode::Kind::kBinary) {
    const Ranged result = Combine(texture->op, RangeOf(texture->inputs[0], known),
                                  RangeOf(texture->inputs[1], known));
    r.low = result.low;
    r.high = result.high;
  } else if (texture->kind == TextureNode::Kind::kChannel ||
             texture->kind == TextureNode::Kind::kLuminance) {
    const Ranged color = RangeOf(texture->inputs[0], known);
    r.low = color.low;
    r.high = color.high;
  }
  return known->emplace(texture.get(), r).first->second;
}

Ranged RangeOf(const TexturePtr& texture) {
  std::map<const TextureNode*, Ranged> known;
  return RangeOf(texture, &known);
}

Ranged Number(double v) { return FromConstant({v, v, v}, false); }

Ranged Lerp(const Ranged& a, const Ranged& b, const Ranged& t) {
  if (t.Is(0)) return a;
  if (t.Is(1)) return b;
  if (a.Is(0) && b.Is(1)) return t;
  if (a.Is(1) && b.Is(0)) return Combine(TextureNode::Op::kSubtract, a, t);
  if (t.IsColor()) {
    // The amount of a mix is one number, so each channel is computed.
    const Ranged range = a.IsConstant() && b.IsConstant()
                             ? FromConstant({b.texture->value[0] - a.texture->value[0],
                                             b.texture->value[1] - a.texture->value[1],
                                             b.texture->value[2] - a.texture->value[2]},
                                            a.IsColor() || b.IsColor())
                             : Combine(TextureNode::Op::kSubtract, b, a);
    return Combine(TextureNode::Op::kAdd, Combine(TextureNode::Op::kMultiply, t, range), a);
  }
  Ranged out;
  const bool color = a.IsColor() || b.IsColor();
  out.texture = usd_scene_import::MixTexture(color ? AsColor(a) : a.texture,
                                             color ? AsColor(b) : b.texture, t.texture);
  if (t.low >= 0 && t.high <= 1) {
    out.low = std::min(a.low, b.low);
    out.high = std::max(a.high, b.high);
  }
  return out;
}

}  // namespace

TexturePtr HsvTexture(const TexturePtr& color, const HsvAdjust& adjust) {
  using Op = TextureNode::Op;
  const Ranged x = RangeOf(color);
  if (!x.IsColor() || adjust.saturation == 1)
    return Combine(Op::kMultiply, x, Number(adjust.value)).texture;
  Ranged channel[3];
  for (int i = 0; i < 3; ++i) {
    channel[i] = x;
    channel[i].texture = usd_scene_import::ChannelTexture(color, i);
  }
  const Ranged brightest =
      Combine(Op::kMax, Combine(Op::kMax, channel[0], channel[1]), channel[2]);
  const Ranged kept = Combine(Op::kMultiply, x, Number(adjust.saturation * adjust.value));
  const Ranged gray =
      Combine(Op::kMultiply, brightest, Number((1 - adjust.saturation) * adjust.value));
  if (adjust.saturation == 0) return AsColor(gray);
  const Ranged sum = Combine(Op::kAdd, kept, gray);
  return adjust.saturation > 1 ? Combine(Op::kMax, sum, Number(0)).texture : sum.texture;
}

TexturePtr OverlayTexture(const TexturePtr& base, const TexturePtr& over, double amount) {
  using Op = TextureNode::Op;
  const Ranged a = RangeOf(base), b = RangeOf(over);
  // a (1 - t + 2 t b) + max(2 a - 1, 0) (t - 2 t b): both halves of the blend without a choice.
  const Ranged twice = Combine(Op::kMultiply, b, Number(2 * amount));
  const Ranged dark = Combine(Op::kMultiply, a, Combine(Op::kAdd, twice, Number(1 - amount)));
  const Ranged above = Combine(
      Op::kMax, Combine(Op::kSubtract, Combine(Op::kMultiply, a, Number(2)), Number(1)), Number(0));
  const Ranged light =
      Combine(Op::kMultiply, above, Combine(Op::kSubtract, Number(amount), twice));
  const TexturePtr sum = Combine(Op::kAdd, dark, light).texture;
  if (a.low < 0 || a.high > 1 || b.low < 0 || b.high > 1 || amount > 1) return sum;
  auto bounded = std::make_shared<TextureNode>(*sum);
  bounded->unit_range = true;
  return bounded;
}

TexturePtr UnitRangeTexture(const TexturePtr& texture) {
  using Op = TextureNode::Op;
  return Combine(Op::kMin, Combine(Op::kMax, RangeOf(texture), Number(0)), Number(1)).texture;
}

TexturePtr MathExpression::ToTexture(const std::vector<TexturePtr>& in, std::string* error) const {
  using Node = TextureNode::Op;
  std::vector<Ranged> values;
  values.reserve(steps_.size());
  auto fail = [&](const char* message) {
    *error = message;
    return nullptr;
  };
  // An operation the graph lacks only matters where the result needs it.
  std::vector<char> needed(steps_.size(), 0);
  needed.back() = 1;
  for (size_t i = steps_.size(); i-- > 0;)
    if (needed[i])
      for (int a : steps_[i].args)
        if (a >= 0) needed[static_cast<size_t>(a)] = 1;

  for (size_t at = 0; at < steps_.size(); ++at) {
    const Step& s = steps_[at];
    if (!needed[at]) {
      values.push_back(FromConstant({0, 0, 0}, false));
      continue;
    }
    if (s.op == Op::kInput) {
      values.push_back(RangeOf(in[static_cast<size_t>(s.index)]));
      continue;
    }
    Ranged a[3];
    Vec3 constant[3]{};
    bool constants = true, color = s.op == Op::kRgb;
    for (int i = 0; i < 3; ++i) {
      if (s.args[i] < 0) continue;
      a[i] = values[static_cast<size_t>(s.args[i])];
      constants = constants && a[i].IsConstant();
      color = color || a[i].IsColor();
      const Vec3& v = a[i].texture->value;
      constant[i] = a[i].IsColor() ? v : Vec3{v[0], v[0], v[0]};
    }
    if (constants) {
      values.push_back(FromConstant(Apply(s, constant), color));
      continue;
    }
    switch (s.op) {
      case Op::kAdd: values.push_back(Combine(Node::kAdd, a[0], a[1])); break;
      case Op::kSubtract: values.push_back(Combine(Node::kSubtract, a[0], a[1])); break;
      case Op::kMultiply: values.push_back(Combine(Node::kMultiply, a[0], a[1])); break;
      case Op::kDivide: values.push_back(Combine(Node::kDivide, a[0], a[1])); break;
      case Op::kMin: values.push_back(Combine(Node::kMin, a[0], a[1])); break;
      case Op::kMax: values.push_back(Combine(Node::kMax, a[0], a[1])); break;
      case Op::kLerp: values.push_back(Lerp(a[0], a[1], a[2])); break;
      case Op::kLess:
      case Op::kLessEqual: {
        const bool strict = s.op == Op::kLess;
        if (strict ? a[0].high < a[1].low : a[0].high <= a[1].low)
          values.push_back(FromConstant({1, 1, 1}, false));
        else if (strict ? a[0].low >= a[1].high : a[0].low > a[1].high)
          values.push_back(FromConstant({0, 0, 0}, false));
        else
          return fail("it compares a texture");
        break;
      }
      case Op::kSelect:
        if (!a[0].IsConstant() || a[0].low != a[0].high) return fail("it compares a texture");
        values.push_back(a[0].low != 0 ? a[1] : a[2]);
        break;
      case Op::kUnary: {
        const std::string_view name = kUnary[s.index].name;
        if (name == "abs")
          values.push_back(Combine(
              Node::kMax, a[0],
              Combine(Node::kSubtract, FromConstant({0, 0, 0}, false), a[0])));
        else if (name == "sqrt")
          values.push_back(Combine(Node::kPower, a[0], FromConstant({0.5, 0, 0}, false)));
        else if (name == "rcp")
          values.push_back(Combine(Node::kDivide, FromConstant({1, 1, 1}, false), a[0]));
        else
          return fail("it applies a function to a texture that is not imported");
        break;
      }
      case Op::kChannel:
      case Op::kLuminance: {
        Ranged r = a[0];  // a number is its own channel
        if (r.IsColor())
          r.texture = s.op == Op::kChannel
                          ? usd_scene_import::ChannelTexture(a[0].texture, s.index)
                          : usd_scene_import::LuminanceTexture(a[0].texture);
        values.push_back(std::move(r));
        break;
      }
      case Op::kBinary:
        if (s.index != kPow)
          return fail("it applies a function to a texture that is not imported");
        values.push_back(Combine(Node::kPower, a[0], a[1]));
        break;
      default:
        return fail("it rearranges the channels of a texture");
    }
  }
  return values.back().texture;
}

}  // namespace usd_mitsuba

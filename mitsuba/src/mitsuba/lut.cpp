// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0

#include "mitsuba/lut.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <pxr/imaging/hio/image.h>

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

// About four steps of an 8-bit sRGB image.
constexpr double kCloseFit = 0.015;
constexpr double kMinDenominator = 0.05;
constexpr int kRefinements = 12;
constexpr int kMaxTableSize = 65536;

double Encode(double v) {
  v = std::max(v, 0.0);
  return v <= 0.0031308 ? 12.92 * v : 1.055 * std::pow(v, 1 / 2.4) - 0.055;
}

// The precision of a half, in which a renderer may keep a constant.
double ToHalfPrecision(double v) {
  int exponent = 0;
  const double mantissa = std::frexp(v, &exponent);
  return std::ldexp(std::round(mantissa * 2048) / 2048, exponent);
}

double Polynomial(const std::vector<double>& c, double x) {
  double out = 0;
  for (size_t i = c.size(); i-- > 0;) out = out * x + c[i];
  return out;
}

// Least squares by Householder reflections. `a` has a row per equation, its right side last.
bool Solve(std::vector<std::vector<double>> a, std::vector<double>* x) {
  const size_t rows = a.size(), n = a[0].size() - 1;
  for (size_t k = 0; k < n; ++k) {
    double length = 0;
    for (size_t i = k; i < rows; ++i) length += a[i][k] * a[i][k];
    length = std::sqrt(length);
    if (!(length > 1e-10)) return false;
    if (a[k][k] > 0) length = -length;
    std::vector<double> v(rows, 0);
    for (size_t i = k; i < rows; ++i) v[i] = a[i][k];
    v[k] -= length;
    double norm = 0;
    for (size_t i = k; i < rows; ++i) norm += v[i] * v[i];
    for (size_t j = k; j <= n; ++j) {
      double dot = 0;
      for (size_t i = k; i < rows; ++i) dot += v[i] * a[i][j];
      for (size_t i = k; i < rows; ++i) a[i][j] -= 2 * dot / norm * v[i];
    }
  }
  x->assign(n, 0);
  for (size_t k = n; k-- > 0;) {
    double sum = a[k][n];
    for (size_t j = k + 1; j < n; ++j) sum -= a[k][j] * (*x)[j];
    (*x)[k] = sum / a[k][k];
  }
  return true;
}

// One channel's ratio of polynomials of degree `up` and `down`. Each step divides the equations by
// the last denominator, so that their residual becomes that of the ratio (Sanathanan and Koerner,
// "Transfer function synthesis as a ratio of two complex polynomials", 1963). Gives the error.
double FitChannel(const std::vector<double>& y, int up, int down, std::vector<double>* numerator,
                  std::vector<double>* denominator) {
  const size_t count = y.size();
  const bool from_zero = std::fabs(y[0]) < 1e-3;
  const size_t first = from_zero ? 1 : 0, terms = static_cast<size_t>(up) + 1 - first;
  double best = std::numeric_limits<double>::infinity();
  std::vector<double> q{1};
  for (int step = 0; step < (down ? kRefinements : 1); ++step) {
    std::vector<std::vector<double>> a(count);
    for (size_t i = 0; i < count; ++i) {
      const double x = static_cast<double>(i) / (count - 1);
      // Dark values weigh more, as they do to the eye, and the ends most: a white stays white.
      const double ends = i == 0 || i + 1 == count ? 20 : 1;
      const double w = ends / std::pow(std::max(y[i], 0.0) + 0.03, 0.6) / Polynomial(q, x);
      for (int k = static_cast<int>(first); k <= up; ++k) a[i].push_back(w * std::pow(x, k));
      for (int k = 1; k <= down; ++k) a[i].push_back(-w * y[i] * std::pow(x, k));
      a[i].push_back(w * y[i]);
    }
    std::vector<double> c;
    if (!Solve(std::move(a), &c)) break;
    for (double& v : c) v = ToHalfPrecision(v);
    std::vector<double> p(first, 0.0);
    p.insert(p.end(), c.begin(), c.begin() + static_cast<std::ptrdiff_t>(terms));
    q.assign(1, 1.0);
    q.insert(q.end(), c.begin() + static_cast<std::ptrdiff_t>(terms), c.end());
    double error = 0;
    bool positive = true;
    for (size_t i = 0; i < count; ++i) {
      const double x = static_cast<double>(i) / (count - 1), divisor = Polynomial(q, x);
      positive = positive && divisor >= kMinDenominator;
      error = std::max(error, std::fabs(Encode(Polynomial(p, x) / divisor) - Encode(y[i])));
    }
    if (!positive) break;
    if (error < best) {
      best = error;
      *numerator = p;
      *denominator = q;
    }
  }
  return best;
}

bool InUnitRange(const LutTable& table) {
  return std::all_of(table.entries.begin(), table.entries.end(), [](const Vec3& v) {
    return std::min({v[0], v[1], v[2]}) >= 0 && std::max({v[0], v[1], v[2]}) <= 1;
  });
}

}  // namespace

Vec3 LutTable::Lookup(const Vec3& t, bool nearest) const {
  Vec3 out{};
  const double last = static_cast<double>(entries.size()) - 1;
  for (size_t c = 0; c < 3; ++c) {
    const double at = (std::isfinite(t[c]) ? std::clamp(t[c], 0.0, 1.0) : 0.0) * last;
    const double low = nearest ? std::round(at) : std::floor(at);
    const double high = std::min(low + 1, last), blend = nearest ? 0 : at - low;
    out[c] = entries[static_cast<size_t>(low)][c] * (1 - blend) +
             entries[static_cast<size_t>(high)][c] * blend;
  }
  return out;
}

bool ReadLutTable(const std::string& path, LutTable* table, std::string* error) {
  const pxr::HioImageSharedPtr image = pxr::HioImage::OpenForReading(path);
  if (!image) {
    *error = "it is not an image that can be read";
    return false;
  }
  const pxr::HioFormat format = image->GetFormat();
  const pxr::HioType type = pxr::HioGetHioType(format);
  const size_t channels = static_cast<size_t>(pxr::HioGetComponentCount(format));
  const int width = image->GetWidth(), height = image->GetHeight();
  const bool bytes = type == pxr::HioTypeUnsignedByte || type == pxr::HioTypeUnsignedByteSRGB;
  if ((!bytes && type != pxr::HioTypeFloat && type != pxr::HioTypeHalfFloat) || width < 2 ||
      width > kMaxTableSize || height < 1 || height > 16) {
    *error = "it is not a table of colors or numbers";
    return false;
  }
  pxr::HioImage::StorageSpec spec;
  spec.width = width;
  spec.height = height;
  spec.depth = 1;
  spec.format = bytes ? format
                      : pxr::HioGetFormat(static_cast<uint32_t>(channels), pxr::HioTypeFloat, false);
  const size_t values = static_cast<size_t>(width) * static_cast<size_t>(height) * channels;
  std::vector<float> floats(values);
  std::vector<unsigned char> raw(bytes ? values : 0);
  spec.data = bytes ? static_cast<void*>(raw.data()) : static_cast<void*>(floats.data());
  if (!image->Read(spec)) {
    *error = "its values cannot be read";
    return false;
  }
  table->srgb = bytes && image->IsColorSpaceSRGB();
  for (size_t i = 0; i < raw.size(); ++i) floats[i] = static_cast<float>(raw[i]) / 255.0f;
  table->entries.clear();
  table->color = false;
  for (size_t i = 0; i < static_cast<size_t>(width); ++i) {
    Vec3 v{};
    for (size_t c = 0; c < 3; ++c) v[c] = floats[i * channels + (channels >= 3 ? c : 0)];
    if (table->srgb) v = usd_scene_import::SrgbToLinear(v);
    for (double x : v)
      if (!std::isfinite(x)) {
        *error = "it holds a value that is not a number";
        return false;
      }
    table->color = table->color || v[0] != v[1] || v[1] != v[2];
    table->entries.push_back(v);
  }
  return true;
}

Vec3 LutFit::Evaluate(double x) const {
  Vec3 out{};
  for (size_t c = 0; c < 3; ++c) {
    double p = 0, q = 0;
    for (size_t i = numerator.size(); i-- > 0;) p = p * x + numerator[i][c];
    for (size_t i = denominator.size(); i-- > 0;) q = q * x + denominator[i][c];
    out[c] = p / q;
  }
  return out;
}

LutFit FitLut(const LutTable& table, double max_error) {
  LutFit best;
  best.error = std::numeric_limits<double>::infinity();
  const size_t channels = table.color ? 3 : 1;
  // The degrees above and below, in the order of their cost.
  constexpr int kDegrees[][2] = {{1, 0}, {1, 1}, {2, 1}, {2, 2}, {3, 2}, {3, 3}};
  for (const auto& degrees : kDegrees) {
    LutFit fit;
    fit.numerator.assign(static_cast<size_t>(degrees[0]) + 1, Vec3{});
    fit.denominator.assign(static_cast<size_t>(degrees[1]) + 1, Vec3{});
    for (size_t c = 0; c < channels; ++c) {
      std::vector<double> y, p, q;
      for (const Vec3& entry : table.entries) y.push_back(entry[c]);
      fit.error = std::max(fit.error, FitChannel(y, degrees[0], degrees[1], &p, &q));
      for (size_t to = c; to < (table.color ? c + 1 : 3); ++to) {
        for (size_t i = 0; i < p.size(); ++i) fit.numerator[i][to] = p[i];
        for (size_t i = 0; i < q.size(); ++i) fit.denominator[i][to] = q[i];
      }
    }
    if (fit.error < best.error) best = fit;
    if (best.error <= std::min(kCloseFit, max_error)) break;
  }
  return best;
}

TexturePtr LutTexture(const LutFit& fit, const LutTable& table, const TexturePtr& x) {
  using Op = TextureNode::Op;
  const auto all = [](const Vec3& v, double value) {
    return v[0] == value && v[1] == value && v[2] == value;
  };
  const bool color = table.color || x->type == ValueType::kColor;
  const auto constant = [&](const Vec3& v) {
    return table.color ? ConstantColor(v) : ConstantFloat(v[0]);
  };
  const TexturePtr in = color && x->type != ValueType::kColor
                            ? BinaryTexture(Op::kMultiply, ConstantColor({1, 1, 1}), x)
                            : x;
  // Horner's rule.
  const auto polynomial = [&](const std::vector<Vec3>& c) {
    TexturePtr out = all(c.back(), 1) ? in : BinaryTexture(Op::kMultiply, in, constant(c.back()));
    for (size_t i = c.size() - 1; i-- > 0;) {
      if (!all(c[i], 0)) out = BinaryTexture(Op::kAdd, out, constant(c[i]));
      if (i > 0) out = BinaryTexture(Op::kMultiply, out, in);
    }
    return out;
  };
  TexturePtr out = polynomial(fit.numerator);
  if (fit.denominator.size() > 1)
    out = BinaryTexture(Op::kDivide, out, polynomial(fit.denominator));
  if (out == x) return out;
  // Its own values are those of the table, give or take the fit's error.
  auto bounded = std::make_shared<TextureNode>(*out);
  bounded->unit_range = InUnitRange(table);
  return bounded;
}

TexturePtr LutImage(usd_scene_import::ImageSource image, const LutTable& table, bool nearest,
                    const TexturePtr& x) {
  using Op = TextureNode::Op;
  using usd_scene_import::ImageChannels;
  image.wrap_u = image.wrap_v = "clamp";
  image.closest = nearest;
  image.unit_range = InUnitRange(table);
  // A number looks up a color, and a color three numbers, which have no color space.
  if (table.srgb) image.color_space = "srgb_texture";
  else if (table.color && x->type != ValueType::kColor)
    image.color_space = usd_scene_import::kColorSpaceLinearRec709;
  const ImageChannels channels = table.color  ? ImageChannels::kColor
                                 : table.srgb ? ImageChannels::kFirstChannel
                                              : ImageChannels::kFloat;
  // From the center of the first entry to that of the last.
  const double count = static_cast<double>(table.entries.size());
  const TexturePtr at =
      BinaryTexture(Op::kAdd, BinaryTexture(Op::kMultiply, x, ConstantFloat((count - 1) / count)),
                    ConstantFloat(0.5 / count));
  if (x->type != ValueType::kColor) return usd_scene_import::TableTexture(image, channels, at);
  TexturePtr out[3];
  for (int c = 0; c < 3; ++c) {
    out[c] = usd_scene_import::TableTexture(image, channels, usd_scene_import::ChannelTexture(at, c));
    if (table.color) out[c] = usd_scene_import::ChannelTexture(out[c], c);
  }
  return usd_scene_import::CombineTexture(out[0], out[1], out[2]);
}

}  // namespace usd_mitsuba

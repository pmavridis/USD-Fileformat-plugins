// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// The tables of lut textures: fitted by formulas, and read from a scene.

#include <cmath>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include <pxr/imaging/hio/image.h>

#include "mitsuba/lut.h"
#include "mitsuba/parser.h"
#include "test_helpers.h"
#include "test_support.h"
#include "usd_scene_import/io/file_read.h"

using namespace usd_mitsuba;
using namespace usd_scene_import;

namespace {

LutTable Table(const std::function<Vec3(double)>& fn) {
  LutTable table;
  for (int i = 0; i < 256; ++i) {
    table.entries.push_back(fn(i / 255.0));
    const Vec3& v = table.entries.back();
    table.color = table.color || v[0] != v[1] || v[1] != v[2];
  }
  return table;
}

Vec3 Gray(double v) { return {v, v, v}; }

TexturePtr UnitImage(ImageChannels channels) {
  ImageSource image;
  image.file = "a.png";
  image.unit_range = true;
  return ImageTexture(image, channels);
}

// The value of a graph of arithmetic whose image has the value `x`.
Vec3 ValueAt(const TexturePtr& t, double x) {
  if (t->kind == TextureNode::Kind::kImage) return Gray(x);
  if (t->kind == TextureNode::Kind::kConstant)
    return t->type == ValueType::kColor ? t->value : Gray(t->value[0]);
  const Vec3 a = ValueAt(t->inputs[0], x), b = ValueAt(t->inputs[1], x);
  Vec3 out{};
  for (size_t i = 0; i < 3; ++i) {
    switch (t->op) {
      case TextureNode::Op::kAdd: out[i] = a[i] + b[i]; break;
      case TextureNode::Op::kMultiply: out[i] = a[i] * b[i]; break;
      case TextureNode::Op::kDivide: out[i] = a[i] / b[i]; break;
      default: out[i] = NAN;
    }
  }
  return out;
}

bool IsImage(const TexturePtr& t) { return t && t->kind == TextureNode::Kind::kImage; }

}  // namespace

TEST(LutsAreFittedByTheCheapestFormula) {
  // A straight line needs no denominator, and the one that changes nothing no formula.
  LutFit fit = FitLut(Table([](double x) { return Gray(1 - x); }));
  CHECK_EQ(fit.denominator.size(), size_t(1));
  CHECK(fit.error < 1e-3);
  const LutTable same = Table([](double x) { return Gray(x); });
  CHECK(IsImage(LutTexture(FitLut(same), same, UnitImage(ImageChannels::kColor))));
  // x / (3 - 2 x) is one step up.
  fit = FitLut(Table([](double x) { return Gray(x / (3 - 2 * x)); }));
  CHECK_EQ(fit.numerator.size(), size_t(2));
  CHECK_EQ(fit.denominator.size(), size_t(2));
  CHECK(fit.error < 2e-3);
}

TEST(LutsOfPhotographicCurvesAreFittedClosely) {
  // A gamma, a lift and an S curve, and a white that stays white.
  const std::vector<std::function<double(double)>> curves = {
      [](double x) { return std::pow(x, 2.2); }, [](double x) { return std::pow(x, 0.6); },
      [](double x) { return x * x * (3 - 2 * x); }};
  for (const auto& curve : curves) {
    const LutFit fit = FitLut(Table([&](double x) { return Gray(curve(x)); }));
    CHECK(fit.error < 0.02);
    CHECK_NEAR(fit.Evaluate(1)[0], 1, 0.01);
  }
}

TEST(ALowerLimitAsksForACloserFormula) {
  const LutTable table = Table([](double x) { return Gray(std::pow(x, 2.2)); });
  const LutFit close = FitLut(table), closer = FitLut(table, 0.002);
  CHECK(closer.error < close.error);
  CHECK(closer.numerator.size() + closer.denominator.size() >
        close.numerator.size() + close.denominator.size());
}

TEST(LutTexturesComputeTheirFit) {
  const LutTable table =
      Table([](double x) { return Vec3{x * x, 0.1 + 0.5 * x, 0.8 - 0.6 * x}; });
  const LutFit fit = FitLut(table);
  // A number in and a color out.
  const TexturePtr t = LutTexture(fit, table, UnitImage(ImageChannels::kLuminance));
  CHECK(t && t->type == ValueType::kColor && t->unit_range);
  for (double x : {0.0, 0.3, 1.0})
    for (size_t c = 0; c < 3; ++c) CHECK_NEAR(ValueAt(t, x)[c], fit.Evaluate(x)[c], 1e-9);
}

TEST(LutImagesReadEachChannelAtItsTexel) {
  LutTable table = Table([](double x) { return Gray(x < 0.5 ? 0 : 1); });
  CHECK(FitLut(table).error > ParseOptions().lut_max_error);
  ImageSource file;
  file.file = "step.exr";
  // A color looks up each of its channels, and a number once.
  TexturePtr t = LutImage(file, table, false, UnitImage(ImageChannels::kColor));
  CHECK(t->kind == TextureNode::Kind::kCombine && t->inputs.size() == 3);
  t = t->inputs[1];
  CHECK(IsImage(t) && t->channels == ImageChannels::kFloat && t->image.wrap_u == "clamp");
  CHECK(t->inputs[0]->kind == TextureNode::Kind::kChannel && t->inputs[0]->channel == 1);
  t = LutImage(file, table, true, UnitImage(ImageChannels::kLuminance));
  CHECK(IsImage(t) && t->image.closest && t->image.unit_range);
  CHECK_NEAR(ValueAt(t->inputs[0], 0)[0], 0.5 / 256, 1e-12);
  CHECK_NEAR(ValueAt(t->inputs[0], 1)[0], 255.5 / 256, 1e-12);
  // A table of colors gives each channel its own, decoded as the entries are.
  table = Table([](double x) { return Vec3{x, 1 - x, 0}; });
  t = LutImage(file, table, false, UnitImage(ImageChannels::kLuminance));
  CHECK(t->channels == ImageChannels::kColor && t->image.color_space == "lin_rec709");
  t = LutImage(file, table, false, UnitImage(ImageChannels::kColor))->inputs[2];
  CHECK(t->kind == TextureNode::Kind::kChannel && t->inputs[0]->image.color_space.empty());
  table.srgb = true;
  t = LutImage(file, table, false, UnitImage(ImageChannels::kLuminance));
  CHECK(t->channels == ImageChannels::kColor && t->image.color_space == "srgb_texture");
  t = LutImage(file, table, false, UnitImage(ImageChannels::kColor))->inputs[2];
  CHECK(t->kind == TextureNode::Kind::kChannel && t->channel == 2);
}

TEST(LutLookupsBlendOrTakeTheNearestEntry) {
  LutTable table;
  table.entries = {Gray(0), Gray(1), Gray(3)};
  CHECK_NEAR(table.Lookup(Gray(0.75), false)[0], 2, 1e-12);
  CHECK_NEAR(table.Lookup(Gray(0.7), true)[0], 1, 1e-12);
  CHECK_NEAR(table.Lookup(Gray(7), false)[0], 3, 1e-12);
}

TEST(LutTexturesOfASceneAreMathImagesOrConstants) {
  namespace fs = std::filesystem;
  const fs::path folder = fs::temp_directory_path() / "gr_mitsuba_lut_test";
  fs::create_directories(folder);
  std::vector<float> values(256);
  for (size_t i = 0; i < values.size(); ++i) values[i] = std::pow(i / 255.0f, 2.0f);
  pxr::HioImage::StorageSpec spec;
  spec.width = 256;
  spec.height = spec.depth = 1;
  spec.format = pxr::HioFormatFloat32;
  spec.data = values.data();
  const auto write = [&](const char* name) {
    const pxr::HioImageSharedPtr image =
        pxr::HioImage::OpenForWriting((folder / name).generic_string());
    CHECK(image && image->Write(spec));
  };
  write("curve.exr");
  for (size_t i = 0; i < values.size(); ++i) values[i] = i < 128 ? 0.0f : 1.0f;
  write("step.exr");

  ParseOptions options;
  options.source_path = (folder / "scene.xml").generic_string();
  options.reader = [](const std::string& path, size_t max_bytes, std::string* bytes,
                      std::string* error) {
    return ReadLocalFile(path, max_bytes, bytes, error);
  };
  const auto base = [&](const std::string& input, const char* file, Problems* problems) {
    SceneDescription scene;
    const std::string text =
        "<scene version=\"3.0.0\"><sensor type=\"perspective\"/><shape type=\"cube\"><bsdf "
        "type=\"diffuse\"><texture name=\"reflectance\" type=\"lut\">" + input +
        "<string name=\"filename\" value=\"" + file + "\"/><boolean name=\"curve\" "
        "value=\"true\"/></texture></bsdf></shape></scene>";
    SurfaceValue value;
    if (ParseMitsubaScene(text, options, &scene, problems) && !scene.materials.empty())
      if (const SurfaceInput* in = scene.materials[0].surface.Find("base_color")) value = in->value;
    return value;
  };
  Problems problems;
  const std::string bitmap =
      "<texture name=\"input\" type=\"bitmap\"><string name=\"filename\" value=\"a.png\"/></texture>";
  SurfaceValue v = base(bitmap, "curve.exr", &problems);
  CHECK(v.texture && v.texture->type == ValueType::kColor);
  if (v.texture) CHECK_NEAR(ValueAt(v.texture, 0.5)[1], 0.25, 0.01);
  // No formula comes close to a step, so its table is read.
  v = base(bitmap, "step.exr", &problems);
  CHECK(v.texture && v.texture->kind == TextureNode::Kind::kCombine);
  if (v.texture) CHECK_EQ(v.texture->inputs[0]->image.file, std::string("step.exr"));
  v = base("<rgb name=\"input\" value=\"0.5 1 0\"/>", "curve.exr", &problems);
  CHECK(!v.texture);
  CHECK_NEAR(v.constant[0], 0.25, 1e-3);
  CHECK_NEAR(v.constant[1], 1, 1e-6);
  CHECK(!helpers::MessageContains(problems, "lut"));
  v = base(bitmap, "missing.exr", &problems);
  CHECK(helpers::MessageContains(problems, "the table of a lut texture cannot be read"));
  fs::remove_all(folder);
}

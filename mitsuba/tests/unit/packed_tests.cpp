// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// The .packed containers and the expressions of math textures.

#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "mitsuba/expression.h"
#include "mitsuba/packed.h"
#include "mitsuba/parser.h"
#include "test_helpers.h"
#include "test_support.h"

using namespace usd_mitsuba;
using namespace usd_scene_import;

namespace {

template <typename T>
void Put(std::string* out, T value) {
  out->append(reinterpret_cast<const char*>(&value), sizeof(value));
}

// An array as a container holds it, its LZ4 block all literals.
void PutArray(std::string* out, const std::string& bytes) {
  std::string block;
  block += static_cast<char>(bytes.size() < 15 ? bytes.size() << 4 : 15 << 4);
  if (bytes.size() >= 15) {
    size_t rest = bytes.size() - 15;
    for (; rest >= 255; rest -= 255) block += '\xff';
    block += static_cast<char>(rest);
  }
  block += bytes;
  Put<uint64_t>(out, bytes.size());
  Put<uint32_t>(out, 1u << 24);
  Put<uint32_t>(out, static_cast<uint32_t>(block.size()));
  *out += block;
}

// Two triangles over four vertices, with normals, texture coordinates and one attribute.
std::string MeshEntry(uint32_t last_index = 3, bool normals = true) {
  std::string e = "MESH";
  for (uint32_t v : {1u, normals ? 0x5u : 0x4u, 4u, 2u, 4u, 0u, 1u}) Put(&e, v);
  const std::string name = "vertex_wear";
  Put<uint32_t>(&e, static_cast<uint32_t>(name.size()));
  e += name;
  Put<uint8_t>(&e, 0);
  Put<uint8_t>(&e, 1);
  std::string vertices, faces, map, wear;
  for (int i = 0; i < 4; ++i) {
    const float x = static_cast<float>(i % 2), y = static_cast<float>(i / 2);
    for (float v : {x, y, 0.0f, 0.0f, 0.0f, 1.0f, x, 0.25f * y}) Put(&vertices, v);
    Put<uint32_t>(&map, static_cast<uint32_t>(i));
    Put(&wear, 0.5f * i);
  }
  for (uint32_t v : {0u, 1u, 2u, 0u, 1u, last_index, 2u, 0u}) Put(&faces, v);
  for (const std::string& a : {vertices, faces, map, wear}) PutArray(&e, a);
  return e;
}

std::string TextureEntry(uint8_t format, uint8_t srgb, uint32_t width, uint32_t height) {
  std::string e = "BTEX";
  Put<uint32_t>(&e, 1);
  for (uint8_t v : {format, srgb, uint8_t(1), uint8_t(4)}) Put(&e, v);
  Put(&e, width);
  Put(&e, height);
  std::string blocks((width + 3) / 4 * ((height + 3) / 4) * (format == 4 ? 8 : 16), '\0');
  for (size_t i = 0; i < blocks.size(); ++i) blocks[i] = static_cast<char>(i);
  PutArray(&e, blocks);
  return e;
}

FileBytes Container(const std::vector<std::pair<std::string, std::string>>& entries) {
  std::string data = "MIPACKED", names, table;
  Put<uint16_t>(&data, 1);
  Put<uint16_t>(&data, static_cast<uint16_t>(entries.size()));
  Put<uint32_t>(&data, 0);
  size_t at = 24;
  for (const auto& [name, bytes] : entries) {
    Put<uint64_t>(&table, at);
    Put<uint64_t>(&table, bytes.size());
    Put<uint32_t>(&table, static_cast<uint32_t>(names.size()));
    Put<uint32_t>(&table, static_cast<uint32_t>(name.size()));
    names += name;
    at += bytes.size();
  }
  Put<uint64_t>(&data, at);
  for (const auto& entry : entries) data += entry.second;
  data += table + names;
  const auto held = std::make_shared<const std::string>(std::move(data));
  return {std::shared_ptr<const char>(held, held->data()), held->size()};
}

template <typename T>
T At(const std::string& bytes, size_t offset) {
  T value{};
  if (offset + sizeof(T) <= bytes.size()) std::memcpy(&value, bytes.data() + offset, sizeof(T));
  return value;
}

TexturePtr UnitImage(ImageChannels channels) {
  ImageSource image;
  image.file = "a.png";
  image.unit_range = true;
  return ImageTexture(image, channels);
}

}  // namespace

TEST(PackedEntriesAreFoundByNameAndByIndex) {
  std::string error;
  const auto file = PackedFile::Open(Container({{"a/b", "first"}, {"", "second"}}), &error);
  CHECK(file != nullptr);
  if (!file) return;
  CHECK_EQ(file->Count(), size_t(2));
  CHECK_EQ(file->Find("a/b"), size_t(0));
  CHECK_EQ(file->Find("missing"), size_t(2));
  CHECK_EQ(std::string(file->Entry(1)), std::string("second"));
  CHECK_EQ(file->Name(1), std::string("@1"));
}

TEST(PackedContainersThatReachPastTheFileAreRefused) {
  std::string error;
  FileBytes bytes = Container({{"a", "first"}});
  for (size_t size : {size_t(0), size_t(10), size_t(23), bytes.size - 1}) {
    FileBytes part = bytes;
    part.size = size;
    CHECK(PackedFile::Open(part, &error) == nullptr);
    CHECK(!error.empty());
  }
}

TEST(PackedMeshesKeepTheirValuesPerVertex) {
  MeshData mesh;
  bool flat = true;
  std::string error;
  CHECK(ReadPackedMesh(MeshEntry(), &mesh, &flat, &error));
  CHECK(!flat);
  CHECK(mesh.values_per_vertex);
  CHECK_EQ(mesh.points.size(), size_t(4));
  CHECK_EQ(mesh.normals.size(), size_t(4));
  CHECK_EQ(mesh.face_vertex_indices.size(), size_t(6));
  CHECK_NEAR(mesh.uvs[3][1], 0.25, 0);
  CHECK_EQ(mesh.attributes.size(), size_t(1));
  if (!mesh.attributes.empty()) {
    CHECK_EQ(mesh.attributes[0].name, std::string("wear"));
    CHECK_NEAR(mesh.attributes[0].values[3], 1.5, 0);
  }
  mesh.ExpandValuesToCorners();
  CHECK_EQ(mesh.uvs.size(), size_t(6));
  CHECK_NEAR(mesh.attributes[0].values[4], 1.5, 0);
}

TEST(PackedMeshesThatAreCutOrIndexPastTheirVerticesAreRefused) {
  MeshData mesh;
  bool flat = false;
  std::string error;
  const std::string entry = MeshEntry();
  for (size_t size = 0; size < entry.size(); size += 7)
    CHECK(!ReadPackedMesh(std::string_view(entry).substr(0, size), &mesh, &flat, &error));
  CHECK(!ReadPackedMesh(MeshEntry(4), &mesh, &flat, &error));
}

TEST(AMirrorTurnsTheComputedNormalsOfAPackedMesh) {
  helpers::MemoryFiles files;
  files.files["d/quad.obj"] =
      "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 1 0\nvt 0 0\nvt 1 0\nvt 0 0.25\nvt 1 0.25\n"
      "f 1/1 2/2 3/3\nf 2/2 4/4 3/3\n";
  // Whether the normal map of a mirrored shape has its green axis reversed.
  auto flips = [&](const std::string& shape, const std::string& entry) -> bool {
    ParseOptions options = files.Options();
    options.mapper = [&](const std::string&, FileBytes* bytes, std::string*) {
      *bytes = Container({{"quad", entry}});
      return true;
    };
    SceneDescription scene;
    Problems problems;
    CHECK(ParseMitsubaScene(
        "<scene version=\"3.0.0\">" + shape +
            "<boolean name=\"flip_tex_coords\" value=\"true\"/>"
            "<transform name=\"to_world\"><scale x=\"-1\"/></transform>"
            "<bsdf type=\"normalmap\"><texture name=\"normalmap\" type=\"bitmap\">"
            "<string name=\"filename\" value=\"n.png\"/><boolean name=\"raw\" value=\"true\"/>"
            "</texture><bsdf type=\"diffuse\"/></bsdf></shape></scene>",
        options, &scene, &problems));
    CHECK_EQ(scene.shapes.size(), size_t(1));
    for (const auto& material : scene.materials)
      if (const SurfaceInput* normal = material.surface.Find("geometry_normal"))
        return normal->value.texture->flip_bitangent;
    CHECK(false);
    return false;
  };
  const std::string packed =
      "<shape type=\"packed\"><string name=\"filename\" value=\"m.packed\"/>";
  const bool obj = flips(
      "<shape type=\"obj\"><string name=\"filename\" value=\"quad.obj\"/>", MeshEntry());
  CHECK_EQ(flips(packed, MeshEntry(3, false)), obj);
  CHECK_EQ(flips(packed, MeshEntry()), !obj);
}

TEST(PackedTexturesKeepTheirBlocksInAKtx2File) {
  std::string ktx2, error;
  CHECK(PackedTextureToKtx2(TextureEntry(7, 1, 10, 6), &ktx2, &error));
  CHECK_EQ(ktx2.substr(1, 6), std::string("KTX 20"));
  CHECK_EQ(At<uint32_t>(ktx2, 12), 146u);  // VK_FORMAT_BC7_SRGB_BLOCK
  CHECK_EQ(At<uint32_t>(ktx2, 20), 10u);
  CHECK_EQ(At<uint32_t>(ktx2, 24), 6u);
  const uint64_t offset = At<uint64_t>(ktx2, 80), size = At<uint64_t>(ktx2, 88);
  CHECK_EQ(offset % 16, uint64_t(0));
  CHECK_EQ(size, uint64_t(3 * 2 * 16));
  CHECK_EQ(ktx2.size(), size_t(offset + size));
  CHECK_EQ(At<uint8_t>(ktx2, size_t(offset) + 17), uint8_t(17));
  CHECK(ktx2.find("KTXorientation") != std::string::npos);
  CHECK(PackedTextureToKtx2(TextureEntry(4, 0, 4, 4), &ktx2, &error));
  CHECK_EQ(At<uint32_t>(ktx2, 12), 139u);
  CHECK(!PackedTextureToKtx2(TextureEntry(6, 0, 4, 4), &ktx2, &error));
  const std::string cut = TextureEntry(5, 0, 8, 8);
  CHECK(!PackedTextureToKtx2(cut.substr(0, cut.size() - 3), &ktx2, &error));
  // A header alone that asks for 4 GB, whose block would be read next.
  std::string claim = TextureEntry(7, 1, 4, 4).substr(0, 12);
  for (uint32_t side : {65536u, 65536u}) Put(&claim, side);
  Put<uint64_t>(&claim, uint64_t(1) << 32);
  CHECK(!PackedTextureToKtx2(claim, &ktx2, &error));
}

TEST(PackedCurvesKeepTheirPointsAndDiameters) {
  const auto entry = [](uint32_t middle, float radius) {
    std::string e = "CURV", first, points;
    for (uint32_t v : {1u, 2u, 5u}) Put(&e, v);
    for (uint32_t v : {0u, middle, 5u}) Put(&first, v);
    for (int i = 0; i < 5; ++i)
      for (float v : {float(i), 0.0f, 1.0f, radius}) Put(&points, v);
    PutArray(&e, first);
    PutArray(&e, points);
    return e;
  };
  CurvesData curves;
  std::string error;
  CHECK(ReadPackedCurves(entry(2, 0.5f), &curves, &error));
  CHECK_EQ(curves.vertex_counts.size(), size_t(2));
  CHECK_EQ(curves.vertex_counts[1], 3);
  CHECK_EQ(curves.points.size(), size_t(5));
  CHECK_NEAR(curves.points[4][0], 4, 0);
  CHECK_NEAR(curves.widths[0], 1, 0);
  for (const std::string& bad : {entry(6, 0.5f), entry(2, -1.0f), entry(2, 0.5f).substr(0, 40)}) {
    CurvesData none;
    CHECK(!ReadPackedCurves(bad, &none, &error));
  }
}

TEST(ADisplacedShapeIsItsMeshWithADisplacement) {
  ParseOptions options;
  options.source_path = "scene/scene.xml";
  options.mapper = [](const std::string&, FileBytes* bytes, std::string*) {
    *bytes = Container({{"quad", MeshEntry()}});
    return true;
  };
  SceneDescription scene;
  Problems problems;
  CHECK(ParseMitsubaScene(
      "<scene version=\"3.0.0\"><sensor type=\"perspective\"/><bsdf type=\"diffuse\" id=\"wall\"/>"
      "<shape type=\"displace\"><shape type=\"packed\" name=\"mesh\"><string name=\"filename\" "
      "value=\"m.packed\"/><transform name=\"to_world\"><translate x=\"1\"/></transform></shape>"
      "<texture type=\"bitmap\" name=\"height\"><string name=\"filename\" value=\"h.png\"/></texture>"
      "<float name=\"scale\" value=\"2\"/><float name=\"midlevel\" value=\"0.5\"/>"
      "<ref name=\"bsdf\" id=\"wall\"/><transform name=\"to_world\"><scale value=\"3\"/></transform>"
      "</shape></scene>",
      options, &scene, &problems));
  CHECK_EQ(scene.shapes.size(), size_t(1));
  if (scene.shapes.size() != 1) return;
  const ShapeDesc& s = scene.shapes[0];
  CHECK_EQ(s.mesh.points.size(), size_t(4));
  CHECK_NEAR(s.local[12], 3, 1e-12);  // the mesh's own transform, then the shape's
  CHECK(s.material >= 0);
  if (s.material < 0) return;
  const SurfaceSpec& surface = scene.materials[static_cast<size_t>(s.material)].surface;
  CHECK(surface.displacement && surface.displacement->op == TextureNode::Op::kSubtract);
  CHECK_NEAR(surface.displacement_scale, 2, 0);
}

TEST(MathExpressionsFollowCsPrecedence) {
  std::string error;
  auto value = [&](const char* text, const Vec3& in = {0.5, 0.25, 1}) {
    MathExpression e;
    CHECK(e.Parse(text, &error));
    return e.Evaluate({in, in});
  };
  CHECK_NEAR(value("1 + 2 * 3 - 4 / 2")[0], 5, 0);
  CHECK_NEAR(value("-(1 + 1) * 2")[0], -4, 0);
  CHECK_NEAR(value("1 < 2 && 2 >= 3 || !0")[0], 1, 0);
  CHECK_NEAR(value("in[0] > 0.3 ? 1 : 2")[1], 2, 0);
  CHECK_NEAR(value("tmp[0] = in[0]; tmp[1] = tmp[0] * 2; tmp[1].b + tmp[0]")[1], 2.25, 0);
  CHECK_NEAR(value("lerp(1, 3, 0.25) + clip(7, 0, 1) + pow(2, 3)")[0], 10.5, 1e-12);
  CHECK_NEAR(value("rgb(1, 2, 3)")[2], 3, 0);
  const Vec3 back = value("hsv_to_rgb(rgb_to_hsv(in[0]))");
  CHECK_NEAR(back[0], 0.5, 1e-12);
  CHECK_NEAR(back[1], 0.25, 1e-12);
  const Vec3 hsl = value("hsl_to_rgb(rgb_to_hsl(in[0]))");
  CHECK_NEAR(hsl[1], 0.25, 1e-12);
}

TEST(MathExpressionsThatAreMalformedAreErrors) {
  for (const char* text : {"", "1 +", "in[0", "tmp[0]", "tmp[0] = 1; tmp[0] = 2; 1", "foo(1)", "min(1)",
                           "1 2", "in[0].x", "in[-1]"}) {
    MathExpression e;
    std::string error;
    CHECK(!e.Parse(text, &error));
    CHECK(!error.empty());
  }
  MathExpression e;
  std::string error;
  CHECK(!e.Parse(std::string(5000, '('), &error));
}

TEST(MathTexturesAreSimplified) {
  std::string error;
  auto texture = [&](const char* text, ImageChannels channels) {
    MathExpression e;
    CHECK(e.Parse(text, &error));
    return e.ToTexture({UnitImage(channels)}, &error);
  };
  // Blender's Map Range as an exporter writes it: one minus the image.
  TexturePtr t = texture("lerp((1.0), (0.0), clip((in[0] - 0.0) * 1.0, 0, 1))",
                         ImageChannels::kLuminance);
  CHECK(t && t->kind == TextureNode::Kind::kBinary && t->op == TextureNode::Op::kSubtract);
  CHECK(t && t->inputs[1]->kind == TextureNode::Kind::kImage);
  t = texture("in[0] >= 0 ? pow(in[0], 0.16) : 0.0", ImageChannels::kColor);
  CHECK(t && t->op == TextureNode::Op::kPower);
  t = texture("tmp[0] = clip((1.5), 0, 1); lerp(in[0], rgb(0.1, 0.2, 0.3), tmp[0])",
              ImageChannels::kColor);
  CHECK(t && t->kind == TextureNode::Kind::kConstant && t->value[1] == 0.2);
  t = texture("tmp[0] = clip((0.5), 0, 1); lerp(in[0], (0.8), tmp[0])", ImageChannels::kColor);
  CHECK(t && t->kind == TextureNode::Kind::kMix && t->type == ValueType::kColor);
  CHECK(!texture("in[0] > 0.5 ? 1 : 0", ImageChannels::kLuminance));
  CHECK(!texture("sin(in[0])", ImageChannels::kLuminance));
}

TEST(MathExpressionsAreRecognisedByWhatTheyCompute) {
  MathExpression e;
  std::string error;
  double strength = 0;
  CHECK(e.Parse("tmp[0] = in[0] * 2 - 1; tmp[1] = max((0.25), 0); rgb(tmp[0].r * tmp[1], tmp[0].g "
                "* tmp[1], 1 + tmp[1] * (tmp[0].b - 1)) * 0.5 + 0.5",
                &error));
  CHECK(e.IsNormalStrength(&strength));
  CHECK_NEAR(strength, 0.25, 1e-9);
  CHECK(!e.IsInput());
  CHECK(e.Parse("tmp[0] = rgb_to_hsv(in[0]); tmp[1] = hsv_to_rgb(rgb(tmp[0].r + (0.5) + 0.5, "
                "clip(tmp[0].g * (1.0), 0, 1), tmp[0].b)); lerp(in[0], max(tmp[1], 0), (1.0))",
                &error));
  CHECK(e.IsInput());
  CHECK(!e.IsNormalStrength(&strength) || strength == 1);
}

TEST(MathExpressionsThatAdjustHueAndSaturationAreOneNode) {
  MathExpression e;
  std::string error;
  const auto parse = [&](const char* hue, const char* saturation, const char* value) {
    return e.Parse(std::string("tmp[0] = rgb_to_hsv(in[0]); tmp[1] = hsv_to_rgb(rgb(tmp[0].r + (") +
                       hue + ") + 0.5, clip(tmp[0].g * (" + saturation + "), 0, 1), tmp[0].b * (" +
                       value + "))); lerp(in[0], max(tmp[1], 0), (1.0))",
                   &error);
  };
  HsvAdjust adjust;
  CHECK(parse("0.5", "0.4", "0.5"));
  CHECK(e.IsHsvAdjust(&adjust));
  CHECK_NEAR(adjust.hue, 0, 0);
  CHECK_NEAR(adjust.saturation, 0.4, 1e-9);
  CHECK_NEAR(adjust.value, 0.5, 1e-9);
  CHECK(parse("0.6", "1.5", "1.0"));
  CHECK(e.IsHsvAdjust(&adjust));
  CHECK_NEAR(adjust.hue, 0.1, 1e-9);
  CHECK_NEAR(adjust.saturation, 1.5, 1e-9);
  CHECK(e.Parse("in[0] * rgb(1, 0.5, 1)", &error));
  CHECK(!e.IsHsvAdjust(&adjust));

  const TexturePtr image = UnitImage(ImageChannels::kColor);
  // No change is the image, and a value alone is a product.
  adjust = HsvAdjust{};
  CHECK(HsvTexture(image, adjust) == image);
  adjust.value = 0.5;
  TexturePtr t = HsvTexture(image, adjust);
  CHECK(t && t->kind == TextureNode::Kind::kBinary && t->op == TextureNode::Op::kMultiply);
  adjust.hue = 0.1;
  adjust.saturation = 0.4;
  t = HsvTexture(image, adjust);
  CHECK(t && t->kind == TextureNode::Kind::kHsvAdjust && t->unit_range);
  CHECK((t->value == usd_scene_import::Vec3{0.1, 0.4, 0.5}));
  // Only a raised saturation can leave the range.
  adjust.saturation = 2;
  t = HsvTexture(image, adjust);
  CHECK(t && t->op == TextureNode::Op::kMax);
}

TEST(NestedBlendsShareTheirInputs) {
  // Each reads its base twice, so following every path would not end.
  ImageSource file;
  file.file = "a.exr";
  const auto nested = [&] {
    const TexturePtr over = ImageTexture(file, ImageChannels::kColor);
    TexturePtr t = over;
    for (int i = 0; i < 40; ++i) t = OverlayTexture(t, over, 0.9);
    return t;
  };
  CHECK(SameTexture(nested(), nested()));
}

TEST(MathExpressionsThatOverlayTwoTexturesNeedNoChoice) {
  MathExpression e;
  std::string error;
  double amount = 0;
  CHECK(e.Parse("tmp[0] = clip((0.4), 0, 1); in[0] < 0.5 ? in[0] * (1 - tmp[0] + 2 * tmp[0] * in[1]) "
                ": 1 - (1 - tmp[0] + 2 * tmp[0] * (1 - in[1])) * (1 - in[0])",
                &error));
  CHECK(e.IsOverlay(&amount));
  CHECK_NEAR(amount, 0.4, 1e-9);
  const TexturePtr image = UnitImage(ImageChannels::kColor);
  const TexturePtr t = OverlayTexture(image, image, amount);
  CHECK(t && t->type == ValueType::kColor && t->unit_range);
  CHECK(e.Parse("in[0] * in[1]", &error));
  CHECK(!e.IsOverlay(&amount));
}

TEST(ABillboardLightKeepsThePeakAndThePowerOfItsProfile) {
  // A BC4 profile of one column: 1 over the first 48 of 192 rows, 45 degrees, and 0 after them.
  std::string entry = TextureEntry(4, 0, 1, 192);
  std::string blocks;
  for (int i = 0; i < 48; ++i) blocks += std::string(i < 12 ? "\xff\xff" : "\0\0", 2) + std::string(6, '\0');
  entry.resize(20);
  PutArray(&entry, blocks);
  ParseOptions options;
  options.source_path = "scene/scene.xml";
  options.mapper = [&](const std::string&, FileBytes* bytes, std::string*) {
    *bytes = Container({{"ies", entry}});
    return true;
  };
  SceneDescription scene;
  Problems problems;
  CHECK(ParseMitsubaScene(
      "<scene version=\"3.0.0\"><sensor type=\"perspective\"/><texture type=\"bitmap\" id=\"p\">"
      "<string name=\"filename\" value=\"t.packed\"/><string name=\"name\" value=\"ies\"/></texture>"
      "<shape type=\"billboard_light\"><float name=\"radius\" value=\"0.1\"/><rgb name=\"intensity\" "
      "value=\"5 5 5\"/><ref name=\"profile\" id=\"p\"/></shape></scene>",
      options, &scene, &problems));
  CHECK_EQ(scene.lights.size(), size_t(1));
  if (scene.lights.size() != 1) return;
  const LightDesc& l = scene.lights[0];
  CHECK(l.kind == LightDesc::Kind::kSpot);
  CHECK_NEAR(l.radiance[0], 5, 1e-6);
  // A cosine's power n emits 2 pi / (n + 1), and a cone of 45 degrees 2 pi (1 - cos 45).
  CHECK_NEAR(l.focus, 1 / (1 - std::sqrt(0.5)) - 1, 0.05);
}

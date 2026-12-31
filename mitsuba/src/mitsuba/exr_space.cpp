// Copyright 2025-2026 João Vítor Silva
// SPDX-License-Identifier: Apache-2.0
// Modified by Pavlos Mavridis, 2026: the header is read here instead of by tinyexr.

#include "mitsuba/exr_space.h"

#include <cctype>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string_view>

#include "usd_scene_import/io/file_read.h"

namespace usd_mitsuba {

namespace {

namespace fs = std::filesystem;

struct Named {
  const char* tag;  // null: Rec. 709 or XYZ
  ExrSpace::Kind kind;
  float c[8];
};

const Named kSpaces[] = {
    {nullptr, ExrSpace::Kind::kRec709, {0.64f, 0.33f, 0.30f, 0.60f, 0.15f, 0.06f, 0.3127f, 0.3290f}},
    {nullptr, ExrSpace::Kind::kXyz, {1.f, 0.f, 0.f, 1.f, 0.f, 0.f, 1.f / 3.f, 1.f / 3.f}},
    {"lin_rec2020", ExrSpace::Kind::kTagged,
     {0.708f, 0.292f, 0.170f, 0.797f, 0.131f, 0.046f, 0.3127f, 0.3290f}},
    {"lin_p3d65", ExrSpace::Kind::kTagged,
     {0.680f, 0.320f, 0.265f, 0.690f, 0.150f, 0.060f, 0.3127f, 0.3290f}},
    {"lin_ap0", ExrSpace::Kind::kTagged,
     {0.7347f, 0.2653f, 0.0f, 1.0f, 0.0001f, -0.077f, 0.32168f, 0.33767f}},
};

// Finds the `chromaticities` attribute in the first bytes of an EXR file. Attributes follow the
// 8-byte magic and version: a name and a type, each ending in a zero, a size and the value. An
// empty name ends the header.
bool FindChromaticities(std::string_view bytes, float c[8]) {
  if (bytes.substr(0, 4) != std::string_view("\x76\x2f\x31\x01", 4)) return false;
  size_t pos = 8;
  auto text = [&](std::string_view* out) {
    const size_t end = bytes.find('\0', pos);
    if (end == std::string_view::npos) return false;
    *out = bytes.substr(pos, end - pos);
    pos = end + 1;
    return true;
  };
  std::string_view name, type;
  while (text(&name) && !name.empty() && text(&type)) {
    uint32_t size = 0;
    if (bytes.size() < pos + 4) return false;
    std::memcpy(&size, bytes.data() + pos, 4);
    pos += 4;
    if (size > bytes.size() - pos) return false;
    if (name == "chromaticities" && size == 32) {
      std::memcpy(c, bytes.data() + pos, 32);
      return true;
    }
    pos += size;
  }
  return false;
}

}  // namespace

ExrSpace ClassifyChromaticities(const float c[8]) {
  for (const Named& s : kSpaces) {
    float d = 0;
    for (int i = 0; i < 8; ++i) d += (c[i] - s.c[i]) * (c[i] - s.c[i]);
    if (d < 1e-6f) {
      ExrSpace r;
      r.kind = s.kind;
      if (s.tag) r.tag = s.tag;
      return r;
    }
  }
  ExrSpace unknown;
  unknown.kind = ExrSpace::Kind::kUnknown;
  return unknown;
}

ExrSpace ExrSpaceOfFile(const std::string& path) {
  if (!usd_scene_import::NetworkPathRefusal(path).empty() ||
      !usd_scene_import::LocalFileRefusal(path).empty())
    return {};
  std::ifstream in(fs::u8path(path), std::ios::binary);
  std::string head(size_t(1) << 16, '\0');
  in.read(head.data(), static_cast<std::streamsize>(head.size()));
  head.resize(static_cast<size_t>(in.gcount()));
  float chromaticities[8];
  if (!FindChromaticities(head, chromaticities)) return {};
  return ClassifyChromaticities(chromaticities);
}

ExrSpace ExrSpaceOf(const Element& el, const SceneTree& tree, const std::string& name) {
  std::string ext = fs::u8path(name).extension().u8string();
  for (char& ch : ext) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  if (ext != ".exr") return {};
  const fs::path given = fs::u8path(name);
  if (given.is_absolute()) return ExrSpaceOfFile(given.u8string());
  if (el.file < 0 || static_cast<size_t>(el.file) >= tree.file_dirs.size()) return {};
  for (const std::string& dir : tree.file_dirs[static_cast<size_t>(el.file)]) {
    const fs::path path = (fs::u8path(dir) / given).lexically_normal();
    std::error_code ec;
    if (fs::exists(path, ec)) return ExrSpaceOfFile(path.u8string());
  }
  return {};
}

}  // namespace usd_mitsuba

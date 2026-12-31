// Copyright 2025-2026 João Vítor Silva
// SPDX-License-Identifier: Apache-2.0
// Modified by Pavlos Mavridis, 2026: an own OBJ parser instead of tinyobjloader.

#include "usd_scene_import/io/mesh.h"

#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <locale>
#include <sstream>
#include <unordered_map>

#include "usd_scene_import/io/number.h"

namespace usd_scene_import {

void MeshData::ComputeExtent() {
  if (points.empty()) {
    min = max = {0, 0, 0};
    return;
  }
  min = max = points[0];
  for (const auto& p : points) {
    for (int i = 0; i < 3; ++i) {
      if (p[i] < min[i]) min[i] = p[i];
      if (p[i] > max[i]) max[i] = p[i];
    }
  }
}

namespace {

struct PointHash {
  size_t operator()(const std::array<float, 3>& p) const {
    uint32_t b[3];
    std::memcpy(b, p.data(), sizeof(b));
    size_t h = b[0];
    h = h * 1000003u ^ b[1];
    h = h * 1000003u ^ b[2];
    return h;
  }
};

// Builds an indexed triangle mesh from a triangle soup.
void Weld(const std::vector<std::array<float, 3>>& soup, MeshData* mesh) {
  std::unordered_map<std::array<float, 3>, int, PointHash> index;
  index.reserve(soup.size());
  mesh->points.clear();
  mesh->face_vertex_indices.clear();
  mesh->face_vertex_indices.reserve(soup.size());
  for (const auto& p : soup) {
    // -0.0 and 0.0 must weld together.
    std::array<float, 3> key = p;
    for (float& c : key)
      if (c == 0.0f) c = 0.0f;
    auto [it, inserted] = index.emplace(key, static_cast<int>(mesh->points.size()));
    if (inserted) mesh->points.push_back(key);
    mesh->face_vertex_indices.push_back(it->second);
  }
  const size_t ntri = soup.size() / 3;
  mesh->face_vertex_counts.assign(ntri, 3);
  mesh->normals.clear();
  mesh->normals.reserve(ntri);
  for (size_t t = 0; t < ntri; ++t) {
    const auto& a = soup[3 * t];
    const auto& b = soup[3 * t + 1];
    const auto& c = soup[3 * t + 2];
    const double e1[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double e2[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    double n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2],
                   e1[0] * e2[1] - e1[1] * e2[0]};
    const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (len > 0) {
      for (double& x : n) x /= len;
    }
    mesh->normals.push_back({static_cast<float>(n[0]), static_cast<float>(n[1]),
                             static_cast<float>(n[2])});
  }
  mesh->normals_per_corner = false;
  mesh->uvs.clear();
  mesh->ComputeExtent();
}

bool ReadBinaryStl(std::string_view bytes, MeshData* mesh, std::string* error) {
  uint32_t count = 0;
  std::memcpy(&count, bytes.data() + 80, 4);  // little-endian on all targets
  if (count == 0) {
    *error = "binary STL has no triangles";
    return false;
  }
  std::vector<std::array<float, 3>> soup;
  soup.reserve(static_cast<size_t>(count) * 3);
  const char* p = bytes.data() + 84;
  for (uint32_t t = 0; t < count; ++t, p += 50) {
    for (int v = 0; v < 3; ++v) {
      std::array<float, 3> q;
      std::memcpy(q.data(), p + 12 + 12 * v, 12);
      for (float c : q) {
        if (!std::isfinite(c)) {
          *error = "binary STL has a non-finite coordinate in triangle " +
                   std::to_string(t);
          return false;
        }
      }
      soup.push_back(q);
    }
  }
  Weld(soup, mesh);
  return true;
}

bool ReadAsciiStl(std::string_view text, MeshData* mesh, std::string* error) {
  std::istringstream in{std::string(text)};
  in.imbue(std::locale::classic());
  std::vector<std::array<float, 3>> soup;
  std::string word;
  while (in >> word) {
    if (word != "vertex") continue;
    std::array<float, 3> q;
    if (!(in >> q[0] >> q[1] >> q[2])) {
      *error = "ASCII STL: malformed vertex after " + std::to_string(soup.size()) +
               " vertices";
      return false;
    }
    soup.push_back(q);
  }
  if (soup.empty()) {
    *error = "ASCII STL has no vertices";
    return false;
  }
  if (soup.size() % 3 != 0) {
    *error = "ASCII STL vertex count " + std::to_string(soup.size()) +
             " is not a multiple of 3";
    return false;
  }
  Weld(soup, mesh);
  return true;
}

bool IsBlank(char c) { return c == ' ' || c == '\t' || c == '\r'; }

// The words of one statement, taken from its front.
struct ObjWords {
  std::string_view rest;

  std::string_view Next() {
    size_t i = 0;
    while (i < rest.size() && IsBlank(rest[i])) ++i;
    size_t j = i;
    while (j < rest.size() && !IsBlank(rest[j])) ++j;
    const std::string_view word = rest.substr(i, j - i);
    rest.remove_prefix(j);
    return word;
  }
};

// Reads the numbers of a `v`, `vt` or `vn` statement. Those past `required` may be missing and
// read as 0. False for a malformed number or one outside the float range.
template <size_t N>
bool ReadObjValues(ObjWords words, size_t required, std::array<float, N>* out) {
  for (size_t i = 0; i < N; ++i) {
    const std::string_view word = words.Next();
    (*out)[i] = 0;
    if (word.empty()) {
      if (i < required) return false;
      continue;
    }
    double value = 0;
    size_t used = 0;
    if (!ParseCNumber(word, &value, &used) || used != word.size() ||
        !(std::fabs(value) <= static_cast<double>(std::numeric_limits<float>::max())))
      return false;
    (*out)[i] = static_cast<float>(value);
  }
  return true;
}

// Takes one index of a face corner from the front of `corner`, up to the next '/'. `out` is -1
// where none is written. OBJ counts from 1, or back from the last of the `count` elements read.
bool TakeObjIndex(std::string_view* corner, size_t count, int* out) {
  const size_t slash = corner->find('/');
  std::string_view text = corner->substr(0, slash);
  *corner = slash == std::string_view::npos ? std::string_view() : corner->substr(slash + 1);
  *out = -1;
  if (text.empty()) return true;
  const bool negative = text[0] == '-';
  if (negative) text.remove_prefix(1);
  if (text.empty() || text.size() > 10) return false;
  long long value = 0;
  for (char c : text) {
    if (c < '0' || c > '9') return false;
    value = value * 10 + (c - '0');
  }
  value = negative ? static_cast<long long>(count) - value : value - 1;
  if (value < 0 || value >= static_cast<long long>(count)) return false;
  *out = static_cast<int>(value);
  return true;
}

}  // namespace

void MeshData::ExpandValuesToCorners() {
  if (!values_per_vertex) return;
  auto expand = [&](auto* values, size_t width) {
    if (values->empty()) return;
    std::remove_reference_t<decltype(*values)> out;
    out.reserve(face_vertex_indices.size() * width);
    for (int index : face_vertex_indices)
      for (size_t i = 0; i < width; ++i)
        out.push_back((*values)[static_cast<size_t>(index) * width + i]);
    *values = std::move(out);
  };
  if (normals_per_corner) expand(&normals, 1);
  if (file_normals_per_corner) expand(&file_normals, 1);
  expand(&uvs, 1);
  expand(&corner_colors, 1);
  for (MeshAttribute& a : attributes) expand(&a.values, static_cast<size_t>(a.components));
  values_per_vertex = false;
}

bool ReadStl(std::string_view bytes, MeshData* mesh, std::string* error) {
  if (bytes.size() >= 84) {
    uint32_t count = 0;
    std::memcpy(&count, bytes.data() + 80, 4);
    if (84 + 50ull * count == bytes.size()) return ReadBinaryStl(bytes, mesh, error);
  }
  size_t start = 0;
  while (start < bytes.size() && std::isspace(static_cast<unsigned char>(bytes[start])))
    ++start;
  if (bytes.substr(start, 5) == "solid") return ReadAsciiStl(bytes, mesh, error);
  *error = "not an STL file (neither a binary size match nor an ASCII 'solid' header)";
  return false;
}

bool ReadObj(std::string_view text, MeshData* mesh, std::string* error) {
  std::vector<std::array<float, 3>> positions, normals;
  std::vector<std::array<float, 2>> texcoords;
  struct Corner {
    int v, vt, vn;
  };
  std::vector<Corner> corners;
  std::vector<int> counts;
  bool all_vn = true, all_vt = true;
  // Messages name the statement, never its text: a file read as a mesh may be any local file a
  // scene names, and its bytes are not quoted.
  auto fail = [&](const std::string& message) {
    *error = "OBJ " + message;
    return false;
  };

  while (!text.empty()) {
    const size_t end = text.find('\n');
    ObjWords words{text.substr(0, end)};
    text.remove_prefix(end == std::string_view::npos ? text.size() : end + 1);
    const std::string_view keyword = words.Next();
    if (keyword == "v") {
      if (!ReadObjValues(words, 3, &positions.emplace_back()))
        return fail("vertex " + std::to_string(positions.size()) + " is malformed");
    } else if (keyword == "vn") {
      if (!ReadObjValues(words, 3, &normals.emplace_back()))
        return fail("normal " + std::to_string(normals.size()) + " is malformed");
    } else if (keyword == "vt") {
      if (!ReadObjValues(words, 1, &texcoords.emplace_back()))
        return fail("texture coordinate " + std::to_string(texcoords.size()) + " is malformed");
    } else if (keyword == "f") {
      int count = 0;
      for (std::string_view word = words.Next(); !word.empty() && word[0] != '#';
           word = words.Next()) {
        Corner c;
        ++count;
        const char* bad = nullptr;
        if (!TakeObjIndex(&word, positions.size(), &c.v) || c.v < 0) bad = "vertex";
        else if (!TakeObjIndex(&word, texcoords.size(), &c.vt)) bad = "texture";
        else if (!TakeObjIndex(&word, normals.size(), &c.vn)) bad = "normal";
        if (bad)
          return fail("face " + std::to_string(counts.size() + 1) + ": bad " + bad +
                      " index in face corner " + std::to_string(count));
        all_vt = all_vt && c.vt >= 0;
        all_vn = all_vn && c.vn >= 0;
        corners.push_back(c);
      }
      if (count < 3)
        return fail("face " + std::to_string(counts.size() + 1) +
                    ": face with fewer than 3 vertices");
      counts.push_back(count);
    }
  }
  if (counts.empty()) return fail("file has no faces");

  mesh->points = std::move(positions);
  mesh->face_vertex_counts = std::move(counts);
  mesh->face_vertex_indices.clear();
  mesh->normals.clear();
  mesh->uvs.clear();
  mesh->face_vertex_indices.reserve(corners.size());
  for (const Corner& c : corners) {
    mesh->face_vertex_indices.push_back(c.v);
    if (all_vn) mesh->normals.push_back(normals[static_cast<size_t>(c.vn)]);
    if (all_vt) mesh->uvs.push_back(texcoords[static_cast<size_t>(c.vt)]);
  }
  mesh->normals_per_corner = all_vn;
  mesh->ComputeExtent();
  return true;
}

}  // namespace usd_scene_import

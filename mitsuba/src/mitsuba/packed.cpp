// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0

#include "mitsuba/packed.h"
#include "mitsuba/blocks.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <utility>

#include <pxr/base/tf/fastCompression.h>

namespace usd_mitsuba {

namespace {

using usd_scene_import::MeshAttribute;
using usd_scene_import::MeshData;

constexpr uint32_t kMaxBlockSize = 1u << 24;
constexpr uint64_t kMaxArrayBytes = sizeof(size_t) > 4 ? uint64_t(1) << 34 : SIZE_MAX;

// Flags of a mesh entry.
constexpr uint32_t kNormals = 0x1, kTangents = 0x2, kTexcoords = 0x4, kFaceNormals = 0x10;

// Reads little-endian values and arrays from the front of an entry.
class Cursor {
 public:
  explicit Cursor(std::string_view bytes) : bytes_(bytes) {}

  template <typename T>
  bool Read(T* value) {
    if (bytes_.size() < sizeof(T)) return false;
    std::memcpy(value, bytes_.data(), sizeof(T));
    bytes_.remove_prefix(sizeof(T));
    return true;
  }

  bool ReadString(std::string* text) {
    uint32_t length = 0;
    if (!Read(&length) || length > bytes_.size()) return false;
    text->assign(bytes_.substr(0, length));
    bytes_.remove_prefix(length);
    return true;
  }

  // The size of the array that follows, once decompressed.
  bool ArraySize(size_t* size) const {
    uint64_t value = 0;
    if (!Cursor(*this).Read(&value) || value > kMaxArrayBytes) return false;
    *size = static_cast<size_t>(value);
    return true;
  }

  // Whether the bytes left can hold `size` ones, compressed at most 255 times. To be asked before
  // memory is taken for an array, whose size is only what a header claims.
  bool CanHold(size_t size) const { return size / 256 <= bytes_.size(); }

  // Decompresses the array that follows, which must hold `size` bytes.
  bool ReadArray(void* out, size_t size) {
    uint64_t total = 0;
    uint32_t block_size = 0;
    if (!Read(&total) || !Read(&block_size) || total != size) return false;
    if (size > 0 && (block_size == 0 || block_size > kMaxBlockSize)) return false;
    char* to = static_cast<char*>(out);
    std::string block;
    for (size_t at = 0; at < size; at += block_size) {
      uint32_t length = 0;
      if (!Read(&length) || length > bytes_.size()) return false;
      // Tf's LZ4 streams are LZ4 blocks after a count, 0 for a single one.
      block.assign(1, '\0');
      block.append(bytes_.substr(0, length));
      bytes_.remove_prefix(length);
      const size_t want = std::min<size_t>(block_size, size - at);
      if (pxr::TfFastCompression::DecompressFromBuffer(block.data(), to + at, block.size(),
                                                       want) != want)
        return false;
    }
    return true;
  }

  template <typename T>
  bool ReadArray(std::vector<T>* out, size_t count) {
    if (!CanHold(count * sizeof(T))) return false;
    out->resize(count);
    return ReadArray(out->data(), count * sizeof(T));
  }

 private:
  std::string_view bytes_;
};

void Append(std::string* out, const void* data, size_t size) {
  out->append(static_cast<const char*>(data), size);
}

template <typename T>
void Append(std::string* out, T value) {
  Append(out, &value, sizeof(value));
}

void Pad(std::string* out, size_t alignment) {
  out->resize((out->size() + alignment - 1) / alignment * alignment, '\0');
}

bool Fail(std::string* error, const char* message) {
  *error = message;
  return false;
}

}  // namespace

std::shared_ptr<const PackedFile> PackedFile::Open(FileBytes bytes, std::string* error) {
  const std::string_view file = bytes.View();
  Cursor header(file.substr(0, std::min<size_t>(file.size(), 24)));
  char magic[8];
  uint16_t version = 0, count = 0;
  uint32_t zero = 0;
  uint64_t dictionary = 0;
  if (!header.Read(&magic) || std::memcmp(magic, "MIPACKED", 8) != 0 || !header.Read(&version) ||
      !header.Read(&count) || !header.Read(&zero) || !header.Read(&dictionary)) {
    *error = "it is not a .packed container";
    return nullptr;
  }
  if (version != 1) {
    *error = "its version is not supported";
    return nullptr;
  }
  constexpr size_t kRecord = 24;
  *error = "it is truncated or malformed";
  if (dictionary > file.size() || count * kRecord > file.size() - dictionary) return nullptr;
  const std::string_view names = file.substr(static_cast<size_t>(dictionary) + count * kRecord);
  auto packed = std::make_shared<PackedFile>();
  Cursor records(file.substr(static_cast<size_t>(dictionary), count * kRecord));
  for (size_t i = 0; i < count; ++i) {
    uint64_t offset = 0, size = 0;
    uint32_t name = 0, length = 0;
    if (!records.Read(&offset) || !records.Read(&size) || !records.Read(&name) ||
        !records.Read(&length))
      return nullptr;
    if (offset > file.size() || size > file.size() - offset || name > names.size() ||
        length > names.size() - name)
      return nullptr;
    packed->entries_.push_back(file.substr(static_cast<size_t>(offset), static_cast<size_t>(size)));
    packed->names_.push_back(length ? std::string(names.substr(name, length))
                                    : "@" + std::to_string(i));
    packed->by_name_.emplace(packed->names_.back(), i);
  }
  packed->bytes_ = std::move(bytes);
  error->clear();
  return packed;
}

const PackedFile* PackedFiles::Get(const Element& el, const std::string& name,
                                   std::string* error) {
  *error = "the container needs a file location for the scene and none is known";
  if (!options_.mapper || options_.source_path.empty()) return nullptr;
  namespace fs = std::filesystem;
  std::vector<std::string> paths;
  for (const std::string& dir : tree_.file_dirs[static_cast<size_t>(el.file)]) {
    const std::string path = (fs::u8path(dir) / fs::u8path(name)).lexically_normal().u8string();
    auto it = files_.find(path);
    if (it == files_.end()) {
      auto& [file, why] = files_[path];
      FileBytes bytes;
      if (options_.mapper(path, &bytes, &why)) file = PackedFile::Open(std::move(bytes), &why);
      it = files_.find(path);
    }
    if (it->second.first) return it->second.first.get();
    *error = it->second.second;
    paths.push_back(path);
  }
  if (options_.unread) options_.unread(paths);
  return nullptr;
}

bool IsPackedName(const std::string& name) {
  const std::string extension = ".packed";
  return name.size() > extension.size() &&
         name.compare(name.size() - extension.size(), extension.size(), extension) == 0;
}

size_t PackedFile::Find(const std::string& name) const {
  const auto it = by_name_.find(name);
  return it == by_name_.end() ? Count() : it->second;
}

bool ReadPackedMesh(std::string_view entry, MeshData* mesh, bool* face_normals,
                    std::string* error) {
  Cursor in(entry);
  char tag[4];
  uint32_t version = 0, flags = 0, vertices = 0, faces = 0, positions = 0, normals = 0, count = 0;
  if (!in.Read(&tag) || std::memcmp(tag, "MESH", 4) != 0)
    return Fail(error, "the container's entry is not a mesh");
  if (!in.Read(&version) || version != 1)
    return Fail(error, "the version of the packed mesh is not supported");
  const char* const malformed = "the packed mesh is truncated or malformed";
  if (!in.Read(&flags) || !in.Read(&vertices) || !in.Read(&faces) || !in.Read(&positions) ||
      !in.Read(&normals) || !in.Read(&count) || vertices == 0 || faces == 0 ||
      vertices > 0x7fffffffu || faces > 0x7fffffffu / 3)
    return Fail(error, malformed);
  struct Header {
    std::string name;
    uint8_t flags = 0, components = 0;
  };
  std::vector<Header> headers;
  for (uint32_t i = 0; i < count; ++i) {
    Header& h = headers.emplace_back();
    if (!in.ReadString(&h.name) || !in.Read(&h.flags) || !in.Read(&h.components))
      return Fail(error, malformed);
  }

  *mesh = MeshData();
  mesh->values_per_vertex = true;
  {
    // Eight floats per vertex: the position, the normal and the texture coordinates.
    std::vector<std::array<float, 8>> records;
    if (!in.ReadArray(&records, vertices)) return Fail(error, malformed);
    mesh->points.reserve(vertices);
    // With tangents the normal's place holds an encoded frame, and the normals are computed anew.
    if ((flags & kNormals) && !(flags & kTangents)) mesh->normals.reserve(vertices);
    if (flags & kTexcoords) mesh->uvs.reserve(vertices);
    for (const auto& r : records) {
      if (!std::isfinite(r[0]) || !std::isfinite(r[1]) || !std::isfinite(r[2]))
        return Fail(error, "the packed mesh has a non-finite coordinate");
      mesh->points.push_back({r[0], r[1], r[2]});
      if ((flags & kNormals) && !(flags & kTangents)) mesh->normals.push_back({r[3], r[4], r[5]});
      if (flags & kTexcoords) mesh->uvs.push_back({r[6], r[7]});
    }
  }
  {
    // Three indices per face, then the index of its bsdf, which only merged meshes use.
    std::vector<std::array<uint32_t, 4>> records;
    if (!in.ReadArray(&records, faces)) return Fail(error, malformed);
    mesh->face_vertex_counts.assign(faces, 3);
    mesh->face_vertex_indices.reserve(size_t(faces) * 3);
    for (const auto& r : records)
      for (int k = 0; k < 3; ++k) {
        if (r[k] >= vertices) return Fail(error, malformed);
        mesh->face_vertex_indices.push_back(static_cast<int>(r[k]));
      }
  }
  // The maps from vertices to shared positions and normals serve edits of the mesh only.
  if (!headers.empty()) {
    std::vector<uint32_t> skipped;
    if ((positions && !in.ReadArray(&skipped, vertices)) ||
        (normals && !in.ReadArray(&skipped, vertices)))
      return Fail(error, malformed);
  }
  for (const Header& h : headers) {
    const bool per_face = h.name.rfind("face_", 0) == 0;
    MeshAttribute attribute;
    attribute.name = h.name.rfind("vertex_", 0) == 0 ? h.name.substr(7)
                     : per_face                      ? h.name.substr(5)
                                                     : h.name;
    attribute.components = h.components;
    if (!in.ReadArray(&attribute.values, size_t(per_face ? faces : vertices) * h.components))
      return Fail(error, malformed);
    // Colors kept as the coefficients of a spectrum have no meaning here.
    if ((h.flags & 1) || h.components < 1 || h.components > 4) continue;
    (per_face ? mesh->face_attributes : mesh->attributes).push_back(std::move(attribute));
  }
  mesh->normals_per_corner = !mesh->normals.empty();
  mesh->ComputeExtent();
  *face_normals = (flags & kFaceNormals) != 0;
  return true;
}

bool ReadPackedCurves(std::string_view entry, usd_scene_import::CurvesData* curves,
                      std::string* error) {
  Cursor in(entry);
  char tag[4];
  uint32_t version = 0, count = 0, points = 0;
  if (!in.Read(&tag) || std::memcmp(tag, "CURV", 4) != 0)
    return Fail(error, "the container's entry holds no curves");
  if (!in.Read(&version) || version != 1)
    return Fail(error, "the version of the packed curves is not supported");
  const char* const malformed = "the packed curves are truncated or malformed";
  if (!in.Read(&count) || !in.Read(&points) || count == 0 || count >= 0x7fffffffu || points == 0 ||
      points > 0x7fffffffu)
    return Fail(error, malformed);
  // The first point of each curve, then the number of points; a point is x, y, z and its radius.
  std::vector<uint32_t> first;
  std::vector<std::array<float, 4>> records;
  if (!in.ReadArray(&first, size_t(count) + 1) || !in.ReadArray(&records, points) ||
      first.front() != 0 || first.back() != points)
    return Fail(error, malformed);
  for (size_t i = 0; i < count; ++i) {
    if (first[i + 1] < first[i] || first[i + 1] > points) return Fail(error, malformed);
    curves->vertex_counts.push_back(static_cast<int>(first[i + 1] - first[i]));
  }
  for (const auto& r : records) {
    if (!(r[3] >= 0)) return Fail(error, "a radius of the packed curves is not a positive number");
    curves->points.push_back({r[0], r[1], r[2]});
    curves->widths.push_back(2 * r[3]);
  }
  return true;
}

namespace {

bool ReadTextureHeader(Cursor* in, PackedTexture* t) {
  char tag[4];
  uint32_t version = 0;
  uint8_t format = 0, srgb = 0, levels = 0, channels = 0;
  if (!in->Read(&tag) || std::memcmp(tag, "BTEX", 4) != 0 || !in->Read(&version) || version != 1 ||
      !in->Read(&format) || !in->Read(&srgb) || !in->Read(&levels) || !in->Read(&channels) ||
      !in->Read(&t->width) || !in->Read(&t->height))
    return false;
  t->format = format;
  t->srgb = srgb != 0;
  t->levels = levels;
  t->channels = channels;
  return (format == 4 || format == 5 || format == 7) && levels >= 1 && levels <= 16 &&
         t->width >= 1 && t->height >= 1 && t->width <= 65536 && t->height <= 65536;
}

}  // namespace

bool ReadPackedTexture(std::string_view entry, PackedTexture* texture) {
  Cursor in(entry);
  return ReadTextureHeader(&in, texture);
}

bool DecodePackedTexture(std::string_view entry, PackedTexture* texture, std::vector<float>* red,
                         std::string* error) {
  Cursor in(entry);
  if (!ReadTextureHeader(&in, texture))
    return Fail(error, "the container's entry is not a texture of a supported format");
  const size_t width = texture->width, height = texture->height;
  const size_t columns = (width + 3) / 4, rows = (height + 3) / 4;
  const size_t block = texture->format == 4 ? 8 : 16;
  std::vector<uint8_t> blocks;
  if (!in.ReadArray(&blocks, columns * rows * block))
    return Fail(error, "the packed texture is truncated or malformed");
  red->assign(width * height, 0.0f);
  for (size_t i = 0; i < columns * rows; ++i) {
    const uint8_t* data = blocks.data() + i * block;
    const BlockTexels texels = texture->format == 7 ? DecodeBc7(data) : DecodeBc4(data);
    for (size_t t = 0; t < 16; ++t) {
      const size_t x = i % columns * 4 + t % 4, y = i / columns * 4 + t / 4;
      if (x < width && y < height) (*red)[y * width + x] = static_cast<float>(texels[t][0]) / 255.0f;
    }
  }
  return true;
}

bool PackedTextureToKtx2(std::string_view entry, std::string* ktx2, std::string* error) {
  Cursor in(entry);
  PackedTexture t;
  if (!ReadTextureHeader(&in, &t))
    return Fail(error, "the container's entry is not a texture of a supported format");
  const size_t block = t.format == 4 ? 8 : 16;
  std::vector<std::string> levels(static_cast<size_t>(t.levels));
  for (size_t i = 0; i < levels.size(); ++i) {
    const size_t w = std::max(1u, t.width >> i), h = std::max(1u, t.height >> i);
    size_t size = 0;
    if (!in.ArraySize(&size) || size != (w + 3) / 4 * ((h + 3) / 4) * block || !in.CanHold(size))
      return Fail(error, "the packed texture is truncated or malformed");
    levels[i].resize(size);
    if (!in.ReadArray(levels[i].data(), size))
      return Fail(error, "the packed texture is truncated or malformed");
  }

  // The data format descriptor: one sample for each channel block of a texel block.
  struct Sample {
    uint16_t offset;
    uint8_t length, channel;
  };
  std::vector<Sample> samples;
  uint8_t model = 0;
  uint32_t vk_format = 0;
  switch (t.format) {
    case 4: vk_format = 139, model = 131, samples = {{0, 63, 0}}; break;
    case 5: vk_format = 141, model = 132, samples = {{0, 63, 0}, {64, 63, 1}}; break;
    default: vk_format = t.srgb ? 146 : 145, model = 134, samples = {{0, 127, 0}}; break;
  }
  const uint16_t descriptor_size = static_cast<uint16_t>(24 + 16 * samples.size());
  std::string dfd;
  Append<uint32_t>(&dfd, 4u + descriptor_size);
  Append<uint32_t>(&dfd, 0);  // the Khronos basic descriptor
  Append<uint16_t>(&dfd, 2);
  Append<uint16_t>(&dfd, descriptor_size);
  // The model, BT.709 primaries, the transfer function (linear or sRGB), straight alpha.
  for (uint8_t v : {model, uint8_t(1), uint8_t(t.format == 7 && t.srgb ? 2 : 1), uint8_t(0)})
    Append(&dfd, v);
  for (uint8_t v : {3, 3, 0, 0, int(block), 0, 0, 0, 0, 0, 0, 0}) Append(&dfd, v);
  for (const Sample& s : samples) {
    Append(&dfd, s.offset);
    Append(&dfd, s.length);
    Append(&dfd, s.channel);
    Append<uint32_t>(&dfd, 0);
    Append<uint32_t>(&dfd, 0);
    Append<uint32_t>(&dfd, 0xffffffffu);
  }

  constexpr char kOrientation[] = "KTXorientation\0ru";
  std::string metadata;
  Append<uint32_t>(&metadata, sizeof(kOrientation));
  Append(&metadata, kOrientation, sizeof(kOrientation));
  Pad(&metadata, 4);

  constexpr size_t kHeader = 80, kLevelRecord = 24;
  const size_t dfd_at = kHeader + kLevelRecord * levels.size();
  const size_t metadata_at = dfd_at + dfd.size();
  // The levels follow, the smallest first, each aligned to its blocks.
  std::vector<uint64_t> offsets(levels.size());
  size_t end = metadata_at + metadata.size();
  for (size_t i = levels.size(); i-- > 0;) {
    end = (end + block - 1) / block * block;
    offsets[i] = end;
    end += levels[i].size();
  }

  std::string& out = *ktx2;
  out.clear();
  out.reserve(end);
  Append(&out, "\xABKTX 20\xBB\r\n\x1A\n", 12);
  for (uint32_t v : {vk_format, 1u, t.width, t.height, 0u, 0u, 1u, uint32_t(levels.size()), 0u,
                     uint32_t(dfd_at), uint32_t(dfd.size()), uint32_t(metadata_at),
                     uint32_t(metadata.size())})
    Append(&out, v);
  Append<uint64_t>(&out, 0);
  Append<uint64_t>(&out, 0);
  for (size_t i = 0; i < levels.size(); ++i) {
    Append(&out, offsets[i]);
    Append<uint64_t>(&out, levels[i].size());
    Append<uint64_t>(&out, levels[i].size());
  }
  out += dfd;
  out += metadata;
  for (size_t i = levels.size(); i-- > 0;) {
    out.resize(static_cast<size_t>(offsets[i]), '\0');
    out += levels[i];
  }
  return true;
}

}  // namespace usd_mitsuba

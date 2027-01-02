// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// Mitsuba 3's `.packed` containers: many meshes, curves or block-compressed
// textures in one file, each array of an entry in LZ4 blocks.

#ifndef USD_MITSUBA_PACKED_H
#define USD_MITSUBA_PACKED_H

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "mitsuba/tree.h"
#include "usd_scene_import/io/curves.h"
#include "usd_scene_import/io/mesh.h"

namespace usd_mitsuba {

// The entries of a container. They point into the file's bytes, which the
// container keeps.
class PackedFile {
 public:
  // Null, with an error, for bytes that are not a container of version 1 or
  // whose entries reach past the file.
  static std::shared_ptr<const PackedFile> Open(FileBytes bytes, std::string* error);

  size_t Count() const { return entries_.size(); }
  std::string_view Entry(size_t index) const { return entries_[index]; }
  // The entry's name, or "@<index>" for one without a name.
  const std::string& Name(size_t index) const { return names_[index]; }
  // The index of the entry of that name, or Count().
  size_t Find(const std::string& name) const;

 private:
  FileBytes bytes_;
  std::vector<std::string_view> entries_;
  std::vector<std::string> names_;
  std::map<std::string, size_t> by_name_;
};

// The containers of a scene, each opened once.
class PackedFiles {
 public:
  PackedFiles(const SceneTree& tree, const ParseOptions& options)
      : tree_(tree), options_(options) {}

  // The container `name` of an element's `filename`. Null, with an error, when it cannot be read.
  const PackedFile* Get(const Element& el, const std::string& name, std::string* error);

 private:
  const SceneTree& tree_;
  const ParseOptions& options_;
  std::map<std::string, std::pair<std::shared_ptr<const PackedFile>, std::string>> files_;
};

// Whether a file name is that of a container.
bool IsPackedName(const std::string& name);

// Reads a mesh entry, its values stored per vertex. `face_normals` is set for
// a mesh stored as flat shaded. False, with an error, for a malformed entry.
bool ReadPackedMesh(std::string_view entry, usd_scene_import::MeshData* mesh, bool* face_normals,
                    std::string* error);

// Reads a curves entry: its control points, diameters and the points of each curve. False, with an
// error, for a malformed one. The basis is the shape's, and is not set.
bool ReadPackedCurves(std::string_view entry, usd_scene_import::CurvesData* curves,
                      std::string* error);

struct PackedTexture {
  int format = 0;  // 4, 5 or 7: BC4, BC5 or BC7
  bool srgb = false;
  int levels = 0;
  int channels = 0;
  uint32_t width = 0, height = 0;
};

// Reads the header of a texture entry.
bool ReadPackedTexture(std::string_view entry, PackedTexture* texture);

// The red channel of the first level of a texture entry, in [0, 1] as stored, row by row.
bool DecodePackedTexture(std::string_view entry, PackedTexture* texture, std::vector<float>* red,
                         std::string* error);

// A texture entry as a KTX2 file with the same blocks. They cannot be flipped,
// so the file holds the image upside down: it declares its first row, which is
// the image's top one, to be the bottom one, as readers of KTX2 for USD expect.
bool PackedTextureToKtx2(std::string_view entry, std::string* ktx2, std::string* error);

}  // namespace usd_mitsuba

#endif  // USD_MITSUBA_PACKED_H

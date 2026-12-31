// Copyright 2026 Pavlos Mavridis
// SPDX-License-Identifier: Apache-2.0
//
// The textures of a .packed container as files inside it, which any texture
// loader opens through the asset resolver: textures.packed[wood.ktx2].

#include <memory>
#include <string>

#include <pxr/pxr.h>
#include <pxr/usd/ar/asset.h>
#include <pxr/usd/ar/definePackageResolver.h>
#include <pxr/usd/ar/inMemoryAsset.h>
#include <pxr/usd/ar/packageResolver.h>
#include <pxr/usd/ar/resolvedPath.h>
#include <pxr/usd/ar/resolver.h>

#include "mitsuba/packed.h"

PXR_NAMESPACE_OPEN_SCOPE

namespace {

// The entry of a container that `file` names, or an empty view.
std::string_view FindTexture(const usd_mitsuba::PackedFile& package, const std::string& file) {
  const std::string extension = ".ktx2";
  if (file.size() <= extension.size() ||
      file.compare(file.size() - extension.size(), extension.size(), extension) != 0)
    return {};
  const size_t index = package.Find(file.substr(0, file.size() - extension.size()));
  return index < package.Count() ? package.Entry(index) : std::string_view();
}

// Opening one maps the file and reads its table, so none is kept.
std::shared_ptr<const usd_mitsuba::PackedFile> OpenPackage(const std::string& path) {
  const std::shared_ptr<ArAsset> asset = ArGetResolver().OpenAsset(ArResolvedPath(path));
  if (!asset) return nullptr;
  usd_mitsuba::FileBytes bytes;
  bytes.data = asset->GetBuffer();
  bytes.size = asset->GetSize();
  std::string error;
  return bytes.data ? usd_mitsuba::PackedFile::Open(std::move(bytes), &error) : nullptr;
}

}  // namespace

class UsdMitsubaPackedResolver final : public ArPackageResolver {
 public:
  std::string Resolve(const std::string& package_path, const std::string& file) override {
    const auto package = OpenPackage(package_path);
    return package && !FindTexture(*package, file).empty() ? file : std::string();
  }

  std::shared_ptr<ArAsset> OpenAsset(const std::string& package_path,
                                     const std::string& file) override {
    const auto package = OpenPackage(package_path);
    std::string ktx2, error;
    if (!package || !usd_mitsuba::PackedTextureToKtx2(FindTexture(*package, file), &ktx2, &error))
      return nullptr;
    const auto held = std::make_shared<const std::string>(std::move(ktx2));
    return ArInMemoryAsset::FromBuffer(std::shared_ptr<const char>(held, held->data()),
                                       held->size());
  }

  void BeginCacheScope(VtValue*) override {}
  void EndCacheScope(VtValue*) override {}
};

AR_DEFINE_PACKAGE_RESOLVER(UsdMitsubaPackedResolver, ArPackageResolver);

PXR_NAMESPACE_CLOSE_SCOPE

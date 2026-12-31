/*
Copyright 2023 Adobe. All rights reserved.
This file is licensed to you under the Apache License, Version 2.0 (the "License");
you may not use this file except in compliance with the License. You may obtain a copy
of the License at http://www.apache.org/licenses/LICENSE-2.0

Unless required by applicable law or agreed to in writing, software distributed under
the License is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR REPRESENTATIONS
OF ANY KIND, either express or implied. See the License for the specific language
governing permissions and limitations under the License.

Modified by Pavlos Mavridis, 2026: a file that cannot be read is an error, not an
empty layer, and binary data is checked against the header and read without a copy.
*/
#include "fileFormat.h"

#include "debugCodes.h"
#include "dictencoder.h"
#include "plyExport.h"
#include "plyImport.h"

#include <fileformatutils/common.h>
#include <fileformatutils/layerRead.h>
#include <fileformatutils/layerWriteSdfData.h>
#include <fileformatutils/usdData.h>

#include <happly.h>

#include <pxr/base/tf/fileUtils.h>
#include <pxr/usd/ar/asset.h>
#include <pxr/usd/ar/resolver.h>

#include <algorithm>
#include <cstring>
#include <memory>
#include <sstream>
#include <streambuf>
#include <string>
#include <unordered_map>
#include <vector>

using namespace adobe::usd;
using namespace happly;

PXR_NAMESPACE_OPEN_SCOPE

TF_DEFINE_PUBLIC_TOKENS(UsdPlyFileFormatTokens, USDPLY_FILE_FORMAT_TOKENS);

TF_REGISTRY_FUNCTION(TfType)
{
    SDF_DEFINE_FILE_FORMAT(UsdPlyFileFormat, SdfFileFormat);
}

UsdPlyFileFormat::UsdPlyFileFormat()
  : SdfFileFormat(UsdPlyFileFormatTokens->Id,
                  UsdPlyFileFormatTokens->Version,
                  UsdPlyFileFormatTokens->Target,
                  UsdPlyFileFormatTokens->Id)
{
    TF_DEBUG_MSG(FILE_FORMAT_PLY, "usdply %s\n", FILE_FORMATS_VERSION);
}

UsdPlyFileFormat::~UsdPlyFileFormat() {}

SdfAbstractDataRefPtr
UsdPlyFileFormat::InitData(const FileFormatArguments& args) const
{
    PlyDataRefPtr pd(new PlyData());
    for (auto arg : args) {
        TF_DEBUG_MSG(
          FILE_FORMAT_PLY, "FileFormatArg: %s = %s\n", arg.first.c_str(), arg.second.c_str());
    }
    pd->parseFromFileFormatArgs(args, DEBUG_TAG);
    argReadBool(args, UsdPlyFileFormatTokens->points.GetText(), pd->points, DEBUG_TAG);
    argReadFloat(args, UsdPlyFileFormatTokens->pointWidth.GetText(), pd->pointWidth, DEBUG_TAG);
    argReadBool(args,
                UsdPlyFileFormatTokens->withUpAxisCorrection.GetText(),
                pd->withUpAxisCorrection,
                DEBUG_TAG);
    argReadFloatArray(args,
                      UsdPlyFileFormatTokens->pointsGsplatClippingBox.GetText(),
                      pd->gsplatsClippingBox,
                      DEBUG_TAG);
    return pd;
}

void
UsdPlyFileFormat::ComposeFieldsForFileFormatArguments(const std::string& assetPath,
                                                      const PcpDynamicFileFormatContext& context,
                                                      FileFormatArguments* args,
                                                      VtValue* dependencyContextData) const
{
    argComposeBool(context, args, UsdPlyFileFormatTokens->points, DEBUG_TAG);
    argComposeFloat(context, args, UsdPlyFileFormatTokens->pointWidth, DEBUG_TAG);
    argComposeBool(context, args, UsdPlyFileFormatTokens->withUpAxisCorrection, DEBUG_TAG);
    argComposeFloatArray(context, args, UsdPlyFileFormatTokens->pointsGsplatClippingBox, DEBUG_TAG);
}

bool
UsdPlyFileFormat::CanFieldChangeAffectFileFormatArguments(
  const TfToken& field,
  const VtValue& oldValue,
  const VtValue& newValue,
  const VtValue& dependencyContextData) const
{
    return true;
}

bool
UsdPlyFileFormat::CanRead(const std::string& filePath) const
{
    // Could check to see if it looks like valid ply data...
    return true;
}

namespace {

// A single header-declared property. List properties carry a leading count in each data row
// followed by that many values; scalar properties are a single value. Sizes are in bytes.
struct PlyPropertySpec
{
    bool isList = false;
    size_t size = 0;
    size_t countSize = 0;
};

// A single header-declared element: its instance count and its ordered properties.
struct PlyElementSpec
{
    unsigned long long count = 0;
    std::vector<PlyPropertySpec> properties;
};

struct PlyHeader
{
    enum class Format
    {
        Unknown,
        Ascii,
        LittleEndian,
        BigEndian
    };
    Format format = Format::Unknown;
    std::vector<PlyElementSpec> elements;
    size_t end = 0; // offset just past the end_header line
};

// Split a data line into tokens the same way happly does: on the space character only, with
// empty tokens and trailing CR/LF dropped. Matching happly's tokenizer exactly keeps our
// token-count validation in lock-step with what its parser will actually consume.
std::vector<std::string>
splitPlyTokens(const std::string& line)
{
    std::vector<std::string> tokens;
    size_t curr = 0;
    while (true) {
        const size_t found = line.find(' ', curr);
        const std::string raw =
          (found == std::string::npos) ? line.substr(curr) : line.substr(curr, found - curr);
        size_t b = 0;
        size_t e = raw.size();
        while (b < e && raw[b] == ' ') {
            ++b;
        }
        while (e > b && (raw[e - 1] == ' ' || raw[e - 1] == '\r' || raw[e - 1] == '\n')) {
            --e;
        }
        if (e > b) {
            tokens.push_back(raw.substr(b, e - b));
        }
        if (found == std::string::npos) {
            break;
        }
        curr = found + 1;
    }
    return tokens;
}

// The bytes of a property type, 0 for one that happly does not read.
size_t
plyTypeSize(const std::string& type)
{
    static const std::unordered_map<std::string, size_t> sizes = {
        { "char", 1 },  { "int8", 1 },   { "uchar", 1 },   { "uint8", 1 },  { "short", 2 },
        { "int16", 2 }, { "ushort", 2 }, { "uint16", 2 },  { "int", 4 },    { "int32", 4 },
        { "uint", 4 },  { "uint32", 4 }, { "float", 4 },   { "float32", 4 }, { "double", 8 },
        { "float64", 8 }
    };
    const auto it = sizes.find(type);
    return it == sizes.end() ? 0 : it->second;
}

// Reads the header (always ASCII, ended by "end_header"). Returns false for one that happly would
// refuse, or read differently, so that the checks of the data below hold for what happly reads.
bool
readPlyHeader(const char* data, size_t size, PlyHeader& header)
{
    size_t pos = 0;
    while (pos < size) {
        const char* begin = data + pos;
        const char* nl = static_cast<const char*>(std::memchr(begin, '\n', size - pos));
        const std::string line(begin, nl ? nl : data + size);
        pos += line.size() + (nl ? 1 : 0);
        const std::vector<std::string> tokens = splitPlyTokens(line);

        if (tokens.empty() || line.rfind("comment", 0) == 0 || line.rfind("obj_info", 0) == 0) {
            continue;
        }
        const std::string& keyword = tokens[0];
        if (keyword == "format" && tokens.size() == 3) {
            header.format = tokens[1] == "ascii"                  ? PlyHeader::Format::Ascii
                            : tokens[1] == "binary_little_endian" ? PlyHeader::Format::LittleEndian
                            : tokens[1] == "binary_big_endian"    ? PlyHeader::Format::BigEndian
                                                                  : PlyHeader::Format::Unknown;
        } else if (keyword == "element" && tokens.size() == 3) {
            PlyElementSpec elem;
            std::istringstream(tokens[2]) >> elem.count;
            header.elements.push_back(elem);
        } else if (keyword == "property" && !header.elements.empty()) {
            PlyPropertySpec prop;
            prop.isList = tokens.size() == 5 && tokens[1] == "list";
            if (!prop.isList && tokens.size() != 3) {
                return false;
            }
            prop.size = plyTypeSize(tokens[prop.isList ? 3 : 1]);
            prop.countSize = prop.isList ? plyTypeSize(tokens[2]) : 0;
            if (prop.size == 0 || (prop.isList && prop.countSize == 0)) {
                return false;
            }
            header.elements.back().properties.push_back(prop);
        } else if (keyword == "end_header") {
            header.end = pos;
            return header.format != PlyHeader::Format::Unknown;
        } else if (keyword != "ply") {
            return false;
        }
    }
    return false;
}

// Whether the file holds all the binary data its header declares. happly reserves and loops over
// what the header and the list counts say without looking.
bool
hasAllBinaryPlyData(const PlyHeader& header, const char* data, size_t size)
{
    size_t pos = header.end;
    const auto skip = [&](unsigned long long count, size_t bytes) {
        if (count > (size - pos) / bytes) {
            return false;
        }
        pos += static_cast<size_t>(count) * bytes;
        return true;
    };
    for (const PlyElementSpec& elem : header.elements) {
        size_t rowSize = 0;
        bool hasList = false;
        for (const PlyPropertySpec& prop : elem.properties) {
            rowSize += prop.size;
            hasList |= prop.isList;
        }
        if (!hasList) {
            if (rowSize == 0 ? elem.count > 0 : !skip(elem.count, rowSize)) {
                return false;
            }
            continue;
        }
        for (unsigned long long row = 0; row < elem.count; ++row) {
            for (const PlyPropertySpec& prop : elem.properties) {
                unsigned long long count = 1;
                if (prop.isList) {
                    const auto* bytes = reinterpret_cast<const unsigned char*>(data) + pos;
                    if (!skip(1, prop.countSize)) {
                        return false;
                    }
                    count = 0;
                    for (size_t i = 0; i < prop.countSize; ++i) {
                        const bool isBig = header.format == PlyHeader::Format::BigEndian;
                        count = count << 8 | bytes[isBig ? i : prop.countSize - 1 - i];
                    }
                }
                if (!skip(count, prop.size)) {
                    return false;
                }
            }
        }
    }
    return true;
}

// happly's ASCII data parser is not memory-safe on malformed input. parseNext() indexes the
// per-line token vector without a bounds check, so a row with too few tokens reads past the
// end: a whitespace-only row (e.g. the bare "\r" a CRLF blank line becomes) tokenizes to zero
// tokens and dereferences a null token pointer (SIGSEGV), and a short list/scalar row reads
// adjacent memory (a fault under a hardened allocator). parseASCII() also skips blank lines
// with a `while (line.empty())` loop that never terminates at end-of-stream, so a data section
// with fewer rows than the header declares hangs. None of these surface as a catchable C++
// exception.
//
// Validate the ASCII body against the header up front so only well-formed data reaches happly:
// blank lines are dropped, every data row is checked to carry enough tokens for its element's
// properties (including each list property's count prefix and values), and a data section that
// is shorter than the header declares is rejected.
//
// Returns false when the ASCII data section is malformed or truncated (the caller should reject
// the file). On success `out` holds the stream to hand to happly.
bool
preparePlyStreamForHapply(const PlyHeader& header,
                          const char* data,
                          size_t size,
                          std::istringstream& out)
{
    const std::string content(data, size);
    const std::vector<PlyElementSpec>& elements = header.elements;

    // Rebuild the sanitized stream in a single pass: emit the verbatim header, then append each
    // non-blank data line (trailing CR stripped) directly into `result` while validating, in
    // lock-step, that every header-declared row carries enough tokens for its element's
    // properties. Building straight into one reserved string drops the separate per-line
    // container (and its full-size copy) that a collect-then-rebuild pass would need.
    std::string result;
    result.reserve(content.size());
    result.append(content, 0, header.end);

    // Validation cursor over the declared element/property layout. atDeclaredEnd() advances past
    // exhausted (and zero-count) elements so `elemIdx` always names an element still expecting a
    // row, or reports that every declared row has been consumed. This reproduces the original
    // nested `for (elem) for (i < elem.count)` walk exactly, one row at a time.
    size_t elemIdx = 0;
    unsigned long long rowInElem = 0;
    auto atDeclaredEnd = [&]() {
        while (elemIdx < elements.size() && rowInElem >= elements[elemIdx].count) {
            ++elemIdx;
            rowInElem = 0;
        }
        return elemIdx >= elements.size();
    };

    size_t pos = header.end;
    while (pos < content.size()) {
        const size_t nl = content.find('\n', pos);
        const size_t lineEnd = (nl == std::string::npos) ? content.size() : nl;
        const size_t next = (nl == std::string::npos) ? content.size() : nl + 1;
        std::string line = content.substr(pos, lineEnd - pos);
        pos = next;
        // Skip lines that carry no tokens (blank, whitespace-only, or a bare CR from CRLF).
        // splitPlyTokens already drops trailing CR/LF per token, so these tokens match what the
        // validation below would produce on the CR-stripped line.
        const std::vector<std::string> tokens = splitPlyTokens(line);
        if (tokens.empty()) {
            continue;
        }
        // Drop a trailing CR so happly sees clean LF-terminated rows.
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        result += line;
        result += '\n';

        // Validate this row against the current element's property list. Rows beyond the declared
        // counts carry no validation (happly stops consuming once every element is filled) but are
        // still passed through, matching the original rebuild.
        if (!atDeclaredEnd()) {
            const PlyElementSpec& elem = elements[elemIdx];
            size_t cursor = 0;
            for (const PlyPropertySpec& prop : elem.properties) {
                if (cursor >= tokens.size()) {
                    return false; // row shorter than its property list
                }
                if (!prop.isList) {
                    ++cursor;
                    continue;
                }
                // List: the token at the cursor is the value count, followed by that many
                // values. happly parses a non-numeric count as 0.
                unsigned long long listCount = 0;
                std::istringstream(tokens[cursor]) >> listCount;
                ++cursor;
                if (listCount > tokens.size() - cursor) {
                    return false; // not enough value tokens for the declared list count
                }
                cursor += static_cast<size_t>(listCount);
            }
            ++rowInElem;
        }
    }

    // A data section shorter than the header declares is a truncation; reject it.
    if (!atDeclaredEnd()) {
        return false; // truncated: fewer data rows than declared
    }

    out.str(std::move(result));
    return true;
}

// Reads bytes that are in memory, without copying them, in parts whose size fits the int that
// some standard libraries count in.
class BufferReader : public std::streambuf
{
public:
    BufferReader(const char* data, size_t size)
      : _next(const_cast<char*>(data))
      , _end(_next + size)
    {
    }

protected:
    int_type underflow() override
    {
        if (_next == _end) {
            return traits_type::eof();
        }
        char* begin = _next;
        _next += std::min<size_t>(_end - _next, size_t(1) << 30);
        setg(begin, begin, _next);
        return traits_type::to_int_type(*begin);
    }

private:
    char* _next;
    char* _end;
};

} // namespace

bool
UsdPlyFileFormat::Read(SdfLayer* layer, const std::string& resolvedPath, bool metadataOnly) const
{
    TfStopwatch w;
    w.Start();
    TF_DEBUG_MSG(FILE_FORMAT_PLY, "Read: %s\n", resolvedPath.c_str());
    std::string fileType = getFileExtension(resolvedPath, DEBUG_TAG);
    SdfAbstractDataRefPtr layerData = InitData(layer->GetFileFormatArguments());
    PlyDataConstPtr data = TfDynamic_cast<const PlyDataConstPtr>(layerData);
    UsdData usd;
    try {
        ImportPlyOptions options;
        options.importAsPoints = data->points;
        options.pointWidth = data->pointWidth;
        options.importWithUpAxisCorrection = data->withUpAxisCorrection;
        options.importGsplatClippingBox = data->gsplatsClippingBox;
        WriteLayerOptions layerOptions(*data);

        // Opened through Ar, which takes any path and one within a package, and maps the file
        const std::shared_ptr<ArAsset> asset =
          ArGetResolver().OpenAsset(ArResolvedPath(resolvedPath));
        const std::shared_ptr<const char> buffer = asset ? asset->GetBuffer() : nullptr;
        GUARD(buffer != nullptr, "Failed to open %s", resolvedPath.c_str());
        const char* const bytes = buffer.get();
        const size_t size = asset->GetSize();

        // happly parses attacker-controlled data directly and is not memory-safe on malformed
        // input (unchecked token indexing -> null deref, unbounded blank-line skip at EOF ->
        // hang). Neither failure is a catchable exception, so the data is checked against the
        // header before handing it over, and ASCII data sanitized. Binary data is read where it
        // is: splats can be gigabytes.
        PlyHeader header;
        const bool isHeader = readPlyHeader(bytes, size, header);
        const bool isBinary = header.format != PlyHeader::Format::Ascii;
        std::istringstream sanitizedStream;
        if (!isHeader || !(isBinary
                             ? hasAllBinaryPlyData(header, bytes, size)
                             : preparePlyStreamForHapply(header, bytes, size, sanitizedStream))) {
            TF_RUNTIME_ERROR("Malformed PLY '%s': its header cannot be read, or its data is "
                             "shorter than the header requires",
                             resolvedPath.c_str());
            return false;
        }
        BufferReader reader(bytes, size);
        std::istream inStream(&reader);
        PLYData ply(isBinary ? inStream : sanitizedStream);

        GUARD(importPly(options, ply, usd), "Error translating PLY to USD\n");
        GUARD(
          writeLayer(
            layerOptions, usd, layer, layerData, fileType, DEBUG_TAG, SdfFileFormat::_SetLayerData),
          "Error writing to the USD layer\n");
    } catch (std::exception& e) {
        TF_RUNTIME_ERROR("Failed to read %s: %s", resolvedPath.c_str(), e.what());
        return false;
    }
    w.Stop();
    TF_DEBUG_MSG(FILE_FORMAT_PLY, "Total time: %ld\n", static_cast<long int>(w.GetMilliseconds()));
    return true;
}

bool
UsdPlyFileFormat::ReadFromString(SdfLayer* layer, const std::string& input) const
{
    // Ply ply;
    // UsdData usd;
    // GUARD(readPly(ply, input.c_str(), input.size()), "Error reading PLY from string\n");
    // ImportPlyOptions options;
    // GUARD(importPly(options, ply, usd), "Error translating PLY to USD\n");
    // SdfLayerRefPtr newLayer = SdfLayer::CreateAnonymous(".usda");
    // WriteLayerOptions layerOptions;
    // GUARD(writeLayer(layerOptions, usd, newLayer), "Error writing to the USD stage\n",
    // DEBUG_TAG); layer->TransferContent(newLayer);
    return true;
}

bool
UsdPlyFileFormat::WriteToFile(const SdfLayer& layer,
                              const std::string& filename,
                              const std::string& comment,
                              const FileFormatArguments& args) const
{
    TfStopwatch w;
    w.Start();
    UsdData usd;
    PLYData ply;
    ReadLayerOptions layerOptions;
    layerOptions.flatten = true;
    // PLY doesn't support invisible primitives, so we filter them out here
    layerOptions.ignoreInvisible = true;
    SdfAbstractDataRefPtr layerData = InitData(layer.GetFileFormatArguments());
    PlyDataConstPtr data = TfDynamic_cast<const PlyDataConstPtr>(layerData);
    GUARD(readLayer(layerOptions, layer, usd, DEBUG_TAG), "Error reading USD\n");
    GUARD(exportPly(usd, ply), "Error translating USD to PLY\n");
    try {
        // TODO: pass file format argument to select binary/ascii
        const std::string parentPath = TfGetPathName(filename);
        TfMakeDirs(parentPath, -1, true);
        ply.write(filename, happly::DataFormat::Binary);
    } catch (std::exception& e) {
        TF_DEBUG_MSG(FILE_FORMAT_PLY, "Error writing PLY to %s: %s\n", filename.c_str(), e.what());
    }
    w.Stop();
    TF_DEBUG_MSG(FILE_FORMAT_PLY, "Total time: %ld\n", static_cast<long int>(w.GetMilliseconds()));
    return true;
}

bool
UsdPlyFileFormat::WriteToString(const SdfLayer& layer,
                                std::string* str,
                                const std::string& comment) const
{
    // Write USD as PLY: Defer to the usda file format for now.
    return SdfFileFormat::FindById(FileFormatsUsdaFileFormatTokensId)
      ->WriteToString(layer, str, comment);
}

bool
UsdPlyFileFormat::WriteToStream(const SdfSpecHandle& spec, std::ostream& out, size_t indent) const
{
    // Write USD as PLY: Defer to the usda file format for now.
    return SdfFileFormat::FindById(FileFormatsUsdaFileFormatTokensId)
      ->WriteToStream(spec, out, indent);
}

PXR_NAMESPACE_CLOSE_SCOPE

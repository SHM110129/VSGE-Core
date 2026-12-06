#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "File_Json.h"
#include "File_AnimCommon.h"
#include "File_PNG.h"
#include "File_JPEG.h"

namespace File_Operator {
    namespace GltfFile {
        namespace SD = Mathematics_and_Physics::SceneData;
        namespace AC = File_Operator::AnimCommon;

        // ---------- Internal helpers ----------
        static bool GltfFail(std::string& err, const std::string& msg) { err = msg; return false; }

        static bool GltfLoadFile(const char* path, std::vector<unsigned char>& out, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return GltfFail(err, "cannot open glTF file");
            in.seekg(0, std::ios::end);
            const std::streamoff sz = in.tellg();
            if (sz < 0 || !in.seekg(0, std::ios::beg)) return GltfFail(err, "cannot seek glTF file");
            if (!AC::Guard((size_t)sz, err)) return false;
            out.resize((size_t)sz);
            if (sz && !in.read((char*)out.data(), sz)) return GltfFail(err, "read glTF file failed");
            return true;
        }

        static bool GltfParseGlb(const std::vector<unsigned char>& bytes, std::string& jsonOut,
            std::vector<unsigned char>& binOut, std::string& err) {
            if (bytes.size() < 12) return GltfFail(err, "GLB too small");
            uint32_t magic = 0, version = 0, length = 0;
            std::memcpy(&magic, bytes.data(), 4);
            std::memcpy(&version, bytes.data() + 4, 4);
            std::memcpy(&length, bytes.data() + 8, 4);
            if (magic != 0x46546C67u) return GltfFail(err, "not a GLB (magic mismatch)");
            if (version != 2) return GltfFail(err, "unsupported GLB version");
            if (length != bytes.size()) return GltfFail(err, "GLB length mismatch");
            size_t pos = 12;
            while (pos + 8 <= bytes.size()) {
                uint32_t clen = 0, ctype = 0;
                std::memcpy(&clen, bytes.data() + pos, 4);
                std::memcpy(&ctype, bytes.data() + pos + 4, 4);
                if (pos + 8 + clen > bytes.size()) return GltfFail(err, "GLB chunk overruns file");
                if (ctype == 0x4E4F534Au) jsonOut.assign((const char*)bytes.data() + pos + 8, clen);
                else if (ctype == 0x004E4942u) binOut.assign(bytes.data() + pos + 8, bytes.data() + pos + 8 + clen);
                pos += 8 + clen;
                pos = (pos + 3) & ~(size_t)3;
            }
            if (jsonOut.empty()) return GltfFail(err, "GLB has no JSON chunk");
            return true;
        }

        static bool GltfWriteGlb(const std::string& json, const std::vector<unsigned char>& bin,
            const char* path, std::string& err) {
            std::ofstream out(path, std::ios::binary);
            if (!out.is_open()) return GltfFail(err, "cannot open GLB for write");
            std::string j = json;
            while (j.size() % 4) j += ' ';
            const uint32_t jsonLen = (uint32_t)j.size();
            const size_t binPadded = bin.empty() ? 0 : ((bin.size() + 3) & ~(size_t)3);
            const uint32_t total = 12 + 8 + jsonLen + (binPadded ? (8 + (uint32_t)binPadded) : 0);
            const uint32_t magic = 0x46546C67u, version = 2;
            out.write((const char*)&magic, 4);
            out.write((const char*)&version, 4);
            out.write((const char*)&total, 4);
            uint32_t ctype = 0x4E4F534Au;
            out.write((const char*)&jsonLen, 4);
            out.write((const char*)&ctype, 4);
            out.write(j.data(), jsonLen);
            if (binPadded) {
                ctype = 0x004E4942u;
                out.write((const char*)&binPadded, 4);
                out.write((const char*)&ctype, 4);
                out.write((const char*)bin.data(), bin.size());
                const std::vector<unsigned char> zeros(binPadded - bin.size(), 0);
                out.write((const char*)zeros.data(), (std::streamsize)zeros.size());
            }
            out.close();
            return true;
        }

        struct GltfBufView { size_t offset, length, stride; GltfBufView() : offset(0), length(0), stride(0) {} };

        struct GltfAccessor {
            int componentType, count, elemCount;
            bool normalized;
            const unsigned char* data;
            size_t stride, byteLength;
            GltfAccessor() : componentType(5126), count(0), elemCount(1), normalized(false), data(nullptr), stride(0), byteLength(0) {}
        };

        static size_t GltfCompSize(int ct) {
            switch (ct) {
            case 5120: case 5121: return 1;
            case 5122: case 5123: return 2;
            case 5125: case 5126: return 4;
            default: return 4;
            }
        }

        static bool GltfReadAccessor(const JsonFile::JsonValue& obj, const std::vector<unsigned char>& bin,
            const std::vector<GltfBufView>& views, GltfAccessor& out, std::string& err) {
            int ct = 0, count = 0;
            if (!JsonFile::GetInt(obj, "componentType", ct)) return GltfFail(err, "accessor missing componentType");
            if (!JsonFile::GetInt(obj, "count", count) || count < 0) return GltfFail(err, "accessor missing count");
            std::string type;
            if (!JsonFile::GetString(obj, "type", type)) return GltfFail(err, "accessor missing type");
            int ec = 0;
            if (type == "SCALAR") ec = 1;
            else if (type == "VEC2") ec = 2;
            else if (type == "VEC3") ec = 3;
            else if (type == "VEC4") ec = 4;
            else if (type == "MAT4") ec = 16;
            else return GltfFail(err, "unsupported accessor type: " + type);
            double d;
            const bool norm = JsonFile::GetNumber(obj, "normalized", d) && d != 0.0;
            out.componentType = ct; out.count = count; out.elemCount = ec; out.normalized = norm;
            int bv = -1;
            if (JsonFile::GetInt(obj, "bufferView", bv) && bv >= 0) {
                if (bv >= (int)views.size()) return GltfFail(err, "accessor bufferView out of range");
                const GltfBufView& view = views[bv];
                size_t byteOffset = 0;
                double off;
                if (JsonFile::GetNumber(obj, "byteOffset", off)) byteOffset = (size_t)off;
                if (byteOffset > view.length) return GltfFail(err, "accessor byteOffset out of range");
                const size_t stride = view.stride ? view.stride : (size_t)ec * GltfCompSize(ct);
                const size_t need = stride * (size_t)(count > 0 ? count - 1 : 0) + (size_t)ec * GltfCompSize(ct);
                if (byteOffset + need > view.length) return GltfFail(err, "accessor overruns bufferView");
                out.data = bin.data() + view.offset + byteOffset;
                out.stride = stride;
                out.byteLength = view.length - byteOffset;
            }
            else {
                out.data = nullptr;
                out.stride = (size_t)ec * GltfCompSize(ct);
                out.byteLength = 0;
            }
            return true;
        }

        static double GltfAccComp(const GltfAccessor& a, int elem, int comp) {
            if (!a.data) return 0.0;
            const size_t cs = GltfCompSize(a.componentType);
            const size_t off = (size_t)elem * a.stride + (size_t)comp * cs;
            if (off + cs > a.byteLength) return 0.0;
            const unsigned char* p = a.data + off;
            switch (a.componentType) {
            case 5120: { int8_t v; std::memcpy(&v, p, 1); return a.normalized ? (double)(v > 0 ? v : 0) / 127.0 : (double)v; }
            case 5121: { uint8_t v; std::memcpy(&v, p, 1); return a.normalized ? (double)v / 255.0 : (double)v; }
            case 5122: { int16_t v; std::memcpy(&v, p, 2); return a.normalized ? (double)(v > 0 ? v : 0) / 32767.0 : (double)v; }
            case 5123: { uint16_t v; std::memcpy(&v, p, 2); return a.normalized ? (double)v / 65535.0 : (double)v; }
            case 5125: { uint32_t v; std::memcpy(&v, p, 4); return (double)v; }
            case 5126: { float v; std::memcpy(&v, p, 4); return (double)v; }
            default: return 0.0;
            }
        }

        static SD::Vec3 GltfAccVec3(const GltfAccessor& a, int elem) {
            return SD::Vec3(GltfAccComp(a, elem, 0), GltfAccComp(a, elem, 1), GltfAccComp(a, elem, 2));
        }
        static void GltfAccVec4(const GltfAccessor& a, int elem, double out[4]) {
            for (int k = 0; k < 4; ++k) out[k] = GltfAccComp(a, elem, k);
        }
        static uint32_t GltfAccIndex(const GltfAccessor& a, int elem) {
            return (uint32_t)GltfAccComp(a, elem, 0);
        }
        static void GltfAccMat4(const GltfAccessor& a, int elem, SD::Mat4& out) {
            for (int k = 0; k < 16; ++k) out.v[k] = GltfAccComp(a, elem, k);
        }

        static bool GltfReadIntArray(const JsonFile::JsonValue& v, std::vector<int>& out) {
            if (v.type != JsonFile::JsonValue::Type::Array) return false;
            out.clear();
            out.reserve(v.arr.size());
            for (const auto& e : v.arr) {
                if (e.type != JsonFile::JsonValue::Type::Number) return false;
                out.push_back((int)e.num);
            }
            return true;
        }
        static bool GltfReadDoubleArray(const JsonFile::JsonValue& v, std::vector<double>& out) {
            if (v.type != JsonFile::JsonValue::Type::Array) return false;
            out.clear();
            out.reserve(v.arr.size());
            for (const auto& e : v.arr) {
                if (e.type != JsonFile::JsonValue::Type::Number) return false;
                out.push_back(e.num);
            }
            return true;
        }

        // Image decoding: PNG -> Texture2D; JPEG is not implemented (an explicit warning is emitted instead of silently degrading).
        static bool GltfDecodeImage(const std::vector<uint8_t>& bytes, const std::string& mime,
            SD::Texture2D& tex, std::string& err) {
            static const uint8_t pngSig[8] = { 0x89,0x50,0x4E,0x47,0x0D,0x0A,0x1A,0x0A };
            const bool isPng = (mime == "image/png") ||
                (bytes.size() >= 8 && std::memcmp(bytes.data(), pngSig, 8) == 0);
            if (isPng) {
                std::string perr;
                if (!PngFile::DecodePng(bytes, tex, perr)) return GltfFail(err, perr);
                return true;
            }
            const bool isJpeg = (mime == "image/jpeg" || mime == "image/jpg") ||
                (bytes.size() >= 2 && bytes[0] == 0xFF && bytes[1] == 0xD8);
            if (isJpeg) {
                std::string jerr;
                if (!JpegFile::DecodeJpeg(bytes, tex, jerr)) return GltfFail(err, jerr);
                return true;
            }
            return GltfFail(err, "unsupported image format (PNG/JPEG only): " + mime);
        }

        // Loads glTF images/textures: decodes every image into textures and returns the texture array -> texture pool index mapping.
        // A single image failure only warns (never fatal), and successful entries keep a stable order. External URIs are resolved relative to gltfPath.
        static bool GltfLoadTextures(const JsonFile::JsonValue& root,
            const std::vector<GltfBufView>& views, const std::vector<unsigned char>& bin,
            const std::string& gltfPath,
            std::vector<SD::Texture2D>& textures, std::vector<int>& texToPack,
            std::string& err, std::string& warn) {
            const JsonFile::JsonValue* imgArr = JsonFile::GetArray(root, "images");
            const JsonFile::JsonValue* texArr = JsonFile::GetArray(root, "textures");
            texToPack.clear();
            if (!imgArr || imgArr->arr.empty()) {
                if (texArr) texToPack.assign(texArr->arr.size(), -1);
                return true;
            }
            std::vector<int> texOfImage(imgArr->arr.size(), -1);
            for (size_t i = 0; i < imgArr->arr.size(); ++i) {
                const JsonFile::JsonValue& img = imgArr->arr[i];
                std::string uri, mime;
                JsonFile::GetString(img, "mimeType", mime);
                std::vector<uint8_t> imgBytes;
                double bv = -1;
                if (JsonFile::GetNumber(img, "bufferView", bv) && bv >= 0) {
                    if (bv >= (int)views.size()) return GltfFail(err, "image bufferView out of range");
                    const GltfBufView& view = views[(size_t)bv];
                    if (view.offset + view.length > bin.size()) return GltfFail(err, "image bufferView overruns buffer");
                    imgBytes.assign(bin.data() + view.offset, bin.data() + view.offset + view.length);
                }
                else if (JsonFile::GetString(img, "uri", uri)) {
                    if (uri.size() >= 5 && uri.compare(0, 5, "data:") == 0) {
                        warn += "data URI image skipped; ";
                        continue;
                    }
                    std::filesystem::path p(gltfPath);
                    const std::filesystem::path imgPath = p.parent_path() / uri;
                    std::ifstream in(imgPath.string(), std::ios::binary);
                    if (!in.is_open()) { warn += "cannot open image '" + uri + "'; "; continue; }
                    in.seekg(0, std::ios::end);
                    const std::streamoff sz = in.tellg();
                    if (sz < 0 || !in.seekg(0, std::ios::beg)) { warn += "cannot seek image '" + uri + "'; "; continue; }
                    if (!SD::CheckMemoryBudget((size_t)sz, SD::MemoryBudget4GB, err)) return false;
                    imgBytes.resize((size_t)sz);
                    if (sz && !in.read((char*)imgBytes.data(), sz)) { warn += "read image failed: " + uri + "; "; continue; }
                }
                else continue;
                SD::Texture2D tex;
                if (!GltfDecodeImage(imgBytes, mime, tex, err)) {
                    warn += "image decode skipped (" + err + "); ";
                    err.clear();
                    continue;
                }
                textures.push_back(std::move(tex));
                texOfImage[i] = (int)textures.size() - 1;
            }
            if (!texArr) return true;
            texToPack.assign(texArr->arr.size(), -1);
            for (size_t i = 0; i < texArr->arr.size(); ++i) {
                double src = -1;
                if (JsonFile::GetNumber(texArr->arr[i], "source", src) && src >= 0 && src < (int)texOfImage.size())
                    texToPack[i] = texOfImage[(size_t)src];
            }
            return true;
        }

        struct GltfNode {
            std::string name;
            int parent, skin, mesh;
            bool hasMatrix, hasTRS;
            SD::Mat4 matrix, global;
            SD::Vec3 translation;
            SD::QuatD rotation;
            SD::Vec3 scale;
            GltfNode() : parent(-1), skin(-1), mesh(-1), hasMatrix(false), hasTRS(false),
                translation(0.0, 0.0, 0.0), rotation(0.0, 0.0, 0.0, 1.0), scale(1.0, 1.0, 1.0) {
            }
        };

        struct GltfSkin { std::vector<int> joints; int invBindAccessor; std::string name; GltfSkin() : invBindAccessor(-1) {} };

        // ---------- Import ----------
        static bool ImportGltf(const char* path, SD::CharacterAssetPack& pack, std::string& err) {
            std::vector<unsigned char> bytes;
            if (!GltfLoadFile(path, bytes, err)) return false;
            std::string json;
            std::vector<unsigned char> bin;
            if (bytes.size() >= 4) {
                uint32_t magic = 0;
                std::memcpy(&magic, bytes.data(), 4);
                if (magic == 0x46546C67u) {
                    if (!GltfParseGlb(bytes, json, bin, err)) return false;
                }
            }
            if (json.empty()) json.assign((const char*)bytes.data(), bytes.size());

            JsonFile::JsonValue root;
            if (!JsonFile::Parse(json, root, err)) return false;

            std::string assetVer;
            if (!JsonFile::GetString(root, "asset", assetVer)) (void)0;
            // buffers
            const JsonFile::JsonValue* buffers = JsonFile::GetArray(root, "buffers");
            if (bin.empty() && buffers && !buffers->arr.empty()) {
                std::string uri;
                if (JsonFile::GetString(buffers->arr[0], "uri", uri)) {
                    const std::filesystem::path p(path);
                    const std::filesystem::path binPath = p.parent_path() / uri;
                    if (!GltfLoadFile(binPath.string().c_str(), bin, err)) return false;
                }
            }

            std::vector<GltfBufView> views;
            if (const JsonFile::JsonValue* bvs = JsonFile::GetArray(root, "bufferViews")) {
                views.resize(bvs->arr.size());
                for (size_t i = 0; i < bvs->arr.size(); ++i) {
                    const JsonFile::JsonValue& bv = bvs->arr[i];
                    double off = 0, len = 0, stride = 0;
                    JsonFile::GetNumber(bv, "byteOffset", off);
                    if (!JsonFile::GetNumber(bv, "byteLength", len)) return GltfFail(err, "bufferView missing byteLength");
                    JsonFile::GetNumber(bv, "byteStride", stride);
                    views[i].offset = (size_t)off;
                    views[i].length = (size_t)len;
                    views[i].stride = (size_t)stride;
                    if (views[i].offset + views[i].length > bin.size()) return GltfFail(err, "bufferView overruns buffer");
                }
            }

            std::vector<GltfAccessor> accs;
            if (const JsonFile::JsonValue* accArr = JsonFile::GetArray(root, "accessors")) {
                accs.resize(accArr->arr.size());
                for (size_t i = 0; i < accArr->arr.size(); ++i)
                    if (!GltfReadAccessor(accArr->arr[i], bin, views, accs[i], err)) return false;
            }

            std::vector<GltfNode> nodes;
            if (const JsonFile::JsonValue* nodeArr = JsonFile::GetArray(root, "nodes")) {
                nodes.resize(nodeArr->arr.size());
                for (size_t i = 0; i < nodeArr->arr.size(); ++i) {
                    const JsonFile::JsonValue& no = nodeArr->arr[i];
                    GltfNode& nd = nodes[i];
                    JsonFile::GetString(no, "name", nd.name);
                    double d;
                    if (JsonFile::GetNumber(no, "skin", d)) nd.skin = (int)d;
                    if (JsonFile::GetNumber(no, "mesh", d)) nd.mesh = (int)d;
                    if (const JsonFile::JsonValue* ch = JsonFile::GetArray(no, "children"))
                        for (const auto& c : ch->arr)
                            if (c.type == JsonFile::JsonValue::Type::Number)
                                if ((int)c.num >= 0 && (int)c.num < (int)nodes.size()) nodes[(int)c.num].parent = (int)i;
                    std::vector<double> v;
                    if (const JsonFile::JsonValue* matArr = JsonFile::GetArray(no, "matrix")) {
                        if (GltfReadDoubleArray(*matArr, v) && v.size() == 16) {
                            for (int k = 0; k < 16; ++k) nd.matrix.v[k] = v[k];
                            nd.hasMatrix = true;
                        }
                    }
                    if (!nd.hasMatrix) {
                        if (const JsonFile::JsonValue* tr = JsonFile::GetArray(no, "translation"))
                            if (GltfReadDoubleArray(*tr, v) && v.size() == 3) nd.translation = SD::Vec3(v[0], v[1], v[2]);
                        if (const JsonFile::JsonValue* ro = JsonFile::GetArray(no, "rotation"))
                            if (GltfReadDoubleArray(*ro, v) && v.size() == 4) nd.rotation = SD::QuatD(v[0], v[1], v[2], v[3]);
                        if (const JsonFile::JsonValue* sc = JsonFile::GetArray(no, "scale"))
                            if (GltfReadDoubleArray(*sc, v) && v.size() == 3) nd.scale = SD::Vec3(v[0], v[1], v[2]);
                        nd.hasTRS = true;
                    }
                }
                for (size_t i = 0; i < nodes.size(); ++i) {
                    SD::Mat4 local;
                    if (nodes[i].hasMatrix) local = nodes[i].matrix;
                    else SD::AnimMatFromTRS(nodes[i].translation, nodes[i].rotation, nodes[i].scale, local);
                    nodes[i].global = (nodes[i].parent == -1) ? local :
                        Mathematics_and_Physics::Mul(nodes[nodes[i].parent].global, local);
                }
            }

            std::vector<GltfSkin> skins;
            if (const JsonFile::JsonValue* skinArr = JsonFile::GetArray(root, "skins")) {
                skins.resize(skinArr->arr.size());
                for (size_t i = 0; i < skinArr->arr.size(); ++i) {
                    const JsonFile::JsonValue& sk = skinArr->arr[i];
                    JsonFile::GetString(sk, "name", skins[i].name);
                    if (const JsonFile::JsonValue* j = JsonFile::GetArray(sk, "joints"))
                        GltfReadIntArray(*j, skins[i].joints);
                    double d;
                    if (JsonFile::GetNumber(sk, "inverseBindMatrices", d)) skins[i].invBindAccessor = (int)d;
                }
            }

            int skinNode = -1;
            for (int i = 0; i < (int)nodes.size(); ++i)
                if (nodes[i].skin >= 0 && nodes[i].mesh >= 0) { skinNode = i; break; }
            if (skinNode < 0)
                for (int i = 0; i < (int)nodes.size(); ++i)
                    if (nodes[i].skin >= 0) { skinNode = i; break; }
            if (skinNode < 0) return GltfFail(err, "no skinned node found");
            const int skinIdx = nodes[skinNode].skin;
            if (skinIdx < 0 || skinIdx >= (int)skins.size()) return GltfFail(err, "skinned node has invalid skin");
            const GltfSkin& skin = skins[skinIdx];

            SD::Skeleton skel;
            skel.name = skin.name.empty() ? "skeleton_0" : skin.name;
            std::map<int, int> nodeToJoint;
            for (size_t j = 0; j < skin.joints.size(); ++j) nodeToJoint[skin.joints[j]] = (int)j;
            skel.bones.resize(skin.joints.size());
            for (size_t j = 0; j < skin.joints.size(); ++j) {
                const int ni = skin.joints[j];
                if (ni < 0 || ni >= (int)nodes.size()) return GltfFail(err, "skin joint node out of range");
                SD::Bone b;
                b.name = nodes[ni].name.empty() ? ("Bone_" + std::to_string(j)) : nodes[ni].name;
                const auto it = nodeToJoint.find(nodes[ni].parent);
                b.parent = (it != nodeToJoint.end()) ? it->second : -1;
                if (b.parent < 0) {
                    // The parent is not part of skin.joints (the skeleton root node is excluded): such a joint must absorb its world bind transform,
                    // otherwise ComputeSkinMatrices loses the translation/rotation of the external ancestor when recomputing globals and the skinned vertices fly away as a whole.
                    if (!SD::AnimMatDecompose(nodes[ni].global, b.translation, b.rotation, b.scale))
                        b.translation = SD::Vec3(nodes[ni].global.v[12], nodes[ni].global.v[13], nodes[ni].global.v[14]);
                }
                else {
                    b.translation = nodes[ni].translation;
                    b.rotation = nodes[ni].rotation;
                    b.scale = nodes[ni].scale;
                    if (nodes[ni].hasMatrix)
                        if (!SD::AnimMatDecompose(nodes[ni].matrix, b.translation, b.rotation, b.scale))
                            b.translation = SD::Vec3(nodes[ni].matrix.v[12], nodes[ni].matrix.v[13], nodes[ni].matrix.v[14]);
                }
                if (skin.invBindAccessor >= 0 && skin.invBindAccessor < (int)accs.size())
                    GltfAccMat4(accs[skin.invBindAccessor], (int)j, b.invBindMatrix);
                else {
                    SD::Mat4 inv;
                    if (!SD::AnimMatInverse(nodes[ni].global, inv)) return GltfFail(err, "cannot invert bind matrix");
                    b.invBindMatrix = inv;
                }
                skel.bones[j] = std::move(b);
            }
            if (!SD::AnimValidateSkeleton(skel, err)) return false;

            const JsonFile::JsonValue* meshes = JsonFile::GetArray(root, "meshes");
            if (!meshes) return GltfFail(err, "no meshes");

            // Texture and image loading (one-shot): PNG images are decoded into pack.textures
            std::vector<int> texToPack;
            {
                std::string twarn;
                if (!GltfLoadTextures(root, views, bin, path, pack.textures, texToPack, err, twarn)) return false;
                if (!twarn.empty()) err += twarn;
            }

            // Material PBR mapping (one-shot): glTF material index -> pack.materials index (deduplicated by sharing)
            const JsonFile::JsonValue* matArr = JsonFile::GetArray(root, "materials");
            std::vector<int> gltfMatToPack;
            if (matArr) gltfMatToPack.assign(matArr->arr.size(), -1);
            auto parseMaterial = [&](int matIdx) -> int {
                if (matIdx < 0 || !matArr || matIdx >= (int)matArr->arr.size()) return -1;
                if (gltfMatToPack[(size_t)matIdx] >= 0) return gltfMatToPack[(size_t)matIdx];
                SD::Material m;
                const JsonFile::JsonValue& mObj = matArr->arr[matIdx];
                // alphaMode (material level): authoritatively decides transparency; OPAQUE (including a missing value) forces full opacity
                {
                    std::string alphaMode;
                    JsonFile::GetString(mObj, "alphaMode", alphaMode);
                    if (alphaMode == "BLEND") m.transparency = SD::TransparencyMode::Blend;
                    else if (alphaMode == "MASK") m.transparency = SD::TransparencyMode::Cutout;
                    else m.transparency = SD::TransparencyMode::Opaque;
                }
                if (const JsonFile::JsonValue* pbr = JsonFile::GetObject(mObj, "pbrMetallicRoughness")) {
                    if (const JsonFile::JsonValue* bcf = JsonFile::GetArray(*pbr, "baseColorFactor")) {
                        if (bcf->arr.size() >= 4) {
                            m.albedo = SD::Vec3(bcf->arr[0].num, bcf->arr[1].num, bcf->arr[2].num);
                            m.opacity = bcf->arr[3].num;
                        }
                    }
                    double f;
                    if (JsonFile::GetNumber(*pbr, "metallicFactor", f)) m.metallic = f;
                    if (JsonFile::GetNumber(*pbr, "roughnessFactor", f)) m.roughness = f;
                    auto texIdx = [&](const JsonFile::JsonValue* o, const char* key, int& slot) {
                        if (!o) return;
                        const JsonFile::JsonValue* ref = JsonFile::GetObject(*o, key);
                        double ti = -1;
                        if (ref && JsonFile::GetNumber(*ref, "index", ti) && ti >= 0 && ti < (int)texToPack.size()
                            && texToPack[(size_t)ti] >= 0)
                            slot = texToPack[(size_t)ti];
                        };
                    texIdx(pbr, "baseColorTexture", m.albedoTex);
                    if (const JsonFile::JsonValue* mrt = JsonFile::GetObject(*pbr, "metallicRoughnessTexture")) {
                        double ti = -1;
                        if (JsonFile::GetNumber(*mrt, "index", ti) && ti >= 0 && ti < (int)texToPack.size()
                            && texToPack[(size_t)ti] >= 0) {
                            m.roughnessTex = texToPack[(size_t)ti];
                            m.metallicTex = texToPack[(size_t)ti];
                        }
                    }
                }
                if (const JsonFile::JsonValue* emf = JsonFile::GetArray(mObj, "emissiveFactor")) {
                    if (emf->arr.size() >= 3) m.emissive = SD::Vec3(emf->arr[0].num, emf->arr[1].num, emf->arr[2].num);
                }
                auto mtex = [&](const char* key, int& slot) {
                    const JsonFile::JsonValue* ref = JsonFile::GetObject(mObj, key);
                    double ti = -1;
                    if (ref && JsonFile::GetNumber(*ref, "index", ti) && ti >= 0 && ti < (int)texToPack.size()
                        && texToPack[(size_t)ti] >= 0)
                        slot = texToPack[(size_t)ti];
                    };
                mtex("normalTexture", m.normalTex);
                mtex("occlusionTexture", m.aoTex);
                mtex("emissiveTexture", m.emissiveTex);
                // glTF/VRM: when alphaMode is MASK/BLEND the only source of alpha is baseColorTexture.a.
                // Previously opacityTex was never set, so cut-out and semi-transparent regions were rendered as solid blocks using RGB (often black or white).
                // 4-channel textures go through SampleTextureTrilinearA; for 3-channel textures that function returns 1.0 (opaque), which is the correct semantics.
                if (m.albedoTex >= 0 &&
                    (m.transparency == SD::TransparencyMode::Cutout ||
                        m.transparency == SD::TransparencyMode::Blend))
                    m.opacityTex = m.albedoTex;
                // OPAQUE materials are forced opaque: baseColorFactor.a only has meaning for BLEND/MASK,
                // otherwise a=0 written by VRM/glTF exporters would make the face be misjudged as transparent
                if (m.transparency == SD::TransparencyMode::Opaque) m.opacity = 1.0;
                pack.materials.push_back(std::move(m));
                const int pid = (int)pack.materials.size() - 1;
                gltfMatToPack[(size_t)matIdx] = pid;
                return pid;
                };

            // ---- Walk all mesh nodes (VRM/glTF characters often have several independent meshes: Face/Body/Hair/Eye/clothes...) ----
            // The old implementation only took the mesh of the first skinNode, which left only the face; now every node with a mesh is imported.
            bool anyGeometry = false;
            for (int nodeIdx = 0; nodeIdx < (int)nodes.size(); ++nodeIdx) {
                const int meshIdx = nodes[nodeIdx].mesh;
                if (meshIdx < 0) continue;   // Skip nodes without a mesh
                if (meshIdx >= (int)meshes->arr.size()) return GltfFail(err, "node has invalid mesh");
                const JsonFile::JsonValue& meshObj = meshes->arr[meshIdx];
                SD::SkinnedMesh mesh;
                JsonFile::GetString(meshObj, "name", mesh.name);
                mesh.materialId = -1;
                mesh.jointNames.resize(skel.bones.size());
                for (size_t j = 0; j < skel.bones.size(); ++j) mesh.jointNames[j] = skel.bones[j].name;

                const JsonFile::JsonValue* prims = JsonFile::GetArray(meshObj, "primitives");
                if (!prims || prims->arr.empty()) continue;   // Skip empty meshes

                std::vector<int> primMaterial(prims->arr.size(), -1);
                for (size_t p = 0; p < prims->arr.size(); ++p) {
                    double matD = -1;
                    if (JsonFile::GetNumber(prims->arr[p], "material", matD))
                        primMaterial[p] = parseMaterial((int)matD);
                }

                bool haveGeometry = false;
                for (size_t p = 0; p < prims->arr.size(); ++p) {
                    const JsonFile::JsonValue& prim = prims->arr[p];
                    // Each primitive becomes an independent SkinnedMesh (multi-material correctness: every materialId belongs to exactly one)
                    SD::SkinnedMesh pm;
                    pm.name = mesh.name + "_prim" + std::to_string(p);
                    pm.jointNames = mesh.jointNames;          // JOINTS_0 slots refer to the whole skin.joints array and are independent of the primitive
                    pm.materialId = primMaterial[p];          // -1 = no material (rendering falls back to the default material)
                    const JsonFile::JsonValue* attrs = JsonFile::GetObject(prim, "attributes");
                    if (!attrs) return GltfFail(err, "primitive missing attributes");
                    auto attrIdx = [&](const char* n) -> int {
                        double d;
                        return JsonFile::GetNumber(*attrs, n, d) ? (int)d : -1;
                        };
                    const int posIdx = attrIdx("POSITION");
                    const int nrmIdx = attrIdx("NORMAL");
                    const int uvIdx = attrIdx("TEXCOORD_0");
                    const bool primHasNormals = (nrmIdx >= 0);
                    const bool primHasUvs = (uvIdx >= 0);
                    const int jntIdx = attrIdx("JOINTS_0");
                    const int wgtIdx = attrIdx("WEIGHTS_0");
                    if (posIdx < 0 || posIdx >= (int)accs.size()) return GltfFail(err, "primitive missing/invalid POSITION");
                    if (jntIdx < 0 || jntIdx >= (int)accs.size()) return GltfFail(err, "primitive missing/invalid JOINTS_0");
                    if (wgtIdx < 0 || wgtIdx >= (int)accs.size()) return GltfFail(err, "primitive missing/invalid WEIGHTS_0");
                    const GltfAccessor& posAcc = accs[posIdx];
                    if (posAcc.count <= 0) return GltfFail(err, "POSITION accessor empty");
                    if (posAcc.count > 1000000) return GltfFail(err, "vertex count exceeds 1000000");
                    const GltfAccessor& jntAcc = accs[jntIdx];
                    const GltfAccessor& wgtAcc = accs[wgtIdx];
                    if (jntAcc.count < posAcc.count || wgtAcc.count < posAcc.count) return GltfFail(err, "skin attribute count mismatch");
                    const size_t vcount = (size_t)posAcc.count;
                    //const size_t base = pm.vertices.size();   // Local to each primitive, so it starts at 0
                    if (vcount > 1000000) return GltfFail(err, "vertex count exceeds 1000000");
                    for (size_t v = 0; v < vcount; ++v) {
                        pm.vertices.push_back(GltfAccVec3(posAcc, (int)v));
                        if (primHasNormals) {
                            if (nrmIdx >= 0 && nrmIdx < (int)accs.size() && accs[nrmIdx].count >= posAcc.count)
                                pm.normals.push_back(GltfAccVec3(accs[nrmIdx], (int)v));
                            else pm.normals.push_back(SD::Vec3(0.0, 0.0, 1.0));
                        }
                        if (primHasUvs) {
                            if (uvIdx >= 0 && uvIdx < (int)accs.size() && accs[uvIdx].count >= posAcc.count) {
                                SD::TexCoord tc;
                                tc.u = GltfAccComp(accs[uvIdx], (int)v, 0);
                                tc.v = GltfAccComp(accs[uvIdx], (int)v, 1);
                                pm.uvs.push_back(tc);
                            }
                            else pm.uvs.push_back(SD::TexCoord(0.0, 0.0));
                        }
                        // Weight pipeline: JOINTS_0 holds skin.joints slot indices and WEIGHTS_0 is a float vec4
                        std::vector<double> w(4);
                        std::vector<int> j(4);
                        for (int k = 0; k < 4; ++k) {
                            j[k] = (int)GltfAccComp(jntAcc, (int)v, k);
                            w[k] = GltfAccComp(wgtAcc, (int)v, k);
                        }
                        SD::SkinVertex sv;
                        if (!SD::AnimPackWeights(w, j, (int)v, sv, err)) return false;
                        pm.skin.push_back(sv);
                    }
                    // Indices (triangles are generated in order when indices are absent); pm indices are local to each primitive and start at 0, with no base offset
                    double indD;
                    int indIdx = -1;
                    if (JsonFile::GetNumber(prim, "indices", indD)) indIdx = (int)indD;
                    if (indIdx >= 0) {
                        if (indIdx >= (int)accs.size()) return GltfFail(err, "indices accessor out of range");
                        const GltfAccessor& indAcc = accs[indIdx];
                        if (indAcc.count > 3000000) return GltfFail(err, "index count exceeds limit");
                        for (int t = 0; t + 2 < indAcc.count; t += 3) {
                            SD::Int3 tri;
                            tri.a = (int)GltfAccIndex(indAcc, t);
                            tri.b = (int)GltfAccIndex(indAcc, t + 1);
                            tri.c = (int)GltfAccIndex(indAcc, t + 2);
                            pm.triangles.push_back(tri);
                        }
                    }
                    else {
                        for (size_t t = 0; t + 2 < vcount; t += 3) {
                            SD::Int3 tri;
                            tri.a = (int)t;
                            tri.b = (int)(t + 1);
                            tri.c = (int)(t + 2);
                            pm.triangles.push_back(tri);
                        }
                    }
                    // Morph targets: independent for each primitive
                    if (const JsonFile::JsonValue* targets = JsonFile::GetArray(prim, "targets")) {
                        for (size_t m = 0; m < targets->arr.size(); ++m) {
                            const JsonFile::JsonValue& tgt = targets->arr[m];
                            SD::MorphTarget mt;
                            double d;
                            if (JsonFile::GetNumber(tgt, "POSITION", d) && d >= 0 && (int)d < (int)accs.size()) {
                                const GltfAccessor& pa = accs[(int)d];
                                mt.positionDelta.resize(vcount);
                                for (size_t v = 0; v < vcount; ++v) mt.positionDelta[v] = GltfAccVec3(pa, (int)v);
                            }
                            if (JsonFile::GetNumber(tgt, "NORMAL", d) && d >= 0 && (int)d < (int)accs.size()) {
                                const GltfAccessor& na = accs[(int)d];
                                mt.normalDelta.resize(vcount);
                                for (size_t v = 0; v < vcount; ++v) mt.normalDelta[v] = GltfAccVec3(na, (int)v);
                            }
                            pm.morphs.push_back(std::move(mt));
                        }
                    }
                    pack.skinnedMeshes.push_back(std::move(pm));
                    haveGeometry = true;
                }
                if (haveGeometry) anyGeometry = true;
            }   // End of the for(nodeIdx) loop over all mesh nodes

            if (!anyGeometry) return GltfFail(err, "no geometry imported from any mesh");

            pack.skeletons.push_back(std::move(skel));
            // skinnedMeshes were already pushed one by one per primitive above (multi-material split)
            // ---------- animations → AnimClip ----------
            if (const JsonFile::JsonValue* animArr = JsonFile::GetArray(root, "animations")) {
                for (size_t a = 0; a < animArr->arr.size(); ++a) {
                    const JsonFile::JsonValue& anim = animArr->arr[a];
                    SD::AnimClip clip;
                    JsonFile::GetString(anim, "name", clip.name);

                    // samplers: {input, output, interpolation} (accessor indices)
                    std::vector<int> sampIn, sampOut;
                    std::vector<SD::AnimInterp> sampInterp;
                    const JsonFile::JsonValue* samplers = JsonFile::GetArray(anim, "samplers");
                    if (!samplers) continue;
                    for (const auto& sv : samplers->arr) {
                        int inAcc = -1, outAcc = -1;
                        JsonFile::GetInt(sv, "input", inAcc);
                        JsonFile::GetInt(sv, "output", outAcc);
                        std::string interp;
                        JsonFile::GetString(sv, "interpolation", interp);
                        SD::AnimInterp it = SD::AnimInterp::Linear;
                        if (interp == "STEP") it = SD::AnimInterp::Step;
                        else if (interp == "CUBICSPLINE") it = SD::AnimInterp::CubicSpline;
                        sampIn.push_back(inAcc);
                        sampOut.push_back(outAcc);
                        sampInterp.push_back(it);
                    }

                    // channels：{sampler, target{node, path}}
                    const JsonFile::JsonValue* channels = JsonFile::GetArray(anim, "channels");
                    if (!channels) continue;
                    for (const auto& cv : channels->arr) {
                        int sampIdx = -1;
                        JsonFile::GetInt(cv, "sampler", sampIdx);
                        if (sampIdx < 0 || sampIdx >= (int)sampIn.size()) continue;
                        const JsonFile::JsonValue* tgt = JsonFile::GetObject(cv, "target");
                        if (!tgt) continue;
                        int node = -1;
                        JsonFile::GetInt(*tgt, "node", node);
                        std::string targetPath;
                        JsonFile::GetString(*tgt, "path", targetPath);
                        if (node < 0 || node >= (int)nodes.size()) continue;
                        if (targetPath != "translation" && targetPath != "rotation" && targetPath != "scale") continue;
                        const int inAcc = sampIn[(size_t)sampIdx];
                        const int outAcc = sampOut[(size_t)sampIdx];
                        if (inAcc < 0 || outAcc < 0 || inAcc >= (int)accs.size() || outAcc >= (int)accs.size()) continue;

                        SD::AnimChannel ch;
                        ch.boneName = nodes[(size_t)node].name;   // The node name is the bone name (authoritative identity)
                        ch.targetPath = targetPath;
                        ch.interp = sampInterp[(size_t)sampIdx];
                        ch.boneIndex = SD::AnimFindBoneIndex(skel, ch.boneName);

                        const GltfAccessor& times = accs[(size_t)inAcc];
                        const GltfAccessor& vals = accs[(size_t)outAcc];
                        const int n = times.count;
                        if (n <= 0) continue;
                        // clip.duration = maximum over the input time axes of all channels (glTF input is strictly ascending, so the last element wins)
                        if (n >= 1) {
                            const double tEnd = GltfAccComp(times, n - 1, 0);
                            if (tEnd > clip.duration) clip.duration = tEnd;
                        }
                        const bool cubic = (ch.interp == SD::AnimInterp::CubicSpline);

                        if (targetPath == "rotation") {
                            ch.quatKeys.resize((size_t)n);
                            for (int k = 0; k < n; ++k) {
                                SD::AnimQuatKey key;
                                key.time = GltfAccComp(times, k, 0);
                                const int base = cubic ? k * 3 : k;
                                if (cubic) {
                                    key.inTangent = SD::QuatD(GltfAccComp(vals, base + 0, 0), GltfAccComp(vals, base + 0, 1),
                                        GltfAccComp(vals, base + 0, 2), GltfAccComp(vals, base + 0, 3));
                                    key.value = SD::QuatD(GltfAccComp(vals, base + 1, 0), GltfAccComp(vals, base + 1, 1),
                                        GltfAccComp(vals, base + 1, 2), GltfAccComp(vals, base + 1, 3));
                                    key.outTangent = SD::QuatD(GltfAccComp(vals, base + 2, 0), GltfAccComp(vals, base + 2, 1),
                                        GltfAccComp(vals, base + 2, 2), GltfAccComp(vals, base + 2, 3));
                                }
                                else {
                                    key.value = SD::QuatD(GltfAccComp(vals, base, 0), GltfAccComp(vals, base, 1),
                                        GltfAccComp(vals, base, 2), GltfAccComp(vals, base, 3));
                                }
                                ch.quatKeys[(size_t)k] = key;
                            }
                        }
                        else {
                            ch.vecKeys.resize((size_t)n);
                            for (int k = 0; k < n; ++k) {
                                SD::AnimVec3Key key;
                                key.time = GltfAccComp(times, k, 0);
                                const int base = cubic ? k * 3 : k;
                                if (cubic) {
                                    key.inTangent = SD::Vec3(GltfAccComp(vals, base + 0, 0), GltfAccComp(vals, base + 0, 1), GltfAccComp(vals, base + 0, 2));
                                    key.value = SD::Vec3(GltfAccComp(vals, base + 1, 0), GltfAccComp(vals, base + 1, 1), GltfAccComp(vals, base + 1, 2));
                                    key.outTangent = SD::Vec3(GltfAccComp(vals, base + 2, 0), GltfAccComp(vals, base + 2, 1), GltfAccComp(vals, base + 2, 2));
                                }
                                else {
                                    key.value = SD::Vec3(GltfAccComp(vals, base, 0), GltfAccComp(vals, base, 1), GltfAccComp(vals, base, 2));
                                }
                                ch.vecKeys[(size_t)k] = key;
                            }
                        }
                        clip.channels.push_back(std::move(ch));
                    }
                    if (!clip.channels.empty()) pack.animClips.push_back(std::move(clip));
                }
            }
            // Textures/images/samplers/extensions: Phase A only warns and never fails
                        // Samplers/extensions: still warning only (textures/images were already loaded above)
            std::string warn;
            if (JsonFile::GetArray(root, "samplers")) warn += "samplers ignored; ";
            if (JsonFile::GetArray(root, "extensionsUsed")) warn += "extensions ignored; ";
            if (!warn.empty()) err += warn;
            return true;
        }

        // ---------- Export ----------
        // Serializes the skeleton/skinned meshes/animation into glTF 2.0. binary = true writes .glb, otherwise .gltf plus .bin.
        // Phase A simplification: export requires mesh.jointNames to match the skeleton bone order (slot i == bone i).
        static bool ExportGltf(const SD::Skeleton& skeleton, const SD::SkinnedMesh& mesh,
            const std::vector<SD::AnimClip>& clips, const std::string& path, bool binary, std::string& err) {
            if (mesh.vertices.empty()) return GltfFail(err, "empty mesh");
            if (mesh.skin.size() != mesh.vertices.size()) return GltfFail(err, "skin size mismatch with vertices");
            if (skeleton.bones.empty()) return GltfFail(err, "empty skeleton");
            if (skeleton.bones.size() > 256) return GltfFail(err, "skeleton exceeds 256 bones");
            if (mesh.jointNames.size() != skeleton.bones.size())
                return GltfFail(err, "jointNames size mismatch with skeleton");
            for (size_t i = 0; i < mesh.jointNames.size(); ++i)
                if (mesh.jointNames[i] != skeleton.bones[i].name)
                    return GltfFail(err, "jointNames must match skeleton bone order for export");

            std::vector<unsigned char> bin;
            std::vector<JsonFile::JsonValue> bufferViews, accessors;

            auto num = [](double v) { JsonFile::JsonValue j; j.type = JsonFile::JsonValue::Type::Number; j.num = v; return j; };
            auto str = [](const std::string& s) { JsonFile::JsonValue j; j.type = JsonFile::JsonValue::Type::String; j.str = s; return j; };
            auto objAdd = [](JsonFile::JsonValue& o, const std::string& k, JsonFile::JsonValue v) {
                o.obj.emplace_back(k, std::move(v));
            };
            auto putF = [&](double v) {
                float f = (float)v;
                const unsigned char* p = (const unsigned char*)&f;
                bin.insert(bin.end(), p, p + 4);
            };
            auto putU8 = [&](unsigned char v) { bin.push_back(v); };
            auto putU16 = [&](uint16_t v) {
                const unsigned char* p = (const unsigned char*)&v;
                bin.insert(bin.end(), p, p + 2);
            };
            auto putU32 = [&](uint32_t v) {
                const unsigned char* p = (const unsigned char*)&v;
                bin.insert(bin.end(), p, p + 4);
            };
            auto addView = [&](size_t offset, size_t length) -> int {
                JsonFile::JsonValue bv;
                bv.type = JsonFile::JsonValue::Type::Object;
                objAdd(bv, "buffer", num(0));
                objAdd(bv, "byteOffset", num((double)offset));
                objAdd(bv, "byteLength", num((double)length));
                bufferViews.push_back(std::move(bv));
                return (int)bufferViews.size() - 1;
            };
            auto addAcc = [&](int viewIdx, int compType, const std::string& type, int count) -> int {
                JsonFile::JsonValue a;
                a.type = JsonFile::JsonValue::Type::Object;
                objAdd(a, "bufferView", num(viewIdx));
                objAdd(a, "componentType", num(compType));
                objAdd(a, "count", num(count));
                objAdd(a, "type", str(type));
                accessors.push_back(std::move(a));
                return (int)accessors.size() - 1;
            };

            // POSITION
            const size_t posOff = bin.size();
            for (const auto& v : mesh.vertices) { putF(v.x); putF(v.y); putF(v.z); }
            const int posAcc = addAcc(addView(posOff, bin.size() - posOff), 5126, "VEC3", (int)mesh.vertices.size());

            // NORMAL
            int nrmAcc = -1;
            if (mesh.normals.size() == mesh.vertices.size()) {
                const size_t off = bin.size();
                for (const auto& v : mesh.normals) { putF(v.x); putF(v.y); putF(v.z); }
                nrmAcc = addAcc(addView(off, bin.size() - off), 5126, "VEC3", (int)mesh.normals.size());
            }

            // TEXCOORD_0
            int uvAcc = -1;
            if (mesh.uvs.size() == mesh.vertices.size()) {
                const size_t off = bin.size();
                for (const auto& tc : mesh.uvs) { putF(tc.u); putF(tc.v); }
                uvAcc = addAcc(addView(off, bin.size() - off), 5126, "VEC2", (int)mesh.uvs.size());
            }

            // JOINTS_0 (uint8 slot indices)
            const size_t jntOff = bin.size();
            for (const auto& sv : mesh.skin)
                for (int k = 0; k < 4; ++k) putU8(sv.inf[k].joint);
            const int jntAcc = addAcc(addView(jntOff, bin.size() - jntOff), 5121, "VEC4", (int)mesh.skin.size());

            // WEIGHTS_0 (float, dequantized from the uint8 weights)
            const size_t wgtOff = bin.size();
            for (const auto& sv : mesh.skin)
                for (int k = 0; k < 4; ++k) putF((double)sv.inf[k].weight / 255.0);
            const int wgtAcc = addAcc(addView(wgtOff, bin.size() - wgtOff), 5126, "VEC4", (int)mesh.skin.size());

            // indices
            const bool use32 = mesh.vertices.size() > 65535;
            const size_t idxOff = bin.size();
            for (const auto& t : mesh.triangles) {
                if (use32) { putU32((uint32_t)t.a); putU32((uint32_t)t.b); putU32((uint32_t)t.c); }
                else { putU16((uint16_t)t.a); putU16((uint16_t)t.b); putU16((uint16_t)t.c); }
            }
            const int idxAcc = addAcc(addView(idxOff, bin.size() - idxOff), use32 ? 5125 : 5123, "SCALAR", (int)mesh.triangles.size() * 3);

            // inverseBindMatrices (world inverse bind)
            const size_t ibmOff = bin.size();
            for (const auto& b : skeleton.bones)
                for (int k = 0; k < 16; ++k) putF(b.invBindMatrix.v[k]);
            const int ibmAcc = addAcc(addView(ibmOff, bin.size() - ibmOff), 5126, "MAT4", (int)skeleton.bones.size());

            // morph targets
            std::vector<int> morphPosAcc, morphNrmAcc;
            for (const auto& mt : mesh.morphs) {
                int pa = -1, na = -1;
                if (mt.positionDelta.size() == mesh.vertices.size()) {
                    const size_t off = bin.size();
                    for (const auto& v : mt.positionDelta) { putF(v.x); putF(v.y); putF(v.z); }
                    pa = addAcc(addView(off, bin.size() - off), 5126, "VEC3", (int)mt.positionDelta.size());
                }
                if (mt.normalDelta.size() == mesh.vertices.size()) {
                    const size_t off = bin.size();
                    for (const auto& v : mt.normalDelta) { putF(v.x); putF(v.y); putF(v.z); }
                    na = addAcc(addView(off, bin.size() - off), 5126, "VEC3", (int)mt.normalDelta.size());
                }
                morphPosAcc.push_back(pa);
                morphNrmAcc.push_back(na);
            }

            // animations
            JsonFile::JsonValue animsArr;
            animsArr.type = JsonFile::JsonValue::Type::Array;
            for (const auto& clip : clips) {
                JsonFile::JsonValue animObj;
                animObj.type = JsonFile::JsonValue::Type::Object;
                if (!clip.name.empty()) objAdd(animObj, "name", str(clip.name));
                JsonFile::JsonValue samplersArr, channelsArr;
                samplersArr.type = JsonFile::JsonValue::Type::Array;
                channelsArr.type = JsonFile::JsonValue::Type::Array;
                for (const auto& channel : clip.channels) {
                    if (channel.targetPath != "translation" && channel.targetPath != "rotation" && channel.targetPath != "scale") continue;
                    int boneIdx = channel.boneIndex;
                    if (boneIdx < 0 || boneIdx >= (int)skeleton.bones.size())
                        boneIdx = SD::AnimFindBoneIndex(skeleton, channel.boneName);
                    if (boneIdx < 0) continue;
                    // Time axis (seconds)
                    const size_t inOff = bin.size();
                    if (channel.targetPath == "rotation") {
                        for (const auto& k : channel.quatKeys) putF(k.time);
                    } else {
                        for (const auto& k : channel.vecKeys) putF(k.time);
                    }
                    const size_t keyCount = (channel.targetPath == "rotation") ? channel.quatKeys.size() : channel.vecKeys.size();
                    const int inAcc = addAcc(addView(inOff, bin.size() - inOff), 5126, "SCALAR", (int)keyCount);
                    // Output keyframes
                    const int sp = (channel.interp == SD::AnimInterp::CubicSpline) ? 3 : 1;
                    const size_t outOff = bin.size();
                    if (channel.targetPath == "rotation") {
                        for (const auto& k : channel.quatKeys) {
                            if (sp == 3) { putF(k.inTangent.x); putF(k.inTangent.y); putF(k.inTangent.z); putF(k.inTangent.w); }
                            putF(k.value.x); putF(k.value.y); putF(k.value.z); putF(k.value.w);
                            if (sp == 3) { putF(k.outTangent.x); putF(k.outTangent.y); putF(k.outTangent.z); putF(k.outTangent.w); }
                        }
                    } else {
                        for (const auto& k : channel.vecKeys) {
                            if (sp == 3) { putF(k.inTangent.x); putF(k.inTangent.y); putF(k.inTangent.z); }
                            putF(k.value.x); putF(k.value.y); putF(k.value.z);
                            if (sp == 3) { putF(k.outTangent.x); putF(k.outTangent.y); putF(k.outTangent.z); }
                        }
                    }
                    const int outAcc = addAcc(addView(outOff, bin.size() - outOff), 5126,
                        (channel.targetPath == "rotation") ? "VEC4" : "VEC3", (int)keyCount * sp);
                    // sampler
                    std::string interpStr = "LINEAR";
                    if (channel.interp == SD::AnimInterp::Step) interpStr = "STEP";
                    else if (channel.interp == SD::AnimInterp::CubicSpline) interpStr = "CUBICSPLINE";
                    JsonFile::JsonValue smp;
                    smp.type = JsonFile::JsonValue::Type::Object;
                    objAdd(smp, "input", num(inAcc));
                    objAdd(smp, "output", num(outAcc));
                    objAdd(smp, "interpolation", str(interpStr));
                    samplersArr.arr.push_back(std::move(smp));
                    const int sampIdx = (int)samplersArr.arr.size() - 1;
                    // channel
                    JsonFile::JsonValue tgt;
                    tgt.type = JsonFile::JsonValue::Type::Object;
                    objAdd(tgt, "node", num(boneIdx));
                    objAdd(tgt, "path", str(channel.targetPath));
                    JsonFile::JsonValue ch;
                    ch.type = JsonFile::JsonValue::Type::Object;
                    objAdd(ch, "sampler", num(sampIdx));
                    objAdd(ch, "target", std::move(tgt));
                    channelsArr.arr.push_back(std::move(ch));
                }
                if (!samplersArr.arr.empty()) {
                    objAdd(animObj, "samplers", std::move(samplersArr));
                    objAdd(animObj, "channels", std::move(channelsArr));
                    animsArr.arr.push_back(std::move(animObj));
                }
            }

            // nodes（node[i] == bone[i]）
            JsonFile::JsonValue nodesArr;
            nodesArr.type = JsonFile::JsonValue::Type::Array;
            for (size_t i = 0; i < skeleton.bones.size(); ++i) {
                const SD::Bone& b = skeleton.bones[i];
                JsonFile::JsonValue no;
                no.type = JsonFile::JsonValue::Type::Object;
                if (!b.name.empty()) objAdd(no, "name", str(b.name));
                JsonFile::JsonValue tr; tr.type = JsonFile::JsonValue::Type::Array;
                tr.arr.push_back(num(b.translation.x)); tr.arr.push_back(num(b.translation.y)); tr.arr.push_back(num(b.translation.z));
                objAdd(no, "translation", std::move(tr));
                JsonFile::JsonValue ro; ro.type = JsonFile::JsonValue::Type::Array;
                ro.arr.push_back(num(b.rotation.x)); ro.arr.push_back(num(b.rotation.y)); ro.arr.push_back(num(b.rotation.z)); ro.arr.push_back(num(b.rotation.w));
                objAdd(no, "rotation", std::move(ro));
                JsonFile::JsonValue sc; sc.type = JsonFile::JsonValue::Type::Array;
                sc.arr.push_back(num(b.scale.x)); sc.arr.push_back(num(b.scale.y)); sc.arr.push_back(num(b.scale.z));
                objAdd(no, "scale", std::move(sc));
                JsonFile::JsonValue ch; ch.type = JsonFile::JsonValue::Type::Array;
                for (size_t c = 0; c < skeleton.bones.size(); ++c)
                    if (skeleton.bones[c].parent == (int)i) ch.arr.push_back(num((double)c));
                objAdd(no, "children", std::move(ch));
                nodesArr.arr.push_back(std::move(no));
            }
            int rootIdx = 0;
            for (size_t i = 0; i < skeleton.bones.size(); ++i)
                if (skeleton.bones[i].parent == -1) { rootIdx = (int)i; break; }
            objAdd(nodesArr.arr[rootIdx], "mesh", num(0));
            objAdd(nodesArr.arr[rootIdx], "skin", num(0));

            // skin
            JsonFile::JsonValue skinsArr;
            skinsArr.type = JsonFile::JsonValue::Type::Array;
            JsonFile::JsonValue sk;
            sk.type = JsonFile::JsonValue::Type::Object;
            if (!skeleton.name.empty()) objAdd(sk, "name", str(skeleton.name));
            JsonFile::JsonValue jointsArr; jointsArr.type = JsonFile::JsonValue::Type::Array;
            for (size_t i = 0; i < skeleton.bones.size(); ++i) jointsArr.arr.push_back(num((double)i));
            objAdd(sk, "joints", std::move(jointsArr));
            objAdd(sk, "inverseBindMatrices", num(ibmAcc));
            skinsArr.arr.push_back(std::move(sk));

            // mesh
            JsonFile::JsonValue meshesArr;
            meshesArr.type = JsonFile::JsonValue::Type::Array;
            JsonFile::JsonValue meshJ;
            meshJ.type = JsonFile::JsonValue::Type::Object;
            if (!mesh.name.empty()) objAdd(meshJ, "name", str(mesh.name));
            JsonFile::JsonValue primsArr; primsArr.type = JsonFile::JsonValue::Type::Array;
            JsonFile::JsonValue prim; prim.type = JsonFile::JsonValue::Type::Object;
            JsonFile::JsonValue attrs; attrs.type = JsonFile::JsonValue::Type::Object;
            objAdd(attrs, "POSITION", num(posAcc));
            if (nrmAcc >= 0) objAdd(attrs, "NORMAL", num(nrmAcc));
            if (uvAcc >= 0) objAdd(attrs, "TEXCOORD_0", num(uvAcc));
            objAdd(attrs, "JOINTS_0", num(jntAcc));
            objAdd(attrs, "WEIGHTS_0", num(wgtAcc));
            objAdd(prim, "attributes", std::move(attrs));
            objAdd(prim, "indices", num(idxAcc));
            if (!mesh.morphs.empty()) {
                JsonFile::JsonValue targets; targets.type = JsonFile::JsonValue::Type::Array;
                for (size_t m = 0; m < mesh.morphs.size(); ++m) {
                    JsonFile::JsonValue tgt; tgt.type = JsonFile::JsonValue::Type::Object;
                    if (morphPosAcc[m] >= 0) objAdd(tgt, "POSITION", num(morphPosAcc[m]));
                    if (morphNrmAcc[m] >= 0) objAdd(tgt, "NORMAL", num(morphNrmAcc[m]));
                    targets.arr.push_back(std::move(tgt));
                }
                objAdd(prim, "targets", std::move(targets));
            }
            primsArr.arr.push_back(std::move(prim));
            objAdd(meshJ, "primitives", std::move(primsArr));
            meshesArr.arr.push_back(std::move(meshJ));

            // buffers
            JsonFile::JsonValue buffersArr;
            buffersArr.type = JsonFile::JsonValue::Type::Array;
            JsonFile::JsonValue buf;
            buf.type = JsonFile::JsonValue::Type::Object;
            objAdd(buf, "byteLength", num((double)bin.size()));
            if (!binary) {
                const std::filesystem::path pp(path);
                objAdd(buf, "uri", str(pp.stem().string() + ".bin"));
            }
            buffersArr.arr.push_back(std::move(buf));

            // root
            JsonFile::JsonValue root;
            root.type = JsonFile::JsonValue::Type::Object;
            JsonFile::JsonValue asset; asset.type = JsonFile::JsonValue::Type::Object;
            objAdd(asset, "version", str("2.0"));
            objAdd(root, "asset", std::move(asset));
            objAdd(root, "buffers", std::move(buffersArr));
            {
                JsonFile::JsonValue bvsArr; bvsArr.type = JsonFile::JsonValue::Type::Array;
                bvsArr.arr = std::move(bufferViews);
                objAdd(root, "bufferViews", std::move(bvsArr));
            }
            {
                JsonFile::JsonValue accsArr; accsArr.type = JsonFile::JsonValue::Type::Array;
                accsArr.arr = std::move(accessors);
                objAdd(root, "accessors", std::move(accsArr));
            }
            objAdd(root, "nodes", std::move(nodesArr));
            objAdd(root, "skins", std::move(skinsArr));
            objAdd(root, "meshes", std::move(meshesArr));
            if (!animsArr.arr.empty()) objAdd(root, "animations", std::move(animsArr));

            std::string json;
            JsonFile::Serialize(root, json);

            if (binary) return GltfWriteGlb(json, bin, path.c_str(), err);

            // .gltf + .bin
            {
                std::ofstream out(path, std::ios::binary);
                if (!out.is_open()) return GltfFail(err, "cannot open glTF for write");
                out.write(json.data(), (std::streamsize)json.size());
                out.close();
                const std::filesystem::path pp(path);
                const std::string binPath = (pp.parent_path() / (pp.stem().string() + ".bin")).string();
                std::ofstream bout(binPath, std::ios::binary);
                if (!bout.is_open()) return GltfFail(err, "cannot open bin for write");
                bout.write((const char*)bin.data(), (std::streamsize)bin.size());
                bout.close();
            }
            return true;
        }
    }
}
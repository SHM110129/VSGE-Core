#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "File_PNG.h"
#include "File_JPEG.h"
#include "File_TGA.h"

// ============================================================================
// PMX (Polygon Model eXtended) 2.0 / 2.1 import
// Reference: the official PMX 2.0/2.1 specification (sator-imaging / DeXP English edition) and Pmx2Fbx/PmxReader.h
// Scope (Phase 1): skeleton, skinned mesh, BDEF1/2/4/QDEF and SDEF weights, materials, PNG/JPEG/BMP24 textures.
// Coordinate system: MMD left-handed Y-up (+Z toward the viewer) -> project right-handed Y-up (+Z forward): negate Z and reverse the triangle winding.
// Not implemented (parsed and skipped without error): morphs, display frames, rigid bodies, joints, soft bodies (2.1).
// Not implemented (skipped with a warning): toon textures, sphere textures, TGA, vertex colors, PMX motion (VMD).
// Note: this importer only produces assets (skeletons/skinnedMeshes/materials/textures) and never creates a CharacterDefinition,
//       matching the behaviour of File_Gltf::ImportGltf, so the caller assembles them.
// ============================================================================
namespace File_Operator {
    namespace PmxFile {
        namespace SD = Mathematics_and_Physics::SceneData;
        namespace MP = Mathematics_and_Physics;

        static bool PmxFail(std::string& err, const std::string& msg) { err = msg; return false; }

        static uint16_t PmxU16(const uint8_t* p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }
        static uint32_t PmxU32(const uint8_t* p) {
            return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        }

        template<typename T> static bool PmxPod(std::ifstream& in, T& v, std::string& err) {
            if (!in.read((char*)&v, sizeof(T))) return PmxFail(err, "truncated PMX");
            return true;
        }
        static bool PmxF32(std::ifstream& in, float& v, std::string& err) { return PmxPod(in, v, err); }
        static bool PmxI32(std::ifstream& in, int32_t& v, std::string& err) { return PmxPod(in, v, err); }
        static bool PmxU8(std::ifstream& in, uint8_t& v, std::string& err) { return PmxPod(in, v, err); }
        static bool PmxU16(std::ifstream& in, uint16_t& v, std::string& err) { return PmxPod(in, v, err); }
        static bool PmxFVec3(std::ifstream& in, SD::Vec3& v, std::string& err) {
            float x, y, z;
            if (!PmxF32(in, x, err) || !PmxF32(in, y, err) || !PmxF32(in, z, err)) return false;
            v = SD::Vec3(x, y, z);
            return true;
        }
        static bool PmxFVec4(std::ifstream& in, double out[4], std::string& err) {
            float a, b, c, d;
            if (!PmxF32(in, a, err) || !PmxF32(in, b, err) || !PmxF32(in, c, err) || !PmxF32(in, d, err)) return false;
            out[0] = a; out[1] = b; out[2] = c; out[3] = d;
            return true;
        }
        static bool PmxFVec3D(std::ifstream& in, double out[3], std::string& err) {
            float a, b, c;
            if (!PmxF32(in, a, err) || !PmxF32(in, b, err) || !PmxF32(in, c, err)) return false;
            out[0] = a; out[1] = b; out[2] = c;
            return true;
        }
        // Index: size = 1/2/4; when sgn is false the 1/2 byte values are read as unsigned (used for vertex indices)
        static bool PmxIndex(std::ifstream& in, int size, bool sgn, int32_t& out, std::string& err) {
            if (size == 1) {
                if (sgn) { int8_t v; if (!PmxPod(in, v, err)) return false; out = v; }
                else { uint8_t v; if (!PmxPod(in, v, err)) return false; out = v; }
            }
            else if (size == 2) {
                if (sgn) { int16_t v; if (!PmxPod(in, v, err)) return false; out = v; }
                else { uint16_t v; if (!PmxPod(in, v, err)) return false; out = v; }
            }
            else if (size == 4) {
                int32_t v; if (!PmxPod(in, v, err)) return false; out = v;
            }
            else return PmxFail(err, "PMX bad index size");
            return true;
        }

        static void PmxUtf8Append(std::string& s, uint32_t cp) {
            if (cp < 0x80) s += (char)cp;
            else if (cp < 0x800) { s += (char)(0xC0 | (cp >> 6)); s += (char)(0x80 | (cp & 0x3F)); }
            else if (cp < 0x10000) {
                s += (char)(0xE0 | (cp >> 12)); s += (char)(0x80 | ((cp >> 6) & 0x3F)); s += (char)(0x80 | (cp & 0x3F));
            }
            else {
                s += (char)(0xF0 | (cp >> 18)); s += (char)(0x80 | ((cp >> 12) & 0x3F));
                s += (char)(0x80 | ((cp >> 6) & 0x3F)); s += (char)(0x80 | (cp & 0x3F));
            }
        }

        static bool PmxText(std::ifstream& in, int enc, std::string& out, std::string& err) {
            int32_t n = 0;
            if (!PmxI32(in, n, err)) return false;
            if (n < 0 || n >(1 << 24)) return PmxFail(err, "PMX text too long");
            std::vector<uint8_t> buf((size_t)n);
            if (n && !in.read((char*)buf.data(), n)) return PmxFail(err, "truncated PMX text");
            out.clear();
            if (enc == 1) { out.assign((const char*)buf.data(), (size_t)n); return true; }
            size_t i = 0;
            while (i + 1 < buf.size()) {
                uint32_t cp = (uint32_t)buf[i] | ((uint32_t)buf[i + 1] << 8);
                i += 2;
                if (cp >= 0xD800 && cp <= 0xDBFF && i + 1 < buf.size()) {
                    const uint32_t lo = (uint32_t)buf[i] | ((uint32_t)buf[i + 1] << 8);
                    if (lo >= 0xDC00 && lo <= 0xDFFF) { cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00); i += 2; }
                }
                PmxUtf8Append(out, cp);
            }
            return true;
        }

        // Native MMD units (a character is about 20 units tall) -> meters; adjustable (mmd_tools defaults to 0.08)
        static constexpr double kPmxToMeter = 0.08;
        // Coordinate conversion: MMD left-handed -> project right-handed (negate Z)
        static SD::Vec3 PmxCV(const SD::Vec3& v) { return SD::Vec3(v.x, v.y, -v.z); }
        static SD::Vec3 PmxPos(const SD::Vec3& v) { return MP::Mul(PmxCV(v), kPmxToMeter); }

        // ---- Texture loading (relative to the pmx directory; PNG/JPEG/BMP24, anything else skipped with a warning) ----
        static bool PmxBmp24(const std::vector<uint8_t>& b, SD::Texture2D& tex) {
            if (b.size() < 54 || b[0] != 'B' || b[1] != 'M') return false;
            const uint32_t off = PmxU32(&b[10]);
            int32_t W = (int32_t)PmxU32(&b[18]);
            int32_t H = (int32_t)PmxU32(&b[22]);
            const uint16_t bpp = PmxU16(&b[28]);
            if (bpp != 24 || W <= 0 || H == 0) return false;
            const bool topDown = H < 0;
            H = H < 0 ? -H : H;
            const size_t row = ((size_t)W * 3 + 3) & ~(size_t)3;
            if (off + row * (size_t)H > b.size()) return false;
            tex.width = W; tex.height = H; tex.channels = 3;
            tex.data.resize((size_t)W * H * 3);
            for (int y = 0; y < H; ++y) {
                const int srcY = topDown ? y : (H - 1 - y);
                const uint8_t* src = b.data() + off + (size_t)srcY * row;
                uint8_t* dst = &tex.data[(size_t)y * (size_t)W * 3];
                for (int x = 0; x < W; ++x) {
                    dst[x * 3 + 0] = src[x * 3 + 2];   // BGR → RGB
                    dst[x * 3 + 1] = src[x * 3 + 1];
                    dst[x * 3 + 2] = src[x * 3 + 0];
                }
            }
            return true;
        }
        static bool PmxLoadTexture(const std::string& pmxDir, const std::string& rel,
            SD::Texture2D& tex, std::string& warn) {
            std::filesystem::path p = std::filesystem::path(pmxDir) / rel;
            std::ifstream in(p, std::ios::binary);   // The path goes through filesystem, so UTF-8 file names are safe
            if (!in.is_open()) { warn += "cannot open texture '" + rel + "'; "; return false; }
            in.seekg(0, std::ios::end);
            const std::streamoff sz = in.tellg();
            if (sz < 0 || sz >(1 << 28) || !in.seekg(0, std::ios::beg)) { warn += "bad texture size '" + rel + "'; "; return false; }
            std::vector<uint8_t> bytes((size_t)sz);
            if (sz && !in.read((char*)bytes.data(), sz)) { warn += "read texture failed '" + rel + "'; "; return false; }
            static const uint8_t pngSig[8] = { 0x89,0x50,0x4E,0x47,0x0D,0x0A,0x1A,0x0A };
            if (bytes.size() >= 8) {
                bool isPng = true;
                for (int i = 0; i < 8; ++i) if (bytes[i] != pngSig[i]) { isPng = false; break; }
                if (isPng) {
                    std::string e;
                    if (PngFile::DecodePng(bytes, tex, e)) return true;
                    warn += "png decode '" + rel + "' (" + e + "); ";
                    return false;
                }
            }
            if (bytes.size() >= 2 && bytes[0] == 0xFF && bytes[1] == 0xD8) {
                std::string e;
                if (JpegFile::DecodeJpeg(bytes, tex, e)) return true;
                warn += "jpeg decode '" + rel + "' (" + e + "); ";
                return false;
            }
            if (PmxBmp24(bytes, tex)) return true;
            {
                std::string e;
                if (TgaFile::DecodeTga(bytes, tex, e)) return true;
                (void)e;   // Not TGA: its failure is folded into the common message
            }
            warn += "unsupported texture format '" + rel + "'; ";
            return false;
        }
        static bool PmxTexHasAlpha(const SD::Texture2D& t) {
            if (t.channels < 4) return false;
            for (size_t i = 3; i < t.data.size(); i += 4)
                if (t.data[i] != 255) return true;
            return false;
        }

        // ---- Main entry point ----
        static bool ImportPmx(const char* path, SD::CharacterAssetPack& pack, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return PmxFail(err, "cannot open PMX file");

            // ---- Diagnostics: file size (a truncated file shows up right here) ----
            in.seekg(0, std::ios::end);
            const std::streamoff fsize = in.tellg();
            in.seekg(0, std::ios::beg);
            std::printf("  [PMX] file size = %lld bytes\n", (long long)fsize);
            if (fsize < 25) return PmxFail(err, "PMX too small for a valid header/body");

            // ---- Header ----
            char sig[4];
            if (!in.read(sig, 4)) return PmxFail(err, "PMX too small");
            if (sig[0] != 'P' || sig[1] != 'M' || sig[2] != 'X' || sig[3] != ' ')
                return PmxFail(err, "not a PMX (magic mismatch)");
            float ver = 0;
            if (!PmxF32(in, ver, err)) return false;
            if (!(std::fabs(ver - 2.0f) < 0.01f || std::fabs(ver - 2.1f) < 0.01f))
                return PmxFail(err, "unsupported PMX version (2.0/2.1 only)");
            uint8_t gcount = 0;
            if (!PmxU8(in, gcount, err)) return false;
            if (gcount < 8) return PmxFail(err, "PMX globals too short");
            std::vector<uint8_t> globals((size_t)gcount);
            if (!in.read((char*)globals.data(), gcount)) return PmxFail(err, "truncated PMX globals");
            std::printf("  [PMX] sig='%c%c%c%c' ver=%.4f gcount=%u globals=[",
                sig[0], sig[1], sig[2], sig[3], ver, (unsigned)gcount);
            for (int i = 0; i < (int)gcount; ++i)
                std::printf("%u%s", (unsigned)globals[i], i + 1 == (int)gcount ? "]\n" : ",");
            const int enc = globals[0];
            const int addUv = globals[1];
            const int vixS = globals[2], texS = globals[3], matS = globals[4],
                boneS = globals[5], morS = globals[6], rigS = globals[7];
            if (enc != 0 && enc != 1) return PmxFail(err, "PMX bad text encoding");

            // Model info (discarded; on failure the position is printed so truncation or misalignment can be located)
            for (int k = 0; k < 4; ++k) {
                std::string t;
                if (!PmxText(in, enc, t, err)) {
                    std::printf("  [PMX] model-info text %d FAILED at pos %lld (file %lld): %s\n",
                        k, (long long)in.tellg(), (long long)fsize, err.c_str());
                    return false;
                }
                std::printf("  [PMX] model-info text %d len=%zu\n", k, t.size());
            }

            // ---- Vertices ----
            int32_t vcount = 0;
            if (!PmxI32(in, vcount, err)) return false;
            if (vcount < 0 || vcount > 1000000) return PmxFail(err, "vertex count out of range");
            struct PVertex {
                SD::Vec3 pos, nrm;
                SD::TexCoord uv;
                SD::TexCoord uv1, uv2, uv3, uv4;   // Extra UVs (first two components only; 0,0 when absent)
                std::vector<double> w;   // 4 weights
                std::vector<int> j;       // 4 bone indices (the slots)
                bool sdef;
                SD::Vec3 sdefC, sdefR0, sdefR1;
            };
            std::vector<PVertex> verts((size_t)vcount);
            for (int32_t vi = 0; vi < vcount; ++vi) {
                PVertex& V = verts[(size_t)vi];
                SD::Vec3 p, n;
                if (!PmxFVec3(in, p, err) || !PmxFVec3(in, n, err)) return false;
                V.pos = PmxPos(p); V.nrm = PmxCV(n);   // Normals only mirror Z, they are never scaled
                float u, v;
                if (!PmxF32(in, u, err) || !PmxF32(in, v, err)) return false;
                V.uv = SD::TexCoord(u, v);   // PMX (D3D) and this project both sample with v = 0 at the top, so no flip is needed
                for (int a = 0; a < addUv; ++a) {
                    double d[4]; if (!PmxFVec4(in, d, err)) return false;
                    const SD::TexCoord tc(d[0], d[1]);   // Extra UVs use the first two components only
                    if (a == 0) V.uv1 = tc;
                    else if (a == 1) V.uv2 = tc;
                    else if (a == 2) V.uv3 = tc;
                    else if (a == 3) V.uv4 = tc;
                }
                uint8_t wtype = 0;
                if (!PmxU8(in, wtype, err)) return false;
                V.w.assign(4, 0.0); V.j.assign(4, 0); V.sdef = false;
                if (wtype == 0) {
                    int32_t b0; if (!PmxIndex(in, boneS, true, b0, err)) return false;
                    V.j[0] = b0; V.w[0] = 1.0;
                }
                else if (wtype == 1) {
                    int32_t b0, b1; float w0;
                    if (!PmxIndex(in, boneS, true, b0, err) || !PmxIndex(in, boneS, true, b1, err) || !PmxF32(in, w0, err)) return false;
                    V.j[0] = b0; V.j[1] = b1; V.w[0] = w0; V.w[1] = 1.0 - w0;
                }
                else if (wtype == 2 || wtype == 4) {   // BDEF4 / QDEF (QDEF is handled as BDEF4)
                    int32_t b[4]; float w[4];
                    for (int k = 0; k < 4; ++k) if (!PmxIndex(in, boneS, true, b[k], err)) return false;
                    for (int k = 0; k < 4; ++k) if (!PmxF32(in, w[k], err)) return false;
                    for (int k = 0; k < 4; ++k) { V.j[k] = b[k]; V.w[k] = w[k]; }
                }
                else if (wtype == 3) {   // SDEF
                    int32_t b0, b1; float w0; double c[3], r0[3], r1[3];
                    if (!PmxIndex(in, boneS, true, b0, err) || !PmxIndex(in, boneS, true, b1, err) || !PmxF32(in, w0, err)) return false;
                    if (!PmxFVec3D(in, c, err) || !PmxFVec3D(in, r0, err) || !PmxFVec3D(in, r1, err)) return false;
                    V.sdef = true;
                    V.j[0] = b0; V.j[1] = b1; V.w[0] = w0; V.w[1] = 1.0 - w0;
                    V.sdefC = PmxPos(SD::Vec3(c[0], c[1], c[2]));
                    V.sdefR0 = PmxPos(SD::Vec3(r0[0], r0[1], r0[2]));
                    V.sdefR1 = PmxPos(SD::Vec3(r1[0], r1[1], r1[2]));
                }
                else return PmxFail(err, "unknown vertex weight type");
                float es; if (!PmxF32(in, es, err)) return false;   // Edge scale (discarded)
            }
            // ---- Faces (the "face count" is the triangle count; each triangle has 3 vertex indices) ----
                        // ---- Faces: this int is the total number of vertex indices (= triangles x 3), so that many indices are read directly ----
            // Basis: PMXUtil writer.rs writes 3 * faces.len(), and each face stores 3 vertex indices.
            int32_t idxCount = 0;
            if (!PmxI32(in, idxCount, err)) return false;
            std::printf("  [PMX] face index count = %d (tris=%d), pos after count = %lld\n",
                idxCount, idxCount / 3, (long long)in.tellg());
            if (idxCount < 0 || idxCount > 3000000) return PmxFail(err, "face index count out of range");
            std::vector<int32_t> faces((size_t)idxCount);
            for (int32_t fi = 0; fi < idxCount; ++fi) {
                int32_t idx;
                if (!PmxIndex(in, vixS, false, idx, err)) return false;
                faces[(size_t)fi] = idx;
            }
            std::printf("  [PMX] read %d face indices, pos after faces = %lld\n",
                idxCount, (long long)in.tellg());

            // ---- Textures ----
            int32_t tcount = 0;
            if (!PmxI32(in, tcount, err)) return false;
            std::printf("  [PMX] texture count raw = %d\n", tcount);
            if (tcount < 0 || tcount > 100000) return PmxFail(err, "texture count out of range");
            std::string pmxDir;
            { std::filesystem::path pth(path); pmxDir = pth.parent_path().string(); }
            std::vector<int> texToPack((size_t)tcount, -1);
            std::string twarn;
            for (int32_t ti = 0; ti < tcount; ++ti) {
                std::string rel; if (!PmxText(in, enc, rel, err)) return false;
                if (rel.empty()) continue;
                SD::Texture2D tex;
                if (PmxLoadTexture(pmxDir, rel, tex, twarn)) {
                    pack.textures.push_back(std::move(tex));
                    texToPack[(size_t)ti] = (int)pack.textures.size() - 1;
                    std::printf("  [PMX] tex[%d] '%s' loaded %dx%d ch=%d\n",
                        ti, rel.c_str(), pack.textures.back().width,
                        pack.textures.back().height, pack.textures.back().channels);
                }
                else {
                    std::printf("  [PMX] tex[%d] '%s' SKIPPED\n", ti, rel.c_str());
                }
            }

            // ---- Materials ----
            int32_t mcount = 0;
            if (!PmxI32(in, mcount, err)) return false;
            if (mcount < 0 || mcount > 100000) return PmxFail(err, "material count out of range");
            std::vector<int> matFaceCount((size_t)mcount, 0);
            for (int32_t mi = 0; mi < mcount; ++mi) {
                std::string name, nameE;
                if (!PmxText(in, enc, name, err) || !PmxText(in, enc, nameE, err)) return false;
                double diff[4]; if (!PmxFVec4(in, diff, err)) return false;
                double spec[3]; if (!PmxFVec3D(in, spec, err)) return false;
                float power; if (!PmxF32(in, power, err)) return false;
                double amb[3]; if (!PmxFVec3D(in, amb, err)) return false;
                uint8_t flags; if (!PmxU8(in, flags, err)) return false;
                double edge[4]; if (!PmxFVec4(in, edge, err)) return false;
                float edgeSize; if (!PmxF32(in, edgeSize, err)) return false;
                int32_t texIdx; if (!PmxIndex(in, texS, true, texIdx, err)) return false;
                int32_t sphIdx; if (!PmxIndex(in, texS, true, sphIdx, err)) return false;
                uint8_t sphMode; if (!PmxU8(in, sphMode, err)) return false;
                uint8_t toonFlag; if (!PmxU8(in, toonFlag, err)) return false;
                if (toonFlag == 0) {
                    int32_t toonTexIdx; if (!PmxIndex(in, texS, true, toonTexIdx, err)) return false;
                    (void)toonTexIdx;   // Unused in Phase 1, consumed only to keep the byte stream correct
                }
                else {
                    uint8_t sharedToon; if (!PmxU8(in, sharedToon, err)) return false;
                    (void)sharedToon;
                }
                std::string memo; if (!PmxText(in, enc, memo, err)) return false;
                int32_t surfCount; if (!PmxI32(in, surfCount, err)) return false;
                matFaceCount[(size_t)mi] = surfCount;

                SD::Material m;
                m.albedo = SD::Vec3(MP::Clamp(diff[0], 0.0, 1.0), MP::Clamp(diff[1], 0.0, 1.0), MP::Clamp(diff[2], 0.0, 1.0));
                m.opacity = MP::Clamp(diff[3], 0.0, 1.0);
                m.transparency = (m.opacity < 1.0 - 1e-3) ? SD::TransparencyMode::Blend : SD::TransparencyMode::Opaque;
                m.roughness = MP::Clamp(1.0 - (double)power, 0.02, 1.0);
                m.metallic = 0.0;
                m.emissive = SD::Vec3(0.0, 0.0, 0.0);
                if (texIdx >= 0 && texIdx < (int)texToPack.size()) m.albedoTex = texToPack[(size_t)texIdx];
                // MMD has no separate alphaMode: a 4-channel texture with alpha is treated as alpha-tested (cutout)
                if (m.transparency == SD::TransparencyMode::Opaque && m.albedoTex >= 0 &&
                    m.albedoTex < (int)pack.textures.size() &&
                    PmxTexHasAlpha(pack.textures[(size_t)m.albedoTex])) {
                    m.transparency = SD::TransparencyMode::Cutout;
                    m.opacityTex = m.albedoTex;
                }
                if (sphIdx >= 0) twarn += "sphere texture ignored; ";
                pack.materials.push_back(std::move(m));
            }

            // ---- Bones ----
            int32_t bcount = 0;
            if (!PmxI32(in, bcount, err)) return false;
            if (bcount < 0 || bcount > 256) return PmxFail(err, "bone count out of range (must be <= 256)");
            struct PBone {
                std::string name;
                SD::Vec3 pos;
                int parent;
                int appendParent; double appendRatio;
                bool appendLocal, appendRotation, appendTranslation;
                bool hasFixedAxis; SD::Vec3 fixedAxis;
                bool hasLocalFrame; SD::Vec3 localX, localZ;
                bool hasIk; SD::BoneIk ik;
            };
            std::vector<PBone> pbones((size_t)bcount);
            for (int32_t bi = 0; bi < bcount; ++bi) {
                PBone& B = pbones[(size_t)bi];
                std::string name, nameE;
                if (!PmxText(in, enc, name, err) || !PmxText(in, enc, nameE, err)) return false;
                B.name = name.empty() ? ("Bone_" + std::to_string(bi)) : name;
                SD::Vec3 pos; if (!PmxFVec3(in, pos, err)) return false;
                B.pos = PmxPos(pos);
                int32_t parent; if (!PmxIndex(in, boneS, true, parent, err)) return false;
                B.parent = parent;
                int32_t level; if (!PmxI32(in, level, err)) return false;   // Discarded
                uint16_t flags; if (!PmxU16(in, flags, err)) return false;
                B.appendParent = -1; B.appendRatio = 1.0;
                B.appendLocal = B.appendRotation = B.appendTranslation = false;
                B.hasFixedAxis = false; B.hasLocalFrame = false; B.hasIk = false;

                if (flags & 0x0001) { int32_t tb; if (!PmxIndex(in, boneS, true, tb, err)) return false; }  // Connection target (display only, discarded)
                else { double off[3]; if (!PmxFVec3D(in, off, err)) return false; }                          // Connection target offset (discarded)

                if (flags & (0x0080 | 0x0100 | 0x0200)) {   // Local / rotation / translation append
                    int32_t ap; float ratio;
                    if (!PmxIndex(in, boneS, true, ap, err) || !PmxF32(in, ratio, err)) return false;
                    B.appendParent = ap;
                    B.appendRatio = (double)ratio;
                    B.appendLocal = (flags & 0x0080) != 0;
                    B.appendRotation = (flags & 0x0100) != 0;
                    B.appendTranslation = (flags & 0x0200) != 0;
                }
                if (flags & 0x0400) {
                    double ax[3]; if (!PmxFVec3D(in, ax, err)) return false;
                    B.hasFixedAxis = true; B.fixedAxis = PmxCV(SD::Vec3(ax[0], ax[1], ax[2]));
                }
                if (flags & 0x0800) {
                    double lx[3], lz[3]; if (!PmxFVec3D(in, lx, err) || !PmxFVec3D(in, lz, err)) return false;
                    B.hasLocalFrame = true;
                    B.localX = PmxCV(SD::Vec3(lx[0], lx[1], lx[2]));
                    B.localZ = PmxCV(SD::Vec3(lz[0], lz[1], lz[2]));
                }
                if (flags & 0x2000) { int32_t ek; if (!PmxI32(in, ek, err)) return false; }   // External parent key (discarded)
                if (flags & 0x0020) {   // IK
                    B.hasIk = true;
                    int32_t target; if (!PmxIndex(in, boneS, true, target, err)) return false;
                    int32_t loop; if (!PmxI32(in, loop, err)) return false;
                    float angle; if (!PmxF32(in, angle, err)) return false;
                    int32_t lc; if (!PmxI32(in, lc, err)) return false;
                    B.ik.targetBone = target;
                    B.ik.loopCount = loop;
                    B.ik.angleLimit = (double)angle;
                    B.ik.links.resize((size_t)lc);
                    for (int32_t l = 0; l < lc; ++l) {
                        int32_t lb; uint8_t lim;
                        if (!PmxIndex(in, boneS, true, lb, err) || !PmxU8(in, lim, err)) return false;
                        B.ik.links[l].bone = lb;
                        B.ik.links[l].hasLimit = (lim != 0);
                        if (lim) {
                            double lo[3], hi[3];
                            if (!PmxFVec3D(in, lo, err) || !PmxFVec3D(in, hi, err)) return false;
                            B.ik.links[l].limitLow = PmxCV(SD::Vec3(lo[0], lo[1], lo[2]));
                            B.ik.links[l].limitHigh = PmxCV(SD::Vec3(hi[0], hi[1], hi[2]));
                        }
                    }
                }
            }

            // ---- Skeleton construction (in converted space; invBind comes from inverting the global matrices) ----
            SD::Skeleton skel;
            skel.name = "pmx_skeleton";
            skel.bones.resize((size_t)bcount);
            for (int32_t bi = 0; bi < bcount; ++bi) {
                SD::Bone& b = skel.bones[(size_t)bi];
                const PBone& P = pbones[(size_t)bi];
                b.name = P.name;
                b.parent = P.parent;
                b.rotation = SD::QuatD(0.0, 0.0, 0.0, 1.0);
                b.scale = SD::Vec3(1.0, 1.0, 1.0);
                if (b.parent < 0) b.translation = P.pos;
                else b.translation = MP::Sub(P.pos, pbones[(size_t)b.parent].pos);
                // MMD append-bone features
                b.appendParent = P.appendParent;
                b.appendRatio = P.appendRatio;
                b.appendLocal = P.appendLocal;
                b.appendRotation = P.appendRotation;
                b.appendTranslation = P.appendTranslation;
                b.hasFixedAxis = P.hasFixedAxis; b.fixedAxis = P.fixedAxis;
                b.hasLocalFrame = P.hasLocalFrame; b.localX = P.localX; b.localZ = P.localZ;
                b.hasIk = P.hasIk;
            }
            for (const PBone& P : pbones)
                if (P.hasIk) skel.iks.push_back(P.ik);
            {
                const size_t n = skel.bones.size();
                std::vector<SD::Mat4> g(n);
                for (size_t i = 0; i < n; ++i) {
                    SD::Mat4 local;
                    SD::AnimMatFromTRS(skel.bones[i].translation, skel.bones[i].rotation, skel.bones[i].scale, local);
                    g[i] = (skel.bones[i].parent < 0) ? local :
                        MP::Mul(g[(size_t)skel.bones[i].parent], local);
                }
                for (size_t i = 0; i < n; ++i) {
                    SD::Mat4 inv;
                    if (!SD::AnimMatInverse(g[i], inv)) return PmxFail(err, "cannot invert bind matrix (degenerate skeleton)");
                    skel.bones[i].invBindMatrix = inv;
                }
            }
            if (!SD::AnimValidateSkeleton(skel, err)) return false;

            // ---- Split faces per material: a material's "face count" field is a vertex-index count (= triangles x 3) ----
// Used for vertex morph dispatch: per-mesh global vertex index -> local vertex index
            std::vector<std::unordered_map<int32_t, int32_t>> meshRemaps;
            int32_t faceCursor = 0;   // Unit: vertex indices
            for (int32_t mi = 0; mi < mcount; ++mi) {
                const int32_t surfCount = matFaceCount[(size_t)mi];   // Vertex-index count of this material
                if (surfCount <= 0) continue;   // An empty material builds no mesh (pack.materials already holds the material)
                if (surfCount % 3 != 0) return PmxFail(err, "material surface count not divisible by 3");
                if (faceCursor + surfCount > idxCount) return PmxFail(err, "material surface range overruns face list");
                const int32_t triCount = surfCount / 3;

                SD::SkinnedMesh mesh;
                mesh.name = "pmx_mat" + std::to_string(mi);
                mesh.materialId = mi;
                mesh.jointNames.resize(skel.bones.size());
                for (size_t j = 0; j < skel.bones.size(); ++j) mesh.jointNames[j] = skel.bones[j].name;

                // Collect the global vertices of this material (deduplicated, order preserved)
                std::vector<int32_t> gidx;
                std::unordered_map<int32_t, int32_t> remap;
                for (int32_t t = 0; t < triCount; ++t)
                    for (int k = 0; k < 3; ++k) {
                        const int32_t g = faces[(size_t)(faceCursor + t * 3 + k)];
                        if (g < 0 || g >= vcount) return PmxFail(err, "face vertex index out of range");
                        if (!remap.count(g)) { remap[g] = (int32_t)gidx.size(); gidx.push_back(g); }
                    }
                bool anySdef = false;
                mesh.vertices.reserve(gidx.size()); mesh.normals.reserve(gidx.size());
                mesh.uvs.reserve(gidx.size()); mesh.skin.reserve(gidx.size());
                for (int32_t g : gidx) {
                    const PVertex& V = verts[(size_t)g];
                    mesh.vertices.push_back(V.pos);
                    mesh.normals.push_back(V.nrm);
                    mesh.uvs.push_back(V.uv);
                    if (addUv >= 1) mesh.uvs1.push_back(V.uv1);
                    if (addUv >= 2) mesh.uvs2.push_back(V.uv2);
                    if (addUv >= 3) mesh.uvs3.push_back(V.uv3);
                    if (addUv >= 4) mesh.uvs4.push_back(V.uv4);
                    SD::SkinVertex sv;
                    if (V.sdef) {
                        // SDEF: keep the bone0/bone1 order (never sorted by weight); C/R0/R1 are stored in the mesh
                        anySdef = true;
                        int q0 = (int)std::lround(V.w[0] * 255.0);
                        q0 = q0 < 0 ? 0 : (q0 > 255 ? 255 : q0);
                        sv.sdef = 1;
                        sv.inf[0] = SD::SkinInfluence((uint8_t)V.j[0], (uint8_t)q0);
                        sv.inf[1] = SD::SkinInfluence((uint8_t)V.j[1], (uint8_t)(255 - q0));
                        sv.inf[2] = SD::SkinInfluence(0, 0);
                        sv.inf[3] = SD::SkinInfluence(0, 0);
                        mesh.sdefC.push_back(V.sdefC);
                        mesh.sdefR0.push_back(V.sdefR0);
                        mesh.sdefR1.push_back(V.sdefR1);
                    }
                    else {
                        std::vector<double> ws(4, 0.0); std::vector<int> js(4, 0);
                        for (int k = 0; k < 4; ++k) { js[k] = V.j[k]; ws[k] = V.w[k]; }
                        if (!SD::AnimPackWeights(ws, js, (int)mesh.vertices.size(), sv, err)) return false;
                        mesh.sdefC.push_back(SD::Vec3(0.0, 0.0, 0.0));
                        mesh.sdefR0.push_back(SD::Vec3(0.0, 0.0, 0.0));
                        mesh.sdefR1.push_back(SD::Vec3(0.0, 0.0, 0.0));
                    }
                    mesh.skin.push_back(std::move(sv));
                }
                if (!anySdef) { mesh.sdefC.clear(); mesh.sdefR0.clear(); mesh.sdefR1.clear(); }
                if (mesh.skin.size() != mesh.vertices.size()) return PmxFail(err, "mesh skin size mismatch");

                mesh.triangles.reserve((size_t)triCount);
                for (int32_t t = 0; t < triCount; ++t) {
                    const int32_t a = faces[(size_t)(faceCursor + t * 3 + 0)];
                    const int32_t b = faces[(size_t)(faceCursor + t * 3 + 1)];
                    const int32_t c = faces[(size_t)(faceCursor + t * 3 + 2)];
                    // Reverse the winding (left-handed -> right-handed)
                    mesh.triangles.push_back(SD::Int3(remap[a], remap[c], remap[b]));
                }
                faceCursor += surfCount;
                meshRemaps.push_back(std::move(remap));
                pack.skinnedMeshes.push_back(std::move(mesh));
            }

            if (faceCursor != idxCount) return PmxFail(err, "material surface counts do not sum to total");
            // ---- Morphs: vertex (type 1) / base UV (type 7) / material (type 8) -> their respective destinations ----
            struct PMorph { std::string name; std::vector<int32_t> verts; std::vector<SD::Vec3> deltas; };
            struct PUvMorph { std::string name; std::vector<int32_t> verts; std::vector<SD::TexCoord> deltas; };
            struct PUvAddMorph { std::string name; int channel; std::vector<int32_t> verts; std::vector<SD::TexCoord> deltas; };
            struct PMatMorph { std::string name; std::vector<SD::MaterialMorphOffset> offsets; };
            std::vector<PMorph> vmorphs;
            std::vector<PUvMorph> uvmorphs;
            std::vector<PUvAddMorph> uvaddMorphs;
            std::vector<PMatMorph> matMorphs;
            int morphTypeCount[11] = { 0,0,0,0,0,0,0,0,0,0,0 };   // Diagnostics: count per morph type
            int32_t mcount2 = 0;
            if (!PmxI32(in, mcount2, err)) return false;
            for (int32_t mi = 0; mi < mcount2; ++mi) {
                std::string morphName, morphNameE;
                if (!PmxText(in, enc, morphName, err) || !PmxText(in, enc, morphNameE, err)) return false;
                uint8_t panel, type;
                if (!PmxU8(in, panel, err) || !PmxU8(in, type, err)) return false;
                int32_t offc; if (!PmxI32(in, offc, err)) return false;
                PMorph pm;
                PUvMorph pum;
                PUvAddMorph pua;
                bool isVertex = false;
                bool isUv = false;
                bool isUvAdd = false;
                for (int32_t o = 0; o < offc; ++o) {
                    if (type >= 0 && type <= 10) ++morphTypeCount[(size_t)type];
                    if (type == 0 || type == 9) {   // group / flip
                        int32_t idx; float r;
                        if (!PmxIndex(in, morS, true, idx, err) || !PmxF32(in, r, err)) return false;
                    }
                    else if (type == 1) {   // Vertex morph: global vertex index plus position delta (mirrored and scaled)
                        if (!isVertex) { pm.name = morphName.empty() ? morphNameE : morphName; isVertex = true; }
                        int32_t idx; double d[3];
                        if (!PmxIndex(in, vixS, false, idx, err) || !PmxFVec3D(in, d, err)) return false;
                        pm.verts.push_back(idx);
                        pm.deltas.push_back(PmxPos(SD::Vec3(d[0], d[1], d[2])));
                    }
                    else if (type == 7) {   // Base UV morph (TEXCOORD_0): the first two components of the vec4 are the u,v deltas
                        if (!isUv) { pum.name = morphName.empty() ? morphNameE : morphName; isUv = true; }
                        int32_t idx; double d[4];
                        if (!PmxIndex(in, vixS, false, idx, err) || !PmxFVec4(in, d, err)) return false;
                        pum.verts.push_back(idx);
                        pum.deltas.push_back(SD::TexCoord(d[0], d[1]));
                    }
                    else if (type == 3 || type == 4 || type == 5 || type == 6) {   // Extra UV morphs (UVA1-4)
                        if (!isUvAdd) {
                            pua.name = morphName.empty() ? morphNameE : morphName;
                            pua.channel = (int)type - 3;   // 0..3 maps to UVA1..UVA4
                            isUvAdd = true;
                        }
                        int32_t idx; double d[4];
                        if (!PmxIndex(in, vixS, false, idx, err) || !PmxFVec4(in, d, err)) return false;
                        pua.verts.push_back(idx);
                        pua.deltas.push_back(SD::TexCoord(d[0], d[1]));
                    }
                    else if (type == 2) {   // bone morph
                        int32_t idx; double t[3], q[4];
                        if (!PmxIndex(in, boneS, true, idx, err) || !PmxFVec3D(in, t, err) || !PmxFVec4(in, q, err)) return false;
                    }
                    else if (type == 8) {   // Material morph: collected into matMorphs
                        int32_t idx; uint8_t ot; float shin, es;
                        double diff[4], spec[3], amb[3], edge[4], tTex[4], tSph[4], tToon[4];
                        if (!PmxIndex(in, matS, true, idx, err) || !PmxU8(in, ot, err)) return false;
                        if (!PmxFVec4(in, diff, err) || !PmxFVec3D(in, spec, err) || !PmxF32(in, shin, err)) return false;
                        if (!PmxFVec3D(in, amb, err) || !PmxFVec4(in, edge, err) || !PmxF32(in, es, err)) return false;
                        if (!PmxFVec4(in, tTex, err) || !PmxFVec4(in, tSph, err) || !PmxFVec4(in, tToon, err)) return false;
                        // A material morph sharing its name with a vertex morph is merged into the same record (appended by name)
                        const std::string mmName = morphName.empty() ? morphNameE : morphName;
                        PMatMorph* mmp = nullptr;
                        for (auto& x : matMorphs)
                            if (x.name == mmName) { mmp = &x; break; }
                        if (!mmp) { matMorphs.emplace_back(); mmp = &matMorphs.back(); mmp->name = mmName; }
                        SD::MaterialMorphOffset off;
                        off.materialIndex = idx;
                        off.op = ot;
                        off.shininess = (double)shin;
                        off.edgeSize = (double)es;
                        for (int k = 0; k < 4; ++k) {
                            off.diffuse[k] = diff[k]; off.edgeColor[k] = edge[k];
                            off.texTint[k] = tTex[k]; off.sphereTint[k] = tSph[k]; off.toonTint[k] = tToon[k];
                        }
                        for (int k = 0; k < 3; ++k) { off.specular[k] = spec[k]; off.ambient[k] = amb[k]; }
                        mmp->offsets.push_back(off);
                    }
                    else if (type == 10) {   // impulse
                        int32_t idx; uint8_t local; double v[3], tq[3];
                        if (!PmxIndex(in, rigS, true, idx, err) || !PmxU8(in, local, err) ||
                            !PmxFVec3D(in, v, err) || !PmxFVec3D(in, tq, err)) return false;
                    }
                    else return PmxFail(err, "unknown morph type");
                }
                if (isVertex) vmorphs.push_back(std::move(pm));
                if (isUv) uvmorphs.push_back(std::move(pum));
                if (isUvAdd) uvaddMorphs.push_back(std::move(pua));
            }
            std::printf("  [PMX] morph types: vertex=%d uv=%d uvAdd=%d mat=%d (type0=%d b=%d u1=%d u2=%d u3=%d u4=%d grp=%d imp=%d)\n",
                morphTypeCount[1], morphTypeCount[7],
                morphTypeCount[3] + morphTypeCount[4] + morphTypeCount[5] + morphTypeCount[6],
                morphTypeCount[8], morphTypeCount[0], morphTypeCount[2],
                morphTypeCount[3], morphTypeCount[4], morphTypeCount[5], morphTypeCount[6],
                morphTypeCount[9], morphTypeCount[10]);
            // Unified morph name table (vertices plus UVs, order-preserving deduplication) so every mesh has morphs in the same order and with the same names,
// since otherwise meshes with different morph counts would end up with misaligned morphWeights indices.
            std::vector<std::string> morphOrder;
            auto addMorphName = [&](const std::string& n) {
                for (const auto& s : morphOrder) if (s == n) return;
                morphOrder.push_back(n);
                };
            for (const auto& pm : vmorphs) addMorphName(pm.name);
            for (const auto& pu : uvmorphs) addMorphName(pu.name);
            for (const auto& pa : uvaddMorphs) addMorphName(pa.name);
            auto findVertMorph = [&](const std::string& n) -> const PMorph* {
                for (const auto& pm : vmorphs) if (pm.name == n) return &pm;
                return nullptr;
                };
            auto findUvMorph = [&](const std::string& n) -> const PUvMorph* {
                for (const auto& pu : uvmorphs) if (pu.name == n) return &pu;
                return nullptr;
                };
            auto findUvAdd = [&](const std::string& n, int ch) -> const PUvAddMorph* {
                for (const auto& pa : uvaddMorphs) if (pa.name == n && pa.channel == ch) return &pa;
                return nullptr;
                };

            for (size_t m = 0; m < pack.skinnedMeshes.size(); ++m) {
                SD::SkinnedMesh& mesh = pack.skinnedMeshes[m];
                const auto& remap = meshRemaps[m];
                mesh.morphs.clear();
                mesh.morphs.reserve(morphOrder.size());
                for (const auto& name : morphOrder) {
                    SD::MorphTarget mt;
                    mt.name = name;
                    mt.positionDelta.assign(mesh.vertices.size(), SD::Vec3(0.0, 0.0, 0.0));
                    mt.uvDelta.assign(mesh.uvs.size(), SD::TexCoord(0.0, 0.0));
                    if (!mesh.uvs1.empty()) mt.uvDelta1.assign(mesh.uvs1.size(), SD::TexCoord(0.0, 0.0));
                    if (!mesh.uvs2.empty()) mt.uvDelta2.assign(mesh.uvs2.size(), SD::TexCoord(0.0, 0.0));
                    if (!mesh.uvs3.empty()) mt.uvDelta3.assign(mesh.uvs3.size(), SD::TexCoord(0.0, 0.0));
                    if (!mesh.uvs4.empty()) mt.uvDelta4.assign(mesh.uvs4.size(), SD::TexCoord(0.0, 0.0));
                    if (const PMorph* pv = findVertMorph(name)) {
                        for (size_t k = 0; k < pv->verts.size(); ++k) {
                            auto it = remap.find(pv->verts[k]);
                            if (it != remap.end()) mt.positionDelta[(size_t)it->second] = pv->deltas[k];
                        }
                    }
                    if (const PUvMorph* pu = findUvMorph(name)) {
                        for (size_t k = 0; k < pu->verts.size(); ++k) {
                            auto it = remap.find(pu->verts[k]);
                            if (it != remap.end()) mt.uvDelta[(size_t)it->second] = pu->deltas[k];
                        }
                    }
                    auto fillUvAdd = [&](int ch, std::vector<SD::TexCoord>& target) {
                        if (target.empty()) return;
                        if (const PUvAddMorph* pa = findUvAdd(name, ch)) {
                            for (size_t k = 0; k < pa->verts.size(); ++k) {
                                auto it = remap.find(pa->verts[k]);
                                if (it != remap.end()) target[(size_t)it->second] = pa->deltas[k];
                            }
                        }
                        };
                    fillUvAdd(0, mt.uvDelta1);
                    fillUvAdd(1, mt.uvDelta2);
                    fillUvAdd(2, mt.uvDelta3);
                    fillUvAdd(3, mt.uvDelta4);
                    mesh.morphs.push_back(std::move(mt));
                }
            }

            // Write material morphs into the pack (names are kept so the runtime can match VMD expression tracks by name)
            pack.materialMorphs.reserve(matMorphs.size());
            for (auto& mm : matMorphs) {
                SD::MaterialMorph t;
                t.name = mm.name;
                t.offsets = std::move(mm.offsets);
                pack.materialMorphs.push_back(std::move(t));
            }

            int32_t frmc = 0;
            if (!PmxI32(in, frmc, err)) return false;
            for (int32_t fi = 0; fi < frmc; ++fi) {
                std::string s;
                if (!PmxText(in, enc, s, err) || !PmxText(in, enc, s, err)) return false;
                uint8_t special; if (!PmxU8(in, special, err)) return false;
                int32_t ec; if (!PmxI32(in, ec, err)) return false;
                for (int32_t e = 0; e < ec; ++e) {
                    uint8_t et; int32_t idx;
                    if (!PmxU8(in, et, err)) return false;
                    if (!PmxIndex(in, et == 0 ? boneS : morS, true, idx, err)) return false;
                }
            }
            int32_t rbcount = 0;
            if (!PmxI32(in, rbcount, err)) return false;
            for (int32_t ri = 0; ri < rbcount; ++ri) {
                std::string s;
                if (!PmxText(in, enc, s, err) || !PmxText(in, enc, s, err)) return false;
                int32_t bIdx; uint8_t grp; uint16_t nocol; uint8_t shape; SD::Vec3 sz, pos, rot;
                float mass, ld, ad, rest, fric; uint8_t mode;
                if (!PmxIndex(in, boneS, true, bIdx, err) || !PmxU8(in, grp, err) || !PmxU16(in, nocol, err) || !PmxU8(in, shape, err)) return false;
                if (!PmxFVec3(in, sz, err) || !PmxFVec3(in, pos, err) || !PmxFVec3(in, rot, err)) return false;
                if (!PmxF32(in, mass, err) || !PmxF32(in, ld, err) || !PmxF32(in, ad, err) ||
                    !PmxF32(in, rest, err) || !PmxF32(in, fric, err) || !PmxU8(in, mode, err)) return false;
            }
            int32_t jcount = 0;
            if (!PmxI32(in, jcount, err)) return false;
            for (int32_t ji = 0; ji < jcount; ++ji) {
                std::string s;
                if (!PmxText(in, enc, s, err) || !PmxText(in, enc, s, err)) return false;
                uint8_t type; int32_t ra, rb; SD::Vec3 pos, rot, pmin, pmax, rmin, rmax, sp, sr;
                if (!PmxU8(in, type, err) || !PmxIndex(in, rigS, true, ra, err) || !PmxIndex(in, rigS, true, rb, err)) return false;
                if (!PmxFVec3(in, pos, err) || !PmxFVec3(in, rot, err) || !PmxFVec3(in, pmin, err) || !PmxFVec3(in, pmax, err)) return false;
                if (!PmxFVec3(in, rmin, err) || !PmxFVec3(in, rmax, err) || !PmxFVec3(in, sp, err) || !PmxFVec3(in, sr, err)) return false;
            }
            // 2.1 SoftBody is the last section and Phase 1 does not need it, so parsing ends here (nothing is read, avoiding spurious layout-mismatch reports).
            if (pack.skeletons.empty() && !skel.bones.empty()) pack.skeletons.push_back(std::move(skel));
            if (pack.skinnedMeshes.empty()) return PmxFail(err, "no geometry imported from PMX");
            if (!twarn.empty()) err += "PMX warn: " + twarn;
            return true;
        }
    }
}
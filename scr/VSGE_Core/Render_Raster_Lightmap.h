#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_Raster_Type.h"
#include "Version.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- LightMap pre-baking / sampling / caching (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            using ShadowCfg = Mathematics_and_Physics::Config::RenderRasterShadow;

            // ================== LightMap pre-baking (static scene direct light plus environment) ==================
            struct LightMap {
                SceneData::Texture2D atlas;        // RGB8 atlas holding irradiance already multiplied by the albedo texture
                std::vector<SceneData::TexCoord> uvPerTri;  // Atlas UV of every static triangle (3 vertices)
                bool ready;
                LightMap() : ready(false) {}
            };
            // Sampling: given the global triangle index and barycentric coordinates
            static Vec3 SampleLightMap(const LightMap& lm, int triGlobal, double w0, double w1, double w2) {
                if (!lm.ready || triGlobal < 0 || triGlobal >= (int)lm.uvPerTri.size())
                    return Vec3(0.0, 0.0, 0.0);
                const SceneData::TexCoord& uv = lm.uvPerTri[triGlobal];
                // Currently all three uvPerTri points share one coordinate (the bbox top-left corner) and w is not subdivided; this can later be extended to 3 UVs
                (void)w0; (void)w1; (void)w2;
                return SceneData::SampleTextureNearest(lm.atlas, uv.u, uv.v);
            }
            // LightMap path shading: returns true when the lightmap is used (the caller then skips the dynamic light in ShadeTri).
// lmc already contains albedo (multiplied in during baking), hence ar = ag = ab = 1; diffuse is taken straight from lmc.
// Emissive and a simplified base (ao*0.25) are kept, and specular is set to 0 (direct light is already baked in).
            static bool ShadeLightmapPath(const LightMap& lm, const std::vector<int>& triOffsets,
                const TriJob& job, const Vec3& emissive, double ao,
                float& er, float& eg, float& eb,
                float& br, float& bg, float& bb,
                float& dr, float& dg, float& db,
                float& sr, float& sg, float& sb) {
                if (!lm.ready || job.kind != 0) return false;
                if (job.meshId < 0 || job.meshId >= (int)triOffsets.size() - 1) return false;
                const int gtri = triOffsets[job.meshId] + job.triId;
                const Vec3 lmc = SampleLightMap(lm, gtri, 1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0);
                er = (float)Clamp(emissive.x, 0.0, 1.0);
                eg = (float)Clamp(emissive.y, 0.0, 1.0);
                eb = (float)Clamp(emissive.z, 0.0, 1.0);
                const float base = (float)(ao * 0.25);
                br = bg = bb = base;
                dr = (float)Clamp(lmc.x, 0.0, 1.0);
                dg = (float)Clamp(lmc.y, 0.0, 1.0);
                db = (float)Clamp(lmc.z, 0.0, 1.0);
                sr = sg = sb = 0.0f;
                return true;
            }

            // One small patch per static triangle: simple bbox packing (not optimal, but stable and free of overlap)
            static bool PackLightmapAtlas(const SceneData::Scene& scene,
                int patchSize, int atlasSize, LightMap& lm, std::string& err) {
                err.clear();
                lm = LightMap();
                int cursorX = 0, cursorY = 0, rowH = 0;
                lm.atlas.width = atlasSize;
                lm.atlas.height = atlasSize;
                lm.atlas.channels = 3;
                lm.atlas.data.assign((size_t)atlasSize * atlasSize * 3, 0);
                int total = 0;
                for (const auto& m : scene.staticMeshes) total += (int)m.indices.size();
                lm.uvPerTri.resize((size_t)total);

                int triGlobal = 0;
                for (const auto& mesh : scene.staticMeshes) {
                    for (int t = 0; t < (int)mesh.indices.size(); ++t) {
                        if (cursorX + patchSize > atlasSize) { cursorX = 0; cursorY += rowH; rowH = 0; }
                        if (cursorY + patchSize > atlasSize) { err = "lightmap atlas overflow"; return false; }
                        const double u0 = (double)cursorX / atlasSize;
                        const double v0 = (double)cursorY / atlasSize;
                        const double u1 = (double)(cursorX + patchSize - 1) / atlasSize;
                        const double v1 = (double)(cursorY + patchSize - 1) / atlasSize;
                        lm.uvPerTri[triGlobal + t].u = u0; lm.uvPerTri[triGlobal + t].v = v0; // Placeholder: all 3 points share the same UV
                        (void)u1; (void)v1;
                        cursorX += patchSize;
                        rowH = std::max(rowH, patchSize);
                    }
                    triGlobal += (int)mesh.indices.size();
                }
                lm.ready = true;
                return true;
            }

            // Baking: direct light (directional plus point/spot) is evaluated at the centroid or the mean of the three vertices of each static triangle and multiplied by the albedo texture
            static bool BakeLightMap(const SceneData::Scene& scene,
                const ShadowCfg* shadowCfg, int patchSize, int atlasSize,
                LightMap& lm, std::string& err) {
                (void)(shadowCfg);
                err.clear();
                if (!PackLightmapAtlas(scene, patchSize, atlasSize, lm, err)) return false;

                const int ps = std::max(1, patchSize);
                int triGlobal = 0;
                for (const auto& mesh : scene.staticMeshes) {
                    const SceneData::Material& mat =
                        (mesh.materialId >= 0 && mesh.materialId < (int)scene.materials.size())
                        ? scene.materials[mesh.materialId] : SceneData::Material();
                    for (int t = 0; t < (int)mesh.indices.size(); ++t) {
                        const auto& idx = mesh.indices[t];
                        const Vec3 a = mesh.vertices[idx.a];
                        const Vec3 b = mesh.vertices[idx.b];
                        const Vec3 c = mesh.vertices[idx.c];
                        const Vec3 centroid = Mul(Add(Add(a, b), c), 1.0 / 3.0);
                        const Vec3 n = Normalize(Cross(Sub(b, a), Sub(c, a)));
                        Vec3 col(0.0, 0.0, 0.0);
                        for (const auto& L : scene.lights) {
                            Vec3 wi;
                            double dist, atten, intensity;
                            if (!Common::SampleLightRaster(L, centroid, wi, dist, atten, intensity)) continue;
                            const double d = std::max(0.0, Dot(n, wi));
                            if (d > 0.0)
                                col = Add(col, Mul(L.color, d * intensity * atten * INV_PI));
                        }
                        // The albedo texture is sampled at the triangle UV center (the material albedo is used when there is no texture)
                        Vec3 alb = mat.albedo;
                        if (mat.albedoTex >= 0 && mat.albedoTex < (int)scene.textures.size() && !mesh.uvs.empty()) {
                            const double uu = (mesh.uvs[idx.a].u + mesh.uvs[idx.b].u + mesh.uvs[idx.c].u) / 3.0;
                            const double vv = (mesh.uvs[idx.a].v + mesh.uvs[idx.b].v + mesh.uvs[idx.c].v) / 3.0;
                            alb = SceneData::SampleTextureNearest(scene.textures[mat.albedoTex], uu, vv);
                        }
                        col = CMul(alb, col);
                        // Write the patchSize x patchSize patch
                        const double u0 = lm.uvPerTri[triGlobal + t].u;
                        const double v0 = lm.uvPerTri[triGlobal + t].v;
                        const int px0 = (int)std::lround(u0 * atlasSize);
                        const int py0 = (int)std::lround(v0 * atlasSize);
                        for (int yy = 0; yy < ps; ++yy)
                            for (int xx = 0; xx < ps; ++xx) {
                                unsigned char* p = &lm.atlas.data[(size_t)((py0 + yy) * atlasSize + (px0 + xx)) * 3];
                                p[0] = (unsigned char)(Clamp(col.x, 0.0, 1.0) * 255.0 + 0.5);
                                p[1] = (unsigned char)(Clamp(col.y, 0.0, 1.0) * 255.0 + 0.5);
                                p[2] = (unsigned char)(Clamp(col.z, 0.0, 1.0) * 255.0 + 0.5);
                            }
                    }
                    triGlobal += (int)mesh.indices.size();
                }
                lm.ready = true;
                return true;
            }

            // ================== LightMap caching ==================
            struct LightMapCache {
                const SceneData::Scene* scene = nullptr;
                std::string version;          // Version::current (baking algorithm version)
                size_t geomHash = 0;          // Hash of static geometry, materials and lights
                int patch = 0, atlas = 0;
                LightMap lm;
                bool valid = false;
            };
            static size_t HashRange(size_t h, const void* p, size_t n) {
                const unsigned char* b = (const unsigned char*)p;
                for (size_t i = 0; i < n; ++i) { h ^= b[i]; h *= 1099511628211ULL; }
                return h;
            }
            static size_t LightmapSceneHash(const SceneData::Scene& scene) {
                size_t h = 1469598103934665603ULL;
                for (const auto& m : scene.staticMeshes) {
                    h = HashRange(h, &m.materialId, sizeof(int));
                    h = HashRange(h, m.vertices.data(), m.vertices.size() * sizeof(SceneData::Vec3));
                    h = HashRange(h, m.indices.data(), m.indices.size() * sizeof(SceneData::Int3));
                    h = HashRange(h, m.uvs.data(), m.uvs.size() * sizeof(SceneData::TexCoord));
                }
                for (const auto& m : scene.materials) {
                    h = HashRange(h, &m.albedo, sizeof(SceneData::Vec3));
                    h = HashRange(h, &m.albedoTex, sizeof(int));
                    h = HashRange(h, &m.emissive, sizeof(SceneData::Vec3));
                    h = HashRange(h, &m.emissiveTex, sizeof(int));
                }
                for (const auto& L : scene.lights) {
                    h = HashRange(h, &L.type, sizeof(int));
                    h = HashRange(h, &L.direction, sizeof(SceneData::Vec3));
                    h = HashRange(h, &L.intensity, sizeof(double));
                }
                return h;
            }
            // Cached baking: automatically invalidated and rebaked when the scene geometry/materials/lights or the algorithm version changes
            static bool BakeLightMapCached(const SceneData::Scene& scene,
                const ShadowCfg* shadowCfg, int patchSize, int atlasSize,
                LightMapCache& cache, LightMap& lm, std::string& err) {
                err.clear();
                const size_t h = LightmapSceneHash(scene);
                if (cache.valid && cache.scene == &scene && cache.geomHash == h
                    && cache.patch == patchSize && cache.atlas == atlasSize
                    && cache.version == Version::current) {
                    lm = cache.lm;
                    return true;
                }
                if (!BakeLightMap(scene, shadowCfg, patchSize, atlasSize, cache.lm, err))
                    return false;
                cache.scene = &scene;
                cache.version = Version::current;
                cache.geomHash = h;
                cache.patch = patchSize;
                cache.atlas = atlasSize;
                cache.valid = true;
                lm = cache.lm;
                return true;
            }
        }
    }
}
#pragma warning(pop)
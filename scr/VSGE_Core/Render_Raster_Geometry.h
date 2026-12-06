#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_Raster_Type.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- geometry acquisition / job construction / patch-UV helpers (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            // Parameter switches moved into Config; only type aliases inside the function bodies remain here.
            using FlashOptCfg = Mathematics_and_Physics::Config::RenderRasterOpt;
            using FlashStats = RasterStats;

            static void FetchTriangle(const SceneData::Scene& scene, const TriJob& job,
                Vec3& a, Vec3& b, Vec3& c, int& matId) {
                if (job.kind == 0) {
                    const auto& mesh = scene.staticMeshes[job.meshId];
                    const auto& idx = mesh.indices[job.triId];
                    a = mesh.vertices[idx.a]; b = mesh.vertices[idx.b]; c = mesh.vertices[idx.c];
                    matId = mesh.materialId;
                }
                else {
                    const auto& obj = scene.dynamicObjects[job.meshId];
                    const auto& idx = obj.indices[job.triId];
                    a = Common::TransformDynamicVertex(obj, obj.vertices[idx.a]);
                    b = Common::TransformDynamicVertex(obj, obj.vertices[idx.b]);
                    c = Common::TransformDynamicVertex(obj, obj.vertices[idx.c]);
                    matId = obj.materialId;
                }
                if (job.instId >= 0 && job.instId < (int)scene.instances.size()) {
                    const auto& ins = scene.instances[job.instId];
                    a = SceneData::TransformPointM(ins.transform, a);
                    b = SceneData::TransformPointM(ins.transform, b);
                    c = SceneData::TransformPointM(ins.transform, c);
                    if (ins.materialOverride >= 0) matId = ins.materialOverride;
                }
            }

            // Static mesh bounding sphere (center plus radius), used for the conservative range-loading cull test
            static void MeshBounds(const SceneData::StaticMesh& mesh, Vec3& center, double& radius) {
                center = Vec3(0.0, 0.0, 0.0);
                radius = 0.0;
                if (mesh.vertices.empty()) return;
                double nx = 1e30, ny = 1e30, nz = 1e30;
                double xx = -1e30, xy = -1e30, xz = -1e30;
                for (const auto& v : mesh.vertices) {
                    nx = std::min(nx, v.x); ny = std::min(ny, v.y); nz = std::min(nz, v.z);
                    xx = std::max(xx, v.x); xy = std::max(xy, v.y); xz = std::max(xz, v.z);
                }
                center = Vec3((nx + xx) * 0.5, (ny + xy) * 0.5, (nz + xz) * 0.5);
                const double dx = xx - nx, dy = xy - ny, dz = xz - nz;
                radius = 0.5 * std::sqrt(dx * dx + dy * dy + dz * dz);
            }

            static void BuildJobs(const SceneData::Scene& scene, const FlashOptCfg* opt,
                std::vector<TriJob>& jobs, FlashStats* stats) {
                jobs.clear();
                FlashOptCfg optDefault;
                const FlashOptCfg& o = (opt != nullptr) ? *opt : optDefault;

                // Instancing deduplication: meshes with identical geometry and material render identically, so they are merged into a single draw
                std::map<std::pair<long long, long long>, int> geoSeen;
                for (int m = 0; m < (int)scene.staticMeshes.size(); ++m) {
                    const auto& mesh = scene.staticMeshes[m];
                    if (o.rangeLoad && !mesh.vertices.empty()) {
                        // Conservative test: cull only when the bounding sphere lies entirely outside the radius, so boundary jitter never makes objects pop in and out
                        Vec3 c; double r = 0.0;
                        MeshBounds(mesh, c, r);
                        const Vec3 d = Sub(c, scene.camera.position);
                        if (Len(d) - r > o.rangeRadius) {
                            if (stats) stats->meshesCulledByRange++;
                            continue;
                        }
                    }
                    if (o.instancing && !mesh.vertices.empty()) {
                        const Vec3& v0 = mesh.vertices[0];
                        const long long h0 = (long long)(v0.x * 1024.0) * 73856093LL
                            ^ (long long)(v0.y * 1024.0) * 19349663LL
                            ^ (long long)(v0.z * 1024.0) * 83492791LL;
                        const std::pair<long long, long long> k(
                            (long long)mesh.indices.size() * 1000003LL + (long long)mesh.materialId,
                            (long long)mesh.vertices.size() * 31LL + h0);
                        if (geoSeen.find(k) != geoSeen.end()) {
                            if (stats) stats->instancesMerged++;
                            continue;
                        }
                        geoSeen[k] = m;
                    }
                    for (int t = 0; t < (int)mesh.indices.size(); ++t)
                        jobs.push_back(TriJob(0, m, t));
                }
                for (int di = 0; di < (int)scene.dynamicObjects.size(); ++di)
                    for (int t = 0; t < (int)scene.dynamicObjects[di].indices.size(); ++t)
                        jobs.push_back(TriJob(1, di, t));

                // Explicit instance placement: the transform is applied to the source world coordinates
                for (int ii = 0; ii < (int)scene.instances.size(); ++ii) {
                    const auto& ins = scene.instances[ii];
                    if (ins.sourceKind == 0) {
                        if (ins.sourceId < 0 || ins.sourceId >= (int)scene.staticMeshes.size()) continue;
                        for (int t = 0; t < (int)scene.staticMeshes[ins.sourceId].indices.size(); ++t)
                            jobs.push_back(TriJob(0, ins.sourceId, t, ii));
                    }
                    else {
                        if (ins.sourceId < 0 || ins.sourceId >= (int)scene.dynamicObjects.size()) continue;
                        for (int t = 0; t < (int)scene.dynamicObjects[ins.sourceId].indices.size(); ++t)
                            jobs.push_back(TriJob(1, ins.sourceId, t, ii));
                    }
                }
            }

            // ---------------- Patch / UV helpers ----------------
            struct PatchCtx {
                std::vector<std::map<int, std::vector<int>>> staticByTri;
                std::vector<std::map<int, std::vector<int>>> dynByTri;
            };

            static void BuildPatchCtx(const SceneData::Scene& scene, PatchCtx& ctx) {
                ctx.staticByTri.resize(scene.staticMeshes.size());
                for (size_t m = 0; m < scene.staticMeshes.size(); ++m)
                    for (size_t p = 0; p < scene.staticMeshes[m].patches.size(); ++p)
                        ctx.staticByTri[m][scene.staticMeshes[m].patches[p].triIndex].push_back((int)p);
                ctx.dynByTri.resize(scene.dynamicObjects.size());
                for (size_t m = 0; m < scene.dynamicObjects.size(); ++m)
                    for (size_t p = 0; p < scene.dynamicObjects[m].patches.size(); ++p)
                        ctx.dynByTri[m][scene.dynamicObjects[m].patches[p].triIndex].push_back((int)p);
            }

            static void FetchTriData(const SceneData::Scene& scene, const TriJob& job,
                Vec3& a, Vec3& b, Vec3& c, int& matId,
                Int3& idx, const std::vector<SceneData::TexCoord>*& uvs) {
                if (job.kind == 0) {
                    const auto& mesh = scene.staticMeshes[job.meshId];
                    idx = mesh.indices[job.triId];
                    a = mesh.vertices[idx.a];
                    b = mesh.vertices[idx.b];
                    c = mesh.vertices[idx.c];
                    matId = mesh.materialId;
                    uvs = &mesh.uvs;
                }
                else {
                    const auto& obj = scene.dynamicObjects[job.meshId];
                    idx = obj.indices[job.triId];
                    a = Common::TransformDynamicVertex(obj, obj.vertices[idx.a]);
                    b = Common::TransformDynamicVertex(obj, obj.vertices[idx.b]);
                    c = Common::TransformDynamicVertex(obj, obj.vertices[idx.c]);
                    matId = obj.materialId;
                    uvs = &obj.uvs;
                }
            }
            // Takes the per-vertex normals, transforms them to world space (rotation/scale only, translation ignored) and normalizes them.
            static void FetchTriNormals(const SceneData::Scene& scene, const TriJob& job,
                const Int3& idx, Vec3& na, Vec3& nb, Vec3& nc, bool& has) {
                has = false;
                if (job.kind != 1) return;
                const auto& obj = scene.dynamicObjects[job.meshId];
                if (obj.normals.size() != obj.vertices.size()) return;
                const Vec3 zero(0.0, 0.0, 0.0);
                na = Normalize(SceneData::TransformPoint(obj.normals[idx.a], zero, obj.rotation, obj.scale));
                nb = Normalize(SceneData::TransformPoint(obj.normals[idx.b], zero, obj.rotation, obj.scale));
                nc = Normalize(SceneData::TransformPoint(obj.normals[idx.c], zero, obj.rotation, obj.scale));
                has = true;
            }
            static const SceneData::TriPatchBinding* FindAnyPatch(const SceneData::Scene& scene,
                const TriJob& job, const PatchCtx& ctx) {
                const std::map<int, std::vector<int>>* byTri = nullptr;
                const std::vector<SceneData::TriPatchBinding>* pats = nullptr;
                if (job.kind == 0) {
                    byTri = &ctx.staticByTri[job.meshId];
                    pats = &scene.staticMeshes[job.meshId].patches;
                }
                else {
                    byTri = &ctx.dynByTri[job.meshId];
                    pats = &scene.dynamicObjects[job.meshId].patches;
                }
                auto it = byTri->find(job.triId);
                if (it == byTri->end() || it->second.empty()) return nullptr;
                return &(*pats)[it->second[0]];
            }

            static const SceneData::TriPatchBinding* FindPatchForTex(const SceneData::Scene& scene,
                const TriJob& job, const PatchCtx& ctx, int texIndex) {
                if (texIndex < 0) return nullptr;
                const std::map<int, std::vector<int>>* byTri = nullptr;
                const std::vector<SceneData::TriPatchBinding>* pats = nullptr;
                if (job.kind == 0) {
                    byTri = &ctx.staticByTri[job.meshId];
                    pats = &scene.staticMeshes[job.meshId].patches;
                }
                else {
                    byTri = &ctx.dynByTri[job.meshId];
                    pats = &scene.dynamicObjects[job.meshId].patches;
                }
                auto it = byTri->find(job.triId);
                if (it == byTri->end()) return nullptr;
                for (int pi : it->second) {
                    const SceneData::TriPatchBinding& p = (*pats)[pi];
                    if (p.atlasTexId == texIndex || p.textureId == texIndex) return &p;
                }
                return nullptr;
            }

            static void ResolveUVForTri(const SceneData::Scene& scene, const TriJob& job,
                const PatchCtx& ctx, int texIndex,
                const SceneData::TexCoord uvTri[3],
                double w0, double w1, double w2,
                double& u, double& v, int& outTex) {
                const SceneData::TriPatchBinding* p = FindPatchForTex(scene, job, ctx, texIndex);
                Common::ResolveTriPatchUVCommon(p, (p ? 1 : 0), texIndex, uvTri,
                    w0, w1, w2, u, v, outTex);
            }

            static void GetVertexUVsForTex(const SceneData::Scene& scene, const TriJob& job,
                const PatchCtx& ctx, int texIndex,
                const SceneData::TexCoord uvTri[3], SceneData::TexCoord outUV[3]) {
                const SceneData::TriPatchBinding* p = FindPatchForTex(scene, job, ctx, texIndex);
                if (p) {
                    for (int k = 0; k < 3; ++k) outUV[k] = p->uv[p->cornerOfVertex[k]];
                    return;
                }
                outUV[0] = uvTri[0];
                outUV[1] = uvTri[1];
                outUV[2] = uvTri[2];
            }

            static double FlashTriLod(double screenArea, double uvArea,
                const SceneData::Texture2D& tex) {
                if (screenArea <= 1e-12 || uvArea <= 1e-12 || tex.width <= 0 || tex.height <= 0)
                    return 0.0;
                const double texelsPerPixel = uvArea * (double)tex.width * (double)tex.height / screenArea;
                const double lod = 0.5 * std::log2(std::max(texelsPerPixel, 1.0));
                return std::min(lod, (double)(SceneData::MipCount(tex) - 1));
            }
        }
    }
}
#pragma warning(pop)
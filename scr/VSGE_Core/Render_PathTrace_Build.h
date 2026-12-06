#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_PathTrace_Type.h"
#include "Render_PathTrace_Bvh.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Fix: GatherInstanceTrianglesR changed from "called per triangle from the dynamic-object loop" to "called once after all geometry is collected",
//       which prevents instance triangles from being appended twice (the old implementation sat in the inner loop of GatherTrianglesR over dynamic objects; see the anchor below).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            // ================== Material resolution ==================
            static void FillTriMaterialR(Tri& tri, const SceneData::Material& mat) {
                tri.albedo = ToR(mat.albedo);
                tri.emissive = ToR(mat.emissive);
                tri.roughness = (Real)mat.roughness;
                tri.metallic = (Real)mat.metallic;
                tri.ao = (Real)mat.ao;
                tri.opacity = (Real)mat.opacity;
                tri.texId = mat.albedoTex;
                tri.normalId = mat.normalTex;
                tri.roughnessTex = mat.roughnessTex;
                tri.metallicTex = mat.metallicTex;
                tri.aoTex = mat.aoTex;
                tri.emissiveTex = mat.emissiveTex;
                tri.opacityTex = mat.opacityTex;
                SceneData::NormalMode mode = SceneData::NormalSourceMode(mat);
                tri.normalMode = (mode == SceneData::NormalMode::Texture) ? 0
                    : (mode == SceneData::NormalMode::UniformDir) ? 1 : 2;
                tri.normalDir = ToR(mat.normalDir);
                tri.normalStrength = (Real)mat.normalStrength;
                tri.subsurface = (Real)mat.subsurface;
                tri.subsurfaceColor = ToR(mat.subsurfaceColor);
                tri.scatterDistance = (Real)mat.scatterDistance;
                tri.thicknessTex = mat.thicknessTex;
                tri.sigmaA = ToR(mat.sigmaA);
                tri.sigmaSPrime = ToR(mat.sigmaSPrime);
            }

            static void FillTriPatchesR(Tri& tri, const std::vector<SceneData::TriPatchBinding>& patches,
                const std::map<int, std::vector<int>>& byTri, int triIndex) {
                tri.patchCount = 0;
                auto it = byTri.find(triIndex);
                if (it == byTri.end()) return;
                for (int pi : it->second) {
                    if (tri.patchCount >= 8) break;
                    tri.patch[tri.patchCount++] = patches[pi];
                }
            }

            // Append instance triangles to tris (the transform is applied to the source world coordinates)
            static void GatherInstanceTrianglesR(const SceneData::Scene& scene, std::vector<Tri>& tris) {
                for (int ii = 0; ii < (int)scene.instances.size(); ++ii) {
                    const auto& ins = scene.instances[ii];
                    if (ins.sourceKind == 0) {
                        if (ins.sourceId < 0 || ins.sourceId >= (int)scene.staticMeshes.size()) continue;
                        const auto& mesh = scene.staticMeshes[ins.sourceId];
                        int matId = (ins.materialOverride >= 0) ? ins.materialOverride : mesh.materialId;
                        if (matId < 0 || matId >= (int)scene.materials.size()) continue;
                        const auto& mat = scene.materials[matId];
                        std::map<int, std::vector<int>> patchByTri;
                        if (!mesh.patches.empty())
                            for (int pi = 0; pi < (int)mesh.patches.size(); ++pi)
                                patchByTri[mesh.patches[pi].triIndex].push_back(pi);
                        for (int t = 0; t < (int)mesh.indices.size(); ++t) {
                            const auto& idx = mesh.indices[t];
                            Vec3R a = ToR(SceneData::TransformPointM(ins.transform, mesh.vertices[idx.a]));
                            Vec3R b = ToR(SceneData::TransformPointM(ins.transform, mesh.vertices[idx.b]));
                            Vec3R c = ToR(SceneData::TransformPointM(ins.transform, mesh.vertices[idx.c]));
                            Tri tri;
                            tri.v0 = a; tri.v1 = b; tri.v2 = c;
                            tri.pv0 = a; tri.pv1 = b; tri.pv2 = c;
                            tri.n = Normalize(Cross(Sub(b, a), Sub(c, a)));
                            tri.materialId = matId;
                            tri.area = TriangleAreaR(a, b, c);
                            FillTriMaterialR(tri, mat);
                            if (!mesh.uvs.empty()) {
                                tri.uv[0] = mesh.uvs[idx.a];
                                tri.uv[1] = mesh.uvs[idx.b];
                                tri.uv[2] = mesh.uvs[idx.c];
                            }
                            {
                                const Real du1 = (Real)(tri.uv[1].u - tri.uv[0].u);
                                const Real dv1 = (Real)(tri.uv[1].v - tri.uv[0].v);
                                const Real du2 = (Real)(tri.uv[2].u - tri.uv[0].u);
                                const Real dv2 = (Real)(tri.uv[2].v - tri.uv[0].v);
                                tri.uvArea = (Real)0.5 * std::fabs(du1 * dv2 - du2 * dv1);
                            }
                            FillTriPatchesR(tri, mesh.patches, patchByTri, t);
                            tris.push_back(tri);
                        }
                    }
                    else {
                        if (ins.sourceId < 0 || ins.sourceId >= (int)scene.dynamicObjects.size()) continue;
                        const auto& obj = scene.dynamicObjects[ins.sourceId];
                        int matId = (ins.materialOverride >= 0) ? ins.materialOverride : obj.materialId;
                        if (matId < 0 || matId >= (int)scene.materials.size()) continue;
                        const auto& mat = scene.materials[matId];
                        const bool hasPrev = (obj.prevVertices.size() == obj.vertices.size());
                        std::map<int, std::vector<int>> patchByTri;
                        if (!obj.patches.empty())
                            for (int pi = 0; pi < (int)obj.patches.size(); ++pi)
                                patchByTri[obj.patches[pi].triIndex].push_back(pi);
                        for (int t = 0; t < (int)obj.indices.size(); ++t) {
                            const auto& idx = obj.indices[t];
                            Vec3R a = ToR(SceneData::TransformPointM(ins.transform,
                                SceneData::TransformPoint(obj.vertices[idx.a], obj.position, obj.rotation, obj.scale)));
                            Vec3R b = ToR(SceneData::TransformPointM(ins.transform,
                                SceneData::TransformPoint(obj.vertices[idx.b], obj.position, obj.rotation, obj.scale)));
                            Vec3R c = ToR(SceneData::TransformPointM(ins.transform,
                                SceneData::TransformPoint(obj.vertices[idx.c], obj.position, obj.rotation, obj.scale)));
                            Tri tri;
                            tri.v0 = a; tri.v1 = b; tri.v2 = c;
                            if (hasPrev) {
                                tri.pv0 = ToR(SceneData::TransformPointM(ins.transform,
                                    SceneData::TransformPoint(obj.prevVertices[idx.a], obj.position, obj.rotation, obj.scale)));
                                tri.pv1 = ToR(SceneData::TransformPointM(ins.transform,
                                    SceneData::TransformPoint(obj.prevVertices[idx.b], obj.position, obj.rotation, obj.scale)));
                                tri.pv2 = ToR(SceneData::TransformPointM(ins.transform,
                                    SceneData::TransformPoint(obj.prevVertices[idx.c], obj.position, obj.rotation, obj.scale)));
                            }
                            else {
                                tri.pv0 = a; tri.pv1 = b; tri.pv2 = c;
                            }
                            tri.n = Normalize(Cross(Sub(b, a), Sub(c, a)));
                            tri.materialId = matId;
                            tri.area = TriangleAreaR(a, b, c);
                            FillTriMaterialR(tri, mat);
                            if (!obj.uvs.empty()) {
                                tri.uv[0] = obj.uvs[idx.a];
                                tri.uv[1] = obj.uvs[idx.b];
                                tri.uv[2] = obj.uvs[idx.c];
                            }
                            {
                                const Real du1 = (Real)(tri.uv[1].u - tri.uv[0].u);
                                const Real dv1 = (Real)(tri.uv[1].v - tri.uv[0].v);
                                const Real du2 = (Real)(tri.uv[2].u - tri.uv[0].u);
                                const Real dv2 = (Real)(tri.uv[2].v - tri.uv[0].v);
                                tri.uvArea = (Real)0.5 * std::fabs(du1 * dv2 - du2 * dv1);
                            }
                            FillTriPatchesR(tri, obj.patches, patchByTri, t);
                            tris.push_back(tri);
                        }
                    }
                }
            }

            static void GatherTrianglesR(const SceneData::Scene& scene, std::vector<Tri>& tris) {
                tris.clear();
                // Static meshes
                for (const auto& mesh : scene.staticMeshes) {
                    int matId = mesh.materialId;
                    if (matId < 0 || matId >= (int)scene.materials.size()) continue;
                    const auto& mat = scene.materials[matId];
                    std::map<int, std::vector<int>> byTri;
                    if (!mesh.patches.empty())
                        for (int pi = 0; pi < (int)mesh.patches.size(); ++pi)
                            byTri[mesh.patches[pi].triIndex].push_back(pi);
                    for (int ti = 0; ti < (int)mesh.indices.size(); ++ti) {
                        const auto& idx = mesh.indices[ti];
                        Vec3R a = ToR(mesh.vertices[idx.a]);
                        Vec3R b = ToR(mesh.vertices[idx.b]);
                        Vec3R c = ToR(mesh.vertices[idx.c]);
                        Tri tri;
                        tri.v0 = a; tri.v1 = b; tri.v2 = c;
                        tri.pv0 = a; tri.pv1 = b; tri.pv2 = c;
                        tri.n = Normalize(Cross(Sub(b, a), Sub(c, a)));
                        tri.materialId = matId;
                        tri.area = TriangleAreaR(a, b, c);
                        FillTriMaterialR(tri, mat);
                        if (!mesh.uvs.empty()) {
                            tri.uv[0] = mesh.uvs[idx.a];
                            tri.uv[1] = mesh.uvs[idx.b];
                            tri.uv[2] = mesh.uvs[idx.c];
                        }
                        const Real du1 = (Real)(tri.uv[1].u - tri.uv[0].u);
                        const Real dv1 = (Real)(tri.uv[1].v - tri.uv[0].v);
                        const Real du2 = (Real)(tri.uv[2].u - tri.uv[0].u);
                        const Real dv2 = (Real)(tri.uv[2].v - tri.uv[0].v);
                        tri.uvArea = (Real)0.5 * std::fabs(du1 * dv2 - du2 * dv1);
                        FillTriPatchesR(tri, mesh.patches, byTri, ti);
                        tris.push_back(tri);
                    }
                }
                // Dynamic meshes (including the motion blur prev buffer)
                for (const auto& obj : scene.dynamicObjects) {
                    int matId = obj.materialId;
                    if (matId < 0 || matId >= (int)scene.materials.size()) continue;
                    const auto& mat = scene.materials[matId];
                    const bool hasPrev = (obj.prevVertices.size() == obj.vertices.size());
                    std::map<int, std::vector<int>> byTri;
                    if (!obj.patches.empty())
                        for (int pi = 0; pi < (int)obj.patches.size(); ++pi)
                            byTri[obj.patches[pi].triIndex].push_back(pi);
                    for (int ti = 0; ti < (int)obj.indices.size(); ++ti) {
                        const auto& idx = obj.indices[ti];
                        Vec3R a, b, c;
                        if (obj.rigid) {
                            a = ToR(Common::TransformDynamicVertex(obj, obj.vertices[idx.a]));
                            b = ToR(Common::TransformDynamicVertex(obj, obj.vertices[idx.b]));
                            c = ToR(Common::TransformDynamicVertex(obj, obj.vertices[idx.c]));
                        }
                        else {
                            a = ToR(Common::TransformDynamicVertex(obj, obj.vertices[idx.a]));
                            b = ToR(Common::TransformDynamicVertex(obj, obj.vertices[idx.b]));
                            c = ToR(Common::TransformDynamicVertex(obj, obj.vertices[idx.c]));
                        }
                        Tri tri;
                        tri.v0 = a; tri.v1 = b; tri.v2 = c;
                        if (hasPrev) {
                            // prev vertices use the same object TRS (rigid bodies go through comLocal automatically, non-rigid ones are transformed directly)
                            tri.pv0 = ToR(Common::TransformDynamicVertex(obj, obj.prevVertices[idx.a]));
                            tri.pv1 = ToR(Common::TransformDynamicVertex(obj, obj.prevVertices[idx.b]));
                            tri.pv2 = ToR(Common::TransformDynamicVertex(obj, obj.prevVertices[idx.c]));
                        }
                        else {
                            tri.pv0 = a; tri.pv1 = b; tri.pv2 = c;
                        }
                        tri.n = Normalize(Cross(Sub(b, a), Sub(c, a)));
                        tri.materialId = matId;
                        tri.area = TriangleAreaR(a, b, c);
                        FillTriMaterialR(tri, mat);
                        if (!obj.uvs.empty()) {
                            tri.uv[0] = obj.uvs[idx.a];
                            tri.uv[1] = obj.uvs[idx.b];
                            tri.uv[2] = obj.uvs[idx.c];
                        }
                        const Real du1 = (Real)(tri.uv[1].u - tri.uv[0].u);
                        const Real dv1 = (Real)(tri.uv[1].v - tri.uv[0].v);
                        const Real du2 = (Real)(tri.uv[2].u - tri.uv[0].u);
                        const Real dv2 = (Real)(tri.uv[2].v - tri.uv[0].v);
                        tri.uvArea = (Real)0.5 * std::fabs(du1 * dv2 - du2 * dv1);
                        FillTriPatchesR(tri, obj.patches, byTri, ti);
                        tris.push_back(tri);
                    }
                }
                // Fix: instance triangles are appended once after all static/dynamic geometry has been collected (the old implementation sat in the inner dynamic-object loop and appended them repeatedly)
                GatherInstanceTrianglesR(scene, tris);
            }
        }
    }
}
#pragma warning(pop)
#pragma once
#include "BasicHeaders.h"
#include "Render_Raster_Type.h"
#include "Render_Raster_Camera.h"
#include "Render_Raster_Shade.h"
#include "Render_Raster_Geometry.h"
#include "Render_Raster_Raster.h"
#include "Render_Raster_Shadow.h"
#include "Render_Raster_Lightmap.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- per-triangle processing / raster scheduling / point and line rasterization (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
// Covers: ProcessJob, Blend sorting, RasterBand, point/line rasterization and their preparation.
// The RenderFrame entry point and post-processing live in Render_Raster_Render.h.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {
            namespace SD = Mathematics_and_Physics::SceneData;
            using CelCfg = Mathematics_and_Physics::Config::RenderRasterCel;
            using ShadowCfg = Mathematics_and_Physics::Config::RenderRasterShadow;
            using GeomCfg = Mathematics_and_Physics::Config::RenderRasterGeom;
            using FlashOptCfg = Mathematics_and_Physics::Config::RenderRasterOpt;
            using FlashStats = RasterStats;

            // ---------------- ProcessJob ----------------
            static void ProcessJob(const SceneData::Scene& scene, const TriJob& job,
                const CameraBasis& cb, int W, int H,
                bool cullBackfaces, const CelCfg* cel,
                const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ShadowCfg* shadow, const ShadowMap* smp,
                const PatchCtx& pctx, const FlashOptCfg* opt,
                const LightMap* lm, const std::vector<int>* triOffsets,
                TriOut& out, long long& lodCulled) {
                out.valid = false;
                FlashOptCfg optDefault;
                const FlashOptCfg& o = (opt != nullptr) ? *opt : optDefault;

                Vec3 a, b, c;
                int matId = 0;
                Int3 idx;
                const std::vector<SceneData::TexCoord>* uvs = nullptr;
                FetchTriData(scene, job, a, b, c, matId, idx, uvs);

                Vec3 na, nb, nc; bool hasVn = false;
                FetchTriNormals(scene, job, idx, na, nb, nc, hasVn);

                if (matId < 0 || matId >= (int)scene.materials.size()) return;
                const SceneData::Material& mat = scene.materials[matId];
                if (mat.opacity < 1e-3 && mat.opacityTex < 0) return;

                Vec3 albedo = mat.albedo;
                Vec3 emissive = mat.emissive;
                double ao = mat.ao;
                double roughness = mat.roughness;
                double metallic = mat.metallic;
                const int albedoTex = mat.albedoTex;
                const int opacityTex = mat.opacityTex;
                const int emissiveTex = mat.emissiveTex;
                const int aoTex = mat.aoTex;
                const int roughnessTex = mat.roughnessTex;
                const int metallicTex = mat.metallicTex;

                SceneData::TexCoord uvTri[3];
                bool haveUV = false;
                if (uvs && !uvs->empty()) {
                    uvTri[0] = (*uvs)[idx.a];
                    uvTri[1] = (*uvs)[idx.b];
                    uvTri[2] = (*uvs)[idx.c];
                    haveUV = true;
                }
                else {
                    const SceneData::TriPatchBinding* p = FindAnyPatch(scene, job, pctx);
                    if (p) {
                        for (int k = 0; k < 3; ++k) uvTri[k] = p->uv[p->cornerOfVertex[k]];
                        haveUV = true;
                    }
                }

                // Near-plane clipping (Sutherland-Hodgman, single plane): produces a 3- or 4-vertex polygon q[0..vn-1].
                Vec3 q[4];
                SceneData::TexCoord quv[4];
                int vn = 3;
                q[0] = a; q[1] = b; q[2] = c;
                quv[0] = uvTri[0]; quv[1] = uvTri[1]; quv[2] = uvTri[2];
                {
                    const double nz = cb.nearPlane * 1.001;
                    const double dzv[3] = {
                        Dot(Sub(a, cb.pos), cb.fwd),
                        Dot(Sub(b, cb.pos), cb.fwd),
                        Dot(Sub(c, cb.pos), cb.fwd) };
                    const Vec3 P[3] = { a, b, c };
                    const SceneData::TexCoord U[3] = { uvTri[0], uvTri[1], uvTri[2] };
                    int inCnt = 0;
                    for (int k = 0; k < 3; ++k) if (dzv[k] > nz) ++inCnt;
                    if (inCnt == 0) return;                       // Entirely behind the camera, hence invisible
                    if (inCnt < 3) {
                        vn = 0;
                        for (int k = 0; k < 3; ++k) {
                            const int k2 = (k + 1) % 3;
                            const bool in1 = (dzv[k] > nz);
                            const bool in2 = (dzv[k2] > nz);
                            if (in1) { q[vn] = P[k]; quv[vn] = U[k]; ++vn; }
                            if (in1 != in2) {
                                const double t = (nz - dzv[k]) / (dzv[k2] - dzv[k]);
                                q[vn] = Add(P[k], Mul(Sub(P[k2], P[k]), t));
                                quv[vn].u = U[k].u + (U[k2].u - U[k].u) * t;
                                quv[vn].v = U[k].v + (U[k2].v - U[k].v) * t;
                                ++vn;
                            }
                        }
                        if (vn < 3) return;
                    }
                }

                VertexOut vq[4];
                for (int k = 0; k < vn; ++k)
                    if (!ProjectVertex(cb, q[k], W, H, vq[k])) return;
                // Screen coordinate guard: the perspective divide near the near plane can throw coordinates hundreds of screens away, so clamp them to one screen outside the view
                for (int k = 0; k < vn; ++k) {
                    vq[k].x = std::max(-(float)W, std::min((float)(2 * W), vq[k].x));
                    vq[k].y = std::max(-(float)H, std::min((float)(2 * H), vq[k].y));
                }
                if (cullBackfaces && SignedArea2D(vq[0], vq[1], vq[2]) <= 0.0f) return;

                double areaSum = (double)std::fabs(SignedArea2D(vq[0], vq[1], vq[2]));
                if (vn >= 4) areaSum += (double)std::fabs(SignedArea2D(vq[0], vq[2], vq[3]));
                const double screenArea = 0.5 * areaSum;
                // Detail LOD: triangles whose screen projection is tiny contribute almost nothing, so they are culled outright for a higher frame rate.
                if (o.lodEnabled) {
                    const double thr = o.lodAreaThreshold * (o.lodFade ? (1.0 - o.lodHysteresis) : 1.0);
                    if (screenArea < thr) {
                        ++lodCulled;
                        return;
                    }
                }
                const double uvArea = 0.5 * std::fabs(
                    (quv[1].u - quv[0].u) * (quv[2].v - quv[0].v) -
                    (quv[2].u - quv[0].u) * (quv[1].v - quv[0].v));

                Vec3 ng = Normalize(Cross(Sub(q[1], q[0]), Sub(q[2], q[0])));
                // Smooth shading: per-vertex normals are preferred (they remove hard edges and shading jaggies between box segments); otherwise face normals are used
                Vec3 shadingN[3];
                shadingN[0] = hasVn ? na : ng;
                shadingN[1] = hasVn ? nb : ng;
                shadingN[2] = hasVn ? nc : ng;
                
                const SceneData::NormalMode nm = SceneData::NormalSourceMode(mat);
                if (nm != SceneData::NormalMode::Compute) {
                    Vec3 T, B, Nt;
                    if (haveUV) {
                        SceneData::ComputeTBN(quv[0], quv[1], quv[2],
                            Sub(q[1], q[0]), Sub(q[2], q[0]), T, B, Nt);
                    }
                    else {
                        Vec3 helper = (std::fabs(ng.x) > 0.9) ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
                        T = Normalize(Cross(helper, ng));
                        B = Cross(ng, T);
                        Nt = ng;
                    }
                    Vec3 localDir(0, 0, 1);
                    if (nm == SceneData::NormalMode::UniformDir) {
                        localDir = mat.normalDir;
                    }
                    else {
                        double u, v; int tex = mat.normalTex;
                        ResolveUVForTri(scene, job, pctx, mat.normalTex, quv,
                            1.0 / 3.0, 1.0 / 3.0, 1.0 / 3.0, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            const double lod = FlashTriLod(screenArea, uvArea, scene.textures[tex]);
                            localDir = SceneData::SampleNormalMapTrilinear(scene.textures[tex], u, v, lod);
                        }
                    }
                    if (Dot(Nt, ng) < 0.0) Nt = Neg(Nt);
                    T = Normalize(Sub(T, Mul(ng, Dot(T, ng))));
                    B = Cross(ng, T);
                    Vec3 perturbed = Normalize(Add(Add(Mul(T, localDir.x), Mul(B, localDir.y)), Mul(Nt, localDir.z)));
                    const Vec3 mapped = Normalize(Add(Mul(ng, 1.0 - mat.normalStrength), Mul(perturbed, mat.normalStrength)));
                    shadingN[0] = mapped; shadingN[1] = mapped; shadingN[2] = mapped;
                }

                const double w0c = 1.0 / 3.0, w1c = 1.0 / 3.0, w2c = 1.0 / 3.0;
                if (emissiveTex >= 0 && emissiveTex < (int)scene.textures.size()) {
                    double u, v; int tex = emissiveTex;
                    ResolveUVForTri(scene, job, pctx, emissiveTex, quv, w0c, w1c, w2c, u, v, tex);
                    if (tex >= 0 && tex < (int)scene.textures.size()) {
                        const double lod = FlashTriLod(screenArea, uvArea, scene.textures[tex]);
                        emissive = CMul(emissive, SceneData::SampleTextureTrilinear(scene.textures[tex], u, v, lod));
                    }
                }
                const bool perPixelAo = (opt && opt->perPixelAo);
                if (!perPixelAo && aoTex >= 0 && aoTex < (int)scene.textures.size()) {
                    double u, v; int tex = aoTex;
                    ResolveUVForTri(scene, job, pctx, aoTex, quv, w0c, w1c, w2c, u, v, tex);
                    if (tex >= 0 && tex < (int)scene.textures.size()) {
                        const double lod = FlashTriLod(screenArea, uvArea, scene.textures[tex]);
                        ao = SceneData::SampleTextureTrilinearScalar(scene.textures[tex], u, v, lod);
                    }
                }
                // perPixel mode: AO stays uniform and is sampled per pixel during rasterization
                if (perPixelAo) ao = Clamp(mat.ao, 0.0, 1.0);
                if (roughnessTex >= 0 && roughnessTex < (int)scene.textures.size()) {
                    double u, v; int tex = roughnessTex;
                    ResolveUVForTri(scene, job, pctx, roughnessTex, quv, w0c, w1c, w2c, u, v, tex);
                    if (tex >= 0 && tex < (int)scene.textures.size()) {
                        const double lod = FlashTriLod(screenArea, uvArea, scene.textures[tex]);
                        roughness = SceneData::SampleTextureTrilinearScalar(scene.textures[tex], u, v, lod);
                    }
                }
                if (metallicTex >= 0 && metallicTex < (int)scene.textures.size()) {
                    double u, v; int tex = metallicTex;
                    ResolveUVForTri(scene, job, pctx, metallicTex, quv, w0c, w1c, w2c, u, v, tex);
                    if (tex >= 0 && tex < (int)scene.textures.size()) {
                        const double lod = FlashTriLod(screenArea, uvArea, scene.textures[tex]);
                        metallic = SceneData::SampleTextureTrilinearScalar(scene.textures[tex], u, v, lod);
                    }
                }
                ao = Clamp(ao, 0.0, 1.0);
                roughness = Clamp(roughness, 0.0, 1.0);
                metallic = Clamp(metallic, 0.0, 1.0);
                // perPixel mode: inside ShadeTri the base color no longer multiplies uniform ao (rasterization applies it per pixel),
                // but the uniform ao still has to be passed down through aoU as the effective ao when no texture is present.
                const double shadeAo = perPixelAo ? 1.0 : ao;

                const bool textured = (albedoTex >= 0 && albedoTex < (int)scene.textures.size());

                float ar, ag, ab;
                if (textured) { ar = 1.0f; ag = 1.0f; ab = 1.0f; }
                else {
                    ar = (float)Clamp(albedo.x, 0.0, 1.0);
                    ag = (float)Clamp(albedo.y, 0.0, 1.0);
                    ab = (float)Clamp(albedo.z, 0.0, 1.0);
                }
                // ---- Per-vertex shading (world space, before clipping) ----
                const Vec3 pw[3] = { a, b, c };
                float ev[3][3], bv[3][3], dv[3][3], sv[3][3];
                // LightMap pre-baking takes priority (static meshes only; lmc already contains albedo, hence ar = ag = ab = 1)
                bool useLm = false;
                if (lm && lm->ready && job.kind == 0 && triOffsets) {
                    float ler, leg, leb, lbr, lbg, lbb, ldr, ldg, ldb, lsr, lsg, lsb;
                    if (ShadeLightmapPath(*lm, *triOffsets, job, emissive, ao,
                        ler, leg, leb, lbr, lbg, lbb, ldr, ldg, ldb, lsr, lsg, lsb)) {
                        useLm = true;
                        ar = ag = ab = 1.0f;   // The bake already multiplied in albedo
                        for (int k = 0; k < 3; ++k) {
                            ev[k][0] = ler; ev[k][1] = leg; ev[k][2] = leb;
                            bv[k][0] = lbr; bv[k][1] = lbg; bv[k][2] = lbb;
                            dv[k][0] = ldr; dv[k][1] = ldg; dv[k][2] = ldb;
                            sv[k][0] = lsr; sv[k][1] = lsg; sv[k][2] = lsb;
                        }
                    }
                }
                if (!useLm && cel && cel->enabled && !textured) {
                    float cr, cg, cbcol;
                    const Vec3 viewDir = Normalize(Sub(scene.camera.position, pw[0]));
                    ShadeCel(shadingN[0], viewDir, albedo, emissive, *cel, cr, cg, cbcol);
                    for (int k = 0; k < 3; ++k) {
                        ev[k][0] = cr; ev[k][1] = cg; ev[k][2] = cbcol;
                        bv[k][0] = bv[k][1] = bv[k][2] = 0.0f;
                        dv[k][0] = dv[k][1] = dv[k][2] = 0.0f;
                        sv[k][0] = sv[k][1] = sv[k][2] = 0.0f;
                    }
                }
                else if (!useLm) {
                    for (int k = 0; k < 3; ++k)
                        ShadeTri(scene, shadingN[k], pw[k], albedo, emissive, shadeAo, roughness, metallic,
                            ev[k][0], ev[k][1], ev[k][2],
                            bv[k][0], bv[k][1], bv[k][2],
                            dv[k][0], dv[k][1], dv[k][2],
                            sv[k][0], sv[k][1], sv[k][2]);
                    // Rim light (independent of cel->enabled; accumulated per vertex on the ShadeTri path)
                    if (cel && cel->rimEnabled && cel->rimIntensity > 0.0f) {
                        for (int k = 0; k < 3; ++k) {
                            const Vec3 vd = Normalize(Sub(scene.camera.position, pw[k]));
                            const double ndv = std::max(0.0, Dot(shadingN[k], vd));
                            const double rim = std::pow(1.0 - ndv, (double)cel->rimPower)
                                * (double)cel->rimIntensity;
                            ev[k][0] += (float)(rim * cel->rimColor.x);
                            ev[k][1] += (float)(rim * cel->rimColor.y);
                            ev[k][2] += (float)(rim * cel->rimColor.z);
                        }
                    }
                }
                // ---- Three face switches: eyeball highlight plus flat iris color (per vertex) ----
                if (faceCfg && faceData && !useLm) {
                    const SceneData::EyeballHighlightCfg& eb = faceCfg->eyeballHighlight;
                    if (eb.mode == SceneData::FaceFeatureMode::Procedural) {
                        const std::vector<SceneData::Mat4>& w2l = faceData->eyeWorldToLocal;
                        for (size_t e = 0; e < eb.eyes.size() && e < w2l.size(); ++e) {
                            if (eb.eyes[e].materialId != matId) continue;
                            for (int k = 0; k < 3; ++k) {
                                const Vec3 local = SceneData::TransformPointM(w2l[e], pw[k]);
                                double hl = 0.0, mask = 0.0;
                                FaceShade(*faceCfg, eb.eyes[e], local, faceData->runtime, hl, mask);
                                const double irisW = 1.0 - mask;   // 1 inside the iris (with soft edges), 0 outside
                                if (irisW > 0.0) {
                                    bv[k][0] = (float)(bv[k][0] * (1.0 - irisW) + eb.irisColor.x * irisW);
                                    bv[k][1] = (float)(bv[k][1] * (1.0 - irisW) + eb.irisColor.y * irisW);
                                    bv[k][2] = (float)(bv[k][2] * (1.0 - irisW) + eb.irisColor.z * irisW);
                                    dv[k][0] *= (float)(1.0 - irisW);
                                    dv[k][1] *= (float)(1.0 - irisW);
                                    dv[k][2] *= (float)(1.0 - irisW);
                                    sv[k][0] *= (float)(1.0 - irisW);
                                    sv[k][1] *= (float)(1.0 - irisW);
                                    sv[k][2] *= (float)(1.0 - irisW);
                                }
                                ev[k][0] += (float)(hl * eb.primary.color.x);
                                ev[k][1] += (float)(hl * eb.primary.color.y);
                                ev[k][2] += (float)(hl * eb.primary.color.z);
                            }
                        }
                    }
                }

                SceneData::TexCoord auv[3], ouv[3];
                GetVertexUVsForTex(scene, job, pctx, albedoTex, uvTri, auv);
                GetVertexUVsForTex(scene, job, pctx, opacityTex, uvTri, ouv);

                // ---- Assemble the attribute template -> clip space -> near clipping -> perspective divide ----
                ClipVert cp[3], clipped[4];
                for (int k = 0; k < 3; ++k) {
                    VertexOut proto;   // Acts purely as an attribute carrier
                    proto.er = ev[k][0]; proto.eg = ev[k][1]; proto.eb = ev[k][2];
                    proto.ar = ar; proto.ag = ag; proto.ab = ab;
                    proto.br = bv[k][0]; proto.bg = bv[k][1]; proto.bb = bv[k][2];
                    proto.dr = dv[k][0]; proto.dg = dv[k][1]; proto.db = dv[k][2];
                    proto.sr = sv[k][0]; proto.sg = sv[k][1]; proto.sb = sv[k][2];
                    proto.nx = (float)shadingN[k].x; proto.ny = (float)shadingN[k].y; proto.nz = (float)shadingN[k].z;
                    proto.wx = (float)pw[k].x; proto.wy = (float)pw[k].y; proto.wz = (float)pw[k].z;
                    proto.ao = (float)shadeAo; proto.rough = (float)roughness; proto.metal = (float)metallic;
                    proto.tu = (float)auv[k].u; proto.tv = (float)auv[k].v;
                    proto.texId = textured ? albedoTex : -1;
                    proto.ou = (float)ouv[k].u; proto.ov = (float)ouv[k].v;
                    proto.opTex = (opacityTex >= 0 && opacityTex < (int)scene.textures.size()) ? opacityTex : -1;
                    proto.aoTex = perPixelAo && aoTex >= 0 && aoTex < (int)scene.textures.size() ? aoTex : -1;
                    proto.aoU = (float)ao;   // Uniform value (the effective value when no texture is present)
                    proto.emTex = perPixelAo && emissiveTex >= 0 && emissiveTex < (int)scene.textures.size() ? emissiveTex : -1;
                    proto.emU = (float)auv[k].u;   // Emissive reuses the albedo UV
                    proto.emV = (float)auv[k].v;
                    cp[k] = MakeClipVert(cb, pw[k], proto);
                }
                vn = ClipNearPlane(cp, clipped, cb.nearPlane);
                if (vn < 3) return;
                for (int k = 0; k < vn; ++k) ClipToScreen(clipped[k], W, H, vq[k]);
                if (cullBackfaces && SignedArea2D(vq[0], vq[1], vq[2]) <= 0.0f) return;
                // Shadow projection (original vertex positions, world space before clipping)
                if (shadow && shadow->enabled && smp && smp->ready)
                    for (int k = 0; k < 3; ++k)
                        ProjectShadowVertex(*smp, pw[k], vq[k].su, vq[k].sv, vq[k].sd);
                for (int k = 0; k < vn; ++k) out.v[k] = vq[k];
                out.count = vn;
                out.blend = (EffectiveTransparency(mat) == SceneData::TransparencyMode::Blend);
                out.blendAlpha = out.blend ? (float)mat.opacity : 1.0f;
                out.valid = true;
            }

            // Blend-transparent triangles are sorted from far to near by average depth (coarse sort; depth is read-only and large interpenetration is not a risk)
            struct TransparentItem { int triId; float depth; };
            static void CollectBlendBackToFront(const std::vector<TriOut>& tris,
                std::vector<TransparentItem>& items) {
                items.clear();
                for (int i = 0; i < (int)tris.size(); ++i) {
                    const TriOut& t = tris[i];
                    if (!t.valid || !t.blend) continue;
                    float zsum = 0.0f;
                    for (int k = 0; k < t.count; ++k) zsum += t.v[k].z;
                    items.push_back({ i, zsum / (float)t.count });
                }
                std::sort(items.begin(), items.end(),
                    [](const TransparentItem& a, const TransparentItem& b) {
                        return a.depth > b.depth;   // Far to near
                    });
            }

            static void RasterBand(const std::vector<TriOut>& tris, const std::vector<int>& ids,
                FrameBuffer& fb, DepthBuffer& zb, int y0, int y1,
                const ShadowCfg* shadow, const DepthBuffer* shadowMap,
                const std::vector<SceneData::Texture2D>* textures,
                const FlashOptCfg* opt, long long& earlyzRejected,
                const SceneData::HairAlphaCfg* hairDither = nullptr,
                const SceneData::Scene* scene = nullptr) {
                for (int id : ids) {
                    const TriOut& t = tris[id];
                    if (!t.valid || t.count < 3) continue;
                    RasterizeTriangle(t.v[0], t.v[1], t.v[2],
                        fb, zb, y0, y1,
                        shadow, shadowMap, textures, false, t.blendAlpha, opt, &earlyzRejected, hairDither, scene);
                    if (t.count >= 4)
                        RasterizeTriangle(t.v[0], t.v[2], t.v[3],
                            fb, zb, y0, y1,
                            shadow, shadowMap, textures, false, t.blendAlpha, opt, &earlyzRejected, hairDither, scene);
                }
            }

            // -------------------------------------------------------------
            static void RasterizePointXY(float cx, float cy, float cz, float sr,
                float r, float g, float b,
                FrameBuffer& fb, DepthBuffer& zb, int y0, int y1) {
                int x0 = std::max(0, (int)std::floor(cx - sr));
                int x1 = std::min(fb.width - 1, (int)std::ceil(cx + sr));
                int yy0 = std::max(y0, (int)std::floor(cy - sr));
                int yy1 = std::min(y1 - 1, (int)std::ceil(cy + sr));
                if (x0 > x1 || yy0 > yy1) return;
                float r2 = sr * sr;
#if defined(__AVX2__)
                const __m256 r2v = _mm256_set1_ps(r2);
                const __m256 czv = _mm256_set1_ps(cz);
                const __m256 rv = _mm256_set1_ps(r), gv = _mm256_set1_ps(g), bv = _mm256_set1_ps(b);
                const __m256 cxv = _mm256_set1_ps(cx);
                const __m256 halfv = _mm256_set1_ps(0.5f);
                const __m256 kf = _mm256_setr_ps(0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f);
                for (int y = yy0; y <= yy1; ++y) {
                    const float dy = (float)y + 0.5f - cy;
                    const __m256 dy2 = _mm256_set1_ps(dy * dy);
                    int x = x0;
                    for (; x + 8 <= x1 + 1; x += 8) {
                        __m256 xv = _mm256_add_ps(_mm256_set1_ps((float)x), _mm256_add_ps(kf, halfv));
                        __m256 dxv = _mm256_sub_ps(xv, cxv);
                        __m256 d2 = _mm256_add_ps(_mm256_mul_ps(dxv, dxv), dy2);
                        __m256 inCircle = _mm256_cmp_ps(d2, r2v, _CMP_LE_OQ);
                        int idx = y * fb.width + x;
                        __m256 zbOld = _mm256_loadu_ps(&zb.z[idx]);
                        __m256 mask = _mm256_and_ps(inCircle, _mm256_cmp_ps(czv, zbOld, _CMP_LT_OQ));
                        _mm256_storeu_ps(&zb.z[idx], _mm256_blendv_ps(zbOld, czv, mask));
                        _mm256_storeu_ps(&fb.r[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.r[idx]), rv, mask));
                        _mm256_storeu_ps(&fb.g[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.g[idx]), gv, mask));
                        _mm256_storeu_ps(&fb.b[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.b[idx]), bv, mask));
                    }
                    for (; x <= x1; ++x) {
                        float dx = (float)x + 0.5f - cx;
                        if (dx * dx + dy * dy > r2) continue;
                        int idx = y * fb.width + x;
                        if (cz < zb.z[idx]) {
                            zb.z[idx] = cz;
                            fb.r[idx] = r; fb.g[idx] = g; fb.b[idx] = b;
                        }
                    }
                }
#else
                for (int y = yy0; y <= yy1; ++y) {
                    for (int x = x0; x <= x1; ++x) {
                        float dx = (float)x + 0.5f - cx;
                        float dy = (float)y + 0.5f - cy;
                        if (dx * dx + dy * dy > r2) continue;
                        int idx = y * fb.width + x;
                        if (cz < zb.z[idx]) {
                            zb.z[idx] = cz;
                            fb.r[idx] = r; fb.g[idx] = g; fb.b[idx] = b;
                        }
                    }
                }
#endif
            }

            static void RasterizeLineXY(float ax, float ay, float az, float bx, float by, float bz,
                float halfW, float r, float g, float b,
                FrameBuffer& fb, DepthBuffer& zb, int y0, int y1) {
                float dx = bx - ax, dy = by - ay;
                float len = std::sqrt(dx * dx + dy * dy);
                if (len < 1e-6f) { RasterizePointXY(ax, ay, az, halfW, r, g, b, fb, zb, y0, y1); return; }
                float nx = -dy / len * halfW;
                float ny = dx / len * halfW;
                VertexOut p0, p1, p2, p3;
                p0.x = ax + nx; p0.y = ay + ny; p0.z = az;
                p1.x = bx + nx; p1.y = by + ny; p1.z = bz;
                p2.x = ax - nx; p2.y = ay - ny; p2.z = az;
                p3.x = bx - nx; p3.y = by - ny; p3.z = bz;
                p0.r = p1.r = p2.r = p3.r = r;
                p0.g = p1.g = p2.g = p3.g = g;
                p0.b = p1.b = p2.b = p3.b = b;
                p0.er = p1.er = p2.er = p3.er = r;
                p0.eg = p1.eg = p2.eg = p3.eg = g;
                p0.eb = p1.eb = p2.eb = p3.eb = b;
                RasterizeTriangle(p0, p1, p2, fb, zb, y0, y1, nullptr, nullptr, nullptr, false, 1.0f, nullptr, nullptr);
                RasterizeTriangle(p2, p1, p3, fb, zb, y0, y1, nullptr, nullptr, nullptr, false, 1.0f, nullptr, nullptr);
            }

            static void PreparePointsLines(const SceneData::Scene& scene, const CameraBasis& cb,
                int W, int H, const GeomCfg& geom,
                std::vector<ProjPoint>& pts, std::vector<ProjLine>& lns) {
                double scale = (double)H * 0.5 / cb.tanF;
                if (geom.points) {
                    pts.resize(scene.points.size());
#pragma omp parallel for schedule(dynamic, 256)
                    for (int i = 0; i < (int)scene.points.size(); ++i) {
                        const auto& sp = scene.points[i];
                        VertexOut v;
                        if (ProjectVertex(cb, sp.position, W, H, v)) {
                            float sr = (float)((double)sp.radius * scale / (double)v.z);
                            if (sr < 0.5f) sr = 0.5f;
                            pts[i].x = v.x; pts[i].y = v.y; pts[i].z = v.z; pts[i].rpix = sr;
                            pts[i].r = (float)sp.color.x; pts[i].g = (float)sp.color.y; pts[i].b = (float)sp.color.z;
                        }
                        else pts[i].rpix = -1.0f;
                    }
                }
                else pts.clear();

                if (geom.lines) {
                    lns.resize(scene.lines.size());
#pragma omp parallel for schedule(dynamic, 256)
                    for (int i = 0; i < (int)scene.lines.size(); ++i) {
                        const auto& sl = scene.lines[i];
                        VertexOut va, vb;
                        if (ProjectVertex(cb, sl.a, W, H, va) && ProjectVertex(cb, sl.b, W, H, vb)) {
                            double zAvg = ((double)va.z + (double)vb.z) * 0.5;
                            float halfW = (float)((double)sl.radius * scale / zAvg);
                            if (halfW < 0.5f) halfW = 0.5f;
                            lns[i].ax = va.x; lns[i].ay = va.y; lns[i].az = va.z;
                            lns[i].bx = vb.x; lns[i].by = vb.y; lns[i].bz = vb.z;
                            lns[i].halfW = halfW;
                            lns[i].r = (float)sl.color.x; lns[i].g = (float)sl.color.y; lns[i].b = (float)sl.color.z;
                        }
                        else lns[i].halfW = -1.0f;
                    }
                }
                else lns.clear();
            }

            static void RasterizePointsLinesBand(const std::vector<ProjPoint>& pts,
                const std::vector<ProjLine>& lns,
                FrameBuffer& fb, DepthBuffer& zb, int y0, int y1) {
                for (const auto& p : pts) {
                    if (p.rpix < 0.0f) continue;
                    if (p.y - p.rpix > (float)(y1 - 1) || p.y + p.rpix < (float)y0) continue;
                    RasterizePointXY(p.x, p.y, p.z, p.rpix, p.r, p.g, p.b, fb, zb, y0, y1);
                }
                for (const auto& l : lns) {
                    if (l.halfW < 0.0f) continue;
                    float minY = std::min(l.ay, l.by) - l.halfW;
                    float maxY = std::max(l.ay, l.by) + l.halfW;
                    if (minY > (float)(y1 - 1) || maxY < (float)y0) continue;
                    RasterizeLineXY(l.ax, l.ay, l.az, l.bx, l.by, l.bz, l.halfW,
                        l.r, l.g, l.b, fb, zb, y0, y1);
                }
            }
        }
    }
}
#pragma warning(pop)
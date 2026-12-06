#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_Raster_Type.h"
#include "Render_Raster_Camera.h"
#include "Render_Raster_Shade.h"
#include "Render_Raster_Geometry.h"
#include "Render_Raster_Raster.h"
#include "Render_Raster_Shadow.h"
#include "Render_Raster_Lightmap.h"
#include "Render_Raster_OpenCL.h"
#include "Render_Raster_Process.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- post-processing / render entry points / output (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {
            namespace SD = Mathematics_and_Physics::SceneData;
            using CelCfg = Mathematics_and_Physics::Config::RenderRasterCel;
            using ShadowCfg = Mathematics_and_Physics::Config::RenderRasterShadow;
            using GeomCfg = Mathematics_and_Physics::Config::RenderRasterGeom;
            using FlashOptCfg = Mathematics_and_Physics::Config::RenderRasterOpt;
            using FlashStats = RasterStats;

            // Inverted-hull outline: vertices are pushed out along the screen-space centroid direction and back faces are drawn with flipped winding.
            // The part of the hull inside the original geometry is occluded by front-face depth, so the outline color only shows outside the silhouette.
            static void ApplyInvertedHullOutline(FrameBuffer& fb, DepthBuffer& zb,
                const std::vector<TriOut>& tris, const CelCfg& cel) {
                if (!cel.invertedHullEnabled || cel.invertedHullWidth <= 0.0f) return;
                const float w = cel.invertedHullWidth;
                for (const auto& t : tris) {
                    if (!t.valid || t.count < 3) continue;
                    if (t.blend) continue;   // Transparent objects take no part in the hull outline
                    const int nv = std::min(t.count, 4);
                    float gx = 0.0f, gy = 0.0f;
                    for (int k = 0; k < nv; ++k) { gx += t.v[k].x; gy += t.v[k].y; }
                    gx /= (float)nv; gy /= (float)nv;

                    auto expand = [&](const VertexOut& src, VertexOut& dst) {
                        dst = src;
                        float dx = src.x - gx, dy = src.y - gy;
                        const float L = std::sqrt(dx * dx + dy * dy);
                        if (L > 1e-6f) { dx /= L; dy /= L; }
                        else { dx = 0.0f; dy = 1.0f; }
                        dst.x += dx * w;
                        dst.y += dy * w;
                        const float zbias = 0.01f * std::max(1.0f, w);   // Depth offset scales with invertedHullWidth
                        dst.z += std::max(0.01f, zbias * dst.z);         // Removes z-fighting against the original surface
                        dst.er = (float)cel.invertedHullColor.x;
                        dst.eg = (float)cel.invertedHullColor.y;
                        dst.eb = (float)cel.invertedHullColor.z;
                        dst.ar = dst.ag = dst.ab = 0.0f;
                        dst.br = dst.bg = dst.bb = 0.0f;
                        dst.dr = dst.dg = dst.db = 0.0f;
                        dst.sr = dst.sg = dst.sb = 0.0f;
                        dst.texId = -1; dst.opTex = -1; dst.aoTex = -1; dst.emTex = -1;
                        };
                    VertexOut a, b, c;
                    expand(t.v[0], a);
                    expand(t.v[1], b);
                    expand(t.v[2], c);
                    std::swap(b, c);   // Flip the winding (back face)
                    RasterizeTriangle(a, b, c, fb, zb, 0, fb.height,
                        nullptr, nullptr, nullptr, false, 1.0f, nullptr, nullptr);
                    if (nv >= 4) {
                        VertexOut d;
                        expand(t.v[3], d);
                        RasterizeTriangle(a, d, c, fb, zb, 0, fb.height,
                            nullptr, nullptr, nullptr, false, 1.0f, nullptr, nullptr);
                    }
                }
            }

            // Screen-space triangle barycentric coordinates (including the inside test); returns false on failure
            static bool BaryTri(double ax, double ay, double bx, double by,
                double cx, double cy, double px, double py,
                double& w0, double& w1, double& w2) {
                const double d = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
                if (std::fabs(d) < 1e-12) return false;
                w0 = ((by - cy) * (px - cx) + (cx - bx) * (py - cy)) / d;
                w1 = ((cy - ay) * (px - cx) + (ax - cx) * (py - cy)) / d;
                w2 = 1.0 - w0 - w1;
                const double eps = -1e-6;
                return (w0 >= eps && w1 >= eps && w2 >= eps);
            }
            // Interpolates (u,v) for pixel (px,py) inside the quad q[0..3] (uv = (0,0) (1,0) (1,1) (0,1))
            static bool BaryUVInQuad(const VertexOut q[4], int px, int py, double& u, double& v) {
                const double pxf = (double)px + 0.5, pyf = (double)py + 0.5;
                double w0, w1, w2;
                if (BaryTri(q[0].x, q[0].y, q[1].x, q[1].y, q[2].x, q[2].y, pxf, pyf, w0, w1, w2)) {
                    u = w1 + w2;   // (0,0),(1,0),(1,1)
                    v = w2;
                    return true;
                }
                if (BaryTri(q[0].x, q[0].y, q[2].x, q[2].y, q[3].x, q[3].y, pxf, pyf, w0, w1, w2)) {
                    u = w1;        // (0,0),(1,1),(0,1)
                    v = w1 + w2;
                    return true;
                }
                return false;
            }

            // Front-hair projection shadow post-process: head screen center -> mask UV -> sample -> darken the face.
            // Only pixels that were already shaded are touched; the mask is pre-baked for the bind pose (BakeFaceShadowMask).
            static void ApplyFaceShadowMask(FrameBuffer& fb, const SceneData::FaceConfig& fc,
                const SceneData::FaceRenderData& frd, const VertexOut q[4], double bgLum) {
                if (fc.faceShadow.mode != SceneData::FaceFeatureMode::Procedural) return;
                if (frd.faceShadowMask.empty() || frd.faceShadowW <= 0 || frd.faceShadowH <= 0) return;
                const int W = fb.width, H = fb.height;
                if (W <= 0 || H <= 0) return;
                int x0 = (int)q[0].x, x1 = x0, y0 = (int)q[0].y, y1 = y0;
                for (int k = 1; k < 4; ++k) {
                    x0 = std::min(x0, (int)q[k].x); x1 = std::max(x1, (int)q[k].x);
                    y0 = std::min(y0, (int)q[k].y); y1 = std::max(y1, (int)q[k].y);
                }
                x0 = std::max(0, x0); x1 = std::min(W - 1, x1);
                y0 = std::max(0, y0); y1 = std::min(H - 1, y1);
                for (int y = y0; y <= y1; ++y) {
                    for (int x = x0; x <= x1; ++x) {
                        double u, v;
                        if (!BaryUVInQuad(q, x, y, u, v)) continue;
                        const double s = Mathematics_and_Physics::AnimInfo::SampleFaceShadowMask(
                            frd.faceShadowMask, frd.faceShadowW, frd.faceShadowH, u, v);
                        if (s <= 0.0) continue;
                        const int i = y * W + x;
                        // Only darken lit foreground: pixels no brighter than the background are skipped so the background is never darkened by mistake
                        const double lum = (double)fb.r[i] + (double)fb.g[i] + (double)fb.b[i];
                        if (lum <= bgLum + 1e-6) continue;
                        const double f = 1.0 - s;
                        fb.r[i] = (float)(fb.r[i] * f);
                        fb.g[i] = (float)(fb.g[i] * f);
                        fb.b[i] = (float)(fb.b[i] * f);
                    }
                }
            }

            static void ApplyCelOutline(FrameBuffer& fb, const DepthBuffer& zb, const CelCfg& cel) {
                if (!cel.outlineEnabled) return;
                int W = fb.width, H = fb.height;
                float thr = cel.outlineThreshold;
#if defined(__AVX2__)
                const __m256 thrs = _mm256_set1_ps(thr);
                const __m256 orv = _mm256_set1_ps((float)cel.outlineColor.x);
                const __m256 ogv = _mm256_set1_ps((float)cel.outlineColor.y);
                const __m256 obv = _mm256_set1_ps((float)cel.outlineColor.z);
                const __m256 signMask = _mm256_set1_ps(-0.0f);
                for (int y = 1; y < H - 1; ++y) {
                    int x = 1;
                    for (; x + 8 <= W - 1; x += 8) {
                        int i = y * W + x;
                        __m256 zL = _mm256_loadu_ps(&zb.z[i - 1]);
                        __m256 zR = _mm256_loadu_ps(&zb.z[i + 1]);
                        __m256 zU = _mm256_loadu_ps(&zb.z[i - W]);
                        __m256 zD = _mm256_loadu_ps(&zb.z[i + W]);
                        __m256 gx = _mm256_andnot_ps(signMask, _mm256_sub_ps(zR, zL));
                        __m256 gy = _mm256_andnot_ps(signMask, _mm256_sub_ps(zD, zU));
                        __m256 mask = _mm256_cmp_ps(_mm256_max_ps(gx, gy), thrs, _CMP_GT_OQ);
                        _mm256_storeu_ps(&fb.r[i], _mm256_blendv_ps(_mm256_loadu_ps(&fb.r[i]), orv, mask));
                        _mm256_storeu_ps(&fb.g[i], _mm256_blendv_ps(_mm256_loadu_ps(&fb.g[i]), ogv, mask));
                        _mm256_storeu_ps(&fb.b[i], _mm256_blendv_ps(_mm256_loadu_ps(&fb.b[i]), obv, mask));
                    }
                    for (; x < W - 1; ++x) {
                        int i = y * W + x;
                        float gx = std::fabs(zb.z[i + 1] - zb.z[i - 1]);
                        float gy = std::fabs(zb.z[i + W] - zb.z[i - W]);
                        if (std::max(gx, gy) > thr) {
                            fb.r[i] = (float)cel.outlineColor.x;
                            fb.g[i] = (float)cel.outlineColor.y;
                            fb.b[i] = (float)cel.outlineColor.z;
                        }
                    }
                }
#else
                for (int y = 1; y < H - 1; ++y)
                    for (int x = 1; x < W - 1; ++x) {
                        int i = y * W + x;
                        float gx = std::fabs(zb.z[i + 1] - zb.z[i - 1]);
                        float gy = std::fabs(zb.z[i + W] - zb.z[i - W]);
                        if (std::max(gx, gy) > thr) {
                            fb.r[i] = (float)cel.outlineColor.x;
                            fb.g[i] = (float)cel.outlineColor.y;
                            fb.b[i] = (float)cel.outlineColor.z;
                        }
                    }
#endif
            }

            static int ThreadCount() {
                return Common::ThreadCount();
            }

            static void Resize(FrameBuffer& fb, int w, int h) {
                if (fb.width == w && fb.height == h) return;
                fb.width = w; fb.height = h;
                fb.r.assign((size_t)w * h, 0.0f);
                fb.g.assign((size_t)w * h, 0.0f);
                fb.b.assign((size_t)w * h, 0.0f);
            }
            static void Resize(DepthBuffer& zb, int w, int h) {
                if (zb.width == w && zb.height == h) return;
                zb.width = w; zb.height = h;
                zb.z.assign((size_t)w * h, 1e30f);
            }

            static void RenderFrame(const SceneData::Scene& scene, int W, int H,
                FrameBuffer& fb, DepthBuffer& zb, FlashStats& stats,
                bool cullBackfaces = false,
                RasterGpu* gpu = nullptr,
                std::string* errOut = nullptr,
                const CelCfg* celCfg = nullptr,
                const ShadowCfg* shadowCfg = nullptr,
                const GeomCfg* geomCfg = nullptr,
                const FlashOptCfg* opt = nullptr,
                const SD::FaceConfig* faceCfg = nullptr,
                const SD::FaceRenderData* faceData = nullptr,
                std::function<void(int, int)>* progress = nullptr) {
                if (W <= 0 || H <= 0) return;
                if (errOut) errOut->clear();
                {
                    std::string memErr;
                    size_t texBytes = 0;
                    for (const auto& t : scene.textures) {
                        texBytes += t.data.size();
                        for (const auto& m : t.mips) texBytes += m.data.size();
                    }
                    const size_t bufBytes = (size_t)W * H * (3 * sizeof(float) + sizeof(float));
                    if (!SceneData::CheckMemoryBudget(bufBytes + texBytes + ((size_t)64 << 20),
                        SceneData::MemoryBudget4GB, memErr)) {
                        if (errOut) *errOut = memErr;
                        else std::printf("[Flash][MemGuard] %s\n", memErr.c_str());
                        return;
                    }
                }
                Resize(fb, W, H);
                Resize(zb, W, H);
                for (size_t i = 0; i < zb.z.size(); ++i) zb.z[i] = 1e30f;
                for (size_t i = 0; i < fb.r.size(); ++i) {
                    fb.r[i] = (float)Clamp(scene.ambient.x, 0.0, 1.0);
                    fb.g[i] = (float)Clamp(scene.ambient.y, 0.0, 1.0);
                    fb.b[i] = (float)Clamp(scene.ambient.z, 0.0, 1.0);
                }

                auto t0 = std::chrono::high_resolution_clock::now();

                ShadowMap shadowMap;
                bool useShadow = (shadowCfg && shadowCfg->enabled);
                if (useShadow) RenderShadowMap(scene, *shadowCfg, shadowMap);

                auto tShadow = std::chrono::high_resolution_clock::now();
                stats.shadowMs = useShadow ? std::chrono::duration<double, std::milli>(tShadow - t0).count() : 0.0;

                CameraBasis cb = MakeCameraBasis(scene.camera, W, H);
                std::vector<TriJob> jobs;
                BuildJobs(scene, opt, jobs, &stats);

                PatchCtx pctx;
                BuildPatchCtx(scene, pctx);

                // ---- LightMap pre-baking (baked every frame in the prototype; production should cache it) ----
                LightMap lightmapLm;
                std::vector<int> lightmapTriOffsets;
                const LightMap* lmPtr = nullptr;
                const std::vector<int>* lmOffsetsPtr = nullptr;
                if (opt && opt->lightmapEnabled) {
                    std::string lmErr;
                    static LightMapCache s_lmCache;
                    const bool baked = opt->lightmapCache
                        ? BakeLightMapCached(scene, useShadow ? shadowCfg : nullptr,
                            opt->lightmapPatch, opt->lightmapAtlas, s_lmCache, lightmapLm, lmErr)
                        : BakeLightMap(scene, useShadow ? shadowCfg : nullptr,
                            opt->lightmapPatch, opt->lightmapAtlas, lightmapLm, lmErr);
                    if (baked) {
                        lightmapTriOffsets.assign(scene.staticMeshes.size() + 1, 0);
                        for (int m = 0; m < (int)scene.staticMeshes.size(); ++m)
                            lightmapTriOffsets[m + 1] = lightmapTriOffsets[m]
                            + (int)scene.staticMeshes[m].indices.size();
                        lmPtr = &lightmapLm;
                        lmOffsetsPtr = &lightmapTriOffsets;
                    }
                    else if (errOut) {
                        *errOut = "lightmap bake failed: " + lmErr;
                    }
                }

                std::vector<TriOut> tris(jobs.size());
                stats.trisTotal = (int)jobs.size();

                long long lodCulled = 0;
#pragma omp parallel for schedule(dynamic, 256) reduction(+:lodCulled)
                for (int j = 0; j < (int)jobs.size(); ++j)
                    ProcessJob(scene, jobs[j], cb, W, H, cullBackfaces, celCfg,
                        faceCfg, faceData,
                        useShadow ? shadowCfg : nullptr, useShadow ? &shadowMap : nullptr,
                        pctx, opt, lmPtr, lmOffsetsPtr, tris[j], lodCulled);

                int nSetup = 0;
                for (const auto& t : tris) if (t.valid) nSetup++;
                stats.trisSetup = nSetup;
                stats.trisCulled = stats.trisTotal - nSetup;
                stats.trisCulledByLod = (int)lodCulled;

                auto t1 = std::chrono::high_resolution_clock::now();
                stats.setupMs = std::chrono::duration<double, std::milli>(t1 - tShadow).count();

                int nt = ThreadCount();
                stats.threads = nt;

                auto t2 = std::chrono::high_resolution_clock::now();
                bool usedGpu = false;

                // GPU conditions: at most one albedo texture and at most one opacity texture.
                // The kernel tex_sample_a already supports trilinear sampling over the mip chain, so mips no longer force a CPU fallback.
                std::set<int> albedoIds, opIds;
                bool hasBlend = false;
                bool hasAoTex = false;
                for (const auto& t : tris) {
                    if (!t.valid) continue;
                    if (t.blend) hasBlend = true;
                    if (t.v[0].aoTex >= 0) hasAoTex = true;
                    albedoIds.insert(t.v[0].texId);
                    opIds.insert(t.v[0].opTex);
                }
                std::set<int> aoIds, emIds;
                for (const auto& t : tris) {
                    if (!t.valid) continue;
                    if (t.v[0].aoTex >= 0) aoIds.insert(t.v[0].aoTex);
                    if (t.v[0].emTex >= 0) emIds.insert(t.v[0].emTex);
                }
                const bool gpuTexOk = !hasBlend && !hasAoTex
                    && (albedoIds.size() <= 1) && (opIds.size() <= 1)
                    && (aoIds.size() <= 1) && (emIds.size() <= 1);

                if (gpu && gpu->ok && gpuTexOk) {
                    std::string err;
                    if (RasterGpuRasterize(*gpu, tris, W, H, scene.textures,
                        useShadow, useShadow ? &shadowMap : nullptr, fb, zb, opt, stats, err)) {
                        usedGpu = true;
                    }
                    else if (errOut) {
                        *errOut = err;
                    }
                }
                else if (errOut && gpu && gpu->ok && !gpuTexOk) {
                    *errOut = "GPU path skipped: blend/AO/multiple textures or mips present (CPU fallback)";
                }

                if (!usedGpu) {
                    int bandH = 32;
                    if (H > 0) bandH = std::max(1, H / (nt * 2));
                    int nBands = (H + bandH - 1) / bandH;
                    std::vector<std::vector<int>> bins(nBands);
                    std::vector<long long> earlyzB(nBands, 0);   // Accumulated per band, so there is no data race
                    for (int i = 0; i < (int)tris.size(); ++i) {
                        if (!tris[i].valid || tris[i].count < 3) continue;
                        if (tris[i].blend) continue;   // Blend transparency is post-processed separately
                        float minY = std::min(std::min(tris[i].v[0].y, tris[i].v[1].y), tris[i].v[2].y);
                        float maxY = std::max(std::max(tris[i].v[0].y, tris[i].v[1].y), tris[i].v[2].y);
                        for (int k = 3; k < tris[i].count; ++k) {
                            minY = std::min(minY, tris[i].v[k].y);
                            maxY = std::max(maxY, tris[i].v[k].y);
                        }
                        int y0 = std::max(0, std::min(H - 1, (int)std::floor(minY)));
                        int y1 = std::max(0, std::min(H - 1, (int)std::ceil(maxY)));
                        int b0 = y0 / bandH;
                        int b1 = y1 / bandH;
                        for (int b = b0; b <= b1; ++b) bins[b].push_back(i);
                    }
                    std::atomic<int> rasterDone{ 0 };
#pragma omp parallel for schedule(dynamic)
                    for (int b = 0; b < nBands; ++b) {
                        int y0 = b * bandH;
                        int y1 = (b == nBands - 1) ? H : y0 + bandH;
                        const SceneData::HairAlphaCfg* hairDither = nullptr;
                        if (faceCfg) {
                            const SceneData::HairAlphaCfg& ha = faceCfg->hairAlpha;
                            if (ha.mode == SceneData::FaceFeatureMode::Procedural && ha.ditherEnabled)
                                hairDither = &ha;
                        }
                        RasterBand(tris, bins[b], fb, zb, y0, y1,
                            useShadow ? shadowCfg : nullptr, useShadow ? &shadowMap.depth : nullptr,
                            scene.textures.empty() ? nullptr : &scene.textures, opt, earlyzB[b], hairDither);
                        const int d = ++rasterDone;
                        if (progress) (*progress)(d, nBands);   // Concurrent callback: the caller must lock
                    }
                    long long ez = 0;
                    for (long long v : earlyzB) ez += v;
                    stats.earlyzRejected = ez;
                }

                GeomCfg geomDefault;
                // Blend transparency: far to near with read-only depth (runs in both GPU and CPU modes; GPU mode already excludes Blend by its conditions)
                {
                    std::vector<TransparentItem> blendItems;
                    CollectBlendBackToFront(tris, blendItems);
                    for (const auto& it : blendItems) {
                        const TriOut& t = tris[it.triId];
                        const float a = t.blendAlpha;
                        RasterizeTriangle(t.v[0], t.v[1], t.v[2], fb, zb, 0, H,
                            useShadow ? shadowCfg : nullptr, useShadow ? &shadowMap.depth : nullptr,
                            scene.textures.empty() ? nullptr : &scene.textures,
                            true, a, opt, nullptr, nullptr, &scene);
                        if (t.count >= 4)
                            RasterizeTriangle(t.v[0], t.v[2], t.v[3], fb, zb, 0, H,
                                useShadow ? shadowCfg : nullptr, useShadow ? &shadowMap.depth : nullptr,
                                scene.textures.empty() ? nullptr : &scene.textures,
                                true, a, opt, nullptr, nullptr, &scene);
                    }
                }
                const GeomCfg& geom = geomCfg ? *geomCfg : geomDefault;
                if ((geom.points && !scene.points.empty()) || (geom.lines && !scene.lines.empty())) {
                    std::vector<ProjPoint> pts;
                    std::vector<ProjLine> lns;
                    PreparePointsLines(scene, cb, W, H, geom, pts, lns);
                    int bandH = 32;
                    if (H > 0) bandH = std::max(1, H / (nt * 2));
                    int nBands = (H + bandH - 1) / bandH;
#pragma omp parallel for schedule(dynamic)
                    for (int b = 0; b < nBands; ++b) {
                        int y0 = b * bandH;
                        int y1 = (b == nBands - 1) ? H : y0 + bandH;
                        RasterizePointsLinesBand(pts, lns, fb, zb, y0, y1);
                    }
                }
                if (celCfg && celCfg->enabled) ApplyCelOutline(fb, zb, *celCfg);
                if (celCfg && celCfg->invertedHullEnabled) ApplyInvertedHullOutline(fb, zb, tris, *celCfg);
                // Front-hair projection shadow: project the head world position to the screen -> mask UV -> darken the face
                if (faceCfg && faceData) {
                    const SceneData::FaceShadowCfg& fs = faceCfg->faceShadow;
                    const SceneData::FaceRenderData& frd = *faceData;
                    if (fs.mode == SceneData::FaceFeatureMode::Procedural
                        && !frd.faceShadowMask.empty()) {
                        // Back faces are not drawn: the face is only visible when the head +Z points forward
                        const Vec3 toCam = Normalize(Sub(scene.camera.position, frd.headWorld));
                        if (Dot(frd.headForward, toCam) > 0.0) {
                            // Hairline anchor plus the four corners of the face frame (head local axes projected into world space)
                            const Vec3 anchor = Add(Add(frd.headWorld, Mul(frd.headUp, fs.hairlineUp)),
                                Mul(frd.headForward, fs.hairlineForward));
                            Vec3 qw[4];
                            qw[0] = Sub(anchor, Mul(frd.headRight, fs.faceHalfWidth));  // (0,0) hairline left
                            qw[1] = Add(anchor, Mul(frd.headRight, fs.faceHalfWidth));  // (1,0) hairline right
                            qw[2] = Sub(qw[1], Mul(frd.headUp, fs.faceHeight));         // (1,1) face bottom right
                            qw[3] = Sub(qw[0], Mul(frd.headUp, fs.faceHeight));         // (0,1) face bottom left
                            VertexOut q[4];
                            bool all = true;
                            for (int k = 0; k < 4; ++k) all = all && ProjectVertex(cb, qw[k], W, H, q[k]);
                            if (all) {
                                const double bgLum = scene.ambient.x + scene.ambient.y + scene.ambient.z;
                                ApplyFaceShadowMask(fb, *faceCfg, frd, q, bgLum);
                            }
                        }
                    }
                }
                auto t3 = std::chrono::high_resolution_clock::now();
                stats.rasterMs = std::chrono::duration<double, std::milli>(t3 - t2).count();
                stats.usedOpenCL = usedGpu;
                stats.usedShadow = useShadow;
                stats.gpuMs = stats.rasterMs;
                // Record which raster path actually ran, so tests and reports can compare them
                if (usedGpu) {
                    stats.rasterPath = -1;   // -1 = OpenCL
                }
                else if (opt != nullptr && !opt->simdRaster) {
                    stats.rasterPath = 0;
                }
                else {
#if defined(__AVX2__)
                    stats.rasterPath = 2;
#elif defined(__SSE2__)
                    stats.rasterPath = 1;
#else
                    stats.rasterPath = 0;
#endif
                }
            }

            static void SavePPM(const FrameBuffer& fb, const char* path) {
                FILE* f = std::fopen(path, "wb");
                if (!f) return;
                std::fprintf(f, "P6\n%d %d\n255\n", fb.width, fb.height);
                std::vector<unsigned char> row((size_t)fb.width * 3);
                for (int y = 0; y < fb.height; ++y) {
                    for (int x = 0; x < fb.width; ++x) {
                        int i = y * fb.width + x;
                        auto conv = [](float v) {
                            int c = (int)(Clamp((double)v, 0.0, 1.0) * 255.0 + 0.5);
                            return (unsigned char)std::max(0, std::min(255, c));
                            };
                        row[x * 3 + 0] = conv(fb.r[i]);
                        row[x * 3 + 1] = conv(fb.g[i]);
                        row[x * 3 + 2] = conv(fb.b[i]);
                    }
                    std::fwrite(row.data(), 1, row.size(), f);
                }
                std::fclose(f);
            }

            static void SaveDepthPPM(const DepthBuffer& zb, const char* path) {
                FILE* f = std::fopen(path, "wb");
                if (!f) return;
                std::fprintf(f, "P5\n%d %d\n255\n", zb.width, zb.height);
                double minZ = 1e30, maxZ = 0.0;
                for (float z : zb.z)
                    if (z < 1e29f) { if (z < minZ) minZ = z; if (z > maxZ) maxZ = z; }
                double range = maxZ - minZ;
                if (range < 1e-12) range = 1.0;
                std::vector<unsigned char> row((size_t)zb.width);
                for (int y = 0; y < zb.height; ++y) {
                    for (int x = 0; x < zb.width; ++x) {
                        int i = y * zb.width + x;
                        double t = (zb.z[i] - minZ) / range;
                        int c = (int)(Clamp(t, 0.0, 1.0) * 255.0 + 0.5);
                        row[x] = (unsigned char)std::max(0, std::min(255, c));
                    }
                    std::fwrite(row.data(), 1, row.size(), f);
                }
                std::fclose(f);
            }

            static void PrintStats(const FlashStats& s) {
                const char* path = (s.rasterPath < 0) ? "opencl"
                    : (s.rasterPath == 2 ? "avx2" : (s.rasterPath == 1 ? "sse2" : "scalar"));
                std::printf("[Flash][Stats] threads=%d tris_total=%d setup=%d culled=%d setup_ms=%.4f raster_ms=%.4f shadow_ms=%.4f shadow=%s backend=%s raster=%s earlyz_rejected=%lld\n",
                    s.threads, s.trisTotal, s.trisSetup, s.trisCulled,
                    s.setupMs, s.rasterMs, s.shadowMs,
                    s.usedShadow ? "on" : "off", s.usedOpenCL ? "OpenCL" : "CPU",
                    path, (long long)s.earlyzRejected);
                if (s.usedOpenCL) {
                    std::printf("[Flash][Stats] gpu_tex_bytes=%lld tex_downscale=%.2f upload_batches=%d\n",
                        (long long)s.gpuTexBytes, s.texDownscale, s.uploadBatches);
                }
                if (s.instancesMerged > 0 || s.meshesCulledByRange > 0 || s.trisCulledByLod > 0) {
                    std::printf("[Flash][Stats] instances_merged=%d range_culled=%d lod_culled=%d\n",
                        s.instancesMerged, s.meshesCulledByRange, s.trisCulledByLod);
                }
            }
        }
    }
}
#pragma warning(pop)
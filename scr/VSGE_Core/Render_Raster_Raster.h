#pragma once
#include "BasicHeaders.h"
#include "Render_Raster_Type.h"
#include "Render_Raster_Camera.h"
#include "Render_Raster_Shade.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- rasterization core (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
// Covers: edge functions and integer coverage, shadow sampling, shadow triangle rasterization and the main rasterizer (scalar / SSE2 / AVX2).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            // Parameter switches moved into Config; only type aliases inside the function bodies remain here.
            using ShadowCfg = Mathematics_and_Physics::Config::RenderRasterShadow;
            using FlashOptCfg = Mathematics_and_Physics::Config::RenderRasterOpt;

            static inline float EdgeF(float ax, float ay, float bx, float by, float px, float py) {
                return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
            }

            // Integer edge function (Q16.16 fixed-point vertices): used for the coverage sign test, which avoids floating-point comparison flicker on edges
            static inline long long EdgeFixed(int ax, int ay, int bx, int by, int px, int py) {
                return (long long)(bx - ax) * (long long)(py - ay)
                    - (long long)(by - ay) * (long long)(px - ax);
            }
            // Top-left fill rule (y-down screen space): whether the directed edge A->B counts as a top/left edge
            static inline bool EdgeTopLeft(int ax, int ay, int bx, int by) {
                if (by == ay) return bx < ax;   // Horizontal and pointing left = top
                return by > ay;                  // Pointing down = left
            }

            // Integer coverage test: directed edge functions plus the top-left rule, independent of winding and fully deterministic.
            static bool CoverInt(int px, int py,
                int ax, int ay, int bx, int by, int cx, int cy, int sign) {
                int f0x, f0y, t0x, t0y, f1x, f1y, t1x, t1y, f2x, f2y, t2x, t2y;
                if (sign >= 0) {
                    f0x = bx; f0y = by; t0x = cx; t0y = cy;   // B->C
                    f1x = cx; f1y = cy; t1x = ax; t1y = ay;   // C->A
                    f2x = ax; f2y = ay; t2x = bx; t2y = by;   // A->B
                }
                else {
                    f0x = cx; f0y = cy; t0x = bx; t0y = by;   // C->B
                    f1x = ax; f1y = ay; t1x = cx; t1y = cy;   // A->C
                    f2x = bx; f2y = by; t2x = ax; t2y = ay;   // B->A
                }
                long long e = EdgeFixed(f0x, f0y, t0x, t0y, px, py);
                if (e < 0) return false;
                if (e == 0 && !EdgeTopLeft(f0x, f0y, t0x, t0y)) return false;
                e = EdgeFixed(f1x, f1y, t1x, t1y, px, py);
                if (e < 0) return false;
                if (e == 0 && !EdgeTopLeft(f1x, f1y, t1x, t1y)) return false;
                e = EdgeFixed(f2x, f2y, t2x, t2y, px, py);
                if (e < 0) return false;
                if (e == 0 && !EdgeTopLeft(f2x, f2y, t2x, t2y)) return false;
                return true;
            }

            static float SampleShadow(const DepthBuffer& sm, float u, float v, float sd,
                float bias, bool pcf) {
                int S = sm.width;
                float fx = u * (float)S - 0.5f;
                float fy = v * (float)S - 0.5f;
                int cx = (int)std::floor(fx + 0.5f);
                int cy = (int)std::floor(fy + 0.5f);
                if (cx < 0 || cx >= S || cy < 0 || cy >= S) return 1.0f;
                auto lit = [&](int x, int y) {
                    return (sd <= sm.z[y * S + x] + bias) ? 1.0f : 0.0f;
                    };
                if (!pcf) return lit(cx, cy);
                float sum = 0.0f;
                int n = 0;
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx) {
                        int xx = cx + dx, yy = cy + dy;
                        if (xx < 0 || xx >= S || yy < 0 || yy >= S) continue;
                        sum += lit(xx, yy);
                        n++;
                    }
                return (n > 0) ? (sum / (float)n) : 1.0f;
            }

            static void RasterizeTriangleShadow(const ShadowVertex& a, const ShadowVertex& b,
                const ShadowVertex& c, DepthBuffer& zb) {
                float S = (float)zb.width;
                float ax = a.u * S, ay = a.v * S;
                float bx = b.u * S, by = b.v * S;
                float cx = c.u * S, cy = c.v * S;
                float minX = std::min(std::min(ax, bx), cx);
                float maxX = std::max(std::max(ax, bx), cx);
                float minY = std::min(std::min(ay, by), cy);
                float maxY = std::max(std::max(ay, by), cy);
                int x0 = std::max(0, (int)std::floor(minX));
                int x1 = std::min(zb.width - 1, (int)std::ceil(maxX));
                int y0 = std::max(0, (int)std::floor(minY));
                int y1 = std::min(zb.height - 1, (int)std::ceil(maxY));
                if (x0 > x1 || y0 > y1) return;
                float area = EdgeF(bx, by, cx, cy, ax, ay);
                if (std::fabs(area) < 1e-12f) return;
                float invArea = 1.0f / area;
                // Barycentric increments (avoids recomputing EdgeF per pixel)
                const float dwA_dx = -(cy - by) * invArea;
                const float dwB_dx = -(ay - cy) * invArea;
                const float dwC_dx = -(by - ay) * invArea;
                for (int y = y0; y <= y1; ++y) {
                    float py = (float)y + 0.5f;
                    float wA = EdgeF(bx, by, cx, cy, (float)x0 + 0.5f, py) * invArea;
                    float wB = EdgeF(cx, cy, ax, ay, (float)x0 + 0.5f, py) * invArea;
                    float wC = EdgeF(ax, ay, bx, by, (float)x0 + 0.5f, py) * invArea;
                    int x = x0;
#if defined(__AVX2__)
                    {
                        const __m256 zero = _mm256_setzero_ps();
                        const __m256 dav = _mm256_set1_ps(a.d), dbv = _mm256_set1_ps(b.d), dcv = _mm256_set1_ps(c.d);
                        const __m256 dxA = _mm256_set1_ps(dwA_dx), dxB = _mm256_set1_ps(dwB_dx), dxC = _mm256_set1_ps(dwC_dx);
                        const __m256 kf = _mm256_setr_ps(0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f);
                        for (; x + 8 <= x1 + 1; x += 8) {
                            __m256 wa = _mm256_add_ps(_mm256_set1_ps(wA), _mm256_mul_ps(kf, dxA));
                            __m256 wb = _mm256_add_ps(_mm256_set1_ps(wB), _mm256_mul_ps(kf, dxB));
                            __m256 wc = _mm256_add_ps(_mm256_set1_ps(wC), _mm256_mul_ps(kf, dxC));
                            __m256 mask = _mm256_and_ps(_mm256_and_ps(_mm256_cmp_ps(wa, zero, _CMP_GE_OQ), _mm256_cmp_ps(wb, zero, _CMP_GE_OQ)),
                                _mm256_cmp_ps(wc, zero, _CMP_GE_OQ));
                            __m256 d = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, dav), _mm256_mul_ps(wb, dbv)), _mm256_mul_ps(wc, dcv));
                            int idx = y * zb.width + x;
                            __m256 zbOld = _mm256_loadu_ps(&zb.z[idx]);
                            mask = _mm256_and_ps(mask, _mm256_cmp_ps(d, zbOld, _CMP_LT_OQ));
                            _mm256_storeu_ps(&zb.z[idx], _mm256_blendv_ps(zbOld, d, mask));
                            wA += 8.0f * dwA_dx;
                            wB += 8.0f * dwB_dx;
                            wC += 8.0f * dwC_dx;
                        }
                    }
#endif
                    for (; x <= x1; ++x) {
                        const float cwA = wA, cwB = wB, cwC = wC;
                        wA += dwA_dx; wB += dwB_dx; wC += dwC_dx;
                        if (cwA < 0.0f || cwB < 0.0f || cwC < 0.0f) continue;
                        float d = cwA * a.d + cwB * b.d + cwC * c.d;
                        int idx = y * zb.width + x;
                        if (d < zb.z[idx]) zb.z[idx] = d;
                    }
                }
            }

            static void RasterizeTriangle(const VertexOut& a, const VertexOut& b, const VertexOut& c,
                FrameBuffer& fb, DepthBuffer& zb,
                int bandY0, int bandY1,
                const ShadowCfg* shadow, const DepthBuffer* shadowMap,
                const std::vector<SceneData::Texture2D>* textures,
                bool blendMode, float blendAlpha,
                const FlashOptCfg* opt, long long* earlyzRejected,
                const SceneData::HairAlphaCfg* hairDither = nullptr,
                const SceneData::Scene* scene = nullptr) {
                // Runtime switches: a null pointer means the speed-first defaults, matching the FlashOptCfg defaults
                const bool doEarlyZ = (opt == nullptr) ? true : opt->earlyZ;
                const bool perPixelPhong = (opt != nullptr) && opt->perPixelPhong;
                const bool simdOn = (opt == nullptr) ? true : opt->simdRaster;
                //const bool fixedPt = (opt != nullptr) && opt->fixedPointRaster;
                float minX = std::min(std::min(a.x, b.x), c.x);
                float maxX = std::max(std::max(a.x, b.x), c.x);
                float minY = std::min(std::min(a.y, b.y), c.y);
                float maxY = std::max(std::max(a.y, b.y), c.y);
                int x0 = std::max(0, (int)std::floor(minX));
                int x1 = std::min(fb.width - 1, (int)std::ceil(maxX));
                int y0 = std::max(bandY0, (int)std::floor(minY));
                int y1 = std::min(bandY1 - 1, (int)std::ceil(maxY));
                if (x0 > x1 || y0 > y1) return;
                float area = EdgeF(b.x, b.y, c.x, c.y, a.x, a.y);
                if (std::fabs(area) < 1e-12f) return;
                float invArea = 1.0f / area;
                float invZA = 1.0f / a.z, invZB = 1.0f / b.z, invZC = 1.0f / c.z;
                // Fixed-point quantized vertices (Q16.16) plus the winding sign: a pixel is inside the triangle when all three share the same sign
                const int qax = (int)std::lround((double)a.x * 256.0), qay = (int)std::lround((double)a.y * 256.0);
                const int qbx = (int)std::lround((double)b.x * 256.0), qby = (int)std::lround((double)b.y * 256.0);
                const int qcx = (int)std::lround((double)c.x * 256.0), qcy = (int)std::lround((double)c.y * 256.0);
                const int qsign = (area > 0.0f) ? 1 : -1;

                const float dwA_dx = -(c.y - b.y) * invArea;
                const float dwB_dx = -(a.y - c.y) * invArea;
                const float dwC_dx = -(b.y - a.y) * invArea;
                const float dwA_dy = (c.x - b.x) * invArea;
                const float dwB_dy = (a.x - c.x) * invArea;
                const float dwC_dy = (b.x - a.x) * invArea;

                const bool hasAlbedoTex = (textures && a.texId >= 0 && a.texId < (int)textures->size());
                const bool hasOpTex = (textures && a.opTex >= 0 && a.opTex < (int)textures->size());
                const bool hasAoTex = (textures && a.aoTex >= 0 && a.aoTex < (int)textures->size());
                // Alpha-tested materials: transparency may make an occluded pixel visible in the end, so late-z is used when the switch is on
                const bool earlyzActive = blendMode ? false : (doEarlyZ && !(((opt == nullptr) || opt->earlyZOnlyOpaque) && hasOpTex));
                auto LodFromUV = [&](float tu0, float tv0, float tu1, float tv1, float tu2, float tv2,
                    const SceneData::Texture2D& tex) -> double {
                        const float dudx = dwA_dx * tu0 + dwB_dx * tu1 + dwC_dx * tu2;
                        const float dvdx = dwA_dx * tv0 + dwB_dx * tv1 + dwC_dx * tv2;
                        const float dudy = dwA_dy * tu0 + dwB_dy * tu1 + dwC_dy * tu2;
                        const float dvdy = dwA_dy * tv0 + dwB_dy * tv1 + dwC_dy * tv2;
                        const float px2 = dudx * dudx * (float)tex.width * (float)tex.width +
                            dvdx * dvdx * (float)tex.height * (float)tex.height;
                        const float py2 = dudy * dudy * (float)tex.width * (float)tex.width +
                            dvdy * dvdy * (float)tex.height * (float)tex.height;
                        const float rho2 = std::max(1.0f, std::max(px2, py2));
                        double lod = 0.5 * std::log2((double)rho2);
                        lod = std::min(lod, (double)(SceneData::MipCount(tex) - 1));
                        return lod;
                    };

                double albedoLod = 0.0;
                if (hasAlbedoTex)
                    albedoLod = LodFromUV(a.tu, a.tv, b.tu, b.tv, c.tu, c.tv, (*textures)[a.texId]);
                double opLod = 0.0;
                if (hasOpTex)
                    opLod = LodFromUV(a.ou, a.ov, b.ou, b.ov, c.ou, c.ov, (*textures)[a.opTex]);

                // Whether shadows are active (decides between the flat-color fast path and the shadow path)
                const bool hasShadow = (shadow && shadow->enabled && shadowMap);

                for (int y = y0; y <= y1; ++y) {
                    float py = (float)y + 0.5f;
                    // Initialize the barycentrics incrementally at the row start (at x0)
                    float wA = EdgeF(b.x, b.y, c.x, c.y, (float)x0 + 0.5f, py) * invArea;
                    float wB = EdgeF(c.x, c.y, a.x, a.y, (float)x0 + 0.5f, py) * invArea;
                    float wC = EdgeF(a.x, a.y, b.x, b.y, (float)x0 + 0.5f, py) * invArea;
                    int x = x0;

#if defined(__AVX2__)
                    // AVX2 8-pixel fast path: no albedo/opacity texture and no shadows (the compositing formula degrades to er + ar*(br+dr) + sr)
                    if (simdOn && !blendMode && !hasAlbedoTex && !hasOpTex && !hasShadow && !hasAoTex) {
                        const __m256 zero = _mm256_setzero_ps();
                        const __m256 one = _mm256_set1_ps(1.0f);
                        const __m256 invZA_v = _mm256_set1_ps(invZA);
                        const __m256 invZB_v = _mm256_set1_ps(invZB);
                        const __m256 invZC_v = _mm256_set1_ps(invZC);
                        const __m256 dwA_dx_v = _mm256_set1_ps(dwA_dx);
                        const __m256 dwB_dx_v = _mm256_set1_ps(dwB_dx);
                        const __m256 dwC_dx_v = _mm256_set1_ps(dwC_dx);
                        const __m256 kf = _mm256_setr_ps(0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f);
                        const __m256 epsW = _mm256_set1_ps(1e-30f);
                        for (; x + 8 <= x1 + 1; x += 8) {
                            const int idx = y * fb.width + x;
                            __m256 wa = _mm256_add_ps(_mm256_set1_ps(wA), _mm256_mul_ps(kf, dwA_dx_v));
                            __m256 wb = _mm256_add_ps(_mm256_set1_ps(wB), _mm256_mul_ps(kf, dwB_dx_v));
                            __m256 wc = _mm256_add_ps(_mm256_set1_ps(wC), _mm256_mul_ps(kf, dwC_dx_v));
                            __m256 invW = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, invZA_v), _mm256_mul_ps(wb, invZB_v)), _mm256_mul_ps(wc, invZC_v));
                            __m256 z = _mm256_div_ps(one, invW);
                            // Mask: all barycentrics >= 0 and invW > 1e-30
                            __m256 mask = _mm256_and_ps(_mm256_and_ps(_mm256_cmp_ps(wa, zero, _CMP_GE_OQ), _mm256_cmp_ps(wb, zero, _CMP_GE_OQ)),
                                _mm256_cmp_ps(wc, zero, _CMP_GE_OQ));
                            mask = _mm256_and_ps(mask, _mm256_cmp_ps(invW, epsW, _CMP_GT_OQ));
                            // Depth test (late depth)
                            __m256 zbOld = _mm256_loadu_ps(&zb.z[idx]);
                            mask = _mm256_and_ps(mask, _mm256_cmp_ps(z, zbOld, _CMP_LT_OQ));
                            if (doEarlyZ) {
                                if (_mm256_movemask_ps(mask) == 0) {
                                    if (earlyzRejected) *earlyzRejected += 8;
                                    wA += 8.0f * dwA_dx; wB += 8.0f * dwB_dx; wC += 8.0f * dwC_dx;
                                    continue;
                                }
                            }
                            // R channel
                            __m256 er = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.er)), _mm256_mul_ps(wb, _mm256_set1_ps(b.er))), _mm256_mul_ps(wc, _mm256_set1_ps(c.er)));
                            __m256 ar = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ar)), _mm256_mul_ps(wb, _mm256_set1_ps(b.ar))), _mm256_mul_ps(wc, _mm256_set1_ps(c.ar)));
                            float ppBr[8], ppBg[8], ppBb[8], ppDr[8], ppDg[8], ppDb[8], ppSr[8], ppSg[8], ppSb[8];
                            if (perPixelPhong && scene) {
                                const __m256 rinv = _mm256_div_ps(one, invW);
                                const __m256 nx8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.nx)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.nx)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.nx)), invZC_v)), rinv);
                                const __m256 ny8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ny)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.ny)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.ny)), invZC_v)), rinv);
                                const __m256 nz8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.nz)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.nz)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.nz)), invZC_v)), rinv);
                                const __m256 wx8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.wx)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.wx)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.wx)), invZC_v)), rinv);
                                const __m256 wy8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.wy)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.wy)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.wy)), invZC_v)), rinv);
                                const __m256 wz8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.wz)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.wz)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.wz)), invZC_v)), rinv);
                                ShadePixels8(*scene, nx8, ny8, nz8, wx8, wy8, wz8,
                                    _mm256_set1_ps(a.ar), _mm256_set1_ps(a.ag), _mm256_set1_ps(a.ab),
                                    _mm256_set1_ps(a.ao), _mm256_set1_ps(a.rough), _mm256_set1_ps(a.metal),
                                    ppBr, ppBg, ppBb, ppDr, ppDg, ppDb, ppSr, ppSg, ppSb);
                            }
                            __m256 br = (perPixelPhong && scene) ? _mm256_loadu_ps(ppBr) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.br)), _mm256_mul_ps(wb, _mm256_set1_ps(b.br))), _mm256_mul_ps(wc, _mm256_set1_ps(c.br)));
                            __m256 dr = (perPixelPhong && scene) ? _mm256_loadu_ps(ppDr) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.dr)), _mm256_mul_ps(wb, _mm256_set1_ps(b.dr))), _mm256_mul_ps(wc, _mm256_set1_ps(c.dr)));
                            __m256 srr = (perPixelPhong && scene) ? _mm256_loadu_ps(ppSr) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sr)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sr))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sr)));
                            __m256 outR = _mm256_add_ps(_mm256_add_ps(er, _mm256_mul_ps(ar, _mm256_add_ps(br, dr))), srr);
                            // G channel
                            __m256 eg = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.eg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.eg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.eg)));
                            __m256 ag = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ag)), _mm256_mul_ps(wb, _mm256_set1_ps(b.ag))), _mm256_mul_ps(wc, _mm256_set1_ps(c.ag)));
                            __m256 bg = (perPixelPhong && scene) ? _mm256_loadu_ps(ppBg) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.bg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.bg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.bg)));
                            __m256 dg = (perPixelPhong && scene) ? _mm256_loadu_ps(ppDg) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.dg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.dg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.dg)));
                            __m256 srg = (perPixelPhong && scene) ? _mm256_loadu_ps(ppSg) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sg)));
                            __m256 outG = _mm256_add_ps(_mm256_add_ps(eg, _mm256_mul_ps(ag, _mm256_add_ps(bg, dg))), srg);
                            // B channel
                            __m256 eb = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.eb)), _mm256_mul_ps(wb, _mm256_set1_ps(b.eb))), _mm256_mul_ps(wc, _mm256_set1_ps(c.eb)));
                            __m256 ab = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ab)), _mm256_mul_ps(wb, _mm256_set1_ps(b.ab))), _mm256_mul_ps(wc, _mm256_set1_ps(c.ab)));
                            __m256 bb = (perPixelPhong && scene) ? _mm256_loadu_ps(ppBb) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.bb)), _mm256_mul_ps(wb, _mm256_set1_ps(b.bb))), _mm256_mul_ps(wc, _mm256_set1_ps(c.bb)));
                            __m256 db = (perPixelPhong && scene) ? _mm256_loadu_ps(ppDb) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.db)), _mm256_mul_ps(wb, _mm256_set1_ps(b.db))), _mm256_mul_ps(wc, _mm256_set1_ps(c.db)));
                            __m256 srb = (perPixelPhong && scene) ? _mm256_loadu_ps(ppSb) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sb)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sb))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sb)));
                            __m256 outB = _mm256_add_ps(_mm256_add_ps(eb, _mm256_mul_ps(ab, _mm256_add_ps(bb, db))), srb);
                            // Clamp to [0,1] and write back under the mask
                            outR = _mm256_min_ps(_mm256_max_ps(outR, zero), one);
                            outG = _mm256_min_ps(_mm256_max_ps(outG, zero), one);
                            outB = _mm256_min_ps(_mm256_max_ps(outB, zero), one);
                            _mm256_storeu_ps(&fb.r[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.r[idx]), outR, mask));
                            _mm256_storeu_ps(&fb.g[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.g[idx]), outG, mask));
                            _mm256_storeu_ps(&fb.b[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.b[idx]), outB, mask));
                            _mm256_storeu_ps(&zb.z[idx], _mm256_blendv_ps(zbOld, z, mask));
                            wA += 8.0f * dwA_dx;
                            wB += 8.0f * dwB_dx;
                            wC += 8.0f * dwC_dx;
                        }
                    }
                    // AVX2 shadow path: attributes and shadow UVs are interpolated with SIMD, and shadow sampling falls back to scalar per lane mask
                    else if (simdOn && !blendMode && !hasAlbedoTex && !hasOpTex && hasShadow && !hasAoTex) {
                        const __m256 one = _mm256_set1_ps(1.0f);
                        const __m256 zero = _mm256_setzero_ps();
                        const __m256 invZA_v = _mm256_set1_ps(invZA);
                        const __m256 invZB_v = _mm256_set1_ps(invZB);
                        const __m256 invZC_v = _mm256_set1_ps(invZC);
                        const __m256 dwA_dx_v = _mm256_set1_ps(dwA_dx);
                        const __m256 dwB_dx_v = _mm256_set1_ps(dwB_dx);
                        const __m256 dwC_dx_v = _mm256_set1_ps(dwC_dx);
                        const __m256 kf = _mm256_setr_ps(0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f);
                        const __m256 epsW = _mm256_set1_ps(1e-30f);
                        for (; x + 8 <= x1 + 1; x += 8) {
                            const int idx = y * fb.width + x;
                            __m256 wa = _mm256_add_ps(_mm256_set1_ps(wA), _mm256_mul_ps(kf, dwA_dx_v));
                            __m256 wb = _mm256_add_ps(_mm256_set1_ps(wB), _mm256_mul_ps(kf, dwB_dx_v));
                            __m256 wc = _mm256_add_ps(_mm256_set1_ps(wC), _mm256_mul_ps(kf, dwC_dx_v));
                            __m256 invW = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, invZA_v), _mm256_mul_ps(wb, invZB_v)), _mm256_mul_ps(wc, invZC_v));
                            __m256 z = _mm256_div_ps(one, invW);
                            __m256 mask = _mm256_and_ps(_mm256_and_ps(_mm256_cmp_ps(wa, zero, _CMP_GE_OQ), _mm256_cmp_ps(wb, zero, _CMP_GE_OQ)),
                                _mm256_cmp_ps(wc, zero, _CMP_GE_OQ));
                            mask = _mm256_and_ps(mask, _mm256_cmp_ps(invW, epsW, _CMP_GT_OQ));
                            __m256 zbOld = _mm256_loadu_ps(&zb.z[idx]);
                            mask = _mm256_and_ps(mask, _mm256_cmp_ps(z, zbOld, _CMP_LT_OQ));
                            const int mv = _mm256_movemask_ps(mask);
                            if (doEarlyZ && mv == 0) {
                                if (earlyzRejected) *earlyzRejected += 8;
                                wA += 8.0f * dwA_dx; wB += 8.0f * dwB_dx; wC += 8.0f * dwC_dx;
                                continue;
                            }
                            // Shadow UV: perspective-correct interpolation
                            __m256 su = _mm256_div_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.su)), _mm256_mul_ps(wb, _mm256_set1_ps(b.su))), _mm256_mul_ps(wc, _mm256_set1_ps(c.su))), invW);
                            __m256 sv = _mm256_div_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sv)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sv))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sv))), invW);
                            __m256 sd = _mm256_div_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sd)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sd))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sd))), invW);
                            float suA[8], svA[8], sdA[8], shA[8];
                            _mm256_storeu_ps(suA, su);
                            _mm256_storeu_ps(svA, sv);
                            _mm256_storeu_ps(sdA, sd);
                            for (int lane = 0; lane < 8; ++lane) {
                                if (((mv >> lane) & 1) == 0) { shA[lane] = 1.0f; continue; }
                                shA[lane] = SampleShadow(*shadowMap, suA[lane], svA[lane], sdA[lane], shadow->bias, shadow->pcf);
                            }
                            const __m256 sh = _mm256_loadu_ps(shA);
                            // Compositing: er + ar*(br + dr*sh) + sr*sh (same formula as the scalar path)
                            __m256 eR = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.er)), _mm256_mul_ps(wb, _mm256_set1_ps(b.er))), _mm256_mul_ps(wc, _mm256_set1_ps(c.er)));
                            __m256 aR = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ar)), _mm256_mul_ps(wb, _mm256_set1_ps(b.ar))), _mm256_mul_ps(wc, _mm256_set1_ps(c.ar)));
                            float ppBr[8], ppBg[8], ppBb[8], ppDr[8], ppDg[8], ppDb[8], ppSr[8], ppSg[8], ppSb[8];
                            if (perPixelPhong && scene) {
                                const __m256 rinv = _mm256_div_ps(one, invW);
                                const __m256 nx8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.nx)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.nx)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.nx)), invZC_v)), rinv);
                                const __m256 ny8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ny)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.ny)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.ny)), invZC_v)), rinv);
                                const __m256 nz8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.nz)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.nz)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.nz)), invZC_v)), rinv);
                                const __m256 wx8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.wx)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.wx)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.wx)), invZC_v)), rinv);
                                const __m256 wy8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.wy)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.wy)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.wy)), invZC_v)), rinv);
                                const __m256 wz8 = _mm256_mul_ps(_mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.wz)), invZA_v), _mm256_mul_ps(_mm256_mul_ps(wb, _mm256_set1_ps(b.wz)), invZB_v)), _mm256_mul_ps(_mm256_mul_ps(wc, _mm256_set1_ps(c.wz)), invZC_v)), rinv);
                                ShadePixels8(*scene, nx8, ny8, nz8, wx8, wy8, wz8,
                                    _mm256_set1_ps(a.ar), _mm256_set1_ps(a.ag), _mm256_set1_ps(a.ab),
                                    _mm256_set1_ps(a.ao), _mm256_set1_ps(a.rough), _mm256_set1_ps(a.metal),
                                    ppBr, ppBg, ppBb, ppDr, ppDg, ppDb, ppSr, ppSg, ppSb);
                            }
                            __m256 bR = (perPixelPhong && scene) ? _mm256_loadu_ps(ppBr) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.br)), _mm256_mul_ps(wb, _mm256_set1_ps(b.br))), _mm256_mul_ps(wc, _mm256_set1_ps(c.br)));
                            __m256 dR = (perPixelPhong && scene) ? _mm256_loadu_ps(ppDr) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.dr)), _mm256_mul_ps(wb, _mm256_set1_ps(b.dr))), _mm256_mul_ps(wc, _mm256_set1_ps(c.dr)));
                            __m256 sR = (perPixelPhong && scene) ? _mm256_loadu_ps(ppSr) : _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sr)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sr))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sr)));

                            __m256 outR = _mm256_add_ps(_mm256_add_ps(eR, _mm256_mul_ps(aR, _mm256_add_ps(bR, _mm256_mul_ps(dR, sh)))), _mm256_mul_ps(sR, sh));
                            __m256 eG = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.eg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.eg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.eg)));
                            __m256 aG = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ag)), _mm256_mul_ps(wb, _mm256_set1_ps(b.ag))), _mm256_mul_ps(wc, _mm256_set1_ps(c.ag)));
                            __m256 bG = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.bg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.bg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.bg)));
                            __m256 dG = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.dg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.dg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.dg)));
                            __m256 sG = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sg)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sg))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sg)));
                            __m256 outG = _mm256_add_ps(_mm256_add_ps(eG, _mm256_mul_ps(aG, _mm256_add_ps(bG, _mm256_mul_ps(dG, sh)))), _mm256_mul_ps(sG, sh));
                            __m256 eB = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.eb)), _mm256_mul_ps(wb, _mm256_set1_ps(b.eb))), _mm256_mul_ps(wc, _mm256_set1_ps(c.eb)));
                            __m256 aB = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.ab)), _mm256_mul_ps(wb, _mm256_set1_ps(b.ab))), _mm256_mul_ps(wc, _mm256_set1_ps(c.ab)));
                            __m256 bB = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.bb)), _mm256_mul_ps(wb, _mm256_set1_ps(b.bb))), _mm256_mul_ps(wc, _mm256_set1_ps(c.bb)));
                            __m256 dB = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.db)), _mm256_mul_ps(wb, _mm256_set1_ps(b.db))), _mm256_mul_ps(wc, _mm256_set1_ps(c.db)));
                            __m256 sB = _mm256_add_ps(_mm256_add_ps(_mm256_mul_ps(wa, _mm256_set1_ps(a.sb)), _mm256_mul_ps(wb, _mm256_set1_ps(b.sb))), _mm256_mul_ps(wc, _mm256_set1_ps(c.sb)));
                            __m256 outB = _mm256_add_ps(_mm256_add_ps(eB, _mm256_mul_ps(aB, _mm256_add_ps(bB, _mm256_mul_ps(dB, sh)))), _mm256_mul_ps(sB, sh));
                            outR = _mm256_min_ps(_mm256_max_ps(outR, zero), one);
                            outG = _mm256_min_ps(_mm256_max_ps(outG, zero), one);
                            outB = _mm256_min_ps(_mm256_max_ps(outB, zero), one);
                            _mm256_storeu_ps(&fb.r[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.r[idx]), outR, mask));
                            _mm256_storeu_ps(&fb.g[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.g[idx]), outG, mask));
                            _mm256_storeu_ps(&fb.b[idx], _mm256_blendv_ps(_mm256_loadu_ps(&fb.b[idx]), outB, mask));
                            _mm256_storeu_ps(&zb.z[idx], _mm256_blendv_ps(zbOld, z, mask));
                            wA += 8.0f * dwA_dx;
                            wB += 8.0f * dwB_dx;
                            wC += 8.0f * dwC_dx;
                        }
                    }
#elif defined(__SSE2__)
                    // SSE2 4-pixel fast path (fallback when AVX2 is unavailable): no textures and no shadows
                    if (simdOn && !blendMode && !hasAlbedoTex && !hasOpTex && !hasShadow && !hasAoTex) {
                        const __m128 zero = _mm_setzero_ps();
                        const __m128 one = _mm_set1_ps(1.0f);
                        const __m128 invZA_v = _mm_set1_ps(invZA);
                        const __m128 invZB_v = _mm_set1_ps(invZB);
                        const __m128 invZC_v = _mm_set1_ps(invZC);
                        const __m128 dwA_dx_v = _mm_set1_ps(dwA_dx);
                        const __m128 dwB_dx_v = _mm_set1_ps(dwB_dx);
                        const __m128 dwC_dx_v = _mm_set1_ps(dwC_dx);
                        const __m128 kf = _mm_setr_ps(0.0f, 1.0f, 2.0f, 3.0f);
                        const __m128 epsW = _mm_set1_ps(1e-30f);
                        for (; x + 4 <= x1 + 1; x += 4) {
                            const int idx = y * fb.width + x;
                            __m128 wa = _mm_add_ps(_mm_set1_ps(wA), _mm_mul_ps(kf, dwA_dx_v));
                            __m128 wb = _mm_add_ps(_mm_set1_ps(wB), _mm_mul_ps(kf, dwB_dx_v));
                            __m128 wc = _mm_add_ps(_mm_set1_ps(wC), _mm_mul_ps(kf, dwC_dx_v));
                            __m128 invW = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, invZA_v), _mm_mul_ps(wb, invZB_v)), _mm_mul_ps(wc, invZC_v));
                            __m128 z = _mm_div_ps(one, invW);
                            __m128 mask = _mm_and_ps(_mm_and_ps(_mm_cmpge_ps(wa, zero), _mm_cmpge_ps(wb, zero)), _mm_cmpge_ps(wc, zero));
                            mask = _mm_and_ps(mask, _mm_cmpgt_ps(invW, epsW));
                            __m128 zbOld = _mm_loadu_ps(&zb.z[idx]);
                            mask = _mm_and_ps(mask, _mm_cmplt_ps(z, zbOld));
                            if (doEarlyZ && _mm_movemask_ps(mask) == 0) {
                                if (earlyzRejected) *earlyzRejected += 4;
                                wA += 4.0f * dwA_dx; wB += 4.0f * dwB_dx; wC += 4.0f * dwC_dx;
                                continue;
                            }
                            auto blend = [](const __m128& oldv, const __m128& nv, const __m128& m) {
                                return _mm_or_ps(_mm_and_ps(m, nv), _mm_andnot_ps(m, oldv));
                                };
                            __m128 eR = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.er)), _mm_mul_ps(wb, _mm_set1_ps(b.er))), _mm_mul_ps(wc, _mm_set1_ps(c.er)));
                            __m128 aR = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.ar)), _mm_mul_ps(wb, _mm_set1_ps(b.ar))), _mm_mul_ps(wc, _mm_set1_ps(c.ar)));
                            __m128 bR = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.br)), _mm_mul_ps(wb, _mm_set1_ps(b.br))), _mm_mul_ps(wc, _mm_set1_ps(c.br)));
                            __m128 dR = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.dr)), _mm_mul_ps(wb, _mm_set1_ps(b.dr))), _mm_mul_ps(wc, _mm_set1_ps(c.dr)));
                            __m128 sR = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.sr)), _mm_mul_ps(wb, _mm_set1_ps(b.sr))), _mm_mul_ps(wc, _mm_set1_ps(c.sr)));
                            __m128 outR = _mm_add_ps(_mm_add_ps(eR, _mm_mul_ps(aR, _mm_add_ps(bR, dR))), sR);
                            __m128 eG = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.eg)), _mm_mul_ps(wb, _mm_set1_ps(b.eg))), _mm_mul_ps(wc, _mm_set1_ps(c.eg)));
                            __m128 aG = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.ag)), _mm_mul_ps(wb, _mm_set1_ps(b.ag))), _mm_mul_ps(wc, _mm_set1_ps(c.ag)));
                            __m128 bG = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.bg)), _mm_mul_ps(wb, _mm_set1_ps(b.bg))), _mm_mul_ps(wc, _mm_set1_ps(c.bg)));
                            __m128 dG = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.dg)), _mm_mul_ps(wb, _mm_set1_ps(b.dg))), _mm_mul_ps(wc, _mm_set1_ps(c.dg)));
                            __m128 sG = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.sg)), _mm_mul_ps(wb, _mm_set1_ps(b.sg))), _mm_mul_ps(wc, _mm_set1_ps(c.sg)));
                            __m128 outG = _mm_add_ps(_mm_add_ps(eG, _mm_mul_ps(aG, _mm_add_ps(bG, dG))), sG);
                            __m128 eB = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.eb)), _mm_mul_ps(wb, _mm_set1_ps(b.eb))), _mm_mul_ps(wc, _mm_set1_ps(c.eb)));
                            __m128 aB = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.ab)), _mm_mul_ps(wb, _mm_set1_ps(b.ab))), _mm_mul_ps(wc, _mm_set1_ps(c.ab)));
                            __m128 bB = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.bb)), _mm_mul_ps(wb, _mm_set1_ps(b.bb))), _mm_mul_ps(wc, _mm_set1_ps(c.bb)));
                            __m128 dB = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.db)), _mm_mul_ps(wb, _mm_set1_ps(b.db))), _mm_mul_ps(wc, _mm_set1_ps(c.db)));
                            __m128 sB = _mm_add_ps(_mm_add_ps(_mm_mul_ps(wa, _mm_set1_ps(a.sb)), _mm_mul_ps(wb, _mm_set1_ps(b.sb))), _mm_mul_ps(wc, _mm_set1_ps(c.sb)));
                            __m128 outB = _mm_add_ps(_mm_add_ps(eB, _mm_mul_ps(aB, _mm_add_ps(bB, dB))), sB);
                            outR = _mm_min_ps(_mm_max_ps(outR, zero), one);
                            outG = _mm_min_ps(_mm_max_ps(outG, zero), one);
                            outB = _mm_min_ps(_mm_max_ps(outB, zero), one);
                            _mm_storeu_ps(&fb.r[idx], blend(_mm_loadu_ps(&fb.r[idx]), outR, mask));
                            _mm_storeu_ps(&fb.g[idx], blend(_mm_loadu_ps(&fb.g[idx]), outG, mask));
                            _mm_storeu_ps(&fb.b[idx], blend(_mm_loadu_ps(&fb.b[idx]), outB, mask));
                            _mm_storeu_ps(&zb.z[idx], blend(zbOld, z, mask));
                            wA += 4.0f * dwA_dx;
                            wB += 4.0f * dwB_dx;
                            wC += 4.0f * dwC_dx;
                        }
                    }
#endif

                    // Scalar path (textured/shadowed cases, or the AVX2 tail): accumulates with barycentric increments
                    for (; x <= x1; ++x) {
                        const float cwA = wA, cwB = wB, cwC = wC;
                        wA += dwA_dx; wB += dwB_dx; wC += dwC_dx;
                        {
                            const int qpx = x * 256 + 128, qpy = y * 256 + 128;
                            if (!CoverInt(qpx, qpy, qax, qay, qbx, qby, qcx, qcy, qsign)) continue;
                        }
                        float invW = cwA * invZA + cwB * invZB + cwC * invZC;
                        if (invW <= 1e-30f) continue;
                        float z = 1.0f / invW;
                        int idx = y * fb.width + x;
                        const bool depthPass = (z < zb.z[idx]);

                        if (!blendMode) {
                            if (earlyzActive && !depthPass) {
                                if (earlyzRejected) *earlyzRejected += 1;
                                continue;
                            }
                        }
                        else {
                            if (!depthPass) continue;
                        }

                        double alpha = (double)blendAlpha;
                        if (hasOpTex) {
                            float ou = (cwA * a.ou * invZA + cwB * b.ou * invZB + cwC * c.ou * invZC) / invW;
                            float ov = (cwA * a.ov * invZA + cwB * b.ov * invZB + cwC * c.ov * invZC) / invW;
                            alpha = SceneData::SampleTextureTrilinearA((*textures)[a.opTex], (double)ou, (double)ov, opLod);
                        }
                        if (hairDither && alpha > 0.0 && alpha < 1.0) {
                            double dith = Mathematics_and_Physics::AnimInfo::Bayer4x4(x, y);
                            if (hairDither->taaAware)
                                dith = Mathematics_and_Physics::AnimInfo::Bayer4x4(x * 3 + y, y * 5 + x);
                            alpha = Clamp(alpha + (dith - 0.5) * hairDither->ditherScale, 0.0, 1.0);
                        }
                        if (blendMode) {
                            if (alpha < 1e-4) continue;
                        }
                        else if (alpha < 0.5) {
                            continue;
                        }

                        if (!blendMode) {
                            if (!earlyzActive && !depthPass) continue;
                            zb.z[idx] = z;
                        }

                        float texR = 1.0f, texG = 1.0f, texB = 1.0f;
                        float texU = 0.0f, texV = 0.0f;
                        if (hasAlbedoTex || hasAoTex) {
                            texU = (cwA * a.tu * invZA + cwB * b.tu * invZB + cwC * c.tu * invZC) / invW;
                            texV = (cwA * a.tv * invZA + cwB * b.tv * invZB + cwC * c.tv * invZC) / invW;
                        }
                        if (hasAlbedoTex) {
                            Vec3 tc = SceneData::SampleTextureTrilinear((*textures)[a.texId], (double)texU, (double)texV, albedoLod);
                            texR = (float)tc.x;
                            texG = (float)tc.y;
                            texB = (float)tc.z;
                        }

                        float sh = 1.0f;
                        if (shadow && shadow->enabled && shadowMap) {
                            float su = (cwA * a.su * invZA + cwB * b.su * invZB + cwC * c.su * invZC) / invW;
                            float sv = (cwA * a.sv * invZA + cwB * b.sv * invZB + cwC * c.sv * invZC) / invW;
                            float sd = (cwA * a.sd * invZA + cwB * b.sd * invZB + cwC * c.sd * invZC) / invW;
                            sh = SampleShadow(*shadowMap, su, sv, sd, shadow->bias, shadow->pcf);
                        }

                        float er = cwA * a.er + cwB * b.er + cwC * c.er;
                        float eg = cwA * a.eg + cwB * b.eg + cwC * c.eg;
                        float eb = cwA * a.eb + cwB * b.eb + cwC * c.eb;
                        float ar = cwA * a.ar + cwB * b.ar + cwC * c.ar;
                        float ag = cwA * a.ag + cwB * b.ag + cwC * c.ag;
                        float ab = cwA * a.ab + cwB * b.ab + cwC * c.ab;
                        float br, bg, bb, dr, dg, db, srr, srg, srb;
                        if (perPixelPhong && scene) {
                            const float rinv = 1.0f / invW;
                            const Vec3 nrm(
                                (cwA * a.nx * invZA + cwB * b.nx * invZB + cwC * c.nx * invZC) * rinv,
                                (cwA * a.ny * invZA + cwB * b.ny * invZB + cwC * c.ny * invZC) * rinv,
                                (cwA * a.nz * invZA + cwB * b.nz * invZB + cwC * c.nz * invZC) * rinv);
                            const Vec3 pos(
                                (cwA * a.wx * invZA + cwB * b.wx * invZB + cwC * c.wx * invZC) * rinv,
                                (cwA * a.wy * invZA + cwB * b.wy * invZB + cwC * c.wy * invZC) * rinv,
                                (cwA * a.wz * invZA + cwB * b.wz * invZB + cwC * c.wz * invZC) * rinv);
                            const Vec3 alb(ar * texR, ag * texG, ab * texB);
                            ShadePixel(*scene, nrm, pos, alb,
                                (double)a.ao, (double)a.rough, (double)a.metal,
                                br, bg, bb, dr, dg, db, srr, srg, srb);
                        }
                        else {
                            br = cwA * a.br + cwB * b.br + cwC * c.br;
                            bg = cwA * a.bg + cwB * b.bg + cwC * c.bg;
                            bb = cwA * a.bb + cwB * b.bb + cwC * c.bb;
                            dr = cwA * a.dr + cwB * b.dr + cwC * c.dr;
                            dg = cwA * a.dg + cwB * b.dg + cwC * c.dg;
                            db = cwA * a.db + cwB * b.db + cwC * c.db;
                            srr = cwA * a.sr + cwB * b.sr + cwC * c.sr;
                            srg = cwA * a.sg + cwB * b.sg + cwC * c.sg;
                            srb = cwA * a.sb + cwB * b.sb + cwC * c.sb;
                        }

                        float aoEff = a.aoU;
                        if (hasAoTex)
                            aoEff = (float)SceneData::SampleTextureTrilinearScalar((*textures)[a.aoTex], (double)texU, (double)texV, albedoLod);
                        float emR = 1.0f, emG = 1.0f, emB = 1.0f;
                        if (a.emTex >= 0 && a.emTex < (int)textures->size()) {
                            const float eu = (cwA * a.emU * invZA + cwB * b.emU * invZB + cwC * c.emU * invZC) / invW;
                            const float ev = (cwA * a.emV * invZA + cwB * b.emV * invZB + cwC * c.emV * invZC) / invW;
                            Vec3 em = SceneData::SampleTextureTrilinear((*textures)[a.emTex], (double)eu, (double)ev, albedoLod);
                            emR = (float)em.x; emG = (float)em.y; emB = (float)em.z;
                        }
                        const float srcR = (float)Clamp((double)(er * emR + (ar * texR) * (br * aoEff + dr * sh) + srr * sh), 0.0, 1.0);
                        const float srcG = (float)Clamp((double)(eg * emG + (ag * texG) * (bg * aoEff + dg * sh) + srg * sh), 0.0, 1.0);
                        const float srcB = (float)Clamp((double)(eb * emB + (ab * texB) * (bb * aoEff + db * sh) + srb * sh), 0.0, 1.0);
                        if (blendMode) {
                            const float ia = 1.0f - (float)alpha;
                            fb.r[idx] = fb.r[idx] * ia + srcR * (float)alpha;
                            fb.g[idx] = fb.g[idx] * ia + srcG * (float)alpha;
                            fb.b[idx] = fb.b[idx] * ia + srcB * (float)alpha;
                        }
                        else {
                            fb.r[idx] = srcR;
                            fb.g[idx] = srcG;
                            fb.b[idx] = srcB;
                        }
                    }
                }
            }
        }
    }
}
#pragma warning(pop)
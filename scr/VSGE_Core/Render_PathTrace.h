#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_PathTrace_Type.h"
#include "Render_PathTrace_Sampler.h"
#include "Render_PathTrace_Bvh.h"
#include "Render_PathTrace_Build.h"
#include "Render_PathTrace_Shade.h"
#include "Render_PathTrace_Trace.h"
#include "Render_PathTrace_Spectral.h"
#include "Render_PathTrace_Gpu.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// ProConfig → Config::RenderPathTraceOpt；DebugView → Config::RenderDebugView；ProStats → PathTraceStats。
// The GPU master switch comes from RenderCfg.gpuEnabled; the hard memory cap is passed in by the caller (GlobalCfg.memoryLimitBytes).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            namespace SD = Mathematics_and_Physics::SceneData;
            namespace Cfg = Mathematics_and_Physics::Config;

            using PathTraceOpt = Cfg::RenderPathTraceOpt;
            using RenderDebugViewT = Cfg::RenderDebugView;

            // ================== Debug views ==================
            static Vec3R ShadePrimaryDebugR(const Ray& ray, const SceneData::Scene& scene,
                const std::vector<Tri>& tris, const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                const std::vector<BVHNode>& primNodes, const std::vector<int>& primOrder,
                Real pixelSolidAngle, RenderDebugViewT view, Real maxDist) {
                Hit hit;
                bool any = IntersectBVHR(ray, tris, nodes, order, hit);
                if (IntersectPrimBVHR(ray, scene, ray.time, primNodes, primOrder, hit)) any = true;
                if (!any) return Vec3R(0, 0, 0);
                switch (view) {
                case RenderDebugViewT::Normal: {
                    if (hit.type == 0) {
                        const Tri& tri = tris[hit.idx];
                        Real w0, w1, w2;
                        TriBarycentricR(tri, hit.p, w0, w1, w2);
                        Vec3R N;
                        ResolveShadingNormalR(tri, scene, hit.n, w0, w1, w2, hit.t, pixelSolidAngle, N);
                        return Mul(Add(N, Vec3R(1, 1, 1)), (Real)0.5);
                    }
                    return Mul(Add(hit.n, Vec3R(1, 1, 1)), (Real)0.5);
                }
                case RenderDebugViewT::Depth: {
                    Real d = ClampR(hit.t / maxDist, (Real)0, (Real)1);
                    return Vec3R(d, d, d);
                }
                case RenderDebugViewT::Emission:
                    return (hit.type == 0) ? tris[hit.idx].emissive : Vec3R(0, 0, 0);
                case RenderDebugViewT::Albedo: {
                    if (hit.type != 0) return (hit.type == 1) ? ToR(scene.points[hit.idx].color) : ToR(scene.lines[hit.idx].color);
                    const Tri& tri = tris[hit.idx];
                    if (tri.texId >= 0 && tri.texId < (int)scene.textures.size()) {
                        Real w0, w1, w2;
                        TriBarycentricR(tri, hit.p, w0, w1, w2);
                        Real u, v; int tex = tri.texId;
                        TriResolveUVR(tri, tri.texId, w0, w1, w2, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            Real lod = TextureLodR(scene, tri, tri.texId, hit.t, pixelSolidAngle);
                            return ToR(SceneData::SampleTextureTrilinear(scene.textures[tex], (double)u, (double)v, (double)lod));
                        }
                    }
                    return tri.albedo;
                }
                case RenderDebugViewT::Roughness:
                    return (hit.type == 0) ? Vec3R(tris[hit.idx].roughness, tris[hit.idx].roughness, tris[hit.idx].roughness) : Vec3R(0, 0, 0);
                case RenderDebugViewT::Metallic:
                    return (hit.type == 0) ? Vec3R(tris[hit.idx].metallic, tris[hit.idx].metallic, tris[hit.idx].metallic) : Vec3R(0, 0, 0);
                case RenderDebugViewT::AO:
                    return (hit.type == 0) ? Vec3R(tris[hit.idx].ao, tris[hit.idx].ao, tris[hit.idx].ao) : Vec3R(0, 0, 0);
                default:
                    return Vec3R(0, 0, 0);
                }
            }

            static void ResizeR(Image& img, int w, int h) {
                if (img.width == w && img.height == h) return;
                img.width = w; img.height = h;
                img.r.assign((size_t)w * h, 0.0);
                img.g.assign((size_t)w * h, 0.0);
                img.b.assign((size_t)w * h, 0.0);
            }
            static void SetPixelR(Image& img, int x, int y, const Vec3R& c) {
                int i = y * img.width + x;
                img.r[i] = (double)c.x; img.g[i] = (double)c.y; img.b[i] = (double)c.z;
            }

            static void RenderRgbImpl(const SceneData::Scene& scene, int W, int H,
                const PathTraceOpt& cfg, const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                bool gpuEnabled, const EnvData& env, Image& out, PathTraceStats& stats, std::string& err,
                std::function<void(int, int)>* progress = nullptr) {
                ResizeR(out, W, H);
                auto t0 = std::chrono::high_resolution_clock::now();

                std::vector<Tri> tris;
                GatherTrianglesR(scene, tris);
                std::vector<BVHNode> nodes; std::vector<int> order;
                BuildBVHR(tris, nodes, order);
                std::vector<BVHNode> primNodes; std::vector<int> primOrder;
                BuildPrimBVHR(scene, (Real)0, cfg.motionBlur ? (Real)cfg.shutterTime : (Real)0, primNodes, primOrder);
                std::vector<EmissiveTri> emissives; std::vector<double> emissiveCdf; Real totalArea = 0;
                BuildEmissiveCdfR(tris, emissives, emissiveCdf, totalArea);

                auto t1 = std::chrono::high_resolution_clock::now();
                stats.setupMs = std::chrono::duration<double, std::milli>(t1 - t0).count();

                int nt = Common::ThreadCount();
                stats.threads = nt;
                CameraBasis cb = MakeCameraBasisR(scene.camera, W, H);
                Real maxDist = (Real)std::max(scene.camera.farPlane, 100.0);
                Real pixelSolidAngle = std::pow((Real)2 * cb.tanF / (Real)H, (Real)2);

                std::vector<long long> pathT(nt, 0), bounceT(nt, 0), shadowT(nt, 0), sppT(nt, 0);

                WarmupSobolND(8);

                const bool useGpu = gpuEnabled && !cfg.gpu.forceCpu && !cfg.motionBlur
                    && cfg.debugView == RenderDebugViewT::Final && !cfg.sampler.adaptive;
                PathTraceGpu& gpu = PathTraceGpuCache();
                bool gpuReady = false;
                std::vector<int> gpuTriId;
                std::vector<double> gpuT;
                if (useGpu) {
                    std::string gerr;
                    if (PathTraceGpuInit(gpu, gerr)) {
                        std::string uerr;
                        if (!PathTraceGpuUploadScene(gpu, tris, nodes, order, uerr)) {
                            gerr = uerr;
                        }
                        else {
                            const int N = W * H * cfg.sampler.spp;
                            gpuTriId.assign(N, -2);
                            gpuT.assign(N, 0.0);
                            const int batch = (cfg.gpu.batchSize > 0) ? cfg.gpu.batchSize : std::max(W * H, 1);
                            bool okAll = true;
                            long long fallbacks = 0;
                            for (int start = 0; start < N && okAll; start += batch) {
                                const int cnt = std::min(batch, N - start);
                                std::vector<Ray> rays(cnt);
                                std::vector<int> gmap(cnt);
                                for (int k = 0; k < cnt; ++k) {
                                    const int g = start + k;
                                    const int si = g % cfg.sampler.spp;
                                    const int px = (g / cfg.sampler.spp) % W;
                                    const int py = g / (cfg.sampler.spp * W);
                                    Sampler smp;
                                    smp.rng = cfg.seed ^ ((uint64_t)py * 0x9E3779B97F4A7C15ULL) ^ ((uint64_t)px * 0xD1B54A32D192ED03ULL);
                                    smp.sobol = cfg.sampler.useSobol;
                                    smp.cp = cfg.sampler.cranleyPatterson;
                                    smp.index = si; smp.dim = 0;
                                    rays[k] = CameraRayR(cb, px, py, W, H, cfg, smp);
                                    gmap[k] = g;
                                }
                                std::vector<float> outHit;
                                std::string berr;
                                if (!PathTraceGpuPrimary(gpu, rays, outHit, berr)) { okAll = false; gerr = berr; break; }
                                for (int k = 0; k < cnt; ++k) {
                                    const int g = gmap[k];
                                    const int triId = (int)outHit[k * 4 + 3];
                                    const Real t = (Real)outHit[k * 4 + 0];
                                    Hit h; bool consistent = false;
                                    PathTraceGpuVerifyPrimary(scene, tris, nodes, order, primNodes, primOrder,
                                        rays[k], triId, t, pixelSolidAngle, faceCfg, faceData, cfg, h, consistent);
                                    if (consistent) {
                                        gpuTriId[g] = h.hit ? h.triId : -1;
                                        gpuT[g] = (double)h.t;
                                    }
                                    else {
                                        ++fallbacks;
                                    }
                                }
                            }
                            gpuReady = okAll;
                            stats.gpuRays = (long long)N;
                            stats.gpuFallbacks = fallbacks;
                            if (!okAll) { gpuTriId.clear(); gpuT.clear(); }
                        }
                    }
                    if (gpuReady) {
                        stats.gpuInfo = "opencl";
                    }
                    else {
                        stats.gpuRays = 0;
                        stats.gpuFallbacks = 0;
                        stats.gpuInfo = gerr.empty() ? "gpu-fallback" : gerr;
                        err = stats.gpuInfo;
                    }
                }
                else {
                    stats.gpuInfo = cfg.gpu.forceCpu ? "cpu-forced"
                        : (cfg.motionBlur ? "cpu-motionblur" : "cpu-disabled");
                    if (cfg.gpu.forceCpu && gpu.ok) PathTraceGpuRelease(gpu);
                }

                std::atomic<int> doneRows{ 0 };
#pragma omp parallel
                {
#ifdef _OPENMP
                    int tid = omp_get_thread_num();
#else
                    int tid = 0;
#endif
                    const uint64_t baseSeed = cfg.seed;

#pragma omp for schedule(dynamic)
                    for (int y = 0; y < H; ++y) {
                        for (int x = 0; x < W; ++x) {
                            Vec3R acc(0, 0, 0);
                            if (cfg.debugView == RenderDebugViewT::Final) {
                                Sampler smp;
                                smp.rng = baseSeed ^ ((uint64_t)y * 0x9E3779B97F4A7C15ULL) ^ ((uint64_t)x * 0xD1B54A32D192ED03ULL);
                                smp.sobol = cfg.sampler.useSobol;
                                smp.cp = cfg.sampler.cranleyPatterson;

                                Vec3R mean(0, 0, 0), m2(0, 0, 0);
                                long long n = 0;
                                bool adaptiveOn = cfg.sampler.adaptive && cfg.sampler.spp > 1;
                                int passes = 0;
                                const int checkEvery = 4;
                                const int checkStart = std::max(cfg.sampler.adaptiveMinSpp, 16);

                                for (int si = 0; si < cfg.sampler.spp; ++si) {
                                    smp.index = si;
                                    smp.dim = 0;
                                    Ray ray = CameraRayR(cb, x, y, W, H, cfg, smp);
                                    Vec3R L;
                                    const int gi = (y * W + x) * cfg.sampler.spp + si;
                                    if (gpuReady && gpuTriId[gi] != -2) {
                                        if (gpuTriId[gi] >= 0) {
                                            Hit h;
                                            const Tri& tri = tris[gpuTriId[gi]];
                                            Real tt; Vec3R p, nrm;
                                            if (RayTriIntersectR(ray, tri, tt, p, nrm)) {
                                                h.hit = true; h.t = (Real)gpuT[gi]; h.p = p; h.n = nrm;
                                                h.triId = gpuTriId[gi]; h.type = 0; h.idx = gpuTriId[gi];
                                                L = RadianceFromHitR(h, ray, scene, tris, nodes, order, primNodes, primOrder,
                                                    emissives, emissiveCdf, totalArea, env, faceCfg, faceData, cfg, 0,
                                                    pixelSolidAngle, smp, bounceT[tid], shadowT[tid]);
                                            }
                                            else {
                                                L = RadianceR(ray, scene, tris, nodes, order, primNodes, primOrder,
                                                    emissives, emissiveCdf, totalArea, env, faceCfg, faceData, cfg, 0,
                                                    pixelSolidAngle, smp, bounceT[tid], shadowT[tid]);
                                            }
                                        }
                                        else {
                                            L = env.ready ? EvalEnvR(scene, env, ray.d) : Vec3R(0, 0, 0);
                                        }
                                    }
                                    else {
                                        L = RadianceR(ray, scene, tris, nodes, order, primNodes, primOrder,
                                            emissives, emissiveCdf, totalArea, env, faceCfg, faceData, cfg, 0,
                                            pixelSolidAngle, smp, bounceT[tid], shadowT[tid]);
                                    }
                                    ++n;
                                    if (adaptiveOn) {
                                        Real delta = L.x - mean.x;
                                        Real nm = mean.x + delta / (Real)n;
                                        m2.x += delta * (L.x - nm); mean.x = nm;
                                        delta = L.y - mean.y;
                                        nm = mean.y + delta / (Real)n;
                                        m2.y += delta * (L.y - nm); mean.y = nm;
                                        delta = L.z - mean.z;
                                        nm = mean.z + delta / (Real)n;
                                        m2.z += delta * (L.z - nm); mean.z = nm;
                                        if (n >= checkStart && (n % checkEvery) == 0) {
                                            Real vm = std::max(std::max(std::fabs(mean.x), std::fabs(mean.y)), std::fabs(mean.z));
                                            Real vr = std::max(std::max(m2.x, m2.y), m2.z) / (Real)(n - 1);
                                            if (std::sqrt(vr) <= (Real)cfg.sampler.adaptiveTol * (vm + (Real)1e-3)) passes++;
                                            else passes = 0;
                                            if (passes >= 2) break;
                                        }
                                    }
                                    else {
                                        acc = Add(acc, L);
                                    }
                                }
                                if (adaptiveOn) acc = mean;
                                else acc = Mul(acc, (Real)1 / (Real)cfg.sampler.spp);
                                pathT[tid] += n;
                                sppT[tid] += n;
                            }
                            else {
                                Sampler smp;
                                smp.rng = baseSeed ^ ((uint64_t)y * 0x9E3779B97F4A7C15ULL) ^ ((uint64_t)x * 0xD1B54A32D192ED03ULL);
                                smp.sobol = cfg.sampler.useSobol;
                                smp.cp = cfg.sampler.cranleyPatterson;
                                smp.index = 0; smp.dim = 0;
                                Ray ray = CameraRayR(cb, x, y, W, H, cfg, smp);
                                acc = ShadePrimaryDebugR(ray, scene, tris, nodes, order, primNodes, primOrder,
                                    pixelSolidAngle, cfg.debugView, maxDist);
                                pathT[tid] += 1; sppT[tid] += 1;
                            }
                            SetPixelR(out, x, y, acc);
                        }
                        const int d = ++doneRows;
                        if (progress) (*progress)(d, H);
                    }
                }
                stats.paths = stats.bounces = stats.shadowRays = stats.sppAcc = 0;
                for (int i = 0; i < nt; ++i) {
                    stats.paths += pathT[i];
                    stats.bounces += bounceT[i];
                    stats.shadowRays += shadowT[i];
                    stats.sppAcc += sppT[i];
                }
                auto t2 = std::chrono::high_resolution_clock::now();
                stats.renderMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
            }

            static void RenderSpectralImpl(const SceneData::Scene& scene, int W, int H,
                const PathTraceOpt& cfg, const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                Image& out, PathTraceStats& stats,
                std::function<void(int, int)>* progress = nullptr) {
                ResizeR(out, W, H);
                auto t0 = std::chrono::high_resolution_clock::now();
                std::vector<Tri> tris;
                GatherTrianglesR(scene, tris);
                std::vector<BVHNode> nodes; std::vector<int> order;
                BuildBVHR(tris, nodes, order);
                std::vector<BVHNode> primNodes; std::vector<int> primOrder;
                BuildPrimBVHR(scene, (Real)0, cfg.motionBlur ? (Real)cfg.shutterTime : (Real)0, primNodes, primOrder);
                std::vector<EmissiveTri> emissives; std::vector<double> emissiveCdf; Real totalArea = 0;
                BuildEmissiveCdfR(tris, emissives, emissiveCdf, totalArea);
                EnvData env;
                BuildEnvData(scene, cfg, env);
                auto t1 = std::chrono::high_resolution_clock::now();
                stats.setupMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
                int nt = Common::ThreadCount();
                stats.threads = nt;
                CameraBasis cb = MakeCameraBasisR(scene.camera, W, H);
                Real pixelSolidAngle = std::pow((Real)2 * cb.tanF / (Real)H, (Real)2);
                const int B = cfg.spectral.bands;
                WarmupSobolND(8);
                std::vector<long long> sppT(nt, 0), pathT(nt, 0), bounceT(nt, 0), shadowT(nt, 0);
                std::atomic<int> doneRows{ 0 };
#pragma omp parallel
                {
#ifdef _OPENMP
                    int tid = omp_get_thread_num();
#else
                    int tid = 0;
#endif
                    const uint64_t baseSeed = cfg.seed;
#pragma omp for schedule(dynamic)
                    for (int y = 0; y < H; ++y) {
                        for (int x = 0; x < W; ++x) {
                            std::vector<double> spec((size_t)B, 0.0);
                            Sampler smp;
                            smp.rng = baseSeed ^ ((uint64_t)y * 0x9E3779B97F4A7C15ULL) ^ ((uint64_t)x * 0xD1B54A32D192ED03ULL);
                            smp.sobol = cfg.sampler.useSobol;
                            smp.cp = cfg.sampler.cranleyPatterson;
                            const bool adaptiveOn = cfg.sampler.adaptive && cfg.sampler.spp > 1;
                            const int checkEvery = 4;
                            const int checkStart = std::max(cfg.sampler.adaptiveMinSpp, 16);
                            double meanL = 0.0, m2L = 0.0;
                            long long nS = 0;
                            int passes = 0;
                            for (int si = 0; si < cfg.sampler.spp; ++si) {
                                smp.index = si; smp.dim = 0;
                                Ray ray = CameraRayR(cb, x, y, W, H, cfg, smp);
                                std::vector<double> band((size_t)B, 0.0);
                                RadianceSpectral(ray, scene, tris, nodes, order, primNodes, primOrder,
                                    emissives, emissiveCdf, totalArea, env, faceCfg, faceData, cfg, 0, pixelSolidAngle, smp, B,
                                    band.data(), bounceT[tid], shadowT[tid]);
                                for (int b = 0; b < B; ++b) spec[(size_t)b] += band[(size_t)b];
                                ++nS;
                                if (adaptiveOn) {
                                    const double sampleL = SpectrumMean(band.data(), B);
                                    const double d = sampleL - meanL;
                                    const double nm = meanL + d / (double)nS;
                                    m2L += d * (sampleL - nm);
                                    meanL = nm;
                                    if (nS >= checkStart && (nS % checkEvery) == 0) {
                                        const double vr = m2L / (double)(nS - 1);
                                        if (std::sqrt(vr) <= cfg.sampler.adaptiveTol * (std::fabs(meanL) + 1e-3)) passes++;
                                        else passes = 0;
                                        if (passes >= 2) break;
                                    }
                                }
                            }
                            const double inv = (nS > 0) ? 1.0 / (double)nS : 0.0;
                            for (int b = 0; b < B; ++b) spec[(size_t)b] *= inv;
                            double r, g, b;
                            SpectrumToRgb(spec.data(), B, cfg.spectral.whitePoint, r, g, b);
                            int i = y * out.width + x;
                            out.r[i] = r; out.g[i] = g; out.b[i] = b;
                            sppT[tid] += nS;
                            pathT[tid] += nS;
                        }
                        const int d = ++doneRows;
                        if (progress) (*progress)(d, H);
                    }
                }
                stats.paths = stats.bounces = stats.shadowRays = stats.sppAcc = 0;
                for (int i = 0; i < nt; ++i) {
                    stats.paths += pathT[i];
                    stats.bounces += bounceT[i];
                    stats.shadowRays += shadowT[i];
                    stats.sppAcc += sppT[i];
                }
                auto t2 = std::chrono::high_resolution_clock::now();
                stats.renderMs = std::chrono::duration<double, std::milli>(t2 - t1).count();
            }

            // ================== Main entry ==================
            static bool Render(const SceneData::Scene& scene, int W, int H,
                const Cfg::RenderCfg& renderCfg, size_t memoryLimitBytes,
                Image& out, PathTraceStats& stats, std::string& err,
                std::function<void(int, int)>* progress = nullptr) {
                err.clear();
                stats = PathTraceStats();
                if (W <= 0 || H <= 0) { err = "invalid resolution"; return false; }

                const PathTraceOpt& cfg = renderCfg.pathTrace;
                const SD::FaceConfig* faceCfg = renderCfg.faceCfg;
                const SD::FaceRenderData* faceData = renderCfg.faceData;
                const bool gpuEnabled = renderCfg.gpuEnabled;

                int bands = cfg.spectral.bands;
                bool spectral = cfg.spectral.enabled;
                int rw = W, rh = H;
                {
                    size_t texBytes = 0;
                    for (const auto& t : scene.textures) {
                        texBytes += t.data.size();
                        for (const auto& m : t.mips) texBytes += m.data.size();
                    }
                    auto estBytes = [&](int w, int h, bool spec, int b) {
                        size_t s = (size_t)w * h * 3 * sizeof(double);
                        if (spec) s += (size_t)w * h * (size_t)b * sizeof(double);
                        return s + texBytes + ((size_t)64 << 20);
                        };
                    if (!SceneData::CheckMemoryBudget(estBytes(rw, rh, spectral, bands), memoryLimitBytes, err)) {
                        if (spectral && cfg.memory.allowBandFallback && bands > 8) {
                            bands /= 2;
                        }
                        else if (spectral && cfg.memory.allowRgbFallback) {
                            spectral = false;
                        }
                        else if (cfg.memory.allowResolutionFallback && (rw > 32 && rh > 32)) {
                            rw /= 2; rh /= 2;
                        }
                        else {
                            return false;
                        }
                        if (!SceneData::CheckMemoryBudget(estBytes(rw, rh, spectral, bands), memoryLimitBytes, err))
                            return false;
                    }
                }
                PathTraceOpt c = cfg;
                c.spectral.bands = bands;
                c.spectral.enabled = spectral;

                if (c.spectral.enabled) {
                    RenderSpectralImpl(scene, rw, rh, c, faceCfg, faceData, out, stats, progress);
                    return true;
                }
                EnvData env;
                BuildEnvData(scene, c, env);
                RenderRgbImpl(scene, rw, rh, c, faceCfg, faceData, gpuEnabled, env, out, stats, err, progress);
                return true;
            }

            static void SavePPM(const Image& img, const char* path) {
                FILE* f = std::fopen(path, "wb");
                if (!f) return;
                std::fprintf(f, "P6\n%d %d\n255\n", img.width, img.height);
                std::vector<unsigned char> row((size_t)img.width * 3);
                for (int y = 0; y < img.height; ++y) {
                    for (int x = 0; x < img.width; ++x) {
                        int i = y * img.width + x;
                        auto conv = [](double v) {
                            int c = (int)(Clamp(v, 0.0, 1.0) * 255.0 + 0.5);
                            return (unsigned char)std::max(0, std::min(255, c));
                            };
                        row[x * 3 + 0] = conv(img.r[i]);
                        row[x * 3 + 1] = conv(img.g[i]);
                        row[x * 3 + 2] = conv(img.b[i]);
                    }
                    std::fwrite(row.data(), 1, row.size(), f);
                }
                std::fclose(f);
            }
            static void PrintStats(const PathTraceStats& s) {
                std::printf("[Pro][Stats] threads=%d setup_ms=%.4f render_ms=%.4f paths=%lld bounces=%lld shadow_rays=%lld spp_acc=%lld\n",
                    s.threads, s.setupMs, s.renderMs,
                    (long long)s.paths, (long long)s.bounces,
                    (long long)s.shadowRays, (long long)s.sppAcc);
                if (!s.gpuInfo.empty()) {
                    std::printf("[Pro][Stats] gpu=%s gpu_rays=%lld gpu_fallbacks=%lld\n",
                        s.gpuInfo.c_str(), (long long)s.gpuRays, (long long)s.gpuFallbacks);
                }
            }
        }
    }
}
#pragma warning(pop)
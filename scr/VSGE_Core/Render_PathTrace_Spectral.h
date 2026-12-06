#pragma once
#include "BasicHeaders.h"
#include "Render_PathTrace_Type.h"
#include "Render_PathTrace_Sampler.h"
#include "Render_PathTrace_Bvh.h"
#include "Render_PathTrace_Shade.h"
#include "Render_PathTrace_Trace.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::PathTrace -- spectral path tracing (migrated from Render_Pro; the old library is frozen and this is the new source of truth).
// Covers: CIE fitting, RGB <-> spectrum, spectral-band SSS and full spectral path tracing (aligned with the RGB path conventions).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            namespace SD = Mathematics_and_Physics::SceneData;
            using ProConfig = Mathematics_and_Physics::Config::RenderPathTraceOpt;

            // ================== Path tracing core ==================
            // CIE 1931 2-degree tristimulus values (Wyman multi-lobe Gaussian fit: compact and accurate enough)
            static double GaussW(double x, double A, double mu, double s1, double s2) {
                const double s = (x < mu) ? s1 : s2;
                return A * std::exp(-0.5 * ((x - mu) / s) * ((x - mu) / s));
            }
            static void CieXyz(double lambdaNm, double& x, double& y, double& z) {
                x = GaussW(lambdaNm, 1.056, 599.8, 37.9, 31.0) + GaussW(lambdaNm, 0.362, 442.0, 16.0, 26.7)
                    + GaussW(lambdaNm, -0.065, 501.1, 20.4, 26.2);
                y = GaussW(lambdaNm, 0.821, 568.8, 46.9, 40.5) + GaussW(lambdaNm, 0.286, 530.9, 16.3, 31.1);
                z = GaussW(lambdaNm, 1.217, 437.0, 11.8, 36.0) + GaussW(lambdaNm, 0.681, 459.0, 26.0, 13.8);
            }
            // RGB -> spectrum (three Gaussian lobes centered at 650/550/450 nm with 50 nm width)
            static void RgbToSpectrum(double r, double g, double b, int bands, double* out) {
                for (int i = 0; i < bands; ++i) {
                    const double lam = 400.0 + (700.0 - 400.0) * ((double)i + 0.5) / (double)bands;
                    out[i] = r * GaussW(lam, 1.0, 650.0, 50.0, 50.0)
                        + g * GaussW(lam, 1.0, 550.0, 50.0, 50.0)
                        + b * GaussW(lam, 1.0, 450.0, 50.0, 50.0);
                }
            }
            // Spectrum -> sRGB: divide by the sum of y of the white spectrum (spec = 1), which is used as the fixed reference white so reflectance 1 maps to (1,1,1)
            static void SpectrumToRgb(const double* spec, int bands, double whitePoint,
                double& r, double& g, double& b) {
                double X = 0, Y = 0, Z = 0;
                double wsum = 0;
                for (int i = 0; i < bands; ++i) {
                    const double lam = 400.0 + (700.0 - 400.0) * ((double)i + 0.5) / (double)bands;
                    double x, y, z;
                    CieXyz(lam, x, y, z);
                    X += spec[i] * x;
                    Y += spec[i] * y;
                    Z += spec[i] * z;
                    wsum += y;
                }
                // Fixed reference white plus optional exposure factor: normalization depends only on the band distribution and never drifts with the samples
                const double k = (whitePoint > 1e-9) ? whitePoint : 1.0;
                if (wsum > 0) { const double inv = k / wsum; X *= inv; Y *= inv; Z *= inv; }
                // XYZ -> sRGB (D65 matrix plus gamma)
                r = std::max(0.0, std::min(1.0, 3.2406 * X - 1.5372 * Y - 0.4986 * Z));
                g = std::max(0.0, std::min(1.0, -0.9689 * X + 1.8758 * Y + 0.0415 * Z));
                b = std::max(0.0, std::min(1.0, 0.0557 * X - 0.2040 * Y + 1.0570 * Z));
                r = r <= 0.0031308 ? 12.92 * r : 1.055 * std::pow(r, 1.0 / 2.4) - 0.055;
                g = g <= 0.0031308 ? 12.92 * g : 1.055 * std::pow(g, 1.0 / 2.4) - 0.055;
                b = b <= 0.0031308 ? 12.92 * b : 1.055 * std::pow(b, 1.0 / 2.4) - 0.055;
            }

            // ================== Spectral path tracing (complete: indirect / MIS / SSS / IBL) ==================
            // Spectral band arithmetic helpers
            static void SpectrumZero(double* dst, int B) { for (int i = 0; i < B; ++i) dst[i] = 0.0; }
            static void SpectrumAdd(double* dst, const double* src, int B) { for (int i = 0; i < B; ++i) dst[i] += src[i]; }
            static void SpectrumAddScaled(double* dst, const double* src, double k, int B) { for (int i = 0; i < B; ++i) dst[i] += src[i] * k; }
            static double SpectrumMean(const double* spec, int B) { double s = 0; for (int i = 0; i < B; ++i) s += spec[i]; return s / B; }
            // Spectral-band SSS transmission: Beer-Lambert attenuation is evaluated per lambda (red penetrates deeply and blue scatters strongly, which yields the natural color shift)
            static void SssTransmittanceSpec(Real thickness, const Vec3R& sigmaA, const Vec3R& sigmaSPrime,
                int bands, double* outTrans) {
                std::vector<double> sa((size_t)bands), ss((size_t)bands);
                RgbToSpectrum((double)sigmaA.x, (double)sigmaA.y, (double)sigmaA.z, bands, sa.data());
                RgbToSpectrum((double)sigmaSPrime.x, (double)sigmaSPrime.y, (double)sigmaSPrime.z, bands, ss.data());
                for (int i = 0; i < bands; ++i) {
                    const double sigmaT = std::max(sa[i] + ss[i], 1e-6);
                    outTrans[i] = std::exp(-sigmaT * (double)thickness);
                }
            }

            // Full spectral path tracing: each stage mirrors RadianceR (transparent transmission plus miss) and RadianceFromHitR (shading)
            static void RadianceSpectral(const Ray& ray,
                const SceneData::Scene& scene,
                const std::vector<Tri>& tris, const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                const std::vector<BVHNode>& primNodes, const std::vector<int>& primOrder,
                const std::vector<EmissiveTri>& emissives, const std::vector<double>& emissiveCdf, Real totalEmissiveArea,
                const EnvData& env, const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ProConfig& cfg, int depth,
                Real pixelSolidAngle, Sampler& s, int B, double* outSpec,
                long long& bounceCnt, long long& shadowCnt) {
                SpectrumZero(outSpec, B);
                if (depth > cfg.sampler.maxDepth) return;
                ++bounceCnt;
                // Same convention as the RGB path: record whether environment NEE actually ran this time
                bool envNeeDone = false;

                // Hit (transparent transmission)
                Hit hit;
                bool hitAny = false;
                {
                    Ray rr = ray;
                    for (;;) {
                        Hit h;
                        bool hAny = IntersectBVHR(rr, tris, nodes, order, h);
                        if (IntersectPrimBVHR(rr, scene, rr.time, primNodes, primOrder, h)) hAny = true;
                        if (!hAny) break;
                        if (h.type != 0) { hit = h; hitAny = true; break; }
                        const Tri& tri = tris[h.idx];
                        Real w0, w1, w2;
                        TriBarycentricR(tri, h.p, w0, w1, w2);
                        Real alpha = TriOpacityHairR(scene, tri, w0, w1, w2, h.t, pixelSolidAngle,
                            faceCfg, faceData, cfg, h.p, h.n);
                        if (alpha < (Real)0.5) { rr.tMin = h.t + (Real)1e-4; continue; }
                        hit = h; hitAny = true; break;
                    }
                }
                if (!hitAny) {
                    // Environment miss (aligned with RGB: envMis or depth == 0 returns the environment color)
                    if (env.ready && (cfg.envMis || depth == 0)) {
                        Vec3R c = EvalEnvR(scene, env, ray.d);
                        RgbToSpectrum((double)c.x, (double)c.y, (double)c.z, B, outSpec);
                    }
                    return;
                }

                Vec3R P = hit.p;
                Vec3R N = hit.n;
                Vec3R V = Normalize(NegR(ray.d));

                Vec3R albedo(1, 1, 1), emissive(0, 0, 0);
                Real rough = (Real)0.5, metal = 0, ao = 1;
                Real w0 = 1, w1 = 0, w2 = 0;
                Real sssW = 0;
                Vec3R sssColor(1, 1, 1);
                Real thickness = (Real)0.05;
                Vec3R sigmaA((Real)0.02, (Real)0.07, (Real)0.20);
                Vec3R sigmaSPrime((Real)0.60, (Real)0.40, (Real)0.25);

                if (hit.type == 0) {
                    const Tri& tri = tris[hit.idx];
                    albedo = tri.albedo;
                    emissive = tri.emissive;
                    rough = tri.roughness;
                    metal = tri.metallic;
                    ao = tri.ao;
                    sssW = tri.subsurface;
                    sssColor = tri.subsurfaceColor;
                    thickness = tri.scatterDistance;
                    sigmaA = tri.sigmaA;
                    sigmaSPrime = tri.sigmaSPrime;

                    TriBarycentricR(tri, P, w0, w1, w2);

                    if (tri.texId >= 0 && tri.texId < (int)scene.textures.size()) {
                        Real u, v; int tex = tri.texId;
                        TriResolveUVR(tri, tri.texId, w0, w1, w2, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            Real lod = TextureLodR(scene, tri, tri.texId, hit.t, pixelSolidAngle);
                            albedo = ToR(SceneData::SampleTextureTrilinear(scene.textures[tex], (double)u, (double)v, (double)lod));
                        }
                    }
                    if (tri.roughnessTex >= 0 && tri.roughnessTex < (int)scene.textures.size()) {
                        Real u, v; int tex = tri.roughnessTex;
                        TriResolveUVR(tri, tri.roughnessTex, w0, w1, w2, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            Real lod = TextureLodR(scene, tri, tri.roughnessTex, hit.t, pixelSolidAngle);
                            rough = (Real)SceneData::SampleTextureTrilinearScalar(scene.textures[tex], (double)u, (double)v, (double)lod);
                        }
                    }
                    if (tri.metallicTex >= 0 && tri.metallicTex < (int)scene.textures.size()) {
                        Real u, v; int tex = tri.metallicTex;
                        TriResolveUVR(tri, tri.metallicTex, w0, w1, w2, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            Real lod = TextureLodR(scene, tri, tri.metallicTex, hit.t, pixelSolidAngle);
                            metal = (Real)SceneData::SampleTextureTrilinearScalar(scene.textures[tex], (double)u, (double)v, (double)lod);
                        }
                    }
                    if (tri.aoTex >= 0 && tri.aoTex < (int)scene.textures.size()) {
                        Real u, v; int tex = tri.aoTex;
                        TriResolveUVR(tri, tri.aoTex, w0, w1, w2, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            Real lod = TextureLodR(scene, tri, tri.aoTex, hit.t, pixelSolidAngle);
                            ao = (Real)SceneData::SampleTextureTrilinearScalar(scene.textures[tex], (double)u, (double)v, (double)lod);
                        }
                    }
                    if (tri.emissiveTex >= 0 && tri.emissiveTex < (int)scene.textures.size()) {
                        Real u, v; int tex = tri.emissiveTex;
                        TriResolveUVR(tri, tri.emissiveTex, w0, w1, w2, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            Real lod = TextureLodR(scene, tri, tri.emissiveTex, hit.t, pixelSolidAngle);
                            emissive = CmulR(emissive, ToR(SceneData::SampleTextureTrilinear(scene.textures[tex], (double)u, (double)v, (double)lod)));
                        }
                    }
                    if (tri.thicknessTex >= 0 && tri.thicknessTex < (int)scene.textures.size()) {
                        Real u, v; int tex = tri.thicknessTex;
                        TriResolveUVR(tri, tri.thicknessTex, w0, w1, w2, u, v, tex);
                        if (tex >= 0 && tex < (int)scene.textures.size()) {
                            Real lod = TextureLodR(scene, tri, tri.thicknessTex, hit.t, pixelSolidAngle);
                            thickness = (Real)SceneData::SampleTextureTrilinearScalar(scene.textures[tex], (double)u, (double)v, (double)lod);
                        }
                    }

                    ResolveShadingNormalR(tri, scene, hit.n, w0, w1, w2, hit.t, pixelSolidAngle, N);
                }
                else if (hit.type == 1) {
                    albedo = ToR(scene.points[hit.idx].color);
                }
                else {
                    albedo = ToR(scene.lines[hit.idx].color);
                }

                rough = ClampR(rough, (Real)0, (Real)1);
                metal = ClampR(metal, (Real)0, (Real)1);
                ao = ClampR(ao, (Real)0, (Real)1);

                std::vector<double> specA(B), specE(B), specLi(B), specTmp(B);
                RgbToSpectrum((double)albedo.x, (double)albedo.y, (double)albedo.z, B, specA.data());
                RgbToSpectrum((double)emissive.x, (double)emissive.y, (double)emissive.z, B, specE.data());
                SpectrumAdd(outSpec, specE.data(), B);

                // Analytic IBL (only when MIS is off and it is explicitly enabled, aligned with RGB)
                if (env.ready && cfg.analyticIbl && !cfg.envMis) {
                    Real NoV = std::max(Dot(N, V), (Real)1e-4);
                    Vec3R F0 = Add(Mul(Vec3R(0.04, 0.04, 0.04), (Real)1 - metal), Mul(albedo, metal));
                    Vec3R kd = Mul(Sub(Vec3R(1, 1, 1), SchlickFresnelR(F0, NoV)), (Real)1 - metal);
                    Vec3R irr = Mul(ToR(SceneData::SampleEnvironmentDir(env.irradiance, FromR(N))), env.intensity);
                    Vec3R diffIbl = CmulR(CmulR(albedo, kd), irr);
                    RgbToSpectrum((double)diffIbl.x, (double)diffIbl.y, (double)diffIbl.z, B, specTmp.data());
                    SpectrumAddScaled(outSpec, specTmp.data(), (double)ao, B);
                    Vec3R R = Normalize(Sub(Mul(N, (Real)2 * Dot(N, V)), V));
                    Vec3R pref = Mul(SampleEnvPrefilteredR(env.prefiltered, R, rough), env.intensity);
                    Vec3R ab = ToR(SceneData::SampleTextureTrilinear(env.brdfLut, Clamp((double)NoV, 0.0, 1.0), Clamp((double)rough, 0.0, 1.0), 0.0));
                    Vec3R specEnv = CmulR(pref, Add(Mul(F0, ab.x), Vec3R(ab.y, ab.y, ab.y)));
                    RgbToSpectrum((double)specEnv.x, (double)specEnv.y, (double)specEnv.z, B, specTmp.data());
                    SpectrumAdd(outSpec, specTmp.data(), B);
                }

                // Direct light (analytic) plus SSS back-light transmission
                for (const auto& L : scene.lights) {
                    Vec3R wi; Real dist, pdf;
                    Vec3R Li = SampleLightR(L, P, wi, dist, pdf);
                    if (LuminanceR(Li) < (Real)1e-12) continue;
                    Real NoL = Dot(N, wi);
                    if (NoL <= 0) {
                        if (cfg.sssEnabled && sssW > 0) {
                            // Spectral-band Beer-Lambert transmission plus dipole terms: red penetrates deeply and blue scatters strongly, giving the natural SSS color shift
                            std::vector<double> trSpec((size_t)B), sssCol((size_t)B), specMulti((size_t)B);
                            SssTransmittanceSpec(thickness, sigmaA, sigmaSPrime, B, trSpec.data());
                            RgbToSpectrum((double)sssColor.x, (double)sssColor.y, (double)sssColor.z, B, sssCol.data());
                            // The dipole term uses the true in/out distances (the thickness is only used for Beer-Lambert)
                            const Real sssDist = (dist > (Real)1e20) ? (Real)1e3 : dist;
                            Vec3R multi = DipoleDiffusionR(sigmaSPrime, sigmaA, sssDist);
                            RgbToSpectrum((double)multi.x, (double)multi.y, (double)multi.z, B, specMulti.data());
                            RgbToSpectrum((double)Li.x, (double)Li.y, (double)Li.z, B, specLi.data());
                            const double kSss = (double)(std::fabs(NoL) * sssW);
                            for (int i = 0; i < B; ++i)
                                outSpec[i] += sssCol[i] * specLi[i] * (trSpec[i] + specMulti[i]) * kSss;
                        }
                        continue;
                    }
                    Ray sray = MakeRayR(Add(P, Mul(N, (Real)1e-4)), wi, (Real)1e-4,
                        (dist > (Real)1e20) ? (Real)1e30 : (dist - (Real)1e-4));
                    sray.time = ray.time;
                    ++shadowCnt;
                    if (OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) continue;
                    RgbToSpectrum((double)Li.x, (double)Li.y, (double)Li.z, B, specLi.data());
                    for (int i = 0; i < B; ++i) {
                        // Scalar albedo inside the band (reflectance at that wavelength) -> the GGX F0 becomes spectral too, so metal highlights shift in hue
                        const Real ai = ClampR(specA[i], (Real)0, (Real)0.99);
                        Vec3R f = EvalBrdfR(V, N, wi, Vec3R(ai, ai, ai), rough, metal);
                        outSpec[i] += (double)f.x * specLi[i] * (double)NoL;
                    }
                }

                // Emissive-triangle NEE
                if (hit.type == 0 && !emissives.empty() && totalEmissiveArea > 0 && depth < cfg.sampler.maxDepth) {
                    Real r = Sample1DR(s) * totalEmissiveArea;
                    int eid = PickCdfD(emissiveCdf, (double)r);
                    if (eid >= 0 && eid < (int)emissives.size()) {
                        int triId = emissives[eid].triId;
                        if (triId != hit.idx) {
                            const Tri& lt = tris[triId];
                            Vec3R Q = SamplePointOnTriangleR(lt, s);
                            Vec3R dq = Sub(Q, P);
                            Real dist2 = LenSq(dq);
                            Real dist = std::sqrt(dist2);
                            if (dist > (Real)1e-9) {
                                Vec3R wi = Mul(dq, (Real)1 / dist);
                                Real cosL = Dot(lt.n, NegR(wi));
                                Real NoL = Dot(N, wi);
                                if (cosL > 0 && (NoL > 0 || (NoL <= 0 && cfg.sssEnabled && sssW > 0))) {
                                    // Resolve emission first (including the emissive texture) so forward NEE and back-light SSS share it
                                    Vec3R ltEm = lt.emissive;
                                    if (lt.emissiveTex >= 0 && lt.emissiveTex < (int)scene.textures.size()) {
                                        Real qw0, qw1, qw2;
                                        TriBarycentricR(lt, Q, qw0, qw1, qw2);
                                        Real qu, qv; int qtex = lt.emissiveTex;
                                        TriResolveUVR(lt, lt.emissiveTex, qw0, qw1, qw2, qu, qv, qtex);
                                        if (qtex >= 0 && qtex < (int)scene.textures.size()) {
                                            Real qlod = TextureLodR(scene, lt, lt.emissiveTex, dist, pixelSolidAngle);
                                            ltEm = CmulR(ltEm, ToR(SceneData::SampleTextureTrilinear(scene.textures[qtex], (double)qu, (double)qv, (double)qlod)));
                                        }
                                    }
                                    Ray sray = MakeRayR(Add(P, Mul(N, (Real)1e-4)), wi, (Real)1e-4, dist - (Real)1e-4);
                                    sray.time = ray.time;
                                    ++shadowCnt;
                                    if (!OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) {
                                        RgbToSpectrum((double)ltEm.x, (double)ltEm.y, (double)ltEm.z, B, specLi.data());
                                        if (NoL > 0) {
                                            const double geom = (double)(cosL * NoL * totalEmissiveArea / dist2);
                                            for (int i = 0; i < B; ++i) {
                                                const Real ai = ClampR(specA[i], (Real)0, (Real)0.99);
                                                Vec3R f = EvalBrdfR(V, N, wi, Vec3R(ai, ai, ai), rough, metal);
                                                outSpec[i] += (double)f.x * specLi[i] * geom;
                                            }
                                        }
                                        else {
                                            // Back-light SSS: emissive triangles also take part in transmission (aligned with the analytic-light SSS model)
                                            std::vector<double> trSpec((size_t)B), sssCol((size_t)B), specMulti((size_t)B);
                                            SssTransmittanceSpec(thickness, sigmaA, sigmaSPrime, B, trSpec.data());
                                            RgbToSpectrum((double)sssColor.x, (double)sssColor.y, (double)sssColor.z, B, sssCol.data());
                                            Vec3R multi = DipoleDiffusionR(sigmaSPrime, sigmaA, dist);
                                            RgbToSpectrum((double)multi.x, (double)multi.y, (double)multi.z, B, specMulti.data());
                                            const double geom = (double)(cosL * std::fabs(NoL) * totalEmissiveArea / dist2 * sssW);
                                            for (int i = 0; i < B; ++i)
                                                outSpec[i] += sssCol[i] * specLi[i] * (trSpec[i] + specMulti[i]) * geom;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }

                // Environment NEE (MIS technique A)
                if (env.ready && cfg.envMis) {
                    Vec3R wiEnv; Real pEnv;
                    Vec3R Li;
                    if (SampleEnvNeeR(scene, env, s, wiEnv, pEnv, Li)) {
                        Real NoL = Dot(N, wiEnv);
                        if (NoL > 0) {
                            Ray sray = MakeRayR(Add(P, Mul(N, (Real)1e-4)), wiEnv, (Real)1e-4, (Real)1e30);
                            sray.time = ray.time;
                            ++shadowCnt;
                            if (!OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) {
                                Real pBsdf = NoL * INV_PI_R;
                                Real wM = PowerHeuristicR(pEnv, pBsdf);
                                RgbToSpectrum((double)Li.x, (double)Li.y, (double)Li.z, B, specLi.data());
                                const double k = (double)(NoL / pEnv * wM);
                                for (int i = 0; i < B; ++i) {
                                    const Real ai = ClampR(specA[i], (Real)0, (Real)0.99);
                                    Vec3R f = EvalBrdfR(V, N, wiEnv, Vec3R(ai, ai, ai), rough, metal);
                                    outSpec[i] += (double)f.x * specLi[i] * k;
                                }
                                envNeeDone = true;   // NEE produced a contribution, so only now may the BSDF side scale down
                            }
                        }
                        else if (cfg.sssEnabled && sssW > 0) {
                            // Environment arrives from behind: it is counted as spectral-band subsurface transmission (the environment has no finite distance, so the dipole uses the thickness approximation)
                            Ray sray = MakeRayR(Add(P, Mul(N, (Real)-1e-4)), wiEnv, (Real)1e-4, (Real)1e30);
                            sray.time = ray.time;
                            ++shadowCnt;
                            if (!OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) {
                                std::vector<double> trSpec((size_t)B), sssCol((size_t)B), specMulti((size_t)B);
                                SssTransmittanceSpec(thickness, sigmaA, sigmaSPrime, B, trSpec.data());
                                RgbToSpectrum((double)sssColor.x, (double)sssColor.y, (double)sssColor.z, B, sssCol.data());
                                Vec3R multi = DipoleDiffusionR(sigmaSPrime, sigmaA, thickness);
                                RgbToSpectrum((double)multi.x, (double)multi.y, (double)multi.z, B, specMulti.data());
                                RgbToSpectrum((double)Li.x, (double)Li.y, (double)Li.z, B, specLi.data());
                                const double kSss = (double)(std::fabs(NoL) * sssW);
                                for (int i = 0; i < B; ++i)
                                    outSpec[i] += sssCol[i] * specLi[i] * (trSpec[i] + specMulti[i]) * kSss;
                            }
                        }
                    }
                }

                // Indirect light (cosine hemisphere plus Russian roulette plus MIS)
                // No roulette at the minimum depth (consistent with the RGB path)
                Real q = (depth < 2) ? (Real)1 : (Real)0.8;
                if (depth + 1 <= cfg.sampler.maxDepth && Sample1DR(s) < q) {
                    Vec3R dir = CosineSampleHemisphereR(N, s);
                    Real NoL = Dot(N, dir);
                    if (NoL > (Real)1e-12) {
                        Ray r2 = MakeRayR(Add(P, Mul(N, (Real)1e-4)), dir, (Real)1e-4, (Real)1e30);
                        r2.time = ray.time;
                        std::vector<double> recSpec(B);
                        RadianceSpectral(r2, scene, tris, nodes, order, primNodes, primOrder,
                            emissives, emissiveCdf, totalEmissiveArea, env, faceCfg, faceData, cfg, depth + 1,
                            pixelSolidAngle, s, B, recSpec.data(), bounceCnt, shadowCnt);
                        Real wM = (Real)1;
                        // Same convention as the RGB path: when NEE produced no contribution the BSDF carries the full environment weight and is not scaled down
                        if (cfg.envMis && env.ready && envNeeDone) {
                            Real pBsdf = NoL * INV_PI_R;
                            Real pEnv = EnvPdfR(scene, env, dir);
                            wM = PowerHeuristicR(pBsdf, pEnv);
                        }
                        const double k = (double)(PI_R * ao * wM / q);
                        for (int i = 0; i < B; ++i) {
                            const Real ai = ClampR(specA[i], (Real)0, (Real)0.99);
                            Vec3R f = EvalBrdfR(V, N, dir, Vec3R(ai, ai, ai), rough, metal);
                            outSpec[i] += (double)f.x * recSpec[i] * k;
                        }
                    }
                }
            }
        }
    }
}
#pragma warning(pop)
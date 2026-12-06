#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_PathTrace_Type.h"
#include "Render_PathTrace_Sampler.h"
#include "Render_PathTrace_Bvh.h"
#include "Render_PathTrace_Shade.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::PathTrace -- path tracing core / camera (migrated from Render_Pro; the old library is frozen and this is the new source of truth).
// Covers: RadianceR, RadianceFromHitR, the camera basis and primary rays (jitter plus thin-lens DOF plus motion blur).
// Debug views and render entry points live in Render_PathTrace_Render.h.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {
            namespace SD = Mathematics_and_Physics::SceneData;
            using ProConfig = Mathematics_and_Physics::Config::RenderPathTraceOpt;

            // ================== Path tracing core ==================
            // Forward declarations: RadianceR and RadianceFromHitR are mutually recursive
            static Vec3R RadianceFromHitR(const Hit& hit, const Ray& ray,
                const SceneData::Scene& scene,
                const std::vector<Tri>& tris, const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                const std::vector<BVHNode>& primNodes, const std::vector<int>& primOrder,
                const std::vector<EmissiveTri>& emissives, const std::vector<double>& emissiveCdf, Real totalEmissiveArea,
                const EnvData& env, const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ProConfig& cfg, int depth,
                Real pixelSolidAngle, Sampler& s,
                long long& bounceCnt, long long& shadowCnt);
            static Vec3R RadianceR(const Ray& ray,
                const SceneData::Scene& scene,
                const std::vector<Tri>& tris, const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                const std::vector<BVHNode>& primNodes, const std::vector<int>& primOrder,
                const std::vector<EmissiveTri>& emissives, const std::vector<double>& emissiveCdf, Real totalEmissiveArea,
                const EnvData& env, const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ProConfig& cfg, int depth,
                Real pixelSolidAngle, Sampler& s,
                long long& bounceCnt, long long& shadowCnt) {
                const Vec3R zero(0, 0, 0);
                if (depth > cfg.sampler.maxDepth) return zero;

                // Hit (transparent transmission, same convention as RadianceSpectral)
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
                    if (env.ready) {
                        if (cfg.envMis) return EvalEnvR(scene, env, ray.d);
                        if (depth == 0) return EvalEnvR(scene, env, ray.d);
                    }
                    return zero;
                }

                return RadianceFromHitR(hit, ray, scene, tris, nodes, order, primNodes, primOrder,
                    emissives, emissiveCdf, totalEmissiveArea, env, faceCfg, faceData, cfg, depth,
                    pixelSolidAngle, s, bounceCnt, shadowCnt);
            }

            // Shades starting from an already known hit point (used once the GPU primary-ray check passes, skipping the first intersection and transparent transmission)
            static Vec3R RadianceFromHitR(const Hit& hit, const Ray& ray,
                const SceneData::Scene& scene,
                const std::vector<Tri>& tris, const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                const std::vector<BVHNode>& primNodes, const std::vector<int>& primOrder,
                const std::vector<EmissiveTri>& emissives, const std::vector<double>& emissiveCdf, Real totalEmissiveArea,
                const EnvData& env, const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ProConfig& cfg, int depth,
                Real pixelSolidAngle, Sampler& s,
                long long& bounceCnt, long long& shadowCnt) {
                bounceCnt++;
                Vec3R P = hit.p;
                Vec3R N = hit.n;
                Vec3R V = Normalize(NegR(ray.d));

                Vec3R albedo(1, 1, 1), emissive(0, 0, 0);
                Real rough = (Real)0.5, metal = 0, ao = 1;
                Real w0 = 1, w1 = 0, w2 = 0;
                Real sssW = 0;
                Vec3R sssColor(1, 1, 1);
                Real thickness = (Real)0.05;
                    // Records whether environment NEE actually ran at this shading point (this decides whether the BSDF-side MIS weight is scaled down)
                bool envNeeDone = false;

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

                Vec3R out = emissive;

                // ---- Three face switches: eyeball highlight (Pro, per hit point; world -> eye local -> FaceShadePro) ----
                if (hit.type == 0 && faceCfg && faceData) {
                    const SceneData::EyeballHighlightCfg& eb = faceCfg->eyeballHighlight;
                    if (eb.mode == SceneData::FaceFeatureMode::Procedural) {
                        const int matId = tris[hit.idx].materialId;
                        const auto& w2l = faceData->eyeWorldToLocal;
                        for (size_t e = 0; e < eb.eyes.size() && e < w2l.size(); ++e) {
                            if (eb.eyes[e].materialId != matId) continue;
                            const SceneData::Vec3 localP = SceneData::TransformPointM(w2l[e], FromR(P));
                            double hl = 0.0, mask = 0.0;
                            FaceShadePro(*faceCfg, eb.eyes[e], localP, faceData->runtime, hl, mask);
                            out = Add(out, Mul(ToR(eb.primary.color), (Real)hl));
                        }
                    }
                }

                // Analytic IBL (only when MIS is off and it is explicitly enabled)
                if (env.ready && cfg.analyticIbl && !cfg.envMis) {
                    Real NoV = std::max(Dot(N, V), (Real)1e-4);
                    Vec3R F0 = Add(Mul(Vec3R(0.04, 0.04, 0.04), (Real)1 - metal), Mul(albedo, metal));
                    Vec3R kd = Mul(Sub(Vec3R(1, 1, 1), SchlickFresnelR(F0, NoV)), (Real)1 - metal);
                    Vec3R irr = Mul(ToR(SceneData::SampleEnvironmentDir(env.irradiance, FromR(N))), env.intensity);
                    out = Add(out, Mul(CmulR(CmulR(albedo, kd), irr), ao));
                    Vec3R R = Normalize(Sub(Mul(N, (Real)2 * Dot(N, V)), V));
                    Vec3R pref = Mul(SampleEnvPrefilteredR(env.prefiltered, R, rough), env.intensity);
                    Vec3R ab = ToR(SceneData::SampleTextureTrilinear(env.brdfLut, Clamp((double)NoV, 0.0, 1.0), Clamp((double)rough, 0.0, 1.0), 0.0));
                    Vec3R specEnv = CmulR(pref, Add(Mul(F0, ab.x), Vec3R(ab.y, ab.y, ab.y)));
                    out = Add(out, specEnv);
                }

                // Direct light (analytic)
                for (const auto& L : scene.lights) {
                    Vec3R wi; Real dist, pdf;
                    Vec3R Li = SampleLightR(L, P, wi, dist, pdf);
                    if (LuminanceR(Li) < (Real)1e-12) continue;
                    Real NoL = Dot(N, wi);
                    if (NoL <= 0) {
                        // SSS: back-light transmission
                        if (cfg.sssEnabled && sssW > 0) {
                            Real tr = SssTransmittance(thickness, sssW * (Real)2.0 * sssW);
                            const Real sssDist = (dist > (Real)1e20) ? (Real)1e3 : dist;
                            Vec3R multi = DipoleDiffusionR(tris[hit.idx].sigmaSPrime, tris[hit.idx].sigmaA, sssDist);
                            Vec3R trans = Add(Vec3R(tr, tr, tr), multi);
                            out = Add(out, Mul(CmulR(CmulR(sssColor, Li), trans), std::fabs(NoL) * sssW));
                        }
                        continue;
                    }
                    Ray sray = MakeRayR(Add(P, Mul(N, (Real)1e-4)), wi, (Real)1e-4,
                        (dist > (Real)1e20) ? (Real)1e30 : (dist - (Real)1e-4));
                    sray.time = ray.time;
                    shadowCnt++;
                    if (!OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) {
                        Vec3R f = EvalBrdfR(V, N, wi, albedo, rough, metal);
                        out = Add(out, Mul(CmulR(f, Li), NoL));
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
                                    // Resolve emission first (including textures) so forward NEE and back-light SSS share it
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
                                    shadowCnt++;
                                    if (!OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) {
                                        if (NoL > 0) {
                                            Vec3R f = EvalBrdfR(V, N, wi, albedo, rough, metal);
                                            out = Add(out, Mul(CmulR(f, ltEm), cosL * NoL * totalEmissiveArea / dist2));
                                        }
                                        else {
                                            // Back-light SSS: emissive triangles also take part in subsurface transmission (same model as analytic lights)
                                            Real tr = SssTransmittance(thickness, sssW * (Real)2.0 * sssW);
                                            const Real sssDistE = (dist > (Real)1e20) ? (Real)1e3 : dist;
                                            Vec3R multi = DipoleDiffusionR(tris[hit.idx].sigmaSPrime, tris[hit.idx].sigmaA, sssDistE);
                                            Vec3R trans = Add(Vec3R(tr, tr, tr), multi);
                                            out = Add(out, Mul(CmulR(CmulR(sssColor, ltEm), trans),
                                                cosL * std::fabs(NoL) * totalEmissiveArea / dist2 * sssW));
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
                            shadowCnt++;
                            if (!OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) {
                                Real pBsdf = NoL * INV_PI_R;
                                Real wM = PowerHeuristicR(pEnv, pBsdf);
                                Vec3R f = EvalBrdfR(V, N, wiEnv, albedo, rough, metal);
                                out = Add(out, Mul(CmulR(f, Li), NoL / pEnv * wM));
                                envNeeDone = true;   // NEE produced a contribution, so only now may the BSDF side scale down
                            }
                        }
                        else if (cfg.sssEnabled && sssW > 0) {
                            // Environment arrives from behind: counted as subsurface transmission (the environment has no finite distance, so the dipole uses the thickness approximation)
                            Ray sray = MakeRayR(Add(P, Mul(N, (Real)-1e-4)), wiEnv, (Real)1e-4, (Real)1e30);
                            sray.time = ray.time;
                            shadowCnt++;
                            if (!OccludedR(scene, sray, tris, nodes, order, primNodes, primOrder, pixelSolidAngle, faceCfg, faceData, cfg)) {
                                Real tr = SssTransmittance(thickness, sssW * (Real)2.0 * sssW);
                                Vec3R multi = DipoleDiffusionR(tris[hit.idx].sigmaSPrime, tris[hit.idx].sigmaA, thickness);
                                Vec3R trans = Add(Vec3R(tr, tr, tr), multi);
                                out = Add(out, Mul(CmulR(CmulR(sssColor, Li), trans), std::fabs(NoL) * sssW));
                            }
                        }
                    }
                }

                // Indirect light (cosine hemisphere plus Russian roulette)
                // No roulette at the minimum depth: at low spp the first two bounces are always continued, so roulette cannot inflate the variance
                Real q = (depth < 2) ? (Real)1 : (Real)0.8;
                if (depth + 1 <= cfg.sampler.maxDepth && Sample1DR(s) < q) {
                    Vec3R dir = CosineSampleHemisphereR(N, s);
                    Real NoL = Dot(N, dir);
                    if (NoL > (Real)1e-12) {
                        Ray r2 = MakeRayR(Add(P, Mul(N, (Real)1e-4)), dir, (Real)1e-4, (Real)1e30);
                        r2.time = ray.time;
                        Vec3R rec = RadianceR(r2, scene, tris, nodes, order, primNodes, primOrder,
                            emissives, emissiveCdf, totalEmissiveArea, env, faceCfg, faceData, cfg, depth + 1,
                            pixelSolidAngle, s, bounceCnt, shadowCnt);
                        Vec3R f = EvalBrdfR(V, N, dir, albedo, rough, metal);
                        Vec3R contrib = Mul(CmulR(f, rec), PI_R);   // pdf = NoL/PI
                        // The BSDF-side weight is only scaled down when environment NEE actually ran here (envNeeDone);
                        // otherwise the NEE contribution is 0 (for example NoL <= 0 or occlusion) and the BSDF must carry the full environment weight
                        if (cfg.envMis && env.ready && envNeeDone) {
                            Real pBsdf = NoL * INV_PI_R;
                            Real pEnv = EnvPdfR(scene, env, dir);
                            Real wM = PowerHeuristicR(pBsdf, pEnv);
                            contrib = Mul(contrib, wM);
                        }
                        contrib = Mul(contrib, ao);
                        out = Add(out, Mul(contrib, (Real)1 / q));
                    }
                }
                return out;
            }
            // ================== Camera ==================
            static CameraBasis MakeCameraBasisR(const SceneData::Camera& cam, int W, int H) {
                CameraBasis cb;
                Common::MakeCameraBasisCommon(cam, W, H, cb);
                return cb;
            }

            // Primary ray: jitter plus thin-lens DOF plus motion blur time
            static Ray CameraRayR(const CameraBasis& cb, int x, int y, int W, int H,
                const ProConfig& cfg, Sampler& s) {
                Real jx = (cfg.sampler.spp > 1) ? Sample1DR(s) : (Real)0.5;
                Real jy = (cfg.sampler.spp > 1) ? Sample1DR(s) : (Real)0.5;
                Real u = (((Real)x + jx) / (Real)W * (Real)2 - (Real)1);
                Real v = ((Real)1 - ((Real)y + jy) / (Real)H * (Real)2);
                Vec3R dir = Normalize(Add(Add(Mul(cb.right, u * cb.aspect * cb.tanF),
                    Mul(cb.up, v * cb.tanF)), cb.fwd));

                Vec3R origin = cb.pos;
                if (cfg.dofEnabled) {
                    // Thin lens: sample on the lens disc and aim the ray at the same image point on the focal plane
                    Real r1 = Sample1DR(s), r2 = Sample1DR(s);
                    Real rr = std::sqrt(r1) * (Real)cfg.dofAperture;
                    Real th = (Real)2 * PI_R * r2;
                    origin = Add(cb.pos, Add(Mul(cb.right, rr * std::cos(th)),
                        Mul(cb.up, rr * std::sin(th))));
                    Vec3R focal = Add(cb.pos, Mul(dir, (Real)cfg.dofFocalDist));
                    dir = Normalize(Sub(focal, origin));
                }
                Real tmin = cb.nearPlane;
                if (cfg.dofEnabled) {
                    // Post-focus near clipping approximation: the near plane is still used
                }
                Ray ray = MakeRayR(origin, dir, tmin, cb.farPlane);
                ray.time = cfg.motionBlur ? (Sample1DR(s) * (Real)cfg.shutterTime) : (Real)0;
                return ray;
            }
        }
    }
}
#pragma warning(pop)
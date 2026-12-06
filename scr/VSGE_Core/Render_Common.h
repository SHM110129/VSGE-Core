#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "Anim_Face.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Common -- pure functions shared by rasterization and path tracing (no backend-specific switches).
// Only utilities where both backends are line-by-line equivalent or differ in precision alone belong here;
// for attenuation-model differences see SampleLightRaster (empirical) and SampleLightPhysical (physical inverse square).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Common {

            namespace SD = Mathematics_and_Physics::SceneData;
            using Vec3 = SD::Vec3;

            using Mathematics_and_Physics::Add;
            using Mathematics_and_Physics::Sub;
            using Mathematics_and_Physics::Mul;
            using Mathematics_and_Physics::Dot;
            using Mathematics_and_Physics::Cross;
            using Mathematics_and_Physics::Len;
            using Mathematics_and_Physics::LenSq;
            using Mathematics_and_Physics::Normalize;
            using Mathematics_and_Physics::Clamp;
            using SD::Deg2Rad;
            using SD::Neg;

            // ---------- Thread count ----------
            static int ThreadCount() {
#ifdef _OPENMP
                return omp_get_max_threads();
#else
                return 1;
#endif
            }

            // ---------- Dynamic object vertices -> world (unified entry for rigid and non-rigid, double) ----------
            static Vec3 TransformDynamicVertex(const SD::DynamicObject& obj, const Vec3& v) {
                if (obj.rigid)
                    return SD::TransformRigidPoint(v, obj.position, obj.rotation, obj.scale, obj.comLocal);
                return SD::TransformPoint(v, obj.position, obj.rotation, obj.scale);
            }

            // ---------- Patch / UV resolution (shared low-level logic; each caller adapts its own patch source) ----------
            static bool SampleTriPatchCommon(const SD::TriPatchBinding* patches, int patchCount,
                int texIndex, double w0, double w1, double w2,
                double& u, double& v, int& outTex) {
                for (int i = 0; i < patchCount; ++i) {
                    const SD::TriPatchBinding& p = patches[i];
                    if (p.atlasTexId == texIndex || p.textureId == texIndex) {
                        double du, dv;
                        SD::SampleTriPatchUV(p, w0, w1, w2, du, dv);
                        u = du; v = dv;
                        outTex = p.textureId;
                        return true;
                    }
                }
                return false;
            }
            static void ResolveTriPatchUVCommon(const SD::TriPatchBinding* patches, int patchCount,
                int texIndex, const SD::TexCoord uvTri[3],
                double w0, double w1, double w2,
                double& u, double& v, int& outTex) {
                if (SampleTriPatchCommon(patches, patchCount, texIndex, w0, w1, w2, u, v, outTex)) return;
                u = w0 * uvTri[0].u + w1 * uvTri[1].u + w2 * uvTri[2].u;
                v = w0 * uvTri[0].v + w1 * uvTri[1].v + w2 * uvTri[2].v;
                outTex = texIndex;
            }

            // ---------- Light sampling: Raster empirical attenuation (unifies the three former inline copies in ShadeTri/ShadePixel/BakeLightMap) ----------
            static bool SampleLightRaster(const SD::Light& L, const Vec3& P,
                Vec3& wi, double& dist, double& atten, double& intensity) {
                wi = Vec3(0.0, 0.0, 1.0);
                dist = 1e30;
                atten = 1.0;
                intensity = L.intensity;
                if (L.type == SD::Light::Directional) {
                    wi = Normalize(Neg(L.direction));
                    return true;
                }
                if (L.type == SD::Light::Point) {
                    Vec3 dv = Sub(L.position, P);
                    const double dist2 = LenSq(dv);
                    dist = std::sqrt(dist2);
                    if (dist < 1e-9) return false;
                    wi = Mul(dv, 1.0 / dist);
                    atten = 1.0 / (1.0 + 0.09 * dist + 0.032 * dist2);
                    return true;
                }
                // Spot
                Vec3 dv = Sub(L.position, P);
                const double dist2 = LenSq(dv);
                dist = std::sqrt(dist2);
                if (dist < 1e-9) return false;
                wi = Mul(dv, 1.0 / dist);
                const Vec3 dir = Normalize(Neg(L.direction));
                const double cosSpot = Dot(wi, dir);
                const double cutoff = std::cos(Deg2Rad(L.cutoff * 0.5));
                if (cosSpot < cutoff) return false;
                atten = 1.0 / (1.0 + 0.09 * dist + 0.032 * dist2);
                // cosSpot^16 via a square chain (4 multiplications) is faster than std::pow
                const double c2 = cosSpot * cosSpot;
                const double c4 = c2 * c2;
                const double c8 = c4 * c4;
                intensity *= c8 * c8;
                return true;
            }

            // ---------- Light sampling: PathTrace physical inverse square (converged from the former SampleLightR) ----------
            static bool SampleLightPhysical(const SD::Light& L, const Vec3& P,
                Vec3& wi, double& dist, Vec3& Li) {
                wi = Vec3(0.0, 0.0, 1.0);
                dist = 1e30;
                Li = Vec3(0.0, 0.0, 0.0);
                if (L.type == SD::Light::Directional) {
                    wi = Normalize(Neg(L.direction));
                    Li = Mul(L.color, L.intensity);
                    return true;
                }
                if (L.type == SD::Light::Point) {
                    Vec3 d = Sub(L.position, P);
                    dist = Len(d);
                    if (dist < 1e-9) return false;
                    wi = Mul(d, 1.0 / dist);
                    Li = Mul(L.color, L.intensity / (dist * dist));
                    return true;
                }
                // Spot
                Vec3 d = Sub(L.position, P);
                dist = Len(d);
                if (dist < 1e-9) return false;
                wi = Mul(d, 1.0 / dist);
                const Vec3 dir = Normalize(Neg(L.direction));
                const double cosSpot = Dot(wi, dir);
                const double cutoff = std::cos(Deg2Rad(L.cutoff * 0.5));
                if (cosSpot < cutoff) return false;
                Li = Mul(L.color, L.intensity / (dist * dist) * std::pow(cosSpot, 16.0));
                return true;
            }

            // ---------- Three face switches evaluation (merges the former Raster FaceShade / PathTrace FaceShadePro) ----------
            static void FaceShade(const SD::FaceConfig& cfg, const SD::EyeBallRecord& eye,
                const SD::Vec3& pLocal, const SD::FaceRuntimeParams& rt,
                double& highlight, double& irisMask) {
                const double softness = cfg.eyeballHighlight.iris.softness;
                irisMask = Mathematics_and_Physics::AnimInfo::IrisMaskValue(eye, pLocal, softness);
                const SD::HighLightParam& p = cfg.eyeballHighlight.primary;
                const double hlBase = p.intensity * rt.eyeballHighlightIntensityScale;
                if (irisMask > 0.5) { highlight = 0.0; return; }
                const Vec3 hlCenter = Add(eye.centerLocal, p.offset);
                const double d = Len(Sub(pLocal, hlCenter));
                const double r0 = p.radius;
                const double r1 = p.radius * (1.0 + std::max(p.softness, 0.0));
                highlight = hlBase * (1.0 - Mathematics_and_Physics::AnimInfo::FaceSmoothStep(r0, r1, d));
            }

            // ---------- Camera basis (template; CB member types must be implicitly constructible from SceneData::Vec3 / double) ----------
            // Currently PathTrace uses Real = double, so both backends are equivalent; if Real becomes float, explicit conversions must be added on the PathTrace side.
            template<typename CB>
            static void MakeCameraBasisCommon(const SD::Camera& cam, int W, int H, CB& cb) {
                cb.pos = cam.position;
                cb.fwd = Normalize(cam.forward);
                Vec3 worldUp = Normalize(cam.up);
                cb.right = Normalize(Cross(cb.fwd, worldUp));
                cb.up = Normalize(Cross(cb.right, cb.fwd));
                cb.tanF = std::tan(Deg2Rad(cam.fov) * 0.5);
                cb.aspect = (double)W / (double)H;
                cb.nearPlane = cam.nearPlane;
                cb.farPlane = cam.farPlane;
            }
        }
    }
}
#pragma warning(pop)
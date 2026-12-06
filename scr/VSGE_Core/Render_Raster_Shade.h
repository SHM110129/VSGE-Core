#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_PathTrace_Type.h"
#include "Render_Raster_Type.h"
#include "Config_Render.h"
#include "Anim_Face.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- shading (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            // Parameter switches moved into Config; only type aliases used inside the shading functions remain here.
            using CelCfg = Mathematics_and_Physics::Config::RenderRasterCel;

            // Pure computation of the three face switches: iris mask value (0 = inside the iris, 1 = outside) plus the highlight strength inside the iris.
            static void FaceShade(const SceneData::FaceConfig& cfg, const SceneData::EyeBallRecord& eye,
                const SceneData::Vec3& pLocal, const SceneData::FaceRuntimeParams& rt,
                double& highlight, double& irisMask) {
                Common::FaceShade(cfg, eye, pLocal, rt, highlight, irisMask);
            }

            // Hair transparency (hairAlpha) evaluation: returns opacity in [0,1] for alpha testing and dithering.
            static double HairAlphaFactor(const SceneData::HairAlphaCfg& cfg,
                const Vec3& worldNormal, const Vec3& worldPos, const Vec3& cameraPos,
                const Vec3& rootWorld, double uvV) {
                return Mathematics_and_Physics::AnimInfo::HairAlphaFactor(
                    cfg, worldNormal, worldPos, cameraPos, rootWorld, uvV);
            }

            // Tests whether the material is hair: an empty hairMaterialIds matches nothing, -1 matches everything, otherwise matId must match exactly.
            static bool IsHairMaterial(const SceneData::HairAlphaCfg& cfg, int matId) {
                if (cfg.hairMaterialIds.empty()) return false;
                for (int id : cfg.hairMaterialIds)
                    if (id == -1 || id == matId) return true;
                return false;
            }

            // Triangle-level hairAlpha: average the normals, use the centroid position and average V, then go through HairAlphaFactor.
            static double HairAlphaForTri(const SceneData::HairAlphaCfg& cfg,
                const Vec3& n0, const Vec3& n1, const Vec3& n2,
                const Vec3& p0, const Vec3& p1, const Vec3& p2,
                const Vec3& cameraPos, const Vec3& rootWorld,
                double v0, double v1, double v2) {
                const Vec3 n = Normalize(Add(Add(n0, n1), n2));
                const Vec3 p = Mul(Add(Add(p0, p1), p2), 1.0 / 3.0);
                const double v = (v0 + v1 + v2) / 3.0;
                return HairAlphaFactor(cfg, n, p, cameraPos, rootWorld, v);
            }

            // -------------------------------------------------------------
            static void ShadeTri(const SceneData::Scene& scene,
                const Vec3& n, const Vec3& pos,
                const Vec3& albedo, const Vec3& emissive,
                double ao, double roughness, double metallic,
                float& er, float& eg, float& eb,
                float& br, float& bg, float& bb,
                float& dr, float& dg, float& db,
                float& sr, float& sg, float& sb) {
                Vec3 nrm = Normalize(n);
                Vec3 viewDir = Normalize(Sub(scene.camera.position, pos));
                // Two-sided lighting: the normal is flipped when it faces away from the view direction (single-layer anime geometry such as face, hair and skirt)
                if (Dot(nrm, viewDir) < 0.0) nrm = Neg(nrm);
                er = (float)Clamp(emissive.x, 0.0, 1.0);
                eg = (float)Clamp(emissive.y, 0.0, 1.0);
                eb = (float)Clamp(emissive.z, 0.0, 1.0);
                double headlight = std::max(0.0, Dot(nrm, viewDir)) * 0.35;
                // The ambient term matches the background: scene.ambient brightness is used instead of a hard-coded value, so objects and background share the same brightness
                const double ambientLum = (scene.ambient.x + scene.ambient.y + scene.ambient.z) / 3.0;
                double base = ao * (ambientLum + headlight);
                br = bg = bb = (float)Clamp(base, 0.0, 64.0);
                Vec3 diff(0.0, 0.0, 0.0);
                Vec3 spec(0.0, 0.0, 0.0);
                Vec3 F0 = Add(Mul(Vec3(0.04, 0.04, 0.04), 1.0 - metallic), Mul(albedo, metallic));
                double shininess = Clamp((1.0 - roughness) * 512.0 + 4.0, 4.0, 1024.0);
                for (const auto& L : scene.lights) {
                    Vec3 wi;
                    double dist, atten, intensity;
                    if (!Common::SampleLightRaster(L, pos, wi, dist, atten, intensity)) continue;
                    double d = std::max(0.0, Dot(nrm, wi));
                    if (d <= 0.0) continue;
                    diff = Add(diff, Mul(L.color, d * intensity * atten * INV_PI));
                    Vec3 h = Normalize(Add(wi, viewDir));
                    double ndh = std::max(0.0, Dot(nrm, h));
                    if (ndh > 0.0) {
                        double sf = intensity * atten * (double)std::pow((float)ndh, (float)shininess) * (shininess * 0.05 + 0.1);
                        spec = Add(spec, Mul(CMul(F0, L.color), sf));
                    }
                }
                dr = (float)Clamp(diff.x, 0.0, 64.0);
                dg = (float)Clamp(diff.y, 0.0, 64.0);
                db = (float)Clamp(diff.z, 0.0, 64.0);
                sr = (float)Clamp(spec.x, 0.0, 64.0);
                sg = (float)Clamp(spec.y, 0.0, 64.0);
                sb = (float)Clamp(spec.z, 0.0, 64.0);
            }

            // Per-pixel lighting (used by per-pixel Phong): the same formula as ShadeTri, but only base/diff/spec are recomputed.
            static void ShadePixel(const SceneData::Scene& scene,
                const Vec3& n, const Vec3& pos, const Vec3& albedo,
                double ao, double roughness, double metallic,
                float& br, float& bg, float& bb,
                float& dr, float& dg, float& db,
                float& sr, float& sg, float& sb) {
                Vec3 nrm = Normalize(n);
                Vec3 viewDir = Normalize(Sub(scene.camera.position, pos));
                if (Dot(nrm, viewDir) < 0.0) nrm = Neg(nrm);
                double headlight = std::max(0.0, Dot(nrm, viewDir)) * 0.35;
                const double ambientLum = (scene.ambient.x + scene.ambient.y + scene.ambient.z) / 3.0;
                double base = ao * (ambientLum + headlight);
                br = bg = bb = (float)Clamp(base, 0.0, 64.0);
                Vec3 diff(0.0, 0.0, 0.0);
                Vec3 spec(0.0, 0.0, 0.0);
                Vec3 F0 = Add(Mul(Vec3(0.04, 0.04, 0.04), 1.0 - metallic), Mul(albedo, metallic));
                double shininess = Clamp((1.0 - roughness) * 512.0 + 4.0, 4.0, 1024.0);
                for (const auto& L : scene.lights) {
                    Vec3 wi;
                    double dist, atten, intensity;
                    if (!Common::SampleLightRaster(L, pos, wi, dist, atten, intensity)) continue;
                    double d = std::max(0.0, Dot(nrm, wi));
                    if (d <= 0.0) continue;
                    diff = Add(diff, Mul(L.color, d * intensity * atten * INV_PI));
                    Vec3 h = Normalize(Add(wi, viewDir));
                    double ndh = std::max(0.0, Dot(nrm, h));
                    if (ndh > 0.0) {
                        double sf = intensity * atten * (double)std::pow((float)ndh, (float)shininess) * (shininess * 0.05 + 0.1);
                        spec = Add(spec, Mul(CMul(F0, L.color), sf));
                    }
                }
                dr = (float)Clamp(diff.x, 0.0, 64.0);
                dg = (float)Clamp(diff.y, 0.0, 64.0);
                db = (float)Clamp(diff.z, 0.0, 64.0);
                sr = (float)Clamp(spec.x, 0.0, 64.0);
                sg = (float)Clamp(spec.y, 0.0, 64.0);
                sb = (float)Clamp(spec.z, 0.0, 64.0);
            }

#if defined(__AVX2__)
            // 8-lane wrapper for per-pixel Phong: SIMD only performs the perspective-correct interpolation, while lighting stays scalar per lane.
            static void ShadePixels8(const SceneData::Scene& scene,
                const __m256& nx, const __m256& ny, const __m256& nz,
                const __m256& wx, const __m256& wy, const __m256& wz,
                const __m256& ar, const __m256& ag, const __m256& ab,
                const __m256& ao, const __m256& rough, const __m256& metal,
                float* br, float* bg, float* bb,
                float* dr, float* dg, float* db,
                float* sr, float* sg, float* sb) {
                float nxF[8], nyF[8], nzF[8], wxF[8], wyF[8], wzF[8];
                float arF[8], agF[8], abF[8], aoF[8], rf[8], mf[8];
                _mm256_storeu_ps(nxF, nx); _mm256_storeu_ps(nyF, ny); _mm256_storeu_ps(nzF, nz);
                _mm256_storeu_ps(wxF, wx); _mm256_storeu_ps(wyF, wy); _mm256_storeu_ps(wzF, wz);
                _mm256_storeu_ps(arF, ar); _mm256_storeu_ps(agF, ag); _mm256_storeu_ps(abF, ab);
                _mm256_storeu_ps(aoF, ao); _mm256_storeu_ps(rf, rough); _mm256_storeu_ps(mf, metal);
                for (int lane = 0; lane < 8; ++lane) {
                    const Vec3 n((double)nxF[lane], (double)nyF[lane], (double)nzF[lane]);
                    const Vec3 p((double)wxF[lane], (double)wyF[lane], (double)wzF[lane]);
                    const Vec3 alb((double)arF[lane], (double)agF[lane], (double)abF[lane]);
                    ShadePixel(scene, n, p, alb,
                        (double)aoF[lane], (double)rf[lane], (double)mf[lane],
                        br[lane], bg[lane], bb[lane], dr[lane], dg[lane], db[lane],
                        sr[lane], sg[lane], sb[lane]);
                }
            }
#endif

            static void ShadeCel(const Vec3& n, const Vec3& viewDir,
                const Vec3& albedo, const Vec3& emissive, const CelCfg& cel,
                float& r, float& g, float& b) {
                Vec3 nrm = Normalize(n);
                Vec3 vd = Normalize(viewDir);
                Vec3 ld = Normalize(cel.lightDir);
                double d = std::max(0.0, Dot(nrm, ld));
                int nb = Clamp(cel.bands, 1, 8);
                int band = 0;
                for (int i = 0; i < nb; ++i) if (d >= cel.thresholds[i]) band = i + 1;
                double f = (nb > 1) ? ((double)band / (double)nb) : (d > 0.0 ? 1.0 : 0.0);
                Vec3 col = Add(emissive, Mul(albedo, cel.ambient + f));
                if (cel.rimEnabled && cel.rimIntensity > 0.0f) {
                    const double ndv = std::max(0.0, Dot(nrm, vd));
                    const double rim = std::pow(1.0 - ndv, (double)cel.rimPower)
                        * (double)cel.rimIntensity;
                    col = Add(col, Mul(cel.rimColor, rim));
                }
                r = (float)Clamp(col.x, 0.0, 1.0);
                g = (float)Clamp(col.y, 0.0, 1.0);
                b = (float)Clamp(col.z, 0.0, 1.0);
            }
        }
    }
}
#pragma warning(pop)
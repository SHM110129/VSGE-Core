#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

// Phase D: pure math functions for the three face switches (eyeballHighlight / hairAlpha / faceShadow).
// All are pure, read-only and testable; the actual per-pixel rendering hookup and the pre-baked mask generation are left for later refinement.
namespace Mathematics_and_Physics {
    namespace AnimInfo {
        namespace SD = Mathematics_and_Physics::SceneData;

        /// Cubic smooth step. Degenerates into a hard threshold when b <= a.
        /// @param a Lower bound
        /// @param b Upper bound
        /// @param x Input value
        /// @return Smooth interpolation in [0,1]
        static double FaceSmoothStep(double a, double b, double x) {
            if (b <= a) return (x >= b) ? 1.0 : 0.0;
            if (x <= a) return 0.0;
            if (x >= b) return 1.0;
            const double t = (x - a) / (b - a);
            return t * t * (3.0 - 2.0 * t);
        }

        /// Value of the 4x4 Bayer dither matrix in the range [0,1). x is the column and y is the row.
        /// @param x Pixel column
        /// @param y Pixel row
        /// @return Bayer matrix value divided by 16
        static double Bayer4x4(int x, int y) {
            static const int bayer[16] = {
                0, 8, 2, 10,
                12, 4, 14, 6,
                3, 11, 1, 9,
                15, 7, 13, 5
            };
            return (double)bayer[(y & 3) * 4 + (x & 3)] / 16.0;
        }

        /// Iris radial falloff: pLocal is in eye local space and the result is in [0,1] (0 = inside the iris, 1 = outside).
        /// The radial distance is the length of the component of pLocal relative to centerLocal in the plane perpendicular to axisLocal (geometric quantity, independent of the bone origin).
        /// @param eye Eye record (centerLocal/axisLocal/irisRadius)
        /// @param pLocal Point in eye local space
                /// @param softness Transition softness (fraction of irisRadius, 0..1; 0 = hard threshold, 1 = fully soft)
        /// @return Iris mask value in [0,1] (0 = inside the iris, 1 = outside)
        static double IrisMaskValue(const SD::EyeBallRecord& eye, const SD::Vec3& pLocal, double softness) {
            const SD::Vec3 axis = Normalize(eye.axisLocal);
            const SD::Vec3 d = Sub(pLocal, eye.centerLocal);
            const double axial = Dot(d, axis);
            const SD::Vec3 radial = Sub(d, Mul(axis, axial));
            const double radialDist = Len(radial);
            const double frac = Clamp(softness, 0.0, 0.9999);
            const double s = eye.irisRadius * frac;
            return FaceSmoothStep(eye.irisRadius - s, eye.irisRadius, radialDist);
        }

        /// Root distance falloff: 1 at the hair root (opaque), decaying smoothly to 0 away from the root.
        /// @param pWorld World-space sample point
        /// @param rootWorld World position of the hair root bone
        /// @param minDist Fully opaque distance
        /// @param maxDist Fully transparent distance
        /// @return Hair alpha falloff in [0,1]
        static double HairRootFade(const SD::Vec3& pWorld, const SD::Vec3& rootWorld,
            double minDist, double maxDist) {
            const double d = Len(Sub(pWorld, rootWorld));
            return 1.0 - FaceSmoothStep(minDist, maxDist, d);
        }

        /// Shared evaluation of hair transparency (hairAlpha): returns opacity in [0,1] and is used by both Flash and Pro.
        /// Fresnel rim falloff (the smaller N.V, the more transparent) * tip V falloff * root distance falloff, all multiplied together.
        static double HairAlphaFactor(const SD::HairAlphaCfg& cfg,
            const SD::Vec3& worldNormal, const SD::Vec3& worldPos, const SD::Vec3& cameraPos,
            const SD::Vec3& rootWorld, double uvV) {
            double a = 1.0;
            const SD::Vec3 n = Normalize(worldNormal);
            const SD::Vec3 v = Normalize(Sub(cameraPos, worldPos));
            const double ndv = std::max(0.0, Dot(n, v));
            const double edge = std::pow(1.0 - ndv, cfg.fresnelPower);
            a *= cfg.fresnelMinAlpha + (cfg.fresnelMaxAlpha - cfg.fresnelMinAlpha) * (1.0 - edge);
            if (cfg.tipFadeV1 > cfg.tipFadeV0) {
                const double tip = 1.0 - FaceSmoothStep(
                    cfg.tipFadeV0, cfg.tipFadeV1, Clamp(uvV, 0.0, 1.0));
                a *= tip;
            }
            if (cfg.rootSource == SD::HairRootSource::NearestBoneRootDistance)
                a *= HairRootFade(worldPos, rootWorld, cfg.rootDistanceMin, cfg.rootDistanceMax);
            return Clamp(a, 0.0, 1.0);
        }

        /// Sampling of the front-hair projection shadow mask (analytic approximation; the real pre-baked N x N mask is left for later).

        /// The forehead (small v, near the center line u approx 0.5) is heavily shadowed and the shadow fades smoothly outward.
        /// @param cfg Face shadow configuration (strength/softness)
        /// @param u Normalized horizontal coordinate in [0,1]
        /// @param v Normalized vertical coordinate in [0,1]
        /// @return Shadow strength in [0,1]
        static double FaceShadowSample(const SD::FaceShadowCfg& cfg, double u, double v) {
            const double cu = Clamp(u, 0.0, 1.0);
            const double cv = Clamp(v, 0.0, 1.0);
            // Strongest on the center line (u = 0.5), fading to both sides by lateralSoft; the lateral distance is normalized to [0,1]
            const double dx = (cu - 0.5) / std::max(1e-4, cfg.lateralSoft * 0.5);
            // Strongest at the hairline (v = 0), fading downward by bandDepth; softness is folded in as the soft edge width of both transitions
            const double sd = std::max(0.0, cfg.softness);
            const double band = 1.0 - FaceSmoothStep(0.0, std::max(1e-4, cfg.bandDepth) + sd, cv);
            const double lateral = 1.0 - FaceSmoothStep(0.0, 1.0 + sd, std::fabs(dx));
            return cfg.strength * band * lateral;
        }

        // ---------------- Phase D: faceShadow pre-baked mask (Flash fast path) ----------------

        /// Front-hair projection pre-baked mask: analytic approximation (strong shadow on the forehead with small v and near the center line u approx 0.5).
        /// With lightFollow = true the shadow center moves with the horizontal light direction (approximating a rigid head rotation).
        /// The exact per-frame projection (Pro) is left for later; this function generates the N x N mask for the bind pose.
        static bool BakeFaceShadowMask(const SD::FaceShadowCfg& cfg, const SD::Vec3& lightDirWorld,
            std::vector<double>& mask, int& outW, int& outH,
            const SD::Vec3& headRight = SD::Vec3(1.0, 0.0, 0.0),
            const SD::Vec3& headUp = SD::Vec3(0.0, 1.0, 0.0),
            const SD::Vec3& headForward = SD::Vec3(0.0, 0.0, 1.0)) {
            if (cfg.maskWidth <= 0 || cfg.maskHeight <= 0) return false;
            outW = cfg.maskWidth;
            outH = cfg.maskHeight;
            mask.assign((size_t)outW * (size_t)outH, 0.0);
            // World light direction -> head local frame (x = left/right, y = up/down, z = front/back), used for the lightFollow shift
            const SD::Vec3 lightLocal(
                Dot(lightDirWorld, headRight),
                Dot(lightDirWorld, headUp),
                Dot(lightDirWorld, headForward));
            for (int y = 0; y < outH; ++y) {
                const double v = ((double)y + 0.5) / (double)outH;
                for (int x = 0; x < outW; ++x) {
                    double u = ((double)x + 0.5) / (double)outW;
                    if (cfg.lightFollow) {
                        const double shift = Clamp(lightLocal.x * 0.5, -0.5, 0.5);
                        u = Clamp(u - shift, 0.0, 1.0);
                    }
                    mask[(size_t)y * (size_t)outW + (size_t)x] = FaceShadowSample(cfg, u, v);
                }
            }
            return true;
        }

        /// Bilinear sampling of the pre-baked mask (u,v in [0,1]; out-of-range values are clamped).
        static double SampleFaceShadowMask(const std::vector<double>& mask, int W, int H, double u, double v) {
            if (mask.empty() || W <= 0 || H <= 0 || mask.size() != (size_t)W * (size_t)H) return 0.0;
            const double fu = Clamp(u, 0.0, 1.0) * (double)W - 0.5;
            const double fv = Clamp(v, 0.0, 1.0) * (double)H - 0.5;
            const int x0 = std::max(0, std::min(W - 1, (int)std::floor(fu)));
            const int y0 = std::max(0, std::min(H - 1, (int)std::floor(fv)));
            const int x1 = std::min(W - 1, x0 + 1);
            const int y1 = std::min(H - 1, y0 + 1);
            const double tx = fu - std::floor(fu);
            const double ty = fv - std::floor(fv);
            const double p00 = mask[(size_t)y0 * (size_t)W + (size_t)x0];
            const double p10 = mask[(size_t)y0 * (size_t)W + (size_t)x1];
            const double p01 = mask[(size_t)y1 * (size_t)W + (size_t)x0];
            const double p11 = mask[(size_t)y1 * (size_t)W + (size_t)x1];
            const double top = p00 + (p10 - p00) * tx;
            const double bot = p01 + (p11 - p01) * tx;
            return top + (bot - top) * ty;
        }
    }
}
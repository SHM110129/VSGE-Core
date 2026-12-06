#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::PathTrace -- path tracing backend types (migrated from Render_Pro; the old library is frozen and this is the new source of truth).
// The parameter structs (former ProConfig / DebugView) moved into Config_Render.h as RenderPathTraceOpt / RenderDebugView.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            using Real = double;
            using Vec3R = Vector3<Real>;

            static inline Real ToR(double x) { return (Real)x; }
            static const double PI = Pi<double>();
            static inline double Deg2RadD(double d) { return d * PI / 180.0; }
            static inline Vec3R ToR(const Vector3<double>& v) { return Vec3R((Real)v.x, (Real)v.y, (Real)v.z); }
            static inline Vector3<double> FromR(const Vec3R& v) { return Vector3<double>((double)v.x, (double)v.y, (double)v.z); }

            using MAdd = Vector3<Real>(*)(const Vector3<Real>&, const Vector3<Real>&);

            static inline Vec3R CmulR(const Vec3R& a, const Vec3R& b) {
                return Vec3R(a.x * b.x, a.y * b.y, a.z * b.z);
            }
            static inline Vec3R NegR(const Vec3R& v) { return Vec3R(-v.x, -v.y, -v.z); }
            static inline Real ClampR(Real v, Real lo, Real hi) {
                return v < lo ? lo : (v > hi ? hi : v);
            }
            static constexpr Real PI_R = (Real)3.14159265358979323846264338327950288L;
            static constexpr Real INV_PI_R = (Real)(1.0L / 3.14159265358979323846264338327950288L);

            struct AABB {
                Vec3R mn, mx;
                AABB() : mn((Real)1e30, (Real)1e30, (Real)1e30),
                    mx((Real)-1e30, (Real)-1e30, (Real)-1e30) {
                }
            };

            struct Ray {
                Vec3R o, d;
                Real tMin, tMax;
                Real invD[3];
                Real time;
                Ray() : tMin(0), tMax((Real)1e30), time(0) {
                    invD[0] = invD[1] = invD[2] = 0;
                }
            };

            struct Hit {
                bool hit;
                Real t;
                Vec3R p, n;
                int triId;
                int type;
                int idx;
                Hit() : hit(false), t((Real)1e30), p(), n(), triId(-1), type(0), idx(-1) {}
            };

            struct Tri {
                Vec3R v0, v1, v2;
                Vec3R pv0, pv1, pv2;
                Vec3R n, albedo, emissive;
                int materialId;
                Real area;
                int texId, normalId;
                SceneData::TexCoord uv[3];
                Real uvArea;
                Real roughness, metallic, ao, opacity;
                int roughnessTex, metallicTex, aoTex, emissiveTex, opacityTex;
                int normalMode;
                Vec3R normalDir;
                Real normalStrength;
                Real subsurface;
                Vec3R subsurfaceColor;
                Real scatterDistance;
                int thicknessTex;
                Vec3R sigmaA;
                Vec3R sigmaSPrime;
                int patchCount;
                SceneData::TriPatchBinding patch[8];
                Tri() : materialId(-1), area(0), texId(-1), normalId(-1), uvArea(0),
                    roughness((Real)0.5), metallic(0), ao(1), opacity(1),
                    roughnessTex(-1), metallicTex(-1), aoTex(-1), emissiveTex(-1), opacityTex(-1),
                    normalMode(2), normalDir(), normalStrength(1),
                    subsurface(0), subsurfaceColor(1, 1, 1), scatterDistance((Real)0.05),
                    thicknessTex(-1), sigmaA((Real)0.02, (Real)0.07, (Real)0.20),
                    sigmaSPrime((Real)0.60, (Real)0.40, (Real)0.25), patchCount(0) {
                    pv0 = pv1 = pv2 = Vec3R(0, 0, 0);
                }
            };

            struct BVHNode {
                AABB box;
                int left, right, start, end;
                BVHNode() : left(-1), right(-1), start(-1), end(-1) {}
            };

            struct EmissiveTri { int triId; Real area; };

            // Former ProStats became PathTraceStats
            struct PathTraceStats {
                int threads;
                double setupMs, renderMs;
                long long paths, bounces, shadowRays, sppAcc;
                long long gpuRays, gpuFallbacks;
                std::string gpuInfo;
                PathTraceStats() : threads(0), setupMs(0), renderMs(0),
                    paths(0), bounces(0), shadowRays(0), sppAcc(0),
                    gpuRays(0), gpuFallbacks(0), gpuInfo() {
                }
            };

            struct Image {
                int width, height;
                std::vector<double> r, g, b;
                Image(int w = 0, int h = 0)
                    : width(w), height(h),
                    r((size_t)w* h, 0.0), g((size_t)w* h, 0.0), b((size_t)w* h, 0.0) {
                }
            };

            struct CameraBasis {
                Vec3R pos, fwd, right, up;
                Real tanF, aspect, nearPlane, farPlane;
            };

            struct Sampler {
                uint64_t rng;
                int index;
                int dim;
                bool sobol;
                bool cp;
                Sampler() : rng(0), index(0), dim(0), sobol(true), cp(true) {}
            };
        }
    }
}
#pragma warning(pop)
#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- real-time rasterization backend types (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
// Types and constants only; algorithms move into Render_Raster_*.h as the migration progresses.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            using Vec3 = SceneData::Vec3;
            using Int3 = SceneData::Int3;

            using Mathematics_and_Physics::Add;
            using Mathematics_and_Physics::Sub;
            using Mathematics_and_Physics::Mul;
            using Mathematics_and_Physics::Dot;
            using Mathematics_and_Physics::Cross;
            using Mathematics_and_Physics::Len;
            using Mathematics_and_Physics::LenSq;
            using Mathematics_and_Physics::Normalize;
            using Mathematics_and_Physics::Clamp;
            using Mathematics_and_Physics::Pi;
            using SceneData::CMul;
            using SceneData::Neg;
            using SceneData::MinV;
            using SceneData::MaxV;
            using SceneData::Deg2Rad;

            static const double INV_PI = 1.0 / Pi<double>();

            struct FrameBuffer {
                int width, height;
                std::vector<float> r, g, b;
                FrameBuffer(int w = 0, int h = 0)
                    : width(w), height(h),
                    r((size_t)w* h, 0.0f), g((size_t)w* h, 0.0f), b((size_t)w* h, 0.0f) {
                }
            };

            struct DepthBuffer {
                int width, height;
                std::vector<float> z;
                DepthBuffer(int w = 0, int h = 0)
                    : width(w), height(h), z((size_t)w* h, 1e30f) {
                }
            };

            struct VertexOut {
                float x, y, z;
                float r, g, b;
                float er, eg, eb;
                float ar, ag, ab;
                float br, bg, bb;
                float dr, dg, db;
                float sr, sg, sb;
                float nx, ny, nz;
                float wx, wy, wz;
                float ao, rough, metal;
                float su, sv, sd;
                float tu, tv;
                int   texId;
                float ou, ov;
                int   opTex;
                int   aoTex;
                float aoU;
                int   emTex;
                float emU, emV;
                VertexOut() : x(0), y(0), z(0),
                    r(0), g(0), b(0),
                    er(0), eg(0), eb(0),
                    ar(0), ag(0), ab(0),
                    br(0), bg(0), bb(0),
                    dr(0), dg(0), db(0),
                    sr(0), sg(0), sb(0),
                    nx(0), ny(0), nz(0), wx(0), wy(0), wz(0),
                    ao(1.0f), rough(0.5f), metal(0.0f),
                    su(0), sv(0), sd(0),
                    tu(0), tv(0), texId(-1),
                    ou(0), ov(0), opTex(-1),
                    aoTex(-1), aoU(1.0f),
                    emTex(-1), emU(0.0f), emV(0.0f) {
                }
            };

            struct TriOut {
                VertexOut v[4];
                int count;
                bool valid;
                bool blend;
                float blendAlpha;
                TriOut() : count(0), valid(false), blend(false), blendAlpha(1.0f) {}
            };

            // Former FlashStats became RasterStats
            struct RasterStats {
                int threads;
                int trisTotal, trisSetup, trisCulled;
                double setupMs, rasterMs, shadowMs;
                bool usedOpenCL, usedShadow;
                double gpuMs;
                long long earlyzRejected;
                int rasterPath;
                long long gpuTexBytes;
                double texDownscale;
                int uploadBatches;
                int instancesMerged;
                int meshesCulledByRange;
                int trisCulledByLod;
                RasterStats()
                    : threads(0), trisTotal(0), trisSetup(0), trisCulled(0),
                    setupMs(0.0), rasterMs(0.0), shadowMs(0.0),
                    usedOpenCL(false), usedShadow(false), gpuMs(0.0),
                    earlyzRejected(0), rasterPath(0),
                    gpuTexBytes(0), texDownscale(1.0), uploadBatches(0),
                    instancesMerged(0), meshesCulledByRange(0), trisCulledByLod(0) {
                }
            };

            struct CameraBasis {
                Vec3 pos, fwd, right, up;
                double tanF, aspect, nearPlane, farPlane;
            };

            struct TriJob {
                int kind, meshId, triId;
                int instId;
                TriJob() : kind(0), meshId(0), triId(0), instId(-1) {}
                TriJob(int k, int m, int t) : kind(k), meshId(m), triId(t), instId(-1) {}
                TriJob(int k, int m, int t, int ii) : kind(k), meshId(m), triId(t), instId(ii) {}
            };

            struct ShadowMap {
                DepthBuffer depth;
                Vec3 pos, fwd, right, up;
                double orthoHalf, farRange;
                bool ready;
                ShadowMap() : depth(0, 0), pos(0, 0, 0), fwd(0, 0, -1), right(1, 0, 0),
                    up(0, 1, 0), orthoHalf(10.0), farRange(20.0), ready(false) {
                }
            };

            struct ShadowVertex {
                float u, v, d;
                ShadowVertex() : u(0.0f), v(0.0f), d(0.0f) {}
            };

            struct ProjPoint {
                float x, y, z, rpix, r, g, b;
                ProjPoint() : x(0), y(0), z(0), rpix(0), r(0), g(0), b(0) {}
            };

            struct ProjLine {
                float ax, ay, az, bx, by, bz, halfW, r, g, b;
                ProjLine() : ax(0), ay(0), az(0), bx(0), by(0), bz(0), halfW(0), r(0), g(0), b(0) {}
            };

            // Former FlashGpu became RasterGpu
            struct RasterGpu {
                void* platform;
                void* device;
                void* context;
                void* queue;
                void* program;
                void* kernel;
                bool ok;
                size_t maxWG;
                std::string deviceName;
                RasterGpu()
                    : platform(nullptr), device(nullptr), context(nullptr), queue(nullptr),
                    program(nullptr), kernel(nullptr), ok(false), maxWG(256), deviceName("") {
                }
            };

            struct ClipVert {
                float cx, cy, cw;
                float er, eg, eb, ar, ag, ab, br, bg, bb, dr, dg, db, sr, sg, sb;
                float nx, ny, nz, wx, wy, wz, ao, rough, metal;
                float tu, tv, ou, ov, su, sv, sd;
                int texId, opTex, aoTex, emTex;
                float aoU, emU, emV;
            };
        }
    }
}
#pragma warning(pop)
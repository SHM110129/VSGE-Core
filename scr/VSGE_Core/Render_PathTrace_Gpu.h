#pragma once
#include "BasicHeaders.h"
#include "Render_PathTrace_Type.h"
#include "Render_PathTrace_Bvh.h"
#include "Render_PathTrace_Shade.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::PathTrace -- GPU primary rays (migrated from Render_Pro; the old library is frozen and this is the new source of truth).
// ProGpu became PathTraceGpu; VerifyPrimary hooks up faceCfg/faceData (same convention as the Radiance path).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            namespace SD = Mathematics_and_Physics::SceneData;

            // ================== GPU (OpenCL batched float primary rays plus double recheck) ==================
            struct PathTraceGpu {
                void* ctx; void* queue; void* program; void* kernel;
                void* triBuf;
                void* nodeBuf;
                void* orderBuf;
                size_t triCap, nodeCap, orderCap;
                int triCount;
                int orderCount;
                bool inited;
                bool ok;
                std::string fallbackReason;
                PathTraceGpu() : ctx(nullptr), queue(nullptr), program(nullptr), kernel(nullptr),
                    triBuf(nullptr), nodeBuf(nullptr), orderBuf(nullptr),
                    triCap(0), nodeCap(0), orderCap(0), triCount(0), orderCount(0),
                    inited(false), ok(false), fallbackReason() {
                }
            };
            // Kernel: iterative BVH stack traversal (isomorphic to the CPU IntersectBVHR: slab AABB clipping plus Moller-Trumbore inside leaves)
            static const char* kPrimaryKernel = R"CLC(
__kernel void primary_rays(
    __global const float* rays,
    __global const float* tris,
    __global const float* nodes,
    __global const float* order,
    int n,
    int m,
    __global float* outHit)
{
    int i = get_global_id(0);
    if (i >= n) return;
    float ox = rays[i*6+0], oy = rays[i*6+1], oz = rays[i*6+2];
    float dx = rays[i*6+3], dy = rays[i*6+4], dz = rays[i*6+5];
    float best = 1e30f; float bu = 0.0f, bv = 0.0f; int bid = -1;
    int stack[96];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        int ni = stack[--sp];
        __global const float* nd = nodes + ni * 10;
        float tnear = 0.0f, tfar = best;
        bool hitBox = true;
        for (int a = 0; a < 3; ++a) {
            float mn = nd[a];
            float mx = nd[3 + a];
            float o = (a == 0) ? ox : ((a == 1) ? oy : oz);
            float d = (a == 0) ? dx : ((a == 1) ? dy : dz);
            if (fabs(d) < 1e-20f) {
                if (o < mn || o > mx) { hitBox = false; break; }
            } else {
                float inv = 1.0f / d;
                float ta = (mn - o) * inv;
                float tb = (mx - o) * inv;
                if (ta > tb) { float tmp = ta; ta = tb; tb = tmp; }
                if (ta > tnear) tnear = ta;
                if (tb < tfar) tfar = tb;
                if (tnear > tfar) { hitBox = false; break; }
            }
        }
        if (!hitBox) continue;
        int left = (int)nd[6];
        if (left < 0) {
            int start = (int)nd[8];
            int cnt = (int)nd[9];
            for (int k = 0; k < cnt; ++k) {
                int t = (int)order[start + k];
                if (t < 0 || t >= m) continue;
                __global const float* p = tris + t * 9;
                float ax = p[0], ay = p[1], az = p[2];
                float bx = p[3], by = p[4], bz = p[5];
                float cx = p[6], cy = p[7], cz = p[8];
                float e1x = bx-ax, e1y = by-ay, e1z = bz-az;
                float e2x = cx-ax, e2y = cy-ay, e2z = cz-az;
                float hx = dy*e2z - dz*e2y;
                float hy = dz*e2x - dx*e2z;
                float hz = dx*e2y - dy*e2x;
                float a = e1x*hx + e1y*hy + e1z*hz;
                if (fabs(a) < 1e-12f) continue;
                float f = 1.0f / a;
                float sx = ox-ax, sy = oy-ay, sz = oz-az;
                float u = f * (sx*hx + sy*hy + sz*hz);
                if (u < 0.0f || u > 1.0f) continue;
                float qx = sy*e1z - sz*e1y;
                float qy = sz*e1x - sx*e1z;
                float qz = sx*e1y - sy*e1x;
                float v = f * (dx*qx + dy*qy + dz*qz);
                if (v < 0.0f || u + v > 1.0f) continue;
                float tt = f * (e2x*qx + e2y*qy + e2z*qz);
                if (tt > 1e-4f && tt < best) { best = tt; bu = u; bv = v; bid = t; }
            }
        } else {
            int right = (int)nd[7];
            if (right >= 0) stack[sp++] = right;
            stack[sp++] = left;
        }
    }
    outHit[i*4+0] = best;
    outHit[i*4+1] = bu;
    outHit[i*4+2] = bv;
    outHit[i*4+3] = (float)bid;
}
)CLC";

            static bool PathTraceGpuInit(PathTraceGpu& g, std::string& err) {
#ifdef OPENCL_INCLUDED
                if (g.inited) {
                    if (g.ok) return true;
                    err = g.fallbackReason;
                    return false;
                }
                g.inited = true;
                cl_int st;
                cl_platform_id plat;
                if (clGetPlatformIDs(1, &plat, nullptr) != CL_SUCCESS) {
                    err = g.fallbackReason = "no OpenCL platform";
                    return false;
                }
                cl_device_id dev;
                st = clGetDeviceIDs(plat, CL_DEVICE_TYPE_GPU, 1, &dev, nullptr);
                if (st != CL_SUCCESS) st = clGetDeviceIDs(plat, CL_DEVICE_TYPE_ALL, 1, &dev, nullptr);
                if (st != CL_SUCCESS) {
                    err = g.fallbackReason = "no OpenCL device";
                    return false;
                }
                cl_int cerr;
                cl_context ctx = clCreateContext(nullptr, 1, &dev, nullptr, nullptr, &cerr);
                if (cerr != CL_SUCCESS) {
                    err = g.fallbackReason = "clCreateContext failed";
                    return false;
                }
#if defined(CL_VERSION_2_0)
                cl_command_queue q = clCreateCommandQueueWithProperties(ctx, dev, 0, &cerr);
#else
                cl_command_queue q = clCreateCommandQueue(ctx, dev, 0, &cerr);
#endif
                if (cerr != CL_SUCCESS) {
                    clReleaseContext(ctx);
                    err = g.fallbackReason = "clCreateCommandQueue failed";
                    return false;
                }
                cl_program prog = clCreateProgramWithSource(ctx, 1, &kPrimaryKernel, nullptr, &cerr);
                if (cerr != CL_SUCCESS) {
                    clReleaseCommandQueue(q); clReleaseContext(ctx);
                    err = g.fallbackReason = "clCreateProgramWithSource failed";
                    return false;
                }
                cerr = clBuildProgram(prog, 1, &dev, "-cl-mad-enable", nullptr, nullptr);
                if (cerr != CL_SUCCESS) {
                    size_t len = 0;
                    clGetProgramBuildInfo(prog, dev, CL_PROGRAM_BUILD_LOG, 0, nullptr, &len);
                    std::vector<char> log(len + 1, 0);
                    if (len > 0) clGetProgramBuildInfo(prog, dev, CL_PROGRAM_BUILD_LOG, len, log.data(), nullptr);
                    err = log.data();
                    g.fallbackReason = err.empty() ? "clBuildProgram failed" : err;
                    if (err.empty()) err = g.fallbackReason;
                    clReleaseProgram(prog); clReleaseCommandQueue(q); clReleaseContext(ctx);
                    return false;
                }
                cl_kernel ker = clCreateKernel(prog, "primary_rays", &cerr);
                if (cerr != CL_SUCCESS) {
                    clReleaseProgram(prog); clReleaseCommandQueue(q); clReleaseContext(ctx);
                    err = g.fallbackReason = "clCreateKernel failed";
                    return false;
                }
                g.ctx = ctx; g.queue = q; g.program = prog; g.kernel = ker; g.ok = true;
                return true;
#else
                g.inited = true;
                err = g.fallbackReason = "OpenCL not available";
                return false;
#endif
            }
            static void PathTraceGpuRelease(PathTraceGpu& g) {
#ifdef OPENCL_INCLUDED
                if (g.kernel) clReleaseKernel((cl_kernel)g.kernel);
                if (g.program) clReleaseProgram((cl_program)g.program);
                if (g.queue) clReleaseCommandQueue((cl_command_queue)g.queue);
                if (g.triBuf) clReleaseMemObject((cl_mem)g.triBuf);
                if (g.nodeBuf) clReleaseMemObject((cl_mem)g.nodeBuf);
                if (g.orderBuf) clReleaseMemObject((cl_mem)g.orderBuf);
                if (g.ctx) clReleaseContext((cl_context)g.ctx);
#endif
                g = PathTraceGpu();
            }
            static PathTraceGpu& PathTraceGpuCache() {
                static PathTraceGpu cache;
                return cache;
            }

            // ================== GPU primary ray integration ==================
            static void PathTraceGpuPackRays(const std::vector<Ray>& rays, std::vector<float>& out) {
                out.resize(rays.size() * 6);
                for (size_t i = 0; i < rays.size(); ++i) {
                    out[i * 6 + 0] = (float)rays[i].o.x;
                    out[i * 6 + 1] = (float)rays[i].o.y;
                    out[i * 6 + 2] = (float)rays[i].o.z;
                    out[i * 6 + 3] = (float)rays[i].d.x;
                    out[i * 6 + 4] = (float)rays[i].d.y;
                    out[i * 6 + 5] = (float)rays[i].d.z;
                }
            }
            static void PathTraceGpuPackTris(const std::vector<Tri>& tris, std::vector<float>& out) {
                out.resize(tris.size() * 9);
                for (size_t i = 0; i < tris.size(); ++i) {
                    const Tri& t = tris[i];
                    out[i * 9 + 0] = (float)t.v0.x; out[i * 9 + 1] = (float)t.v0.y; out[i * 9 + 2] = (float)t.v0.z;
                    out[i * 9 + 3] = (float)t.v1.x; out[i * 9 + 4] = (float)t.v1.y; out[i * 9 + 5] = (float)t.v1.z;
                    out[i * 9 + 6] = (float)t.v2.x; out[i * 9 + 7] = (float)t.v2.y; out[i * 9 + 8] = (float)t.v2.z;
                }
            }
            static void PathTraceGpuPackBvh(const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                std::vector<float>& nodeOut, std::vector<float>& orderOut) {
                nodeOut.resize(nodes.size() * 10);
                for (size_t i = 0; i < nodes.size(); ++i) {
                    const BVHNode& n = nodes[i];
                    float* p = &nodeOut[i * 10];
                    p[0] = (float)n.box.mn.x; p[1] = (float)n.box.mn.y; p[2] = (float)n.box.mn.z;
                    p[3] = (float)n.box.mx.x; p[4] = (float)n.box.mx.y; p[5] = (float)n.box.mx.z;
                    const bool leaf = (n.left < 0);
                    p[6] = (float)n.left;
                    p[7] = (float)n.right;
                    p[8] = leaf ? (float)n.start : -1.0f;
                    p[9] = leaf ? (float)(n.end - n.start) : 0.0f;
                }
                orderOut.resize(order.size());
                for (size_t i = 0; i < order.size(); ++i) orderOut[i] = (float)order[i];
            }
#ifdef OPENCL_INCLUDED
            static bool PathTraceGpuWriteBuf(cl_context ctx, cl_command_queue q, void*& buf, size_t& cap,
                const void* src, size_t bytes, std::string& err) {
                if (bytes == 0) { err = "empty buffer"; return false; }
                if (buf == nullptr || cap < bytes) {
                    if (buf) { clReleaseMemObject((cl_mem)buf); buf = nullptr; }
                    cap = 0;
                    cl_int st;
                    cl_mem m = clCreateBuffer(ctx, CL_MEM_READ_ONLY, bytes, nullptr, &st);
                    if (st != CL_SUCCESS) { err = "clCreateBuffer failed"; return false; }
                    buf = (void*)m; cap = bytes;
                }
                if (clEnqueueWriteBuffer(q, (cl_mem)buf, CL_TRUE, 0, bytes, src, 0, nullptr, nullptr) != CL_SUCCESS) {
                    err = "clEnqueueWriteBuffer failed"; return false;
                }
                return true;
            }
#endif
            static bool PathTraceGpuUploadScene(PathTraceGpu& g, const std::vector<Tri>& tris,
                const std::vector<BVHNode>& nodes, const std::vector<int>& order, std::string& err) {
#ifdef OPENCL_INCLUDED
                if (!g.ok || !g.ctx || !g.queue || !g.kernel) { err = "GPU not initialized"; return false; }
                if (tris.empty() || nodes.empty() || order.empty()) { err = "empty scene for GPU"; return false; }
                std::vector<float> triBuf, nodeBuf, orderBuf;
                PathTraceGpuPackTris(tris, triBuf);
                PathTraceGpuPackBvh(nodes, order, nodeBuf, orderBuf);
                cl_context ctx = (cl_context)g.ctx;
                cl_command_queue q = (cl_command_queue)g.queue;
                if (!PathTraceGpuWriteBuf(ctx, q, g.triBuf, g.triCap, triBuf.data(), triBuf.size() * sizeof(float), err)) return false;
                if (!PathTraceGpuWriteBuf(ctx, q, g.nodeBuf, g.nodeCap, nodeBuf.data(), nodeBuf.size() * sizeof(float), err)) return false;
                if (!PathTraceGpuWriteBuf(ctx, q, g.orderBuf, g.orderCap, orderBuf.data(), orderBuf.size() * sizeof(float), err)) return false;
                g.triCount = (int)tris.size();
                g.orderCount = (int)order.size();
                return true;
#else
                (void)g; (void)tris; (void)nodes; (void)order;
                err = "OpenCL not available"; return false;
#endif
            }
            static bool PathTraceGpuPrimary(PathTraceGpu& g, const std::vector<Ray>& rays,
                std::vector<float>& outHit, std::string& err) {
#ifdef OPENCL_INCLUDED
                if (!g.ok || !g.ctx || !g.queue || !g.kernel) { err = "GPU not initialized"; return false; }
                if (!g.triBuf || !g.nodeBuf || !g.orderBuf) { err = "GPU scene not uploaded"; return false; }
                const size_t n = rays.size();
                if (n == 0) { err = "empty rays"; return false; }
                std::vector<float> rayBuf;
                PathTraceGpuPackRays(rays, rayBuf);
                cl_int st;
                cl_context ctx = (cl_context)g.ctx;
                cl_command_queue q = (cl_command_queue)g.queue;
                cl_kernel ker = (cl_kernel)g.kernel;
                cl_mem r = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                    rayBuf.size() * sizeof(float), rayBuf.data(), &st);
                if (st != CL_SUCCESS) { err = "clCreateBuffer rays failed"; return false; }
                outHit.assign(n * 4, 0.0f);
                cl_mem o = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, n * 4 * sizeof(float), nullptr, &st);
                if (st != CL_SUCCESS) { clReleaseMemObject(r); err = "clCreateBuffer out failed"; return false; }
                int in = (int)n, im = g.triCount;
                cl_mem triM = (cl_mem)g.triBuf, nodeM = (cl_mem)g.nodeBuf, ordM = (cl_mem)g.orderBuf;
                clSetKernelArg(ker, 0, sizeof(cl_mem), &r);
                clSetKernelArg(ker, 1, sizeof(cl_mem), &triM);
                clSetKernelArg(ker, 2, sizeof(cl_mem), &nodeM);
                clSetKernelArg(ker, 3, sizeof(cl_mem), &ordM);
                clSetKernelArg(ker, 4, sizeof(int), &in);
                clSetKernelArg(ker, 5, sizeof(int), &im);
                clSetKernelArg(ker, 6, sizeof(cl_mem), &o);
                size_t gws = n;
                st = clEnqueueNDRangeKernel(q, ker, 1, nullptr, &gws, nullptr, 0, nullptr, nullptr);
                if (st != CL_SUCCESS) { clReleaseMemObject(r); clReleaseMemObject(o); err = "clEnqueueNDRangeKernel failed"; return false; }
                clFinish(q);
                st = clEnqueueReadBuffer(q, o, CL_TRUE, 0, n * 4 * sizeof(float), outHit.data(), 0, nullptr, nullptr);
                if (st != CL_SUCCESS) { clReleaseMemObject(r); clReleaseMemObject(o); err = "clEnqueueReadBuffer failed"; return false; }
                clReleaseMemObject(r); clReleaseMemObject(o);
                return true;
#else
                (void)g; (void)rays; (void)outHit;
                err = "OpenCL not available"; return false;
#endif
            }
            // Double recheck: both the hits and the misses reported by the GPU must agree with the CPU double result
            static void PathTraceGpuVerifyPrimary(const SceneData::Scene& scene, const std::vector<Tri>& tris,
                const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                const std::vector<BVHNode>& primNodes, const std::vector<int>& primOrder,
                const Ray& ray, int gpuTriId, Real gpuT, Real pixelSolidAngle,
                const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ProConfig& cfg, Hit& outHit, bool& consistent) {
                consistent = false;
                outHit = Hit();
                if (gpuTriId < 0) {
                    Hit th;
                    if (IntersectBVHR(ray, tris, nodes, order, th)) return;
                    Hit ph;
                    if (IntersectPrimBVHR(ray, scene, ray.time, primNodes, primOrder, ph)) {
                        return;
                    }
                    consistent = true;
                    return;
                }
                if (gpuTriId >= (int)tris.size()) return;
                const Tri& tri = tris[gpuTriId];
                Vec3R a, b, c;
                TriVertsAt(tri, ray.time, a, b, c);
                double dt, du, dv;
                if (!RayTriIntersectD(FromR(ray.o), FromR(ray.d), FromR(a), FromR(b), FromR(c),
                    (double)ray.tMin, (double)ray.tMax, dt, du, dv)) return;
                const Real rel = std::fabs((Real)dt - gpuT) / std::max((Real)dt, (Real)1e-12);
                if (rel > (Real)1e-3) return;
                const Real w0 = (Real)(1.0 - du - dv), w1 = (Real)du, w2 = (Real)dv;
                const Vec3R Ph = Add(ray.o, Mul(ray.d, (Real)dt));
                const Vec3R Ng = Normalize(Cross(Sub(b, a), Sub(c, a)));
                if (TriOpacityHairR(scene, tri, w0, w1, w2, (Real)dt, pixelSolidAngle,
                    faceCfg, faceData, cfg, Ph, Ng) < (Real)0.5) return;
                Hit ph;
                if (IntersectPrimBVHR(ray, scene, ray.time, primNodes, primOrder, ph)) {
                    if (ph.hit && ph.t < (Real)dt - (Real)1e-5) return;
                }
                Real rt; Vec3R rp, rn;
                if (!RayTriIntersectR(ray, tri, rt, rp, rn)) return;
                outHit.hit = true; outHit.t = (Real)dt; outHit.p = rp; outHit.n = rn;
                outHit.triId = gpuTriId; outHit.type = 0; outHit.idx = gpuTriId;
                consistent = true;
            }
        }
    }
}
#pragma warning(pop)
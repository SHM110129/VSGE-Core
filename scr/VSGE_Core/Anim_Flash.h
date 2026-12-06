#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "Anim_Pro.h"

// Phase B: Anim_Flash -- float precision plus AVX2 SIMD skinning (real-time path).
// Sampling and matrix math reuse the double reference implementation in Anim_Pro (not a bottleneck, and it guarantees the 1e-5 tolerance);
// the main skinning loop uses float plus AVX2 8-lane, falling back to scalar code and reporting why when AVX2 is unavailable.
namespace Mathematics_and_Physics {
    namespace AnimInfo {
        namespace SD = Mathematics_and_Physics::SceneData;

        /// Flash sampling: reuses the double reference implementation (sampling is scalar logic, not a bottleneck).
        /// @param skel Target skeleton
        /// @param clip Animation clip (seconds)
        /// @param time Sample time in seconds
        /// @param loop Whether to loop
        /// @param out Output Pose
        /// @param err Error message
        /// @return true on success
        static bool SamplePoseFlash(const SD::Skeleton& skel, const SD::AnimClip& clip,
            double time, bool loop, SD::Pose& out, std::string& err) {
            return SamplePose(skel, clip, time, loop, out, err);
        }

        /// Flash matrix computation: reuses the double reference implementation (keeps matrix precision and preserves the 1e-5 tolerance).
        /// @param skel Skeleton
        /// @param pose Local TRS
        /// @param outGlobal Output global matrices
        /// @param outSkin Output skinning matrices
        /// @param err Error message
        /// @return true on success
        static bool ComputeSkinMatricesFlash(const SD::Skeleton& skel, const SD::Pose& pose,
            std::vector<SD::Mat4>& outGlobal, std::vector<SD::Mat4>& outSkin, std::string& err) {
            return ComputeSkinMatrices(skel, pose, outGlobal, outSkin, err);
        }

#if defined(__AVX2__)
        /// Horizontally reduces the low 4 float lanes of a __m256.
        /// @param v Input vector
        /// @return Sum of the low 4 lanes
        static inline float AnimHSumLo(__m256 v) {
            const __m128 low = _mm256_castps256_ps128(v);
            __m128 s = _mm_hadd_ps(low, low);
            s = _mm_hadd_ps(s, s);
            return _mm_cvtss_f32(s);
        }
        /// Horizontally reduces the high 4 float lanes of a __m256.
        /// @param v Input vector
        /// @return Sum of the high 4 lanes
        static inline float AnimHSumHi(__m256 v) {
            const __m128 high = _mm256_extractf128_ps(v, 1);
            __m128 s = _mm_hadd_ps(high, high);
            s = _mm_hadd_ps(s, s);
            return _mm_cvtss_f32(s);
        }
#endif

        /// Flash skinning: float plus AVX2 SIMD; the output matches Anim_Pro::SkinMesh per component within 1e-5 tolerance.
        /// Normals use only the upper-left 3x3 rotation/scale block of the skinning matrix (no translation); with non-uniform scale the result is approximate and a warning is written to err.
        /// @param skel Skeleton
        /// @param mesh Skinned mesh
        /// @param skinMats Skinning matrices (size == bones.size())
        /// @param outPos Output skinned vertices
        /// @param outNrm Output skinned normals (stays empty when mesh.normals is empty)
        /// @param err Error message (including the backend and the non-uniform scale warning)
        /// @return true on success
        static bool SkinMeshFlash(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, std::vector<SD::Vec3>& outPos,
            std::vector<SD::Vec3>& outNrm, std::string& err) {
            if (skinMats.size() != skel.bones.size()) { err = "skin matrix count mismatch"; return false; }
            std::vector<uint8_t> slotToBone;
            if (!SD::AnimResolveSkinJointIndices(skel, mesh, slotToBone, err)) return false;
            const size_t vn = mesh.vertices.size();
            if (mesh.skin.size() != vn) { err = "skin size mismatch with vertices"; return false; }

            // Convert the skinning matrices to float (contiguous in memory, SIMD friendly)
            std::vector<float> skinF(skel.bones.size() * 16);
            for (size_t b = 0; b < skel.bones.size(); ++b)
                for (int k = 0; k < 16; ++k) skinF[b * 16 + (size_t)k] = (float)skinMats[b].v[k];

            outPos.resize(vn);
            outNrm.clear();
            const bool hasNormals = mesh.normals.size() == vn;
            if (hasNormals) outNrm.resize(vn);

#if defined(__AVX2__)
            // AVX2 path: 4 weights per vertex, and the matrix-vector product computes 2 dot products (8 lanes) per __m256
            for (size_t i = 0; i < vn; ++i) {
                const SD::SkinVertex& sv = mesh.skin[i];
                const float vx = (float)mesh.vertices[i].x;
                const float vy = (float)mesh.vertices[i].y;
                const float vz = (float)mesh.vertices[i].z;
                const __m256 v8 = _mm256_setr_ps(vx, vy, vz, 1.0f, vx, vy, vz, 1.0f);
                float ax = 0.0f, ay = 0.0f, az = 0.0f;
                for (int k = 0; k < 4; ++k) {
                    const uint8_t w = sv.inf[k].weight;
                    if (w == 0) continue;
                    const float* M = &skinF[(size_t)slotToBone[sv.inf[k].joint] * 16];
                    const float wf = (float)w / 255.0f;
                    const __m256 m8 = _mm256_setr_ps(M[0], M[4], M[8], M[12], M[1], M[5], M[9], M[13]);
                    const __m256 prod = _mm256_mul_ps(m8, v8);
                    const float px = AnimHSumLo(prod);
                    const float py = AnimHSumHi(prod);
                    const __m256 m8b = _mm256_setr_ps(M[2], M[6], M[10], M[14], M[3], M[7], M[11], M[15]);
                    const __m256 prod2 = _mm256_mul_ps(m8b, v8);
                    const float pz = AnimHSumLo(prod2);
                    const float pw = AnimHSumHi(prod2);
                    const float invW = (std::fabs(pw) > 1e-12f) ? (1.0f / pw) : 1.0f;
                    ax += wf * px * invW; ay += wf * py * invW; az += wf * pz * invW;
                }
                outPos[i] = SD::Vec3((double)ax, (double)ay, (double)az);
            }
#else
            // Scalar fallback (no AVX2), reporting the reason
            err = "Flash skinning scalar fallback (no AVX2)";
            for (size_t i = 0; i < vn; ++i) {
                const SD::SkinVertex& sv = mesh.skin[i];
                const float vx = (float)mesh.vertices[i].x;
                const float vy = (float)mesh.vertices[i].y;
                const float vz = (float)mesh.vertices[i].z;
                float ax = 0.0f, ay = 0.0f, az = 0.0f;
                for (int k = 0; k < 4; ++k) {
                    const uint8_t w = sv.inf[k].weight;
                    if (w == 0) continue;
                    const float* M = &skinF[(size_t)slotToBone[sv.inf[k].joint] * 16];
                    const float wf = (float)w / 255.0f;
                    const float px = M[0] * vx + M[4] * vy + M[8] * vz + M[12];
                    const float py = M[1] * vx + M[5] * vy + M[9] * vz + M[13];
                    const float pz = M[2] * vx + M[6] * vy + M[10] * vz + M[14];
                    const float pw = M[3] * vx + M[7] * vy + M[11] * vz + M[15];
                    const float invW = (std::fabs(pw) > 1e-12f) ? (1.0f / pw) : 1.0f;
                    ax += wf * px * invW; ay += wf * py * invW; az += wf * pz * invW;
                }
                outPos[i] = SD::Vec3((double)ax, (double)ay, (double)az);
            }
#endif

            // Normal skinning (upper-left 3x3 rotation/scale block, scalar; normals are not a bottleneck)
            if (hasNormals) {
                for (size_t i = 0; i < vn; ++i) {
                    const SD::SkinVertex& sv = mesh.skin[i];
                    const float nx = (float)mesh.normals[i].x;
                    const float ny = (float)mesh.normals[i].y;
                    const float nz = (float)mesh.normals[i].z;
                    float ax = 0.0f, ay = 0.0f, az = 0.0f;
                    for (int k = 0; k < 4; ++k) {
                        const uint8_t w = sv.inf[k].weight;
                        if (w == 0) continue;
                        const float* M = &skinF[(size_t)slotToBone[sv.inf[k].joint] * 16];
                        const float wf = (float)w / 255.0f;
                        ax += wf * (M[0] * nx + M[4] * ny + M[8] * nz);
                        ay += wf * (M[1] * nx + M[5] * ny + M[9] * nz);
                        az += wf * (M[2] * nx + M[6] * ny + M[10] * nz);
                    }
                    const float l = std::sqrt(ax * ax + ay * ay + az * az);
                    outNrm[i] = (l > 1e-12f) ? SD::Vec3((double)(ax / l), (double)(ay / l), (double)(az / l))
                        : SD::Vec3(0.0, 0.0, 1.0);
                }
            }

            bool nonUniform = false;
            for (const auto& b : skel.bones) {
                if (std::fabs(b.scale.x - 1.0) > 1e-9 || std::fabs(b.scale.y - 1.0) > 1e-9 ||
                    std::fabs(b.scale.z - 1.0) > 1e-9) { nonUniform = true; break; }
            }
            if (nonUniform && hasNormals) {
                if (!err.empty()) err += "; ";
                err += "non-uniform scale normal approximation";
            }
            return true;
        }

        // ---------------- Start of Phase E: GPU skinning decision and automatic fallback ----------------

        static constexpr int kFlashGpuSkinMaxBones = 128;

        /// GPU skinning availability decision: gpuEnabled (runtime switch) plus gpuAvailable (OpenCL library/device) plus bone count <= 128.
        /// Returning true means the GPU skinning kernel may be used afterwards; otherwise reason is filled in and the CPU path runs.
        static bool CanUseGpuSkinning(const SD::Skeleton& skel, bool gpuEnabled, bool gpuAvailable, std::string& reason) {
            if (!gpuEnabled) { reason = "GPU skinning disabled by runtime switch"; return false; }
            if (!gpuAvailable) { reason = "OpenCL not available"; return false; }
            if ((int)skel.bones.size() > kFlashGpuSkinMaxBones) {
                reason = "skeleton bones " + std::to_string(skel.bones.size()) + " > "
                    + std::to_string(kFlashGpuSkinMaxBones) + " (CPU fallback)";
                return false;
            }
            reason.clear();
            return true;
        }

        // ---------------- Phase E: GPU skinning kernel (up to 128 bones) ----------------

        struct FlashSkinGpu {
            void* platform;
            void* device;
            void* context;
            void* queue;
            void* program;
            void* kernel;
            size_t maxWG;
            std::string deviceName;
            bool ok;
            FlashSkinGpu() : platform(nullptr), device(nullptr), context(nullptr), queue(nullptr),
                program(nullptr), kernel(nullptr), maxWG(256), ok(false) {
            }
        };

        static const char* kSkinKernel = R"CLC(
__kernel void skin_vertices(
    __global const float* pos,
    __global const float* nrm,
    __global const uint*  inf,
    __global const uchar* slotToBone,
    __global const float* mats,
    int hasNormals,
    __global float* outPos,
    __global float* outNrm)
{
    int i = get_global_id(0);
    float px = pos[i*3], py = pos[i*3+1], pz = pos[i*3+2];
    float ax = 0.0f, ay = 0.0f, az = 0.0f;
    for (int k = 0; k < 4; ++k) {
        uint p = inf[i*4+k];
        uint w = (p >> 8) & 0xffu;
        if (w == 0u) continue;
        uint slot = p & 0xffu;
        uint bone = (uint)slotToBone[slot];
        const __global float* m = &mats[bone*16];
        float wf = (float)w / 255.0f;
        float qx = m[0]*px + m[4]*py + m[8]*pz + m[12];
        float qy = m[1]*px + m[5]*py + m[9]*pz + m[13];
        float qz = m[2]*px + m[6]*py + m[10]*pz + m[14];
        float qw = m[3]*px + m[7]*py + m[11]*pz + m[15];
        float iw = (fabs(qw) > 1e-12f) ? (1.0f/qw) : 1.0f;
        ax += wf*qx*iw; ay += wf*qy*iw; az += wf*qz*iw;
    }
    outPos[i*3] = ax; outPos[i*3+1] = ay; outPos[i*3+2] = az;
    if (hasNormals) {
        float nx = nrm[i*3], ny = nrm[i*3+1], nz = nrm[i*3+2];
        float bx = 0.0f, by = 0.0f, bz = 0.0f;
        for (int k = 0; k < 4; ++k) {
            uint p = inf[i*4+k];
            uint w = (p >> 8) & 0xffu;
            if (w == 0u) continue;
            uint slot = p & 0xffu;
            uint bone = (uint)slotToBone[slot];
            const __global float* m = &mats[bone*16];
            float wf = (float)w / 255.0f;
            bx += wf*(m[0]*nx + m[4]*ny + m[8]*nz);
            by += wf*(m[1]*nx + m[5]*ny + m[9]*nz);
            bz += wf*(m[2]*nx + m[6]*ny + m[10]*nz);
        }
        float l = sqrt(bx*bx + by*by + bz*bz);
        if (l > 1e-12f) { bx/=l; by/=l; bz/=l; } else { bx=0.0f; by=0.0f; bz=1.0f; }
        outNrm[i*3]=bx; outNrm[i*3+1]=by; outNrm[i*3+2]=bz;
    }
}
)CLC";

        static bool FlashSkinGpuInit(FlashSkinGpu& g, std::string& err) {
#ifdef OPENCL_INCLUDED
            cl_int st;
            cl_platform_id plat;
            st = clGetPlatformIDs(1, &plat, nullptr);
            if (st != CL_SUCCESS) { err = "no OpenCL platform"; return false; }
            g.platform = (void*)plat;
            cl_device_id dev;
            st = clGetDeviceIDs(plat, CL_DEVICE_TYPE_GPU, 1, &dev, nullptr);
            if (st != CL_SUCCESS) st = clGetDeviceIDs(plat, CL_DEVICE_TYPE_ALL, 1, &dev, nullptr);
            if (st != CL_SUCCESS) { err = "no OpenCL device"; return false; }
            g.device = (void*)dev;
            size_t wg = 0;
            clGetDeviceInfo(dev, CL_DEVICE_MAX_WORK_GROUP_SIZE, sizeof(wg), &wg, nullptr);
            g.maxWG = (wg > 0) ? wg : 256;
            char name[128] = { 0 };
            clGetDeviceInfo(dev, CL_DEVICE_NAME, sizeof(name), name, nullptr);
            g.deviceName = name;
            cl_int cerr;
            cl_context ctx = clCreateContext(nullptr, 1, &dev, nullptr, nullptr, &cerr);
            if (cerr != CL_SUCCESS) { err = "clCreateContext failed"; return false; }
            g.context = (void*)ctx;
#if defined(CL_VERSION_2_0)
            cl_command_queue q = clCreateCommandQueueWithProperties(ctx, dev, 0, &cerr);
#else
            cl_command_queue q = clCreateCommandQueue(ctx, dev, 0, &cerr);
#endif
            if (cerr != CL_SUCCESS) { clReleaseContext(ctx); err = "clCreateCommandQueue failed"; return false; }
            g.queue = (void*)q;
            cl_program prog = clCreateProgramWithSource(ctx, 1, &kSkinKernel, nullptr, &cerr);
            if (cerr != CL_SUCCESS) { clReleaseCommandQueue(q); clReleaseContext(ctx); err = "clCreateProgramWithSource failed"; return false; }
            cerr = clBuildProgram(prog, 1, &dev, "-cl-fast-relaxed-math", nullptr, nullptr);
            if (cerr != CL_SUCCESS) {
                size_t len = 0;
                clGetProgramBuildInfo(prog, dev, CL_PROGRAM_BUILD_LOG, 0, nullptr, &len);
                std::vector<char> log(len + 1);
                clGetProgramBuildInfo(prog, dev, CL_PROGRAM_BUILD_LOG, len, log.data(), nullptr);
                err = log.data();
                clReleaseProgram(prog); clReleaseCommandQueue(q); clReleaseContext(ctx);
                return false;
            }
            g.program = (void*)prog;
            cl_kernel ker = clCreateKernel(prog, "skin_vertices", &cerr);
            if (cerr != CL_SUCCESS) { clReleaseProgram(prog); clReleaseCommandQueue(q); clReleaseContext(ctx); err = "clCreateKernel failed"; return false; }
            g.kernel = (void*)ker;
            g.ok = true;
            return true;
#else
            (void)g;
            err = "OpenCL not available in this build";
            return false;
#endif
        }

        static void FlashSkinGpuRelease(FlashSkinGpu& g) {
#ifdef OPENCL_INCLUDED
            if (g.kernel) clReleaseKernel((cl_kernel)g.kernel);
            if (g.program) clReleaseProgram((cl_program)g.program);
            if (g.queue) clReleaseCommandQueue((cl_command_queue)g.queue);
            if (g.context) clReleaseContext((cl_context)g.context);
#endif
            g.platform = g.device = g.context = g.queue = g.program = g.kernel = nullptr;
            g.ok = false;
        }

        /// GPU skinning: uploads vertices/normals/influences/slot mapping/skinning matrices, runs the skin_vertices kernel and reads the result back.
        /// Returns false on failure (the caller falls back to the CPU); on success outPos/outNrm already hold float-precision results.
        static bool SkinMeshGpu(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, std::vector<SD::Vec3>& outPos,
            std::vector<SD::Vec3>& outNrm, std::string& err) {
#ifdef OPENCL_INCLUDED
            if (skel.bones.size() > (size_t)kFlashGpuSkinMaxBones) {
                err = "skeleton bones > " + std::to_string(kFlashGpuSkinMaxBones);
                return false;
            }
            std::vector<uint8_t> slotToBone;
            if (!SD::AnimResolveSkinJointIndices(skel, mesh, slotToBone, err)) return false;
            const size_t vn = mesh.vertices.size();
            if (vn == 0) { err = "empty mesh"; return false; }
            if (mesh.skin.size() != vn) { err = "skin size mismatch with vertices"; return false; }
            if (skinMats.size() != skel.bones.size()) { err = "skin matrix count mismatch"; return false; }
            const bool hasNormals = mesh.normals.size() == vn;

            FlashSkinGpu g;
            if (!FlashSkinGpuInit(g, err)) return false;

            std::vector<float> posF(vn * 3);
            std::vector<float> nrmF(vn * 3, 0.0f);
            std::vector<uint32_t> infF(vn * 4, 0u);
            std::vector<float> matsF(skel.bones.size() * 16);
            for (size_t i = 0; i < vn; ++i) {
                posF[i * 3] = (float)mesh.vertices[i].x;
                posF[i * 3 + 1] = (float)mesh.vertices[i].y;
                posF[i * 3 + 2] = (float)mesh.vertices[i].z;
                if (hasNormals) {
                    nrmF[i * 3] = (float)mesh.normals[i].x;
                    nrmF[i * 3 + 1] = (float)mesh.normals[i].y;
                    nrmF[i * 3 + 2] = (float)mesh.normals[i].z;
                }
                for (int k = 0; k < 4; ++k) {
                    const SD::SkinInfluence& si = mesh.skin[i].inf[k];
                    infF[i * 4 + (size_t)k] = (uint32_t)si.joint | ((uint32_t)si.weight << 8);
                }
            }
            for (size_t b = 0; b < skel.bones.size(); ++b)
                for (int k = 0; k < 16; ++k) matsF[b * 16 + (size_t)k] = (float)skinMats[b].v[k];

            cl_int st;
            cl_context ctx = (cl_context)g.context;
            cl_command_queue q = (cl_command_queue)g.queue;
            cl_kernel ker = (cl_kernel)g.kernel;
            cl_mem bPos = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, posF.size() * sizeof(float), posF.data(), &st);
            if (st != CL_SUCCESS) { FlashSkinGpuRelease(g); err = "clCreateBuffer pos failed"; return false; }
            cl_mem bNrm = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, nrmF.size() * sizeof(float), nrmF.data(), &st);
            if (st != CL_SUCCESS) { clReleaseMemObject(bPos); FlashSkinGpuRelease(g); err = "clCreateBuffer nrm failed"; return false; }
            cl_mem bInf = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, infF.size() * sizeof(uint32_t), infF.data(), &st);
            if (st != CL_SUCCESS) { clReleaseMemObject(bPos); clReleaseMemObject(bNrm); FlashSkinGpuRelease(g); err = "clCreateBuffer inf failed"; return false; }
            cl_mem bSlot = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, slotToBone.size(), slotToBone.data(), &st);
            if (st != CL_SUCCESS) { clReleaseMemObject(bPos); clReleaseMemObject(bNrm); clReleaseMemObject(bInf); FlashSkinGpuRelease(g); err = "clCreateBuffer slot failed"; return false; }
            cl_mem bMats = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, matsF.size() * sizeof(float), matsF.data(), &st);
            if (st != CL_SUCCESS) { clReleaseMemObject(bPos); clReleaseMemObject(bNrm); clReleaseMemObject(bInf); clReleaseMemObject(bSlot); FlashSkinGpuRelease(g); err = "clCreateBuffer mats failed"; return false; }
            cl_mem bOutPos = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, posF.size() * sizeof(float), nullptr, &st);
            if (st != CL_SUCCESS) { clReleaseMemObject(bPos); clReleaseMemObject(bNrm); clReleaseMemObject(bInf); clReleaseMemObject(bSlot); clReleaseMemObject(bMats); FlashSkinGpuRelease(g); err = "clCreateBuffer outPos failed"; return false; }
            cl_mem bOutNrm = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, nrmF.size() * sizeof(float), nullptr, &st);
            if (st != CL_SUCCESS) { clReleaseMemObject(bPos); clReleaseMemObject(bNrm); clReleaseMemObject(bInf); clReleaseMemObject(bSlot); clReleaseMemObject(bMats); clReleaseMemObject(bOutPos); FlashSkinGpuRelease(g); err = "clCreateBuffer outNrm failed"; return false; }

            int hasN = hasNormals ? 1 : 0;
            clSetKernelArg(ker, 0, sizeof(cl_mem), &bPos);
            clSetKernelArg(ker, 1, sizeof(cl_mem), &bNrm);
            clSetKernelArg(ker, 2, sizeof(cl_mem), &bInf);
            clSetKernelArg(ker, 3, sizeof(cl_mem), &bSlot);
            clSetKernelArg(ker, 4, sizeof(cl_mem), &bMats);
            clSetKernelArg(ker, 5, sizeof(int), &hasN);
            clSetKernelArg(ker, 6, sizeof(cl_mem), &bOutPos);
            clSetKernelArg(ker, 7, sizeof(cl_mem), &bOutNrm);

            size_t gws = vn;
            st = clEnqueueNDRangeKernel(q, ker, 1, nullptr, &gws, nullptr, 0, nullptr, nullptr);
            if (st != CL_SUCCESS) {
                clReleaseMemObject(bPos); clReleaseMemObject(bNrm); clReleaseMemObject(bInf);
                clReleaseMemObject(bSlot); clReleaseMemObject(bMats); clReleaseMemObject(bOutPos);
                clReleaseMemObject(bOutNrm); FlashSkinGpuRelease(g);
                err = "clEnqueueNDRangeKernel failed"; return false;
            }
            clFinish(q);

            std::vector<float> outPosF(vn * 3), outNrmF(vn * 3, 0.0f);
            st = clEnqueueReadBuffer(q, bOutPos, CL_TRUE, 0, outPosF.size() * sizeof(float), outPosF.data(), 0, nullptr, nullptr);
            if (st == CL_SUCCESS) st = clEnqueueReadBuffer(q, bOutNrm, CL_TRUE, 0, outNrmF.size() * sizeof(float), outNrmF.data(), 0, nullptr, nullptr);
            clReleaseMemObject(bPos); clReleaseMemObject(bNrm); clReleaseMemObject(bInf);
            clReleaseMemObject(bSlot); clReleaseMemObject(bMats); clReleaseMemObject(bOutPos);
            clReleaseMemObject(bOutNrm); FlashSkinGpuRelease(g);
            if (st != CL_SUCCESS) { err = "clEnqueueReadBuffer failed"; return false; }

            outPos.resize(vn);
            outNrm.clear();
            if (hasNormals) outNrm.resize(vn);
            for (size_t i = 0; i < vn; ++i) {
                outPos[i] = SD::Vec3((double)outPosF[i * 3], (double)outPosF[i * 3 + 1], (double)outPosF[i * 3 + 2]);
                if (hasNormals)
                    outNrm[i] = SD::Vec3((double)outNrmF[i * 3], (double)outNrmF[i * 3 + 1], (double)outNrmF[i * 3 + 2]);
            }
            return true;
#else
            (void)skel; (void)mesh; (void)skinMats; (void)outPos; (void)outNrm;
            err = "OpenCL not available";
            return false;
#endif
        }

        /// Automatic skinning entry point: when the GPU is usable (runtime switch plus OpenCL plus <= 128 bones) the GPU kernel runs;
        /// when the GPU fails or the conditions are not met it falls back to the CPU (SkinMeshFlash) and records the reason in err.
        static bool SkinMeshAuto(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, bool gpuEnabled, bool gpuAvailable,
            std::vector<SD::Vec3>& outPos, std::vector<SD::Vec3>& outNrm, std::string& err) {
            std::string gpuReason;
            if (CanUseGpuSkinning(skel, gpuEnabled, gpuAvailable, gpuReason)) {
                std::string gpuErr;
                if (SkinMeshGpu(skel, mesh, skinMats, outPos, outNrm, gpuErr)) {
                    err.clear();
                    return true;
                }
                gpuReason = "GPU skinning failed: " + gpuErr + "; CPU fallback";
            }
            std::string skinErr;
            const bool ok = SkinMeshFlash(skel, mesh, skinMats, outPos, outNrm, skinErr);
            if (!gpuReason.empty() && skinErr.empty()) err = gpuReason;
            else err = skinErr;
            return ok;
        }

        // ---------------- Phase E: Flash real-time character pipeline (GPU skinning plus result cache) ----------------

        struct FlashSkinCache {
            uint64_t key;
            bool valid;
            std::vector<SD::Vec3> pos;
            std::vector<SD::Vec3> nrm;
            FlashSkinCache() : key(0), valid(false) {}
        };

        static uint64_t AnimFnv1a(const uint8_t* p, size_t n, uint64_t h) {
            for (size_t i = 0; i < n; ++i) { h ^= (uint64_t)p[i]; h *= 1099511628211ULL; }
            return h;
        }

        /// Skinning cache key: FNV-1a hash over (characterId, poseOverride flag, quantized time of each clip, quantized gait time, quantized morph weights).
        /// Times are quantized to timeQuant seconds so that a looping animation hits the cache at the same phase (for example an idle breathing loop).
        static uint64_t SkinCacheKey(const SD::CharacterAssetPack& pack, const SD::SkinnedInstance& inst,
            double gaitTime, double timeQuant, bool useDqs = false) {
            (void)pack;
            uint64_t h = 1469598103934665603ULL;
            auto feed = [&](const void* d, size_t n) { h = AnimFnv1a((const uint8_t*)d, n, h); };
            const int cid = inst.characterId;
            feed(&cid, sizeof(cid));
            const int overrideFlag = inst.poseOverride ? 1 : 0;
            feed(&overrideFlag, sizeof(overrideFlag));
            const int dqsFlag = useDqs ? 1 : 0;
            feed(&dqsFlag, sizeof(dqsFlag));
            const double q = std::max(timeQuant, 1e-6);
            for (const auto& r : inst.animState.clips) {
                const int64_t tq = (int64_t)std::llround(r.time / q);
                const size_t cl = r.clipId.size();
                feed(&cl, sizeof(cl));
                feed(r.clipId.data(), cl);
                feed(&tq, sizeof(tq));
            }
            const int64_t gq = (int64_t)std::llround(gaitTime / q);
            feed(&gq, sizeof(gq));
            for (double w : inst.morphWeights) {
                const int64_t wq = (int64_t)std::llround(w * 65536.0);
                feed(&wq, sizeof(wq));
            }
            return h;
        }

        /// Cached skinning: on a cache key hit the result is reused directly; on a miss the GPU is preferred (SkinMeshAuto) and the cache is written.
        static bool SkinMeshCachedFlash(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, bool gpuEnabled, bool gpuAvailable,
            uint64_t key, FlashSkinCache& cache, std::vector<SD::Vec3>& outPos,
            std::vector<SD::Vec3>& outNrm, std::string& err) {
            if (cache.valid && cache.key == key) {
                outPos = cache.pos;
                outNrm = cache.nrm;
                err.clear();
                return true;
            }
            if (!SkinMeshAuto(skel, mesh, skinMats, gpuEnabled, gpuAvailable, outPos, outNrm, err)) return false;
            cache.key = key;
            cache.pos = outPos;
            cache.nrm = outNrm;
            cache.valid = true;
            return true;
        }

        /// Flash real-time character pipeline: reuses the Anim_Pro evaluation (sampling/blending/gait/IK/morph/matrices),
        /// skins through SkinMeshAuto (GPU first, CPU fallback on failure) and assembles the result into a DynamicObject.
        static bool UpdateSkinnedInstanceFlash(const SD::CharacterAssetPack& pack,
            const SD::SkinnedInstance& inst, const std::vector<SD::IkTarget>* ikTargets,
            double gaitTime, bool gpuEnabled, bool gpuAvailable,
            SD::DynamicObject& out, std::string& err, bool useDqs = false) {
            if (inst.characterId < 0 || inst.characterId >= (int)pack.characters.size()) {
                err = "characterId out of range";
                return false;
            }
            const SD::CharacterDefinition& cd = pack.characters[(size_t)inst.characterId];
            const SD::Skeleton* skel = FindSkeleton(pack, cd);
            if (!skel) { err = "skeleton not resolved ('" + cd.skeletonRef + "')"; return false; }
            const SD::SkinnedMesh* mesh = FindMesh(pack, cd);
            if (!mesh) { err = "mesh not resolved ('" + cd.meshRef + "')"; return false; }
            const SD::IkConfig* ik = FindIkConfig(pack, cd.ikConfigId);
            const SD::GaitConfig* gait = FindGaitConfig(pack, cd.gaitConfigId);

            SD::Pose pose;
            if (!EvaluatePose(*skel, pack.animClips, inst.animState, inst.poseOverride,
                ik, ikTargets, gait, gaitTime, pose, err)) {
                return false;
            }

            SD::SkinnedMesh morphed;
            const SD::SkinnedMesh* meshToSkin = mesh;
            if (!inst.morphWeights.empty() && !mesh->morphs.empty()) {
                if (!ApplyMorph(*mesh, inst.morphWeights, morphed, err)) return false;
                meshToSkin = &morphed;
            }

            std::vector<SD::Mat4> g, skin;
            if (!ComputeSkinMatrices(*skel, pose, g, skin, err)) return false;

            std::vector<SD::Vec3> skinnedPos, skinnedNrm;
            if (useDqs) {
                // DQS is a rigid approximation, so it takes the CPU blended skinning path (the GPU kernel does not support DQS yet)
                if (!SkinMeshHybrid(*skel, *meshToSkin, skin, skinnedPos, skinnedNrm, err)) return false;
                if (!err.empty()) err = "DQS path: " + err;
            }
            else {
                if (!SkinMeshAuto(*skel, *meshToSkin, skin, gpuEnabled, gpuAvailable,
                    skinnedPos, skinnedNrm, err)) return false;
            }

            out = SD::DynamicObject();
            out.vertices = std::move(skinnedPos);
            out.normals = std::move(skinnedNrm);   // Smooth normals are handed to the renderer with the vertices (otherwise flat shading would result)
            out.indices = meshToSkin->triangles;
            out.uvs = meshToSkin->uvs;
            out.materialId = meshToSkin->materialId;
            out.position = inst.position;
            out.rotation = inst.rotation;
            out.scale = inst.scale;
            out.rigid = false;
            return true;
        }

        /// Flash real-time character pipeline with a skinning cache: a cache key hit reuses the skinned result and skips the repeated work outside sampling and skinning.
        static bool UpdateSkinnedInstanceFlashCached(const SD::CharacterAssetPack& pack,
            const SD::SkinnedInstance& inst, const std::vector<SD::IkTarget>* ikTargets,
            double gaitTime, bool gpuEnabled, bool gpuAvailable, double timeQuant,
            bool useDqs, FlashSkinCache& cache, SD::DynamicObject& out, std::string& err) {
            const uint64_t key = SkinCacheKey(pack, inst, gaitTime, timeQuant, useDqs);
            if (cache.valid && cache.key == key) {
                out.vertices = cache.pos;
                out.normals = cache.nrm;   // A cache hit still has to restore the normals
                out.uvs.clear();
                out.indices.clear();
                // Even on a cache hit the mesh and character still have to be resolved to assemble indices/uvs/materialId (asset-level, not skinning)
                if (inst.characterId < 0 || inst.characterId >= (int)pack.characters.size()) {
                    err = "characterId out of range"; return false;
                }
                const SD::CharacterDefinition& cd = pack.characters[(size_t)inst.characterId];
                const SD::SkinnedMesh* mesh = FindMesh(pack, cd);
                if (!mesh) { err = "mesh not resolved"; return false; }
                out.indices = mesh->triangles;
                out.uvs = mesh->uvs;
                out.materialId = mesh->materialId;
                out.position = inst.position;
                out.rotation = inst.rotation;
                out.scale = inst.scale;
                out.rigid = false;
                err.clear();
                return true;
            }

            if (!UpdateSkinnedInstanceFlash(pack, inst, ikTargets, gaitTime, gpuEnabled, gpuAvailable,
                out, err, useDqs))
                return false;
            cache.key = key;
            cache.pos = out.vertices;
            cache.nrm = out.normals;    // Cache the normals so later hits can reuse them
            cache.valid = true;
            return true;
        }

        // ---------------- Phase E wrap-up: DQS selection plus skinning LOD ----------------

        /// Skinning selection: useDqs = true takes SkinMeshHybrid (CPU), otherwise SkinMeshFlash (fast CPU path).
        static bool SkinMeshSelectable(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, bool useDqs,
            std::vector<SD::Vec3>& outPos, std::vector<SD::Vec3>& outNrm, std::string& err) {
            if (useDqs) return SkinMeshHybrid(skel, mesh, skinMats, outPos, outNrm, err);
            return SkinMeshFlash(skel, mesh, skinMats, outPos, outNrm, err);
        }

        struct SkinLodCfg {
            double weldDistance;   // Vertex welding threshold (meters, model local space); <= 0 = no LOD is generated
            SkinLodCfg() : weldDistance(0.0) {}
        };

        /// Skinning LOD: welds vertices in model local space by weldDistance (3x3x3 neighbourhood hash).
        /// Each cluster accumulates skin weights (keeps the top 4 and renormalizes) and averages normals and UVs; indices are remapped and degenerate triangles dropped.
        /// The output jointNames/dqsMask/morphs/materialId match the source.
        static bool BuildSkinLodMesh(const SD::SkinnedMesh& src, double weldDistance,
            SD::SkinnedMesh& out, std::string& err) {
            if (weldDistance <= 0.0 || src.vertices.size() < 3) { out = src; return true; }
            const double cell = std::max(weldDistance, 1e-6);
            const bool hasN = src.normals.size() == src.vertices.size();
            const bool hasUV = src.uvs.size() == src.vertices.size();
            const bool hasSkin = src.skin.size() == src.vertices.size();

            std::unordered_map<long long, int> cellRep;
            std::vector<SD::Vec3> verts;
            std::vector<SD::Vec3> accN;
            std::vector<SD::TexCoord> accUV;
            std::vector<int> accCnt;
            std::vector<std::map<int, double>> wAcc;
            std::vector<int> remap(src.vertices.size(), -1);

            auto cellKey = [&](int cx, int cy, int cz) {
                return ((long long)cx * 73856093) ^ ((long long)cy * 19349663) ^ ((long long)cz * 83492791);
                };
            auto findNear = [&](const SD::Vec3& p, double maxD2, int& bestIdx) {
                int cx = (int)std::floor(p.x / cell), cy = (int)std::floor(p.y / cell), cz = (int)std::floor(p.z / cell);
                double best = maxD2;
                bestIdx = -1;
                for (int dx = -1; dx <= 1; ++dx)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dz = -1; dz <= 1; ++dz) {
                            auto it = cellRep.find(cellKey(cx + dx, cy + dy, cz + dz));
                            if (it == cellRep.end()) continue;
                            const int idx = it->second;
                            const double d = LenSq(Sub(verts[(size_t)idx], p));
                            if (d < best) { best = d; bestIdx = idx; }
                        }
                };

            for (size_t i = 0; i < src.vertices.size(); ++i) {
                const SD::Vec3& p = src.vertices[i];
                int bestIdx = -1;
                findNear(p, weldDistance * weldDistance + 1e-18, bestIdx);
                int oi;
                if (bestIdx >= 0) {
                    oi = bestIdx;
                }
                else {
                    oi = (int)verts.size();
                    verts.push_back(p);
                    accN.push_back(hasN ? src.normals[i] : SD::Vec3(0.0, 0.0, 1.0));
                    accUV.push_back(hasUV ? src.uvs[i] : SD::TexCoord(0.0, 0.0));
                    accCnt.push_back(0);
                    wAcc.push_back(std::map<int, double>());
                    const int cx = (int)std::floor(p.x / cell), cy = (int)std::floor(p.y / cell), cz = (int)std::floor(p.z / cell);
                    cellRep[cellKey(cx, cy, cz)] = oi;
                }
                remap[i] = oi;
                if (hasN) accN[(size_t)oi] = Add(accN[(size_t)oi], src.normals[i]);
                if (hasUV) {
                    accUV[(size_t)oi].u += src.uvs[i].u;
                    accUV[(size_t)oi].v += src.uvs[i].v;
                }
                if (hasSkin) {
                    for (int k = 0; k < 4; ++k) {
                        const SD::SkinInfluence& si = src.skin[i].inf[k];
                        if (si.weight == 0) continue;
                        wAcc[(size_t)oi][(int)si.joint] += (double)si.weight / 255.0;
                    }
                }
                accCnt[(size_t)oi]++;
            }

            out = SD::SkinnedMesh();
            out.name = src.name + "_lod";
            out.materialId = src.materialId;
            out.jointNames = src.jointNames;
            out.dqsMask = src.dqsMask;
            out.morphs = src.morphs;
            out.vertices = std::move(verts);
            const size_t nv = out.vertices.size();
            if (hasN) {
                out.normals.resize(nv);
                for (size_t i = 0; i < nv; ++i) {
                    const double c = (double)accCnt[i];
                    const SD::Vec3 n(accN[i].x / c, accN[i].y / c, accN[i].z / c);
                    const double l = Len(n);
                    out.normals[i] = (l > 1e-12) ? Normalize(n) : SD::Vec3(0.0, 0.0, 1.0);
                }
            }
            if (hasUV) {
                out.uvs.resize(nv);
                for (size_t i = 0; i < nv; ++i) {
                    const double c = (double)accCnt[i];
                    out.uvs[i] = SD::TexCoord(accUV[i].u / c, accUV[i].v / c);
                }
            }
            if (hasSkin) {
                out.skin.resize(nv);
                for (size_t i = 0; i < nv; ++i) {
                    std::vector<std::pair<double, int>> sorted;
                    for (const auto& kv : wAcc[i]) sorted.emplace_back(kv.second, kv.first);
                    std::sort(sorted.begin(), sorted.end(),
                        [](const auto& a, const auto& b) { return a.first > b.first; });
                    if (sorted.size() > 4) sorted.resize(4);
                    std::vector<double> ws; std::vector<int> js;
                    ws.reserve(sorted.size()); js.reserve(sorted.size());
                    for (const auto& s : sorted) { ws.push_back(s.first); js.push_back(s.second); }
                    if (!SD::AnimPackWeights(ws, js, (int)i, out.skin[i], err)) return false;
                }
            }
            out.triangles.reserve(src.triangles.size());
            for (const auto& t : src.triangles) {
                const int a = remap[(size_t)t.a], b = remap[(size_t)t.b], c = remap[(size_t)t.c];
                if (a == b || b == c || a == c) continue;   // Drop degenerate triangles
                out.triangles.push_back(SD::Int3(a, b, c));
            }
            if (out.triangles.empty()) { err = "LOD mesh has no valid triangles"; return false; }
            return true;
        }

        /// LOD selection: picks the LOD level from the screen-projected radius (in pixels) of the character bounding sphere.
        /// screenRadiusPx < threshold -> LOD1 (welded low-poly), otherwise LOD0 (full precision).
        static int PickSkinLodLevel(const SD::Vec3& worldPos, double worldRadius,
            const SD::Camera& cam, int H, double thresholdPx) {
            const double dist = Len(Sub(worldPos, cam.position));
            if (dist < 1e-6 || H <= 0) return 0;
            const double tanHalf = std::tan(SD::Deg2Rad(cam.fov * 0.5));
            const double screenH = 2.0 * tanHalf * dist;
            const double screenRadiusPx = (worldRadius / screenH) * (double)H;
            return (screenRadiusPx < thresholdPx) ? 1 : 0;
        }
    }
}
#pragma once
#include "BasicHeaders.h"
#include "Render_Raster_Type.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- GPU rasterization (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
// Covers: texture downsampling, tile binning, OpenCL kernels, and GPU init/release/rasterization.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            using FlashOptCfg = Mathematics_and_Physics::Config::RenderRasterOpt;
            using FlashStats = RasterStats;

            // -------------------------------------------------------------
            // Builds a uniformly downsampled copy for the GPU: box filtering (area average) preserves energy and avoids aliasing.
            // Only a copy is produced; the SceneData::Texture2D source data and the project data model are never modified.
            static void DownsampleTexture2D(const SceneData::Texture2D& src, int maxDim,
                SceneData::Texture2D& dst) {
                const int ch = (src.channels > 0) ? src.channels : 3;
                dst.width = src.width;
                dst.height = src.height;
                dst.channels = ch;
                dst.data.clear();
                dst.mips.clear();
                if (src.width <= 0 || src.height <= 0 || src.data.empty()) return;

                int tw = src.width, th = src.height;
                if (maxDim > 0) {
                    // Halve repeatedly until the long edge fits the limit, keeping the aspect ratio (avoids distortion from non-integer factors)
                    while (tw > maxDim || th > maxDim) {
                        tw = std::max(1, tw / 2);
                        th = std::max(1, th / 2);
                    }
                }
                dst.width = tw;
                dst.height = th;
                if (tw == src.width && th == src.height) {
                    dst.data = src.data;   // No downscale needed: reuse directly
                    return;
                }
                dst.data.assign((size_t)tw * th * ch, 0);
                for (int y = 0; y < th; ++y) {
                    const int sy0 = (int)((long long)y * src.height / th);
                    const int sy1 = std::max(sy0 + 1, (int)((long long)(y + 1) * src.height / th));
                    for (int x = 0; x < tw; ++x) {
                        const int sx0 = (int)((long long)x * src.width / tw);
                        const int sx1 = std::max(sx0 + 1, (int)((long long)(x + 1) * src.width / tw));
                        for (int c = 0; c < ch; ++c) {
                            int sum = 0, n = 0;
                            for (int sy = sy0; sy < sy1 && sy < src.height; ++sy) {
                                const unsigned char* row = &src.data[(size_t)sy * src.width * ch];
                                for (int sx = sx0; sx < sx1 && sx < src.width; ++sx) {
                                    sum += (int)row[(size_t)sx * ch + c];
                                    ++n;
                                }
                            }
                            dst.data[((size_t)y * tw + x) * ch + c] =
                                (unsigned char)(n > 0 ? (sum + n / 2) / n : 0);
                        }
                    }
                }
            }

            // -------------------------------------------------------------
            static void BuildTileBins(const std::vector<TriOut>& tris, int W, int H, int tileW, int tileH,
                int& nTilesX, int& nTilesY,
                std::vector<int>& binStart, std::vector<int>& binTri) {
                nTilesX = (W + tileW - 1) / tileW;
                nTilesY = (H + tileH - 1) / tileH;
                int nTiles = nTilesX * nTilesY;
                std::vector<std::vector<int>> bins(nTiles);
                for (int i = 0; i < (int)tris.size(); ++i) {
                    if (!tris[i].valid || tris[i].count < 3) continue;
                    float minX = std::min(std::min(tris[i].v[0].x, tris[i].v[1].x), tris[i].v[2].x);
                    float maxX = std::max(std::max(tris[i].v[0].x, tris[i].v[1].x), tris[i].v[2].x);
                    float minY = std::min(std::min(tris[i].v[0].y, tris[i].v[1].y), tris[i].v[2].y);
                    float maxY = std::max(std::max(tris[i].v[0].y, tris[i].v[1].y), tris[i].v[2].y);
                    // Add the 4th vertex of the quad to the bounds, otherwise the second completed triangle would fall outside the registered tiles
                    for (int k = 3; k < tris[i].count; ++k) {
                        minX = std::min(minX, tris[i].v[k].x);
                        maxX = std::max(maxX, tris[i].v[k].x);
                        minY = std::min(minY, tris[i].v[k].y);
                        maxY = std::max(maxY, tris[i].v[k].y);
                    }
                    int tx0 = std::max(0, std::min(nTilesX - 1, (int)std::floor(minX) / tileW));
                    int ty0 = std::max(0, std::min(nTilesY - 1, (int)std::floor(minY) / tileH));
                    int tx1 = std::max(0, std::min(nTilesX - 1, (int)std::ceil(maxX) / tileW));
                    int ty1 = std::max(0, std::min(nTilesY - 1, (int)std::ceil(maxY) / tileH));
                    for (int ty = ty0; ty <= ty1; ++ty)
                        for (int tx = tx0; tx <= tx1; ++tx)
                            bins[ty * nTilesX + tx].push_back(i);
                }
                binStart.resize(nTiles + 1);
                size_t total = 0;
                binStart[0] = 0;
                for (int t = 0; t < nTiles; ++t) {
                    total += bins[t].size();
                    binStart[t + 1] = (int)total;
                }
                binTri.resize(total);
                size_t k = 0;
                for (int t = 0; t < nTiles; ++t)
                    for (int id : bins[t]) binTri[k++] = id;
            }

            // -------------------------------------------------------------
            // OpenCL kernel: supports an albedo texture (bilinear), opacity alpha test and shadow PCF
            static const char* kRasterKernel = R"CLC(
inline float tex_bilinear(__global const uchar* tex, int W, int H, int ch, float u, float v, int comp) {
    u = u - floor(u);
    v = v - floor(v);
    float fx = u * (float)W - 0.5f;
    float fy = v * (float)H - 0.5f;
    int x0 = (int)floor(fx);
    int y0 = (int)floor(fy);
    int x1 = x0 + 1;
    int y1 = y0 + 1;
    x0 = clamp(x0, 0, W - 1); x1 = clamp(x1, 0, W - 1);
    y0 = clamp(y0, 0, H - 1); y1 = clamp(y1, 0, H - 1);
    float tx = fx - floor(fx);
    float ty = fy - floor(fy);
    float p00 = (float)tex[(y0 * W + x0) * ch + comp];
    float p10 = (float)tex[(y0 * W + x1) * ch + comp];
    float p01 = (float)tex[(y1 * W + x0) * ch + comp];
    float p11 = (float)tex[(y1 * W + x1) * ch + comp];
    float top = mix(p00, p10, tx);
    float bot = mix(p01, p11, tx);
    return mix(top, bot, ty) / 255.0f;
}

inline float sample_shadow(__global const float* sm, int SW, int SH,
    float u, float v, float sd, float bias, int pcf) {
    u = clamp(u, 0.0f, 1.0f);
    v = clamp(v, 0.0f, 1.0f);
    int cx = (int)(u * (float)SW);
    int cy = (int)(v * (float)SH);
    cx = clamp(cx, 0, SW - 1);
    cy = clamp(cy, 0, SH - 1);
    float lit = (sd <= sm[cy * SW + cx] + bias) ? 1.0f : 0.0f;
    if (!pcf) return lit;
    float sum = 0.0f;
    int n = 0;
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx) {
            int xx = cx + dx, yy = cy + dy;
            if (xx < 0 || xx >= SW || yy < 0 || yy >= SH) continue;
            sum += (sd <= sm[yy * SW + xx] + bias) ? 1.0f : 0.0f;
            n++;
        }
    return (n > 0) ? sum / (float)n : 1.0f;
}

// Mip trilinear sampling: with useMip = 0 it degrades to bilinear sampling of the base level
inline float tex_sample_a(__global const uchar* base, int bw, int bh, int ch,
    __global const uchar* mipPool, __global const int* mipInfo, int levels, int useMip,
    float u, float v, float lod, int comp)
{
    if (!useMip || levels <= 1 || mipPool == 0) return tex_bilinear(base, bw, bh, ch, u, v, comp);
    int l0 = clamp((int)floor(lod), 0, levels - 1);
    int l1 = min(l0 + 1, levels - 1);
    float f = lod - floor(lod);
    float s0 = tex_bilinear(mipPool + mipInfo[l0 * 3 + 0], mipInfo[l0 * 3 + 1], mipInfo[l0 * 3 + 2], ch, u, v, comp);
    float s1 = tex_bilinear(mipPool + mipInfo[l1 * 3 + 0], mipInfo[l1 * 3 + 1], mipInfo[l1 * 3 + 2], ch, u, v, comp);
    return mix(s0, s1, f);
}

inline float edge(float ax, float ay, float bx, float by, float px, float py) {
    return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
}

__kernel void raster_tiles(
    __global const float* tri,
    __global const int* binStart,
    __global const int* binTri,
    int nTilesX, int nTilesY, int tileW, int tileH,
    int W, int H,
    float bgR, float bgG, float bgB,
    __global const uchar* texA, int texAW, int texAH, int texACh,
    __global const uchar* texAMip, __global const int* texAMipInfo, int texAMipLevels, int texAMipUseMip,
    __global const uchar* texO, int texOW, int texOH, int texOCh,
    __global const float* shadowMap, int shadowW, int shadowH,
    float shadowBias, int shadowPcf,
    __global float* cr, __global float* cg, __global float* cb,
    __global float* depth)
{
    int tile = get_group_id(0);
    int tx = tile % nTilesX;
    int ty = tile / nTilesX;
    int x0 = tx * tileW;
    int y0 = ty * tileH;
    int li = get_local_id(0);
    int lx = li % tileW;
    int ly = li / tileW;
    int px = x0 + lx;
    int py = y0 + ly;

    __local float lz[1024];
    __local float lr[1024];
    __local float lg[1024];
    __local float lb[1024];

    bool in = (px < W) && (py < H);
    if (in) { lz[li] = 1e30f; lr[li] = bgR; lg[li] = bgG; lb[li] = bgB; }

    float cxp = (float)px + 0.5f;
    float cyp = (float)py + 0.5f;

    for (int t = binStart[tile]; t < binStart[tile + 1]; ++t) {
        int id = binTri[t];
        const __global float* tv = tri + id * 79;

        float ax = tv[0], ay = tv[1], az = tv[2];
        float bx = tv[25], by = tv[26], bz = tv[27];
        float cx = tv[50], cy = tv[51], cz = tv[52];

        if (!in) continue;
        float area = edge(bx, by, cx, cy, ax, ay);
        if (fabs(area) < 1e-12f) continue;
        float wA = edge(bx, by, cx, cy, cxp, cyp) / area;
        float wB = edge(cx, cy, ax, ay, cxp, cyp) / area;
        float wC = edge(ax, ay, bx, by, cxp, cyp) / area;
        if (wA < 0.0f || wB < 0.0f || wC < 0.0f) continue;

        float invZA = 1.0f / az;
        float invZB = 1.0f / bz;
        float invZC = 1.0f / cz;
        float invW = wA * invZA + wB * invZB + wC * invZC;
        if (invW <= 1e-30f) continue;
        float z = 1.0f / invW;
        if (z >= lz[li]) continue;

        float texId = tv[75];
        float opTex = tv[76];
        float shadowOn = tv[77];
        float aoTexId = tv[78];
        float emTexId = tv[79];
        float aoU = tv[80];

        // opacity alpha test
        if (opTex >= 0.0f) {
            float ou = (wA * tv[20] * invZA + wB * tv[45] * invZB + wC * tv[70] * invZC) / invW;
            float ov = (wA * tv[21] * invZA + wB * tv[46] * invZB + wC * tv[71] * invZC) / invW;
            int comp = (texOCh >= 4) ? 3 : 0;
            float alpha = tex_bilinear(texO, texOW, texOH, texOCh, ou, ov, comp);
            if (alpha < 0.5f) continue;
        }

        float sh = 1.0f;
        if (shadowOn > 0.5f) {
            float su = (wA * tv[22] * invZA + wB * tv[47] * invZB + wC * tv[72] * invZC) / invW;
            float sv = (wA * tv[23] * invZA + wB * tv[48] * invZB + wC * tv[73] * invZC) / invW;
            float sd = (wA * tv[24] * invZA + wB * tv[49] * invZB + wC * tv[74] * invZC) / invW;
            sh = sample_shadow(shadowMap, shadowW, shadowH, su, sv, sd, shadowBias, shadowPcf);
        }

        float er = wA * tv[3] + wB * tv[28] + wC * tv[53];
        float eg = wA * tv[4] + wB * tv[29] + wC * tv[54];
        float eb = wA * tv[5] + wB * tv[30] + wC * tv[55];
        float ar = wA * tv[6] + wB * tv[31] + wC * tv[56];
        float ag = wA * tv[7] + wB * tv[32] + wC * tv[57];
        float ab = wA * tv[8] + wB * tv[33] + wC * tv[58];
        float br = wA * tv[9] + wB * tv[34] + wC * tv[59];
        float bg = wA * tv[10] + wB * tv[35] + wC * tv[60];
        float bb = wA * tv[11] + wB * tv[36] + wC * tv[61];
        float dr = wA * tv[12] + wB * tv[37] + wC * tv[62];
        float dg = wA * tv[13] + wB * tv[38] + wC * tv[63];
        float db = wA * tv[14] + wB * tv[39] + wC * tv[64];
        float srr = wA * tv[15] + wB * tv[40] + wC * tv[65];
        float srg = wA * tv[16] + wB * tv[41] + wC * tv[66];
        float srb = wA * tv[17] + wB * tv[42] + wC * tv[67];

        float texR = 1.0f, texG = 1.0f, texB = 1.0f;
        float texU = 0.0f, texV = 0.0f;
        if (texId >= 0.0f || aoTexId >= 0.0f || emTexId >= 0.0f) {
            texU = (wA * tv[18] * invZA + wB * tv[43] * invZB + wC * tv[68] * invZC) / invW;
            texV = (wA * tv[19] * invZA + wB * tv[44] * invZB + wC * tv[69] * invZC) / invW;
        }
        if (texId >= 0.0f) {
            texR = tex_bilinear(texA, texAW, texAH, texACh, texU, texV, 0);
            texG = tex_bilinear(texA, texAW, texAH, texACh, texU, texV, 1);
            texB = tex_bilinear(texA, texAW, texAH, texACh, texU, texV, 2);
        }
        float aoEff = aoU;
        if (aoTexId >= 0.0f)
            aoEff = tex_bilinear(texA, texAW, texAH, texACh, texU, texV, 0);
        float emR = 1.0f, emG = 1.0f, emB = 1.0f;
        if (emTexId >= 0.0f) {
            emR = tex_bilinear(texA, texAW, texAH, texACh, texU, texV, 0);
            emG = tex_bilinear(texA, texAW, texAH, texACh, texU, texV, 1);
            emB = tex_bilinear(texA, texAW, texAH, texACh, texU, texV, 2);
        }

        lz[li] = z;
        lr[li] = clamp(er + (ar * texR) * (br + dr * sh) + srr * sh, 0.0f, 1.0f);
        lg[li] = clamp(eg + (ag * texG) * (bg + dg * sh) + srg * sh, 0.0f, 1.0f);
        lb[li] = clamp(eb + (ab * texB) * (bb + db * sh) + srb * sh, 0.0f, 1.0f);
    }

    barrier(CLK_LOCAL_MEM_FENCE);

    if (in) {
        int idx = py * W + px;
        depth[idx] = lz[li];
        cr[idx] = lr[li];
        cg[idx] = lg[li];
        cb[idx] = lb[li];
    }
}
)CLC";

            static bool RasterGpuInit(RasterGpu& g, std::string& err) {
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
                cl_program prog = clCreateProgramWithSource(ctx, 1, &kRasterKernel, nullptr, &cerr);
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
                cl_kernel ker = clCreateKernel(prog, "raster_tiles", &cerr);
                if (cerr != CL_SUCCESS) {
                    clReleaseProgram(prog); clReleaseCommandQueue(q); clReleaseContext(ctx);
                    err = "clCreateKernel failed";
                    return false;
                }
                g.kernel = (void*)ker;
                g.ok = true;
                return true;
#else
                err = "OpenCL not available in this build";
                return false;
#endif
            }

            static void RasterGpuRelease(RasterGpu& g) {
#ifdef OPENCL_INCLUDED
                if (g.kernel) clReleaseKernel((cl_kernel)g.kernel);
                if (g.program) clReleaseProgram((cl_program)g.program);
                if (g.queue) clReleaseCommandQueue((cl_command_queue)g.queue);
                if (g.context) clReleaseContext((cl_context)g.context);
#endif
                g.platform = g.device = g.context = g.queue = g.program = g.kernel = nullptr;
                g.ok = false;
            }

#ifdef OPENCL_INCLUDED
            // Upload device buffers in batches: a batch larger than chunkBytes is sliced up, reducing transient memory and driver pressure.
            // Returns the number of successfully written batches; -1 means failure.
            static int WriteBufferChunked(cl_command_queue q, cl_mem buf, const void* src,
                size_t bytes, size_t chunkBytes) {
                if (buf == nullptr || src == nullptr || bytes == 0) return 0;
                const size_t chunk = (chunkBytes > 0) ? chunkBytes : bytes;
                const unsigned char* p = (const unsigned char*)src;
                int n = 0;
                for (size_t off = 0; off < bytes; off += chunk) {
                    const size_t len = std::min(chunk, bytes - off);
                    if (clEnqueueWriteBuffer(q, buf, CL_TRUE, off, len, p + off, 0, nullptr, nullptr) != CL_SUCCESS)
                        return -1;
                    ++n;
                }
                return n;
            }
#endif

            static bool RasterGpuRasterize(const RasterGpu& g,
                const std::vector<TriOut>& tris,
                int W, int H,
                const std::vector<SceneData::Texture2D>& textures,
                bool useShadow, const ShadowMap* smp,
                FrameBuffer& fb, DepthBuffer& zb,
                const FlashOptCfg* opt, FlashStats& stats,
                std::string& err) {
#ifdef OPENCL_INCLUDED
                FlashOptCfg optDefault;
                const FlashOptCfg& o = (opt != nullptr) ? *opt : optDefault;
                int tileW, tileH;
                size_t local;
                if (g.maxWG >= 1024) { tileW = 32; tileH = 32; local = 1024; }
                else if (g.maxWG >= 256) { tileW = 16; tileH = 16; local = 256; }
                else { tileW = 8; tileH = 8; local = 64; }

                int nTilesX, nTilesY;
                std::vector<int> binStart, binTri;
                const int STRIDE = 90;
                cl_int st;
                std::vector<float> triData;

                // Near-plane clipping produces 4-vertex quads, which must be split into two packed triangles (0,1,2) and (0,2,3)
                bool anyQuad = false;
                for (const auto& t : tris) {
                    if (t.valid && t.count >= 4) { anyQuad = true; break; }
                }

                if (!anyQuad) {
                    // Normal path: one TriOut per triangle (keeps the original BuildTileBins call sequence)
                    BuildTileBins(tris, W, H, tileW, tileH, nTilesX, nTilesY, binStart, binTri);
                    triData.assign(tris.size() * STRIDE, 0.0f);
                    for (size_t i = 0; i < tris.size(); ++i) {
                        if (!tris[i].valid) continue;
                        float* d = &triData[i * STRIDE];
                        for (int k = 0; k < 3; ++k) {
                            const VertexOut& v = tris[i].v[k];
                            float* p = &d[k * 25];
                            p[0] = v.x; p[1] = v.y; p[2] = v.z;
                            p[3] = v.er; p[4] = v.eg; p[5] = v.eb;
                            p[6] = v.ar; p[7] = v.ag; p[8] = v.ab;
                            p[9] = v.br; p[10] = v.bg; p[11] = v.bb;
                            p[12] = v.dr; p[13] = v.dg; p[14] = v.db;
                            p[15] = v.sr; p[16] = v.sg; p[17] = v.sb;
                            p[18] = v.tu; p[19] = v.tv;
                            p[20] = v.ou; p[21] = v.ov;
                            p[22] = v.su; p[23] = v.sv; p[24] = v.sd;
                        }
                        d[75] = (float)tris[i].v[0].texId;
                        d[76] = (float)tris[i].v[0].opTex;
                        d[77] = (useShadow && smp && smp->ready) ? 1.0f : 0.0f;
                        d[78] = (float)tris[i].v[0].aoTex;
                        d[79] = (float)tris[i].v[0].emTex;
                        d[80] = (float)tris[i].v[0].aoU;
                    }
                }
                else {
                    // Clipping path: first expand each TriOut into 1 to 2 packed triangles, then bin by packed index
                    std::vector<int> packSrc, packCorner;
                    packSrc.reserve(tris.size() * 2);
                    packCorner.reserve(tris.size() * 2);
                    for (int i = 0; i < (int)tris.size(); ++i) {
                        if (!tris[i].valid || tris[i].count < 3) continue;
                        packSrc.push_back(i); packCorner.push_back(0);
                        if (tris[i].count >= 4) { packSrc.push_back(i); packCorner.push_back(1); }
                    }
                    const int nPacked = (int)packSrc.size();
                    if (nPacked == 0) { err = "no valid triangles"; return false; }

                    nTilesX = (W + tileW - 1) / tileW;
                    nTilesY = (H + tileH - 1) / tileH;
                    const int nTiles = nTilesX * nTilesY;
                    std::vector<std::vector<int>> bins(nTiles);
                    for (int q = 0; q < nPacked; ++q) {
                        const TriOut& t = tris[packSrc[q]];
                        const int c1 = (packCorner[q] == 0) ? 1 : 2;
                        const int c2 = (packCorner[q] == 0) ? 2 : 3;
                        const float minX = std::min(std::min(t.v[0].x, t.v[c1].x), t.v[c2].x);
                        const float maxX = std::max(std::max(t.v[0].x, t.v[c1].x), t.v[c2].x);
                        const float minY = std::min(std::min(t.v[0].y, t.v[c1].y), t.v[c2].y);
                        const float maxY = std::max(std::max(t.v[0].y, t.v[c1].y), t.v[c2].y);
                        const int tx0 = std::max(0, std::min(nTilesX - 1, (int)std::floor(minX) / tileW));
                        const int ty0 = std::max(0, std::min(nTilesY - 1, (int)std::floor(minY) / tileH));
                        const int tx1 = std::max(0, std::min(nTilesX - 1, (int)std::ceil(maxX) / tileW));
                        const int ty1 = std::max(0, std::min(nTilesY - 1, (int)std::ceil(maxY) / tileH));
                        for (int ty = ty0; ty <= ty1; ++ty)
                            for (int tx = tx0; tx <= tx1; ++tx)
                                bins[ty * nTilesX + tx].push_back(q);
                    }
                    binStart.assign((size_t)nTiles + 1, 0);
                    for (int i = 0; i < nTiles; ++i)
                        binStart[i + 1] = binStart[i] + (int)bins[i].size();
                    binTri.assign((size_t)binStart[nTiles], 0);
                    for (int i = 0; i < nTiles; ++i)
                        for (int k = 0; k < (int)bins[i].size(); ++k)
                            binTri[binStart[i] + k] = bins[i][k];

                    triData.assign((size_t)nPacked * STRIDE, 0.0f);
                    for (int q = 0; q < nPacked; ++q) {
                        const TriOut& t = tris[packSrc[q]];
                        const int ci[3] = { 0, (packCorner[q] == 0) ? 1 : 2, (packCorner[q] == 0) ? 2 : 3 };
                        float* d = &triData[(size_t)q * STRIDE];
                        for (int k = 0; k < 3; ++k) {
                            const VertexOut& v = t.v[ci[k]];
                            float* p = &d[k * 25];
                            p[0] = v.x; p[1] = v.y; p[2] = v.z;
                            p[3] = v.er; p[4] = v.eg; p[5] = v.eb;
                            p[6] = v.ar; p[7] = v.ag; p[8] = v.ab;
                            p[9] = v.br; p[10] = v.bg; p[11] = v.bb;
                            p[12] = v.dr; p[13] = v.dg; p[14] = v.db;
                            p[15] = v.sr; p[16] = v.sg; p[17] = v.sb;
                            p[18] = v.tu; p[19] = v.tv;
                            p[20] = v.ou; p[21] = v.ov;
                            p[22] = v.su; p[23] = v.sv; p[24] = v.sd;
                        }
                        d[75] = (float)t.v[0].texId;
                        d[76] = (float)t.v[0].opTex;
                        d[77] = (useShadow && smp && smp->ready) ? 1.0f : 0.0f;
                    }
                }
                if (binTri.empty()) { err = "no valid triangles"; return false; }

                // Resolve the albedo / opacity textures (the GPU conditions already guarantee at most one of each)
                int albedoTexId = -1, opTexId = -1;
                for (const auto& t : tris) {
                    if (!t.valid) continue;
                    if (t.v[0].texId >= 0) albedoTexId = t.v[0].texId;
                    if (t.v[0].opTex >= 0) opTexId = t.v[0].opTex;
                }
                std::vector<unsigned char> dummyA = { 255, 255, 255 };
                std::vector<unsigned char> dummyO = { 255 };
                const unsigned char* texAPtr = dummyA.data();
                const unsigned char* texOPtr = dummyO.data();
                size_t texASize = 3, texOSize = 1;
                int texAW = 1, texAH = 1, texACh = 3;
                int texOW = 1, texOH = 1, texOCh = 1;
                // Prepare opacity first so that the albedo budget loop can count its bytes as well
                if (opTexId >= 0 && opTexId < (int)textures.size()) {
                    const auto& tex = textures[opTexId];
                    texOPtr = tex.data.data();
                    texOSize = tex.data.size();
                    texOW = tex.width; texOH = tex.height; texOCh = tex.channels;
                }
                // albedo: with hqTexture = false halve repeatedly by budget (rebuilding mips each time)
                // until it fits into gpuTextureBudgetBytes or reaches the 16 px floor; with hqTexture = true it is never shrunk and an over-budget case is reported by the guard below
                std::vector<unsigned char> mipPool;
                std::vector<int> mipInfo;
                SceneData::Texture2D downTex;
                int mipLevels = 1;
                int mipUse = 0;
                if (albedoTexId >= 0 && albedoTexId < (int)textures.size()) {
                    const SceneData::Texture2D& srcTex = textures[albedoTexId];
                    int curMaxDim = o.hqTexture ? 0 : o.textureMaxDim;
                    for (;;) {
                        DownsampleTexture2D(srcTex, curMaxDim, downTex);
                        texAPtr = downTex.data.data();
                        texASize = downTex.data.size();
                        texAW = downTex.width; texAH = downTex.height; texACh = downTex.channels;
                        mipPool.clear();
                        mipInfo.clear();
                        mipLevels = 1;
                        mipUse = 0;
                        if (o.gpuTextureMips && texAW > 0 && texAH > 0) {
                            // Flatten the mip chain into one contiguous buffer: mipInfo holds [offset, w, h] per level
                            SceneData::Texture2D mipped = downTex;
                            SceneData::BuildMips(mipped);
                            mipPool = mipped.data;
                            mipInfo.push_back(0);
                            mipInfo.push_back(mipped.width);
                            mipInfo.push_back(mipped.height);
                            int off = (int)mipped.data.size();
                            for (const auto& m : mipped.mips) {
                                mipInfo.push_back(off);
                                mipInfo.push_back(m.width);
                                mipInfo.push_back(m.height);
                                mipPool.insert(mipPool.end(), m.data.begin(), m.data.end());
                                off += (int)m.data.size();
                            }
                            mipLevels = 1 + (int)mipped.mips.size();
                            mipUse = 1;
                        }
                        if (o.hqTexture) break;   // Lossless quality: keep the original image and let the guard decide whether to fall back
                        const long long need = (long long)texASize + (long long)mipPool.size() + (long long)texOSize;
                        if (need <= (long long)o.gpuTextureBudgetBytes) break;   // Fits the budget
                        if (curMaxDim == 0) curMaxDim = std::max(srcTex.width, srcTex.height) / 2;  // No limit set: start from half the original size
                        else if (curMaxDim <= 16) break;                          // Floor reached, leave it to the guard
                        else curMaxDim /= 2;
                    }
                    if (srcTex.width > 0)
                        stats.texDownscale = (double)downTex.width / (double)srcTex.width;
                }
                // VRAM budget guard: over budget drops the mip chain first, and if that is still not enough it reports an error and falls back to the CPU
                const long long needBytes = (long long)texASize + (long long)mipPool.size() + (long long)texOSize;
                if (needBytes > (long long)o.gpuTextureBudgetBytes) {
                    if (mipUse) { mipUse = 0; mipPool.clear(); mipInfo.clear(); mipLevels = 1; }
                    const long long need2 = (long long)texASize + (long long)texOSize;
                    if (need2 > (long long)o.gpuTextureBudgetBytes) {
                        err = "GPU texture budget exceeded";
                        return false;
                    }
                }
                stats.gpuTexBytes = (long long)texASize + (long long)mipPool.size() + (long long)texOSize;

                // Per-triangle LOD fill-in (d[78]): estimate the texel/pixel ratio from the screen-space gradient of the UVs
                if (mipUse) {
                    for (size_t i = 0; i < tris.size(); ++i) {
                        if (!tris[i].valid) continue;
                        float* d = &triData[i * STRIDE];
                        const VertexOut& v0 = tris[i].v[0];
                        const VertexOut& v1 = tris[i].v[1];
                        const VertexOut& v2 = tris[i].v[2];
                        const float dx1 = v1.x - v0.x, dy1 = v1.y - v0.y;
                        const float dx2 = v2.x - v0.x, dy2 = v2.y - v0.y;
                        const float det = dx1 * dy2 - dx2 * dy1;
                        float lod = 0.0f;
                        if (std::fabs(det) > 1e-6f && v0.texId >= 0) {
                            const float inv = 1.0f / det;
                            const float du1 = v1.tu - v0.tu, dv1 = v1.tv - v0.tv;
                            const float du2 = v2.tu - v0.tu, dv2 = v2.tv - v0.tv;
                            const float dudx = (du1 * dy2 - du2 * dy1) * inv;
                            const float dvdx = (dv1 * dy2 - dv2 * dy1) * inv;
                            const float dudy = (du2 * dx1 - du1 * dx2) * inv;
                            const float dvdy = (dv2 * dx1 - dv1 * dx2) * inv;
                            const float px2 = dudx * dudx * (float)texAW * (float)texAW + dvdx * dvdx * (float)texAH * (float)texAH;
                            const float py2 = dudy * dudy * (float)texAW * (float)texAW + dvdy * dvdy * (float)texAH * (float)texAH;
                            const float rho2 = std::max(1.0f, std::max(px2, py2));
                            lod = 0.5f * std::log2(rho2);
                        }
                        d[78] = std::min(lod, (float)(mipLevels - 1));
                    }
                }

                cl_context ctx = (cl_context)g.context;
                cl_command_queue q = (cl_command_queue)g.queue;
                cl_kernel ker = (cl_kernel)g.kernel;

                cl_mem bufTri = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, triData.size() * 4, triData.data(), &st);
                if (st != CL_SUCCESS) { err = "clCreateBuffer(tri) failed"; return false; }
                cl_mem bufStart = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, binStart.size() * 4, (void*)binStart.data(), &st);
                if (st != CL_SUCCESS) { clReleaseMemObject(bufTri); err = "clCreateBuffer(binStart) failed"; return false; }
                cl_mem bufList = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, binTri.size() * 4, (void*)binTri.data(), &st);
                if (st != CL_SUCCESS) { clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); err = "clCreateBuffer(binTri) failed"; return false; }
                // albedo base level: written in batches (with hqTexture = true, sliced by gpuUploadChunkBytes so large textures never fail as one huge copy)
                cl_mem bufTexA = clCreateBuffer(ctx, CL_MEM_READ_ONLY, texASize, nullptr, &st);
                if (st != CL_SUCCESS) {
                    clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); clReleaseMemObject(bufList);
                    err = "clCreateBuffer(texA) failed"; return false;
                }
                {
                    const int ub = WriteBufferChunked(q, bufTexA, texAPtr, texASize, o.gpuUploadChunkBytes);
                    if (ub < 0) {
                        clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); clReleaseMemObject(bufList);
                        clReleaseMemObject(bufTexA);
                        err = "texA upload failed"; return false;
                    }
                    stats.uploadBatches += ub;
                }
                // Mip chain (optional): flattened pool plus a per-level [offset,w,h] descriptor table
                cl_mem bufTexMip = nullptr;
                cl_mem bufTexInfo = nullptr;
                if (mipUse && !mipPool.empty()) {
                    bufTexMip = clCreateBuffer(ctx, CL_MEM_READ_ONLY, mipPool.size(), nullptr, &st);
                    if (st != CL_SUCCESS) {
                        clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); clReleaseMemObject(bufList);
                        clReleaseMemObject(bufTexA);
                        err = "clCreateBuffer(texMip) failed"; return false;
                    }
                    const int ub = WriteBufferChunked(q, bufTexMip, mipPool.data(), mipPool.size(), o.gpuUploadChunkBytes);
                    if (ub < 0) {
                        clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); clReleaseMemObject(bufList);
                        clReleaseMemObject(bufTexA); clReleaseMemObject(bufTexMip);
                        err = "texMip upload failed"; return false;
                    }
                    stats.uploadBatches += ub;
                    if (!mipInfo.empty()) {
                        bufTexInfo = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                            mipInfo.size() * sizeof(int), (void*)mipInfo.data(), &st);
                        if (st != CL_SUCCESS) {
                            clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); clReleaseMemObject(bufList);
                            clReleaseMemObject(bufTexA); clReleaseMemObject(bufTexMip);
                            err = "clCreateBuffer(texMipInfo) failed"; return false;
                        }
                        stats.uploadBatches += 1;
                    }
                }
                cl_mem bufTexO = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, texOSize, (void*)texOPtr, &st);
                if (st != CL_SUCCESS) {
                    clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); clReleaseMemObject(bufList);
                    clReleaseMemObject(bufTexA);
                    if (bufTexMip) clReleaseMemObject(bufTexMip);
                    if (bufTexInfo) clReleaseMemObject(bufTexInfo);
                    err = "clCreateBuffer(texO) failed"; return false;
                }

                size_t npix = (size_t)W * H;
                cl_mem bufR = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, npix * 4, nullptr, &st);
                cl_mem bufG = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, npix * 4, nullptr, &st);
                cl_mem bufB = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, npix * 4, nullptr, &st);
                cl_mem bufD = clCreateBuffer(ctx, CL_MEM_WRITE_ONLY, npix * 4, nullptr, &st);
                cl_mem bufS = nullptr;
                if (useShadow && smp && smp->ready) {
                    bufS = clCreateBuffer(ctx, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                        smp->depth.z.size() * 4, (void*)smp->depth.z.data(), &st);
                    if (st != CL_SUCCESS) {
                        clReleaseMemObject(bufTri); clReleaseMemObject(bufStart); clReleaseMemObject(bufList);
                        clReleaseMemObject(bufTexA); clReleaseMemObject(bufTexO);
                        clReleaseMemObject(bufR); clReleaseMemObject(bufG); clReleaseMemObject(bufB); clReleaseMemObject(bufD);
                        err = "clCreateBuffer(shadow) failed"; return false;
                    }
                }

                int arg = 0;
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufTri);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufStart);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufList);
                clSetKernelArg(ker, arg++, sizeof(int), &nTilesX);
                clSetKernelArg(ker, arg++, sizeof(int), &nTilesY);
                clSetKernelArg(ker, arg++, sizeof(int), &tileW);
                clSetKernelArg(ker, arg++, sizeof(int), &tileH);
                clSetKernelArg(ker, arg++, sizeof(int), &W);
                clSetKernelArg(ker, arg++, sizeof(int), &H);
                float bgR = 0.03f, bgG = 0.03f, bgB = 0.05f;
                clSetKernelArg(ker, arg++, sizeof(float), &bgR);
                clSetKernelArg(ker, arg++, sizeof(float), &bgG);
                clSetKernelArg(ker, arg++, sizeof(float), &bgB);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufTexA);
                clSetKernelArg(ker, arg++, sizeof(int), &texAW);
                clSetKernelArg(ker, arg++, sizeof(int), &texAH);
                clSetKernelArg(ker, arg++, sizeof(int), &texACh);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufTexMip);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufTexInfo);
                clSetKernelArg(ker, arg++, sizeof(int), &mipLevels);
                clSetKernelArg(ker, arg++, sizeof(int), &mipUse);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufTexO);
                clSetKernelArg(ker, arg++, sizeof(int), &texOW);
                clSetKernelArg(ker, arg++, sizeof(int), &texOH);
                clSetKernelArg(ker, arg++, sizeof(int), &texOCh);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufS);
                int sw = (useShadow && smp && smp->ready) ? smp->depth.width : 1;
                int sh = (useShadow && smp && smp->ready) ? smp->depth.height : 1;
                clSetKernelArg(ker, arg++, sizeof(int), &sw);
                clSetKernelArg(ker, arg++, sizeof(int), &sh);
                float bias = (useShadow) ? 0.001f : 0.0f;
                int pcf = 0;
                clSetKernelArg(ker, arg++, sizeof(float), &bias);
                clSetKernelArg(ker, arg++, sizeof(int), &pcf);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufR);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufG);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufB);
                clSetKernelArg(ker, arg++, sizeof(cl_mem), &bufD);

                size_t global = (size_t)nTilesX * nTilesY * local;
                st = clEnqueueNDRangeKernel(q, ker, 1, nullptr, &global, &local, 0, nullptr, nullptr);
                if (st != CL_SUCCESS) { err = "clEnqueueNDRangeKernel failed"; return false; }

                st = clEnqueueReadBuffer(q, bufR, CL_TRUE, 0, npix * 4, fb.r.data(), 0, nullptr, nullptr);
                st |= clEnqueueReadBuffer(q, bufG, CL_TRUE, 0, npix * 4, fb.g.data(), 0, nullptr, nullptr);
                st |= clEnqueueReadBuffer(q, bufB, CL_TRUE, 0, npix * 4, fb.b.data(), 0, nullptr, nullptr);
                st |= clEnqueueReadBuffer(q, bufD, CL_TRUE, 0, npix * 4, zb.z.data(), 0, nullptr, nullptr);
                if (st != CL_SUCCESS) { err = "clEnqueueReadBuffer failed"; return false; }

                clReleaseMemObject(bufTri);
                clReleaseMemObject(bufStart);
                clReleaseMemObject(bufList);
                clReleaseMemObject(bufTexA);
                clReleaseMemObject(bufTexO);
                if (bufTexMip) clReleaseMemObject(bufTexMip);
                if (bufTexInfo) clReleaseMemObject(bufTexInfo);
                clReleaseMemObject(bufR);
                clReleaseMemObject(bufG);
                clReleaseMemObject(bufB);
                clReleaseMemObject(bufD);
                if (bufS) clReleaseMemObject(bufS);
                return true;
#else
                err = "OpenCL not available in this build";
                return false;
#endif
            }
        }
    }
}
#pragma warning(pop)
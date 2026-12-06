#pragma once
#include "BasicHeaders.h"
#include "Config.h"
#include "Render_Output.h"
#include "Render_Raster.h"
#include "Render_PathTrace.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Unified render entry point: dispatch by RenderBackend at runtime.
// Raster goes through RenderInfo::Raster; PathTrace goes through RenderInfo::PathTrace.
// The top-level facade Render / RenderAndSave produces a uniform RGB8, smoothing out the differences between the two backends.
namespace Mathematics_and_Physics {
    namespace RenderInfo {

        // ---- Backend-level dispatch (used when raw buffers or statistics are needed) ----

        static bool RenderRaster(const SceneData::Scene& scene, int W, int H,
            Raster::FrameBuffer& fb,
            Raster::DepthBuffer& zb,
            Raster::RasterStats& stats,
            const Config::RenderCfg& cfg,
            Raster::RasterGpu* gpu,
            const Config::RenderRasterCel* cel,
            const Config::RenderRasterShadow* shadow,
            const Config::RenderRasterGeom* geom,
            const Config::RenderRasterOpt* opt,
            std::string& err) {
            Raster::RenderFrame(
                scene, W, H, fb, zb, stats, cfg.cullBackfaces, gpu, &err, cel, shadow, geom, opt,
                cfg.faceCfg, cfg.faceData);
            return true;
        }

        static bool RenderPathTrace(const SceneData::Scene& scene, int W, int H,
            const Config::RenderCfg& cfg, size_t memoryLimitBytes,
            PathTrace::Image& img,
            PathTrace::PathTraceStats& stats,
            std::string& err) {
            return PathTrace::Render(scene, W, H, cfg, memoryLimitBytes, img, stats, err);
        }

        // ---- Top-level facade ----

        // Uniform render result: RGB8 (three 8-bit channels), smoothing out the Raster (float) versus PathTrace (double) output differences
        struct RgbImage {
            std::vector<unsigned char> data;
            int width, height;
            RgbImage() : width(0), height(0) {}
        };

        // Unified render entry point: dispatches on cfg.backend and produces RGB8. Nothing is written to disk.
        static bool Render(const SceneData::Scene& scene, int W, int H,
            const Config::RenderCfg& cfg, size_t memoryLimitBytes,
            RgbImage& out, std::string& err) {
            out = RgbImage();
            if (W <= 0 || H <= 0) { err = "invalid resolution"; return false; }

            if (cfg.backend == Config::RenderBackend::Raster) {
                Raster::FrameBuffer fb;
                Raster::DepthBuffer zb;
                Raster::RasterStats stats;
                // The GPU raster object is managed by the caller; the facade currently runs on the CPU (gpu = nullptr).
                // When the GPU is needed, construct RasterGpu in the caller and use the backend-level RenderRaster interface.
                Raster::RenderFrame(scene, W, H, fb, zb, stats, cfg.cullBackfaces,
                    nullptr, &err, &cfg.rasterCel, &cfg.rasterShadow, &cfg.rasterGeom, &cfg.rasterOpt,
                    cfg.faceCfg, cfg.faceData);
                out.width = W; out.height = H;
                if (!ToRgb8(fb.r.data(), fb.g.data(), fb.b.data(), W * H, out.data)) {
                    err = "ToRgb8 failed (raster)";
                    return false;
                }
                return true;
            }
            else if (cfg.backend == Config::RenderBackend::PathTrace) {
                PathTrace::Image img;
                PathTrace::PathTraceStats stats;
                if (!PathTrace::Render(scene, W, H, cfg, memoryLimitBytes, img, stats, err))
                    return false;
                out.width = img.width; out.height = img.height;
                if (!ToRgb8(img.r.data(), img.g.data(), img.b.data(), img.width * img.height, out.data)) {
                    err = "ToRgb8 failed (path trace)";
                    return false;
                }
                return true;
            }
            err = "unknown render backend";
            return false;
        }

        // Render plus save: first Render to RGB8, then write it in the cfg.output format.
        // When cfg.output.width/height are > 0 the actual size is validated to match.
        static bool RenderAndSave(const SceneData::Scene& scene, int W, int H,
            const Config::RenderCfg& cfg, size_t memoryLimitBytes, std::string& err) {
            RgbImage img;
            if (!Render(scene, W, H, cfg, memoryLimitBytes, img, err)) return false;

            const Config::OutputCfg& oc = cfg.output;
            if (oc.width > 0 && oc.width != img.width) {
                err = "output width mismatch (expect " + std::to_string(oc.width)
                    + ", got " + std::to_string(img.width) + ")";
                return false;
            }
            if (oc.height > 0 && oc.height != img.height) {
                err = "output height mismatch (expect " + std::to_string(oc.height)
                    + ", got " + std::to_string(img.height) + ")";
                return false;
            }
            if (oc.saveDepth) {
                // Depth output is only supported by Raster (PathTrace has no zbuffer). The facade currently passes no depth buffer; this may be extended later.
                err = "saveDepth not supported by facade yet";
                return false;
            }
            if (oc.path.empty()) {
                err = "output path empty";
                return false;
            }
            return SaveOutput(oc, img.width, img.height, img.data, err);
        }
    }
}
#pragma warning(pop)
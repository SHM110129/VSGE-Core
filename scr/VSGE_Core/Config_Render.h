#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "Config_Enums.h"
#include "Config_Output.h"

// Config library - render: every render switch for Raster (real-time rasterization) and PathTrace (path tracing).
// The former FlashOptCfg / CelCfg / ShadowCfg / GeomCfg / ProConfig / DebugView structs all moved here and were renamed with the Render_ prefix.
// The old namespaces keep using-aliases as a transition; the legacy definitions are removed during the X3 split, and after X1 only the fully qualified Config:: names are used.
namespace Mathematics_and_Physics {
    namespace Config {
        namespace SD = Mathematics_and_Physics::SceneData;
        using Vec3 = SD::Vec3;

        // ---- Raster: real-time rasterization optimization switches (former FlashOptCfg) ----
        struct RenderRasterOpt {
            bool simdRaster;          // true = 8-pixel AVX2 / 4-pixel SSE2 rasterization
            bool earlyZ;              // true = early depth rejection before shading, so occluded pixels skip attribute and shadow work
            bool earlyZOnlyOpaque;    // true = early-z for opaque triangles only (alpha-tested ones take the late-z path)
            bool hqTexture;           // false = downscale textures proportionally to keep the frame rate; true = lossless quality (large textures uploaded in batches)
            size_t gpuTextureBudgetBytes;  // Total GPU texture budget (beyond it, keep downsampling or report an error and fall back)
            int textureMaxDim;        // Upper bound for the downscaled edge length (0 = no downscaling)
            size_t gpuUploadChunkBytes;    // Bytes uploaded per batch in lossless quality mode
            bool gpuTextureMips;      // true = upload the mip chain and sample trilinearly inside the kernel
            bool instancing;          // true = merge repeated meshes with identical geometry into one draw
            bool lodEnabled;          // true = cull triangles whose screen-projected area is too small (detail LOD)
            bool lodFade;             // true = soft transition around the threshold instead of a hard pop
            double lodHysteresis;     // Hysteresis band width (0.15 = +/-15%)
            double lodAreaThreshold;  // Area threshold for detail culling (pixels squared, default 1.0)
            bool rangeLoad;           // true = only draw meshes inside the camera radius
            double rangeRadius;       // Range-loading radius
            bool lightmapEnabled;     // true = bake and sample a lightmap, replacing dynamic lighting on static meshes
            int lightmapPatch;        // Patch size per triangle (pixels)
            int lightmapAtlas;        // Atlas edge length (pixels)
            bool perPixelAo;          // true = sample the AO texture per pixel; false = keep the centroid approximation
            bool lightmapCache;       // true = cache the bake result keyed by scene geometry and version
            bool perPixelPhong;       // true = per-pixel lighting (scalar path; when off, Gouraud shading is used, which is faster)
            bool fixedPointRaster;    // true = edge functions computed in Q16.16 fixed point
            RenderRasterOpt()
                : simdRaster(true), earlyZ(true), earlyZOnlyOpaque(true),
                hqTexture(false), gpuTextureBudgetBytes((size_t)512 << 20),
                textureMaxDim(2048), gpuUploadChunkBytes((size_t)64 << 20),
                gpuTextureMips(true),
                instancing(true), lodEnabled(true), lodFade(false),
                lodHysteresis(0.15), lodAreaThreshold(1.0),
                rangeLoad(false), rangeRadius(200.0),
                lightmapEnabled(false), lightmapPatch(8), lightmapAtlas(512),
                perPixelAo(false), lightmapCache(true),
                perPixelPhong(false), fixedPointRaster(false) {
            }
        };

        // ---- Raster: cel shading (former CelCfg) ----
        struct RenderRasterCel {
            bool enabled;
            int bands;
            float thresholds[8];
            Vec3 lightDir;
            float ambient;
            bool outlineEnabled;
            float outlineThreshold;
            Vec3 outlineColor;
            bool rimEnabled;          // Rim edge light
            float rimPower;
            float rimIntensity;
            Vec3 rimColor;
            bool invertedHullEnabled; // Inverted-hull outline
            float invertedHullWidth;
            Vec3 invertedHullColor;
            RenderRasterCel() : enabled(false), bands(2), lightDir(0.5, 0.7, 0.5), ambient(0.2f),
                outlineEnabled(false), outlineThreshold(1.0f),
                outlineColor(0.0, 0.0, 0.0),
                rimEnabled(false), rimPower(3.0f), rimIntensity(0.5f),
                rimColor(0.55f, 0.7f, 1.0f),
                invertedHullEnabled(false), invertedHullWidth(2.0f),
                invertedHullColor(0.0f, 0.0f, 0.0f) {
                thresholds[0] = 0.3f; thresholds[1] = 0.6f; thresholds[2] = 0.9f;
                for (int i = 3; i < 8; ++i) thresholds[i] = 1.0f;
            }
        };

        // ---- Raster: shadows (former ShadowCfg) ----
        struct RenderRasterShadow {
            bool enabled;
            int mapSize;
            float bias;
            bool pcf;
            Vec3 lightDir;
            RenderRasterShadow() : enabled(false), mapSize(2048), bias(0.001f), pcf(false),
                lightDir(0.3, 0.8, 0.2) {
            }
        };

        // ---- Raster: point/line geometry switches (former GeomCfg) ----
        struct RenderRasterGeom {
            bool points;
            bool lines;
            RenderRasterGeom() : points(true), lines(true) {}
        };

        // ---- PathTrace: debug views (former DebugView) ----
        enum class RenderDebugView : uint8_t {
            Final = 0, Normal = 1, Depth = 2, Albedo = 3,
            Emission = 4, Roughness = 5, Metallic = 6, AO = 7
        };

        // ---- PathTrace: path tracing parameters (former ProConfig) ----
        struct RenderPathTraceOpt {
            struct SamplerCfg {
                bool useSobol;         // true = Sobol (default, low discrepancy); false = Halton
                bool cranleyPatterson; // true = per-pixel random shift for decorrelation (default)
                int spp;               // Samples per pixel
                int maxDepth;          // Maximum bounce depth
                bool adaptive;         // Adaptive sampling (stops early on the variance threshold)
                int adaptiveMinSpp;    // Minimum sample count for adaptive sampling
                double adaptiveTol;    // Relative tolerance for adaptive sampling
                SamplerCfg()
                    : useSobol(true), cranleyPatterson(true), spp(16), maxDepth(4),
                    adaptive(false), adaptiveMinSpp(16), adaptiveTol(0.01) {
                }
            } sampler;

            bool envMis;        // Environment NEE plus BSDF-sampling MIS (enabled by default)
            bool analyticIbl;   // Whether to add the analytic IBL term (off by default, to avoid double counting)
            struct EnvCfg {
                int irradianceW;   // Irradiance map width
                int irradianceH;   // Irradiance map height
                int prefilterLevels; // Number of GGX prefilter levels
                int prefilterSamples; // Prefilter samples per texel
                int brdfLutSize;     // BRDF LUT size
                EnvCfg() : irradianceW(8), irradianceH(4),
                    prefilterLevels(5), prefilterSamples(128), brdfLutSize(64) {
                }
            } env;

            bool dofEnabled;     // Depth of field (thin lens)
            double dofAperture;  // Aperture radius (world units)
            double dofFocalDist; // Focus distance
            bool motionBlur;     // Motion blur (linear interpolation between previous and current vertices)
            double shutterTime;  // Shutter time window (sampling interval inside 0..1)

            bool sssEnabled;     // Subsurface scattering (dipole approximation of single scattering)

            struct SpectralCfg {
                bool enabled;    // Spectral mode
                int bands;       // Number of spectral bands (16 or 32)
                double whitePoint; // Fixed white point normalization factor (1.0 = standard; used for overall exposure / white balance correction)
                SpectralCfg() : enabled(false), bands(16), whitePoint(1.0) {}
            } spectral;

            struct GpuCfg {
                bool forceCpu;   // User forces CPU (takes precedence over the RenderCfg.gpuEnabled master switch)
                int batchSize;   // Batch size (0 = automatic = W*H)
                GpuCfg() : forceCpu(false), batchSize(0) {}
            } gpu;               // The GPU master switch lives in RenderCfg.gpuEnabled; only PathTrace primary-ray refinements belong here

            struct MemoryCfg {
                double warnFraction;      // Watermark fraction (exceeding it triggers degradation)
                bool allowBandFallback;   // Spectral -> half band count
                bool allowRgbFallback;    // Spectral -> RGB
                bool allowResolutionFallback; // Last resort: reduce the resolution
                // The hard memory cap is provided globally by GlobalCfg.memoryLimitBytes and is deliberately not repeated here
                MemoryCfg() : warnFraction(0.9),
                    allowBandFallback(true), allowRgbFallback(true), allowResolutionFallback(true) {
                }
            } memory;

            uint64_t seed;       // Global seed (shared by all threads; decorrelated only by hashing the pixel coordinates)
            RenderDebugView debugView; // Debug view

            RenderPathTraceOpt()
                : sampler(), envMis(true), analyticIbl(false), env(),
                dofEnabled(false), dofAperture(0.01), dofFocalDist(3.0),
                motionBlur(false), shutterTime(1.0),
                sssEnabled(false),
                spectral(), gpu(), memory(),
                seed(0x9E3779B97F4A7C15ULL),
                debugView(RenderDebugView::Final) {
            }
        };

        // ---- Master render configuration ----
        struct RenderCfg {
            RenderBackend backend;
            bool gpuEnabled;        // GPU master switch: shared by Raster rasterization and the PathTrace primary rays; false = force CPU
            bool cullBackfaces;     // Raster backface culling; ignored by PathTrace
            OutputCfg output;
            RenderRasterOpt rasterOpt;
            RenderRasterCel rasterCel;
            RenderRasterShadow rasterShadow;
            RenderRasterGeom rasterGeom;
            RenderPathTraceOpt pathTrace;
            const SD::FaceConfig* faceCfg;        // Single source of truth for the three face switches (shared by both backends; nullptr = disabled)
            const SD::FaceRenderData* faceData;   // Eye world-to-local matrices plus runtime parameters (shared by both backends)
            RenderCfg() : backend(RenderBackend::Raster), gpuEnabled(true), cullBackfaces(false),
                faceCfg(nullptr), faceData(nullptr) {
            }
        };
    }
}
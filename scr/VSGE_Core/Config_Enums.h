#pragma once
#include "BasicHeaders.h"

// Config library - enumerations (Render_ prefix to avoid clashing with backend names)
namespace Mathematics_and_Physics {
    namespace Config {
        enum class RenderBackend : uint8_t { Raster = 0, PathTrace = 1 };   // Raster = real-time rasterization, PathTrace = path tracing
        enum class OutputFormat : uint8_t { Ppm = 0, Bmp = 1, Tga = 2, Png = 3 };
        enum class GpuFallback : uint8_t { Auto = 0, ForceCpu = 1 };
    }
}
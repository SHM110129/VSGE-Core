#pragma once
#include "BasicHeaders.h"
#include "Config_Enums.h"

namespace Mathematics_and_Physics {
    namespace Config {
        // Output configuration: format plus path plus size plus extra channels
        struct OutputCfg {
            OutputFormat format;
            std::string path;
            int width, height;      // Requested size (0 = trust the actual buffer and validate nothing)
            bool saveDepth;         // Also write depth (Raster has a zbuffer; PathTrace does not)
            OutputCfg() : format(OutputFormat::Ppm), width(0), height(0), saveDepth(false) {}
        };
    }
}
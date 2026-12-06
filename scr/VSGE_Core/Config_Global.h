#pragma once
#include "BasicHeaders.h"
#include "SceneData.h"
#include "Config_Render.h"
#include "Config_Sim.h"
#include "Config_Anim.h"

namespace Mathematics_and_Physics {
    namespace Config {
        struct GlobalCfg {
            RenderCfg render;
            SimCfg sim;
            AnimCfg anim;
            size_t memoryLimitBytes;
            int threads;            // 0 = automatic (default)
            bool verboseLog;
            GlobalCfg() : memoryLimitBytes(SceneData::MemoryBudget4GB), threads(0), verboseLog(false) {}
        };
    }
}
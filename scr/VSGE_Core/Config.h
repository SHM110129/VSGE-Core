#pragma once
#include "BasicHeaders.h"

namespace Mathematics_and_Physics {
    namespace Config {

        // ---- GPU skinning (switches previously scattered in Anim_Flash: gpuEnabled / gpuAvailable / up to 128 bones) ----
        struct AnimGpuSkinCfg {
            bool enabled;        // Runtime GPU skinning switch
            int maxBones;        // Upper bound on bones for GPU skinning (falls back to the CPU beyond it)
            AnimGpuSkinCfg() : enabled(true), maxBones(128) {}
        };

        // ---- Skinning result cache (the former FlashSkinCache plus the timeQuant/useDqs of SkinCacheKey) ----
        struct AnimSkinCacheCfg {
            bool enabled;        // Whether the skinning result cache is active
            double timeQuant;    // Time quantization (seconds): a looping animation hits the cache at the same phase
            AnimSkinCacheCfg() : enabled(true), timeQuant(1.0 / 60.0) {}
        };

        // ---- Skinning LOD (the former SkinLodCfg plus the thresholdPx of PickSkinLodLevel) ----
        struct AnimSkinLodCfg {
            bool enabled;        // Whether skinning LOD is active
            double weldDistance; // Vertex welding threshold (meters, model local space); <= 0 = no LOD is generated
            double thresholdPx;  // Screen-projected radius threshold of the character (pixels): below it LOD1 is used
            AnimSkinLodCfg() : enabled(false), weldDistance(0.0), thresholdPx(8.0) {}
        };

        // ---- Master character animation configuration ----
        struct AnimCfg {
            AnimGpuSkinCfg gpuSkin;
            AnimSkinCacheCfg skinCache;
            AnimSkinLodCfg skinLod;
            bool useDqs;         // DQS skinning switch (false = pure LBS; true = Hybrid/DQS path)
            AnimCfg() : useDqs(false) {}
        };
    }
}
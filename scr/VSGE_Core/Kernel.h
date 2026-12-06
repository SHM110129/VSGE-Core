#pragma once
#include "BasicHeaders.h"
#include "File_PMX.h"
#include "File_Gltf.h"
#include "File_VMD.h"
#include "Anim.h"
#include "Render.h"
#include "Simulate.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// ============================================================================
// Kernel: a simplified facade on top of the engine core. The core is three (plus one) steps:
//   1) LoadModel / LoadMotion    import the model and the motion
//   2) AimCamera                 set the camera (fov, position, direction)
//   3) Render / RenderSequence   draw (current frame / frame-by-frame sequence)
//   4) AdvanceTime / SimulateStep stateful stepping (optional)
// Assets, scene, camera and animation state all live inside Session, so callers never touch backend details.
// ============================================================================
namespace Kernel {

    namespace SD = Mathematics_and_Physics::SceneData;
    namespace AI = Mathematics_and_Physics::AnimInfo;
    namespace RI = Mathematics_and_Physics::RenderInfo;
    namespace Cfg = Mathematics_and_Physics::Config;
    namespace PMX = File_Operator::PmxFile;
    namespace GLTF = File_Operator::GltfFile;
    namespace VMD = File_Operator::VmdFile;
    namespace SIM = Mathematics_and_Physics::Simulate;
    namespace MP = Mathematics_and_Physics;

    enum class ModelFormat : uint8_t { Unknown = 0, Pmx = 1, Gltf = 2 };

    struct Session {
        SD::CharacterAssetPack pack;      // Models, textures, materials and motions (everything in this session)
        SD::Scene scene;                  // Materials / textures / lights / camera / dynamicObjects
        SD::SkinnedInstance inst;         // Character instance (poseOverride points at bindPose)
        SD::Pose bindPose;                // Bind pose (the object whose lifetime inst.poseOverride borrows)
        std::vector<VMD::VmdMorphTrack> morphTracks;  // VMD expression tracks
        double motionDuration = 0.0;      // VMD duration (seconds)
        double time = 0.0;                // Current animation time
        bool hasModel = false;
        bool hasMotion = false;
        Cfg::RenderBackend backend = Cfg::RenderBackend::Raster;  // Rasterization by default
        int outWidth = 480;
        int outHeight = 480;
    };

    // ---------- Format detection (magic first, file extension as fallback) ----------
    static ModelFormat DetectModelFormat(const char* path) {
        std::ifstream f(path, std::ios::binary);
        if (!f.is_open()) return ModelFormat::Unknown;
        char hdr[4] = { 0,0,0,0 };
        f.read(hdr, 4);
        const size_t n = (size_t)f.gcount();
        f.close();
        if (n >= 4 && hdr[0] == 'P' && hdr[1] == 'M' && hdr[2] == 'X' && hdr[3] == ' ')
            return ModelFormat::Pmx;
        if (n >= 4 && hdr[0] == 'g' && hdr[1] == 'l' && hdr[2] == 'T' && hdr[3] == 'F')
            return ModelFormat::Gltf;   // GLB
        if (n >= 1 && hdr[0] == '{') return ModelFormat::Gltf;   // glTF JSON
        std::string p(path);
        const size_t dot = p.find_last_of('.');
        std::string ext = (dot == std::string::npos) ? "" : p.substr(dot);
        for (char& c : ext) c = (char)std::tolower((unsigned char)c);
        if (ext == ".pmx") return ModelFormat::Pmx;
        if (ext == ".gltf" || ext == ".glb") return ModelFormat::Gltf;
        return ModelFormat::Unknown;
    }
    
    // ---- Generic file type detection (magic first, file extension as fallback) ----
    enum class FileKind : uint8_t {
        Unknown = 0, ModelPmx = 1, ModelGltf = 2, MotionVmd = 3, Picture = 4, Folder = 5
    };
    static bool IsModel(FileKind k) { return k == FileKind::ModelPmx || k == FileKind::ModelGltf; }
    static bool IsMotion(FileKind k) { return k == FileKind::MotionVmd; }
    static bool IsPicture(FileKind k) { return k == FileKind::Picture; }

    static FileKind DetectFileKind(const char* path) {
        std::error_code ec;
        if (std::filesystem::is_directory(path, ec)) return FileKind::Folder;
        std::ifstream f(path, std::ios::binary);
        if (!f.is_open()) return FileKind::Unknown;
        char hdr[20] = { 0 };
        f.read(hdr, 20);
        const size_t n = (size_t)f.gcount();
        f.close();
        if (n >= 4 && hdr[0] == 'P' && hdr[1] == 'M' && hdr[2] == 'X' && hdr[3] == ' ')
            return FileKind::ModelPmx;
        if (n >= 4 && hdr[0] == 'g' && hdr[1] == 'l' && hdr[2] == 'T' && hdr[3] == 'F')
            return FileKind::ModelGltf;
        if (n >= 1 && hdr[0] == '{') return FileKind::ModelGltf;
        if (n >= 20 && std::strncmp(hdr, "Vocaloid Motion Data", 20) == 0)
            return FileKind::MotionVmd;
        if (n >= 8 && (unsigned char)hdr[0] == 0x89 && hdr[1] == 'P' && hdr[2] == 'N' && hdr[3] == 'G')
            return FileKind::Picture;
        if (n >= 2 && (unsigned char)hdr[0] == 0xFF && (unsigned char)hdr[1] == 0xD8)
            return FileKind::Picture;
        if (n >= 2 && hdr[0] == 'B' && hdr[1] == 'M') return FileKind::Picture;
        if (n >= 2 && hdr[0] == 'P' && (hdr[1] == '6' || hdr[1] == '5' || hdr[1] == '3' || hdr[1] == '2'))
            return FileKind::Picture;
        // TGA has no magic: fall back to the file extension
        std::string p(path);
        const size_t dot = p.find_last_of('.');
        std::string ext = (dot == std::string::npos) ? "" : p.substr(dot);
        for (char& c : ext) c = (char)std::tolower((unsigned char)c);
        if (ext == ".vmd") return FileKind::MotionVmd;
        if (ext == ".pmx") return FileKind::ModelPmx;
        if (ext == ".gltf" || ext == ".glb") return FileKind::ModelGltf;
        if (ext == ".tga" || ext == ".png" || ext == ".jpg" || ext == ".jpeg"
            || ext == ".bmp" || ext == ".ppm" || ext == ".pgm") return FileKind::Picture;
        return FileKind::Unknown;
    }

    // Full bounding box (bind vertices, model local space)
    static void SessionBBox(const Session& s, SD::Vec3& mn, SD::Vec3& mx) {
        bool first = true;
        for (const auto& mesh : s.pack.skinnedMeshes)
            for (const auto& v : mesh.vertices) {
                if (first) { mn = mx = v; first = false; }
                else {
                    mn.x = std::min(mn.x, v.x); mn.y = std::min(mn.y, v.y); mn.z = std::min(mn.z, v.z);
                    mx.x = std::max(mx.x, v.x); mx.y = std::max(mx.y, v.y); mx.z = std::max(mx.z, v.z);
                }
            }
        if (first) mn = mx = SD::Vec3(0, 0, 0);
    }

    // Output format detection (by file extension)
    static Cfg::OutputFormat FormatFromPath(const char* path) {
        std::string p(path);
        const size_t dot = p.find_last_of('.');
        std::string ext = (dot == std::string::npos) ? "" : p.substr(dot);
        for (char& c : ext) c = (char)std::tolower((unsigned char)c);
        if (ext == ".png") return Cfg::OutputFormat::Png;
        if (ext == ".bmp") return Cfg::OutputFormat::Bmp;
        if (ext == ".tga") return Cfg::OutputFormat::Tga;
        return Cfg::OutputFormat::Ppm;
    }

    static Session CreateSession() { return Session(); }

    // ---------- Step 1: import the model ----------
    static bool LoadModel(Session& s, const char* path, std::string& err) {
        const ModelFormat fmt = DetectModelFormat(path);
        if (fmt == ModelFormat::Unknown) { err = "unknown model format"; return false; }

        if (fmt == ModelFormat::Pmx) {
            if (!PMX::ImportPmx(path, s.pack, err)) return false;
        }
        else {
            if (!GLTF::ImportGltf(path, s.pack, err)) return false;
        }
        if (s.pack.skeletons.empty() || s.pack.skinnedMeshes.empty()) {
            err = "model has no skeleton/mesh";
            return false;
        }
        const SD::Skeleton& skel = s.pack.skeletons[0];

        // A single character means every mesh
        SD::CharacterDefinition cd;
        cd.id = "kernel_model";
        cd.skeletonId = 0;
        cd.meshId = 0;
        for (int i = 0; i < (int)s.pack.skinnedMeshes.size(); ++i) cd.meshIds.push_back(i);
        s.pack.characters.push_back(cd);

        s.inst = SD::SkinnedInstance();
        s.inst.characterId = 0;
        s.bindPose = AI::BindPose(skel);
        s.inst.poseOverride = &s.bindPose;   // Bind by default; LoadMotion clears this when a skeletal motion is present

        s.scene = SD::Scene();
        s.scene.materials = s.pack.materials;
        s.scene.textures = s.pack.textures;
        s.scene.ambient = SD::Vec3(0.15, 0.15, 0.15);

        SD::Light L;
        L.type = SD::Light::Directional;
        L.direction = MP::Normalize(SD::Vec3(-0.5, -0.7, -0.5));
        L.color = SD::Vec3(1, 1, 1);
        L.intensity = 1.0;
        s.scene.lights.push_back(L);

        s.time = 0.0;
        s.hasModel = true;
        s.hasMotion = false;
        return true;
    }

    // ---------- Step 1 (continued): import the motion ----------
    static bool LoadMotion(Session& s, const char* vmdPath, std::string& err) {
        if (!s.hasModel || s.pack.skeletons.empty()) { err = "load model first"; return false; }
        const SD::Skeleton& skel = s.pack.skeletons[0];

        VMD::VmdInfo info;
        SD::AnimClip clip;
        std::vector<VMD::VmdMorphTrack> tracks;
        if (!VMD::ImportVmd(vmdPath, clip, info, err, &tracks, &skel)) return false;

        s.morphTracks = std::move(tracks);
        s.motionDuration = info.duration;
        s.time = 0.0;

        if (clip.channels.empty()) {
            // Expression-only or camera-only VMD: no bone channels, so the bind pose is kept and only morphs advance per frame
            s.inst.poseOverride = &s.bindPose;
            s.hasMotion = true;
            std::printf("  [Kernel] motion: %zu bone channels -> bind pose (expression-only)\n",
                clip.channels.size());
            return true;
        }

        // Bone name matching diagnostics: if nothing matches, EvaluatePose silently falls back to the bind pose, so surface it here instead
        int matched = 0;
        for (const auto& ch : clip.channels)
            if (SD::AnimFindBoneIndex(skel, ch.boneName) >= 0) ++matched;
        std::printf("  [Kernel] motion: %zu channels, %d matched skeleton, dur=%.2fs\n",
            clip.channels.size(), matched, info.duration);
        if (matched == 0) {
            err = "no VMD bone names match this skeleton (static pose would result)";
            return false;
        }

        s.inst.poseOverride = nullptr;
        s.inst.animState.looping = true;
        s.inst.animState.clips.clear();
        SD::AnimClipRef ref;
        ref.clipId = "kernel_motion";
        ref.time = 0.0;
        ref.weight = 1.0;
        s.inst.animState.clips.push_back(ref);
        clip.name = "kernel_motion";   // EvaluatePose matches on clip.name == clipId
        s.pack.animClips.push_back(std::move(clip));
        s.hasMotion = true;
        return true;
    }

    // ---------- Step 2: set the camera (fov, position, direction) ----------
    static bool AimCamera(Session& s, double fovDeg,
        const SD::Vec3& position, const SD::Vec3& direction, std::string& err) {
        if (!s.hasModel) { err = "load model first"; return false; }
        const double dlen = MP::Len(direction);
        if (dlen < 1e-12) { err = "zero camera direction"; return false; }

        SD::Vec3 mn, mx;
        SessionBBox(s, mn, mx);
        const double radius = std::max(MP::Len(MP::Sub(mx, mn)) * 0.5, 1.0);

        s.scene.camera.position = position;
        s.scene.camera.forward = MP::Normalize(direction);
        // up: world Y, unless direction is nearly parallel to Y
        const double dy = std::fabs(s.scene.camera.forward.y);
        SD::Vec3 worldUp = (dy > 0.98) ? SD::Vec3(1, 0, 0) : SD::Vec3(0, 1, 0);
        s.scene.camera.up = MP::Normalize(
            MP::Sub(worldUp, MP::Mul(s.scene.camera.forward,
                MP::Dot(worldUp, s.scene.camera.forward))));
        s.scene.camera.fov = std::max(1.0, std::min(179.0, fovDeg));
        s.scene.camera.aspect = 1.0;                       // Overwritten by the backend from W/H; this is only a placeholder
        s.scene.camera.nearPlane = std::max(radius * 0.001, 0.001);
        s.scene.camera.farPlane = std::max(radius * 40.0, 100.0);
        err.clear();
        return true;
    }

    // ---------- Internal: skin the current moment into scene.dynamicObjects ----------
    static bool SkinCurrent(Session& s, std::string& err) {
        // Expression sampling: VMD morph tracks are matched by name against the unified morph table
        if (!s.pack.skinnedMeshes.empty()) {
            const auto& m0 = s.pack.skinnedMeshes[0];
            s.inst.morphWeights.assign(m0.morphs.size(), 0.0);
            for (const auto& tr : s.morphTracks)
                for (size_t i = 0; i < m0.morphs.size(); ++i)
                    if (m0.morphs[i].name == tr.name) {
                        s.inst.morphWeights[i] = VMD::VmdSampleMorph(tr, s.time);
                        break;
                    }
        }
        if (!s.inst.animState.clips.empty()) s.inst.animState.clips[0].time = s.time;

        std::vector<SD::DynamicObject> outs;
        if (!AI::UpdateSkinnedInstanceMulti(s.pack, s.inst, nullptr, 0.0, outs, err))
            return false;
        for (auto& o : outs) if (o.materialId < 0) o.materialId = 0;
        s.scene.dynamicObjects = std::move(outs);
        return true;
    }

    // ---------- Step 3: draw the current frame ----------
    static bool Render(Session& s, int w, int h, const char* outPath, std::string& err) {
        if (!s.hasModel) { err = "load model first"; return false; }
        if (w <= 0 || h <= 0) { err = "invalid size"; return false; }
        if (!outPath || outPath[0] == '\0') { err = "empty output path"; return false; }

        if (!SkinCurrent(s, err)) return false;

        Cfg::RenderCfg cfg;
        cfg.backend = s.backend;
        cfg.rasterOpt.lodEnabled = false;   // Prevents small limb and eye triangles from being culled
        if (s.backend == Cfg::RenderBackend::PathTrace) {
            cfg.pathTrace.sampler.spp = 4;
            cfg.pathTrace.sampler.maxDepth = 2;
            cfg.pathTrace.gpu.forceCpu = true;
        }
        cfg.output.format = FormatFromPath(outPath);
        cfg.output.path = outPath;
        return RI::RenderAndSave(s.scene, w, h, cfg, SD::MemoryBudget4GB, err);
    }

    // ---------- Step 3 (batch): draw a frame-by-frame sequence ----------
    static int RenderSequence(Session& s, int frames, const char* outDir, std::string& err) {
        if (!s.hasModel) { err = "load model first"; return 0; }
        if (frames <= 0) { err = "invalid frame count"; return 0; }
        std::error_code ec;
        std::filesystem::create_directories(outDir, ec);

        int written = 0;
        for (int f = 0; f < frames; ++f) {
            s.time = (s.motionDuration > 0.0)
                ? s.motionDuration * (double)f / (double)frames : 0.0;
            char path[512];
            std::snprintf(path, sizeof(path), "%s/frame_%02d.png", outDir, f);
            if (Render(s, s.outWidth, s.outHeight, path, err)) ++written;
        }
        return written;
    }

    // ---------- Optional step 4: advance the animation time ----------
    static void AdvanceTime(Session& s, double dt) {
        s.time += dt;
        if (s.motionDuration > 0.0) {
            s.time = std::fmod(s.time, s.motionDuration);
            if (s.time < 0.0) s.time += s.motionDuration;
        }
    }

    // ---------- Optional step 4 (continued): one physics simulation step ----------
    static bool SimulateStep(Session& s, double dt, std::string& err) {
        (void)err;
        Cfg::SimCfg cfg;
        cfg.output.dumpCsv = false;
        cfg.output.verboseInterval = 0;
        // Steps derived from dt: SimCfg fixes dt = 1/60 and an external dt is rounded up to whole steps
        int steps = std::max(1, (int)std::ceil(dt / (1.0 / 60.0)));
        SIM::SimulateStats stats;
        SIM::Simulate(s.scene, cfg, steps, stats);
        return !stats.hasNaN;
    }
}
#pragma warning(pop)
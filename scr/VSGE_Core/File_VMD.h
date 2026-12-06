#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

// ============================================================================
// VMD (Vocaloid Motion Data) import (Phase B1)
// Reference: the VMD binary format (fixed 30 fps, Shift-JIS fixed-length strings, little endian, 30-byte header)
// Scope: bone rotation channels -> SD::AnimClip; MMD left-handed Z is mirrored into the project right-handed system.
// Not implemented (parsed and skipped or counted): position deltas, interpolation curves (64B), expressions, camera, lights, self shadow, IK.
// Note: bone names go from Shift-JIS to UTF-8 (Windows CP932 API) and are matched by name against the PMX bone names (UTF-8).
// ============================================================================
namespace File_Operator {
    namespace VmdFile {
        namespace SD = Mathematics_and_Physics::SceneData;

        static bool VmdFail(std::string& err, const std::string& msg) { err = msg; return false; }

        template<typename T> static bool VmdPod(std::ifstream& in, T& v, std::string& err) {
            if (!in.read((char*)&v, sizeof(T))) return VmdFail(err, "truncated VMD");
            return true;
        }
        static bool VmdU32(std::ifstream& in, uint32_t& v, std::string& err) { return VmdPod(in, v, err); }
        static bool VmdF32(std::ifstream& in, float& v, std::string& err) { return VmdPod(in, v, err); }

        // Shift-JIS (CP932) -> UTF-8 (Windows API, including extended characters)
        static bool VmdSjisToUtf8(const char* sjis, size_t len, std::string& out) {
            if (len == 0) { out.clear(); return true; }
            const int wlen = MultiByteToWideChar(932, 0, sjis, (int)len, nullptr, 0);
            if (wlen <= 0) return false;
            std::vector<wchar_t> w((size_t)wlen);
            MultiByteToWideChar(932, 0, sjis, (int)len, w.data(), wlen);
            const int ulen = WideCharToMultiByte(CP_UTF8, 0, w.data(), wlen, nullptr, 0, nullptr, nullptr);
            if (ulen <= 0) return false;
            out.resize((size_t)ulen);
            WideCharToMultiByte(CP_UTF8, 0, w.data(), wlen, &out[0], ulen, nullptr, nullptr);
            return true;
        }
        // Fixed-length Shift-JIS string (truncated at the first NUL)
        static bool VmdReadSjis(std::ifstream& in, size_t n, std::string& out, std::string& err) {
            std::vector<char> buf(n);
            if (!in.read(buf.data(), (std::streamsize)n)) return VmdFail(err, "truncated VMD string");
            size_t len = 0;
            while (len < n && buf[len] != '\0') ++len;
            return VmdSjisToUtf8(buf.data(), len, out);
        }

        struct VmdInfo {
            std::string modelName;
            int boneFrames = 0;
            int positionKeys = 0;   // Number of ignored position-delta keyframes
            int morphFrames = 0;
            int cameraFrames = 0;
            int lightFrames = 0;
            int selfShadowFrames = 0;
            double duration = 0.0;  // Seconds (30 fps)
        };

        // VMD expression (morph) channels: name plus weight keyframes (weight 0..1, sampled linearly)
        struct VmdMorphKey { double time; double weight; };
        struct VmdMorphTrack { std::string name; std::vector<VmdMorphKey> keys; };

        // Samples one expression track (linear; clamped at both ends)
        static double VmdSampleMorph(const VmdMorphTrack& t, double time) {
            if (t.keys.empty()) return 0.0;
            if (time <= t.keys.front().time) return t.keys.front().weight;
            if (time >= t.keys.back().time) return t.keys.back().weight;
            for (size_t i = 0; i + 1 < t.keys.size(); ++i) {
                if (time >= t.keys[i].time && time <= t.keys[i + 1].time) {
                    const double dt = t.keys[i + 1].time - t.keys[i].time;
                    if (dt <= 1e-9) return t.keys[i + 1].weight;
                    const double f = (time - t.keys[i].time) / dt;
                    return t.keys[i].weight + (t.keys[i + 1].weight - t.keys[i].weight) * f;
                }
            }
            return 0.0;
        }

        // Imports bone rotation channels, position channels (delta -> absolute) and expression channels; the remaining sections are skipped and counted.
// When skelForPos is non-null: position deltas are converted with the PMX unit (x0.08) and Z mirroring, then added to bind.translation,
// producing a translation channel; when it is nullptr the position deltas are still discarded (the old behaviour).
        static bool ImportVmd(const char* path, SD::AnimClip& clip, VmdInfo& info, std::string& err,
            std::vector<VmdMorphTrack>* morphTracks = nullptr,
            const SD::Skeleton* skelForPos = nullptr) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return VmdFail(err, "cannot open VMD file");

            // ---- 30-byte header: the "Vocaloid Motion Data" prefix is checked (0001 and 0002 are both accepted) ----
            char head[30];
            if (!in.read(head, 30)) return VmdFail(err, "VMD too small");
            static const char* kMagic = "Vocaloid Motion Data";
            if (std::strncmp(head, kMagic, 20) != 0) return VmdFail(err, "not a VMD (magic mismatch)");

            // ---- 20-byte model name (Shift-JIS) ----
            info = VmdInfo();
            if (!VmdReadSjis(in, 20, info.modelName, err)) return false;

            // ---- Bone frames (111 bytes each) ----
            uint32_t boneCount = 0;
            if (!VmdU32(in, boneCount, err)) return false;
            info.boneFrames = (int)boneCount;

            std::vector<std::string> order;   // Bone appearance order (preserves file order)
            std::unordered_map<std::string, std::vector<SD::AnimQuatKey>> rotMap;
            std::unordered_map<std::string, std::vector<SD::AnimVec3Key>> posMap;   // Position deltas (raw MMD units)
            double maxTime = 0.0;
            info.positionKeys = 0;
            for (uint32_t b = 0; b < boneCount; ++b) {
                std::string name;
                if (!VmdReadSjis(in, 15, name, err)) return false;
                uint32_t frame = 0; float px, py, pz, qx, qy, qz, qw;
                if (!VmdU32(in, frame, err)) return false;
                if (!VmdF32(in, px, err) || !VmdF32(in, py, err) || !VmdF32(in, pz, err)) return false;
                if (!VmdF32(in, qx, err) || !VmdF32(in, qy, err) || !VmdF32(in, qz, err) || !VmdF32(in, qw, err)) return false;
                char interp[64];
                if (!in.read(interp, 64)) return VmdFail(err, "truncated VMD bone frame");

                const double t = (double)frame / 30.0;
                if (t > maxTime) maxTime = t;
                // MMD left-handed -> project right-handed: Z mirror q' = (x, y, -z, -w), then normalize
                SD::QuatD q(qx, qy, -qz, -qw);
                q = SD::AnimQuatNormalize(q);
                SD::AnimQuatKey key;
                key.time = t;
                key.value = q;
                auto it = rotMap.find(name);
                if (it == rotMap.end()) { order.push_back(name); rotMap[name] = {}; it = rotMap.find(name); }
                it->second.push_back(key);

                // Position deltas: only non-zero ones are collected (center / foot IK etc.; rotation and position share a timestamp within one record)
                if (std::fabs((double)px) > 1e-6 || std::fabs((double)py) > 1e-6 || std::fabs((double)pz) > 1e-6) {
                    ++info.positionKeys;
                    SD::AnimVec3Key pk;
                    pk.time = t;
                    pk.value = SD::Vec3((double)px, (double)py, (double)pz);
                    posMap[name].push_back(pk);
                }
            }
            info.duration = maxTime;

            // ---- Assemble the clip (rotation plus optional translation channels) ----
            clip = SD::AnimClip();
            clip.name = "vmd_motion";
            clip.duration = maxTime;
            const double kToMeter = 0.08;   // Same unit as the PMX importer
            for (const auto& name : order) {
                SD::AnimChannel ch;
                ch.targetPath = "rotation";
                ch.boneName = name;
                ch.interp = SD::AnimInterp::Linear;   // VMD interpolation curves are ignored
                ch.quatKeys = rotMap[name];
                std::sort(ch.quatKeys.begin(), ch.quatKeys.end(),
                    [](const SD::AnimQuatKey& a, const SD::AnimQuatKey& b) { return a.time < b.time; });
                clip.channels.push_back(std::move(ch));

                // translation: position delta -> absolute (bind plus delta), only when a skeleton is supplied and the bone exists
                auto itP = posMap.find(name);
                if (itP != posMap.end() && skelForPos) {
                    const int bi = SD::AnimFindBoneIndex(*skelForPos, name);
                    if (bi >= 0) {
                        const SD::Vec3 bindT = skelForPos->bones[(size_t)bi].translation;
                        SD::AnimChannel chT;
                        chT.targetPath = "translation";
                        chT.boneName = name;
                        chT.interp = SD::AnimInterp::Linear;
                        chT.vecKeys.reserve(itP->second.size());
                        for (const auto& pk : itP->second) {
                            SD::AnimVec3Key key;
                            key.time = pk.time;
                            // MMD left-handed -> project right-handed: position (x, y, -z), times 0.08
                            key.value = SD::Vec3(bindT.x + pk.value.x * kToMeter,
                                bindT.y + pk.value.y * kToMeter,
                                bindT.z - pk.value.z * kToMeter);
                            chT.vecKeys.push_back(key);
                        }
                        std::sort(chT.vecKeys.begin(), chT.vecKeys.end(),
                            [](const SD::AnimVec3Key& a, const SD::AnimVec3Key& b) { return a.time < b.time; });
                        clip.channels.push_back(std::move(chT));
                    }
                }
            }

            // ---- Skip expressions (23B) / camera (61B) / lights (28B) / self shadow (9B); IK is not read ----
            auto skipSection = [&](size_t recLen, int& out) -> bool {
                uint32_t n = 0;
                if (!in.read((char*)&n, 4)) {
                    if (in.eof()) { in.clear(); return true; }   // The trailing section is absent, so parsing ends normally
                    return VmdFail(err, "truncated VMD section count");
                }
                out = (int)n;
                std::vector<char> tmp(recLen);
                for (uint32_t i = 0; i < n; ++i)
                    if (!in.read(tmp.data(), (std::streamsize)recLen)) return VmdFail(err, "truncated VMD section");
                return true;
                };
            // ---- Expression (morph) channels: name 15B + frame number + weight, 23B each ----
            {
                uint32_t morphCount = 0;
                if (!in.read((char*)&morphCount, 4)) {
                    if (in.eof()) { in.clear(); morphCount = 0; }
                    else return VmdFail(err, "truncated VMD morph count");
                }
                info.morphFrames = (int)morphCount;
                std::vector<std::string> morder;
                std::unordered_map<std::string, std::vector<VmdMorphKey>> mmap;
                for (uint32_t m = 0; m < morphCount; ++m) {
                    std::string name;
                    if (!VmdReadSjis(in, 15, name, err)) return false;
                    uint32_t frame = 0; float w = 0;
                    if (!VmdU32(in, frame, err) || !VmdF32(in, w, err)) return false;
                    VmdMorphKey key;
                    key.time = (double)frame / 30.0;
                    key.weight = (double)w;
                    if (key.time > maxTime) maxTime = key.time;   // Expression frames also count toward the total duration
                    auto it = mmap.find(name);
                    if (it == mmap.end()) { morder.push_back(name); mmap[name] = {}; it = mmap.find(name); }
                    it->second.push_back(key);
                }
                if (morphTracks) {
                    morphTracks->clear();
                    morphTracks->reserve(morder.size());
                    for (const auto& name : morder) {
                        VmdMorphTrack t;
                        t.name = name;
                        t.keys = mmap[name];
                        std::sort(t.keys.begin(), t.keys.end(),
                            [](const VmdMorphKey& a, const VmdMorphKey& b) { return a.time < b.time; });
                        morphTracks->push_back(std::move(t));
                    }
                }
            }
            // The duration is the maximum over bone and expression keyframes (an expression-only VMD may have no bone frames, in which case duration = 0 breaks looping)
            info.duration = maxTime;
            clip.duration = maxTime;
            if (!skipSection(61, info.cameraFrames)) return false;
            if (!skipSection(28, info.lightFrames)) return false;
            if (!skipSection(9, info.selfShadowFrames)) return false;
            // The IK section length depends on the model IK bone count and is not parsed in B1; parsing ends here.
            return true;
        }
    }
}
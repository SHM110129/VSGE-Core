#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "File_AnimCommon.h"

namespace File_Operator {
    namespace AnimClipFile {
        namespace SD = Mathematics_and_Physics::SceneData;
        namespace AC = File_Operator::AnimCommon;

        static const char kMagic[4] = { 'A','N','M','C' };

        static bool IsVecPath(const std::string& p) { return p == "translation" || p == "scale"; }
        static bool IsQuatPath(const std::string& p) { return p == "rotation"; }

        static bool Write(const SD::AnimClip& c, const char* path, std::string& err) {
            std::ofstream out(path, std::ios::binary);
            if (!out.is_open()) return AC::Fail(err, "cannot open file for write");
            if (!AC::WriteHeader(out, kMagic, err)) return false;
            if (!AC::WriteString(out, c.name, err)) return false;
            if (!AC::WritePod(out, c.duration, err)) return false;
            if (!AC::WritePod(out, (uint32_t)c.channels.size(), err)) return false;
            for (const auto& ch : c.channels) {
                if (!AC::WriteString(out, ch.targetPath, err)) return false;
                if (!AC::WriteString(out, ch.boneName, err)) return false;
                if (!AC::WritePod(out, (uint8_t)ch.interp, err)) return false;
                if (IsVecPath(ch.targetPath)) {
                    if (!AC::WritePod(out, (uint8_t)0, err)) return false;
                    if (!AC::WritePod(out, (uint32_t)ch.vecKeys.size(), err)) return false;
                    for (const auto& k : ch.vecKeys) {
                        if (!AC::WritePod(out, k.time, err)) return false;
                        if (!AC::WriteVec3(out, k.value, err)) return false;
                        if (!AC::WriteVec3(out, k.inTangent, err)) return false;
                        if (!AC::WriteVec3(out, k.outTangent, err)) return false;
                    }
                }
                else {
                    if (!AC::WritePod(out, (uint8_t)1, err)) return false;
                    if (!AC::WritePod(out, (uint32_t)ch.quatKeys.size(), err)) return false;
                    for (const auto& k : ch.quatKeys) {
                        if (!AC::WritePod(out, k.time, err)) return false;
                        if (!AC::WriteQuat(out, k.value, err)) return false;
                        if (!AC::WriteQuat(out, k.inTangent, err)) return false;
                        if (!AC::WriteQuat(out, k.outTangent, err)) return false;
                    }
                }
            }
            out.close();
            return true;
        }

        static bool Read(SD::AnimClip& c, const char* path, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return AC::Fail(err, "cannot open file for read");
            if (!AC::ReadHeader(in, kMagic, err)) return false;
            if (!AC::ReadString(in, c.name, err)) return false;
            if (!AC::ReadPod(in, c.duration, err)) return false;
            uint32_t nc = 0;
            if (!AC::ReadPod(in, nc, err)) return false;
            if (nc > 10000u) return AC::Fail(err, "channel count exceeds limit");
            c.channels.resize(nc);
            for (uint32_t i = 0; i < nc; ++i) {
                SD::AnimChannel ch;
                if (!AC::ReadString(in, ch.targetPath, err)) return false;
                if (!AC::ReadString(in, ch.boneName, err)) return false;
                uint8_t interp = 0;
                if (!AC::ReadPod(in, interp, err)) return false;
                ch.interp = (interp <= 2) ? (SD::AnimInterp)interp : SD::AnimInterp::Linear;
                uint8_t kind = 0;
                if (!AC::ReadPod(in, kind, err)) return false;
                uint32_t nk = 0;
                if (!AC::ReadPod(in, nk, err)) return false;
                if (nk > 1000000u) return AC::Fail(err, "key count exceeds limit");
                if (kind == 0) {
                    ch.vecKeys.resize(nk);
                    for (uint32_t k = 0; k < nk; ++k) {
                        if (!AC::ReadPod(in, ch.vecKeys[k].time, err)) return false;
                        if (!AC::ReadVec3(in, ch.vecKeys[k].value, err)) return false;
                        if (!AC::ReadVec3(in, ch.vecKeys[k].inTangent, err)) return false;
                        if (!AC::ReadVec3(in, ch.vecKeys[k].outTangent, err)) return false;
                    }
                }
                else {
                    ch.quatKeys.resize(nk);
                    for (uint32_t k = 0; k < nk; ++k) {
                        if (!AC::ReadPod(in, ch.quatKeys[k].time, err)) return false;
                        if (!AC::ReadQuat(in, ch.quatKeys[k].value, err)) return false;
                        if (!AC::ReadQuat(in, ch.quatKeys[k].inTangent, err)) return false;
                        if (!AC::ReadQuat(in, ch.quatKeys[k].outTangent, err)) return false;
                    }
                }
                c.channels[i] = std::move(ch);
            }
            in.close();
            return true;
        }
    }
}
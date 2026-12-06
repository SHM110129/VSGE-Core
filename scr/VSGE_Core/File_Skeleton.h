#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "File_AnimCommon.h"

namespace File_Operator {
    namespace SkelFile {
        namespace SD = Mathematics_and_Physics::SceneData;
        namespace AC = File_Operator::AnimCommon;

        static const char kMagic[4] = { 'S','K','E','L' };

        static bool Write(const SD::Skeleton& s, const char* path, std::string& err) {
            std::string verr;
            if (!SD::AnimValidateSkeleton(s, verr)) return AC::Fail(err, verr);
            std::ofstream out(path, std::ios::binary);
            if (!out.is_open()) return AC::Fail(err, "cannot open file for write");
            if (!AC::WriteHeader(out, kMagic, err)) return false;
            if (!AC::WriteString(out, s.name, err)) return false;
            if (!AC::WritePod(out, (uint32_t)s.bones.size(), err)) return false;
            for (const auto& b : s.bones) {
                if (!AC::WriteString(out, b.name, err)) return false;
                if (!AC::WritePod(out, b.parent, err)) return false;
                if (!AC::WriteVec3(out, b.translation, err)) return false;
                if (!AC::WriteQuat(out, b.rotation, err)) return false;
                if (!AC::WriteVec3(out, b.scale, err)) return false;
                if (!AC::WriteMat4(out, b.invBindMatrix, err)) return false;
                // MMD append-bone features (PMX append / fixed axis / local axis / IK flag)
                if (!AC::WritePod(out, b.appendParent, err)) return false;
                if (!AC::WritePod(out, b.appendRatio, err)) return false;
                if (!AC::WritePod(out, b.appendLocal, err)) return false;
                if (!AC::WritePod(out, b.appendRotation, err)) return false;
                if (!AC::WritePod(out, b.appendTranslation, err)) return false;
                if (!AC::WritePod(out, b.hasFixedAxis, err)) return false;
                if (!AC::WriteVec3(out, b.fixedAxis, err)) return false;
                if (!AC::WritePod(out, b.hasLocalFrame, err)) return false;
                if (!AC::WriteVec3(out, b.localX, err)) return false;
                if (!AC::WriteVec3(out, b.localZ, err)) return false;
                if (!AC::WritePod(out, b.hasIk, err)) return false;
            }
            // IK chains (raw PMX chains of arbitrary length with per-link limits)
            if (!AC::WritePod(out, (uint32_t)s.iks.size(), err)) return false;
            for (const auto& ik : s.iks) {
                if (!AC::WritePod(out, ik.targetBone, err)) return false;
                if (!AC::WritePod(out, ik.loopCount, err)) return false;
                if (!AC::WritePod(out, ik.angleLimit, err)) return false;
                if (!AC::WritePod(out, (uint32_t)ik.links.size(), err)) return false;
                for (const auto& l : ik.links) {
                    if (!AC::WritePod(out, l.bone, err)) return false;
                    if (!AC::WritePod(out, l.hasLimit, err)) return false;
                    if (!AC::WriteVec3(out, l.limitLow, err)) return false;
                    if (!AC::WriteVec3(out, l.limitHigh, err)) return false;
                }
            }
            out.close();
            return true;
        }
        static bool Read(SD::Skeleton& s, const char* path, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return AC::Fail(err, "cannot open file for read");
            if (!AC::ReadHeader(in, kMagic, err)) return false;
            if (!AC::ReadString(in, s.name, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 256) return AC::Fail(err, "skeleton bone count exceeds limit (256)");
            s.bones.resize(n);
            for (uint32_t i = 0; i < n; ++i) {
                SD::Bone b;
                if (!AC::ReadString(in, b.name, err)) return false;
                if (!AC::ReadPod(in, b.parent, err)) return false;
                if (!AC::ReadVec3(in, b.translation, err)) return false;
                if (!AC::ReadQuat(in, b.rotation, err)) return false;
                if (!AC::ReadVec3(in, b.scale, err)) return false;
                if (!AC::ReadMat4(in, b.invBindMatrix, err)) return false;
                if (!AC::ReadPod(in, b.appendParent, err)) return false;
                if (!AC::ReadPod(in, b.appendRatio, err)) return false;
                if (!AC::ReadPod(in, b.appendLocal, err)) return false;
                if (!AC::ReadPod(in, b.appendRotation, err)) return false;
                if (!AC::ReadPod(in, b.appendTranslation, err)) return false;
                if (!AC::ReadPod(in, b.hasFixedAxis, err)) return false;
                if (!AC::ReadVec3(in, b.fixedAxis, err)) return false;
                if (!AC::ReadPod(in, b.hasLocalFrame, err)) return false;
                if (!AC::ReadVec3(in, b.localX, err)) return false;
                if (!AC::ReadVec3(in, b.localZ, err)) return false;
                if (!AC::ReadPod(in, b.hasIk, err)) return false;
                s.bones[i] = std::move(b);
            }
            uint32_t nik = 0;
            if (!AC::ReadPod(in, nik, err)) return false;
            if (nik > 256u) return AC::Fail(err, "ik chain count exceeds limit (256)");
            s.iks.resize(nik);
            for (uint32_t k = 0; k < nik; ++k) {
                auto& ik = s.iks[k];
                if (!AC::ReadPod(in, ik.targetBone, err)) return false;
                if (!AC::ReadPod(in, ik.loopCount, err)) return false;
                if (!AC::ReadPod(in, ik.angleLimit, err)) return false;
                uint32_t nl = 0;
                if (!AC::ReadPod(in, nl, err)) return false;
                if (nl > 256u) return AC::Fail(err, "ik link count exceeds limit (256)");
                ik.links.resize(nl);
                for (uint32_t l = 0; l < nl; ++l) {
                    if (!AC::ReadPod(in, ik.links[l].bone, err)) return false;
                    if (!AC::ReadPod(in, ik.links[l].hasLimit, err)) return false;
                    if (!AC::ReadVec3(in, ik.links[l].limitLow, err)) return false;
                    if (!AC::ReadVec3(in, ik.links[l].limitHigh, err)) return false;
                }
            }
            in.close();
            if (!SD::AnimValidateSkeleton(s, err)) return false;
            return true;
        }
    }
}
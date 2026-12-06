#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "File_AnimCommon.h"

namespace File_Operator {
    namespace CharFile {
        namespace SD = Mathematics_and_Physics::SceneData;
        namespace AC = File_Operator::AnimCommon;

        static const char kMagic[4] = { 'C','H','A','R' };

        // ---- Local helpers: int / uint8 vectors (AnimCommon does not provide these two)
        static bool WriteInts(std::ofstream& out, const std::vector<int>& v, uint32_t maxCount, std::string& err) {
            if (v.size() > maxCount) return AC::Fail(err, "int vector count exceeds limit");
            const uint32_t n = (uint32_t)v.size();
            if (!AC::WritePod(out, n, err)) return false;
            if (n && !out.write((const char*)v.data(), (std::streamsize)(n * sizeof(int)))) return AC::Fail(err, "write ints failed");
            return true;
        }
        static bool ReadInts(std::ifstream& in, std::vector<int>& v, uint32_t maxCount, std::string& err) {
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > maxCount) return AC::Fail(err, "int vector count exceeds limit");
            if (!AC::Guard((size_t)n * sizeof(int), err)) return false;
            v.resize(n);
            if (n && !in.read((char*)v.data(), (std::streamsize)(n * sizeof(int)))) return AC::Fail(err, "read ints failed");
            return true;
        }
        static bool WriteBytes(std::ofstream& out, const std::vector<uint8_t>& v, uint32_t maxCount, std::string& err) {
            if (v.size() > maxCount) return AC::Fail(err, "byte vector count exceeds limit");
            const uint32_t n = (uint32_t)v.size();
            if (!AC::WritePod(out, n, err)) return false;
            if (n && !out.write((const char*)v.data(), (std::streamsize)n)) return AC::Fail(err, "write bytes failed");
            return true;
        }
        static bool ReadBytes(std::ifstream& in, std::vector<uint8_t>& v, uint32_t maxCount, std::string& err) {
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > maxCount) return AC::Fail(err, "byte vector count exceeds limit");
            if (!AC::Guard((size_t)n, err)) return false;
            v.resize(n);
            if (n && !in.read((char*)v.data(), (std::streamsize)n)) return AC::Fail(err, "read bytes failed");
            return true;
        }

        // ---- Sub-structures ----
        static bool WriteBone(std::ofstream& out, const SD::Bone& b, std::string& err) {
            if (!AC::WriteString(out, b.name, err)) return false;
            if (!AC::WritePod(out, b.parent, err)) return false;
            if (!AC::WriteVec3(out, b.translation, err)) return false;
            if (!AC::WriteQuat(out, b.rotation, err)) return false;
            if (!AC::WriteVec3(out, b.scale, err)) return false;
            if (!AC::WriteMat4(out, b.invBindMatrix, err)) return false;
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
            return AC::WritePod(out, b.hasIk, err);
        }
        static bool ReadBone(std::ifstream& in, SD::Bone& b, std::string& err) {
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
            return AC::ReadPod(in, b.hasIk, err);
        }
        static bool WriteSkeleton(std::ofstream& out, const SD::Skeleton& s, std::string& err) {
            if (!AC::WriteString(out, s.name, err)) return false;
            if (s.bones.size() > 256) return AC::Fail(err, "skeleton bone count exceeds limit (256)");
            if (!AC::WritePod(out, (uint32_t)s.bones.size(), err)) return false;
            for (const auto& b : s.bones)
                if (!WriteBone(out, b, err)) return false;
            if (s.iks.size() > 256u) return AC::Fail(err, "ik chain count exceeds limit (256)");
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
            return true;
        }
        static bool ReadSkeleton(std::ifstream& in, SD::Skeleton& s, std::string& err) {
            if (!AC::ReadString(in, s.name, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 256) return AC::Fail(err, "skeleton bone count exceeds limit (256)");
            s.bones.resize(n);
            for (uint32_t i = 0; i < n; ++i)
                if (!ReadBone(in, s.bones[i], err)) return false;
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
            return SD::AnimValidateSkeleton(s, err);
        }
        static bool WriteMorphTarget(std::ofstream& out, const SD::MorphTarget& mt, std::string& err) {
            if (!AC::WriteString(out, mt.name, err)) return false;
            if (!AC::WriteVec3s(out, mt.positionDelta, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, mt.normalDelta, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, mt.tangentDelta, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, mt.uvDelta, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, mt.uvDelta1, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, mt.uvDelta2, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, mt.uvDelta3, 1000000u, err)) return false;
            return AC::WriteTexCoords(out, mt.uvDelta4, 1000000u, err);
        }
        static bool ReadMorphTarget(std::ifstream& in, SD::MorphTarget& mt, std::string& err) {
            if (!AC::ReadString(in, mt.name, err)) return false;
            if (!AC::ReadVec3s(in, mt.positionDelta, 1000000u, err)) return false;
            if (!AC::ReadVec3s(in, mt.normalDelta, 1000000u, err)) return false;
            if (!AC::ReadVec3s(in, mt.tangentDelta, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, mt.uvDelta, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, mt.uvDelta1, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, mt.uvDelta2, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, mt.uvDelta3, 1000000u, err)) return false;
            return AC::ReadTexCoords(in, mt.uvDelta4, 1000000u, err);
        }
        static bool WriteSkinnedMesh(std::ofstream& out, const SD::SkinnedMesh& m, std::string& err) {
            if (m.vertices.size() != m.normals.size() || m.vertices.size() != m.skin.size())
                return AC::Fail(err, "skinned mesh array size mismatch");
            if (m.jointNames.size() > 256) return AC::Fail(err, "joint name count exceeds limit (256)");
            if (m.dqsMask.size() && m.dqsMask.size() != m.jointNames.size())
                return AC::Fail(err, "dqsMask size mismatch");
            {
                const bool sdefEmpty = m.sdefC.empty() && m.sdefR0.empty() && m.sdefR1.empty();
                const bool sdefFull = m.sdefC.size() == m.vertices.size() &&
                    m.sdefR0.size() == m.vertices.size() && m.sdefR1.size() == m.vertices.size();
                if (!sdefEmpty && !sdefFull) return AC::Fail(err, "sdef vector size mismatch");
            }
            if (!AC::WriteString(out, m.name, err)) return false;
            if (!AC::WritePod(out, m.materialId, err)) return false;
            if (!AC::WriteStrings(out, m.jointNames, 256u, err)) return false;
            if (!AC::WriteVec3s(out, m.vertices, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, m.normals, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, m.tangents, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, m.uvs, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, m.uvs1, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, m.uvs2, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, m.uvs3, 1000000u, err)) return false;
            if (!AC::WriteTexCoords(out, m.uvs4, 1000000u, err)) return false;
            if (!AC::WriteInt3s(out, m.triangles, 1000000u, err)) return false;
            for (const auto& sv : m.skin) {
                for (int k = 0; k < 4; ++k) {
                    if (!AC::WritePod(out, sv.inf[k].joint, err)) return false;
                    if (!AC::WritePod(out, sv.inf[k].weight, err)) return false;
                }
                if (!AC::WritePod(out, sv.sdef, err)) return false;
            }
            if (!WriteBytes(out, m.dqsMask, 256u, err)) return false;
            if (!AC::WriteVec3s(out, m.sdefC, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, m.sdefR0, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, m.sdefR1, 1000000u, err)) return false;
            if (m.morphs.size() > 1000000u) return AC::Fail(err, "morph count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)m.morphs.size(), err)) return false;
            for (const auto& mt : m.morphs)
                if (!WriteMorphTarget(out, mt, err)) return false;
            return true;
        }
        static bool ReadSkinnedMesh(std::ifstream& in, SD::SkinnedMesh& m, std::string& err) {
            if (!AC::ReadString(in, m.name, err)) return false;
            if (!AC::ReadPod(in, m.materialId, err)) return false;
            if (!AC::ReadStrings(in, m.jointNames, 256u, err)) return false;
            if (!AC::ReadVec3s(in, m.vertices, 1000000u, err)) return false;
            if (!AC::ReadVec3s(in, m.normals, 1000000u, err)) return false;
            if (!AC::ReadVec3s(in, m.tangents, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, m.uvs, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, m.uvs1, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, m.uvs2, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, m.uvs3, 1000000u, err)) return false;
            if (!AC::ReadTexCoords(in, m.uvs4, 1000000u, err)) return false;
            if (!AC::ReadInt3s(in, m.triangles, 1000000u, err)) return false;
            m.skin.resize(m.vertices.size());
            for (size_t i = 0; i < m.skin.size(); ++i) {
                for (int k = 0; k < 4; ++k) {
                    if (!AC::ReadPod(in, m.skin[i].inf[k].joint, err)) return false;
                    if (!AC::ReadPod(in, m.skin[i].inf[k].weight, err)) return false;
                }
                if (!AC::ReadPod(in, m.skin[i].sdef, err)) return false;
                if (!SD::AnimValidateSkinVertex(m.skin[i], (int)i, err)) return false;
            }
            if (!ReadBytes(in, m.dqsMask, 256u, err)) return false;
            if (!AC::ReadVec3s(in, m.sdefC, 1000000u, err)) return false;
            if (!AC::ReadVec3s(in, m.sdefR0, 1000000u, err)) return false;
            if (!AC::ReadVec3s(in, m.sdefR1, 1000000u, err)) return false;
            {
                const bool sdefEmpty = m.sdefC.empty() && m.sdefR0.empty() && m.sdefR1.empty();
                const bool sdefFull = m.sdefC.size() == m.vertices.size() &&
                    m.sdefR0.size() == m.vertices.size() && m.sdefR1.size() == m.vertices.size();
                if (!sdefEmpty && !sdefFull) return AC::Fail(err, "sdef vector size mismatch");
            }
            uint32_t nm = 0;
            if (!AC::ReadPod(in, nm, err)) return false;
            if (nm > 1000000u) return AC::Fail(err, "morph count exceeds limit");
            m.morphs.resize(nm);
            for (uint32_t t = 0; t < nm; ++t) {
                if (!ReadMorphTarget(in, m.morphs[t], err)) return false;
                if (m.morphs[t].positionDelta.size() && m.morphs[t].positionDelta.size() != m.vertices.size())
                    return AC::Fail(err, "morph target position delta size mismatch");
            }
            if (m.vertices.size() != m.normals.size() || m.vertices.size() != m.skin.size())
                return AC::Fail(err, "skinned mesh array size mismatch");
            if (m.dqsMask.size() && m.dqsMask.size() != m.jointNames.size())
                return AC::Fail(err, "dqsMask size mismatch");
            return true;
        }

        static bool WriteAnimVec3Key(std::ofstream& out, const SD::AnimVec3Key& k, std::string& err) {
            if (!AC::WritePod(out, k.time, err)) return false;
            if (!AC::WriteVec3(out, k.value, err)) return false;
            if (!AC::WriteVec3(out, k.inTangent, err)) return false;
            return AC::WriteVec3(out, k.outTangent, err);
        }
        static bool ReadAnimVec3Key(std::ifstream& in, SD::AnimVec3Key& k, std::string& err) {
            if (!AC::ReadPod(in, k.time, err)) return false;
            if (!AC::ReadVec3(in, k.value, err)) return false;
            if (!AC::ReadVec3(in, k.inTangent, err)) return false;
            return AC::ReadVec3(in, k.outTangent, err);
        }
        static bool WriteAnimQuatKey(std::ofstream& out, const SD::AnimQuatKey& k, std::string& err) {
            if (!AC::WritePod(out, k.time, err)) return false;
            if (!AC::WriteQuat(out, k.value, err)) return false;
            if (!AC::WriteQuat(out, k.inTangent, err)) return false;
            return AC::WriteQuat(out, k.outTangent, err);
        }
        static bool ReadAnimQuatKey(std::ifstream& in, SD::AnimQuatKey& k, std::string& err) {
            if (!AC::ReadPod(in, k.time, err)) return false;
            if (!AC::ReadQuat(in, k.value, err)) return false;
            if (!AC::ReadQuat(in, k.inTangent, err)) return false;
            return AC::ReadQuat(in, k.outTangent, err);
        }
        static bool WriteAnimChannel(std::ofstream& out, const SD::AnimChannel& c, std::string& err) {
            if (!AC::WriteString(out, c.targetPath, err)) return false;
            if (!AC::WritePod(out, c.boneIndex, err)) return false;
            if (!AC::WriteString(out, c.boneName, err)) return false;
            if (!AC::WritePod(out, (uint32_t)c.interp, err)) return false;
            if (c.vecKeys.size() > 1000000u) return AC::Fail(err, "vec key count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)c.vecKeys.size(), err)) return false;
            for (const auto& k : c.vecKeys)
                if (!WriteAnimVec3Key(out, k, err)) return false;
            if (c.quatKeys.size() > 1000000u) return AC::Fail(err, "quat key count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)c.quatKeys.size(), err)) return false;
            for (const auto& k : c.quatKeys)
                if (!WriteAnimQuatKey(out, k, err)) return false;
            return true;
        }
        static bool ReadAnimChannel(std::ifstream& in, SD::AnimChannel& c, std::string& err) {
            if (!AC::ReadString(in, c.targetPath, err)) return false;
            if (!AC::ReadPod(in, c.boneIndex, err)) return false;
            if (!AC::ReadString(in, c.boneName, err)) return false;
            uint32_t ip = 0;
            if (!AC::ReadPod(in, ip, err)) return false;
            c.interp = (SD::AnimInterp)ip;
            uint32_t nv = 0;
            if (!AC::ReadPod(in, nv, err)) return false;
            if (nv > 1000000u) return AC::Fail(err, "vec key count exceeds limit");
            c.vecKeys.resize(nv);
            for (uint32_t i = 0; i < nv; ++i)
                if (!ReadAnimVec3Key(in, c.vecKeys[i], err)) return false;
            uint32_t nq = 0;
            if (!AC::ReadPod(in, nq, err)) return false;
            if (nq > 1000000u) return AC::Fail(err, "quat key count exceeds limit");
            c.quatKeys.resize(nq);
            for (uint32_t i = 0; i < nq; ++i)
                if (!ReadAnimQuatKey(in, c.quatKeys[i], err)) return false;
            return true;
        }
        static bool WriteAnimClip(std::ofstream& out, const SD::AnimClip& c, std::string& err) {
            if (!AC::WriteString(out, c.name, err)) return false;
            if (!AC::WritePod(out, c.duration, err)) return false;
            if (c.channels.size() > 1000000u) return AC::Fail(err, "channel count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)c.channels.size(), err)) return false;
            for (const auto& ch : c.channels)
                if (!WriteAnimChannel(out, ch, err)) return false;
            return true;
        }
        static bool ReadAnimClip(std::ifstream& in, SD::AnimClip& c, std::string& err) {
            if (!AC::ReadString(in, c.name, err)) return false;
            if (!AC::ReadPod(in, c.duration, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000000u) return AC::Fail(err, "channel count exceeds limit");
            c.channels.resize(n);
            for (uint32_t i = 0; i < n; ++i)
                if (!ReadAnimChannel(in, c.channels[i], err)) return false;
            return true;
        }

        static bool WriteMaterial(std::ofstream& out, const SD::Material& m, std::string& err) {
            if (!AC::WriteVec3(out, m.albedo, err)) return false;
            if (!AC::WritePod(out, m.roughness, err)) return false;
            if (!AC::WritePod(out, m.metallic, err)) return false;
            if (!AC::WritePod(out, m.ao, err)) return false;
            if (!AC::WriteVec3(out, m.emissive, err)) return false;
            if (!AC::WritePod(out, m.opacity, err)) return false;
            if (!AC::WritePod(out, m.albedoTex, err)) return false;
            if (!AC::WritePod(out, m.roughnessTex, err)) return false;
            if (!AC::WritePod(out, m.metallicTex, err)) return false;
            if (!AC::WritePod(out, m.aoTex, err)) return false;
            if (!AC::WritePod(out, m.emissiveTex, err)) return false;
            if (!AC::WritePod(out, m.opacityTex, err)) return false;
            if (!AC::WritePod(out, (uint32_t)m.transparency, err)) return false;
            if (!AC::WritePod(out, m.normalTex, err)) return false;
            if (!AC::WriteVec3(out, m.normalDir, err)) return false;
            if (!AC::WritePod(out, m.normalStrength, err)) return false;
            if (!AC::WritePod(out, m.subsurface, err)) return false;
            if (!AC::WriteVec3(out, m.subsurfaceColor, err)) return false;
            if (!AC::WritePod(out, m.scatterDistance, err)) return false;
            if (!AC::WritePod(out, m.thicknessTex, err)) return false;
            if (!AC::WriteVec3(out, m.sigmaA, err)) return false;
            return AC::WriteVec3(out, m.sigmaSPrime, err);
        }
        static bool ReadMaterial(std::ifstream& in, SD::Material& m, std::string& err) {
            if (!AC::ReadVec3(in, m.albedo, err)) return false;
            if (!AC::ReadPod(in, m.roughness, err)) return false;
            if (!AC::ReadPod(in, m.metallic, err)) return false;
            if (!AC::ReadPod(in, m.ao, err)) return false;
            if (!AC::ReadVec3(in, m.emissive, err)) return false;
            if (!AC::ReadPod(in, m.opacity, err)) return false;
            if (!AC::ReadPod(in, m.albedoTex, err)) return false;
            if (!AC::ReadPod(in, m.roughnessTex, err)) return false;
            if (!AC::ReadPod(in, m.metallicTex, err)) return false;
            if (!AC::ReadPod(in, m.aoTex, err)) return false;
            if (!AC::ReadPod(in, m.emissiveTex, err)) return false;
            if (!AC::ReadPod(in, m.opacityTex, err)) return false;
            uint32_t tr = 0;
            if (!AC::ReadPod(in, tr, err)) return false;
            m.transparency = (SD::TransparencyMode)tr;
            if (!AC::ReadPod(in, m.normalTex, err)) return false;
            if (!AC::ReadVec3(in, m.normalDir, err)) return false;
            if (!AC::ReadPod(in, m.normalStrength, err)) return false;
            if (!AC::ReadPod(in, m.subsurface, err)) return false;
            if (!AC::ReadVec3(in, m.subsurfaceColor, err)) return false;
            if (!AC::ReadPod(in, m.scatterDistance, err)) return false;
            if (!AC::ReadPod(in, m.thicknessTex, err)) return false;
            if (!AC::ReadVec3(in, m.sigmaA, err)) return false;
            return AC::ReadVec3(in, m.sigmaSPrime, err);
        }

        static bool WriteEyeBallRecord(std::ofstream& out, const SD::EyeBallRecord& e, std::string& err) {
            if (!AC::WritePod(out, e.materialId, err)) return false;
            if (!AC::WritePod(out, e.boneId, err)) return false;
            if (!AC::WriteString(out, e.boneName, err)) return false;
            if (!AC::WriteVec3(out, e.centerLocal, err)) return false;
            if (!AC::WriteVec3(out, e.axisLocal, err)) return false;
            return AC::WritePod(out, e.irisRadius, err);
        }
        static bool ReadEyeBallRecord(std::ifstream& in, SD::EyeBallRecord& e, std::string& err) {
            if (!AC::ReadPod(in, e.materialId, err)) return false;
            if (!AC::ReadPod(in, e.boneId, err)) return false;
            if (!AC::ReadString(in, e.boneName, err)) return false;
            if (!AC::ReadVec3(in, e.centerLocal, err)) return false;
            if (!AC::ReadVec3(in, e.axisLocal, err)) return false;
            return AC::ReadPod(in, e.irisRadius, err);
        }
        static bool WriteHighLightParam(std::ofstream& out, const SD::HighLightParam& p, std::string& err) {
            if (!AC::WriteVec3(out, p.color, err)) return false;
            if (!AC::WritePod(out, p.intensity, err)) return false;
            if (!AC::WritePod(out, p.radius, err)) return false;
            if (!AC::WritePod(out, p.softness, err)) return false;
            return AC::WriteVec3(out, p.offset, err);
        }
        static bool ReadHighLightParam(std::ifstream& in, SD::HighLightParam& p, std::string& err) {
            if (!AC::ReadVec3(in, p.color, err)) return false;
            if (!AC::ReadPod(in, p.intensity, err)) return false;
            if (!AC::ReadPod(in, p.radius, err)) return false;
            if (!AC::ReadPod(in, p.softness, err)) return false;
            return AC::ReadVec3(in, p.offset, err);
        }
        static bool WriteIrisMaskCfg(std::ofstream& out, const SD::IrisMaskCfg& c, std::string& err) {
            if (!AC::WritePod(out, c.enabled, err)) return false;
            if (!AC::WritePod(out, c.radius, err)) return false;
            if (!AC::WritePod(out, c.softness, err)) return false;
            return AC::WritePod(out, c.prebakeSize, err);
        }
        static bool ReadIrisMaskCfg(std::ifstream& in, SD::IrisMaskCfg& c, std::string& err) {
            if (!AC::ReadPod(in, c.enabled, err)) return false;
            if (!AC::ReadPod(in, c.radius, err)) return false;
            if (!AC::ReadPod(in, c.softness, err)) return false;
            return AC::ReadPod(in, c.prebakeSize, err);
        }
        static bool WriteEyeballHighlightCfg(std::ofstream& out, const SD::EyeballHighlightCfg& c, std::string& err) {
            if (!AC::WritePod(out, (uint32_t)c.mode, err)) return false;
            if (!AC::WritePod(out, c.textureIndex, err)) return false;
            if (c.eyes.size() > 1000000u) return AC::Fail(err, "eye count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)c.eyes.size(), err)) return false;
            for (const auto& e : c.eyes)
                if (!WriteEyeBallRecord(out, e, err)) return false;
            if (!WriteHighLightParam(out, c.primary, err)) return false;
            if (!WriteHighLightParam(out, c.secondary, err)) return false;
            if (!WriteIrisMaskCfg(out, c.iris, err)) return false;
            return AC::WriteVec3(out, c.irisColor, err);
        }
        static bool ReadEyeballHighlightCfg(std::ifstream& in, SD::EyeballHighlightCfg& c, std::string& err) {
            uint32_t mode = 0;
            if (!AC::ReadPod(in, mode, err)) return false;
            c.mode = (SD::FaceFeatureMode)mode;
            if (!AC::ReadPod(in, c.textureIndex, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000000u) return AC::Fail(err, "eye count exceeds limit");
            c.eyes.resize(n);
            for (uint32_t i = 0; i < n; ++i)
                if (!ReadEyeBallRecord(in, c.eyes[i], err)) return false;
            if (!ReadHighLightParam(in, c.primary, err)) return false;
            if (!ReadHighLightParam(in, c.secondary, err)) return false;
            if (!ReadIrisMaskCfg(in, c.iris, err)) return false;
            return AC::ReadVec3(in, c.irisColor, err);
        }
        static bool WriteHairAlphaCfg(std::ofstream& out, const SD::HairAlphaCfg& c, std::string& err) {
            if (!AC::WritePod(out, (uint32_t)c.mode, err)) return false;
            if (!AC::WritePod(out, c.textureIndex, err)) return false;
            if (!AC::WritePod(out, c.fresnelPower, err)) return false;
            if (!AC::WritePod(out, c.fresnelMinAlpha, err)) return false;
            if (!AC::WritePod(out, c.fresnelMaxAlpha, err)) return false;
            if (!AC::WritePod(out, c.tipFadeV0, err)) return false;
            if (!AC::WritePod(out, c.tipFadeV1, err)) return false;
            if (!AC::WritePod(out, (uint32_t)c.rootSource, err)) return false;
            if (!AC::WritePod(out, c.rootBoneIndex, err)) return false;
            if (!AC::WriteString(out, c.rootBoneName, err)) return false;
            if (!AC::WritePod(out, c.rootDistanceMin, err)) return false;
            if (!AC::WritePod(out, c.rootDistanceMax, err)) return false;
            if (!AC::WritePod(out, c.ditherEnabled, err)) return false;
            if (!AC::WritePod(out, c.ditherSize, err)) return false;
            if (!AC::WritePod(out, c.ditherScale, err)) return false;
            if (!AC::WritePod(out, c.taaAware, err)) return false;
            return WriteInts(out, c.hairMaterialIds, 1000000u, err);
        }
        static bool ReadHairAlphaCfg(std::ifstream& in, SD::HairAlphaCfg& c, std::string& err) {
            uint32_t mode = 0;
            if (!AC::ReadPod(in, mode, err)) return false;
            c.mode = (SD::FaceFeatureMode)mode;
            if (!AC::ReadPod(in, c.textureIndex, err)) return false;
            if (!AC::ReadPod(in, c.fresnelPower, err)) return false;
            if (!AC::ReadPod(in, c.fresnelMinAlpha, err)) return false;
            if (!AC::ReadPod(in, c.fresnelMaxAlpha, err)) return false;
            if (!AC::ReadPod(in, c.tipFadeV0, err)) return false;
            if (!AC::ReadPod(in, c.tipFadeV1, err)) return false;
            uint32_t rs = 0;
            if (!AC::ReadPod(in, rs, err)) return false;
            c.rootSource = (SD::HairRootSource)rs;
            if (!AC::ReadPod(in, c.rootBoneIndex, err)) return false;
            if (!AC::ReadString(in, c.rootBoneName, err)) return false;
            if (!AC::ReadPod(in, c.rootDistanceMin, err)) return false;
            if (!AC::ReadPod(in, c.rootDistanceMax, err)) return false;
            if (!AC::ReadPod(in, c.ditherEnabled, err)) return false;
            if (!AC::ReadPod(in, c.ditherSize, err)) return false;
            if (!AC::ReadPod(in, c.ditherScale, err)) return false;
            if (!AC::ReadPod(in, c.taaAware, err)) return false;
            return ReadInts(in, c.hairMaterialIds, 1000000u, err);
        }
        static bool WriteFaceShadowCfg(std::ofstream& out, const SD::FaceShadowCfg& c, std::string& err) {
            if (!AC::WritePod(out, (uint32_t)c.mode, err)) return false;
            if (!AC::WriteString(out, c.headBoneName, err)) return false;
            if (!AC::WritePod(out, c.headBoneId, err)) return false;
            if (!AC::WritePod(out, c.textureIndex, err)) return false;
            if (!AC::WritePod(out, c.lightFollow, err)) return false;
            if (!AC::WritePod(out, c.maskWidth, err)) return false;
            if (!AC::WritePod(out, c.maskHeight, err)) return false;
            if (!AC::WritePod(out, c.softness, err)) return false;
            if (!AC::WritePod(out, c.strength, err)) return false;
            if (!AC::WritePod(out, c.selfShadowBias, err)) return false;
            if (!AC::WritePod(out, c.maxDistance, err)) return false;
            if (!AC::WritePod(out, c.hairlineUp, err)) return false;
            if (!AC::WritePod(out, c.hairlineForward, err)) return false;
            if (!AC::WritePod(out, c.faceHalfWidth, err)) return false;
            if (!AC::WritePod(out, c.faceHeight, err)) return false;
            if (!AC::WritePod(out, c.bandDepth, err)) return false;
            return AC::WritePod(out, c.lateralSoft, err);
        }
        static bool ReadFaceShadowCfg(std::ifstream& in, SD::FaceShadowCfg& c, std::string& err) {
            uint32_t mode = 0;
            if (!AC::ReadPod(in, mode, err)) return false;
            c.mode = (SD::FaceFeatureMode)mode;
            if (!AC::ReadString(in, c.headBoneName, err)) return false;
            if (!AC::ReadPod(in, c.headBoneId, err)) return false;
            if (!AC::ReadPod(in, c.textureIndex, err)) return false;
            if (!AC::ReadPod(in, c.lightFollow, err)) return false;
            if (!AC::ReadPod(in, c.maskWidth, err)) return false;
            if (!AC::ReadPod(in, c.maskHeight, err)) return false;
            if (!AC::ReadPod(in, c.softness, err)) return false;
            if (!AC::ReadPod(in, c.strength, err)) return false;
            if (!AC::ReadPod(in, c.selfShadowBias, err)) return false;
            if (!AC::ReadPod(in, c.maxDistance, err)) return false;
            if (!AC::ReadPod(in, c.hairlineUp, err)) return false;
            if (!AC::ReadPod(in, c.hairlineForward, err)) return false;
            if (!AC::ReadPod(in, c.faceHalfWidth, err)) return false;
            if (!AC::ReadPod(in, c.faceHeight, err)) return false;
            if (!AC::ReadPod(in, c.bandDepth, err)) return false;
            return AC::ReadPod(in, c.lateralSoft, err);
        }
        static bool WriteFaceConfig(std::ofstream& out, const SD::FaceConfig& c, std::string& err) {
            if (!WriteEyeballHighlightCfg(out, c.eyeballHighlight, err)) return false;
            if (!WriteHairAlphaCfg(out, c.hairAlpha, err)) return false;
            return WriteFaceShadowCfg(out, c.faceShadow, err);
        }
        static bool ReadFaceConfig(std::ifstream& in, SD::FaceConfig& c, std::string& err) {
            if (!ReadEyeballHighlightCfg(in, c.eyeballHighlight, err)) return false;
            if (!ReadHairAlphaCfg(in, c.hairAlpha, err)) return false;
            return ReadFaceShadowCfg(in, c.faceShadow, err);
        }

        static bool WriteCharacterDefinition(std::ofstream& out, const SD::CharacterDefinition& c, std::string& err) {
            if (!AC::WriteString(out, c.id, err)) return false;
            if (!AC::WriteString(out, c.name, err)) return false;
            if (!AC::WritePod(out, c.version, err)) return false;
            if (!AC::WritePod(out, c.skeletonId, err)) return false;
            if (!AC::WritePod(out, c.meshId, err)) return false;
            if (!AC::WriteString(out, c.skeletonRef, err)) return false;
            if (!AC::WriteString(out, c.meshRef, err)) return false;
            if (!WriteInts(out, c.meshIds, 1000000u, err)) return false;
            if (!AC::WriteStrings(out, c.meshRefs, 1000000u, err)) return false;
            if (!WriteInts(out, c.materialIds, 1000000u, err)) return false;
            if (!AC::WriteStrings(out, c.materialRefs, 1000000u, err)) return false;
            if (!AC::WriteStrings(out, c.animClipIds, 1000000u, err)) return false;
            if (!AC::WriteString(out, c.faceConfigId, err)) return false;
            if (!AC::WriteStrings(out, c.attachmentIds, 1000000u, err)) return false;
            if (!AC::WriteString(out, c.ikConfigId, err)) return false;
            return AC::WriteString(out, c.gaitConfigId, err);
        }
        static bool ReadCharacterDefinition(std::ifstream& in, SD::CharacterDefinition& c, std::string& err) {
            if (!AC::ReadString(in, c.id, err)) return false;
            if (!AC::ReadString(in, c.name, err)) return false;
            if (!AC::ReadPod(in, c.version, err)) return false;
            if (!AC::ReadPod(in, c.skeletonId, err)) return false;
            if (!AC::ReadPod(in, c.meshId, err)) return false;
            if (!AC::ReadString(in, c.skeletonRef, err)) return false;
            if (!AC::ReadString(in, c.meshRef, err)) return false;
            if (!ReadInts(in, c.meshIds, 1000000u, err)) return false;
            if (!AC::ReadStrings(in, c.meshRefs, 1000000u, err)) return false;
            if (!ReadInts(in, c.materialIds, 1000000u, err)) return false;
            if (!AC::ReadStrings(in, c.materialRefs, 1000000u, err)) return false;
            if (!AC::ReadStrings(in, c.animClipIds, 1000000u, err)) return false;
            if (!AC::ReadString(in, c.faceConfigId, err)) return false;
            if (!AC::ReadStrings(in, c.attachmentIds, 1000000u, err)) return false;
            if (!AC::ReadString(in, c.ikConfigId, err)) return false;
            return AC::ReadString(in, c.gaitConfigId, err);
        }

        static bool WriteAttachment(std::ofstream& out, const SD::Attachment& a, std::string& err) {
            if (!AC::WriteString(out, a.id, err)) return false;
            if (!AC::WriteString(out, a.name, err)) return false;
            if (!AC::WritePod(out, (uint32_t)a.mode, err)) return false;
            if (!AC::WriteString(out, a.meshRef, err)) return false;
            if (!AC::WritePod(out, a.meshId, err)) return false;
            if (!AC::WriteString(out, a.boneName, err)) return false;
            if (!AC::WritePod(out, a.boneId, err)) return false;
            if (!AC::WriteVec3(out, a.localTranslation, err)) return false;
            if (!AC::WriteQuat(out, a.localRotation, err)) return false;
            if (!AC::WriteVec3(out, a.localScale, err)) return false;
            if (!AC::WritePod(out, a.mass, err)) return false;
            if (!AC::WritePod(out, a.springStiffness, err)) return false;
            if (!AC::WritePod(out, a.springDamping, err)) return false;
            return AC::WritePod(out, a.springRestLength, err);
        }
        static bool ReadAttachment(std::ifstream& in, SD::Attachment& a, std::string& err) {
            if (!AC::ReadString(in, a.id, err)) return false;
            if (!AC::ReadString(in, a.name, err)) return false;
            uint32_t mode = 0;
            if (!AC::ReadPod(in, mode, err)) return false;
            a.mode = (SD::AttachmentMode)mode;
            if (!AC::ReadString(in, a.meshRef, err)) return false;
            if (!AC::ReadPod(in, a.meshId, err)) return false;
            if (!AC::ReadString(in, a.boneName, err)) return false;
            if (!AC::ReadPod(in, a.boneId, err)) return false;
            if (!AC::ReadVec3(in, a.localTranslation, err)) return false;
            if (!AC::ReadQuat(in, a.localRotation, err)) return false;
            if (!AC::ReadVec3(in, a.localScale, err)) return false;
            if (!AC::ReadPod(in, a.mass, err)) return false;
            if (!AC::ReadPod(in, a.springStiffness, err)) return false;
            if (!AC::ReadPod(in, a.springDamping, err)) return false;
            return AC::ReadPod(in, a.springRestLength, err);
        }

        static bool WriteCollisionCapsule(std::ofstream& out, const SD::CollisionCapsule& c, std::string& err) {
            if (!AC::WriteVec3(out, c.a, err)) return false;
            if (!AC::WriteVec3(out, c.b, err)) return false;
            if (!AC::WritePod(out, c.radius, err)) return false;
            return AC::WritePod(out, c.boneId, err);
        }
        static bool ReadCollisionCapsule(std::ifstream& in, SD::CollisionCapsule& c, std::string& err) {
            if (!AC::ReadVec3(in, c.a, err)) return false;
            if (!AC::ReadVec3(in, c.b, err)) return false;
            if (!AC::ReadPod(in, c.radius, err)) return false;
            return AC::ReadPod(in, c.boneId, err);
        }
        static bool WriteConvexProxy(std::ofstream& out, const SD::ConvexProxy& p, std::string& err) {
            if (!AC::WriteVec3s(out, p.verts, 1000000u, err)) return false;
            return AC::WriteInt3s(out, p.tris, 1000000u, err);
        }
        static bool ReadConvexProxy(std::ifstream& in, SD::ConvexProxy& p, std::string& err) {
            if (!AC::ReadVec3s(in, p.verts, 1000000u, err)) return false;
            return AC::ReadInt3s(in, p.tris, 1000000u, err);
        }
        static bool WriteCharacterCollision(std::ofstream& out, const SD::CharacterCollision& c, std::string& err) {
            if (!AC::WritePod(out, c.useCapsules, err)) return false;
            if (c.capsules.size() > 1000000u) return AC::Fail(err, "capsule count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)c.capsules.size(), err)) return false;
            for (const auto& cc : c.capsules)
                if (!WriteCollisionCapsule(out, cc, err)) return false;
            if (c.boneBounds.size() > 1000000u) return AC::Fail(err, "bone bound count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)c.boneBounds.size(), err)) return false;
            for (const auto& p : c.boneBounds)
                if (!WriteConvexProxy(out, p, err)) return false;
            return true;
        }
        static bool ReadCharacterCollision(std::ifstream& in, SD::CharacterCollision& c, std::string& err) {
            if (!AC::ReadPod(in, c.useCapsules, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000000u) return AC::Fail(err, "capsule count exceeds limit");
            c.capsules.resize(n);
            for (uint32_t i = 0; i < n; ++i)
                if (!ReadCollisionCapsule(in, c.capsules[i], err)) return false;
            uint32_t m = 0;
            if (!AC::ReadPod(in, m, err)) return false;
            if (m > 1000000u) return AC::Fail(err, "bone bound count exceeds limit");
            c.boneBounds.resize(m);
            for (uint32_t i = 0; i < m; ++i)
                if (!ReadConvexProxy(in, c.boneBounds[i], err)) return false;
            return true;
        }

        static bool WriteIkChain(std::ofstream& out, const SD::IkChain& c, std::string& err) {
            if (!AC::WriteString(out, c.rootBone, err)) return false;
            if (!AC::WriteString(out, c.midBone, err)) return false;
            if (!AC::WriteString(out, c.tipBone, err)) return false;
            if (!AC::WriteVec3(out, c.pole, err)) return false;
            if (!AC::WritePod(out, c.bendSign, err)) return false;
            return AC::WritePod(out, c.tolerance, err);
        }
        static bool ReadIkChain(std::ifstream& in, SD::IkChain& c, std::string& err) {
            if (!AC::ReadString(in, c.rootBone, err)) return false;
            if (!AC::ReadString(in, c.midBone, err)) return false;
            if (!AC::ReadString(in, c.tipBone, err)) return false;
            if (!AC::ReadVec3(in, c.pole, err)) return false;
            if (!AC::ReadPod(in, c.bendSign, err)) return false;
            return AC::ReadPod(in, c.tolerance, err);
        }
        static bool WriteIkConfig(std::ofstream& out, const SD::IkConfig& c, std::string& err) {
            if (!AC::WriteString(out, c.id, err)) return false;
            if (!AC::WriteString(out, c.name, err)) return false;
            if (!AC::WritePod(out, c.enabled, err)) return false;
            if (c.chains.size() > 1000000u) return AC::Fail(err, "ik chain count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)c.chains.size(), err)) return false;
            for (const auto& ch : c.chains)
                if (!WriteIkChain(out, ch, err)) return false;
            return true;
        }
        static bool ReadIkConfig(std::ifstream& in, SD::IkConfig& c, std::string& err) {
            if (!AC::ReadString(in, c.id, err)) return false;
            if (!AC::ReadString(in, c.name, err)) return false;
            if (!AC::ReadPod(in, c.enabled, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000000u) return AC::Fail(err, "ik chain count exceeds limit");
            c.chains.resize(n);
            for (uint32_t i = 0; i < n; ++i)
                if (!ReadIkChain(in, c.chains[i], err)) return false;
            return true;
        }

        static bool WriteGaitConfig(std::ofstream& out, const SD::GaitConfig& g, std::string& err) {
            if (!AC::WriteString(out, g.id, err)) return false;
            if (!AC::WriteString(out, g.name, err)) return false;
            if (!AC::WritePod(out, (uint32_t)g.style, err)) return false;
            if (!AC::WritePod(out, g.cycleDuration, err)) return false;
            if (!AC::WritePod(out, g.stepLength, err)) return false;
            if (!AC::WritePod(out, g.stepHeight, err)) return false;
            if (!AC::WritePod(out, g.strideAngle, err)) return false;
            if (!AC::WritePod(out, g.armSwing, err)) return false;
            if (!AC::WritePod(out, g.hipSway, err)) return false;
            if (!AC::WritePod(out, g.bobHeight, err)) return false;
            if (!AC::WritePod(out, g.kneeBend, err)) return false;
            return AC::WritePod(out, g.blend, err);
        }
        static bool ReadGaitConfig(std::ifstream& in, SD::GaitConfig& g, std::string& err) {
            if (!AC::ReadString(in, g.id, err)) return false;
            if (!AC::ReadString(in, g.name, err)) return false;
            uint32_t style = 0;
            if (!AC::ReadPod(in, style, err)) return false;
            g.style = (SD::GaitStyle)style;
            if (!AC::ReadPod(in, g.cycleDuration, err)) return false;
            if (!AC::ReadPod(in, g.stepLength, err)) return false;
            if (!AC::ReadPod(in, g.stepHeight, err)) return false;
            if (!AC::ReadPod(in, g.strideAngle, err)) return false;
            if (!AC::ReadPod(in, g.armSwing, err)) return false;
            if (!AC::ReadPod(in, g.hipSway, err)) return false;
            if (!AC::ReadPod(in, g.bobHeight, err)) return false;
            if (!AC::ReadPod(in, g.kneeBend, err)) return false;
            return AC::ReadPod(in, g.blend, err);
        }

        static bool WriteMaterialMorphOffset(std::ofstream& out, const SD::MaterialMorphOffset& o, std::string& err) {
            if (!AC::WritePod(out, o.materialIndex, err)) return false;
            if (!AC::WritePod(out, o.op, err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::WritePod(out, o.diffuse[i], err)) return false;
            for (int i = 0; i < 3; ++i) if (!AC::WritePod(out, o.specular[i], err)) return false;
            if (!AC::WritePod(out, o.shininess, err)) return false;
            for (int i = 0; i < 3; ++i) if (!AC::WritePod(out, o.ambient[i], err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::WritePod(out, o.edgeColor[i], err)) return false;
            if (!AC::WritePod(out, o.edgeSize, err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::WritePod(out, o.texTint[i], err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::WritePod(out, o.sphereTint[i], err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::WritePod(out, o.toonTint[i], err)) return false;
            return true;
        }
        static bool ReadMaterialMorphOffset(std::ifstream& in, SD::MaterialMorphOffset& o, std::string& err) {
            if (!AC::ReadPod(in, o.materialIndex, err)) return false;
            if (!AC::ReadPod(in, o.op, err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::ReadPod(in, o.diffuse[i], err)) return false;
            for (int i = 0; i < 3; ++i) if (!AC::ReadPod(in, o.specular[i], err)) return false;
            if (!AC::ReadPod(in, o.shininess, err)) return false;
            for (int i = 0; i < 3; ++i) if (!AC::ReadPod(in, o.ambient[i], err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::ReadPod(in, o.edgeColor[i], err)) return false;
            if (!AC::ReadPod(in, o.edgeSize, err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::ReadPod(in, o.texTint[i], err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::ReadPod(in, o.sphereTint[i], err)) return false;
            for (int i = 0; i < 4; ++i) if (!AC::ReadPod(in, o.toonTint[i], err)) return false;
            return true;
        }
        static bool WriteMaterialMorph(std::ofstream& out, const SD::MaterialMorph& m, std::string& err) {
            if (!AC::WriteString(out, m.name, err)) return false;
            if (m.offsets.size() > 1000000u) return AC::Fail(err, "material morph offset count exceeds limit");
            if (!AC::WritePod(out, (uint32_t)m.offsets.size(), err)) return false;
            for (const auto& o : m.offsets)
                if (!WriteMaterialMorphOffset(out, o, err)) return false;
            return true;
        }
        static bool ReadMaterialMorph(std::ifstream& in, SD::MaterialMorph& m, std::string& err) {
            if (!AC::ReadString(in, m.name, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000000u) return AC::Fail(err, "material morph offset count exceeds limit");
            m.offsets.resize(n);
            for (uint32_t i = 0; i < n; ++i)
                if (!ReadMaterialMorphOffset(in, m.offsets[i], err)) return false;
            return true;
        }

        static bool WriteTexture2D(std::ofstream& out, const SD::Texture2D& t, std::string& err) {
            if (!AC::WritePod(out, t.width, err)) return false;
            if (!AC::WritePod(out, t.height, err)) return false;
            if (!AC::WritePod(out, t.channels, err)) return false;
            if (t.data.size() > ((size_t)1 << 26)) return AC::Fail(err, "texture data exceeds limit");
            if (!AC::WritePod(out, (uint32_t)t.data.size(), err)) return false;
            if (!t.data.empty() && !out.write((const char*)t.data.data(), (std::streamsize)t.data.size()))
                return AC::Fail(err, "write texture data failed");
            if (t.mips.size() > 32u) return AC::Fail(err, "mip count exceeds limit (32)");
            if (!AC::WritePod(out, (uint32_t)t.mips.size(), err)) return false;
            for (const auto& m : t.mips) {
                if (!AC::WritePod(out, m.width, err)) return false;
                if (!AC::WritePod(out, m.height, err)) return false;
                if (!AC::WritePod(out, (uint32_t)m.data.size(), err)) return false;
                if (!m.data.empty() && !out.write((const char*)m.data.data(), (std::streamsize)m.data.size()))
                    return AC::Fail(err, "write mip data failed");
            }
            return true;
        }
        static bool ReadTexture2D(std::ifstream& in, SD::Texture2D& t, std::string& err) {
            if (!AC::ReadPod(in, t.width, err)) return false;
            if (!AC::ReadPod(in, t.height, err)) return false;
            if (!AC::ReadPod(in, t.channels, err)) return false;
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > ((size_t)1 << 26)) return AC::Fail(err, "texture data exceeds limit");
            if (!AC::Guard((size_t)n, err)) return false;
            t.data.resize(n);
            if (n && !in.read((char*)t.data.data(), n)) return AC::Fail(err, "read texture data failed");
            uint32_t nm = 0;
            if (!AC::ReadPod(in, nm, err)) return false;
            if (nm > 32u) return AC::Fail(err, "mip count exceeds limit (32)");
            t.mips.resize(nm);
            for (uint32_t i = 0; i < nm; ++i) {
                if (!AC::ReadPod(in, t.mips[i].width, err)) return false;
                if (!AC::ReadPod(in, t.mips[i].height, err)) return false;
                uint32_t mlen = 0;
                if (!AC::ReadPod(in, mlen, err)) return false;
                if (!AC::Guard((size_t)mlen, err)) return false;
                t.mips[i].data.resize(mlen);
                if (mlen && !in.read((char*)t.mips[i].data.data(), mlen)) return AC::Fail(err, "read mip data failed");
            }
            return true;
        }

        // ---- Top level (magic+major+minor header, same protocol as SKEL/SKMS/ANMC) ----
        static bool Write(const SD::CharacterAssetPack& pack, const char* path, std::string& err) {
            std::ofstream out(path, std::ios::binary);
            if (!out.is_open()) return AC::Fail(err, "cannot open file for write");
            if (!AC::WriteHeader(out, kMagic, err)) return false;
            const uint32_t limits[12] = { 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000 };
            const uint32_t* L = limits;
            if (pack.skeletons.size() > L[0] || pack.skinnedMeshes.size() > L[1] ||
                pack.animClips.size() > L[2] || pack.materials.size() > L[3] ||
                pack.faceConfigs.size() > L[4] || pack.characters.size() > L[5] ||
                pack.attachments.size() > L[6] || pack.collisions.size() > L[7] ||
                pack.ikConfigs.size() > L[8] || pack.gaitConfigs.size() > L[9] ||
                pack.textures.size() > L[10] || pack.materialMorphs.size() > L[11])
                return AC::Fail(err, "asset pool count exceeds limit (1000)");

            if (!AC::WritePod(out, (uint32_t)pack.skeletons.size(), err)) return false;
            for (const auto& v : pack.skeletons) if (!WriteSkeleton(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.skinnedMeshes.size(), err)) return false;
            for (const auto& v : pack.skinnedMeshes) if (!WriteSkinnedMesh(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.animClips.size(), err)) return false;
            for (const auto& v : pack.animClips) if (!WriteAnimClip(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.materials.size(), err)) return false;
            for (const auto& v : pack.materials) if (!WriteMaterial(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.faceConfigs.size(), err)) return false;
            for (const auto& v : pack.faceConfigs) if (!WriteFaceConfig(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.characters.size(), err)) return false;
            for (const auto& v : pack.characters) if (!WriteCharacterDefinition(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.attachments.size(), err)) return false;
            for (const auto& v : pack.attachments) if (!WriteAttachment(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.collisions.size(), err)) return false;
            for (const auto& v : pack.collisions) if (!WriteCharacterCollision(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.ikConfigs.size(), err)) return false;
            for (const auto& v : pack.ikConfigs) if (!WriteIkConfig(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.gaitConfigs.size(), err)) return false;
            for (const auto& v : pack.gaitConfigs) if (!WriteGaitConfig(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.textures.size(), err)) return false;
            for (const auto& v : pack.textures) if (!WriteTexture2D(out, v, err)) return false;
            if (!AC::WritePod(out, (uint32_t)pack.materialMorphs.size(), err)) return false;
            for (const auto& v : pack.materialMorphs) if (!WriteMaterialMorph(out, v, err)) return false;
            out.close();
            return true;
        }
        static bool Read(SD::CharacterAssetPack& pack, const char* path, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return AC::Fail(err, "cannot open file for read");
            if (!AC::ReadHeader(in, kMagic, err)) return false;
            pack = SD::CharacterAssetPack();
            uint32_t n = 0;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "skeleton count exceeds limit (1000)");
            pack.skeletons.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadSkeleton(in, pack.skeletons[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "mesh count exceeds limit (1000)");
            pack.skinnedMeshes.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadSkinnedMesh(in, pack.skinnedMeshes[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "clip count exceeds limit (1000)");
            pack.animClips.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadAnimClip(in, pack.animClips[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "material count exceeds limit (1000)");
            pack.materials.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadMaterial(in, pack.materials[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "face config count exceeds limit (1000)");
            pack.faceConfigs.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadFaceConfig(in, pack.faceConfigs[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "character count exceeds limit (1000)");
            pack.characters.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadCharacterDefinition(in, pack.characters[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "attachment count exceeds limit (1000)");
            pack.attachments.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadAttachment(in, pack.attachments[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "collision count exceeds limit (1000)");
            pack.collisions.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadCharacterCollision(in, pack.collisions[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "ik config count exceeds limit (1000)");
            pack.ikConfigs.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadIkConfig(in, pack.ikConfigs[i], err)) return false;
            if (!AC::ReadPod(in, n, err)) return false;
            if (n > 1000u) return AC::Fail(err, "gait config count exceeds limit (1000)");
            pack.gaitConfigs.resize(n);
            for (uint32_t i = 0; i < n; ++i) if (!ReadGaitConfig(in, pack.gaitConfigs[i], err)) return false;
            // textures (older files lack this section: an EOF peek provides forward compatibility)
            if (in.peek() != EOF) {
                uint32_t ntex = 0;
                if (!AC::ReadPod(in, ntex, err)) return false;
                if (ntex > 1000u) return AC::Fail(err, "texture count exceeds limit (1000)");
                pack.textures.resize(ntex);
                for (uint32_t i = 0; i < ntex; ++i) if (!ReadTexture2D(in, pack.textures[i], err)) return false;
            }
            // materialMorphs (older files lack this section: an EOF peek provides forward compatibility)
            if (in.peek() != EOF) {
                uint32_t nmm = 0;
                if (!AC::ReadPod(in, nmm, err)) return false;
                if (nmm > 1000u) return AC::Fail(err, "material morph count exceeds limit (1000)");
                pack.materialMorphs.resize(nmm);
                for (uint32_t i = 0; i < nmm; ++i) if (!ReadMaterialMorph(in, pack.materialMorphs[i], err)) return false;
            }
            in.close();
            return true;
        }
    }
}
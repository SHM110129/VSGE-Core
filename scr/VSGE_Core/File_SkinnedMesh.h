#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "File_AnimCommon.h"

namespace File_Operator {
    namespace SkinMeshFile {
        namespace SD = Mathematics_and_Physics::SceneData;
        namespace AC = File_Operator::AnimCommon;

        static const char kMagic[4] = { 'S','K','M','S' };

        // ---- Local helpers: uint8 vector (AnimCommon has no such group; same semantics as CharFile) ----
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

        static bool Write(const SD::SkinnedMesh& m, const char* path, std::string& err) {
            if (m.vertices.size() != m.normals.size() || m.vertices.size() != m.skin.size()) {
                return AC::Fail(err, "skinned mesh array size mismatch");
            }
            if (m.tangents.size() && m.tangents.size() != m.vertices.size()) return AC::Fail(err, "tangent size mismatch");
            if (m.uvs.size() && m.uvs.size() != m.vertices.size()) return AC::Fail(err, "uv size mismatch");
            if (m.dqsMask.size() && m.dqsMask.size() != m.jointNames.size()) return AC::Fail(err, "dqsMask size mismatch");
            std::ofstream out(path, std::ios::binary);
            if (!out.is_open()) return AC::Fail(err, "cannot open file for write");
            if (!AC::WriteHeader(out, kMagic, err)) return false;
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
            if (!AC::WriteVec3s(out, m.sdefC, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, m.sdefR0, 1000000u, err)) return false;
            if (!AC::WriteVec3s(out, m.sdefR1, 1000000u, err)) return false;
            if (!AC::WritePod(out, (uint32_t)m.morphs.size(), err)) return false;
            for (const auto& mt : m.morphs) {
                if (!AC::WriteString(out, mt.name, err)) return false;
                if (!AC::WriteVec3s(out, mt.positionDelta, 1000000u, err)) return false;
                if (!AC::WriteVec3s(out, mt.normalDelta, 1000000u, err)) return false;
                if (!AC::WriteVec3s(out, mt.tangentDelta, 1000000u, err)) return false;
                if (!AC::WriteTexCoords(out, mt.uvDelta, 1000000u, err)) return false;
                if (!AC::WriteTexCoords(out, mt.uvDelta1, 1000000u, err)) return false;
                if (!AC::WriteTexCoords(out, mt.uvDelta2, 1000000u, err)) return false;
                if (!AC::WriteTexCoords(out, mt.uvDelta3, 1000000u, err)) return false;
                if (!AC::WriteTexCoords(out, mt.uvDelta4, 1000000u, err)) return false;
            }
            // dqsMask (appended at the end of the file: older SKMS files lack this section and the reader keeps forward compatibility via an EOF check)
            if (!WriteBytes(out, m.dqsMask, 256u, err)) return false;
            out.close();
            return true;
        }

        static bool Read(SD::SkinnedMesh& m, const char* path, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return AC::Fail(err, "cannot open file for read");
            if (!AC::ReadHeader(in, kMagic, err)) return false;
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
                SD::MorphTarget mt;
                if (!AC::ReadString(in, mt.name, err)) return false;
                if (!AC::ReadVec3s(in, mt.positionDelta, 1000000u, err)) return false;
                if (!AC::ReadVec3s(in, mt.normalDelta, 1000000u, err)) return false;
                if (!AC::ReadVec3s(in, mt.tangentDelta, 1000000u, err)) return false;
                if (!AC::ReadTexCoords(in, mt.uvDelta, 1000000u, err)) return false;
                if (!AC::ReadTexCoords(in, mt.uvDelta1, 1000000u, err)) return false;
                if (!AC::ReadTexCoords(in, mt.uvDelta2, 1000000u, err)) return false;
                if (!AC::ReadTexCoords(in, mt.uvDelta3, 1000000u, err)) return false;
                if (!AC::ReadTexCoords(in, mt.uvDelta4, 1000000u, err)) return false;
                if (mt.positionDelta.size() && mt.positionDelta.size() != m.vertices.size())
                    return AC::Fail(err, "morph target position delta size mismatch");
                m.morphs[t] = std::move(mt);
            }
            // dqsMask (older SKMS files lack this trailing section: an EOF peek provides forward compatibility)
            if (in.peek() != EOF) {
                if (!ReadBytes(in, m.dqsMask, 256u, err)) return false;
                if (m.dqsMask.size() && m.dqsMask.size() != m.jointNames.size())
                    return AC::Fail(err, "dqsMask size mismatch");
            }
            in.close();
            if (m.vertices.size() != m.normals.size() || m.vertices.size() != m.skin.size())
                return AC::Fail(err, "skinned mesh array size mismatch");
            return true;
        }
    }
}
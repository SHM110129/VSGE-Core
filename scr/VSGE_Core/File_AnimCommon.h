#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

namespace File_Operator {
    namespace AnimCommon {
        namespace SD = Mathematics_and_Physics::SceneData;

        static constexpr uint16_t kMajor = 1;
        static constexpr uint16_t kMinor = 0;

        static bool Fail(std::string& err, const std::string& msg) { err = msg; return false; }

        static bool Guard(size_t bytes, std::string& err) {
            return SD::CheckMemoryBudget(bytes, SD::MemoryBudget4GB, err);
        }

        template<typename T> static bool WritePod(std::ofstream& out, const T& v, std::string& err) {
            if (!out.write((const char*)&v, sizeof(T))) return Fail(err, "write failed");
            return true;
        }
        template<typename T> static bool ReadPod(std::ifstream& in, T& v, std::string& err) {
            if (!in.read((char*)&v, sizeof(T))) return Fail(err, "read failed (truncated file)");
            return true;
        }

        static bool WriteHeader(std::ofstream& out, const char magic[4], std::string& err) {
            if (!out.write(magic, 4)) return Fail(err, "write magic failed");
            return WritePod(out, kMajor, err) && WritePod(out, kMinor, err);
        }
        static bool ReadHeader(std::ifstream& in, const char magic[4], std::string& err) {
            char m[4] = { 0,0,0,0 };
            if (!in.read(m, 4)) return Fail(err, "read magic failed");
            if (m[0] != magic[0] || m[1] != magic[1] || m[2] != magic[2] || m[3] != magic[3])
                return Fail(err, "magic mismatch (not the expected animation format)");
            uint16_t mj = 0, mn = 0;
            if (!ReadPod(in, mj, err) || !ReadPod(in, mn, err)) return false;
            if (mj != kMajor || mn != kMinor) {
                err = "format version mismatch (expected " + std::to_string(kMajor) + "." + std::to_string(kMinor) +
                    ", got " + std::to_string(mj) + "." + std::to_string(mn) + ")";
                return false;
            }
            return true;
        }

        static bool WriteString(std::ofstream& out, const std::string& s, std::string& err) {
            if (s.size() > 0xFFFFFFu) return Fail(err, "string too long");
            const uint32_t n = (uint32_t)s.size();
            if (!WritePod(out, n, err)) return false;
            if (n && !out.write(s.data(), n)) return Fail(err, "write string failed");
            return true;
        }
        static bool ReadString(std::ifstream& in, std::string& s, std::string& err) {
            uint32_t n = 0;
            if (!ReadPod(in, n, err)) return false;
            if (n > (1u << 20)) return Fail(err, "string too long");
            s.resize(n);
            if (n && !in.read(&s[0], n)) return Fail(err, "read string failed");
            return true;
        }

        static bool WriteVec3(std::ofstream& out, const SD::Vec3& v, std::string& err) {
            return WritePod(out, v.x, err) && WritePod(out, v.y, err) && WritePod(out, v.z, err);
        }
        static bool ReadVec3(std::ifstream& in, SD::Vec3& v, std::string& err) {
            return ReadPod(in, v.x, err) && ReadPod(in, v.y, err) && ReadPod(in, v.z, err);
        }
        static bool WriteQuat(std::ofstream& out, const SD::QuatD& q, std::string& err) {
            return WritePod(out, q.x, err) && WritePod(out, q.y, err) && WritePod(out, q.z, err) && WritePod(out, q.w, err);
        }
        static bool ReadQuat(std::ifstream& in, SD::QuatD& q, std::string& err) {
            return ReadPod(in, q.x, err) && ReadPod(in, q.y, err) && ReadPod(in, q.z, err) && ReadPod(in, q.w, err);
        }
        static bool WriteMat4(std::ofstream& out, const SD::Mat4& m, std::string& err) {
            for (int i = 0; i < 16; ++i)
                if (!WritePod(out, m.v[i], err)) return false;
            return true;
        }
        static bool ReadMat4(std::ifstream& in, SD::Mat4& m, std::string& err) {
            for (int i = 0; i < 16; ++i)
                if (!ReadPod(in, m.v[i], err)) return false;
            return true;
        }

        static bool WriteVec3s(std::ofstream& out, const std::vector<SD::Vec3>& v, uint32_t maxCount, std::string& err) {
            if (v.size() > maxCount) return Fail(err, "vector count exceeds limit");
            const uint32_t n = (uint32_t)v.size();
            if (!WritePod(out, n, err)) return false;
            if (n && !out.write((const char*)v.data(), (std::streamsize)(n * 3 * sizeof(double)))) return Fail(err, "write vec3s failed");
            return true;
        }
        static bool ReadVec3s(std::ifstream& in, std::vector<SD::Vec3>& v, uint32_t maxCount, std::string& err) {
            uint32_t n = 0;
            if (!ReadPod(in, n, err)) return false;
            if (n > maxCount) return Fail(err, "vector count exceeds limit");
            if (!Guard((size_t)n * 3 * sizeof(double), err)) return false;
            v.resize(n);
            if (n && !in.read((char*)v.data(), (std::streamsize)(n * 3 * sizeof(double)))) return Fail(err, "read vec3s failed");
            return true;
        }
        static bool WriteQuats(std::ofstream& out, const std::vector<SD::QuatD>& v, uint32_t maxCount, std::string& err) {
            if (v.size() > maxCount) return Fail(err, "vector count exceeds limit");
            const uint32_t n = (uint32_t)v.size();
            if (!WritePod(out, n, err)) return false;
            if (n && !out.write((const char*)v.data(), (std::streamsize)(n * 4 * sizeof(double)))) return Fail(err, "write quats failed");
            return true;
        }
        static bool ReadQuats(std::ifstream& in, std::vector<SD::QuatD>& v, uint32_t maxCount, std::string& err) {
            uint32_t n = 0;
            if (!ReadPod(in, n, err)) return false;
            if (n > maxCount) return Fail(err, "vector count exceeds limit");
            if (!Guard((size_t)n * 4 * sizeof(double), err)) return false;
            v.resize(n);
            if (n && !in.read((char*)v.data(), (std::streamsize)(n * 4 * sizeof(double)))) return Fail(err, "read quats failed");
            return true;
        }
        static bool WriteTexCoords(std::ofstream& out, const std::vector<SD::TexCoord>& v, uint32_t maxCount, std::string& err) {
            if (v.size() > maxCount) return Fail(err, "vector count exceeds limit");
            const uint32_t n = (uint32_t)v.size();
            if (!WritePod(out, n, err)) return false;
            if (n && !out.write((const char*)v.data(), (std::streamsize)(n * 2 * sizeof(double)))) return Fail(err, "write texcoords failed");
            return true;
        }
        static bool ReadTexCoords(std::ifstream& in, std::vector<SD::TexCoord>& v, uint32_t maxCount, std::string& err) {
            uint32_t n = 0;
            if (!ReadPod(in, n, err)) return false;
            if (n > maxCount) return Fail(err, "vector count exceeds limit");
            if (!Guard((size_t)n * 2 * sizeof(double), err)) return false;
            v.resize(n);
            if (n && !in.read((char*)v.data(), (std::streamsize)(n * 2 * sizeof(double)))) return Fail(err, "read texcoords failed");
            return true;
        }
        static bool WriteInt3s(std::ofstream& out, const std::vector<SD::Int3>& v, uint32_t maxCount, std::string& err) {
            if (v.size() > maxCount) return Fail(err, "vector count exceeds limit");
            const uint32_t n = (uint32_t)v.size();
            if (!WritePod(out, n, err)) return false;
            if (n && !out.write((const char*)v.data(), (std::streamsize)(n * 3 * sizeof(int)))) return Fail(err, "write int3s failed");
            return true;
        }
        static bool ReadInt3s(std::ifstream& in, std::vector<SD::Int3>& v, uint32_t maxCount, std::string& err) {
            uint32_t n = 0;
            if (!ReadPod(in, n, err)) return false;
            if (n > maxCount) return Fail(err, "vector count exceeds limit");
            if (!Guard((size_t)n * 3 * sizeof(int), err)) return false;
            v.resize(n);
            if (n && !in.read((char*)v.data(), (std::streamsize)(n * 3 * sizeof(int)))) return Fail(err, "read int3s failed");
            return true;
        }
        static bool WriteStrings(std::ofstream& out, const std::vector<std::string>& v, uint32_t maxCount, std::string& err) {
            if (v.size() > maxCount) return Fail(err, "vector count exceeds limit");
            const uint32_t n = (uint32_t)v.size();
            if (!WritePod(out, n, err)) return false;
            for (uint32_t i = 0; i < n; ++i)
                if (!WriteString(out, v[i], err)) return false;
            return true;
        }
        static bool ReadStrings(std::ifstream& in, std::vector<std::string>& v, uint32_t maxCount, std::string& err) {
            uint32_t n = 0;
            if (!ReadPod(in, n, err)) return false;
            if (n > maxCount) return Fail(err, "vector count exceeds limit");
            v.resize(n);
            for (uint32_t i = 0; i < n; ++i)
                if (!ReadString(in, v[i], err)) return false;
            return true;
        }
    }
}
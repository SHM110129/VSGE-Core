#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

// PPM / PGM (Netpbm) read and write: P6/P5 binary and P3/P2 ASCII (reading).
namespace File_Operator {
    namespace PpmFile {
        namespace SD = Mathematics_and_Physics::SceneData;

        static bool PpmFail(std::string& err, const std::string& msg) { err = msg; return false; }

        // Byte-stream PPM/PGM decoding: P2/P3 (ASCII) and P5/P6 (binary) -> RGB8 (grayscale is expanded to RGB)
        static bool DecodePpm(const std::vector<uint8_t>& bytes, SD::Texture2D& tex, std::string& err) {
            if (bytes.size() < 2) return PpmFail(err, "PPM too small");
            if (bytes[0] != 'P') return PpmFail(err, "not a PPM");
            const char kind = (char)bytes[1];
            bool binary, gray;
            if (kind == '6') { binary = true; gray = false; }
            else if (kind == '5') { binary = true; gray = true; }
            else if (kind == '3') { binary = false; gray = false; }
            else if (kind == '2') { binary = false; gray = true; }
            else return PpmFail(err, "not a PPM (P2/P3/P5/P6)");

            size_t pos = 2;
            auto skipWs = [&]() {
                while (pos < bytes.size()) {
                    if (bytes[pos] == '#') {
                        while (pos < bytes.size() && bytes[pos] != '\n') ++pos;
                    }
                    else if (bytes[pos] == ' ' || bytes[pos] == '\t' || bytes[pos] == '\r' || bytes[pos] == '\n') {
                        ++pos;
                    }
                    else break;
                }
                };
            auto readInt = [&](int& v) -> bool {
                skipWs();
                const size_t start = pos;
                while (pos < bytes.size() && bytes[pos] >= '0' && bytes[pos] <= '9') ++pos;
                if (pos == start) return false;
                long val = 0;
                for (size_t i = start; i < pos; ++i) {
                    val = val * 10 + (long)(bytes[i] - '0');
                    if (val > 2147483647L) return false;
                }
                v = (int)val;
                return true;
                };

            int W = 0, H = 0, maxv = 0;
            if (!readInt(W) || !readInt(H) || !readInt(maxv)) return PpmFail(err, "bad PPM header");
            if (W <= 0 || H <= 0 || maxv <= 0 || maxv > 65535) return PpmFail(err, "bad PPM header");
            if (binary) {
                // Spec: exactly one whitespace separator follows maxval (usually '\n'); skipWs must not be used because it would swallow the first pixel
                if (pos >= bytes.size()) return PpmFail(err, "PPM missing separator");
                const char sep = (char)bytes[pos];
                if (sep != ' ' && sep != '\t' && sep != '\r' && sep != '\n')
                    return PpmFail(err, "PPM missing separator");
                ++pos;   // Consume only this one separator
            }

            tex = SD::Texture2D();
            tex.width = W; tex.height = H; tex.channels = 3;
            tex.data.resize((size_t)W * H * 3);
            const int comps = gray ? 1 : 3;
            const size_t npx = (size_t)W * H;
            auto store = [&](size_t i, int comp, double v) {
                double s = (maxv == 255) ? v : (v * 255.0 / (double)maxv);
                int c = (int)(s + 0.5);
                if (c < 0) c = 0; if (c > 255) c = 255;
                if (gray) {
                    tex.data[i * 3 + 0] = (unsigned char)c;
                    tex.data[i * 3 + 1] = (unsigned char)c;
                    tex.data[i * 3 + 2] = (unsigned char)c;
                }
                else {
                    tex.data[i * 3 + (size_t)comp] = (unsigned char)c;
                }
                };

            if (binary) {
                for (size_t i = 0; i < npx; ++i)
                    for (int c = 0; c < comps; ++c) {
                        int v;
                        if (maxv <= 255) {
                            if (pos >= bytes.size()) return PpmFail(err, "truncated PPM data");
                            v = bytes[pos++];
                        }
                        else {
                            if (pos + 1 >= bytes.size()) return PpmFail(err, "truncated PPM data");
                            v = ((int)bytes[pos] << 8) | (int)bytes[pos + 1];
                            pos += 2;
                        }
                        store(i, c, v);
                    }
            }
            else {
                for (size_t i = 0; i < npx; ++i)
                    for (int c = 0; c < comps; ++c) {
                        int v;
                        if (!readInt(v)) return PpmFail(err, "truncated PPM data");
                        store(i, c, v);
                    }
            }
            return true;
        }

        static bool ReadPpm(const char* path, SD::Texture2D& tex, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return PpmFail(err, "cannot open PPM");
            in.seekg(0, std::ios::end);
            const std::streamoff sz = in.tellg();
            if (sz < 0 || !in.seekg(0, std::ios::beg)) return PpmFail(err, "cannot seek PPM");
            if (!SD::CheckMemoryBudget((size_t)sz, SD::MemoryBudget4GB, err)) return false;
            std::vector<uint8_t> bytes((size_t)sz);
            if (sz && !in.read((char*)bytes.data(), sz)) return PpmFail(err, "read PPM failed");
            return DecodePpm(bytes, tex, err);
        }

        static bool WriteP6(const char* path, int W, int H,
            const std::vector<unsigned char>& rgb8, std::string& err) {
            if (W <= 0 || H <= 0) return PpmFail(err, "invalid PPM size");
            if (rgb8.size() != (size_t)W * H * 3) return PpmFail(err, "rgb8 size mismatch");
            FILE* f = std::fopen(path, "wb");
            if (!f) return PpmFail(err, "cannot open PPM for write");
            std::fprintf(f, "P6\n%d %d\n255\n", W, H);
            if (std::fwrite(rgb8.data(), 1, rgb8.size(), f) != rgb8.size()) {
                std::fclose(f); return PpmFail(err, "write PPM failed");
            }
            std::fclose(f);
            return true;
        }

        static bool WriteP5(const char* path, int W, int H,
            const std::vector<unsigned char>& gray8, std::string& err) {
            if (W <= 0 || H <= 0) return PpmFail(err, "invalid PGM size");
            if (gray8.size() != (size_t)W * H) return PpmFail(err, "gray8 size mismatch");
            FILE* f = std::fopen(path, "wb");
            if (!f) return PpmFail(err, "cannot open PGM for write");
            std::fprintf(f, "P5\n%d %d\n255\n", W, H);
            if (std::fwrite(gray8.data(), 1, gray8.size(), f) != gray8.size()) {
                std::fclose(f); return PpmFail(err, "write PGM failed");
            }
            std::fclose(f);
            return true;
        }
    }
}
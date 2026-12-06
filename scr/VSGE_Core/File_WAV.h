#ifndef FILE_WAV_H
#include "BasicHeaders.h"
namespace File_Operator {
    namespace WavFile {
        struct Wav {
            uint16_t format = 0;
            uint16_t channels = 0;
            uint32_t sample_rate = 0;
            uint16_t bits_per_sample = 0;
            std::vector<uint8_t> data{};
        };
        static size_t GetTotalFrame(Wav& w) {
            size_t perframe = size_t(w.channels) * (w.bits_per_sample / 8);
            return perframe ? w.data.size() / perframe : 0;
        }
        static uint16_t get16(const uint8_t* p) {
            return uint16_t(p[0]) | uint16_t(p[1]) << 8;
        }
        static uint32_t get32(const uint8_t* p) {
            return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
        }
        static void put16(uint8_t* p, uint16_t v) {
            p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF;
        }
        static void put32(uint8_t* p, uint32_t v) {
            p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
        }
        static bool Read(const std::string& path, Wav& file) {
            std::ifstream in(path, std::ios::binary);
            if (!in) return false;
            uint8_t hdr[12];
            if (!in.read((char*)(hdr), 12) || std::memcmp(hdr, "RIFF", 4) != 0 || std::memcmp(hdr + 8, "WAVE", 4) != 0)
                return false;
            bool haveFmt = false;
            for (;;) {
                unsigned char ch[8];
                if (!in.read((char*)(ch), 8)) break;
                char id[5] = { char(ch[0]), char(ch[1]), char(ch[2]), char(ch[3]), 0 };
                uint32_t size = get32(ch + 4);
                std::streamoff bodyPos = in.tellg();
                if (std::strcmp(id, "fmt ") == 0) {
                    if (size < 16) return false;
                    std::vector<unsigned char> b(size);
                    in.read(reinterpret_cast<char*>(b.data()), size);
                    if (in.gcount() != std::streamsize(size)) return false;
                    file.format = get16(b.data() + 0);
                    file.channels = get16(b.data() + 2);
                    file.sample_rate = get32(b.data() + 4);
                    file.bits_per_sample = get16(b.data() + 14);
                    if (file.format == 0xFFFE) {
                        if (size < 26) return false;
                        file.format = get16(b.data() + 24);
                    }
                    if (file.format != 1 && file.format != 3) return false;
                    haveFmt = true;
                }
                else if (std::strcmp(id, "data") == 0 && haveFmt) {
                    in.seekg(0, std::ios::end);
                    std::streamoff fileEnd = in.tellg();
                    in.seekg(bodyPos);
                    std::streamoff avail = fileEnd - bodyPos;
                    size_t n = size_t(std::min<std::streamoff>(std::streamoff(size), avail));
                    if (size == 0 || size == 0xFFFFFFFFu) n = size_t(avail);
                    file.data.resize(n);
                    in.read(reinterpret_cast<char*>(file.data.data()), std::streamsize(n));
                    file.data.resize(size_t(in.gcount()));
                    break;
                }
                in.seekg(bodyPos + std::streamoff(size) + std::streamoff(size & 1));
            }
            if (!haveFmt || file.data.empty()) return false;
            return true;
        }
        static bool Write(const std::string& path, const Wav& w) {
            if ((w.format != 1 && w.format != 3) || w.channels == 0 ||
                w.bits_per_sample == 0 || w.bits_per_sample % 8 != 0 || w.sample_rate == 0)
                return false;
            uint32_t dataSize = uint32_t(w.data.size());
            uint16_t blockAlign = uint16_t(w.channels * (w.bits_per_sample / 8));
            uint32_t byteRate = uint32_t(uint64_t(w.sample_rate) * blockAlign);
            uint32_t riffSize = 4 + 8 + 16 + 8 + dataSize + (dataSize & 1);
            unsigned char h[44];
            std::memcpy(h + 0, "RIFF", 4); put32(h + 4, riffSize);
            std::memcpy(h + 8, "WAVE", 4);
            std::memcpy(h + 12, "fmt ", 4); put32(h + 16, 16);
            put16(h + 20, w.format);
            put16(h + 22, w.channels);
            put32(h + 24, w.sample_rate);
            put32(h + 28, byteRate);
            put16(h + 32, blockAlign);
            put16(h + 34, w.bits_per_sample);
            std::memcpy(h + 36, "data", 4); put32(h + 40, dataSize);
            std::ofstream out(path, std::ios::binary);
            if (!out) return false;
            out.write(reinterpret_cast<char*>(h), sizeof h);
            out.write(reinterpret_cast<const char*>(w.data.data()), std::streamsize(w.data.size()));
            if (dataSize & 1) out.put('\0');
            if (!out) return false;
            return true;
        }
        static bool GetSample(const Wav& w, size_t idx, float& val) {
            const uint8_t* p = w.data.data() + idx * (w.bits_per_sample / 8);
            if (w.format == 3) { std::memcpy(&val, p, 4); return true; }
            switch (w.bits_per_sample) {
            case 8:  val = (int(p[0]) - 128) / 128.0f; return true;
            case 16: val = int16_t(get16(p)) / 32768.0f; return true;
            case 24: {
                int32_t v = int32_t(uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16);
                if (v & 0x800000) v -= 0x1000000;
                val = v / 8388608.0f;
                return true;
            }
            case 32: val = int32_t(get32(p)) / 2147483648.0f; return true;
            }
            val = 0;
            return false;
        }
        static bool SetSample(Wav& w, size_t idx, float s) {
            uint8_t* p = w.data.data() + idx * (w.bits_per_sample / 8);
            if (w.format == 3) { std::memcpy(p, &s, 4); return true; }
            switch (w.bits_per_sample) {
            case 8: {
                long v = std::lround(double(s) * 128.0) + 128;
                p[0] = uint8_t(std::clamp(v, 0L, 255L));
                return true;
            }
            case 16: {
                long v = std::lround(double(s) * 32768.0);
                put16(p, uint16_t(int16_t(std::clamp(v, -32768L, 32767L))));
                return true;
            }
            case 24: {
                long v = std::lround(double(s) * 8388608.0);
                v = std::clamp(v, -8388608L, 8388607L);
                uint32_t u = uint32_t(int32_t(v)) & 0xFFFFFFu;
                p[0] = u & 0xFF; p[1] = (u >> 8) & 0xFF; p[2] = (u >> 16) & 0xFF;
                return true;
            }
            case 32: {
                long long v = std::llround(double(s) * 2147483648.0);
                v = std::clamp(v, -2147483648LL, 2147483647LL);
                put32(p, uint32_t(int32_t(v)));
                return true;
            }
            }
            return false;
        }
    }
}
#define FILE_WAV_H
#endif
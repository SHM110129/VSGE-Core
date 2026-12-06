#pragma once
#include "BasicHeaders.h"
#include "Config.h"
#include "File_BMP.h"
#include "File_TGA.h"
#include "File_PNG.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Render output encoding: writes the unified 8-bit RGB buffer as PPM / BMP; TGA / PNG encoding is a later subtask.
// Depends only on Config and File_BMP and on no backend, keeping the dependency one-directional.
namespace Mathematics_and_Physics {
    namespace RenderInfo {

        static bool ToRgb8(const float* r, const float* g, const float* b, int n,
            std::vector<unsigned char>& out) {
            if (!r || !g || !b || n <= 0) return false;
            out.resize((size_t)n * 3);
            for (int i = 0; i < n; ++i) {
                auto conv = [](double v) {
                    int c = (int)((v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v)) * 255.0 + 0.5);
                    return (unsigned char)(c < 0 ? 0 : (c > 255 ? 255 : c));
                    };
                out[(size_t)i * 3 + 0] = conv((double)r[i]);
                out[(size_t)i * 3 + 1] = conv((double)g[i]);
                out[(size_t)i * 3 + 2] = conv((double)b[i]);
            }
            return true;
        }

        static bool ToRgb8(const double* r, const double* g, const double* b, int n,
            std::vector<unsigned char>& out) {
            if (!r || !g || !b || n <= 0) return false;
            out.resize((size_t)n * 3);
            for (int i = 0; i < n; ++i) {
                auto conv = [](double v) {
                    int c = (int)((v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v)) * 255.0 + 0.5);
                    return (unsigned char)(c < 0 ? 0 : (c > 255 ? 255 : c));
                    };
                out[(size_t)i * 3 + 0] = conv(r[i]);
                out[(size_t)i * 3 + 1] = conv(g[i]);
                out[(size_t)i * 3 + 2] = conv(b[i]);
            }
            return true;
        }

        static bool SavePPM(const char* path, int W, int H,
            const std::vector<unsigned char>& rgb8, std::string& err) {
            if (W <= 0 || H <= 0) { err = "invalid PPM size"; return false; }
            if (rgb8.size() != (size_t)W * (size_t)H * 3) { err = "rgb8 size mismatch"; return false; }
            FILE* f = std::fopen(path, "wb");
            if (!f) { err = "cannot open PPM for write"; return false; }
            std::fprintf(f, "P6\n%d %d\n255\n", W, H);
            if (std::fwrite(rgb8.data(), 1, rgb8.size(), f) != rgb8.size()) {
                std::fclose(f); err = "write PPM failed"; return false;
            }
            std::fclose(f);
            return true;
        }

        static bool SaveBMP(const char* path, int W, int H,
            const std::vector<unsigned char>& rgb8, std::string& err) {
            if (W <= 0 || H <= 0) { err = "invalid BMP size"; return false; }
            if (rgb8.size() != (size_t)W * (size_t)H * 3) { err = "rgb8 size mismatch"; return false; }
            File_Operator::BmpFile::BMP_24::bmp b;
            if (!File_Operator::BmpFile::BMP_24::new_bmp(b, (size_t)W, (size_t)H)) {
                err = "new_bmp failed"; return false;
            }
            const size_t line = File_Operator::BmpFile::BMP_24::get_linebyte((size_t)W);
            // BMP 24-bit bottom-up: data row 0 is the bottom image row, so the top image row goes into the last data row
            for (int y = 0; y < H; ++y) {
                const size_t dstRow = (size_t)(H - 1 - y);
                unsigned char* dst = b.data.data() + dstRow * line;
                const unsigned char* src = rgb8.data() + (size_t)y * (size_t)W * 3;
                for (int x = 0; x < W; ++x) {
                    dst[x * 3 + 0] = src[x * 3 + 2];   // B
                    dst[x * 3 + 1] = src[x * 3 + 1];   // G
                    dst[x * 3 + 2] = src[x * 3 + 0];   // R
                }
            }
            if (!File_Operator::BmpFile::BMP_24::outA(b, path)) { err = "write BMP failed"; return false; }
            return true;
        }

        static bool SaveOutput(const Config::OutputCfg& cfg, int W, int H,
            const std::vector<unsigned char>& rgb8, std::string& err) {
            switch (cfg.format) {
            case Config::OutputFormat::Ppm: return SavePPM(cfg.path.c_str(), W, H, rgb8, err);
            case Config::OutputFormat::Bmp: return SaveBMP(cfg.path.c_str(), W, H, rgb8, err);
            case Config::OutputFormat::Tga: return File_Operator::TgaFile::EncodeTga(cfg.path.c_str(), W, H, rgb8, err);
            case Config::OutputFormat::Png: return File_Operator::PngFile::EncodePng(cfg.path.c_str(), W, H, rgb8, 3, err);
            default: err = "unknown output format"; return false;
            }
        }
    }
}
#pragma warning(pop)
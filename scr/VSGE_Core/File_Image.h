#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "File_PNG.h"
#include "File_JPEG.h"
#include "File_BMP.h"
#include "File_TGA.h"
#include "File_PPM.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Unified image facade: decoding is dispatched automatically by magic, encoding by format.
// Decode priority: PNG -> JPEG -> BMP -> TGA -> PPM (TGA has no reliable magic, so it precedes PPM with extension help).
namespace File_Operator {
    namespace ImageFile {
        namespace SD = Mathematics_and_Physics::SceneData;

        enum class ImageFormat : uint8_t { Png = 0, Jpeg = 1, Bmp = 2, Tga = 3, Ppm = 4 };

        static bool ReadFileBytes(const char* path, std::vector<uint8_t>& out, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) { err = "cannot open file"; return false; }
            in.seekg(0, std::ios::end);
            const std::streamoff sz = in.tellg();
            if (sz < 0 || !in.seekg(0, std::ios::beg)) { err = "cannot seek file"; return false; }
            if (!SD::CheckMemoryBudget((size_t)sz, SD::MemoryBudget4GB, err)) return false;
            out.resize((size_t)sz);
            if (sz && !in.read((char*)out.data(), sz)) { err = "read file failed"; return false; }
            return true;
        }

        // Guesses the format from the magic (TGA has no magic and is reported only with extension help); returns false when undecidable.
        static bool DetectFormat(const std::vector<uint8_t>& b, const std::string& ext, ImageFormat& fmt) {
            if (b.size() >= 8 && b[0] == 0x89 && b[1] == 'P' && b[2] == 'N' && b[3] == 'G') { fmt = ImageFormat::Png; return true; }
            if (b.size() >= 2 && b[0] == 0xFF && b[1] == 0xD8) { fmt = ImageFormat::Jpeg; return true; }
            if (b.size() >= 2 && b[0] == 'B' && b[1] == 'M') { fmt = ImageFormat::Bmp; return true; }
            if (b.size() >= 2 && b[0] == 'P' && (b[1] == '6' || b[1] == '5' || b[1] == '3' || b[1] == '2')) { fmt = ImageFormat::Ppm; return true; }
            // TGA: no magic, relies on the file extension
            std::string e = ext;
            for (char& c : e) c = (char)std::tolower((unsigned char)c);
            if (e == ".tga" || e == ".vda" || e == ".icb" || e == ".vst") { fmt = ImageFormat::Tga; return true; }
            return false;
        }

        static std::string FileExt(const char* path) {
            const std::string p(path);
            const size_t dot = p.find_last_of('.');
            if (dot == std::string::npos) return "";
            return p.substr(dot);
        }

        // BMP byte decoding (24/32-bit, uncompressed, bottom-up or top-down)
        static bool DecodeBmpBytes(const std::vector<uint8_t>& b, SD::Texture2D& tex, std::string& err) {
            if (b.size() < 54 || b[0] != 'B' || b[1] != 'M') { err = "not a BMP"; return false; }
            auto u16 = [](const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); };
            auto u32 = [](const uint8_t* p) {
                return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
                };
            const uint32_t off = u32(&b[10]);
            const uint32_t biSize = u32(&b[14]);
            if (biSize < 40) { err = "unsupported BMP header"; return false; }
            const int32_t W = (int32_t)u32(&b[18]);
            int32_t H = (int32_t)u32(&b[22]);
            const uint16_t planes = (uint16_t)u16(&b[26]);
            const uint16_t bpp = (uint16_t)u16(&b[28]);
            const uint32_t compression = u32(&b[30]);
            if (planes != 1 || compression != 0) { err = "unsupported BMP (planes/compression)"; return false; }
            if (bpp != 24 && bpp != 32) { err = "unsupported BMP bit depth"; return false; }
            const bool topDown = (H < 0);
            H = (H < 0) ? -H : H;
            if (W <= 0 || H <= 0) { err = "bad BMP size"; return false; }
            const int bytesPerPx = (int)(bpp / 8);
            const size_t rowSize = ((size_t)W * (size_t)bytesPerPx + 3) & ~(size_t)3;
            if (off + rowSize * (size_t)H > b.size()) { err = "truncated BMP data"; return false; }

            tex = SD::Texture2D();
            tex.width = (int)W; tex.height = (int)H; tex.channels = (bpp == 32) ? 4 : 3;
            tex.data.resize((size_t)W * (size_t)H * (size_t)tex.channels);
            for (int y = 0; y < (int)H; ++y) {
                const int srcY = topDown ? y : ((int)H - 1 - y);
                const uint8_t* src = b.data() + off + (size_t)srcY * rowSize;
                uint8_t* dst = &tex.data[(size_t)y * (size_t)W * (size_t)tex.channels];
                for (int x = 0; x < (int)W; ++x) {
                    const uint8_t* p = src + (size_t)x * (size_t)bytesPerPx;
                    if (bpp == 32) {
                        dst[x * 4 + 0] = p[2];   // R
                        dst[x * 4 + 1] = p[1];   // G
                        dst[x * 4 + 2] = p[0];   // B
                        dst[x * 4 + 3] = p[3];   // A
                    }
                    else {
                        dst[x * 3 + 0] = p[2];
                        dst[x * 3 + 1] = p[1];
                        dst[x * 3 + 2] = p[0];
                    }
                }
            }
            return true;
        }

        // Decodes into an RGBA8 Texture2D
        static bool Decode(const std::vector<uint8_t>& bytes, const std::string& ext,
            SD::Texture2D& tex, std::string& err) {
            ImageFormat fmt;
            if (!DetectFormat(bytes, ext, fmt)) { err = "unknown image format"; return false; }
            switch (fmt) {
            case ImageFormat::Png: return PngFile::DecodePng(bytes, tex, err);
            case ImageFormat::Jpeg: return JpegFile::DecodeJpeg(bytes, tex, err);
            case ImageFormat::Tga: return TgaFile::DecodeTga(bytes, tex, err);
            case ImageFormat::Ppm: return PpmFile::DecodePpm(bytes, tex, err);
            case ImageFormat::Bmp: return DecodeBmpBytes(bytes, tex, err);
            }
            return false;
        }

        // Decodes by file path (PPM/BMP are handled natively, everything else is read as bytes and passed to Decode)
        static bool DecodeFile(const char* path, SD::Texture2D& tex, std::string& err) {
            std::vector<uint8_t> bytes;
            if (!ReadFileBytes(path, bytes, err)) return false;
            return Decode(bytes, FileExt(path), tex, err);
        }

        // Encodes in the given format (RGB input; channels is 3 or 4 and is used only by Png/Tga)
        static bool Encode(ImageFormat fmt, const char* path, int W, int H,
            const std::vector<unsigned char>& rgb8, int channels, std::string& err) {
            switch (fmt) {
            case ImageFormat::Png:
                return PngFile::EncodePng(path, W, H, rgb8, channels, err);
            case ImageFormat::Tga:
                if (channels == 4)
                    return TgaFile::EncodeTgaRGBA(path, W, H, rgb8, err);
                return TgaFile::EncodeTga(path, W, H, rgb8, err);
            case ImageFormat::Ppm:
                return PpmFile::WriteP6(path, W, H, rgb8, err);
            case ImageFormat::Bmp: {
                // BMP 24-bit (bottom-up, BGR); alpha is dropped when channels == 4
                if (channels != 3 && channels != 4) { err = "BMP channels must be 3 or 4"; return false; }
                File_Operator::BmpFile::BMP_24::bmp b;
                if (!File_Operator::BmpFile::BMP_24::new_bmp(b, (size_t)W, (size_t)H)) {
                    err = "new_bmp failed"; return false;
                }
                const size_t line = File_Operator::BmpFile::BMP_24::get_linebyte((size_t)W);
                for (int y = 0; y < H; ++y) {
                    const size_t dstRow = (size_t)(H - 1 - y);   // bottom-up
                    unsigned char* dst = b.data.data() + dstRow * line;
                    const unsigned char* src = rgb8.data() + (size_t)y * (size_t)W * (size_t)channels;
                    for (int x = 0; x < W; ++x) {
                        dst[x * 3 + 0] = src[x * (size_t)channels + 2];   // B
                        dst[x * 3 + 1] = src[x * (size_t)channels + 1];   // G
                        dst[x * 3 + 2] = src[x * (size_t)channels + 0];   // R
                    }
                }
                if (!File_Operator::BmpFile::BMP_24::outA(b, path)) { err = "write BMP failed"; return false; }
                return true;
            }
            case ImageFormat::Jpeg:
                err = "JPEG encode not implemented"; return false;
            }
            return false;
        }

        // ---- Pixel extraction: Texture2D -> RGB8 / RGBA8 (grayscale is expanded to RGB and a missing alpha is filled with 255) ----
        static void ExtractPixels(const SD::Texture2D& tex,
            std::vector<unsigned char>& rgb, std::vector<unsigned char>& rgba) {
            const int n = tex.width * tex.height;
            rgb.resize((size_t)n * 3);
            rgba.resize((size_t)n * 4);
            const int ch = (tex.channels >= 3) ? tex.channels : 1;
            for (int i = 0; i < n; ++i) {
                unsigned char r = 0, g = 0, b = 0, a = 255;
                if (ch == 4) {
                    r = tex.data[(size_t)i * 4 + 0];
                    g = tex.data[(size_t)i * 4 + 1];
                    b = tex.data[(size_t)i * 4 + 2];
                    a = tex.data[(size_t)i * 4 + 3];
                }
                else if (ch == 3) {
                    r = tex.data[(size_t)i * 3 + 0];
                    g = tex.data[(size_t)i * 3 + 1];
                    b = tex.data[(size_t)i * 3 + 2];
                }
                else {
                    r = g = b = tex.data[(size_t)i];
                }
                rgb[(size_t)i * 3 + 0] = r;
                rgb[(size_t)i * 3 + 1] = g;
                rgb[(size_t)i * 3 + 2] = b;
                rgba[(size_t)i * 4 + 0] = r;
                rgba[(size_t)i * 4 + 1] = g;
                rgba[(size_t)i * 4 + 2] = b;
                rgba[(size_t)i * 4 + 3] = a;
            }
        }

        // ---- Format conversion: decode the source image -> extract pixels -> encode in the target format ----
        static bool Convert(const char* srcPath, const char* dstPath, ImageFormat dstFmt, std::string& err) {
            SD::Texture2D tex;
            if (!DecodeFile(srcPath, tex, err)) return false;
            if (tex.width <= 0 || tex.height <= 0) { err = "empty source image"; return false; }

            std::vector<unsigned char> rgb, rgba;
            ExtractPixels(tex, rgb, rgba);

            // PNG / TGA keep the alpha channel (when the source is RGBA); all other formats use plain RGB
            if (dstFmt == ImageFormat::Png || dstFmt == ImageFormat::Tga) {
                const bool hasAlpha = (tex.channels >= 4);
                return Encode(dstFmt, dstPath, tex.width, tex.height,
                    hasAlpha ? rgba : rgb, hasAlpha ? 4 : 3, err);
            }
            return Encode(dstFmt, dstPath, tex.width, tex.height, rgb, 3, err);
        }

        // Convenience overload that picks the format automatically from the target extension
        static bool Convert(const char* srcPath, const char* dstPath, std::string& err) {
            const std::string ext = FileExt(dstPath);
            ImageFormat fmt;
            if (ext == ".png") fmt = ImageFormat::Png;
            else if (ext == ".tga") fmt = ImageFormat::Tga;
            else if (ext == ".bmp") fmt = ImageFormat::Bmp;
            else if (ext == ".ppm" || ext == ".pgm") fmt = ImageFormat::Ppm;
            else if (ext == ".jpg" || ext == ".jpeg") { err = "JPEG encode not implemented"; return false; }
            else { err = "unknown output format (use .png/.tga/.bmp/.ppm)"; return false; }
            return Convert(srcPath, dstPath, fmt, err);
        }
    }
}
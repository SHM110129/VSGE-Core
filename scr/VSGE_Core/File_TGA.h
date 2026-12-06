#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

// TGA (Truevision Targa) decoding: true color / grayscale / color-mapped, uncompressed plus RLE, 8/15/16/24/32-bit.
// Outputs an RGBA8 Texture2D (channels = 4, consistent with the File_PNG / File_JPEG decoders).
// Orientation handling: descriptor bit5 = top-down and bit4 = right-to-left; old TGA files without a footer also decode.
namespace File_Operator {
    namespace TgaFile {
        namespace SD = Mathematics_and_Physics::SceneData;

        static bool TgaFail(std::string& err, const std::string& m) { err = m; return false; }
        static uint16_t TgaU16(const uint8_t* p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

        static bool DecodeTga(const std::vector<uint8_t>& bytes, SD::Texture2D& tex, std::string& err) {
            if (bytes.size() < 18) return TgaFail(err, "TGA too small");
            const uint8_t idLen = bytes[0];
            const uint8_t cmapType = bytes[1];
            const uint8_t imgType = bytes[2];
            const uint16_t cmapLen = TgaU16(&bytes[5]);
            const uint8_t cmapEntrySize = bytes[7];
            const uint16_t W = TgaU16(&bytes[12]);
            const uint16_t H = TgaU16(&bytes[14]);
            const uint8_t depth = bytes[16];
            const uint8_t desc = bytes[17];
            if (W == 0 || H == 0) return TgaFail(err, "TGA zero size");
            const bool cmapped = (imgType == 1 || imgType == 9);
            const bool gray = (imgType == 3 || imgType == 11);
            const bool truecolor = (imgType == 2 || imgType == 10);
            const bool rle = (imgType == 9 || imgType == 10 || imgType == 11);
            if (!(cmapped || gray || truecolor)) return TgaFail(err, "unsupported TGA image type");
            if (depth != 8 && depth != 15 && depth != 16 && depth != 24 && depth != 32)
                return TgaFail(err, "unsupported TGA pixel depth");
            if (gray && depth != 8 && depth != 16) return TgaFail(err, "unsupported TGA grayscale depth");
            if (cmapped && depth != 8) return TgaFail(err, "color-mapped TGA must be 8-bit indexed");

            size_t pos = 18 + (size_t)idLen;
            std::vector<uint8_t> cmap;
            int cbytes = 0;
            if (cmapped) {
                if (cmapType != 1) return TgaFail(err, "TGA color-mapped image without palette");
                if (cmapEntrySize != 15 && cmapEntrySize != 16 && cmapEntrySize != 24 && cmapEntrySize != 32)
                    return TgaFail(err, "unsupported TGA palette entry size");
                if (cmapLen == 0) return TgaFail(err, "TGA empty palette");
                cbytes = (cmapEntrySize + 7) / 8;
                cmap.resize((size_t)cmapLen * (size_t)cbytes);
                if (pos + cmap.size() > bytes.size()) return TgaFail(err, "TGA palette overruns file");
                std::memcpy(cmap.data(), bytes.data() + pos, cmap.size());
                pos += cmap.size();
            }

            const int bpp = (depth + 7) / 8;
            const size_t npx = (size_t)W * (size_t)H;

            // BGR(A) / 5-5-5 / 5-6-5 → RGBA
            auto unpackBGR = [&](const uint8_t* p, int d, uint8_t out[4]) {
                uint8_t r, g, b, a = 255;
                if (d == 15 || d == 16) {
                    const uint16_t v = (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
                    if (d == 15) {
                        r = (uint8_t)(((v >> 10) & 0x1F) * 255 / 31);
                        g = (uint8_t)(((v >> 5) & 0x1F) * 255 / 31);
                        b = (uint8_t)((v & 0x1F) * 255 / 31);
                    }
                    else {
                        r = (uint8_t)(((v >> 11) & 0x1F) * 255 / 31);
                        g = (uint8_t)(((v >> 5) & 0x3F) * 255 / 63);
                        b = (uint8_t)((v & 0x1F) * 255 / 31);
                    }
                }
                else {
                    b = p[0]; g = p[1]; r = p[2];
                    if (d == 32) a = p[3];
                }
                out[0] = r; out[1] = g; out[2] = b; out[3] = a;
                };
            auto onePixel = [&](const uint8_t* p, uint8_t out[4]) {
                if (gray) {
                    uint8_t a = 255;
                    if (depth == 16) { out[0] = p[0]; out[1] = p[0]; out[2] = p[0]; a = p[1]; }
                    else { out[0] = p[0]; out[1] = p[0]; out[2] = p[0]; }
                    out[3] = a;
                }
                else if (cmapped) {
                    const uint8_t idx = p[0];
                    if (idx >= cmapLen) { out[0] = out[1] = out[2] = 0; out[3] = 255; }
                    else unpackBGR(cmap.data() + (size_t)idx * (size_t)cbytes, cmapEntrySize, out);
                }
                else unpackBGR(p, depth, out);
                };

            std::vector<uint8_t> px(npx * 4);
            size_t o = 0;
            const uint8_t* q = bytes.data() + pos;
            const uint8_t* end = bytes.data() + bytes.size();
            if (rle) {
                while (o < px.size()) {
                    if (q >= end) return TgaFail(err, "TGA RLE overruns file");
                    const uint8_t hdr = *q++;
                    const size_t cnt = (size_t)(hdr & 0x7F) + 1;
                    if (hdr & 0x80) {
                        if ((size_t)(end - q) < (size_t)bpp) return TgaFail(err, "TGA RLE run overruns file");
                        uint8_t c[4];
                        onePixel(q, c);
                        q += bpp;
                        for (size_t k = 0; k < cnt && o < px.size(); ++k) {
                            px[o++] = c[0]; px[o++] = c[1]; px[o++] = c[2]; px[o++] = c[3];
                        }
                    }
                    else {
                        for (size_t k = 0; k < cnt && o < px.size(); ++k) {
                            if ((size_t)(end - q) < (size_t)bpp) return TgaFail(err, "TGA raw packet overruns file");
                            uint8_t c[4];
                            onePixel(q, c);
                            q += bpp;
                            px[o++] = c[0]; px[o++] = c[1]; px[o++] = c[2]; px[o++] = c[3];
                        }
                    }
                }
            }
            else {
                if ((size_t)(end - q) < npx * (size_t)bpp) return TgaFail(err, "TGA pixel data overruns file");
                for (size_t i = 0; i < npx; ++i) {
                    uint8_t c[4];
                    onePixel(q + i * (size_t)bpp, c);
                    px[o++] = c[0]; px[o++] = c[1]; px[o++] = c[2]; px[o++] = c[3];
                }
            }

            const bool topDown = (desc & 0x20) != 0;
            const bool rightLeft = (desc & 0x10) != 0;
            tex.width = W; tex.height = H; tex.channels = 4;
            tex.data.resize(npx * 4);
            for (int y = 0; y < (int)H; ++y) {
                const int srcY = topDown ? y : (int)H - 1 - y;
                for (int x = 0; x < (int)W; ++x) {
                    const int srcX = rightLeft ? (int)W - 1 - x : x;
                    const size_t s = ((size_t)srcY * (size_t)W + (size_t)srcX) * 4;
                    const size_t d = ((size_t)y * (size_t)W + (size_t)x) * 4;
                    tex.data[d + 0] = px[s + 0];
                    tex.data[d + 1] = px[s + 1];
                    tex.data[d + 2] = px[s + 2];
                    tex.data[d + 3] = px[s + 3];
                }
            }
            return true;
        }

        // ---- Encoding (uncompressed true color; RGB input order R,G,B) ----
        static bool EncodeTga(const char* path, int W, int H,
            const std::vector<unsigned char>& rgb8, std::string& err) {
            if (W <= 0 || H <= 0) return TgaFail(err, "invalid TGA size");
            if (rgb8.size() != (size_t)W * H * 3) return TgaFail(err, "rgb8 size mismatch");
            std::vector<uint8_t> hdr(18, 0);
            hdr[2] = 2;                       // Uncompressed true color
            hdr[12] = (uint8_t)(W & 0xFF); hdr[13] = (uint8_t)((W >> 8) & 0xFF);
            hdr[14] = (uint8_t)(H & 0xFF); hdr[15] = (uint8_t)((H >> 8) & 0xFF);
            hdr[16] = 24;                     // 24bpp
            hdr[17] = 0x20;                   // top-down
            std::vector<uint8_t> body((size_t)W * H * 3);
            for (int i = 0; i < W * H; ++i) {
                body[(size_t)i * 3 + 0] = rgb8[(size_t)i * 3 + 2];   // B
                body[(size_t)i * 3 + 1] = rgb8[(size_t)i * 3 + 1];   // G
                body[(size_t)i * 3 + 2] = rgb8[(size_t)i * 3 + 0];   // R
            }
            FILE* f = std::fopen(path, "wb");
            if (!f) return TgaFail(err, "cannot open TGA for write");
            if (std::fwrite(hdr.data(), 1, hdr.size(), f) != hdr.size() ||
                std::fwrite(body.data(), 1, body.size(), f) != body.size()) {
                std::fclose(f); return TgaFail(err, "write TGA failed");
            }
            std::fclose(f);
            return true;
        }

        static bool EncodeTgaRGBA(const char* path, int W, int H,
            const std::vector<unsigned char>& rgba8, std::string& err) {
            if (W <= 0 || H <= 0) return TgaFail(err, "invalid TGA size");
            if (rgba8.size() != (size_t)W * H * 4) return TgaFail(err, "rgba8 size mismatch");
            std::vector<uint8_t> hdr(18, 0);
            hdr[2] = 2;
            hdr[12] = (uint8_t)(W & 0xFF); hdr[13] = (uint8_t)((W >> 8) & 0xFF);
            hdr[14] = (uint8_t)(H & 0xFF); hdr[15] = (uint8_t)((H >> 8) & 0xFF);
            hdr[16] = 32;
            hdr[17] = 0x28;                   // top-down + 8bit alpha
            std::vector<uint8_t> body((size_t)W * H * 4);
            for (int i = 0; i < W * H; ++i) {
                body[(size_t)i * 4 + 0] = rgba8[(size_t)i * 4 + 2];   // B
                body[(size_t)i * 4 + 1] = rgba8[(size_t)i * 4 + 1];   // G
                body[(size_t)i * 4 + 2] = rgba8[(size_t)i * 4 + 0];   // R
                body[(size_t)i * 4 + 3] = rgba8[(size_t)i * 4 + 3];   // A
            }
            FILE* f = std::fopen(path, "wb");
            if (!f) return TgaFail(err, "cannot open TGA for write");
            if (std::fwrite(hdr.data(), 1, hdr.size(), f) != hdr.size() ||
                std::fwrite(body.data(), 1, body.size(), f) != body.size()) {
                std::fclose(f); return TgaFail(err, "write TGA failed");
            }
            std::fclose(f);
            return true;
        }
    }
}
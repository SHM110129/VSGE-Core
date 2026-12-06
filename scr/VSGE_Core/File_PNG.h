#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

namespace File_Operator {
    namespace PngFile {
        namespace SD = Mathematics_and_Physics::SceneData;

        static bool PngFail(std::string& err, const std::string& msg) { err = msg; return false; }

        static uint32_t PngCrc32(const uint8_t* data, size_t len) {
            uint32_t crc = 0xFFFFFFFFu;
            for (size_t i = 0; i < len; ++i) {
                crc ^= data[i];
                for (int k = 0; k < 8; ++k)
                    crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(0u - (crc & 1u)));
            }
            return crc ^ 0xFFFFFFFFu;
        }
        static uint32_t PngAdler32(const uint8_t* data, size_t len) {
            uint32_t a = 1, b = 0;
            for (size_t i = 0; i < len; ++i) {
                a = (a + data[i]) % 65521u;
                b = (b + a) % 65521u;
            }
            return (b << 16) | a;
        }

        // ---- DEFLATE inflate ----
        struct PngBitReader {
            const uint8_t* data;
            size_t len, bytePos;
            uint32_t buf;
            int nbits;
            PngBitReader(const uint8_t* d, size_t l) : data(d), len(l), bytePos(0), buf(0), nbits(0) {}
            int ReadBit() {
                if (nbits == 0) {
                    if (bytePos >= len) return 0;
                    buf = data[bytePos++];
                    nbits = 8;
                }
                const int b = (int)(buf & 1u);
                buf >>= 1;
                --nbits;
                return b;
            }
            uint32_t ReadBits(int n) {
                uint32_t v = 0;
                for (int i = 0; i < n; ++i) v |= (uint32_t)ReadBit() << i;
                return v;
            }
            void SkipToByte() { nbits = 0; buf = 0; }
        };

        struct PngHuff {
            uint32_t minCode[16], maxCode[16];
            int valIndex[16];
            int count[16];        // Number of symbols per code length; 0 means that length is unused (skipped)
            int symbols[320];
            int nsym;
            bool empty;           // true = all code lengths are zero (allowed for the distance table; the caller rejects a literal table like this)
            PngHuff() : nsym(0), empty(false) {
                for (int i = 0; i < 16; ++i) { minCode[i] = 0; maxCode[i] = 0; valIndex[i] = 0; count[i] = 0; }
                for (int i = 0; i < 320; ++i) symbols[i] = 0;
            }
        };

        static bool PngBuildHuff(const uint8_t* lens, int nlens, PngHuff& t, std::string& err) {
            int counts[16] = { 0 };
            for (int i = 0; i < nlens; ++i) {
                if (lens[i] > 15) return PngFail(err, "invalid Huffman code length");
                if (lens[i]) counts[lens[i]]++;
            }
            counts[0] = 0;   // RFC1951: unused symbols of length 0 take no part in the tree
            int any = 0;
            for (int i = 1; i <= 15; ++i) any += counts[i];
            if (any == 0) {
                // An empty table is legal: RFC1951 allows an all-zero distance table (pure literal data);
                // whether the literal/length table must be non-empty is checked by the caller, PngInflate.
                t = PngHuff();
                t.empty = true;
                return true;
            }
            int left = 1;
            for (int len = 1; len <= 15; ++len) {
                left <<= 1;
                left -= counts[len];
                if (left < 0) return PngFail(err, "over-subscribed Huffman table");
            }
            uint32_t code = 0;
            int next = 0;
            t.nsym = nlens;
            for (int len = 1; len <= 15; ++len) {
                code = (code + (uint32_t)counts[len - 1]) << 1;
                t.minCode[len] = code;
                t.count[len] = counts[len];
                t.maxCode[len] = (counts[len] > 0) ? (code + (uint32_t)counts[len] - 1u) : 0u;
                t.valIndex[len] = next;
                for (int sym = 0; sym < nlens; ++sym)
                    if (lens[sym] == len) t.symbols[next++] = sym;
            }
            return true;
        }

        static int PngDecodeHuff(PngBitReader& br, const PngHuff& t) {
            if (t.empty) return -1;
            uint32_t code = 0;
            for (int len = 1; len <= 15; ++len) {
                code = (code << 1) | (uint32_t)br.ReadBit();
                if (t.count[len] > 0 && code <= t.maxCode[len])
                    return t.symbols[t.valIndex[len] + (int)(code - t.minCode[len])];
            }
            return -1;
        }

        static bool PngInflate(const uint8_t* src, size_t srcLen, std::vector<uint8_t>& out, std::string& err) {
            if (srcLen < 6) return PngFail(err, "zlib stream too short");
            if ((src[0] & 0x0F) != 8) return PngFail(err, "zlib method is not deflate");
            if ((((uint32_t)src[0] << 8) | src[1]) % 31u != 0) return PngFail(err, "zlib header check failed");
            if (src[1] & 0x20) return PngFail(err, "zlib preset dictionary not supported");
            PngBitReader br(src + 2, srcLen - 2);
            out.clear();
            out.reserve((size_t)1 << 16);
            static const int kLenBase[29] = { 3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,35,43,51,59,67,83,99,115,131,163,195,227,258 };
            static const int kLenExtra[29] = { 0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,3,3,3,3,4,4,4,4,5,5,5,5,0 };
            static const int kDistBase[30] = { 1,2,3,4,5,7,9,13,17,25,33,49,65,97,129,193,257,385,513,769,1025,1537,2049,3073,4097,6145,8193,12289,16385,24577 };
            static const int kDistExtra[30] = { 0,0,0,0,1,1,2,2,3,3,4,4,5,5,6,6,7,7,8,8,9,9,10,10,11,11,12,12,13,13 };
            static const int kClOrder[19] = { 16,17,18,0,8,7,9,6,10,5,11,4,12,3,13,2,14,1,15 };
            bool final = false;
            while (!final) {
                final = br.ReadBit() != 0;
                const int btype = (int)br.ReadBits(2);
                if (btype == 0) {
                    br.SkipToByte();
                    if (br.bytePos + 4 > br.len) return PngFail(err, "stored block overruns stream");
                    const uint32_t len = (uint32_t)br.data[br.bytePos] | ((uint32_t)br.data[br.bytePos + 1] << 8);
                    const uint32_t nlen = (uint32_t)br.data[br.bytePos + 2] | ((uint32_t)br.data[br.bytePos + 3] << 8);
                    if ((len ^ 0xFFFFu) != nlen) return PngFail(err, "stored block LEN/NLEN mismatch");
                    br.bytePos += 4;
                    if (br.bytePos + len > br.len) return PngFail(err, "stored block overruns stream");
                    out.insert(out.end(), br.data + br.bytePos, br.data + br.bytePos + len);
                    br.bytePos += len;
                }
                else if (btype == 1 || btype == 2) {
                    PngHuff lt, dt;
                    if (btype == 1) {
                        uint8_t ll[288], dl[30];
                        for (int i = 0; i < 144; ++i) ll[i] = 8;
                        for (int i = 144; i < 256; ++i) ll[i] = 9;
                        for (int i = 256; i < 280; ++i) ll[i] = 7;
                        for (int i = 280; i < 288; ++i) ll[i] = 8;
                        for (int i = 0; i < 30; ++i) dl[i] = 5;
                        if (!PngBuildHuff(ll, 288, lt, err)) return false;
                        if (!PngBuildHuff(dl, 30, dt, err)) return false;
                    }
                    else {
                        const int hlit = (int)br.ReadBits(5) + 257;
                        const int hdist = (int)br.ReadBits(5) + 1;
                        const int hclen = (int)br.ReadBits(4) + 4;
                        if (hlit > 286 || hdist > 30) return PngFail(err, "dynamic Huffman code count out of range");
                        uint8_t cl[19] = { 0 };
                        for (int i = 0; i < hclen; ++i) cl[kClOrder[i]] = (uint8_t)br.ReadBits(3);
                        PngHuff clt;
                        if (!PngBuildHuff(cl, 19, clt, err)) return false;
                        uint8_t lens[316];
                        const int nlens = hlit + hdist;
                        int i = 0;
                        while (i < nlens) {
                            const int sym = PngDecodeHuff(br, clt);
                            if (sym < 0) return PngFail(err, "invalid code length symbol");
                            if (sym < 16) lens[i++] = (uint8_t)sym;
                            else if (sym == 16) {
                                if (i == 0) return PngFail(err, "repeat code with no previous length");
                                const int rep = 3 + (int)br.ReadBits(2);
                                for (int k = 0; k < rep && i < nlens; ++k) lens[i++] = lens[i - 1];
                            }
                            else if (sym == 17) {
                                const int rep = 3 + (int)br.ReadBits(3);
                                for (int k = 0; k < rep && i < nlens; ++k) lens[i++] = 0;
                            }
                            else {
                                const int rep = 11 + (int)br.ReadBits(7);
                                for (int k = 0; k < rep && i < nlens; ++k) lens[i++] = 0;
                            }
                        }
                        if (i != nlens) return PngFail(err, "code length count mismatch");
                        if (!PngBuildHuff(lens, hlit, lt, err)) return false;
                        if (lt.empty) return PngFail(err, "empty literal/length table");
                        if (!PngBuildHuff(lens + hlit, hdist, dt, err)) return false;
                    }
                    for (;;) {
                        const int sym = PngDecodeHuff(br, lt);
                        if (sym < 0) return PngFail(err, "invalid literal/length symbol");
                        if (sym < 256) { out.push_back((uint8_t)sym); continue; }
                        if (sym == 256) break;
                        const int li = sym - 257;
                        if (li > 28) return PngFail(err, "invalid length symbol");
                        const int length = kLenBase[li] + (int)br.ReadBits(kLenExtra[li]);
                        if (dt.empty) return PngFail(err, "length symbol with empty distance table");
                        const int dsym = PngDecodeHuff(br, dt);
                        if (dsym < 0 || dsym > 29) return PngFail(err, "invalid distance symbol");
                        const int dist = kDistBase[dsym] + (int)br.ReadBits(kDistExtra[dsym]);
                        if (dist > (int)out.size()) return PngFail(err, "distance too far back");
                        const size_t back = out.size() - (size_t)dist;
                        for (int k = 0; k < length; ++k) out.push_back(out[back + (size_t)k]);
                    }
                }
                else return PngFail(err, "invalid block type");
            }
            br.SkipToByte();
            if (br.bytePos + 4 > br.len) return PngFail(err, "zlib missing Adler32");
            const uint32_t expect = ((uint32_t)br.data[br.bytePos] << 24) | ((uint32_t)br.data[br.bytePos + 1] << 16)
                | ((uint32_t)br.data[br.bytePos + 2] << 8) | (uint32_t)br.data[br.bytePos + 3];
            if (expect != PngAdler32(out.data(), out.size())) return PngFail(err, "Adler32 mismatch");
            return true;
        }

        static bool PngReadU32(const uint8_t* p, uint32_t& v) {
            v = ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | (uint32_t)p[3];
            return true;
        }

        // Takes the complete PNG bytes and outputs RGBA8 into a Texture2D (channels = 4).
        static bool DecodePng(const std::vector<uint8_t>& bytes, SD::Texture2D& tex, std::string& err) {
            static const uint8_t kSig[8] = { 0x89,0x50,0x4E,0x47,0x0D,0x0A,0x1A,0x0A };
            if (bytes.size() < 33) return PngFail(err, "PNG too small");
            if (std::memcmp(bytes.data(), kSig, 8) != 0) return PngFail(err, "not a PNG (signature mismatch)");
            size_t pos = 8;
            int width = 0, height = 0, bitDepth = 0, colorType = 0, interlace = 0;
            bool haveIhdr = false;
            std::vector<uint8_t> idat;
            for (;;) {
                if (pos + 12 > bytes.size()) return PngFail(err, "PNG chunk overruns file");
                uint32_t clen = 0;
                PngReadU32(bytes.data() + pos, clen);
                if (pos + 12u + clen > bytes.size()) return PngFail(err, "PNG chunk length overruns file");
                const char* ct = (const char*)bytes.data() + pos + 4;
                const uint8_t* cd = bytes.data() + pos + 8;
                if (ct[0] == 'I' && ct[1] == 'H' && ct[2] == 'D' && ct[3] == 'R') {
                    if (clen != 13) return PngFail(err, "IHDR length must be 13");
                    uint32_t w = 0, h = 0;
                    PngReadU32(cd, w); PngReadU32(cd + 4, h);
                    width = (int)w; height = (int)h;
                    bitDepth = (int)cd[8];
                    colorType = (int)cd[9];
                    interlace = (int)cd[12];
                    haveIhdr = true;
                }
                else if (ct[0] == 'I' && ct[1] == 'D' && ct[2] == 'A' && ct[3] == 'T') {
                    idat.insert(idat.end(), cd, cd + clen);
                }
                else if (ct[0] == 'I' && ct[1] == 'E' && ct[2] == 'N' && ct[3] == 'D') {
                    break;
                }
                pos += 12u + clen;
            }
            if (!haveIhdr) return PngFail(err, "PNG missing IHDR");
            if (width <= 0 || height <= 0 || width > 4096 || height > 4096) return PngFail(err, "PNG dimensions out of range");
            if (interlace != 0) return PngFail(err, "interlaced PNG not supported");
            if (bitDepth != 8) return PngFail(err, "only 8-bit PNG supported");
            int ch;
            if (colorType == 0) ch = 1;
            else if (colorType == 2) ch = 3;
            else if (colorType == 4) ch = 2;
            else if (colorType == 6) ch = 4;
            else return PngFail(err, "unsupported PNG color type (palette not supported)");
            if (idat.empty()) return PngFail(err, "PNG has no IDAT");

            std::vector<uint8_t> raw;
            if (!PngInflate(idat.data(), idat.size(), raw, err)) return false;
            const size_t rowBytes = (size_t)width * (size_t)ch;
            const size_t stride = rowBytes + 1;
            if (raw.size() < stride * (size_t)height) return PngFail(err, "inflated data too short");

            std::vector<uint8_t> img(rowBytes * (size_t)height);
            for (int y = 0; y < height; ++y) {
                const uint8_t* src = raw.data() + (size_t)y * stride;
                uint8_t* dst = img.data() + (size_t)y * rowBytes;
                uint8_t* prev = (y > 0) ? dst - rowBytes : nullptr;
                const uint8_t filter = src[0];
                const uint8_t* cur = src + 1;
                for (size_t x = 0; x < rowBytes; ++x) {
                    const int a = (x >= (size_t)ch) ? (int)dst[x - (size_t)ch] : 0;
                    const int b = prev ? (int)prev[x] : 0;
                    const int c = (prev && x >= (size_t)ch) ? (int)prev[x - (size_t)ch] : 0;
                    int v;
                    switch (filter) {
                    case 0: v = (int)cur[x]; break;
                    case 1: v = (int)cur[x] + a; break;
                    case 2: v = (int)cur[x] + b; break;
                    case 3: v = (int)cur[x] + ((a + b) >> 1); break;
                    case 4: {
                        const int p = a + b - c;
                        const int pa = std::abs(p - a), pb = std::abs(p - b), pc = std::abs(p - c);
                        v = (int)cur[x] + ((pa <= pb && pa <= pc) ? a : (pb <= pc ? b : c));
                        break;
                    }
                    default: return PngFail(err, "invalid PNG filter type");
                    }
                    dst[x] = (uint8_t)(v & 0xFF);
                }
            }

            tex.width = width;
            tex.height = height;
            tex.channels = 4;
            tex.data.clear();
            tex.data.reserve((size_t)width * (size_t)height * 4);
            tex.mips.clear();
            for (int i = 0; i < width * height; ++i) {
                uint8_t r, g, b, a;
                if (colorType == 0) { r = g = b = img[(size_t)i]; a = 255; }
                else if (colorType == 2) { r = img[(size_t)i * 3]; g = img[(size_t)i * 3 + 1]; b = img[(size_t)i * 3 + 2]; a = 255; }
                else if (colorType == 4) { r = g = b = img[(size_t)i * 2]; a = img[(size_t)i * 2 + 1]; }
                else { r = img[(size_t)i * 4]; g = img[(size_t)i * 4 + 1]; b = img[(size_t)i * 4 + 2]; a = img[(size_t)i * 4 + 3]; }
                tex.data.push_back(r);
                tex.data.push_back(g);
                tex.data.push_back(b);
                tex.data.push_back(a);
            }
            return true;
        }

        static bool LoadPng(const char* path, SD::Texture2D& tex, std::string& err) {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open()) return PngFail(err, "cannot open PNG file");
            in.seekg(0, std::ios::end);
            const std::streamoff sz = in.tellg();
            if (sz < 0 || !in.seekg(0, std::ios::beg)) return PngFail(err, "cannot seek PNG file");
            if (!SD::CheckMemoryBudget((size_t)sz, SD::MemoryBudget4GB, err)) return false;
            std::vector<uint8_t> bytes((size_t)sz);
            if (sz && !in.read((char*)bytes.data(), sz)) return PngFail(err, "read PNG file failed");
            return DecodePng(bytes, tex, err);
        }

        // ================== Encoding (RGB / RGBA, uncompressed stored DEFLATE) ==================
        static void PngWriteU32(std::vector<uint8_t>& out, uint32_t v) {
            out.push_back((uint8_t)(v >> 24));
            out.push_back((uint8_t)(v >> 16));
            out.push_back((uint8_t)(v >> 8));
            out.push_back((uint8_t)v);
        }
        static void PngChunk(std::vector<uint8_t>& out, const char type[4],
            const std::vector<uint8_t>& data) {
            PngWriteU32(out, (uint32_t)data.size());
            const size_t tpos = out.size();
            out.insert(out.end(), type, type + 4);
            out.insert(out.end(), data.begin(), data.end());
            out.push_back(0u); out.push_back(0u); out.push_back(0u); out.push_back(0u);   // CRC placeholder
            const uint32_t crc = PngCrc32(out.data() + tpos, 4 + data.size());
            const size_t cpos = out.size() - 4;
            out[cpos + 0] = (uint8_t)(crc >> 24);
            out[cpos + 1] = (uint8_t)(crc >> 16);
            out[cpos + 2] = (uint8_t)(crc >> 8);
            out[cpos + 3] = (uint8_t)crc;
        }
        // Encodes 8-bit RGB/RGBA as PNG; channels is 3 or 4. Uncompressed (stored) output is large but correct and free of external dependencies.
        static bool EncodePng(const char* path, int W, int H,
            const std::vector<unsigned char>& rgb8, int channels, std::string& err) {
            if (W <= 0 || H <= 0) return PngFail(err, "invalid PNG size");
            if (channels != 3 && channels != 4) return PngFail(err, "PNG channels must be 3 or 4");
            if (rgb8.size() != (size_t)W * (size_t)H * (size_t)channels)
                return PngFail(err, "rgb8 size mismatch");

            // Raw data: one filter byte (0) plus the row pixels per line
            const size_t rowLen = (size_t)W * (size_t)channels;
            const size_t stride = rowLen + 1;
            const size_t rawLen = stride * (size_t)H;
            std::vector<uint8_t> raw(rawLen, 0);
            for (int y = 0; y < H; ++y) {
                uint8_t* dst = raw.data() + (size_t)y * stride;
                dst[0] = 0;   // filter none
                const unsigned char* src = rgb8.data() + (size_t)y * rowLen;
                for (size_t i = 0; i < rowLen; ++i) dst[1 + i] = src[i];
            }

            // zlib wrapper: 0x78 0x01 plus DEFLATE stored blocks plus Adler32
            std::vector<uint8_t> z;
            z.push_back(0x78); z.push_back(0x01);
            size_t off = 0;
            while (off < rawLen) {
                const size_t chunk = std::min((size_t)65535, rawLen - off);
                const bool final = (off + chunk >= rawLen);
                z.push_back(final ? 0x01 : 0x00);
                const uint16_t len = (uint16_t)chunk;
                const uint16_t nlen = (uint16_t)(~len);
                z.push_back((uint8_t)(len & 0xFF));
                z.push_back((uint8_t)(len >> 8));
                z.push_back((uint8_t)(nlen & 0xFF));
                z.push_back((uint8_t)(nlen >> 8));
                z.insert(z.end(), raw.begin() + (long)off, raw.begin() + (long)(off + chunk));
                off += chunk;
            }
            const uint32_t adler = PngAdler32(raw.data(), raw.size());
            z.push_back((uint8_t)(adler >> 24));
            z.push_back((uint8_t)(adler >> 16));
            z.push_back((uint8_t)(adler >> 8));
            z.push_back((uint8_t)adler);

            // Assemble the PNG
            std::vector<uint8_t> png;
            const uint8_t sig[8] = { 0x89,0x50,0x4E,0x47,0x0D,0x0A,0x1A,0x0A };
            png.insert(png.end(), sig, sig + 8);

            std::vector<uint8_t> ihdr;
            PngWriteU32(ihdr, (uint32_t)W);
            PngWriteU32(ihdr, (uint32_t)H);
            ihdr.push_back(8);                                   // bit depth
            ihdr.push_back((uint8_t)(channels == 4 ? 6 : 2));    // color type 6=RGBA / 2=RGB
            ihdr.push_back(0);                                   // compression
            ihdr.push_back(0);                                   // filter
            ihdr.push_back(0);                                   // interlace
            PngChunk(png, "IHDR", ihdr);
            PngChunk(png, "IDAT", z);
            PngChunk(png, "IEND", std::vector<uint8_t>());

            FILE* f = std::fopen(path, "wb");
            if (!f) return PngFail(err, "cannot open PNG for write");
            if (std::fwrite(png.data(), 1, png.size(), f) != png.size()) {
                std::fclose(f); return PngFail(err, "write PNG failed");
            }
            std::fclose(f);
            return true;
        }
    }
}
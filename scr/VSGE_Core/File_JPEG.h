#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

namespace File_Operator {
    namespace JpegFile {
        namespace SD = Mathematics_and_Physics::SceneData;

        static bool JpgFail(std::string& err, const std::string& msg) { err = msg; return false; }
        static uint16_t JpgReadU16(const uint8_t* p) { return (uint16_t)(((uint16_t)p[0] << 8) | p[1]); }

        // 8x8 natural order -> zigzag order (k is the zigzag index and the value is the natural linear position)
        static const int kJpgZigzag[64] = {
            0, 1, 8,16, 9, 2, 3,10,
            17,24,32,25,18,11, 4, 5,
            12,19,26,33,40,48,41,34,
            27,20,13, 6, 7,14,21,28,
            35,42,49,56,57,50,43,36,
            29,22,15,23,30,37,44,51,
            58,59,52,45,38,31,39,46,
            53,60,61,54,47,55,62,63
        };

        // ---- Entropy-decode bit reader (MSB-first; handles FF00 stuffing) ----
        struct JpgBitReader {
            const uint8_t* data; size_t len, pos;
            uint32_t buf; int nbits;
            JpgBitReader() : data(nullptr), len(0), pos(0), buf(0), nbits(0) {}
            void Start(const uint8_t* d, size_t l) { data = d; len = l; pos = 0; buf = 0; nbits = 0; }
            int ReadBit() {
                if (nbits == 0) {
                    if (pos >= len) return -1;
                    uint8_t b = data[pos++];
                    if (b == 0xFF) {
                        if (pos < len && data[pos] == 0x00) ++pos;   // Byte stuffing
                        else return -1;                               // Unexpected marker or end of data
                    }
                    buf = b; nbits = 8;
                }
                const int bit = (buf >> 7) & 1;
                buf <<= 1; --nbits;
                return bit;
            }
            int ReadBits(int n) {
                int v = 0;
                for (int i = 0; i < n; ++i) {
                    const int b = ReadBit();
                    if (b < 0) return -1;
                    v = (v << 1) | b;
                }
                return v;
            }
        };

        // ---- Canonical Huffman table (JPEG code lengths 1..16) ----
        struct JpgHuff {
            uint32_t minCode[17], maxCode[17];
            int valIndex[17];
            int count[17];        // Number of symbols per code length (0 means that length is unused)
            int symbols[256];
            int nsym;
            JpgHuff() : nsym(0) {
                for (int i = 0; i < 17; ++i) { minCode[i] = maxCode[i] = 0; valIndex[i] = 0; count[i] = 0; }
                for (int i = 0; i < 256; ++i) symbols[i] = 0;
            }
        };

        static bool JpgBuildHuff(const uint8_t* counts, const uint8_t* vals, int nvals,
            JpgHuff& t, std::string& err) {
            int total = 0;
            for (int i = 0; i < 16; ++i) total += counts[i];
            if (total != nvals) return JpgFail(err, "Huffman table count mismatch");
            uint32_t code = 0;
            int vi = 0;
            for (int len = 1; len <= 16; ++len) {
                t.minCode[len] = code;
                t.valIndex[len] = vi;
                t.count[len] = (int)counts[len - 1];
                t.maxCode[len] = (counts[len - 1] > 0) ? (code + (uint32_t)counts[len - 1] - 1u) : 0u;
                for (int i = 0; i < counts[len - 1]; ++i) {
                    if (vi >= nvals) return JpgFail(err, "Huffman values overrun");
                    t.symbols[vi] = vals[vi];
                    ++vi;
                    ++code;
                }
                code <<= 1;
            }
            t.nsym = nvals;
            return true;
        }
        static int JpgDecodeSymbol(JpgBitReader& br, const JpgHuff& t) {
            uint32_t code = 0;
            for (int len = 1; len <= 16; ++len) {
                const int b = br.ReadBit();
                if (b < 0) return -1;
                code = (code << 1) | (uint32_t)b;
                if (t.count[len] > 0 && code <= t.maxCode[len])
                    return t.symbols[t.valIndex[len] + (int)(code - t.minCode[len])];
            }
            return -1;
        }
        // Magnitude decoding (extend): s == 0 -> 0; otherwise s bits are read and negative values are sign-extended.
        static int JpgReceive(JpgBitReader& br, int s) {
            if (s <= 0) return 0;
            const int v = br.ReadBits(s);
            if (v < 0) return INT_MIN;
            return (v < (1 << (s - 1))) ? v - (1 << s) + 1 : v;
        }

        // ---- Annex K standard Huffman tables (used when DHT is missing) ----
        static const uint8_t kDcLumaCounts[16] = { 0,1,5,1,1,1,1,1,1,0,0,0,0,0,0,0 };
        static const uint8_t kDcLumaVals[12] = { 0,1,2,3,4,5,6,7,8,9,10,11 };
        static const uint8_t kAcLumaCounts[16] = { 0,2,1,3,3,2,4,3,5,5,4,4,0,0,1,0x7D };
        static const uint8_t kAcLumaVals[162] = {
            0x01,0x02,0x03,0x00,0x04,0x11,0x05,0x12,0x21,0x31,0x41,0x06,0x13,0x51,0x61,0x07,
            0x22,0x71,0x14,0x32,0x81,0x91,0xA1,0x08,0x23,0x42,0xB1,0xC1,0x15,0x52,0xD1,0xF0,
            0x24,0x33,0x62,0x72,0x82,0x09,0x0A,0x16,0x17,0x18,0x19,0x1A,0x25,0x26,0x27,0x28,
            0x29,0x2A,0x34,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,0x44,0x45,0x46,0x47,0x48,0x49,
            0x4A,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,0x64,0x65,0x66,0x67,0x68,0x69,
            0x6A,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x83,0x84,0x85,0x86,0x87,0x88,0x89,
            0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0xA2,0xA3,0xA4,0xA5,0xA6,0xA7,
            0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xC2,0xC3,0xC4,0xC5,
            0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,0xD7,0xD8,0xD9,0xDA,0xE1,0xE2,
            0xE3,0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF1,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,
            0xF9,0xFA
        };
        static const uint8_t kDcChromaCounts[16] = { 0,3,1,1,1,1,1,1,1,1,1,0,0,0,0,0 };
        static const uint8_t kDcChromaVals[12] = { 0,1,2,3,4,5,6,7,8,9,10,11 };
        static const uint8_t kAcChromaCounts[16] = { 0,2,1,2,4,4,3,4,7,5,4,4,0,1,2,0x77 };
        static const uint8_t kAcChromaVals[162] = {
            0x00,0x01,0x02,0x03,0x11,0x04,0x05,0x21,0x31,0x06,0x12,0x41,0x51,0x07,0x61,0x71,
            0x13,0x22,0x32,0x81,0x08,0x14,0x42,0x91,0xA1,0xB1,0xC1,0x09,0x23,0x33,0x52,0xF0,
            0x15,0x62,0x72,0xD1,0x0A,0x16,0x24,0x34,0xE1,0x25,0xF1,0x17,0x18,0x19,0x1A,0x26,
            0x27,0x28,0x29,0x2A,0x35,0x36,0x37,0x38,0x39,0x3A,0x43,0x44,0x45,0x46,0x47,0x48,
            0x49,0x4A,0x53,0x54,0x55,0x56,0x57,0x58,0x59,0x5A,0x63,0x64,0x65,0x66,0x67,0x68,
            0x69,0x6A,0x73,0x74,0x75,0x76,0x77,0x78,0x79,0x7A,0x82,0x83,0x84,0x85,0x86,0x87,
            0x88,0x89,0x8A,0x92,0x93,0x94,0x95,0x96,0x97,0x98,0x99,0x9A,0xA2,0xA3,0xA4,0xA5,
            0xA6,0xA7,0xA8,0xA9,0xAA,0xB2,0xB3,0xB4,0xB5,0xB6,0xB7,0xB8,0xB9,0xBA,0xC2,0xC3,
            0xC4,0xC5,0xC6,0xC7,0xC8,0xC9,0xCA,0xD2,0xD3,0xD4,0xD5,0xD6,0xD7,0xD8,0xD9,0xDA,
            0xE2,0xE3,0xE4,0xE5,0xE6,0xE7,0xE8,0xE9,0xEA,0xF2,0xF3,0xF4,0xF5,0xF6,0xF7,0xF8,
            0xF9,0xFA
        };

        // ---- Dequantization plus IDCT ----
        static void JpgIdct8x8(const double in[64], double out[64]) {
            const double kPi = 3.14159265358979323846;
            double tmp[64];
            for (int y = 0; y < 8; ++y) {
                for (int x = 0; x < 8; ++x) {
                    double s = 0.0;
                    for (int u = 0; u < 8; ++u) {
                        const double cu = (u == 0) ? 0.70710678118654752440 : 1.0;
                        s += cu * in[y * 8 + u] * std::cos((2.0 * x + 1.0) * u * kPi / 16.0);
                    }
                    tmp[y * 8 + x] = 0.5 * s;
                }
            }
            for (int x = 0; x < 8; ++x) {
                for (int y = 0; y < 8; ++y) {
                    double s = 0.0;
                    for (int v = 0; v < 8; ++v) {
                        const double cv = (v == 0) ? 0.70710678118654752440 : 1.0;
                        s += cv * tmp[v * 8 + x] * std::cos((2.0 * y + 1.0) * v * kPi / 16.0);
                    }
                    out[y * 8 + x] = 0.5 * s;
                }
            }
        }
        static int JpgClamp255(double v) {
            const int i = (int)(v + 0.5);
            return i < 0 ? 0 : (i > 255 ? 255 : i);
        }

        // ---- Decodes one 8x8 block (natural-order coefficients after dequantization, without the +128 bias) ----
        static bool JpgDecodeBlock(JpgBitReader& br, const JpgHuff& dcTable, const JpgHuff& acTable,
            int& prevDC, const int quantNat[64], double out[64], std::string& err) {
            int coeff[64];
            for (int i = 0; i < 64; ++i) coeff[i] = 0;
            const int cat = JpgDecodeSymbol(br, dcTable);
            if (cat < 0) return JpgFail(err, "bad DC symbol");
            if (cat > 11) return JpgFail(err, "DC category out of range");
            const int diff = JpgReceive(br, cat);
            if (diff == INT_MIN) return JpgFail(err, "truncated DC magnitude");
            prevDC += diff;
            coeff[0] = prevDC;
            for (int k = 1; k < 64; ) {
                const int sym = JpgDecodeSymbol(br, acTable);
                if (sym < 0) return JpgFail(err, "bad AC symbol");
                if (sym == 0) break;
                const int run = sym >> 4, size = sym & 15;
                k += run;
                if (k >= 64) return JpgFail(err, "AC run overruns block");
                if (size > 10) return JpgFail(err, "AC magnitude out of range");
                const int val = JpgReceive(br, size);
                if (val == INT_MIN) return JpgFail(err, "truncated AC magnitude");
                coeff[kJpgZigzag[k]] = val;
                ++k;
            }
            for (int i = 0; i < 64; ++i) out[i] = (double)coeff[i] * (double)quantNat[i];
            return true;
        }

        // ---- Main entry point: baseline SOF0, 8-bit, 4:4:4 or grayscale; outputs an RGBA8 Texture2D ----
        static bool DecodeJpeg(const std::vector<uint8_t>& bytes, SD::Texture2D& tex, std::string& err) {
            if (bytes.size() < 4 || bytes[0] != 0xFF || bytes[1] != 0xD8)
                return JpgFail(err, "not a JPEG (SOI missing)");
            int width = 0, height = 0, ncomp = 0;
            struct Comp { int id, h, v, tq, dcTable, acTable; };
            Comp comps[4];
            int compIndex[5] = { -1,-1,-1,-1,-1 };
            int quantNat[4][64];
            bool haveQuant[4] = { false, false, false, false };
            bool haveSof = false;
            JpgHuff dcHuff[2], acHuff[2];
            std::string perr;
            if (!JpgBuildHuff(kDcLumaCounts, kDcLumaVals, 12, dcHuff[0], perr)) return false;
            if (!JpgBuildHuff(kAcLumaCounts, kAcLumaVals, 162, acHuff[0], perr)) return false;
            if (!JpgBuildHuff(kDcChromaCounts, kDcChromaVals, 12, dcHuff[1], perr)) return false;
            if (!JpgBuildHuff(kAcChromaCounts, kAcChromaVals, 162, acHuff[1], perr)) return false;

            size_t pos = 2;
            for (;;) {
                if (pos + 2 > bytes.size()) return JpgFail(err, "truncated JPEG");
                if (bytes[pos] != 0xFF) return JpgFail(err, "expected marker");
                uint8_t m = bytes[pos + 1];
                while (m == 0xFF) {
                    ++pos;
                    if (pos + 2 > bytes.size()) return JpgFail(err, "truncated JPEG");
                    m = bytes[pos + 1];
                }
                pos += 2;
                if (m == 0xD9) break;
                if (m == 0xD8 || m == 0x01) continue;
                if (m >= 0xD0 && m <= 0xD7) return JpgFail(err, "restart markers not supported");
                if (pos + 2 > bytes.size()) return JpgFail(err, "segment length overruns file");
                const uint16_t seglen = JpgReadU16(&bytes[pos]);
                if (seglen < 2 || pos + seglen > bytes.size()) return JpgFail(err, "segment length overruns file");
                const uint8_t* seg = bytes.data() + pos + 2;
                const size_t segdata = (size_t)seglen - 2;

                if (m == 0xDB) {   // DQT
                    size_t q = 0;
                    while (q < segdata) {
                        const uint8_t pq = seg[q++];
                        const int tq = pq & 15, prec = pq >> 4;
                        if (prec != 0) return JpgFail(err, "16-bit quantization table not supported");
                        if (tq > 3) return JpgFail(err, "quantization table id out of range");
                        if (q + 64 > segdata) return JpgFail(err, "DQT overruns segment");
                        int raw[64];
                        for (int i = 0; i < 64; ++i) {
                            raw[i] = seg[q++];
                            if (raw[i] == 0) return JpgFail(err, "zero quantization value");
                        }
                        for (int i = 0; i < 64; ++i) quantNat[tq][kJpgZigzag[i]] = raw[i];
                        haveQuant[tq] = true;
                    }
                }
                else if (m == 0xC0) {   // SOF0
                    if (segdata < 6) return JpgFail(err, "SOF0 too short");
                    if (seg[0] != 8) return JpgFail(err, "only 8-bit JPEG supported");
                    height = (int)JpgReadU16(seg + 1);
                    width = (int)JpgReadU16(seg + 3);
                    ncomp = seg[5];
                    if (ncomp < 1 || ncomp > 4) return JpgFail(err, "component count out of range");
                    if (segdata < 6u + 3u * (size_t)ncomp) return JpgFail(err, "SOF0 component data overruns segment");
                    for (int i = 0; i < ncomp; ++i) {
                        const int id = seg[6 + 3 * i];
                        const int hv = seg[6 + 3 * i + 1];
                        const int tq = seg[6 + 3 * i + 2];
                        const int h = hv >> 4, v = hv & 15;
                        if (id < 1 || id > 4) return JpgFail(err, "component id out of range");
                        if (h < 1 || h > 4 || v < 1 || v > 4) return JpgFail(err, "sampling factor out of range");
                        if (tq > 3) return JpgFail(err, "quantization table id out of range");
                        comps[i].id = id; comps[i].h = h; comps[i].v = v; comps[i].tq = tq;
                        comps[i].dcTable = (ncomp == 1) ? 0 : (id == 1 ? 0 : 1);
                        comps[i].acTable = (ncomp == 1) ? 0 : (id == 1 ? 0 : 1);
                        compIndex[id] = i;
                    }
                    for (int i = 0; i < ncomp; ++i)
                        if (comps[i].h > 2 || comps[i].v > 2)
                            return JpgFail(err, "sampling factor >2 not supported");
                    haveSof = true;
                }
                else if (m == 0xC4) {   // DHT
                    size_t q = 0;
                    while (q < segdata) {
                        const uint8_t tc = seg[q++];
                        const int cls = tc >> 4, id = tc & 15;
                        if (id > 1) return JpgFail(err, "Huffman table id out of range (0/1 only)");
                        uint8_t counts[16];
                        for (int i = 0; i < 16; ++i) {
                            if (q >= segdata) return JpgFail(err, "DHT overruns segment");
                            counts[i] = seg[q++];
                        }
                        int nvals = 0;
                        for (int i = 0; i < 16; ++i) nvals += counts[i];
                        if (q + (size_t)nvals > segdata) return JpgFail(err, "DHT values overrun segment");
                        if (cls == 0) {
                            if (!JpgBuildHuff(counts, seg + q, nvals, dcHuff[id], err)) return false;
                        }
                        else {
                            if (!JpgBuildHuff(counts, seg + q, nvals, acHuff[id], err)) return false;
                        }
                        q += (size_t)nvals;
                    }
                }
                else if (m == 0xDA) {   // SOS
                    if (!haveSof) return JpgFail(err, "SOS before SOF");
                    if (segdata < 4) return JpgFail(err, "SOS too short");
                    const int ns = seg[0];
                    if (ns < 1 || ns > 4) return JpgFail(err, "scan component count out of range");
                    if (segdata < 1u + 2u * (size_t)ns + 3u) return JpgFail(err, "SOS overruns segment");
                    for (int i = 0; i < ns; ++i) {
                        const int id = seg[1 + 2 * i];
                        const int td = seg[1 + 2 * i + 1] >> 4;
                        const int ta = seg[1 + 2 * i + 1] & 15;
                        if (id < 1 || id > 4 || compIndex[id] < 0) return JpgFail(err, "scan component id invalid");
                        comps[compIndex[id]].dcTable = td;
                        comps[compIndex[id]].acTable = ta;
                        if (td > 1 || ta > 1) return JpgFail(err, "Huffman table id out of range (0/1 only)");
                    }
                    const int ss = seg[1 + 2 * ns], se = seg[2 + 2 * ns];
                    if (ss != 0 || se != 63) return JpgFail(err, "progressive scans not supported");
                    if (ns != ncomp) return JpgFail(err, "non-interleaved scan not supported");

                    for (int i = 0; i < ncomp; ++i)
                        if (comps[i].tq > 3 || !haveQuant[comps[i].tq])
                            return JpgFail(err, "quantization table not defined");

                    JpgBitReader br;
                    br.Start(bytes.data() + pos + seglen, bytes.size() - (pos + seglen));
                    int prevDC[4] = { 0, 0, 0, 0 };
                    std::vector<uint8_t> img((size_t)width* (size_t)height * 4, 0);
                    // Sampling factors (supports 4:4:4 / 4:2:2 / 4:2:0 and similar combinations with h,v <= 2)
                    int maxH = 1, maxV = 1;
                    for (int i = 0; i < ncomp; ++i) {
                        if (comps[i].h > maxH) maxH = comps[i].h;
                        if (comps[i].v > maxV) maxV = comps[i].v;
                    }
                    const int mcuX = (width + maxH * 8 - 1) / (maxH * 8);
                    const int mcuY = (height + maxV * 8 - 1) / (maxV * 8);
                    // Component planes (in sample units): the plane width of component i is mcuX * h_i * 8
                    std::vector<double> plane[4];
                    int planeW[4] = { 0, 0, 0, 0 }, planeH[4] = { 0, 0, 0, 0 };
                    for (int i = 0; i < ncomp; ++i) {
                        planeW[i] = mcuX * comps[i].h * 8;
                        planeH[i] = mcuY * comps[i].v * 8;
                        plane[i].assign((size_t)planeW[i] * (size_t)planeH[i], 0.0);
                    }
                    // Interleaved scan: components are stored inside an MCU in ascending component id order (standard encoder convention)
                    int order[4];
                    for (int i = 0; i < ncomp; ++i) order[i] = i;
                    std::sort(order, order + ncomp,
                        [&](int a, int b) { return comps[a].id < comps[b].id; });
                    double blk[64];
                    for (int my = 0; my < mcuY; ++my) {
                        for (int mx = 0; mx < mcuX; ++mx) {
                            for (int oi = 0; oi < ncomp; ++oi) {
                                const int i = order[oi];
                                for (int by = 0; by < comps[i].v; ++by) {
                                    for (int bx = 0; bx < comps[i].h; ++bx) {
                                        if (!JpgDecodeBlock(br, dcHuff[comps[i].dcTable],
                                            acHuff[comps[i].acTable], prevDC[i],
                                            quantNat[comps[i].tq], blk, err)) return false;
                                        JpgIdct8x8(blk, blk);
                                        const int row = my * comps[i].v + by;
                                        const int col = mx * comps[i].h + bx;
                                        for (int yy = 0; yy < 8; ++yy)
                                            for (int xx = 0; xx < 8; ++xx)
                                                plane[i][((size_t)(row * 8 + yy) * (size_t)planeW[i]) + (col * 8 + xx)]
                                                = blk[yy * 8 + xx];
                                    }
                                }
                            }
                        }
                    }
                    // Output: full-resolution luma with nearest-neighbour chroma upsampling; grayscale uses luma directly
                    for (int py = 0; py < height; ++py) {
                        for (int px = 0; px < width; ++px) {
                            const size_t o = ((size_t)py * (size_t)width + (size_t)px) * 4;
                            int r, g, b;
                            if (ncomp == 1) {
                                const int yy = JpgClamp255(plane[0][(size_t)py * (size_t)planeW[0] + px] + 128.0);
                                r = g = b = yy;
                            }
                            else {
                                const int iY = compIndex[1], iCb = compIndex[2], iCr = compIndex[3];
                                const int yc = (int)((size_t)px * comps[iY].h / (size_t)maxH);
                                const int yv = (int)((size_t)py * comps[iY].v / (size_t)maxV);
                                const int cc = (int)((size_t)px * comps[iCb].h / (size_t)maxH);
                                const int cv = (int)((size_t)py * comps[iCb].v / (size_t)maxV);
                                const double Y = plane[iY][(size_t)yv * (size_t)planeW[iY] + yc] + 128.0;
                                const double Cb = plane[iCb][(size_t)cv * (size_t)planeW[iCb] + cc];
                                const double Cr = plane[iCr][(size_t)cv * (size_t)planeW[iCr] + cc];
                                r = JpgClamp255(Y + 1.402 * Cr);
                                g = JpgClamp255(Y - 0.344136 * Cb - 0.714136 * Cr);
                                b = JpgClamp255(Y + 1.772 * Cb);
                            }
                            img[o] = (uint8_t)r;
                            img[o + 1] = (uint8_t)g;
                            img[o + 2] = (uint8_t)b;
                            img[o + 3] = 255;
                        }
                    }
                    tex.width = width;
                    tex.height = height;
                    tex.channels = 4;
                    tex.data = std::move(img);
                    tex.mips.clear();
                    return true;
                }
                // APPn / COM / DNL and similar segments: skipped
                pos += seglen;
            }
            return JpgFail(err, "SOS not found");
        }
    }
}
#ifndef FILE_BMP_H
#include "BasicHeaders.h"
namespace File_Operator {
    namespace BmpFile {
#define DEFAULT 0x0
#define LEFT_RIGHT 0x1
#define UP_DOWN 0x2

#ifdef min
#define __MIN min
#else
#define __MIN std::min
#endif
#ifdef max
#define __MAX max
#else
#define __MAX std::max
#endif
        struct BMP_Storage {
            std::vector<::BYTE> vec_data{};
            BYTE* ptr_data{}; size_t ptr_size{}, ptr_cap{};
            constexpr BMP_Storage() { vec_data.clear(); ptr_data = NULL; ptr_size = 0, ptr_cap = 0; }
            constexpr BYTE* data() { return ptr_data ? ptr_data : vec_data.data(); }
            constexpr const BYTE* data() const { return ptr_data ? ptr_data : vec_data.data(); }
            constexpr void clear() { if(!ptr_data) vec_data.clear(); }
            constexpr void resize(const size_t nsize) { 
                if (ptr_data) ptr_size = __MIN(ptr_cap, nsize);
                else vec_data.resize(nsize);
            }
            constexpr void resize(const size_t nsize, const ::BYTE& val) { 
                if (ptr_data) ptr_size = __MIN(ptr_cap, nsize);
                else vec_data.resize(nsize, val);
            }
            constexpr size_t size() const { return ptr_data ? ptr_size : vec_data.size(); }
            ::BYTE& operator [] (const size_t& pos) { return ptr_data ? ptr_data[pos] : vec_data[pos]; }
            const ::BYTE& operator [] (const size_t& pos) const { return ptr_data ? ptr_data[pos] : vec_data[pos]; }
        };
        namespace BMP_24 {
            struct Color;
            struct Color_ref;
            struct bmp;

            static bool operator == (const Color&, const Color&);
            static bool operator != (const Color&, const Color&);
            static int to_int(const Color&);
            static float gray(const Color&);
            static void discard(bmp&);
            static bool new_bmp(bmp&, const size_t&, const size_t&);
            static size_t get_linebyte(const size_t&);
            static void get_file_header(BITMAPFILEHEADER&, const size_t&, const size_t&);
            static void get_info_header(BITMAPINFOHEADER&, const size_t&, const size_t&, const size_t&);
            __declspec(noinline) static bool in(bmp&, FILE*);
            __declspec(noinline) static bool inA(bmp&, const char* const);
            __declspec(noinline) static bool inW(bmp&, const wchar_t* const);
            __declspec(noinline) static bool out(bmp&, FILE*);
            __declspec(noinline) static bool outA(bmp&, const char* const);
            __declspec(noinline) static bool outW(bmp&, const wchar_t* const);
            static bool legal(const bmp&);
            static bool legal(const bmp&, const int&, const int&);
            static bool fill(bmp&, const Color&, const int&, const int&, const int&, const int&);
            static bool fill_empty(bmp&);
            static void copy_val(const Color_ref&, const Color&);
            static void copy_val(const Color_ref&, const Color_ref&);
            static void copy_ref(Color_ref&, const Color&);
            static void copy_ref(Color_ref&, const Color_ref&);
            static Color_ref get_color(const bmp&, const unsigned int&, const unsigned int&);

            struct Color {
                ::BYTE r, g, b;
                Color() noexcept : r{ 0 }, g{ 0 }, b{ 0 } {}
                Color(const int& t) :
                    r{ ::BYTE((t & 0xff0000) >> 16) },
                    g{ ::BYTE((t & 0x00ff00) >> 8) },
                    b{ ::BYTE((t & 0x0000ff) >> 0) } {
                }
                Color(const ::BYTE& nr, const ::BYTE& ng, const ::BYTE& nb) :
                    r{ nr }, g{ ng }, b{ nb } {
                }
                Color(const int& nr, const int& ng, const int& nb) :
                    r{ (::BYTE)nr }, g{ (::BYTE)ng }, b{ (::BYTE)nb } {
                }
                Color(const Color_ref&);
            };
            struct Color_ref {
                ::BYTE* r{}, * g{}, * b{};
                Color_ref() noexcept : r{ nullptr }, g{ nullptr }, b{ nullptr } {}
                Color_ref(const ::BYTE* nr, const ::BYTE* ng, const BYTE* nb) : r{ (::BYTE*)nr }, g{ (::BYTE*)ng }, b{ (::BYTE*)nb } {}
                Color_ref(const Color& c) { r = (::BYTE*)&c.r, g = (::BYTE*)&c.g, b = (::BYTE*)&c.b; }
                Color_ref(const Color* const c) { r = (::BYTE*)&(c->r), g = (::BYTE*)&(c->g), b = (::BYTE*)&(c->b); }
            };
            Color::Color(const Color_ref& c) : r{ *c.r }, g{ *c.g }, b{ *c.b } {}

            static bool operator == (const Color& a, const Color& b) {
                return a.r == b.r && a.g == b.g && a.b == b.b;
            }
            static bool operator != (const Color& a, const Color& b) {
                return a.r != b.r || a.g != b.g || a.b != b.b;
            }
            static int to_int(const Color& c) {
                return int(c.r) * 65536 + int(c.g) * 256 + int(c.b);
            }
            static float gray(const Color& c) {
                return 0.299f * (float)(int)(c.r) + 0.587f * (float)(int)(c.g) + 0.114f * (float)(int)(c.b);
            }
            struct bmp {
                BMP_Storage data{};
                size_t width{}, height{};
                constexpr bmp() noexcept { data.clear(); width = height = 0; }
            };

            static void copy_val(const Color_ref& ref, const Color& col) { *ref.r = col.r, * ref.g = col.g, * ref.b = col.b; }
            static void copy_ref(Color_ref& ref, const Color& col) { ref.r = (::BYTE*)&col.r, ref.g = (::BYTE*)&col.g, ref.b = (::BYTE*)&col.b; }
            static void copy_val(const Color_ref& ref, const Color_ref& col) { *ref.r = *col.r, * ref.g = *col.g, * ref.b = *col.b; }
            static void copy_ref(Color_ref& ref, const Color_ref& col) { ref.r = col.r, ref.g = col.g, ref.b = col.b; }
            static size_t get_linebyte(const size_t& width) {
                return (width * 3 + 3) / 4 * 4;
            }
            static void discard(bmp& t) {
                t.data.clear();
                t.height = t.width = 0;
            }
            static bool new_bmp(bmp& t, const size_t& width, const size_t& height) {
                if (width <= 0 || height <= 0) return false;
                discard(t);
                t.width = width, t.height = height;
                t.data.resize(get_linebyte(width) * height);
                return true;
            }
            static void get_file_header(BITMAPFILEHEADER& bmpfh, const size_t& linebyte, const size_t& height) {
                ZeroMemory(&bmpfh, sizeof bmpfh);
                bmpfh.bfType = 0x4d42;
                bmpfh.bfSize = DWORD(54 + linebyte * height);
                bmpfh.bfReserved1 = bmpfh.bfReserved2 = 0;
                bmpfh.bfOffBits = 54;
                return;
            }
            static void get_info_header(BITMAPINFOHEADER& bmpih, const size_t& linebyte, const size_t& width, const size_t& height) {
                ZeroMemory(&bmpih, sizeof bmpih);
                bmpih.biBitCount = 24;
                bmpih.biClrImportant = 0;
                bmpih.biClrUsed = 0;
                bmpih.biCompression = 0;
                bmpih.biHeight = (LONG)height;
                bmpih.biWidth = (LONG)width;
                bmpih.biPlanes = 1;
                bmpih.biSize = 40;
                bmpih.biSizeImage = (DWORD)(linebyte * height);
                bmpih.biXPelsPerMeter = 0;
                bmpih.biYPelsPerMeter = 0;
                return;
            }
            __declspec(noinline) static bool out(bmp& t, FILE* pf) {
                if (pf == nullptr) return false;
                if (!legal(t)) { fclose(pf); return false; }
                size_t linebyte = get_linebyte(t.width);
                BITMAPINFOHEADER bmpinfo{}; BITMAPFILEHEADER bmpfile{};
                get_info_header(bmpinfo, linebyte, t.width, t.height);
                get_file_header(bmpfile, linebyte, t.height);
                bool res = true;
                res &= (fwrite(&bmpfile, sizeof(BITMAPFILEHEADER), 1, pf) == 1);
                res &= (fwrite(&bmpinfo, sizeof(BITMAPINFOHEADER), 1, pf) == 1);
                res &= (fwrite(t.data.data(), sizeof(::BYTE), t.height * linebyte, pf) == t.height * linebyte);
                fclose(pf);
                return res;
            }
            __declspec(noinline) static bool outA(bmp& t, const char* const name) { return out(t, _fsopen(name, "wb", _SH_DENYNO)); }
            __declspec(noinline) static bool outW(bmp& t, const wchar_t* const name) { return out(t, _wfsopen(name, L"wb", _SH_DENYNO)); }
            __declspec(noinline) static bool in(bmp& t, FILE* pf) {
                if (pf == nullptr) return false;
                BITMAPFILEHEADER bmpfile{}; BITMAPINFOHEADER bmpinfo{};
                if (fread(&bmpfile, sizeof(BITMAPFILEHEADER), 1, pf) != 1) { fclose(pf); return false; }
                if (bmpfile.bfType != 0x4D42) { fclose(pf); return false; }
                if (fread(&bmpinfo, sizeof(BITMAPINFOHEADER), 1, pf) != 1) { fclose(pf); return false; }
                if (bmpinfo.biBitCount != 24 || bmpinfo.biWidth <= 0 || bmpinfo.biHeight <= 0) { fclose(pf); return false; }
                if (!new_bmp(t, (size_t)bmpinfo.biWidth, (size_t)bmpinfo.biHeight)) { fclose(pf); return false; }
                size_t linebyte = get_linebyte(t.width);
                if (fread(t.data.data(), sizeof(::BYTE), t.height * linebyte, pf) != t.height * linebyte) { fclose(pf); return false; }
                fclose(pf);
                return true;
            }
            __declspec(noinline) static bool inA(bmp& t, const char* const name) { return in(t, _fsopen(name, "rb", _SH_DENYNO)); }
            __declspec(noinline) static bool inW(bmp& t, const wchar_t* const name) { return in(t, _wfsopen(name, L"rb", _SH_DENYNO)); }
            static bool legal(const bmp& t) {
                return t.height > 0 && t.width > 0 && t.data.size() == get_linebyte(t.width) * t.height;
            }
            static bool legal(const bmp& t, const int& x, const int& y) {
                return x >= 0 && y >= 0 && x < (int)t.width && y < (int)t.height;
            }
            static bool fill(bmp& t, const Color& bkgnd, const int& x1, const int& y1, const int& x2, const int& y2) {
                if (!legal(t)) return false;
                int Xmn = __MAX(0, __MIN(x1, x2)), Xmx = __MIN((int)t.width, __MAX(x1, x2));
                int Ymn = __MAX(0, __MIN(y1, y2)), Ymx = __MIN((int)t.height, __MAX(y1, y2));
                unsigned int linebyte = (unsigned int)get_linebyte(t.width);
                std::vector<::BYTE> tmp((unsigned int)(Xmx - Xmn) * 3);
                ::BYTE* base = tmp.data();
                for (int x = 0; x < Xmx - Xmn; ++x) {
                    *base++ = bkgnd.b;
                    *base++ = bkgnd.g;
                    *base++ = bkgnd.r;
                }
                ::BYTE* dst = t.data.data() + Ymn * linebyte + Xmn * 3, * scr = tmp.data();
                for (int y = Ymn; y < Ymx; ++y) {
                    memcpy(dst, scr, 3 * (size_t)(Xmx - Xmn));
                    dst += linebyte;
                }
                return true;
            }
            static Color_ref get_color(const bmp& t, const unsigned int& x, const unsigned int& y) {
                const ::BYTE* pos = t.data.data() + get_linebyte(t.width) * y + x * 3;
                return Color_ref(pos + 2, pos + 1, pos);
            }
        }
        namespace BMP_32 {
            struct Color;
            struct Color_ref;
            struct bmp;

            static bool operator == (const Color&, const Color&);
            static bool operator != (const Color&, const Color&);
            static int to_int(const Color&);
            static float gray(const Color&);
            static void discard(bmp&);
            static bool new_bmp(bmp&, const size_t&, const size_t&);
            static size_t get_linebyte(const size_t&);
            static void get_file_header(BITMAPFILEHEADER&, const size_t&, const size_t&);
            static void get_info_header(BITMAPINFOHEADER&, const size_t&, const size_t&, const size_t&);
            __declspec(noinline) static bool in(bmp&, FILE*);
            __declspec(noinline) static bool inA(bmp&, const char* const);
            __declspec(noinline) static bool inW(bmp&, const wchar_t* const);
            __declspec(noinline) static bool out(bmp&, FILE*);
            __declspec(noinline) static bool outA(bmp&, const char* const);
            __declspec(noinline) static bool outW(bmp&, const wchar_t* const);
            static bool legal(const bmp&);
            static bool legal(const bmp&, const int&, const int&);
            static bool fill(bmp&, const Color&, const int&, const int&, const int&, const int&);
            static bool fill_empty(bmp&);
            static void copy_val(const Color_ref&, const Color&);
            static void copy_val(const Color_ref&, const Color_ref&);
            static void copy_ref(Color_ref&, const Color&);
            static void copy_ref(Color_ref&, const Color_ref&);
            static Color_ref get_color(const bmp&, const unsigned int&, const unsigned int&);

            struct Color {
                ::BYTE r, g, b, a{};
                Color() noexcept : r{ 0 }, g{ 0 }, b{ 0 }, a{ 255 } {}
                Color(const int& t) :
                    a{ ::BYTE((t & 0xff000000) >> 24) },
                    r{ ::BYTE((t & 0x00ff0000) >> 16) },
                    g{ ::BYTE((t & 0x0000ff00) >> 8) },
                    b{ ::BYTE((t & 0x000000ff) >> 0) } {
                }
                Color(const ::BYTE& nr, const ::BYTE& ng,
                    const ::BYTE& nb, const ::BYTE& na = 255) :
                    r{ nr }, g{ ng }, b{ nb }, a{ na } {
                }
                Color(const int& nr, const int& ng,
                    const int& nb, const int& na = 255) :
                    r{ (::BYTE)nr }, g{ (::BYTE)ng },
                    b{ (::BYTE)nb }, a{ (::BYTE)na } {
                }
                Color(const Color_ref&);
            };
            struct Color_ref {
                ::BYTE* r{}, * g{}, * b{}, * a{};
                Color_ref() noexcept : r{ NULL }, g{ NULL }, b{ NULL }, a{ NULL } {}
                Color_ref(const ::BYTE* nr, const ::BYTE* ng,
                    const BYTE* nb, const BYTE* na) :
                    r{ (::BYTE*)nr }, g{ (::BYTE*)ng },
                    b{ (::BYTE*)nb }, a{ (::BYTE*)na } {
                }
                Color_ref(const Color& c) :
                    r{ (::BYTE*)&c.r }, g{ (::BYTE*)&c.g },
                    b{ (::BYTE*)&c.b }, a{ (::BYTE*)&c.a } {
                }
                Color_ref(const Color* const c) :
                    r{ (::BYTE*)&(c->r) }, g{ (::BYTE*)&(c->g) },
                    b{ (::BYTE*)&(c->b) }, a{ (::BYTE*)&(c->a) } {
                }
            };
            Color::Color(const Color_ref& c) :
                r{ *c.r }, g{ *c.g }, b{ *c.b }, a{ *c.a } {
            }

            static bool operator == (const Color& a, const Color& b) {
                return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a;
            }
            static bool operator != (const Color& a, const Color& b) {
                return a.r != b.r || a.g != b.g || a.b != b.b || a.a != b.a;
            }
            static int to_int(const Color& c) {
                return (int(c.a) << 24) | (int(c.r) << 16) | (int(c.g) << 8) | int(c.b);
            }
            static float gray(const Color& c) {
                return 0.299f * (float)(int)(c.r) + 0.587f * (float)(int)(c.g) + 0.114f * (float)(int)(c.b);
            }
            struct bmp {
                BMP_Storage data{};
                size_t width{}, height{};
                constexpr bmp() noexcept { data.clear(); width = height = 0; }
            };

            static void copy_val(const Color_ref& ref, const Color& col) {
                *ref.r = col.r, * ref.g = col.g;
                *ref.b = col.b, * ref.a = col.a;
            }
            static void copy_ref(Color_ref& ref, const Color& col) {
                ref.r = (::BYTE*)&col.r, ref.g = (::BYTE*)&col.g;
                ref.b = (::BYTE*)&col.b, ref.a = (::BYTE*)&col.a;
            }
            static void copy_val(const Color_ref& ref, const Color_ref& col) {
                *ref.r = *col.r, * ref.g = *col.g;
                *ref.b = *col.b, * ref.a = *col.a;
            }
            static void copy_ref(Color_ref& ref, const Color_ref& col) {
                ref.r = col.r, ref.g = col.g;
                ref.b = col.b, ref.a = col.a;
            }
            static size_t get_linebyte(const size_t& width) {
                return width * 4;
            }
            static void discard(bmp& t) {
                t.data.clear();
                t.height = t.width = 0;
            }
            static bool new_bmp(bmp& t, const size_t& width, const size_t& height) {
                if (width <= 0 || height <= 0) return false;
                discard(t);
                t.width = width, t.height = height;
                t.data.resize(get_linebyte(width) * height);
                return true;
            }
            static void get_file_header(BITMAPFILEHEADER& bmpfh, const size_t& linebyte, const size_t& height) {
                ZeroMemory(&bmpfh, sizeof bmpfh);
                bmpfh.bfType = 0x4d42;
                bmpfh.bfSize = DWORD(54 + linebyte * height);
                bmpfh.bfReserved1 = bmpfh.bfReserved2 = 0;
                bmpfh.bfOffBits = 54;
                return;
            }
            static void get_info_header(BITMAPINFOHEADER& bmpih, const size_t& linebyte, const size_t& width, const size_t& height) {
                ZeroMemory(&bmpih, sizeof bmpih);
                bmpih.biBitCount = 32;
                bmpih.biClrImportant = 0;
                bmpih.biClrUsed = 0;
                bmpih.biCompression = 0;
                bmpih.biHeight = (LONG)height;
                bmpih.biWidth = (LONG)width;
                bmpih.biPlanes = 1;
                bmpih.biSize = 40;
                bmpih.biSizeImage = (DWORD)(linebyte * height);
                bmpih.biXPelsPerMeter = 0;
                bmpih.biYPelsPerMeter = 0;
                return;
            }
            __declspec(noinline) static bool out(bmp& t, FILE* pf) {
                if (pf == nullptr) return false;
                if (!legal(t)) { fclose(pf); return false; }
                size_t linebyte = get_linebyte(t.width);
                BITMAPINFOHEADER bmpinfo{}; BITMAPFILEHEADER bmpfile{};
                get_info_header(bmpinfo, linebyte, t.width, t.height);
                get_file_header(bmpfile, linebyte, t.height);
                bool res = true;
                res &= (fwrite(&bmpfile, sizeof(BITMAPFILEHEADER), 1, pf) == 1);
                res &= (fwrite(&bmpinfo, sizeof(BITMAPINFOHEADER), 1, pf) == 1);
                res &= (fwrite(t.data.data(), sizeof(::BYTE), t.height * linebyte, pf) == t.height * linebyte);
                fclose(pf);
                return res;
            }
            __declspec(noinline) static bool outA(bmp& t, const char* const name) { return out(t, _fsopen(name, "wb", _SH_DENYNO)); }
            __declspec(noinline) static bool outW(bmp& t, const wchar_t* const name) { return out(t, _wfsopen(name, L"wb", _SH_DENYNO)); }
            __declspec(noinline) static bool in(bmp& t, FILE* pf) {
                if (pf == nullptr) return false;
                BITMAPFILEHEADER bmpfile{}; BITMAPINFOHEADER bmpinfo{};
                if (fread(&bmpfile, sizeof(BITMAPFILEHEADER), 1, pf) != 1) { fclose(pf); return false; }
                if (bmpfile.bfType != 0x4D42) { fclose(pf); return false; }
                if (fread(&bmpinfo, sizeof(BITMAPINFOHEADER), 1, pf) != 1) { fclose(pf); return false; }
                if (bmpinfo.biBitCount != 32 || bmpinfo.biWidth <= 0 || bmpinfo.biHeight <= 0) { fclose(pf); return false; }
                if (!new_bmp(t, (size_t)bmpinfo.biWidth, (size_t)bmpinfo.biHeight)) { fclose(pf); return false; }
                size_t linebyte = get_linebyte(t.width);
                if (fread(t.data.data(), sizeof(::BYTE), t.height * linebyte, pf) != t.height * linebyte) { fclose(pf); return false; }
                fclose(pf);
                return true;
            }
            __declspec(noinline) static bool inA(bmp& t, const char* const name) { return in(t, _fsopen(name, "rb", _SH_DENYNO)); }
            __declspec(noinline) static bool inW(bmp& t, const wchar_t* const name) { return in(t, _wfsopen(name, L"rb", _SH_DENYNO)); }
            static bool legal(const bmp& t) {
                return t.height > 0 && t.width > 0 && t.data.size() == get_linebyte(t.width) * t.height;
            }
            static bool legal(const bmp& t, const int& x, const int& y) {
                return x >= 0 && y >= 0 && x < (int)t.width && y < (int)t.height;
            }
            static bool fill(bmp& t, const Color& bkgnd, const int& x1, const int& y1, const int& x2, const int& y2) {
                if (!legal(t)) return false;
                int Xmn = __MAX(0, __MIN(x1, x2)), Xmx = __MIN((int)t.width, __MAX(x1, x2));
                int Ymn = __MAX(0, __MIN(y1, y2)), Ymx = __MIN((int)t.height, __MAX(y1, y2));
                unsigned int linebyte = (unsigned int)get_linebyte(t.width);
                std::vector<::BYTE> tmp((unsigned int)(Xmx - Xmn) * 4);
                ::BYTE* base = tmp.data();
                for (int x = 0; x < Xmx - Xmn; ++x) {
                    *base++ = bkgnd.b;
                    *base++ = bkgnd.g;
                    *base++ = bkgnd.r;
                    *base++ = bkgnd.a;
                }
                ::BYTE* dst = t.data.data() + Ymn * linebyte + Xmn * 4, * scr = tmp.data();
                for (int y = Ymn; y < Ymx; ++y) {
                    memcpy(dst, scr, 4 * (size_t)(Xmx - Xmn));
                    dst += linebyte;
                }
                return true;
            }
            static Color_ref get_color(const bmp& t, const unsigned int& x, const unsigned int& y) {
                const ::BYTE* pos = t.data.data() + get_linebyte(t.width) * y + x * 4;
                return Color_ref(pos + 2, pos + 1, pos, pos + 3);
            }
        }
        using bmp_24 = BMP_24::bmp;
        using bmp_32 = BMP_32::bmp;
        using color_24 = BMP_24::Color;
        using color_32 = BMP_32::Color;
#undef __MIN
#undef __MAX
    }
}
#define FILE_BMP_H
#endif
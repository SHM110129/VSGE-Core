#ifndef WINDOW_H 
#include "BasicHeaders.h"
#include "File.h"

static HINSTANCE MODULE_HANDLE = 
#ifdef GLOBAL_HINSTANCE
GLOBAL_HINSTANCE;
#else
GetModuleHandle(NULL);
#endif

namespace Window {
    namespace Tools {
        static int Global_API_cnt = 1;

        using KeyID = uint8_t;
        using KeyFunc = void(*)(void);
        struct Event {
            KeyFunc keyup{ NULL }, keydown{ NULL };
            std::bitset<256> combo;
            bool active{ false };
        };
        struct KeyManager {
            std::vector<Event> key_events;
            std::vector<Event*> single_event[256];
            std::bitset<256> global_key;
        };
        static void KeyDown(KeyManager& km, const uint8_t key_id) {
            void(km), void(key_id);
            //---------------------------------------------------------------------------------------------------------------------------------------------------------------
        }
        static void KeyUp(KeyManager& km, const uint8_t key_id) {
            void(km), void(key_id);
            //---------------------------------------------------------------------------------------------------------------------------------------------------------------
        }

        struct WndBuffer {
            HWND hwnd{ NULL };
            HDC hdc{ NULL };
            HBITMAP bmp{ NULL }, tmp_bmp{ NULL };
            unsigned width{ 0 }, height{ 0 };
            WndBuffer() = default;
            void Release() {
                if (hdc) {
                    if (bmp) {
                        if (tmp_bmp) SelectObject(hdc, tmp_bmp);
                        DeleteObject(bmp);
                        bmp = NULL;
                    }
                    DeleteDC(hdc);
                    hdc = NULL;
                    tmp_bmp = NULL;
                }
                width = height = 0;
            }
            WndBuffer& operator = (const WndBuffer&) = delete;
            WndBuffer(const WndBuffer&) = delete;
            WndBuffer& operator = (WndBuffer&& buf) = default;
            WndBuffer(WndBuffer&& buf) = default;
            ~WndBuffer() { Release(); hwnd = NULL; }
        };
        static void ResetBuffer(WndBuffer& buf) { buf.Release(); buf.hwnd = NULL; }
        static void ReleaseBufferGDI(WndBuffer& buf) { buf.Release(); }
        static bool Resize(WndBuffer& buf, unsigned width, unsigned height) {
            if (width == 0 || height == 0 || !buf.hwnd) return false;
            HDC wndhdc = GetDC(buf.hwnd);
            HDC memhdc = CreateCompatibleDC(wndhdc);
            HBITMAP newbmp = CreateCompatibleBitmap(wndhdc, width, height);
            ReleaseDC(buf.hwnd, wndhdc);
            if (!memhdc || !newbmp) {
                if (memhdc) DeleteDC(memhdc);
                if (newbmp) DeleteObject(newbmp);
                return false;
            }
            ReleaseBufferGDI(buf);
            buf.tmp_bmp = (HBITMAP)SelectObject(memhdc, newbmp);
            buf.hdc = memhdc;
            buf.bmp = newbmp;
            buf.width = width;
            buf.height = height;
            return true;
        }
        static bool Create(WndBuffer& buf, HWND hwnd) {
            ResetBuffer(buf);
            buf.hwnd = hwnd;
            RECT rc{};
            if (!GetClientRect(hwnd, &rc)) return false;
            return Resize(buf, rc.right - rc.left, rc.bottom - rc.top);
        }
        static void BeginPaintToBuffer(WndBuffer& buf, COLORREF col = RGB(0xff, 0xff, 0xff)) {
            RECT rc;
            GetClientRect(buf.hwnd, &rc);
            HBRUSH brush = CreateSolidBrush(col);
            FillRect(buf.hdc, &rc, brush);
            DeleteObject(brush);
        }
        static void CopyToHDC(WndBuffer& buf, HDC dst, int dx = 0, int dy = 0) {
            BitBlt(dst, dx, dy, buf.width, buf.height, buf.hdc, 0, 0, SRCCOPY);
        }
        static void EndPaintToBuffer(WndBuffer& buf) {
            PAINTSTRUCT ps{};
            HDC wndbuf = BeginPaint(buf.hwnd, &ps);
            CopyToHDC(buf, wndbuf, 0, 0);
            EndPaint(buf.hwnd, &ps);
        }
        static bool Paste(WndBuffer& buf, File_Operator::BmpFile::bmp_24& bmp, int scrx, int scry, int scr_width, int scr_height) {
            BITMAPINFO bi{};
            if (!File_Operator::BmpFile::BMP_24::legal(bmp)) return false;
            File_Operator::BmpFile::BMP_24::get_info_header(bi.bmiHeader, File_Operator::BmpFile::BMP_24::get_linebyte(bmp.width), bmp.width, bmp.height);
            return SetDIBitsToDevice(buf.hdc, scrx, scry, (UINT)scr_width, (UINT)scr_height, 0, 0, 0, (UINT)bmp.height, bmp.data.data(), &bi, DIB_RGB_COLORS) != 0;
        }
        static bool Paste(WndBuffer& buf, File_Operator::BmpFile::bmp_32& bmp, int scrx, int scry, int scr_width, int scr_height) {
            BITMAPINFO bi{};
            if (!File_Operator::BmpFile::BMP_32::legal(bmp)) return false;
            File_Operator::BmpFile::BMP_32::get_info_header(bi.bmiHeader, File_Operator::BmpFile::BMP_32::get_linebyte(bmp.width), bmp.width, bmp.height);
            return SetDIBitsToDevice(buf.hdc, scrx, scry, (UINT)scr_width, (UINT)scr_height, 0, 0, 0, (UINT)bmp.height, bmp.data.data(), &bi, DIB_RGB_COLORS) != 0;
        }
        static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam);
        struct BtnDispatch {
            std::optional<LRESULT>(*CLICKED)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*DBCLK)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*PUSHED)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*UNPUSHED)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*SETFOCUS)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*KILLFOCUS)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*PAINT)(HWND, HWND, HDC, PAINTSTRUCT&) { nullptr };
        };
        struct Button {
            HWND hwnd{ NULL };
            int id{ 0 };
            BtnDispatch dis;
        };
        struct EdtDispatch {
            std::optional<LRESULT>(*CHANGE)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*UPDATE)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*SETFOCUS)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*KILLFOCUS)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*MAXTEXT)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*ERRSPACE)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*HSCROLL)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*VSCROLL)(HWND, HWND) { nullptr };
            std::optional<LRESULT>(*PAINT)(HWND, HWND, HDC, PAINTSTRUCT&) { nullptr };
        };
        struct EditControl {
            HWND hwnd{ NULL };
            int id{ 0 };
            EdtDispatch dis;
        };
        struct WndDispatch {
            std::optional<LRESULT>(*CREATE)(HWND, LPCREATESTRUCTW/*Creation parameters*/) { nullptr };
            std::optional<LRESULT>(*DESTROY)(HWND) { nullptr };
            std::optional<LRESULT>(*CLOSE)(HWND) { nullptr };
            std::optional<LRESULT>(*COPY)(HWND) { nullptr };
            std::optional<LRESULT>(*PASTE)(HWND) { nullptr };
            std::optional<LRESULT>(*CUT)(HWND) { nullptr };
            std::optional<LRESULT>(*LBUTTONDOWN)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*LBUTTONUP)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*LBUTTONDBCLK)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*RBUTTONDOWN)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*RBUTTONUP)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*RBUTTONDBCLK)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*MBUTTONDOWN)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*MBUTTONUP)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*MBUTTONDBCLK)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*MOUSEMOVE)(HWND, int/*X coordinate*/, int/*Y coordinate*/, UINT/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*MOUSEWHEEL)(HWND, short/*Wheel delta*/, int/*X coordinate*/, int/*Y coordinate*/, WORD/*Key flags*/) { nullptr };
            std::optional<LRESULT>(*KEYDOWN)(HWND, UINT/*Virtual key code*/, WORD/*Repeat count*/, WORD/*Flags*/) { nullptr };
            std::optional<LRESULT>(*KEYUP)(HWND, UINT/*Virtual key code*/, WORD/*Repeat count*/, WORD/*Flags*/) { nullptr };
            std::optional<LRESULT>(*KEYCHAR)(HWND, wchar_t/*Character code*/, WORD/*Repeat count*/) { nullptr };
            std::optional<LRESULT>(*PAINT)(HWND, HDC/*Device context*/, PAINTSTRUCT&/*Paint structure*/) { nullptr };
            std::optional<LRESULT>(*SIZE)(HWND, WORD/*New width*/, WORD/*New height*/, UINT/*Sizing type*/) { nullptr };
            std::optional<LRESULT>(*MOVE)(HWND, int/*New X position*/, int/*New Y position*/) { nullptr };
            std::optional<LRESULT>(*SIZING)(HWND, RECT&/*Window rectangle*/, UINT/*Sizing edge*/) { nullptr };
            std::optional<LRESULT>(*GETMINMAXINFO)(HWND, MINMAXINFO*/*Min/max info*/) { nullptr };
            std::optional<LRESULT>(*SETFOCUS)(HWND, HWND/*Window losing focus*/) { nullptr };
            std::optional<LRESULT>(*KILLFOCUS)(HWND, HWND/*Window receiving focus*/) { nullptr };
            std::optional<LRESULT>(*ACTIVATE)(HWND, WORD/*Activation state*/, HWND/*Other window*/, WORD/*Minimized flag*/) { nullptr };
            std::optional<LRESULT>(*TIMER)(HWND, UINT_PTR/*Timer ID*/) { nullptr };
            std::optional<LRESULT>(*COMMAND)(HWND, WORD/*Control ID*/, WORD/*Notification code*/, HWND/*Control handle*/) { nullptr };
            std::optional<LRESULT>(*SYSCOMMAND)(HWND, UINT/*Command*/, int/*X cursor position*/, int/*Y cursor position*/) { nullptr };
            std::optional<LRESULT>(*OTHER)(HWND, UINT/*Message*/, WPARAM/*WPARAM*/, LPARAM/*LPARAM*/) { nullptr };
        };
        struct SingleWindow {
            HWND hwnd{ NULL };
            LPCWSTR class_name{ L"NEW_WND" };
            WNDPROC proc{ &WndProc };
            WndDispatch dis{};
            WndBuffer buf{};
            KeyManager key{};
            COLORREF bkgnd{ RGB(0xff, 0xff, 0xff) };
            std::vector<Button> buttons;
            std::unordered_map<HWND, Button*> btn;
            std::vector<EditControl> edits;
            std::unordered_map<HWND, EditControl*> edt;
        };

        template<typename... Args> static std::optional<LRESULT> GetValue(std::optional<LRESULT>(*func)(Args...), Args... args) {
            if (func) return func(args...);
            else return std::nullopt;
        }
#pragma warning(push)
#pragma warning(disable: 4100)
        static LRESULT CALLBACK BTN_NO_REDRAW(HWND hWnd, UINT msg, WPARAM wParam, LPARAM lParam, UINT_PTR uIdSubclass, DWORD_PTR dwRefData) {
            switch (msg) {
            case WM_PAINT: return 0;
            case WM_ERASEBKGND: return 1;
            case WM_NCPAINT: return 0;
            default: return DefSubclassProc(hWnd, msg, wParam, lParam);
            }
        }
        static std::optional<LRESULT> DispatchEditCommand(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            HWND hedt = reinterpret_cast<HWND>(lParam);
            auto it = wnd.edt.find(hedt);
            if (it == wnd.edt.end()) return std::nullopt;
            const EditControl& edt = *it->second;
            switch (HIWORD(wParam)) {
            case EN_CHANGE:    return GetValue(edt.dis.CHANGE, hwnd, hedt);
            case EN_UPDATE:    return GetValue(edt.dis.UPDATE, hwnd, hedt);
            case EN_SETFOCUS:  return GetValue(edt.dis.SETFOCUS, hwnd, hedt);
            case EN_KILLFOCUS: return GetValue(edt.dis.KILLFOCUS, hwnd, hedt);
            case EN_MAXTEXT:   return GetValue(edt.dis.MAXTEXT, hwnd, hedt);
            case EN_ERRSPACE:  return GetValue(edt.dis.ERRSPACE, hwnd, hedt);
            case EN_HSCROLL:   return GetValue(edt.dis.HSCROLL, hwnd, hedt);
            case EN_VSCROLL:   return GetValue(edt.dis.VSCROLL, hwnd, hedt);
            default:           return std::nullopt;
            }
        }
        static std::optional<LRESULT> DispatchButtonCommand(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            HWND hbtn = reinterpret_cast<HWND>(lParam);
            auto it = wnd.btn.find(hbtn);
            if (it == wnd.btn.end()) return std::nullopt;
            const Button& btn = *it->second;
            switch (HIWORD(wParam)) {
            case BN_CLICKED:       return GetValue(btn.dis.CLICKED, hwnd, hbtn);
            case BN_DOUBLECLICKED: return GetValue(btn.dis.DBCLK, hwnd, hbtn);
            case BN_SETFOCUS:      return GetValue(btn.dis.SETFOCUS, hwnd, hbtn);
            case BN_KILLFOCUS:     return GetValue(btn.dis.KILLFOCUS, hwnd, hbtn);
            case BN_PUSHED:        return GetValue(btn.dis.PUSHED, hwnd, hbtn);
            case BN_UNPUSHED:      return GetValue(btn.dis.UNPUSHED, hwnd, hbtn);
            default:               return std::nullopt;
            }
        }
        static std::optional<LRESULT> DispatchCREATE(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.CREATE, hwnd, reinterpret_cast<LPCREATESTRUCTW>(lParam));
        }
        static std::optional<LRESULT> DispatchDESTROY(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.DESTROY, hwnd);
        }
        static std::optional<LRESULT> DispatchCLOSE(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.CLOSE, hwnd);
        }
        static std::optional<LRESULT> DispatchCOPY(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.COPY, hwnd);
        }
        static std::optional<LRESULT> DispatchPASTE(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.PASTE, hwnd);
        }
        static std::optional<LRESULT> DispatchCUT(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.CUT, hwnd);
        }
        static std::optional<LRESULT> DispatchLBUTTONDOWN(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.LBUTTONDOWN, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchLBUTTONUP(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.LBUTTONUP, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchLBUTTONDBCLK(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.LBUTTONDBCLK, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchRBUTTONDOWN(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.RBUTTONDOWN, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchRBUTTONUP(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.RBUTTONUP, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchRBUTTONDBCLK(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.RBUTTONDBCLK, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchMBUTTONDOWN(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.MBUTTONDOWN, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchMBUTTONUP(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.MBUTTONUP, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchMBUTTONDBCLK(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.MBUTTONDBCLK, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchMOUSEMOVE(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.MOUSEMOVE, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchMOUSEWHEEL(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.MOUSEWHEEL, hwnd, GET_WHEEL_DELTA_WPARAM(wParam), GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam), GET_KEYSTATE_WPARAM(wParam));
        }
        static std::optional<LRESULT> DispatchKEYDOWN(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            KeyDown(wnd.key, (uint8_t)wParam);
            return GetValue(wnd.dis.KEYDOWN, hwnd, static_cast<UINT>(wParam), LOWORD(lParam), HIWORD(lParam));
        }
        static std::optional<LRESULT> DispatchKEYUP(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            KeyUp(wnd.key, (uint8_t)wParam);
            return GetValue(wnd.dis.KEYUP, hwnd, static_cast<UINT>(wParam), LOWORD(lParam), HIWORD(lParam));
        }
        static std::optional<LRESULT> DispatchKEYCHAR(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.KEYCHAR, hwnd, static_cast<wchar_t>(wParam), LOWORD(lParam));
        }
        static std::optional<LRESULT> DispatchPAINT(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            MessageBoxA(NULL, (std::to_string(wnd.buf.height) + "~" + std::to_string(wnd.buf.width)).c_str(), NULL, NULL);

            PAINTSTRUCT ps{};
            HDC wndhdc = BeginPaint(hwnd, &ps);
            BeginPaintToBuffer(wnd.buf, wnd.bkgnd);
            std::optional<LRESULT> ret = GetValue<HWND, HDC, PAINTSTRUCT&>(wnd.dis.PAINT, hwnd, wndhdc, ps);
            for (const auto& btn : wnd.buttons)
                if (!GetValue<HWND, HWND, HDC, PAINTSTRUCT&>(btn.dis.PAINT, hwnd, btn.hwnd, wndhdc, ps).has_value())
                    SendMessage(btn.hwnd, WM_PRINT, (WPARAM)wndhdc, PRF_CLIENT | PRF_ERASEBKGND);
            EndPaintToBuffer(wnd.buf);
            EndPaint(hwnd, &ps);
            return ret.value_or(0);
        }
        static std::optional<LRESULT> DispatchSIZE(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.SIZE, hwnd, LOWORD(lParam), HIWORD(lParam), static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchMOVE(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.MOVE, hwnd, GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam));
        }
        static std::optional<LRESULT> DispatchSIZING(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            RECT* rect = reinterpret_cast<RECT*>(lParam);
            return GetValue<HWND, RECT&, UINT>(wnd.dis.SIZING, hwnd, *rect, static_cast<UINT>(wParam));
        }
        static std::optional<LRESULT> DispatchGETMINMAXINFO(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.GETMINMAXINFO, hwnd, reinterpret_cast<MINMAXINFO*>(lParam));
        }
        static std::optional<LRESULT> DispatchSETFOCUS(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.SETFOCUS, hwnd, reinterpret_cast<HWND>(wParam));
        }
        static std::optional<LRESULT> DispatchKILLFOCUS(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.KILLFOCUS, hwnd, reinterpret_cast<HWND>(wParam));
        }
        static std::optional<LRESULT> DispatchACTIVATE(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.ACTIVATE, hwnd,
                LOWORD(wParam), reinterpret_cast<HWND>(lParam), HIWORD(wParam));
        }
        static std::optional<LRESULT> DispatchTIMER(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.TIMER, hwnd, static_cast<UINT_PTR>(wParam));
        }
        static std::optional<LRESULT> DispatchCOMMAND(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            std::optional<LRESULT> res = std::nullopt;
            if (!res.has_value()) res = DispatchButtonCommand(hwnd, msg, wParam, lParam, wnd);
            if (!res.has_value()) res = DispatchEditCommand(hwnd, msg, wParam, lParam, wnd);
            if (!res.has_value()) res = GetValue(wnd.dis.COMMAND, hwnd, LOWORD(wParam), HIWORD(wParam), reinterpret_cast<HWND>(lParam));
            return res;
        }
        static std::optional<LRESULT> DispatchSYSCOMMAND(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.SYSCOMMAND, hwnd, static_cast<UINT>(wParam & 0xFFF0), GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam));
        }
        static std::optional<LRESULT> DispatchOTHER(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            return GetValue(wnd.dis.OTHER, hwnd, msg, wParam, lParam);
        }
        static std::optional<LRESULT> CALLBACK DispatchProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            switch (msg) {
            case WM_CREATE:         return DispatchCREATE(hwnd, msg, wParam, lParam, wnd);
            case WM_DESTROY:        return DispatchDESTROY(hwnd, msg, wParam, lParam, wnd);
            case WM_CLOSE:          return DispatchCLOSE(hwnd, msg, wParam, lParam, wnd);
            case WM_COPY:           return DispatchCOPY(hwnd, msg, wParam, lParam, wnd);
            case WM_PASTE:          return DispatchPASTE(hwnd, msg, wParam, lParam, wnd);
            case WM_CUT:            return DispatchCUT(hwnd, msg, wParam, lParam, wnd);
            case WM_LBUTTONDOWN:    return DispatchLBUTTONDOWN(hwnd, msg, wParam, lParam, wnd);
            case WM_LBUTTONUP:      return DispatchLBUTTONUP(hwnd, msg, wParam, lParam, wnd);
            case WM_LBUTTONDBLCLK:  return DispatchLBUTTONDBCLK(hwnd, msg, wParam, lParam, wnd);
            case WM_RBUTTONDOWN:    return DispatchRBUTTONDOWN(hwnd, msg, wParam, lParam, wnd);
            case WM_RBUTTONUP:      return DispatchRBUTTONUP(hwnd, msg, wParam, lParam, wnd);
            case WM_RBUTTONDBLCLK:  return DispatchRBUTTONDBCLK(hwnd, msg, wParam, lParam, wnd);
            case WM_MBUTTONDOWN:    return DispatchMBUTTONDOWN(hwnd, msg, wParam, lParam, wnd);
            case WM_MBUTTONUP:      return DispatchMBUTTONUP(hwnd, msg, wParam, lParam, wnd);
            case WM_MBUTTONDBLCLK:  return DispatchMBUTTONDBCLK(hwnd, msg, wParam, lParam, wnd);
            case WM_MOUSEMOVE:      return DispatchMOUSEMOVE(hwnd, msg, wParam, lParam, wnd);
            case WM_MOUSEWHEEL:     return DispatchMOUSEWHEEL(hwnd, msg, wParam, lParam, wnd);
            case WM_KEYDOWN:        return DispatchKEYDOWN(hwnd, msg, wParam, lParam, wnd);
            case WM_KEYUP:          return DispatchKEYUP(hwnd, msg, wParam, lParam, wnd);
            case WM_CHAR:           return DispatchKEYCHAR(hwnd, msg, wParam, lParam, wnd);
            case WM_PAINT:          return DispatchPAINT(hwnd, msg, wParam, lParam, wnd);
            case WM_SIZE:           return DispatchSIZE(hwnd, msg, wParam, lParam, wnd);
            case WM_MOVE:           return DispatchMOVE(hwnd, msg, wParam, lParam, wnd);
            case WM_SIZING:         return DispatchSIZING(hwnd, msg, wParam, lParam, wnd);
            case WM_GETMINMAXINFO:  return DispatchGETMINMAXINFO(hwnd, msg, wParam, lParam, wnd);
            case WM_SETFOCUS:       return DispatchSETFOCUS(hwnd, msg, wParam, lParam, wnd);
            case WM_KILLFOCUS:      return DispatchKILLFOCUS(hwnd, msg, wParam, lParam, wnd);
            case WM_ACTIVATE:       return DispatchACTIVATE(hwnd, msg, wParam, lParam, wnd);
            case WM_TIMER:          return DispatchTIMER(hwnd, msg, wParam, lParam, wnd);
            case WM_COMMAND:        return DispatchCOMMAND(hwnd, msg, wParam, lParam, wnd);
            case WM_SYSCOMMAND:     return DispatchSYSCOMMAND(hwnd, msg, wParam, lParam, wnd);

            case WM_ERASEBKGND:     return TRUE;

            default:                return DispatchOTHER(hwnd, msg, wParam, lParam, wnd);
            }
        }
        static bool PrepareBuffer(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam, SingleWindow& wnd) {
            switch (msg) {
            case WM_CREATE:
                return Create(wnd.buf, hwnd);
            case WM_SIZE:
                if (LOWORD(lParam) == 0 || HIWORD(lParam) == 0) return true;
                return Resize(wnd.buf, (unsigned)LOWORD(lParam), (unsigned)HIWORD(lParam));
            default:
                return true;
            }
        }
        std::vector<void (*)(const MSG&)> ThreadMsg{};
#pragma warning(pop)
        static LRESULT CALLBACK WndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam) {
            SingleWindow* wndptr = NULL;
            if (msg == WM_CREATE) {
                wndptr = static_cast<SingleWindow*>(reinterpret_cast<LPCREATESTRUCTW>(lParam)->lpCreateParams);
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(wndptr));
                if (!wndptr) return -1;
            }
            else {
                wndptr = reinterpret_cast<SingleWindow*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
                if (!wndptr) return DefWindowProc(hwnd, msg, wParam, lParam);
            }
            if (!PrepareBuffer(hwnd, msg, wParam, lParam, *wndptr)) { DestroyWindow(hwnd); return 0; }
            const std::optional<LRESULT> res = DispatchProc(hwnd, msg, wParam, lParam, *wndptr);
            if (res.has_value()) return res.value();
            else return DefWindowProc(hwnd, msg, wParam, lParam);
        }
        static ATOM Register(SingleWindow& wnd) {
            WNDCLASSW w{};
            w.style = CS_HREDRAW | CS_VREDRAW | CS_DBLCLKS;
            w.lpfnWndProc = wnd.proc;
            w.hInstance = MODULE_HANDLE;
            w.hIcon = LoadIconW(NULL, IDI_APPLICATION);
            w.hCursor = LoadCursorW(NULL, IDC_ARROW);
            w.hbrBackground = (HBRUSH)(COLOR_WINDOW + 1);
            w.lpszClassName = wnd.class_name;
            ATOM a = RegisterClassW(&w);
            return a ? a : (GetLastError() == ERROR_CLASS_ALREADY_EXISTS ? 1 : 0);
        }
        static bool CreateWnd(SingleWindow& wnd) {
            if (wnd.hwnd) return true;
            wnd.hwnd = CreateWindowExW(0, wnd.class_name, L"", WS_OVERLAPPEDWINDOW, 0, 0, 0, 0, NULL, NULL, MODULE_HANDLE, (LPVOID)&wnd);
            if (!wnd.hwnd) return false;
            ShowWindow(wnd.hwnd, SW_SHOWNORMAL);
            UpdateWindow(wnd.hwnd);
            wnd.btn.clear(); wnd.buttons.clear();
            wnd.edt.clear(); wnd.edits.clear();
            return true;
        }
        static void ResetWndTool(SingleWindow& wnd) {
            wnd.buf.Release();
            wnd.edt.clear();
            wnd.edits.clear();
            wnd.btn.clear();
            wnd.buttons.clear();
        }
        static void Run() {
            MSG msg{};
            while (GetMessageW(&msg, nullptr, 0, 0)) {
                if (!msg.hwnd && !ThreadMsg.empty()) {
                    for (void(*thrmsg)(const MSG&) : ThreadMsg)
                        if (thrmsg) thrmsg(msg);
                    continue;
                }
                TranslateMessage(&msg);
                DispatchMessageW(&msg);
            }
        }
        static bool CreateBtn(SingleWindow& wnd) {
            if (!wnd.hwnd) return false;
            Button btn;
            btn.id = Global_API_cnt++;
            DWORD style = WS_CHILD | WS_VISIBLE | BS_PUSHBUTTON | BS_NOTIFY;
            btn.hwnd = CreateWindowEx(0, L"BUTTON", L"", style, 0, 0, 0, 0, wnd.hwnd, reinterpret_cast<HMENU>(static_cast<INT_PTR>(btn.id)), MODULE_HANDLE, NULL);
            if (!btn.hwnd) return false;
            SetWindowSubclass(btn.hwnd, BTN_NO_REDRAW, 1, 0);
            wnd.buttons.push_back(std::move(btn));
            wnd.btn[btn.hwnd] = &wnd.buttons.back();
            return true;
        }
    }
}
namespace Window {
    namespace WindowsHelper {
        namespace WallpaperWnd {
            using PaintFn = std::function<bool(Tools::WndBuffer&, int)>;
            enum class DesktopLayout { unknown, prev24h2, is24h2 };
            struct Wallpaper {
                HWND hwnd{ NULL };
                HWND progman{ NULL };
                HWND workerw{ NULL };
                HWND def_view{ NULL };
                HWND last_send_split{ NULL };
                DesktopLayout layout{ DesktopLayout::unknown };

                Tools::WndBuffer wndbuf;

                PaintFn paint_fn;

                bool need_background{ false };
                bool need_solid_brush{ false };
                bool need_text{ false };

                HBRUSH   brush{ NULL };
                COLORREF brush_color{ RGB(255, 255, 255) };
                COLORREF brush_built{ CLR_INVALID };
                HFONT    font{ NULL };
                int      font_px{ 0 };

                ULONGLONG last_split_ms{ 0 };
                ULONGLONG last_workerw_ms{ 0 };
                ULONGLONG last_zfix_ms{ 0 };
                ULONGLONG last_attach_ms{ 0 };
                ULONGLONG last_show_ms{ 0 };
                bool  zfix_fail{ false };
                bool  attach_fail{ false };
                bool  defview_repaired{ false };
            };
            static constexpr wchar_t CLASS_NAME[] = L"Wallpaper";
            static Wallpaper*& PaintingSlot() { static Wallpaper* s = nullptr; return s; }
            static Wallpaper* Current() { return PaintingSlot(); }
            static HWND GetHost(const Wallpaper& wp) {
                switch (wp.layout) {
                case DesktopLayout::is24h2:   return wp.progman;
                case DesktopLayout::prev24h2: return wp.workerw;
                case DesktopLayout::unknown:  return NULL;
                }
                return NULL;
            }
            static HWND ZAbove(HWND h) { return IsWindow(h) ? GetWindow(h, GW_HWNDPREV) : NULL; }
            static HWND ZBelow(HWND h) { return IsWindow(h) ? GetWindow(h, GW_HWNDNEXT) : NULL; }
            static void GetClassNameSafe(HWND h, wchar_t* buf, int cch) {
                if (!buf || cch <= 0) return;
                buf[0] = L'\0';
                if (IsWindow(h)) GetClassNameW(h, buf, cch);
            }
            static void ApplyZOrder(Wallpaper& wp) {
                const HWND host = GetHost(wp);
                if (!IsWindow(wp.hwnd) || !IsWindow(host) || GetParent(wp.hwnd) != host) return;

                const bool defview_wrong =
                    IsWindow(wp.def_view) && GetParent(wp.def_view) == host &&
                    ZBelow(wp.def_view) != wp.hwnd;
                const bool workerw_wrong =
                    wp.layout == DesktopLayout::is24h2 && IsWindow(wp.workerw) &&
                    GetParent(wp.workerw) == host && ZAbove(wp.workerw) != wp.hwnd;
                if (!defview_wrong && !workerw_wrong) { wp.zfix_fail = false; return; }

                const ULONGLONG now = GetTickCount64();
                const ULONGLONG min_gap = wp.zfix_fail ? 1000 : 100;
                if (now - wp.last_zfix_ms < min_gap) return;
                wp.last_zfix_ms = now;

                if (defview_wrong)
                    SetWindowPos(wp.hwnd, wp.def_view, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE);
                if (workerw_wrong)
                    SetWindowPos(wp.workerw, wp.hwnd, 0, 0, 0, 0, SWP_NOMOVE | SWP_NOSIZE | SWP_NOACTIVATE);

                wp.zfix_fail =
                    (IsWindow(wp.def_view) && GetParent(wp.def_view) == host && ZBelow(wp.def_view) != wp.hwnd) ||
                    (wp.layout == DesktopLayout::is24h2 && IsWindow(wp.workerw) &&
                        GetParent(wp.workerw) == host && ZAbove(wp.workerw) != wp.hwnd);
            }
            static void RepaintDefView(Wallpaper& wp) {
                if (wp.layout != DesktopLayout::is24h2 || !IsWindow(wp.def_view)) return;
                ShowWindow(wp.def_view, SW_HIDE);
                Sleep(0);
                ShowWindow(wp.def_view, SW_SHOWNOACTIVATE);
            }
            static void Attach(Wallpaper& wp) {
                const HWND host = GetHost(wp);
                if (!IsWindow(wp.hwnd) || !IsWindow(host)) return;

                LONG_PTR st = GetWindowLongPtrW(wp.hwnd, GWL_STYLE);
                st &= ~(WS_POPUP | WS_CAPTION | WS_THICKFRAME | WS_SYSMENU | WS_BORDER);
                st |= WS_CHILD;
                SetWindowLongPtrW(wp.hwnd, GWL_STYLE, st);

                LONG_PTR ex = GetWindowLongPtrW(wp.hwnd, GWL_EXSTYLE);
                ex = (ex | WS_EX_LAYERED | WS_EX_NOACTIVATE) & ~WS_EX_TOOLWINDOW;
                SetWindowLongPtrW(wp.hwnd, GWL_EXSTYLE, ex);

                SetParent(wp.hwnd, host);
                SetLayeredWindowAttributes(wp.hwnd, 0, 255, LWA_ALPHA);

                POINT p{ GetSystemMetrics(SM_XVIRTUALSCREEN), GetSystemMetrics(SM_YVIRTUALSCREEN) };
                MapWindowPoints(HWND_DESKTOP, host, &p, 1);
                SetWindowPos(wp.hwnd, NULL, p.x, p.y,
                    GetSystemMetrics(SM_CXVIRTUALSCREEN),
                    GetSystemMetrics(SM_CYVIRTUALSCREEN),
                    SWP_NOACTIVATE | SWP_NOZORDER | SWP_FRAMECHANGED);

                ApplyZOrder(wp);
                ShowWindow(wp.hwnd, SW_SHOWNOACTIVATE);

                if (wp.layout == DesktopLayout::is24h2 && !wp.defview_repaired) {
                    RepaintDefView(wp);
                    wp.defview_repaired = true;
                }
            }
            static void SendSplitMessage(Wallpaper& wp, bool force) {
                if (!IsWindow(wp.progman)) return;
                const ULONGLONG now = GetTickCount64();
                if (!force) {
                    if (wp.last_send_split == wp.progman) return;
                }
                else if (wp.last_send_split == wp.progman && now - wp.last_split_ms < 1000) {
                    return;
                }
                DWORD_PTR unused = 0;
                SendMessageTimeoutW(wp.progman, 0x052C, static_cast<WPARAM>(0xD), static_cast<LPARAM>(0x1),
                    SMTO_NORMAL, 3000, &unused);
                wp.last_send_split = wp.progman;
                wp.last_split_ms = now;
            }
            static bool FindHost(Wallpaper& wp) {
                HWND progman = FindWindowW(L"Progman", L"Program Manager");
                if (!progman) progman = FindWindowW(L"Progman", nullptr);
                if (!progman) {
                    wp.progman = wp.workerw = wp.def_view = NULL;
                    wp.layout = DesktopLayout::unknown;
                    return false;
                }
                if (progman != wp.progman) {
                    wp.progman = progman;
                    wp.workerw = wp.def_view = NULL;
                    wp.last_send_split = NULL;
                    wp.layout = DesktopLayout::unknown;
                    wp.defview_repaired = false;
                }
                else {
                    wp.progman = progman;
                }

                SendSplitMessage(wp, false);

                for (int pass = 0; pass < 2; ++pass) {
                    if (pass == 1) SendSplitMessage(wp, true);
                    HWND defview = FindWindowExW(wp.progman, NULL, L"SHELLDLL_DefView", NULL);
                    if (defview) {
                        if (defview != wp.def_view) wp.defview_repaired = false;
                        wp.def_view = defview;
                        wp.workerw = FindWindowExW(wp.progman, NULL, L"WorkerW", NULL);
                        wp.layout = DesktopLayout::is24h2;
                        return true;
                    }
                    HWND worker = NULL;
                    while ((worker = FindWindowExW(NULL, worker, L"WorkerW", NULL)) != NULL) {
                        HWND dv = FindWindowExW(worker, NULL, L"SHELLDLL_DefView", NULL);
                        if (dv) {
                            if (dv != wp.def_view) wp.defview_repaired = false;
                            wp.def_view = dv;
                            wp.workerw = worker;
                            wp.layout = DesktopLayout::prev24h2;
                            return true;
                        }
                    }
                }
                wp.workerw = wp.def_view = NULL;
                wp.layout = DesktopLayout::unknown;
                return false;
            }
            static void RefreshWorkerW(Wallpaper& wp) {
                if (wp.layout != DesktopLayout::is24h2) return;
                const ULONGLONG now = GetTickCount64();
                if (now - wp.last_workerw_ms < 500) return;
                wp.last_workerw_ms = now;
                if (!IsWindow(wp.workerw)) wp.workerw = NULL;
                if (!wp.workerw) wp.workerw = FindWindowExW(wp.progman, NULL, L"WorkerW", NULL);
            }
            static bool HandlesAlive(const Wallpaper& wp) {
                const HWND host = GetHost(wp);
                if (!IsWindow(wp.hwnd)) return false;
                if (!IsWindow(wp.progman) || !IsWindow(wp.def_view) || !IsWindow(host)) return false;
                if (GetParent(wp.hwnd) != host) return false;
                if (GetParent(wp.def_view) != host) return false;
                return true;
            }
            static bool NeedsReattach(const Wallpaper& wp) {
                if (!IsWindow(wp.hwnd)) return false;
                RECT rc{};
                if (!GetWindowRect(wp.hwnd, &rc)) return true;
                return rc.left != GetSystemMetrics(SM_XVIRTUALSCREEN)
                    || rc.top != GetSystemMetrics(SM_YVIRTUALSCREEN)
                    || (rc.right - rc.left) != GetSystemMetrics(SM_CXVIRTUALSCREEN)
                    || (rc.bottom - rc.top) != GetSystemMetrics(SM_CYVIRTUALSCREEN);
            }
            static void ReleaseCaches(Wallpaper& wp) {
                if (wp.font) { DeleteObject(wp.font); wp.font = NULL; }
                wp.font_px = 0;
                if (wp.brush) { DeleteObject(wp.brush); wp.brush = NULL; }
                wp.brush_built = CLR_INVALID;
            }
            static void UpdateCaches(Wallpaper& wp) {
                if (wp.need_text) {
                    const int h = static_cast<int>(wp.wndbuf.height);
                    const int px = (h >= 27) ? (h / 27) : 1;
                    if (!wp.font || wp.font_px != px) {
                        if (wp.font) { DeleteObject(wp.font); wp.font = NULL; }
                        wp.font = CreateFontW(-px, 0, 0, 0, FW_BOLD, FALSE, FALSE, FALSE,
                            DEFAULT_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
                            CLEARTYPE_QUALITY, DEFAULT_PITCH | FF_DONTCARE, L"Segoe UI");
                        wp.font_px = wp.font ? px : 0;
                    }
                }
                else if (wp.font) {
                    DeleteObject(wp.font); wp.font = NULL; wp.font_px = 0;
                }
                if (wp.need_solid_brush) {
                    if (!wp.brush || wp.brush_built != wp.brush_color) {
                        if (wp.brush) { DeleteObject(wp.brush); wp.brush = NULL; }
                        wp.brush = CreateSolidBrush(wp.brush_color);
                        wp.brush_built = wp.brush ? wp.brush_color : CLR_INVALID;
                    }
                }
                else if (wp.brush) {
                    DeleteObject(wp.brush); wp.brush = NULL; wp.brush_built = CLR_INVALID;
                }
            }
            static bool EnsureBuffer(Wallpaper& wp) {
                if (!IsWindow(wp.hwnd)) return false;
                RECT rc{};
                if (!GetClientRect(wp.hwnd, &rc)) return false;
                const unsigned w = static_cast<unsigned>(rc.right - rc.left);
                const unsigned h = static_cast<unsigned>(rc.bottom - rc.top);
                if (w == 0 || h == 0) return false;
                if (wp.wndbuf.hdc && wp.wndbuf.width == w && wp.wndbuf.height == h) return true;
                return Create(wp.wndbuf, wp.hwnd);
            }
            static bool PaintFrame(Wallpaper& wp, int tick) {
                if (!wp.wndbuf.hdc) return false;
                UpdateCaches(wp);
                if (!wp.paint_fn) {
                    if (wp.need_background) {
                        BeginPaintToBuffer(wp.wndbuf, wp.brush_color);
                        return true;
                    }
                    return false;
                }
                PaintingSlot() = &wp;
                const bool dirty = wp.paint_fn(wp.wndbuf, tick);
                PaintingSlot() = nullptr;
                return dirty;
            }
            static void Present(Wallpaper& wp) {
                if (!IsWindow(wp.hwnd) || !wp.wndbuf.hdc) return;
                HDC dc = GetDC(wp.hwnd);
                if (!dc) return;
                BitBlt(dc, 0, 0,
                    static_cast<int>(wp.wndbuf.width), static_cast<int>(wp.wndbuf.height),
                    wp.wndbuf.hdc, 0, 0, SRCCOPY);
                GdiFlush();
                ReleaseDC(wp.hwnd, dc);
            }
            static LRESULT CALLBACK WallpaperProc(HWND h, UINT m, WPARAM w, LPARAM l) {
                Wallpaper* wp = reinterpret_cast<Wallpaper*>(GetWindowLongPtrW(h, GWLP_USERDATA));
                switch (m) {
                case WM_NCCREATE:
                    SetWindowLongPtrW(h, GWLP_USERDATA,
                        reinterpret_cast<LONG_PTR>(reinterpret_cast<CREATESTRUCTW*>(l)->lpCreateParams));
                    return DefWindowProcW(h, m, w, l);
                case WM_ERASEBKGND:
                    return 1;
                case WM_PAINT:
                    if (wp && wp->wndbuf.hdc) {
                        EndPaintToBuffer(wp->wndbuf); 
                    }
                    else {
                        PAINTSTRUCT ps{};
                        BeginPaint(h, &ps);
                        EndPaint(h, &ps);
                    }
                    return 0;
                case WM_DISPLAYCHANGE:
                    if (wp && wp->wndbuf.hwnd == h) { Attach(*wp); EnsureBuffer(*wp); }
                    return 0;
                case WM_SIZE:
                    if (wp && wp->wndbuf.hwnd == h) { EnsureBuffer(*wp); }
                    return 0;
                case WM_NCDESTROY:
                    if (wp) {
                        ReleaseCaches(*wp);
                        ResetBuffer(wp->wndbuf);
                        wp->hwnd = NULL;
                    }
                    SetWindowLongPtrW(h, GWLP_USERDATA, 0);
                    return DefWindowProcW(h, m, w, l);
                }
                return DefWindowProcW(h, m, w, l);
            }
            static bool RegisterWallpaperClass() {
                WNDCLASSEXW wc{};
                wc.cbSize = static_cast<UINT>(sizeof(WNDCLASSEXW));
                wc.lpfnWndProc = WallpaperProc;
                wc.hInstance = MODULE_HANDLE;
                wc.lpszClassName = CLASS_NAME;
                wc.hCursor = LoadCursorW(nullptr, IDC_ARROW);
                return RegisterClassExW(&wc) || GetLastError() == ERROR_CLASS_ALREADY_EXISTS;
            }
            static bool CreateWallpaperWindow(Wallpaper& wp) {
                if (!RegisterWallpaperClass()) return false;
                wp.hwnd = CreateWindowExW(WS_EX_LAYERED | WS_EX_NOACTIVATE, CLASS_NAME, L"",
                    WS_POPUP, 0, 0, 1, 1, NULL, NULL, MODULE_HANDLE, &wp);
                return wp.hwnd != NULL;
            }
            static bool Ensure(Wallpaper& wp) {
                if (!HandlesAlive(wp) || !wp.wndbuf.hdc) {
                    if (!FindHost(wp)) return false;
                    if (!IsWindow(wp.hwnd) && !CreateWallpaperWindow(wp)) return false;
                    if (GetParent(wp.hwnd) != GetHost(wp)) Attach(wp);
                    if (!EnsureBuffer(wp)) return false;
                }

                if (NeedsReattach(wp)) {
                    const ULONGLONG now = GetTickCount64();
                    if (!wp.attach_fail || now - wp.last_attach_ms >= 1000) {
                        wp.last_attach_ms = now;
                        Attach(wp);
                        wp.attach_fail = NeedsReattach(wp);
                    }
                }

                RefreshWorkerW(wp);
                ApplyZOrder(wp);

                if (!IsWindowVisible(wp.hwnd)) {
                    const ULONGLONG now = GetTickCount64();
                    if (now - wp.last_show_ms >= 1000) {
                        wp.last_show_ms = now;
                        ShowWindow(wp.hwnd, SW_SHOWNOACTIVATE);
                    }
                }
                return wp.wndbuf.hdc != NULL;
            }
            static bool Draw(Wallpaper& wp, int tick) {
                if (!Ensure(wp)) return false;
                if(PaintFrame(wp, tick))
                    Present(wp);
                return true;
            }
            static void SetPaint(Wallpaper& wp, PaintFn fn,
                bool need_background = false,
                bool need_solid_brush = false,
                bool need_text = false) {
                wp.paint_fn = std::move(fn);
                wp.need_background = need_background;
                wp.need_solid_brush = need_solid_brush;
                wp.need_text = need_text;
            }
            static bool InitWallpaper(Wallpaper& wp) {
                HMODULE u = GetModuleHandleW(L"user32.dll");
                if (!u) return false;
                bool suc = false;
                auto fctx = reinterpret_cast<BOOL(WINAPI*)(HANDLE)>(GetProcAddress(u, "SetProcessDpiAwarenessContext"));
                if (fctx) {
                    if (fctx(reinterpret_cast<HANDLE>(static_cast<INT_PTR>(-4)))) suc = true; 
                    else if (GetLastError() == ERROR_ACCESS_DENIED) suc = true; 
                }
                if (!suc) {
                    auto fsys = reinterpret_cast<BOOL(WINAPI*)(void)>(GetProcAddress(u, "SetProcessDPIAware"));
                    if (fsys && (fsys() || GetLastError() == ERROR_ACCESS_DENIED)) suc = true;
                }
                if (!suc) return false;

                if (!FindHost(wp)) return false;
                if (!CreateWallpaperWindow(wp)) return false;
                Attach(wp);
                return EnsureBuffer(wp);
            }
            static void Shutdown(Wallpaper& wp) {
                ReleaseCaches(wp);
                ResetBuffer(wp.wndbuf);
                PaintingSlot() = nullptr;
                if (IsWindow(wp.hwnd)) {
                    SetParent(wp.hwnd, NULL);
                    DestroyWindow(wp.hwnd);
                }
                wp.hwnd = NULL;
                wp.progman = wp.workerw = wp.def_view = wp.last_send_split = NULL;
                wp.layout = DesktopLayout::unknown;
                wp.defview_repaired = false;
                wp.paint_fn = nullptr;
            }
        }
    }
}

#define WINDOW_H
#endif
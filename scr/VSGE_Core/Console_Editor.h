#pragma once
#include "BasicHeaders.h"

// Console line editor (relative positioning, immune to scrolling).
// The Analyzer analyses the input uniformly and returns a candidate list, segment colors and the ghost text.
// Colors: white = command/prompt, light blue = valid number, red = invalid number, light gray = candidate, dark gray = ghost.
namespace ConsoleShell {

    struct Cand { std::string text; std::string insert; };

    // Segment coloring of the input line (wchar indices [begin,end), RGB 0xRRGGBB)
    struct Seg { size_t begin; size_t end; uint32_t rgb; };

    struct Analysis {
        std::vector<Cand> cands;
        std::vector<Seg> segs;
        std::wstring ghost;   // Auto-completion shown after the cursor (dark gray)
    };
    using Analyzer = std::function<Analysis(const std::wstring& buf)>;

    struct VtMode { bool out = false; bool in = true; };
    static VtMode InitVt() {
        VtMode m;
        HANDLE ho = GetStdHandle(STD_OUTPUT_HANDLE);
        DWORD mo = 0;
        if (GetConsoleMode(ho, &mo)) {
            if (SetConsoleMode(ho, mo | ENABLE_VIRTUAL_TERMINAL_PROCESSING)) m.out = true;
        }
        m.in = true;
        return m;
    }

    static std::wstring U8W(const std::string& s) {
        if (s.empty()) return L"";
        int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), nullptr, 0);
        std::wstring w((size_t)n, 0);
        if (n) MultiByteToWideChar(CP_UTF8, 0, s.data(), (int)s.size(), &w[0], n);
        return w;
    }
    static std::string WU8(const std::wstring& w) {
        if (w.empty()) return "";
        int n = WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), nullptr, 0, nullptr, nullptr);
        std::string s((size_t)n, 0);
        if (n) WideCharToMultiByte(CP_UTF8, 0, w.data(), (int)w.size(), &s[0], n, nullptr, nullptr);
        return s;
    }
    static void Out(const std::wstring& s) {
        DWORD n = 0;
        WriteConsoleW(GetStdHandle(STD_OUTPUT_HANDLE), s.data(), (DWORD)s.size(), &n, nullptr);
    }

    static int WCol(wchar_t c) { return (c < 0x80) ? 1 : 2; }
    static int WStrCol(const std::wstring& s) { int n = 0; for (wchar_t c : s) n += WCol(c); return n; }

    // Currently visible window: total line count, cursor line (0-based) and cursor column
    static bool GetViewport(int& rows, int& curRow, int& curCol) {
        HANDLE h = GetStdHandle(STD_OUTPUT_HANDLE);
        CONSOLE_SCREEN_BUFFER_INFO b;
        if (!GetConsoleScreenBufferInfo(h, &b)) return false;
        rows = b.srWindow.Bottom - b.srWindow.Top + 1;
        curRow = (int)b.dwCursorPosition.Y - b.srWindow.Top;
        curCol = (int)b.dwCursorPosition.X;
        return true;
    }

    static std::wstring RgbSeq(uint32_t c) {
        return L"\x1b[38;2;" + std::to_wstring((c >> 16) & 255) + L";"
            + std::to_wstring((c >> 8) & 255) + L";"
            + std::to_wstring(c & 255) + L"m";
    }

    static const uint32_t kWhite = 0xffffff;
    static const uint32_t kBlue = 0x66ccff;
    static const uint32_t kRed = 0xff0000;
    static const uint32_t kLightGray = 0xbfbfbf;
    static const uint32_t kDarkGray = 0x3a3a3a;
    static const wchar_t* kReset = L"\x1b[0m";

    struct LineEditor {
        std::vector<std::string> history;
        int histMax = 200;
        VtMode vt;
        bool cancelled = false;

        LineEditor() : vt(InitVt()) {}

        static void Draw(int& prevRows, const std::wstring& prompt,
            const std::wstring& buf, size_t cursor,
            const Analysis& an, int sel, int avail) {
            const std::wstring pre = buf.substr(0, cursor);

            const int n = (int)an.cands.size();
            int win = n < avail ? n : avail;
            if (win < 0) win = 0;

            if (sel < 0) sel = 0;
            if (sel >= n) sel = n - 1;
            int off = (win > 0 && sel >= win) ? sel - win + 1 : 0;

            // 1) Input line
            Out(L"\r\x1b[K");
            Out(RgbSeq(kWhite) + prompt + kReset);

            std::vector<uint32_t> col(buf.size(), kWhite);
            for (const auto& s : an.segs)
                for (size_t i = s.begin; i < s.end && i < buf.size(); ++i)
                    col[i] = s.rgb;

            size_t i = 0;
            while (i < buf.size()) {
                const uint32_t c = col[i];
                size_t j = i;
                while (j < buf.size() && col[j] == c) ++j;
                Out(RgbSeq(c)); Out(buf.substr(i, j - i)); Out(kReset);
                i = j;
            }
            if (cursor == buf.size() && !an.ghost.empty()) { Out(RgbSeq(kDarkGray)); Out(an.ghost); Out(kReset); }
            Out(L"\x1b[K");

            // 2) Candidate viewport: at most avail lines and never scrolling; any excess is paged inside the window with the up/down keys
            int total = (win > prevRows) ? win : prevRows;
            if (total > avail) total = avail;
            for (int k = 0; k < total; ++k) {
                Out(L"\r\n\x1b[K");
                if (k < win) {
                    const int idx = off + k;
                    if (idx == sel) Out(L"\x1b[7m");
                    else Out(RgbSeq(kLightGray));
                    Out(L"  " + U8W(an.cands[idx].text));
                    Out(kReset);
                }
            }

            // 3) Back to the input line
            if (total > 0) Out(L"\x1b[" + std::to_wstring(total) + L"A");
            Out(L"\r");
            const int coln = WStrCol(prompt + pre);
            if (coln > 0) Out(L"\x1b[" + std::to_wstring(coln) + L"C");

            prevRows = total;
        }

        bool ReadLine(const std::string& promptUtf8, const Analyzer& an, std::string& out) {
            out.clear();
            cancelled = false;
            if (!vt.out) {
                std::wstring w;
                std::getline(std::wcin, w);
                out = WU8(w);
                return true;
            }

            HANDLE hi = GetStdHandle(STD_INPUT_HANDLE);
            DWORD im = 0;
            GetConsoleMode(hi, &im);
            const DWORD origIm = im;          // Added: saves the original mode
            im &= ~(ENABLE_LINE_INPUT | ENABLE_ECHO_INPUT);
            SetConsoleMode(hi, im);

            const std::wstring prompt = U8W(promptUtf8);
            std::wstring buf; size_t cursor = 0;
            int histIdx = (int)history.size();
            int sel = 0;
            int prevRows = 0;

            // Reserve the candidate area: guarantee at least need blank lines below the input line, so later candidate drawing never triggers scrolling
            int avail = 0;
            {
                int rows = 0, curRow = 0, curCol = 0;
                if (GetViewport(rows, curRow, curCol)) {
                    int below = rows - 1 - curRow;
                    int need = (rows > 2) ? ((rows - 2 < 8) ? (rows - 2) : 8) : 0;
                    if (below < need) {
                        // Move down need lines: continuing past the window bottom would trigger scrolling, which frees need-below blank lines;
                        // then move back up need lines to reach the input line (which already scrolled up with the window). The original implementation
                        // moved down only need-below lines but moved up need lines, so the input line was drawn below the real position and stale content was left underneath.
                        for (int i = 0; i < need; ++i) Out(L"\r\n");
                        Out(L"\x1b[" + std::to_wstring(need) + L"A\r");
                        below = need;
                    }
                    avail = below;
                }
            }

            Analysis cur = an(buf);
            Draw(prevRows, prompt, buf, cursor, cur, sel, avail);

            for (;;) {
                INPUT_RECORD rec; DWORD rd = 0;
                if (!ReadConsoleInputW(hi, &rec, 1, &rd) || rd == 0) break;
                if (rec.EventType != KEY_EVENT || !rec.Event.KeyEvent.bKeyDown) continue;
                KEY_EVENT_RECORD k = rec.Event.KeyEvent;
                const wchar_t ch = k.uChar.UnicodeChar;
                const bool ctrl = (k.dwControlKeyState & (LEFT_CTRL_PRESSED | RIGHT_CTRL_PRESSED)) != 0;

                if (k.wVirtualKeyCode == VK_RETURN || ch == L'\r') {
                    out = WU8(buf);
                    Draw(prevRows, prompt, buf, cursor, Analysis(), sel, avail);
                    Out(L"\r\n");
                    break;
                }
                if (ctrl && (k.wVirtualKeyCode == 'C' || ch == 3)) {
                    cancelled = true; out.clear();
                    buf.clear(); cursor = 0; sel = 0;
                    Draw(prevRows, prompt, buf, cursor, Analysis(), sel, avail);
                    Out(L"^C\r\n");
                    break;
                }
                else if (k.wVirtualKeyCode == VK_UP) {
                    if (!cur.cands.empty()) { if (sel > 0) --sel; else continue; }
                    else if (buf.empty() && histIdx > 0) { --histIdx; buf = U8W(history[histIdx]); cursor = buf.size(); }
                    else continue;
                }
                else if (k.wVirtualKeyCode == VK_DOWN) {
                    if (!cur.cands.empty()) { if (sel < (int)cur.cands.size() - 1) ++sel; else continue; }
                    else if (buf.empty() && histIdx < (int)history.size()) {
                        ++histIdx;
                        buf = (histIdx < (int)history.size()) ? U8W(history[histIdx]) : L"";
                        cursor = buf.size();
                    }
                    else continue;
                }
                else if (k.wVirtualKeyCode == VK_TAB) {
                    if (cur.cands.empty()) continue;
                    buf = U8W(cur.cands[sel].insert);
                    cursor = buf.size();
                }
                else if (k.wVirtualKeyCode == VK_ESCAPE) {
                    if (cur.cands.empty()) continue;
                    cur.cands.clear();
                }
                else if (k.wVirtualKeyCode == VK_LEFT) { if (cursor > 0) --cursor; else continue; }
                else if (k.wVirtualKeyCode == VK_RIGHT) { if (cursor < buf.size()) ++cursor; else continue; }
                else if (k.wVirtualKeyCode == VK_BACK) {
                    if (cursor == 0) continue;
                    buf.erase(cursor - 1, 1); --cursor;
                    histIdx = (int)history.size();
                }
                else if (k.wVirtualKeyCode == VK_DELETE) {
                    if (cursor == buf.size()) continue;
                    buf.erase(cursor, 1);
                }
                else if (ch >= 32) {
                    buf.insert(buf.begin() + cursor, ch); ++cursor;
                    histIdx = (int)history.size();
                }
                else continue;

                cur = an(buf);
                if (sel >= (int)cur.cands.size()) sel = (int)cur.cands.size() - 1;
                if (sel < 0) sel = 0;
                Draw(prevRows, prompt, buf, cursor, cur, sel, avail);
            }

            if (!out.empty() && (history.empty() || history.back() != out)) {
                history.push_back(out);
                if ((int)history.size() > histMax) history.erase(history.begin());
            }
            SetConsoleMode(hi, origIm);   // Added: restores line mode / Ctrl+C so the command can be interrupted
            return true;
        }
    };
}
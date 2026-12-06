#pragma once
#include "BasicHeaders.h"

// VT single-line progress bar: rewritten in place with \r and never wrapped; Finish() outputs the trailing newline when done.
namespace ConsoleShell {

    struct ProgressBar {
        bool vt = false;
        int width = 40;

        ProgressBar() { SetVt(true); }
        explicit ProgressBar(bool v) : vt(v) {}
        void SetVt(bool v) { vt = v; }

        void Draw(int done, int total, const char* label) {
            if (total <= 0) total = 1;
            if (done > total) done = total;
            const double pct = 100.0 * (double)done / (double)total;
            const int filled = (int)((double)width * (double)done / (double)total + 0.5);

            std::string bar = "  " + std::string(label) + " [";
            for (int i = 0; i < width; ++i) bar += (i < filled) ? '#' : ' ';
            bar += "] " + std::to_string(done) + "/" + std::to_string(total);

            char pctbuf[16];
            std::snprintf(pctbuf, sizeof(pctbuf), " %.1f%%", pct);
            bar += pctbuf;

            if (vt) {
                Out(L"\x1b[K\r" + U8W(bar));
            }
            else {
                std::printf("\r%s", bar.c_str());
            }
        }
        void Finish() { if (vt) Out(L"\n"); else std::printf("\n"); }
    };
}
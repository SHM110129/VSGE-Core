#pragma once
#include "BasicHeaders.h"
#include "Console_Editor.h"
#include "Console_Progress.h"
#include "Version.h"
#include "Render.h"
#include "Simulate.h"
#include "Render_Output.h"
#include "Kernel.h"

// Command table, FID state machine and REPL main loop.
// import registers an FID (only the magic and size are read, nothing is loaded into memory); set current actually loads it into Kernel::Session.
// render merges the former sim command: render [frames] [w] [h] [+motion] [+sim].
namespace ConsoleShell {

    namespace MP = Mathematics_and_Physics;
    namespace SD = Mathematics_and_Physics::SceneData;
    namespace RI = Mathematics_and_Physics::RenderInfo;
    namespace Cfg = Mathematics_and_Physics::Config;
    namespace SIM = Mathematics_and_Physics::Simulate;
    namespace K = Kernel;

    static const Cand g_cmds[] = {
        { "camera pos [x] [y] [z]", "camera pos " },
        { "camera move [dx] [dy] [dz]", "camera move " },
        { "camera dir [dx] [dy] [dz]", "camera dir " },
        { "camera up [x] [y] [z]", "camera up " },
        { "camera fov [value] [deg|rad]", "camera fov " },
        { "camera auto", "camera auto" },
        { "import model [path]", "import model " },
        { "import motion [path]", "import motion " },
        { "import picture [path]", "import picture " },
        { "import input folder [path]", "import input folder " },
        { "import output folder [path]", "import output folder " },
        { "import [path]", "import " },
        { "open [path]", "open " },
        { "open input folder", "open input folder" },
        { "open output folder", "open output folder" },
        { "unimport [FID]", "unimport " },
        { "unimport [path]", "unimport " },
        { "unimport all", "unimport all" },
        { "info model [FID|path]", "info model " },
        { "info motion [FID|path]", "info motion " },
        { "info picture [FID|path]", "info picture " },
        { "info input folder", "info input folder" },
        { "info output folder", "info output folder" },
        { "set current model [FID|path]", "set current model " },
        { "set current motion [FID|path]", "set current motion " },
        { "render [frames] [w] [h] [+motion] [+sim]", "render " },
        { "close", "close" },
        { "terminate", "terminate" },
        { "version", "version" },
        { "help", "help" },
    };


    enum class ExecR { Continue, Quit };

    // ---- FID table ----
    struct FidEntry {
        std::string path;   // Normalized absolute path
        K::FileKind kind;
        uint64_t size;
    };

    struct ShellState {
        std::string workdir;
        std::string outdir;
        std::map<uint32_t, FidEntry> fids;
        uint32_t nextFid = 1;

        // Camera (written into the session on render)
        SD::Vec3 camPos{ 0.0, 1.5, 4.0 };
        SD::Vec3 camDir{ 0.0, 0.0, -1.0 };
        SD::Vec3 camUp{ 0.0, 1.0, 0.0 };
        double camFov = 50.0;

        // Current session (Kernel::Session)
        K::Session session;
        bool hasModel = false;
        bool hasMotion = false;
        uint32_t currentModelFid = 0;
        uint32_t currentMotionFid = 0;
    };

    // ---- Paths ----
    static std::string ResolvePath(const ShellState& st, const std::string& p) {
        if (p.empty()) return st.workdir;
        // A path that is neither absolute nor drive-prefixed is resolved against workdir; drive-prefixed, absolute and UNC paths go straight to the system
        const bool drive = p.size() >= 2 && std::isalpha((unsigned char)p[0]) && p[1] == ':';
        std::string combined = p;
        if (!drive && !std::filesystem::path(p).is_absolute())
            combined = (std::filesystem::path(st.workdir) / p).lexically_normal().string();
        std::wstring w = U8W(combined);
        std::vector<wchar_t> buf(MAX_PATH * 2);
        DWORD n = GetFullPathNameW(w.c_str(), (DWORD)buf.size(), buf.data(), nullptr);
        if (n == 0 || n > (DWORD)buf.size()) {
            buf.resize((n == 0) ? 1024 : (size_t)n + 1);
            GetFullPathNameW(w.c_str(), (DWORD)buf.size(), buf.data(), nullptr);
        }
        return WU8(buf.data());
    }

    // Directory plus file name concatenation: no separator is added when the directory already ends in \ or / (fixes D:\/frame_000.png)
    static std::string JoinPath(const std::string& dir, const std::string& name) {
        if (dir.empty()) return name;
        const char last = dir.back();
        if (last == '\\' || last == '/') return dir + name;
        return dir + "\\" + name;
    }

    // ---- Keyword candidates: append kw after head (with a trailing space so the next argument can be typed straight away) ----
    static std::vector<Cand> KwCands(const std::string& head, const std::string& tail,
        std::initializer_list<const char*> kws) {
        std::vector<Cand> r;
        for (const char* kw : kws) {
            const std::string k(kw);
            if (k.compare(0, tail.size(), tail) == 0) {
                Cand c;
                c.text = head + " " + k + " ";
                c.insert = c.text;
                r.push_back(c);
            }
        }
        return r;
    }

    // ---- Numeric test ----
    static bool IsValidNumber(const std::string& s) {
        if (s.empty()) return false;
        char* end = nullptr;
        std::strtod(s.c_str(), &end);
        return end && *end == '\0';
    }

    // ---- Command candidates: template prefix matching ----
    static std::vector<Cand> CmdCands(const std::string& buf) {
        std::vector<Cand> r;
        for (auto& c : g_cmds)
            if (c.text.size() >= buf.size() && c.text.compare(0, buf.size(), buf) == 0)
                r.push_back(c);
        std::sort(r.begin(), r.end(), [](const Cand& a, const Cand& b) { return a.text < b.text; });
        return r;
    }

    // ---- Template decomposition: split on spaces into literal words and placeholders ----
    struct TSeg { std::wstring text; bool ph; };
    static void SplitTemplate(const std::string& t, std::vector<TSeg>& segs) {
        segs.clear();
        std::istringstream iss(t);
        std::string w;
        while (iss >> w) {
            TSeg s;
            s.ph = (!w.empty() && w[0] == '[');
            s.text = U8W(w);
            segs.push_back(s);
        }
    }

    // ---- Placeholder-aware ghost: [path] and the following hints stay visible while real data is entered ----
    static std::wstring HintGhost(const std::wstring& wbuf) {
        if (wbuf.find_first_not_of(L' ') == std::wstring::npos) return L"";
        std::vector<std::wstring> toks;
        {
            size_t i = 0;
            while (i < wbuf.size()) {
                while (i < wbuf.size() && wbuf[i] == L' ') ++i;
                if (i >= wbuf.size()) break;
                size_t s = i;
                while (i < wbuf.size() && wbuf[i] != L' ') ++i;
                toks.push_back(wbuf.substr(s, i - s));
            }
        }
        const bool trailingSpace = (wbuf.back() == L' ');
        const size_t committed = trailingSpace ? toks.size() : (toks.empty() ? 0 : toks.size() - 1);
        const std::wstring inprog = (trailingSpace || toks.empty()) ? L"" : toks.back();

        for (auto& c : g_cmds) {
            std::vector<TSeg> segs;
            SplitTemplate(c.text, segs);
            size_t p = 0;
            bool ok = true;
            for (size_t i = 0; i < committed; ++i) {
                if (p >= segs.size()) { ok = false; break; }
                if (segs[p].ph) ++p;                        // The placeholder consumes one already committed token
                else if (segs[p].text == toks[i]) ++p;
                else { ok = false; break; }
            }
            if (!ok) continue;

            std::wstring g;
            if (p >= segs.size()) g = L"";                   // Everything filled in
            else if (inprog.empty()) {
                for (size_t k = p; k < segs.size(); ++k) { if (k > p) g += L" "; g += segs[k].text; }
            }
            else if (segs[p].ph) {
                for (size_t k = p; k < segs.size(); ++k) { if (k > p) g += L" "; g += segs[k].text; }
                g = L" " + g;                                // Insert a space before the entered value to avoid gluing
            }
            else if (segs[p].text.compare(0, inprog.size(), inprog) == 0) {
                g = segs[p].text.substr(inprog.size());
                for (size_t k = p + 1; k < segs.size(); ++k) { g += L" "; g += segs[k].text; }
            }
            else continue;
            return g;
        }
        return L"";
    }

    // ---- Subcommand words (white, never treated as argument coloring) ----
    static bool IsSubcmd(const std::string& w) {
        static const std::set<std::string> subs = {
            "model","motion","picture","input","output","folder",
            "current","pos","move","dir","up","fov","auto","all"
        };
        return subs.count(w) > 0;
    }

    // ---- Unified analysis (buf plus pathMode -> candidates / segment colors / ghost) ----
    // ---- Unified analysis (buf -> candidates / segment colors / ghost; command hints only) ----
    static Analysis Analyze(const ShellState& st, const std::wstring& wbuf) {
        (void)st;
        Analysis a;
        const std::string buf = WU8(wbuf);

        // Empty input: no candidates, no ghost, no coloring
        if (buf.empty()) return a;

        // Tokenization (wchar indices)
        struct Tok { size_t b, e; };
        std::vector<Tok> toks;
        size_t i = 0;
        while (i < wbuf.size()) {
            while (i < wbuf.size() && wbuf[i] == L' ') ++i;
            if (i >= wbuf.size()) break;
            size_t s = i;
            while (i < wbuf.size() && wbuf[i] != L' ') ++i;
            toks.push_back({ s, i });
        }

        // ---- Candidates: command templates only; ghost: placeholder-aware hint ----
        a.cands = CmdCands(buf);
        a.ghost = HintGhost(wbuf);

        // ---- ghost: complete when there is a single candidate and it is a prefix ----
        if (a.cands.size() == 1) {
            const std::wstring t = U8W(a.cands[0].text);
            if (t.size() > wbuf.size() && t.compare(0, wbuf.size(), wbuf) == 0)
                a.ghost = t.substr(wbuf.size());
        }

        // ---- Segment colors: numeric validation (valid = light blue, invalid = red), everything else defaults to white ----
        for (size_t t = 0; t < toks.size(); ++t) {
            const std::string w = WU8(wbuf.substr(toks[t].b, toks[t].e - toks[t].b));
            if (t == 0 || IsSubcmd(w) || (!w.empty() && w[0] == '[')) continue;   // White: command / subcommand / placeholder
            char* end = nullptr;
            std::strtod(w.c_str(), &end);
            if (end && *end == '\0') {
                Seg s; s.begin = toks[t].b; s.end = toks[t].e; s.rgb = kBlue;
                a.segs.push_back(s);
                continue;
            }
            const bool looksNum = !w.empty() && (std::isdigit((unsigned char)w[0])
                || w[0] == '-' || w[0] == '+' || w[0] == '.');
            if (looksNum) {
                Seg s; s.begin = toks[t].b; s.end = toks[t].e; s.rgb = kRed;
                a.segs.push_back(s);
                continue;
            }
        }
        return a;
    }

    static uint64_t FileSizeOf(const std::string& p) {
        std::error_code ec;
        const auto sz = std::filesystem::file_size(p, ec);
        return ec ? 0 : (uint64_t)sz;
    }

    static const char* KindName(K::FileKind k) {
        switch (k) {
        case K::FileKind::ModelPmx: return "pmx";
        case K::FileKind::ModelGltf: return "gltf";
        case K::FileKind::MotionVmd: return "vmd";
        case K::FileKind::Picture: return "picture";
        case K::FileKind::Folder: return "folder";
        default: return "unknown";
        }
    }

    // FID resolution: an all-digit token is looked up in the table, anything else is treated as a path
    static uint32_t ResolveFid(const ShellState& st, const std::string& tok) {
        bool allDigit = !tok.empty();
        for (char c : tok) if (c < '0' || c > '9') { allDigit = false; break; }
        if (allDigit) {
            uint32_t f = (uint32_t)std::stoul(tok);
            if (st.fids.count(f)) return f;
            return 0;
        }
        const std::string abs = ResolvePath(st, tok);
        for (auto& kv : st.fids) if (kv.second.path == abs) return kv.first;
        return 0;
    }

    // ---- Directories ----
    static bool SetWorkDir(ShellState& st, const std::string& p, std::string& msg) {
        std::error_code ec;
        if (!std::filesystem::is_directory(p, ec)) { msg = "not a directory: " + p; return false; }
        st.workdir = ResolvePath(st, p);
        std::filesystem::path np(st.workdir);
        if (np.root_path().string() == np.string() && st.workdir.size() >= 2 && st.workdir[1] == ':')
            st.workdir = np.root_path().string();   // A root directory keeps its "D:\" form
        else
            st.workdir = np.lexically_normal().string();
        SetCurrentDirectoryW(U8W(st.workdir).c_str());
        msg = "workdir -> " + st.workdir;
        return true;
    }
    static bool SetOutDir(ShellState& st, const std::string& p, std::string& msg) {
        std::error_code ec;
        if (!std::filesystem::is_directory(p, ec)) { msg = "not a directory: " + p; return false; }
        st.outdir = ResolvePath(st, p);
        msg = "outdir -> " + st.outdir;
        return true;
    }
    static void OpenPath(const std::string& p) {
        ShellExecuteW(nullptr, L"open", U8W(p).c_str(), nullptr, nullptr, SW_SHOWNORMAL);
    }

    static void PrintHelp() {
        Out(L"camera / import / open / unimport / info / set / render / close / terminate / version / help\n");
    }

    // ---- import a single file ----
    static bool ImportFile(ShellState& st, const std::string& raw, K::FileKind expect, std::string& out) {
        const std::string abs = ResolvePath(st, raw);
        std::error_code ec;
        if (!std::filesystem::exists(abs, ec)) { out = "file not found: " + raw; return false; }
        const K::FileKind kind = K::DetectFileKind(abs.c_str());
        if (kind == K::FileKind::Unknown) { out = "unknown file type: " + raw; return false; }
        if (expect != K::FileKind::Unknown && expect != kind) {
            out = std::string("type mismatch: expected '") + KindName(expect)
                + "' but got '" + KindName(kind) + "'";
            return false;
        }
        const uint32_t fid = st.nextFid++;
        FidEntry e;
        e.path = abs;
        e.kind = kind;
        e.size = FileSizeOf(abs);
        st.fids[fid] = e;
        out = "FID=" + std::to_string(fid) + " (" + KindName(kind) + ", "
            + std::to_string(e.size) + " bytes) " + abs;
        return true;
    }

    static ExecR ExecCommand(ShellState& st, const std::string& line) {
        std::istringstream iss(line);
        std::vector<std::string> tok;
        std::string t;
        while (iss >> t) tok.push_back(t);
        if (tok.empty()) return ExecR::Continue;

        const std::string& c = tok[0];
        std::string msg;

        // ================= import =================
        if (c == "import") {
            if (tok.size() >= 3 && tok[1] == "input" && tok[2] == "folder") {
                if (tok.size() < 4) Out(U8W("  workdir = " + st.workdir + "\n"));
                else { std::string m; if (SetWorkDir(st, tok[3], m)) Out(U8W("  " + m + "\n")); else Out(U8W("  [err] " + m + "\n")); }
            }
            else if (tok.size() >= 3 && tok[1] == "output" && tok[2] == "folder") {
                if (tok.size() < 4) Out(U8W("  outdir = " + st.outdir + "\n"));
                else { std::string m; if (SetOutDir(st, tok[3], m)) Out(U8W("  " + m + "\n")); else Out(U8W("  [err] " + m + "\n")); }
            }
            else if (tok.size() >= 3 && (tok[1] == "model" || tok[1] == "motion" || tok[1] == "picture")) {
                K::FileKind expect = tok[1] == "model" ? K::FileKind::Unknown
                    : (tok[1] == "motion" ? K::FileKind::MotionVmd : K::FileKind::Picture);
                // model expects ModelPmx|ModelGltf: handled specially
                if (tok[1] == "model") {
                    const std::string abs = ResolvePath(st, tok[2]);
                    const K::FileKind kind = K::DetectFileKind(abs.c_str());
                    if (kind == K::FileKind::Unknown) Out(U8W("  [err] unknown file type: " + tok[2] + "\n"));
                    else if (!K::IsModel(kind)) Out(U8W("  [err] type mismatch: expected model, got " + std::string(KindName(kind)) + "\n"));
                    else { std::string o; if (ImportFile(st, tok[2], kind, o)) Out(U8W("  " + o + "\n")); else Out(U8W("  [err] " + o + "\n")); }
                }
                else {
                    std::string o;
                    if (ImportFile(st, tok[2], expect, o)) Out(U8W("  " + o + "\n"));
                    else Out(U8W("  [err] " + o + "\n"));
                }
            }
            else if (tok.size() >= 2) {
                // import [path] detects the format automatically
                const std::string abs = ResolvePath(st, tok[1]);
                const K::FileKind kind = K::DetectFileKind(abs.c_str());
                if (kind == K::FileKind::Folder) { std::string m; if (SetWorkDir(st, tok[1], m)) Out(U8W("  " + m + "\n")); else Out(U8W("  [err] " + m + "\n")); }
                else { std::string o; if (ImportFile(st, tok[1], K::FileKind::Unknown, o)) Out(U8W("  " + o + "\n")); else Out(U8W("  [err] " + o + "\n")); }
            }
            else Out(L"  usage: import model|motion|picture [path] | import input|output folder [path]\n");
            return ExecR::Continue;
        }

        // ================= open =================
        if (c == "open") {
            if (tok.size() >= 3 && tok[1] == "input" && tok[2] == "folder") OpenPath(st.workdir);
            else if (tok.size() >= 3 && tok[1] == "output" && tok[2] == "folder") OpenPath(st.outdir);
            else if (tok.size() >= 2) OpenPath(tok[1]);
            else Out(L"  usage: open [path] | open input folder | open output folder\n");
            return ExecR::Continue;
        }

        // ================= unimport =================
        if (c == "unimport") {
            if (tok.size() >= 2 && tok[1] == "all") {
                st.fids.clear();
                st.hasModel = st.hasMotion = false;
                st.currentModelFid = st.currentMotionFid = 0;
                Out(L"  all files closed\n");
            }
            else if (tok.size() >= 2) {
                const uint32_t fid = ResolveFid(st, tok[1]);
                if (!fid || !st.fids.count(fid)) Out(U8W("  [err] not opened: " + tok[1] + "\n"));
                else {
                    const std::string p = st.fids[fid].path;
                    st.fids.erase(fid);
                    if (fid == st.currentModelFid) { st.hasModel = false; st.currentModelFid = 0; Out(L"  current model cleared\n"); }
                    if (fid == st.currentMotionFid) { st.hasMotion = false; st.currentMotionFid = 0; Out(L"  current motion cleared\n"); }
                    Out(U8W("  closed FID=" + std::to_string(fid) + " " + p + "\n"));
                }
            }
            else Out(L"  usage: unimport [FID|path] | unimport all\n");
            return ExecR::Continue;
        }

        // ================= set current =================
        if (c == "set" && tok.size() >= 4 && tok[1] == "current") {
            const uint32_t fid = ResolveFid(st, tok[3]);
            if (!fid) { Out(U8W("  [err] FID/path not opened: " + tok[3] + "\n")); return ExecR::Continue; }
            const FidEntry& e = st.fids[fid];
            std::string err;
            if (tok[2] == "model") {
                if (!K::IsModel(e.kind)) { Out(L"  [err] not a model file\n"); return ExecR::Continue; }
                st.session = K::CreateSession();
                if (!K::LoadModel(st.session, e.path.c_str(), err)) {
                    Out(U8W("  [err] load model: " + err + "\n"));
                    st.hasModel = false; st.currentModelFid = 0;
                }
                else {
                    st.hasModel = true; st.currentModelFid = fid;
                    st.hasMotion = false; st.currentMotionFid = 0;   // LoadModel rebuilds the session, so the motion becomes invalid
                    Out(U8W("  current model = FID=" + std::to_string(fid) + " " + e.path + "\n"));
                }
            }
            else if (tok[2] == "motion") {
                if (!K::IsMotion(e.kind)) { Out(L"  [err] not a motion file\n"); return ExecR::Continue; }
                if (!st.hasModel) { Out(L"  [err] set current model first\n"); return ExecR::Continue; }
                if (!K::LoadMotion(st.session, e.path.c_str(), err)) {
                    Out(U8W("  [err] load motion: " + err + "\n"));
                    st.hasMotion = false; st.currentMotionFid = 0;
                }
                else {
                    st.hasMotion = true; st.currentMotionFid = fid;
                    Out(U8W("  current motion = FID=" + std::to_string(fid) + " " + e.path + "\n"));
                }
            }
            else Out(L"  usage: set current model|motion [FID|path]\n");
            return ExecR::Continue;
        }

        // ================= camera =================
        if (c == "camera") {
            if (tok.size() >= 2 && tok[1] == "pos" && tok.size() >= 5)
                st.camPos = SD::Vec3(std::atof(tok[2].c_str()), std::atof(tok[3].c_str()), std::atof(tok[4].c_str()));
            else if (tok.size() >= 2 && tok[1] == "move" && tok.size() >= 5)
                st.camPos = SD::Vec3(st.camPos.x + std::atof(tok[2].c_str()),
                    st.camPos.y + std::atof(tok[3].c_str()), st.camPos.z + std::atof(tok[4].c_str()));
            else if (tok.size() >= 2 && tok[1] == "dir" && tok.size() >= 5)
                st.camDir = MP::Normalize(SD::Vec3(std::atof(tok[2].c_str()), std::atof(tok[3].c_str()), std::atof(tok[4].c_str())));
            else if (tok.size() >= 2 && tok[1] == "up" && tok.size() >= 5)
                st.camUp = SD::Vec3(std::atof(tok[2].c_str()), std::atof(tok[3].c_str()), std::atof(tok[4].c_str()));
            else if (tok.size() >= 2 && tok[1] == "fov" && tok.size() >= 3) {
                double v = std::atof(tok[2].c_str());
                if (tok.size() >= 4 && tok[3] == "rad") v = v * 180.0f / 3.1415926535f;
                st.camFov = v;
            }
            else if (tok.size() >= 2 && tok[1] == "auto") {
                if (!st.hasModel) Out(L"  [err] no model loaded\n");
                else {
                    SD::Vec3 mn, mx; bool first = true;
                    for (auto& m : st.session.pack.skinnedMeshes)
                        for (auto& v : m.vertices) {
                            if (first) { mn = mx = v; first = false; }
                            else {
                                mn.x = std::min(mn.x, v.x); mn.y = std::min(mn.y, v.y); mn.z = std::min(mn.z, v.z);
                                mx.x = std::max(mx.x, v.x); mx.y = std::max(mx.y, v.y); mx.z = std::max(mx.z, v.z);
                            }
                        }
                    if (first) { mn = mx = SD::Vec3(0, 0, 0); }
                    const SD::Vec3 center = MP::Mul(MP::Add(mn, mx), 0.5);
                    const double r = std::max(MP::Len(MP::Sub(mx, mn)) * 0.5, 1.0);
                    st.camPos = MP::Add(center, SD::Vec3(0, r * 0.25, r * 3.0));
                    st.camDir = MP::Normalize(MP::Sub(center, st.camPos));
                    st.camUp = SD::Vec3(0, 1, 0);
                    st.camFov = 50.0;
                    Out(L"  camera -> auto framing\n");
                }
            }
            else Out(L"  usage: camera pos|move|dir|up|fov|auto ...\n");
            return ExecR::Continue;
        }

        // ================= info (basic version) =================
        if (c == "info") {
            if (tok.size() >= 3 && (tok[1] == "model" || tok[1] == "motion" || tok[1] == "picture")) {
                const uint32_t fid = ResolveFid(st, tok[2]);
                if (!fid) Out(U8W("  [err] not opened: " + tok[2] + "\n"));
                else {
                    const FidEntry& e = st.fids[fid];
                    Out(U8W("  FID=" + std::to_string(fid) + " kind=" + KindName(e.kind)
                        + " size=" + std::to_string(e.size) + " bytes\n  path=" + e.path + "\n"));
                    if (fid == st.currentModelFid && !st.session.pack.skeletons.empty()) {
                        const auto& sk = st.session.pack.skeletons[0];
                        size_t verts = 0, tris = 0;
                        for (auto& m : st.session.pack.skinnedMeshes) { verts += m.vertices.size(); tris += m.triangles.size(); }
                        Out(U8W("  loaded: bones=" + std::to_string(sk.bones.size())
                            + " verts=" + std::to_string(verts) + " tris=" + std::to_string(tris) + "\n"));
                    }
                }
            }
            else if (tok.size() >= 2 && tok[1] == "input" && tok.size() >= 3 && tok[2] == "folder")
                Out(U8W("  workdir = " + st.workdir + "\n"));
            else if (tok.size() >= 2 && tok[1] == "output" && tok.size() >= 3 && tok[2] == "folder")
                Out(U8W("  outdir = " + st.outdir + "\n"));
            else Out(L"  usage: info model|motion|picture [FID|path] | info input|output folder\n");
            return ExecR::Continue;
        }

        // ================= render =================
        if (c == "render") {
            int frames = 1, w = 480, h = 480;
            bool motion = false, sim = false;
            for (size_t i = 1; i < tok.size(); ++i) {
                if (tok[i] == "+motion" || tok[i] == "motion") motion = true;
                else if (tok[i] == "+sim" || tok[i] == "sim") sim = true;
                else if (i == 1) frames = std::atoi(tok[i].c_str());
                else if (i == 2) w = std::atoi(tok[i].c_str());
                else if (i == 3) h = std::atoi(tok[i].c_str());
            }
            if (!st.hasModel) { Out(L"  [err] no model loaded (set current model first)\n"); return ExecR::Continue; }
            if (motion && !st.hasMotion) { Out(L"  [err] +motion but no motion loaded\n"); return ExecR::Continue; }

            std::string err;
            if (!K::AimCamera(st.session, st.camFov, st.camPos, st.camDir, err)) {
                Out(U8W("  [err] camera: " + err + "\n")); return ExecR::Continue;
            }
            std::error_code ec;
            std::filesystem::create_directories(st.outdir, ec);

            Cfg::SimCfg scfg; scfg.output.dumpCsv = false; scfg.output.verboseInterval = 0;
            int ok = 0;
            for (int f = 0; f < frames; ++f) {
                if (motion && st.session.motionDuration > 0.0)
                    st.session.time = st.session.motionDuration * (double)f / (double)frames;
                if (sim) {
                    // Only objects that carry invMass can be simulated as cloth; skinned meshes have an empty invMass,
                    // and running the whole character as cloth (48 substeps plus self / soft-soft / rigid collisions) would freeze the program.
                    bool hasCloth = false;
                    for (auto& o : st.session.scene.dynamicObjects)
                        if (!o.invMass.empty()) { hasCloth = true; break; }
                    if (!hasCloth) {
                        Out(L"  [sim] no cloth objects (skinned mesh ignored) — sim skipped\n");
                        sim = false;
                    }
                    else {
                        SIM::SimulateStats sst;
                        SIM::Simulate(st.session.scene, scfg, 1, sst);
                    }
                }
                char name[64];
                std::snprintf(name, sizeof(name), "frame_%03d.png", f);
                const std::string path = JoinPath(st.outdir, name);
                Out(U8W("  [" + std::to_string(f + 1) + "/" + std::to_string(frames) + "] " + path + "\n"));
                if (K::Render(st.session, w, h, path.c_str(), err)) ++ok;
                else Out(U8W("    [err] frame " + std::to_string(f) + ": " + err + "\n"));
            }
            Out(U8W("  done: " + std::to_string(ok) + "/" + std::to_string(frames) + "\n"));
            return ExecR::Continue;
        }

        // ================= Miscellaneous =================
        if (c == "help" || c == "?") PrintHelp();
        else if (c == "version") Out(U8W("version: " + Version::current + "\n"));
        else if (c == "close") return ExecR::Quit;
        else if (c == "terminate") { std::exit(0); }
        else Out(U8W("  [err] unknown command: " + c + "  (try 'help')\n"));
        return ExecR::Continue;
    }

    static int RunShell(int argc, char** argv) {
        LineEditor ed;
        ShellState st;
        std::error_code ec;
        st.workdir = std::filesystem::current_path(ec).string();
        st.outdir = st.workdir;

        auto execLine = [&](const std::string& line) -> ExecR {
            std::string cur; ExecR r = ExecR::Continue;
            for (size_t i = 0; i <= line.size(); ++i) {
                if (i == line.size() || line[i] == ';') {
                    const std::string s = cur; cur.clear();
                    if (s.empty()) continue;
                    r = ExecCommand(st, s);
                    if (r != ExecR::Continue) return r;
                }
                else cur += line[i];
            }
            return r;
            };

        for (int i = 1; i < argc; ++i) {
            std::string a = argv[i];
            if ((a == "-c" || a == "--exec") && i + 1 < argc) { if (execLine(argv[++i]) != ExecR::Continue) return 0; }
            else if ((a == "-f" || a == "--file") && i + 1 < argc) {
                std::ifstream in(argv[++i]); std::string l;
                while (std::getline(in, l)) if (execLine(l) != ExecR::Continue) return 0;
            }
            else if (execLine(a) != ExecR::Continue) return 0;
        }

        const DWORD type = GetFileType(GetStdHandle(STD_INPUT_HANDLE));
        if (type != FILE_TYPE_CHAR) {
            std::string l;
            while (std::getline(std::cin, l)) if (execLine(l) != ExecR::Continue) return 0;
            return 0;
        }

        auto analyzer = [&st](const std::wstring& w) { return Analyze(st, w); };
        for (;;) {
            const std::string prompt = st.workdir + "> ";
            std::string line;
            if (!ed.ReadLine(prompt, analyzer, line)) break;
            if (ed.cancelled) continue;
            if (line.empty()) continue;
            if (ExecCommand(st, line) == ExecR::Quit) break;
        }
        return 0;
    }
}
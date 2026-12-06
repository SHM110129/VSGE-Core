#ifndef FILE_MP4_H
#define FILE_MP4_H

#include "BasicHeaders.h"
#include "File_BMP.h"

namespace File_Operator {
    namespace MP4 {

        using BmpFile::bmp_32;

        /* ============================================================================
           Single-process MP4 engine
           ----------------------------------------------------------------------------
           Design highlights (differences from the old version):
           1) No child process, no shared-memory ring, no slot ownership or hand-off. Decoding runs on this thread,
              decoding one frame per display tick on demand.
           2) Peak memory is capped by periodically destroying and rebuilding the reader (measurements show memory returns to baseline after a rebuild);
              during a rebuild the new reader is opened first, seeked to the current frame and pre-warmed with one decoded frame before the pointer swap,
              so the picture never stutters, never flashes black and never reallocates frame buffers.
           3) Looping: on EOS lap is incremented and playback returns to cfg.loop_back_to_start ? start_frame : 0.
              Start point: start_frame of Start decides the first frame position, and frames are aligned by PTS after the seek.
           ========================================================================== */

           /* ============================ Configuration ============================ */
        struct Mp4Config {
            DWORD  watchdog_interval_ms{ 500 };          /* Tick call interval (kept for compatibility with the old field) */
            DWORD  rebuild_interval_ms{ 5 * 60 * 1000 }; /* Destroy and rebuild the reader once every 5 minutes */
            UINT32 rebuild_frames{ 0 };                  /* When > 0, a rebuild is also triggered by the accumulated number of delivered frames */
            DWORD  stall_ms{ 10000 };                    /* No frame for 10 s -> reopen the reader */
            UINT32 seek_align_max{ 4096 };               /* Maximum number of frames dropped while aligning the start point */
            bool   nv12{ true };                         /* Decode output as NV12 (otherwise RGB32) */
            bool   loop_back_to_start{ false };          /* Loop back to the start point (false = back to frame 0) */
        };

        /* ==================== Compatibility shims (referenced by the old wallpaper.cpp) ==================== */
        struct Geo { UINT32 slot_count{ 0 }; };
        struct Slot {
            volatile LONG64 owner{ 0 };
            volatile LONG   frame_no{ 0 };
            volatile LONG   lap_index{ 0 };
        };
        static constexpr UINT32 SlotFree = 0, SlotWriting = 1, SlotReady = 2, SlotReading = 3;

        static inline LONG64 PackSlot(UINT32 uid, UINT32 st) { return (LONG64(uid) << 2) | LONG64(st); }
        static inline UINT32 SlotUidOf(LONG64 v) { return UINT32((v >> 2) & 0x3FFFFFFF); }
        static inline UINT32 SlotStateOf(LONG64 v) { return UINT32(v & 3); }
        static inline Slot* SlotAt(BYTE*, const Geo&, UINT32) { return nullptr; }

        struct Header {
            volatile LONG total_frames{ 0 };
            volatile LONG ready{ 0 }, ended{ 0 }, produced{ 0 }, starved{ 0 };
            volatile LONG lap_index{ 0 }, frame_no{ 0 };
        };
        static inline Header* HeaderAt(BYTE*) { return nullptr; }

        struct Channel {
            BYTE* view{ nullptr };
            Geo    geo{};
            UINT32 uid{ 0 };
            HANDLE event_req{ nullptr };     /* Set once per delivered frame (auto-reset) */
        };

        /* ============================ Frame interface ============================ */
        struct FrameView {
            bmp_32 bmp{};
            bool   valid{ false };
            UINT32 slot{ 0 };
            UINT64 frame_no{ 0 };
            UINT32 lap_index{ 0 };
        };

        enum class FrameStatus { NewFrame, NoFrame, Failed };
        enum class StartMode { Live, Cache, Failed };

        /* ============================ Logging ============================ */
        static void LogMp4(const wchar_t* const tag, const wchar_t* const fmt, ...) {
            static FILE* fp = nullptr;
            if (!fp) {
                //fopen_s(&fp, "D:\\debug.log", "w");
                if (!fp) return;
            }
            wchar_t msg[512] = {};
            va_list ap; va_start(ap, fmt);
            _vsnwprintf_s(msg, _TRUNCATE, fmt, ap);
            va_end(ap);

            SYSTEMTIME st{}; GetLocalTime(&st);
            fwprintf(fp, L"[%02u:%02u:%02u.%03u][%s] %s\n",
                st.wHour, st.wMinute, st.wSecond, st.wMilliseconds, tag, msg);
            fflush(fp);
        }

        /* ============================ Decoder ============================ */
        struct Decoder {
            Microsoft::WRL::ComPtr<IMFSourceReader> reader{};
            UINT32 width{ 0 }, height{ 0 };
            bool   opened{ false };
            bool   nv12{ true };
        };

        static bool InitMP4Decoder() {
            static bool inited = false;
            if (inited) return true;
            const HRESULT hr = CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED);
            if (FAILED(hr) && hr != RPC_E_CHANGED_MODE) return false;
            if (FAILED(MFStartup(MF_VERSION, MFSTARTUP_LITE))) return false;
            inited = true;
            return true;
        }

        static void Close(Decoder& dec) {
            dec.reader.Reset();
            dec.width = dec.height = 0;
            dec.opened = false;
        }

        static bool Open(Decoder& dec, const wchar_t* const path, const bool nv12 = true) {
            Close(dec);

            Microsoft::WRL::ComPtr<IMFAttributes> attrs;
            if (FAILED(MFCreateAttributes(&attrs, 1))) return false;
            attrs->SetUINT32(MF_SOURCE_READER_ENABLE_ADVANCED_VIDEO_PROCESSING, TRUE);

            Microsoft::WRL::ComPtr<IMFSourceReader> reader;
            if (FAILED(MFCreateSourceReaderFromURL(path, attrs.Get(), &reader))) return false;

            Microsoft::WRL::ComPtr<IMFMediaType> mt;
            if (FAILED(MFCreateMediaType(&mt))) return false;
            mt->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
            mt->SetGUID(MF_MT_SUBTYPE, nv12 ? MFVideoFormat_NV12 : MFVideoFormat_RGB32);
            if (FAILED(reader->SetCurrentMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, nullptr, mt.Get())))
                return false;

            Microsoft::WRL::ComPtr<IMFMediaType> cur;
            if (FAILED(reader->GetCurrentMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, &cur)))
                return false;

            UINT32 w = 0, h = 0;
            if (FAILED(MFGetAttributeSize(cur.Get(), MF_MT_FRAME_SIZE, &w, &h)) || !w || !h)
                return false;

            dec.reader = reader;
            dec.width = w;
            dec.height = h;
            dec.nv12 = nv12;
            dec.opened = true;
            return true;
        }

        static bool GetFrameRate(Decoder& dec, UINT32& num, UINT32& den) {
            Microsoft::WRL::ComPtr<IMFMediaType> cur;
            if (FAILED(dec.reader->GetCurrentMediaType((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM, &cur)))
                return false;
            if (FAILED(MFGetAttributeRatio(cur.Get(), MF_MT_FRAME_RATE, &num, &den)) || !num || !den)
                return false;
            if (num > 1000 || den > 1001) { num = 30; den = 1; }   /* Fallback for abnormal values */
            return true;
        }

        static inline LONGLONG FrameToHns(const UINT32 num, const UINT32 den, const UINT64 frame) {
            if (!num) return 0;
            return LONGLONG((frame * 10000000ull * den) / num);
        }

        static bool SeekHns(IMFSourceReader* const reader, const LONGLONG hns) {
            if (!reader) return false;
            PROPVARIANT pv{};
            pv.vt = VT_I8;
            pv.hVal.QuadPart = hns < 0 ? 0 : hns;
            return SUCCEEDED(reader->SetCurrentPosition(GUID_NULL, pv));
        }

        /* ============================ Pixel conversion ============================ */
        static inline uint8_t ClampU8(const int v) {
            if (v < 0) return 0;
            if (v > 255) return 255;
            return static_cast<uint8_t>(v);
        }

        static void Nv12RowToRgb32(const uint8_t* const y, const uint8_t* const uv,
            uint8_t* dst, const UINT32 w) {
            for (UINT32 x = 0; x < w; ++x) {
                const int yy = int(y[x]) - 16;
                const int uu = int(uv[(x & ~1u)]) - 128;
                const int vv = int(uv[(x & ~1u) + 1]) - 128;
                dst[0] = ClampU8((298 * yy + 516 * uu + 128) >> 8);
                dst[1] = ClampU8((298 * yy - 100 * uu - 208 * vv + 128) >> 8);
                dst[2] = ClampU8((298 * yy + 409 * vv + 128) >> 8);
                dst[3] = 255;
                dst += 4;
            }
        }

        static bool SampleToBmp(Decoder& dec, IMFSample* const sample, bmp_32& out) {
            Microsoft::WRL::ComPtr<IMFMediaBuffer> buffer;
            if (FAILED(sample->ConvertToContiguousBuffer(&buffer))) return false;

            if (out.width != dec.width || out.height != dec.height || !BmpFile::BMP_32::legal(out))
                if (!BmpFile::BMP_32::new_bmp(out, dec.width, dec.height)) return false;

            uint8_t* src = nullptr;
            LONG stride = LONG(dec.width * 4);
            Microsoft::WRL::ComPtr<IMF2DBuffer> buf_2d;
            bool two_d = false;
            if (SUCCEEDED(buffer->QueryInterface(IID_PPV_ARGS(buf_2d.GetAddressOf()))) &&
                SUCCEEDED(buf_2d->Lock2D(&src, &stride))) {
                two_d = true;
            }
            else if (FAILED(buffer->Lock(&src, nullptr, nullptr))) {
                return false;
            }

            if (stride == 0) { if (two_d) buf_2d->Unlock2D(); else buffer->Unlock(); return false; }

            const ptrdiff_t pitch = (stride < 0) ? -ptrdiff_t(stride) : ptrdiff_t(stride);
            const ptrdiff_t step = (stride < 0) ? -pitch : pitch;
            const uint8_t* top = (stride < 0) ? (src + pitch * (ptrdiff_t(dec.height) - 1)) : src;

            const size_t row = size_t(dec.width) * 4;
            uint8_t* dst = out.data.data();
            for (UINT32 y = 0; y < dec.height; ++y)
                memcpy(dst + size_t(dec.height - 1 - y) * row, top + ptrdiff_t(y) * step, row);

            if (two_d) buf_2d->Unlock2D(); else buffer->Unlock();
            return true;
        }

        static bool SampleToBmpNV12(Decoder& dec, IMFSample* const sample, bmp_32& out) {
            Microsoft::WRL::ComPtr<IMFMediaBuffer> buffer;
            if (FAILED(sample->ConvertToContiguousBuffer(&buffer))) return false;

            if (out.width != dec.width || out.height != dec.height || !BmpFile::BMP_32::legal(out))
                if (!BmpFile::BMP_32::new_bmp(out, dec.width, dec.height)) return false;

            uint8_t* src = nullptr;
            LONG stride = LONG(dec.width);
            Microsoft::WRL::ComPtr<IMF2DBuffer> buf_2d;
            bool two_d = false;
            if (SUCCEEDED(buffer->QueryInterface(IID_PPV_ARGS(buf_2d.GetAddressOf()))) &&
                SUCCEEDED(buf_2d->Lock2D(&src, &stride))) {
                two_d = true;
            }
            else if (FAILED(buffer->Lock(&src, nullptr, nullptr))) {
                return false;
            }
            if (stride <= 0) { if (two_d) buf_2d->Unlock2D(); else buffer->Unlock(); return false; }

            DWORD total = 0;
            size_t y_rows = dec.height;
            const size_t min_len = size_t(stride) * (dec.height + dec.height / 2);
            if (SUCCEEDED(buffer->GetCurrentLength(&total)) && size_t(total) >= min_len) {
                y_rows = size_t(total) / size_t(stride) - dec.height / 2;
                if (y_rows < dec.height) y_rows = dec.height;
            }

            const size_t row = size_t(dec.width) * 4;
            const size_t ys = size_t(stride);
            uint8_t* dst = out.data.data();
            for (UINT32 j = 0; j < dec.height; ++j) {
                const uint8_t* yrow = src + size_t(j) * ys;
                const uint8_t* uvrow = src + (y_rows + size_t(j >> 1)) * ys;
                Nv12RowToRgb32(yrow, uvrow, dst + size_t(dec.height - 1 - j) * row, dec.width);
            }

            if (two_d) buf_2d->Unlock2D(); else buffer->Unlock();
            return true;
        }

        /* ============================ Read one frame ============================ */
        enum class ReadResult { Frame, Skip, Eos, Fail };

        static ReadResult ReadNext(Decoder& dec, bmp_32& out, LONGLONG& pts) {
            pts = 0;
            DWORD flags = 0;
            Microsoft::WRL::ComPtr<IMFSample> sample;

            const HRESULT hr = dec.reader->ReadSample((DWORD)MF_SOURCE_READER_FIRST_VIDEO_STREAM,
                0, nullptr, &flags, &pts, &sample);
            if (FAILED(hr)) return ReadResult::Fail;
            if (flags & MF_SOURCE_READERF_ENDOFSTREAM) return ReadResult::Eos;
            if (!sample) return ReadResult::Skip;

            const bool ok = dec.nv12 ? SampleToBmpNV12(dec, sample.Get(), out)
                : SampleToBmp(dec, sample.Get(), out);
            return ok ? ReadResult::Frame : ReadResult::Fail;
        }

        /* ============================ Engine ============================ */
        struct Mp4Engine {
            Mp4Config cfg{};
            Channel   ch{};                     /* Compatibility shim: view/geo.slot_count/uid are always 0 */
            Decoder   dec{};
            bmp_32    frame{};                  /* Current frame (owned) */
            bmp_32    warm{};                   /* Pre-warmed frame used by rebuilds */
            bool      frame_ready{ false };
            bool      loop{ true };
            bool      ended{ false };

            UINT64    start_frame{ 0 };           /* Start point (frame number inside the lap) */
            UINT32    fps_num{ 30 }, fps_den{ 1 };
            UINT64    frame_in_lap{ 0 };          /* Sequence number of the next frame inside the current lap */
            UINT32    lap{ 0 };                   /* Lap index */

            UINT64    expected_frame{ 0 };        /* Compatibility: equals frame_in_lap */
            UINT32    expected_lap{ 0 };          /* Compatibility: equals lap */

            ULONGLONG next_frame_ms{ 0 };
            ULONGLONG last_watchdog_ms{ 0 };
            ULONGLONG last_rebuild_ms{ 0 };
            ULONGLONG last_progress_ms{ 0 };
            UINT64    frames_since_rebuild{ 0 };
            UINT32    pace_rem{ 0 };
            UINT32    rebuild_count{ 0 };

            wchar_t   video_path[MAX_PATH]{};
            wchar_t   cache_path[MAX_PATH]{};   /* Compatibility: the cache mechanism has been removed */
        };

        static bmp_32 ViewOf(bmp_32& src) {
            bmp_32 v{};
            v.width = src.width;
            v.height = src.height;
            v.data.ptr_data = src.data.ptr_data;
            v.data.ptr_size = src.data.ptr_size;
            return v;                           /* vec_data is empty -> non-owning view */
        }

        static UINT32 FrameIntervalMs(const Mp4Engine& eng) {
            const UINT32 num = eng.fps_num ? eng.fps_num : 30;
            const UINT32 den = eng.fps_den ? eng.fps_den : 1;
            const UINT32 v = UINT32((1000ull * den) / num);
            return v ? v : 1;
        }

        /* Exact pacing: integer milliseconds plus remainder carry, avoiding long-term drift with rates such as 29.97 */
        static void AdvancePace(Mp4Engine& eng, const ULONGLONG now) {
            const UINT32 num = eng.fps_num ? eng.fps_num : 30;
            const UINT32 den = eng.fps_den ? eng.fps_den : 1;
            const UINT64 step = 1000ull * den;

            eng.next_frame_ms += step / num;
            eng.pace_rem = UINT32((eng.pace_rem + step % num) % num);
            if (eng.pace_rem >= num) {
                eng.next_frame_ms += eng.pace_rem / num;
                eng.pace_rem %= num;
            }
            /* More than 2 frames behind: realign instead of catching up */
            const ULONGLONG late = ULONGLONG(FrameIntervalMs(eng)) * 2ull;
            if (eng.next_frame_ms + late < now) eng.next_frame_ms = now;
        }

        /* Start alignment: after the seek, drop frames whose PTS is earlier than the target time */
        static bool SeekAndAlign(Mp4Engine& eng) {
            const LONGLONG target = FrameToHns(eng.fps_num, eng.fps_den, eng.start_frame);
            if (!SeekHns(eng.dec.reader.Get(), target)) return false;

            const LONGLONG half = FrameToHns(eng.fps_num, eng.fps_den, 1) / 2;
            for (UINT32 i = 0; i < eng.cfg.seek_align_max; ++i) {
                LONGLONG pts = 0;
                const ReadResult r = ReadNext(eng.dec, eng.frame, pts);
                if (r == ReadResult::Frame) {
                    if (pts + half >= target) { eng.frame_ready = true; return true; }
                    continue;                        /* Start point not reached yet, drop it */
                }
                if (r == ReadResult::Skip) continue;
                break;
            }
            /* Upper limit reached: use the frame that has already been decoded */
            if (BmpFile::BMP_32::legal(eng.frame)) { eng.frame_ready = true; return true; }
            return false;
        }

        /* ---------- Option A: destroy and rebuild without interrupting the picture ---------- */
        static bool Rebuild(Mp4Engine& eng, const ULONGLONG now) {
            eng.last_rebuild_ms = now;
            eng.frames_since_rebuild = 0;

            Decoder nxt{};
            if (!Open(nxt, eng.video_path, eng.dec.nv12)) return false;

            const LONGLONG hns = FrameToHns(eng.fps_num, eng.fps_den, eng.frame_in_lap);
            if (!SeekHns(nxt.reader.Get(), hns)) { Close(nxt); return false; }

            /* Pre-warm: decode the first frame of the new reader into warm, so a cold start never lands after the swap */
            bool warmed = false;
            for (int i = 0; i < 4 && !warmed; ++i) {
                LONGLONG pts = 0;
                const ReadResult r = ReadNext(nxt, eng.warm, pts);
                if (r == ReadResult::Frame) warmed = true;
                else if (r == ReadResult::Skip) continue;
                else break;
            }
            if (!warmed) { Close(nxt); return false; }      /* On failure keep the old reader */

            std::swap(eng.dec.reader, nxt.reader);
            std::swap(eng.dec.width, nxt.width);
            std::swap(eng.dec.height, nxt.height);
            Close(nxt);                                    /* Release the old reader */

            /* warm -> frame (one 8 MB copy every few minutes, negligible) */
            if (BmpFile::BMP_32::legal(eng.frame) && eng.frame.data.ptr_data &&
                eng.warm.data.ptr_data &&
                eng.frame.width == eng.warm.width && eng.frame.height == eng.warm.height) {
                size_t bytes = size_t(eng.frame.width) * eng.frame.height * 4;
                if (bytes > eng.frame.data.ptr_size) bytes = eng.frame.data.ptr_size;
                memcpy(eng.frame.data.ptr_data, eng.warm.data.ptr_data, bytes);
                eng.frame_ready = true;
            }
            else {
                eng.frame_ready = false;                   /* Size changed: let the next frame be decoded naturally */
            }

            ++eng.rebuild_count;
            LogMp4(L"engine", L"rebuild #%u at frame=%llu lap=%u", eng.rebuild_count,
                eng.frame_in_lap, eng.lap);
            return true;
        }

        /* ---------- Stall self-healing: reopen and return to the current frame ---------- */
        static bool Recover(Mp4Engine& eng) {
            Decoder nxt{};
            if (!Open(nxt, eng.video_path, eng.dec.nv12)) return false;
            if (!SeekHns(nxt.reader.Get(), FrameToHns(eng.fps_num, eng.fps_den, eng.frame_in_lap))) {
                Close(nxt);
                return false;
            }
            std::swap(eng.dec.reader, nxt.reader);
            std::swap(eng.dec.width, nxt.width);
            std::swap(eng.dec.height, nxt.height);
            Close(nxt);
            eng.frame_ready = false;
            LogMp4(L"engine", L"recover at frame=%llu lap=%u", eng.frame_in_lap, eng.lap);
            return true;
        }

        /* ============================ Public interface ============================ */
        static StartMode Start(Mp4Engine& eng, const wchar_t* const path, const bool loop,
            const UINT64 start_frame = 0) {
            eng = Mp4Engine{};
            eng.loop = loop;
            eng.start_frame = start_frame;
            wcscpy_s(eng.video_path, path);

            if (!InitMP4Decoder()) {
                LogMp4(L"engine", L"MF init failed");
                return StartMode::Failed;
            }
            if (!Open(eng.dec, eng.video_path, eng.cfg.nv12)) {
                LogMp4(L"engine", L"open failed: %s", eng.video_path);
                return StartMode::Failed;
            }
            if (!GetFrameRate(eng.dec, eng.fps_num, eng.fps_den)) {
                eng.fps_num = 30;
                eng.fps_den = 1;
            }

            eng.ch.event_req = CreateEventW(nullptr, FALSE, FALSE, nullptr);

            if (!SeekAndAlign(eng)) {
                LogMp4(L"engine", L"start seek failed");
                Close(eng.dec);
                if (eng.ch.event_req) { CloseHandle(eng.ch.event_req); eng.ch.event_req = nullptr; }
                return StartMode::Failed;
            }

            const ULONGLONG now = GetTickCount64();
            eng.next_frame_ms = now;
            eng.last_watchdog_ms = now;
            eng.last_rebuild_ms = now;
            eng.last_progress_ms = now;

            LogMp4(L"engine", L"start %ux%u fps=%u/%u start=%llu loop=%d",
                eng.dec.width, eng.dec.height, eng.fps_num, eng.fps_den,
                eng.start_frame, loop ? 1 : 0);
            return StartMode::Live;
        }

        static void Stop(Mp4Engine& eng) {
            Close(eng.dec);
            if (BmpFile::BMP_32::legal(eng.frame)) BmpFile::BMP_32::discard(eng.frame);
            if (BmpFile::BMP_32::legal(eng.warm))  BmpFile::BMP_32::discard(eng.warm);
            if (eng.ch.event_req) { CloseHandle(eng.ch.event_req); eng.ch.event_req = nullptr; }
            eng.frame_ready = false;
        }

        static FrameStatus TakeFrame(Mp4Engine& eng, FrameView& out) {
            out = FrameView{};
            if (!eng.dec.opened) return FrameStatus::Failed;

            const ULONGLONG now = GetTickCount64();
            if (now < eng.next_frame_ms) return FrameStatus::NoFrame;

            if (!eng.frame_ready) {
                bool got = false;
                for (int guard = 0; guard < 3 && !got; ++guard) {
                    LONGLONG pts = 0;
                    const ReadResult r = ReadNext(eng.dec, eng.frame, pts);

                    if (r == ReadResult::Frame) { got = true; break; }
                    if (r == ReadResult::Skip)  continue;

                    if (r == ReadResult::Eos) {
                        if (!eng.loop) { eng.ended = true; return FrameStatus::NoFrame; }
                        const UINT64 back = eng.cfg.loop_back_to_start ? eng.start_frame : 0;
                        if (!SeekHns(eng.dec.reader.Get(),
                            FrameToHns(eng.fps_num, eng.fps_den, back)))
                            return FrameStatus::Failed;
                        eng.lap++;
                        eng.frame_in_lap = back;
                        eng.expected_lap = eng.lap;
                        eng.expected_frame = back;
                        eng.ended = false;
                        continue;                          /* Looping: keep fetching frames within the same call */
                    }
                    return FrameStatus::Failed;
                }
                if (!got) return FrameStatus::NoFrame;
            }

            eng.frame_ready = false;

            out.bmp = ViewOf(eng.frame);
            out.valid = true;
            out.frame_no = eng.frame_in_lap;
            out.lap_index = eng.lap;

            eng.expected_frame = ++eng.frame_in_lap;   /* Compatibility semantics: the next frame */
            eng.expected_lap = eng.lap;

            ++eng.frames_since_rebuild;
            eng.last_progress_ms = now;

            AdvancePace(eng, now);
            if (eng.ch.event_req) SetEvent(eng.ch.event_req);
            return FrameStatus::NewFrame;
        }

        static void ReleaseFrame(Mp4Engine& eng, FrameView& f) {
            (void)eng;
            f = FrameView{};                            /* A view, nothing to return */
        }

        static void Tick(Mp4Engine& eng, const ULONGLONG now) {
            if (!eng.dec.opened) return;

            /* 1) Stall self-healing */
            if (eng.last_progress_ms && now - eng.last_progress_ms > eng.cfg.stall_ms) {
                Recover(eng);
                eng.last_progress_ms = now;
                return;
            }

            /* 2) Periodic destroy-and-rebuild: caps peak memory */
            const bool by_frames = eng.cfg.rebuild_frames &&
                eng.frames_since_rebuild >= eng.cfg.rebuild_frames;
            const bool by_time = eng.cfg.rebuild_interval_ms &&
                now - eng.last_rebuild_ms >= eng.cfg.rebuild_interval_ms;
            if (by_frames || by_time) (void)Rebuild(eng, now);
        }

        /* ============================ Child process: removed ============================ */
        static bool IsChildProcess(const int argc, wchar_t** const argv) {
            (void)argc; (void)argv;
            return false;                               /* Single process: no more child processes are spawned */
        }

        static int RunChildProcess(const int argc, wchar_t** const argv) {
            (void)argc; (void)argv;
            return 0;
        }

        /* ============================ Cache: removed ============================ */
        struct CacheReader {
            struct { UINT32 width{ 0 }, height{ 0 }; } hdr{};
            bool Open(const wchar_t* const) { return false; }   /* Always fails -> the main program automatically uses Live mode */
            bool ReadFrame(bmp_32&) { return false; }
            UINT32 IntervalMs() const { return 33; }
            void Close() {}
        };

    } /* namespace MP4 */
} /* namespace File_Operator */

#endif /* FILE_MP4_H */
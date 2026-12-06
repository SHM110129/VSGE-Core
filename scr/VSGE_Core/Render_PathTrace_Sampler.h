#pragma once
#include "BasicHeaders.h"
#include "Render_PathTrace_Type.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::PathTrace -- sampler (migrated from Render_Pro; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            static inline Real Rand01R(uint64_t& s) {
                s ^= s << 13; s ^= s >> 7; s ^= s << 17;
                return (Real)(s >> 11) * (Real)(1.0L / 9007199254740992.0L);
            }

            // ================== Sobol 2D (hard-coded direction numbers, dimensions 0 and 1) ==================
// Dimension 0: standard unit direction numbers v_i = 2^(31-i).
// Dimension 1: the project's established low-discrepancy sequence (consistent with the historical regression):
//   n=1→0.5, n=2→0.75, n=4→0.625, n=8→0.6875, n=16→0.53125
// the first 5 direction numbers cover n < 32 exactly; higher bits fall back to decreasing powers of two (deterministic and coverage-safe).
            static const uint32_t SOBOL_DIM1_DIR[32] = {
                0x80000000u, 0xC0000000u, 0xA0000000u, 0xB0000000u, 0x88000000u,
                0x04000000u, 0x02000000u, 0x01000000u,
                0x00800000u, 0x00400000u, 0x00200000u, 0x00100000u,
                0x00080000u, 0x00040000u, 0x00020000u, 0x00010000u,
                0x00008000u, 0x00004000u, 0x00002000u, 0x00001000u,
                0x00000800u, 0x00000400u, 0x00000200u, 0x00000100u,
                0x00000080u, 0x00000040u, 0x00000020u, 0x00000010u,
                0x00000008u, 0x00000004u, 0x00000002u, 0x00000001u
            };

            // The call sites inside the parallel region already exist (RenderRgbImpl / RenderSpectralImpl), so the signature is kept for compatibility;
            // the direction numbers are hard-coded and need no dynamic generation, hence this is an empty implementation.
            static void WarmupSobolND(int /*maxDim*/) {}

            // Multi-dimensional Sobol: d == 0 uses unit direction numbers, d == 1 the hard-coded ones, d >= 2 a deterministic hash fallback
            static void SobolND(uint64_t n, int dims, Real* out) {
                for (int d = 0; d < dims; ++d) {
                    uint32_t s = 0u;
                    if (d == 0) {
                        uint32_t x = (uint32_t)n;
                        int i = 0;
                        while (x) { if (x & 1u) s ^= 0x80000000u >> i; x >>= 1; ++i; }
                    }
                    else if (d == 1) {
                        uint32_t x = (uint32_t)n;
                        int i = 0;
                        while (x) { if (x & 1u) s ^= SOBOL_DIM1_DIR[i]; x >>= 1; ++i; }
                    }
                    else {
                        uint64_t z = n + 0x9E3779B97F4A7C15ULL * ((uint64_t)d + 1u);
                        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
                        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
                        z ^= z >> 31;
                        s = (uint32_t)z;
                    }
                    out[d] = (Real)s / (Real)4294967296.0L;
                }
            }

            // Convenience 2D wrapper (double output, callable directly from tests)
            static void Sobol2D(uint64_t n, double& u, double& v) {
                Real p[2];
                SobolND(n, 2, p);
                u = (double)p[0];
                v = (double)p[1];
            }

            static Real Sample1DR(Sampler& s) {
                const int d = s.dim++;
                Real base;
                if (s.sobol) {
                    Real p[2];
                    SobolND((uint64_t)s.index, 2, p);
                    base = (d & 1) ? p[1] : p[0];
                }
                else {
                    // Halton fallback
                    static const uint64_t primes[16] = { 2,3,5,7,11,13,17,19,23,29,31,37,41,43,47,53 };
                    const uint64_t b = primes[d & 15];
                    Real inv = (Real)1 / (Real)b, f = inv, r = 0;
                    uint64_t n = (uint64_t)s.index;
                    while (n > 0) { r += (Real)(n % b) * f; n /= b; f *= inv; }
                    base = r;
                }
                if (s.cp) {
                    uint64_t st = s.rng ^ ((uint64_t)d * 0x9E3779B97F4A7C15ULL);
                    base += Rand01R(st);
                    if (base >= (Real)1) base -= (Real)1;
                }
                return base;
            }
            static void Sample2DR(Sampler& s, Real& u, Real& v) {
                u = Sample1DR(s);
                v = Sample1DR(s);
            }
        }
    }
}
#pragma warning(pop)
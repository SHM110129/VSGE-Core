#pragma once
#include "BasicHeaders.h"
#include "Render_PathTrace_Type.h"
#include "Render_PathTrace_Sampler.h"
#include "Render_PathTrace_Bvh.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::PathTrace -- shading (migrated from Render_Pro; the old library is frozen and this is the new source of truth).
// Covers: material lookup / BRDF / SSS / environment IBL / lights / emissive NEE / occlusion / FaceShadePro.
// The path tracing core (RadianceR / RadianceFromHitR / camera) lives in Render_PathTrace_Trace.h.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            // The old ProConfig moved into Config; only the function signature aliases remain here.
            namespace SD = Mathematics_and_Physics::SceneData;
            using ProConfig = Mathematics_and_Physics::Config::RenderPathTraceOpt;

            static void TriBarycentricR(const Tri& t, const Vec3R& p, Real& w0, Real& w1, Real& w2) {
                Vec3R v0 = Sub(t.v1, t.v0);
                Vec3R v1 = Sub(t.v2, t.v0);
                Vec3R v2 = Sub(p, t.v0);
                Real d00 = Dot(v0, v0), d01 = Dot(v0, v1), d11 = Dot(v1, v1);
                Real d20 = Dot(v2, v0), d21 = Dot(v2, v1);
                Real denom = d00 * d11 - d01 * d01;
                if (std::fabs(denom) < (Real)1e-14) { w0 = 1; w1 = 0; w2 = 0; return; }
                w1 = (d11 * d20 - d01 * d21) / denom;
                w2 = (d00 * d21 - d01 * d20) / denom;
                w0 = 1 - w1 - w2;
            }
            static void TriUVR(const Tri& t, Real w0, Real w1, Real w2, Real& u, Real& v) {
                u = w0 * (Real)t.uv[0].u + w1 * (Real)t.uv[1].u + w2 * (Real)t.uv[2].u;
                v = w0 * (Real)t.uv[0].v + w1 * (Real)t.uv[1].v + w2 * (Real)t.uv[2].v;
            }
            static void TriTBNR(const Tri& t, Vec3R& T, Vec3R& B, Vec3R& N) {
                SceneData::Vec3 dT, dB, dN;
                SceneData::ComputeTBN(t.uv[0], t.uv[1], t.uv[2],
                    FromR(Sub(t.v1, t.v0)), FromR(Sub(t.v2, t.v0)), dT, dB, dN);
                T = ToR(dT); B = ToR(dB); N = ToR(dN);
            }
            static bool TriSamplePatchR(const Tri& tri, int texIndex,
                Real w0, Real w1, Real w2, Real& u, Real& v, int& outTex) {
                double du = 0.0, dv = 0.0;
                int tex = -1;
                if (!Common::SampleTriPatchCommon(tri.patch, tri.patchCount, texIndex,
                    (double)w0, (double)w1, (double)w2, du, dv, tex))
                    return false;
                u = (Real)du; v = (Real)dv; outTex = tex;
                return true;
            }

            static void TriResolveUVR(const Tri& tri, int texIndex,
                Real w0, Real w1, Real w2, Real& u, Real& v, int& outTex) {
                SceneData::TexCoord uvTri[3] = { tri.uv[0], tri.uv[1], tri.uv[2] };
                double du = 0.0, dv = 0.0;
                int tex = -1;
                Common::ResolveTriPatchUVCommon(tri.patch, tri.patchCount, texIndex, uvTri,
                    (double)w0, (double)w1, (double)w2, du, dv, tex);
                u = (Real)du; v = (Real)dv; outTex = tex;
            }

            static Real TextureLodR(const SceneData::Scene& scene, const Tri& tri,
                int texIndex, Real t, Real pixelSolidAngle) {
                if (texIndex < 0 || texIndex >= (int)scene.textures.size()) return (Real)0;
                const SceneData::Texture2D& tex = scene.textures[texIndex];
                if (tri.area <= (Real)1e-20 || tri.uvArea <= (Real)1e-20 || tex.width <= 0 || tex.height <= 0)
                    return (Real)0;
                const Real texPerWorld = tri.uvArea * (Real)((double)tex.width * (double)tex.height) / tri.area;
                const Real texPerPixel = texPerWorld * t * t * pixelSolidAngle;
                const Real lod = (Real)0.5 * (Real)std::log2((double)std::max(texPerPixel, (Real)1));
                return std::min(lod, (Real)(SceneData::MipCount(tex) - 1));
            }

            static Real TriOpacityR(const SceneData::Scene& scene, const Tri& tri,
                Real w0, Real w1, Real w2, Real t, Real pixelSolidAngle) {
                Real alpha = tri.opacity;
                if (tri.opacityTex >= 0 && tri.opacityTex < (int)scene.textures.size()) {
                    Real u, v; int tex = tri.opacityTex;
                    TriResolveUVR(tri, tri.opacityTex, w0, w1, w2, u, v, tex);
                    if (tex >= 0 && tex < (int)scene.textures.size()) {
                        const SceneData::Texture2D& ttex = scene.textures[tex];
                        const Real lod = TextureLodR(scene, tri, tri.opacityTex, t, pixelSolidAngle);
                        double f;
                        if (ttex.channels >= 4) f = SceneData::SampleTextureTrilinearA(ttex, (double)u, (double)v, (double)lod);
                        else f = SceneData::SampleTextureTrilinearScalar(ttex, (double)u, (double)v, (double)lod);
                        alpha *= (Real)f;
                    }
                }
                return alpha;
            }

            // Tests whether the material is hair (Pro version; same semantics as Flash IsHairMaterial)
            static bool IsHairMaterialPro(const SceneData::HairAlphaCfg& cfg, int matId) {
                if (cfg.hairMaterialIds.empty()) return false;
                for (int id : cfg.hairMaterialIds)
                    if (id == -1 || id == matId) return true;
                return false;
            }

            // hairAlpha applied during transparent transmission: base TriOpacityR multiplied by the three hair factors.
            static Real TriOpacityHairR(const SceneData::Scene& scene, const Tri& tri,
                Real w0, Real w1, Real w2, Real t, Real pixelSolidAngle,
                const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ProConfig& cfg, const Vec3R& P, const Vec3R& N) {
                (void)cfg;   // faceCfg/faceData are passed separately, so cfg is no longer used in this function
                Real alpha = TriOpacityR(scene, tri, w0, w1, w2, t, pixelSolidAngle);
                if (faceCfg && faceData && alpha > (Real)0 && alpha < (Real)1) {
                    const SceneData::HairAlphaCfg& ha = faceCfg->hairAlpha;
                    if (ha.mode == SceneData::FaceFeatureMode::Procedural
                        && IsHairMaterialPro(ha, tri.materialId)) {
                        Real u, v;
                        TriUVR(tri, w0, w1, w2, u, v);
                        const Vec3R camPos = ToR(scene.camera.position);
                        const Vec3R rootW = ToR(faceData->hairRootWorld);
                        const double f = Mathematics_and_Physics::AnimInfo::HairAlphaFactor(
                            ha, FromR(N), FromR(P), FromR(camPos), FromR(rootW), (double)v);
                        alpha *= (Real)f;
                    }
                }
                return alpha;
            }

            static void ResolveShadingNormalR(const Tri& tri, const SceneData::Scene& scene,
                const Vec3R& geoN, Real w0, Real w1, Real w2, Real t, Real pixelSolidAngle, Vec3R& outN) {
                outN = geoN;
                if (tri.normalMode == 0) {
                    if (tri.normalId < 0 || tri.normalId >= (int)scene.textures.size()) return;
                    Real u, v; int tex = tri.normalId;
                    TriResolveUVR(tri, tri.normalId, w0, w1, w2, u, v, tex);
                    if (tex < 0 || tex >= (int)scene.textures.size()) return;
                    const Real lod = TextureLodR(scene, tri, tri.normalId, t, pixelSolidAngle);
                    Vec3R tn = ToR(SceneData::SampleNormalMapTrilinear(scene.textures[tex], (double)u, (double)v, (double)lod));
                    Vec3R T, B, Ng;
                    TriTBNR(tri, T, B, Ng);
                    if (Dot(Ng, geoN) < 0) Ng = NegR(Ng);
                    T = Normalize(Sub(T, Mul(geoN, Dot(T, geoN))));
                    B = Cross(geoN, T);
                    Vec3R perturbed = Normalize(Add(Add(Mul(T, tn.x), Mul(B, tn.y)), Mul(Ng, tn.z)));
                    outN = Normalize(Add(Mul(geoN, (Real)1 - tri.normalStrength), Mul(perturbed, tri.normalStrength)));
                }
                else if (tri.normalMode == 1) {
                    const Vec3R& dir = tri.normalDir;
                    Vec3R T, B, Ng;
                    TriTBNR(tri, T, B, Ng);
                    if (Dot(Ng, geoN) < 0) Ng = NegR(Ng);
                    T = Normalize(Sub(T, Mul(geoN, Dot(T, geoN))));
                    B = Cross(geoN, T);
                    Vec3R perturbed = Normalize(Add(Add(Mul(T, dir.x), Mul(B, dir.y)), Mul(Ng, dir.z)));
                    outN = Normalize(Add(Mul(geoN, (Real)1 - tri.normalStrength), Mul(perturbed, tri.normalStrength)));
                }
            }

            // ================== BRDF ==================
            static Vec3R SchlickFresnelR(const Vec3R& F0, Real cosT) {
                Real t = ClampR(cosT, (Real)0, (Real)1);
                Real p = std::pow((Real)1 - t, (Real)5);
                return Add(F0, Mul(Sub(Vec3R(1, 1, 1), F0), p));
            }
            static Real D_GgxR(Real NoH, Real alpha) {
                if (NoH <= 0) return 0;
                Real a2 = alpha * alpha;
                Real denom = NoH * NoH * (a2 - 1) + 1;
                denom = std::max(denom, (Real)1e-9);
                return a2 / (PI_R * denom * denom);
            }
            static Real G1_SmithR(Real NoX, Real alpha) {
                Real k = alpha * (Real)0.5;
                Real denom = NoX * ((Real)1 - k) + k;
                return NoX / std::max(denom, (Real)1e-9);
            }
            static Real G_SmithR(Real NoV, Real NoL, Real alpha) {
                return G1_SmithR(NoV, alpha) * G1_SmithR(NoL, alpha);
            }
            static Vec3R EvalBrdfR(const Vec3R& V, const Vec3R& N, const Vec3R& L,
                const Vec3R& albedo, Real rough, Real metal) {
                Real NoV = std::max(Dot(N, V), (Real)1e-6);
                Real NoL = std::max(Dot(N, L), (Real)1e-6);
                Vec3R H = Normalize(Add(V, L));
                Real NoH = std::max(Dot(N, H), (Real)0);
                Real VoH = std::max(Dot(V, H), (Real)0);
                Real alpha = std::max(rough * rough, (Real)1e-4);
                Vec3R F0 = Add(Mul(Vec3R(0.04, 0.04, 0.04), (Real)1 - metal), Mul(albedo, metal));
                Vec3R F = SchlickFresnelR(F0, VoH);
                Real D = D_GgxR(NoH, alpha);
                Real G = G_SmithR(NoV, NoL, alpha);
                Vec3R spec = Mul(F, D * G / std::max((Real)4 * NoV * NoL, (Real)1e-6));
                Vec3R kd = Mul(Sub(Vec3R(1, 1, 1), F), (Real)1 - metal);
                Vec3R diff = Mul(CmulR(albedo, kd), INV_PI_R);
                return Add(diff, spec);
            }

            // ================== SSS (single scattering plus dipole multiple scattering) ==================
            static Real SssTransmittance(Real thickness, Real scatter) {
                return std::exp(-(Real)3 * thickness / std::max(scatter, (Real)1e-3));
            }
            // Jensen dipole multiple scattering Rd (computed independently per RGB channel)
            static Vec3R DipoleDiffusionR(const Vec3R& sigmaSPrime, const Vec3R& sigmaA, Real dist) {
                const Real A = (Real)1.0;
                Real out[3];
                for (int ch = 0; ch < 3; ++ch) {
                    const Real ssp = std::max(VecAxisR(sigmaSPrime, ch), (Real)1e-6);
                    const Real sa = std::max(VecAxisR(sigmaA, ch), (Real)1e-9);
                    const Real stp = ssp + sa;
                    const Real alphaP = ssp / stp;
                    const Real str = std::sqrt((Real)3 * sa * stp);
                    const Real zr = (Real)1 / std::max(stp, (Real)1e-9);
                    const Real zv = zr * ((Real)1 + (Real)4 / (Real)3 * A);
                    const Real d2 = dist * dist;
                    const Real dr = std::sqrt(d2 + zr * zr);
                    const Real dv = std::sqrt(d2 + zv * zv);
                    const Real term1 = zr * (str + (Real)1 / std::max(dr, (Real)1e-9)) * std::exp(-str * dr) / std::max(dr * dr, (Real)1e-12);
                    const Real term2 = zv * (str + (Real)1 / std::max(dv, (Real)1e-9)) * std::exp(-str * dv) / std::max(dv * dv, (Real)1e-12);
                    out[ch] = alphaP / ((Real)4 * PI_R) * (term1 + term2);
                }
                return Vec3R(out[0], out[1], out[2]);
            }

            // ================== Environment / IBL / MIS ==================
            struct EnvData {
                int texId;
                Real intensity;
                SceneData::Texture2D prefiltered;
                SceneData::Texture2D irradiance;
                SceneData::Texture2D brdfLut;
                std::vector<double> colCdf;
                std::vector<std::vector<double>> rowCdf;
                std::vector<double> rowLum;
                double totalLum;
                bool ready;
                EnvData() : texId(-1), intensity(1), totalLum(0.0), ready(false) {}
            };

            static double ByteLum(const unsigned char* p, int ch) {
                const double r = p[0] / 255.0;
                const double g = (ch >= 2) ? p[1] / 255.0 : r;
                const double b = (ch >= 3) ? p[2] / 255.0 : r;
                return 0.2126 * r + 0.7152 * g + 0.0722 * b;
            }
            static void BuildEnvCdf(const SceneData::Texture2D& env, EnvData& d) {
                d.colCdf.assign(env.height, 0.0);
                d.rowCdf.assign(env.height, std::vector<double>(env.width, 0.0));
                d.rowLum.assign(env.height, 0.0);
                d.totalLum = 0.0;
                const int ch = env.channels;
                for (int y = 0; y < env.height; ++y) {
                    double acc = 0.0;
                    for (int x = 0; x < env.width; ++x) {
                        const unsigned char* p = &env.data[(size_t)(y * env.width + x) * ch];
                        acc += ByteLum(p, ch);
                        d.rowCdf[y][x] = acc;
                    }
                    d.rowLum[y] = acc;
                    d.totalLum += acc;
                    d.colCdf[y] = d.totalLum;
                }
                // Normalize
                if (d.totalLum > 0.0) {
                    for (int y = 0; y < env.height; ++y) {
                        d.colCdf[y] /= d.totalLum;
                        if (d.rowLum[y] > 0.0)
                            for (int x = 0; x < env.width; ++x)
                                d.rowCdf[y][x] /= d.rowLum[y];
                    }
                }
            }
            static int LowerBoundD(const std::vector<double>& arr, double v) {
                int lo = 0, hi = (int)arr.size() - 1;
                while (lo < hi) {
                    int mid = (lo + hi) / 2;
                    if (arr[mid] < v) lo = mid + 1; else hi = mid;
                }
                return lo;
            }
            static Vec3R DirFromUV(double u, double v) {
                const double phi = u * 2.0 * PI - PI;
                const double theta = v * PI;
                const double st = std::sin(theta);
                return Vec3R((Real)(std::cos(phi) * st), (Real)std::cos(theta), (Real)(std::sin(phi) * st));
            }
            static void UVFromDir(const Vec3R& dir, double& u, double& v) {
                SceneData::DirectionToEquirectUV(FromR(dir), u, v);
            }
            static Real EnvSolidAnglePdf(double sinTheta, int W, int H, double lum, double totalLum) {
                if (sinTheta < 1e-6 || totalLum <= 0.0) return 0;
                const double pdfUV = lum / totalLum;
                return (Real)(pdfUV * (double)(W * H) / (2.0 * PI * PI * sinTheta));
            }
            static bool SampleEnvNeeR(const SceneData::Scene& scene, const EnvData& env,
                Sampler& s, Vec3R& wi, Real& pdf, Vec3R& Li) {
                if (!env.ready || env.totalLum <= 0.0) return false;
                const SceneData::Texture2D& t = scene.textures[env.texId];
                const Real r1 = Sample1DR(s), r2 = Sample1DR(s);
                const int ry = LowerBoundD(env.colCdf, (double)r1);
                const int rx = LowerBoundD(env.rowCdf[ry], (double)r2);
                const double u = ((double)rx + 0.5) / (double)t.width;
                const double v = ((double)ry + 0.5) / (double)t.height;
                wi = DirFromUV(u, v);
                const double lum = ByteLum(&t.data[(size_t)(ry * t.width + rx) * t.channels], t.channels);
                const double sinTheta = std::sin(v * PI);
                pdf = EnvSolidAnglePdf(sinTheta, t.width, t.height, lum, env.totalLum);
                if (pdf <= 0) return false;
                Li = Mul(ToR(SceneData::SampleEnvironmentDir(t, FromR(wi))), env.intensity);
                return true;
            }
            static Real EnvPdfR(const SceneData::Scene& scene, const EnvData& env, const Vec3R& dir) {
                if (!env.ready || env.totalLum <= 0.0) return 0;
                const SceneData::Texture2D& t = scene.textures[env.texId];
                double u, v;
                UVFromDir(dir, u, v);
                const int rx = std::max(0, std::min(t.width - 1, (int)(u * t.width)));
                const int ry = std::max(0, std::min(t.height - 1, (int)(v * t.height)));
                const double lum = ByteLum(&t.data[(size_t)(ry * t.width + rx) * t.channels], t.channels);
                const double sinTheta = std::sin(v * PI);
                return EnvSolidAnglePdf(sinTheta, t.width, t.height, lum, env.totalLum);
            }
            static Vec3R EvalEnvR(const SceneData::Scene& scene, const EnvData& env, const Vec3R& dir) {
                if (!env.ready) return Vec3R(0, 0, 0);
                return Mul(ToR(SceneData::SampleEnvironmentDir(scene.textures[env.texId], FromR(dir))), env.intensity);
            }
            static Real PowerHeuristicR(Real pA, Real pB) {
                const Real a = pA * pA, b = pB * pB;
                const Real s = a + b;
                return (s > 0) ? (a / s) : (Real)0.5;
            }

            static void BuildBrdfLut(SceneData::Texture2D& lut, int size = 64) {
                lut.width = size; lut.height = size; lut.channels = 3;
                lut.data.assign((size_t)size * size * 3, 0);
                const int N = 256;
                for (int y = 0; y < size; ++y) {
                    const double rough = (double)y / (double)(size - 1);
                    for (int x = 0; x < size; ++x) {
                        const double NoV = std::max(1e-4, (double)x / (double)(size - 1));
                        const Vec3R V((Real)std::sqrt(std::max(0.0, 1.0 - NoV * NoV)), (Real)0, (Real)NoV);
                        double A = 0.0, B = 0.0;
                        for (int i = 0; i < N; ++i) {
                            Sampler s; s.rng = 0x9E3779B97F4A7C15ULL; s.index = i; s.dim = 0; s.sobol = false; s.cp = false;
                            const Real u1 = Sample1DR(s), u2 = Sample1DR(s);
                            const Real a = (Real)(rough * rough);
                            const Real phi = (Real)2 * PI_R * u1;
                            const Real cosT = std::sqrt(std::max((Real)0, ((Real)1 - u2) / ((Real)1 + (a * a - 1) * u2)));
                            const Real sinT = std::sqrt(std::max((Real)0, (Real)1 - cosT * cosT));
                            Vec3R h(std::cos(phi) * sinT, std::sin(phi) * sinT, cosT);
                            const Real VoH = std::max((Real)0, Dot(V, h));
                            Vec3R L = Sub(Mul(h, (Real)2 * VoH), V);
                            const Real NoL = L.z;
                            if (NoL > 0) {
                                const Real NoH = std::max(h.z, (Real)1e-9);
                                const Real G = G1_SmithR(NoV, a) * G1_SmithR(NoL, a);
                                const Real Gvis = G * VoH / std::max(NoH * NoV, (Real)1e-4);
                                const Real Fc = std::pow((Real)1 - VoH, (Real)5);
                                A += (double)(((Real)1 - Fc) * Gvis);
                                B += (double)(Fc * Gvis);
                            }
                        }
                        A /= N; B /= N;
                        unsigned char* p = &lut.data[(size_t)((y * size + x) * 3)];
                        p[0] = (unsigned char)(Clamp(A, 0.0, 1.0) * 255.0 + 0.5);
                        p[1] = (unsigned char)(Clamp(B, 0.0, 1.0) * 255.0 + 0.5);
                        p[2] = 0;
                    }
                }
            }
            static Vec3R PrefilterDirR(const SceneData::Texture2D& env, const Vec3R& N,
                Real rough, int samples, uint64_t seed) {
                Vec3R up = (std::fabs(N.y) < (Real)0.9) ? Vec3R(0, 1, 0) : Vec3R(1, 0, 0);
                Vec3R T = Normalize(Cross(up, N));
                Vec3R B = Cross(N, T);
                Vec3R acc(0, 0, 0);
                Real wsum = 0;
                Sampler s; s.rng = seed; s.dim = 0; s.sobol = false; s.cp = false;
                const Real a = rough * rough;
                for (int i = 0; i < samples; ++i) {
                    s.index = i; s.dim = 0;
                    const Real u1 = Sample1DR(s), u2 = Sample1DR(s);
                    const Real phi = (Real)2 * PI_R * u1;
                    const Real cosT = std::sqrt(std::max((Real)0, ((Real)1 - u2) / ((Real)1 + (a * a - 1) * u2)));
                    const Real sinT = std::sqrt(std::max((Real)0, (Real)1 - cosT * cosT));
                    Vec3R h = Normalize(Add(Add(Mul(T, std::cos(phi) * sinT), Mul(B, std::sin(phi) * sinT)), Mul(N, cosT)));
                    const Real NdH = std::max((Real)0, Dot(N, h));
                    Vec3R L = Normalize(Sub(Mul(h, (Real)2 * NdH), N));
                    const Real NdL = Dot(N, L);
                    if (NdL > 0) {
                        acc = Add(acc, Mul(ToR(SceneData::SampleEnvironmentDir(env, FromR(L))), NdL));
                        wsum += NdL;
                    }
                }
                return (wsum > 0) ? Mul(acc, (Real)1 / wsum) : Vec3R(0, 0, 0);
            }
            static void BuildEnvPrefilter(const SceneData::Texture2D& src, SceneData::Texture2D& dst,
                int levels = 5, int samples = 128) {
                dst = src;
                dst.mips.clear();
                const int baseW = src.width, baseH = src.height;
                if (baseW <= 0 || baseH <= 0 || levels <= 1) return;
                for (int l = 1; l < levels; ++l) {
                    const Real rough = (Real)l / (Real)(levels - 1);
                    const int mw = std::max(1, baseW >> l);
                    const int mh = std::max(1, baseH >> l);
                    SceneData::MipLevel mip;
                    mip.width = mw; mip.height = mh;
                    mip.data.assign((size_t)mw * mh * 3, 0);
                    for (int y = 0; y < mh; ++y)
                        for (int x = 0; x < mw; ++x) {
                            const double u = ((double)x + 0.5) / (double)mw;
                            const double v = ((double)y + 0.5) / (double)mh;
                            const double phi = u * 2.0 * PI - PI;
                            const double theta = v * PI;
                            const double st = std::sin(theta);
                            Vec3R N((Real)(std::cos(phi) * st), (Real)std::cos(theta), (Real)(std::sin(phi) * st));
                            Vec3R c = PrefilterDirR(src, N, rough, samples, 0x123456789ABCDEFULL + (uint64_t)y * mw + x);
                            unsigned char* p = &mip.data[(size_t)((y * mw + x) * 3)];
                            p[0] = (unsigned char)(Clamp((double)c.x, 0.0, 1.0) * 255.0 + 0.5);
                            p[1] = (unsigned char)(Clamp((double)c.y, 0.0, 1.0) * 255.0 + 0.5);
                            p[2] = (unsigned char)(Clamp((double)c.z, 0.0, 1.0) * 255.0 + 0.5);
                        }
                    dst.mips.push_back(std::move(mip));
                }
            }
            static void BuildEnvIrradiance(const SceneData::Texture2D& src, SceneData::Texture2D& dst,
                int w, int h, int nPhi = 64, int nTheta = 32) {
                dst.width = w; dst.height = h; dst.channels = 3;
                dst.data.assign((size_t)w * h * 3, 0);
                const double dPhi = 2.0 * PI / nPhi;
                const double dTheta = 0.5 * PI / nTheta;
                for (int y = 0; y < h; ++y)
                    for (int x = 0; x < w; ++x) {
                        const double u = ((double)x + 0.5) / w;
                        const double v = ((double)y + 0.5) / h;
                        const double phiN = u * 2.0 * PI - PI;
                        const double thetaN = v * PI;
                        const double st = std::sin(thetaN);
                        Vec3R N((Real)(std::cos(phiN) * st), (Real)std::cos(thetaN), (Real)(std::sin(phiN) * st));
                        Vec3R up = (std::fabs(N.y) < (Real)0.9) ? Vec3R(0, 1, 0) : Vec3R(1, 0, 0);
                        Vec3R T = Normalize(Cross(up, N));
                        Vec3R B = Cross(N, T);
                        Vec3R acc(0, 0, 0);
                        Real nr = 0;
                        for (int j = 0; j < nTheta; ++j) {
                            const double theta = ((double)j + 0.5) * dTheta;
                            const Real sp = (Real)std::sin(theta), cp = (Real)std::cos(theta);
                            for (int i = 0; i < nPhi; ++i) {
                                const double phi = ((double)i + 0.5) * dPhi;
                                const Real sp2 = (Real)std::sin(phi), cp2 = (Real)std::cos(phi);
                                Vec3R dir = Normalize(Add(Add(Mul(T, sp * cp2), Mul(N, cp)), Mul(B, sp * sp2)));
                                acc = Add(acc, Mul(ToR(SceneData::SampleEnvironmentDir(src, FromR(dir))), cp * sp));
                                nr += 1;
                            }
                        }
                        acc = Mul(acc, PI_R / nr);
                        unsigned char* p = &dst.data[(size_t)(y * w + x) * 3];
                        p[0] = (unsigned char)(Clamp((double)acc.x, 0.0, 1.0) * 255.0 + 0.5);
                        p[1] = (unsigned char)(Clamp((double)acc.y, 0.0, 1.0) * 255.0 + 0.5);
                        p[2] = (unsigned char)(Clamp((double)acc.z, 0.0, 1.0) * 255.0 + 0.5);
                    }
            }
            static Vec3R SampleEnvPrefilteredR(const SceneData::Texture2D& env, const Vec3R& dir, Real rough) {
                if (env.width <= 0 || env.height <= 0) return Vec3R(0, 0, 0);
                const int levels = (int)env.mips.size() + 1;
                const Real lod = ClampR(rough, (Real)0, (Real)1) * (Real)(levels - 1);
                double u, v;
                UVFromDir(dir, u, v);
                return ToR(SceneData::SampleTextureTrilinear(env, u, v, (double)lod));
            }
            static void BuildEnvData(const SceneData::Scene& scene, const ProConfig& cfg, EnvData& env) {
                env = EnvData();
                if (scene.environmentTex < 0 || scene.environmentTex >= (int)scene.textures.size()) return;
                env.texId = scene.environmentTex;
                env.intensity = (Real)scene.environmentIntensity;
                const SceneData::Texture2D& src = scene.textures[env.texId];
                if (src.width <= 0 || src.height <= 0) return;
                BuildEnvCdf(src, env);
                BuildEnvPrefilter(src, env.prefiltered, cfg.env.prefilterLevels, cfg.env.prefilterSamples);
                BuildEnvIrradiance(src, env.irradiance, cfg.env.irradianceW, cfg.env.irradianceH);
                BuildBrdfLut(env.brdfLut, cfg.env.brdfLutSize);
                env.ready = true;
            }

            // ================== Lights / emission ==================
            static Real LuminanceR(const Vec3R& c) {
                return (Real)(0.2126 * (double)c.x + 0.7152 * (double)c.y + 0.0722 * (double)c.z);
            }
            static Vec3R SampleLightR(const SceneData::Light& L, const Vec3R& P, Vec3R& wi, Real& dist, Real& pdf) {
                SceneData::Vec3 wiD; double dD;
                SceneData::Vec3 LiD;
                if (!Common::SampleLightPhysical(L, FromR(P), wiD, dD, LiD)) {
                    wi = Vec3R(0, 0, 1); dist = (Real)1e30; pdf = (Real)1;
                    return Vec3R(0, 0, 0);
                }
                wi = ToR(wiD);
                dist = (Real)dD;
                pdf = (Real)1;
                return ToR(LiD);
            }
            static void BuildEmissiveCdfR(const std::vector<Tri>& tris, std::vector<EmissiveTri>& emissives,
                std::vector<double>& cdf, Real& totalArea) {
                emissives.clear(); cdf.clear(); totalArea = 0;
                for (int i = 0; i < (int)tris.size(); ++i) {
                    if (LuminanceR(tris[i].emissive) > (Real)1e-8 && tris[i].area > (Real)1e-12) {
                        totalArea += tris[i].area;
                        EmissiveTri e; e.triId = i; e.area = tris[i].area;
                        emissives.push_back(e);
                        cdf.push_back((double)totalArea);
                    }
                }
            }
            static int PickCdfD(const std::vector<double>& cdf, double r) {
                int lo = 0, hi = (int)cdf.size() - 1;
                while (lo < hi) {
                    int mid = (lo + hi) / 2;
                    if (cdf[mid] < r) lo = mid + 1; else hi = mid;
                }
                return lo;
            }
            static Vec3R SamplePointOnTriangleR(const Tri& t, Sampler& s) {
                Real u1, u2;
                Sample2DR(s, u1, u2);
                Real r1 = std::sqrt(u1);
                Real w0 = 1 - r1, w1 = r1 * (1 - u2), w2 = r1 * u2;
                return Add(Add(Mul(t.v0, w0), Mul(t.v1, w1)), Mul(t.v2, w2));
            }
            static Vec3R CosineSampleHemisphereR(const Vec3R& n, Sampler& s) {
                Real u1, u2;
                Sample2DR(s, u1, u2);
                Real r = std::sqrt(u1);
                Real phi = (Real)2 * PI_R * u2;
                Real x = r * std::cos(phi);
                Real y = r * std::sin(phi);
                Real z = std::sqrt(std::max((Real)0, (Real)1 - u1));
                Vec3R helper = (std::fabs(n.x) > (Real)0.9) ? Vec3R(0, 1, 0) : Vec3R(1, 0, 0);
                Vec3R tangent = Normalize(Cross(helper, n));
                Vec3R bitangent = Cross(n, tangent);
                return Normalize(Add(Add(Mul(tangent, x), Mul(bitangent, y)), Mul(n, z)));
            }

            // ================== Occluded (transparent transmission) ==================
            static bool OccludedR(const SceneData::Scene& scene, const Ray& ray,
                const std::vector<Tri>& tris, const std::vector<BVHNode>& nodes, const std::vector<int>& order,
                const std::vector<BVHNode>& primNodes, const std::vector<int>& primOrder,
                Real pixelSolidAngle, const SD::FaceConfig* faceCfg, const SD::FaceRenderData* faceData,
                const ProConfig& cfg) {
                Ray rr = ray;
                for (;;) {
                    Hit h;
                    bool any = IntersectBVHR(rr, tris, nodes, order, h);
                    if (IntersectPrimBVHR(rr, scene, rr.time, primNodes, primOrder, h)) any = true;
                    if (!any) return false;
                    if (h.type != 0) return true;
                    const Tri& tri = tris[h.idx];
                    Real w0, w1, w2;
                    TriBarycentricR(tri, h.p, w0, w1, w2);
                    Real alpha = TriOpacityHairR(scene, tri, w0, w1, w2, h.t, pixelSolidAngle,
                        faceCfg, faceData, cfg, h.p, h.n);
                    if (alpha >= (Real)0.5) return true;
                    rr.tMin = h.t + (Real)1e-4;
                }
            }

            // Three face switches (Pro version): same semantics as Flash FaceShade, returning the highlight strength inside the iris.
            static void FaceShadePro(const SceneData::FaceConfig& cfg, const SceneData::EyeBallRecord& eye,
                const SceneData::Vec3& pLocal, const SceneData::FaceRuntimeParams& rt,
                double& highlight, double& irisMask) {
                Common::FaceShade(cfg, eye, pLocal, rt, highlight, irisMask);
            }
        }
    }
}
#pragma warning(pop)
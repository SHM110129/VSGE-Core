#pragma once
#include "Mathematics_and_Physics.h"
#include "File_BMP.h"
#pragma warning(push)
#pragma warning(disable: 4505)

namespace Mathematics_and_Physics {
    namespace SceneData {
        using Vec3 = Vector3<double>;
        using Vec3f = Vector3<float>;
        using Mat4 = Matrix44<double>;

        struct Int3 {
            int a, b, c;
            Int3() : a(0), b(0), c(0) {}
            Int3(int a_, int b_, int c_) : a(a_), b(b_), c(c_) {}
        };

        static inline Vec3 CMul(const Vec3& a, const Vec3& b) {
            return Vec3(a.x * b.x, a.y * b.y, a.z * b.z);
        }
        static inline Vec3 Neg(const Vec3& v) {
            return Vec3(-v.x, -v.y, -v.z);
        }
        static inline Vec3 MinV(const Vec3& a, const Vec3& b) {
            return Vec3(std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z));
        }
        static inline Vec3 MaxV(const Vec3& a, const Vec3& b) {
            return Vec3(std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z));
        }
        static inline double Deg2Rad(double d) {
            return d * 3.14159265358979323846 / 180.0;
        }
        // Applies the position/rotation/scale transform (intrinsic XYZ: Z, then Y, then X, consistent with Sim::QuatToEulerXYZ)
// Soft-body vertices are already in world coordinates and the transform defaults to identity, so the call leaves them untouched;
// rigid-body vertices are in local coordinates and need this transform to reach world space.
        static Vec3 TransformPoint(const Vec3& p, const Vec3& position,
            const Vec3& rotation, const Vec3& scale) {
            Vec3 v(p.x * scale.x, p.y * scale.y, p.z * scale.z);
            const double cx = std::cos(rotation.x), sx = std::sin(rotation.x);
            const double cy = std::cos(rotation.y), sy = std::sin(rotation.y);
            const double cz = std::cos(rotation.z), sz = std::sin(rotation.z);
            // Around Z (yaw)
            const double x1 = v.x * cz - v.y * sz;
            const double y1 = v.x * sz + v.y * cz;
            // Around Y (pitch)
            const double x2 = x1 * cy + v.z * sy;
            const double z2 = -x1 * sy + v.z * cy;
            // Around X (roll)
            const double y3 = y1 * cx - z2 * sx;
            const double z3 = y1 * sx + z2 * cx;
            return Vec3(x2 + position.x, y3 + position.y, z3 + position.z);
        }
        static Vec3 TransformRigidPoint(const Vec3& p, const Vec3& position,
            const Vec3& rotation, const Vec3& scale, const Vec3& comLocal) {
            return TransformPoint(Sub(p, comLocal), position, rotation, scale);
        }
        // Transforms a point with a 4x4 column-major matrix (consistent with Mathematics_and_Physics::Mul(Matrix44, Point3)),
// including the perspective divide. Instance::transform is exactly this function applied to source world coordinates.
        static Vec3 TransformPointM(const Mat4& m, const Vec3& p) {
            const double w = m.v[3] * p.x + m.v[7] * p.y + m.v[11] * p.z + m.v[15];
            const double x = m.v[0] * p.x + m.v[4] * p.y + m.v[8] * p.z + m.v[12];
            const double y = m.v[1] * p.x + m.v[5] * p.y + m.v[9] * p.z + m.v[13];
            const double z = m.v[2] * p.x + m.v[6] * p.y + m.v[10] * p.z + m.v[14];
            const double iw = (std::fabs(w) > 1e-12) ? 1.0 / w : 1.0;
            return Vec3(x * iw, y * iw, z * iw);
        }
        struct TexCoord {
            double u, v;
            TexCoord() : u(0.0), v(0.0) {}
            TexCoord(double u_, double v_) : u(u_), v(v_) {}
        };

        enum class TexChannels { RGB8 = 3, RGBA8 = 4 };

        struct MipLevel {
            std::vector<unsigned char> data;
            int width, height;
            MipLevel() : width(0), height(0) {}
        };

        struct Texture2D {
            std::vector<unsigned char> data;
            int width, height;
            int channels;
            std::vector<MipLevel> mips;
            Texture2D() : width(0), height(0), channels(3) {}
        };

        struct TriPatchBinding {
            int triIndex;
            int atlasTexId;
            int textureId;
            TexCoord uv[3];
            int cornerOfVertex[3];
            TriPatchBinding()
                : triIndex(-1), atlasTexId(-1), textureId(-1) {
                uv[0] = uv[1] = uv[2] = TexCoord(0.0, 0.0);
                cornerOfVertex[0] = 0; cornerOfVertex[1] = 1; cornerOfVertex[2] = 2;
            }
        };
        
        // Transparency mode (an explicit field wins; EffectiveTransparency provides the legacy-field inference)
        enum class TransparencyMode { Opaque = 0, Cutout = 1, Blend = 2 };

        struct Material {
            Vec3 albedo;
            double roughness;
            double metallic;
            double ao;
            Vec3 emissive;
            double opacity;

            int albedoTex;
            int roughnessTex;
            int metallicTex;
            int aoTex;
            int emissiveTex;
            int opacityTex;
            TransparencyMode transparency;   // Opaque/Cutout/Blend; defaults to Opaque

            int normalTex;
            Vec3 normalDir;
            double normalStrength;

            // ---- Subsurface scattering (Pro P6) ----
            double subsurface;          // 0..1 subsurface weight; 0 = disabled
            Vec3 subsurfaceColor;       // Scattering albedo tint
            double scatterDistance;     // Mean free path (world units)
            int thicknessTex;           // Thickness texture (-1 = none)
            Vec3 sigmaA;                // Absorption coefficient (per RGB channel, 1/world unit)
            Vec3 sigmaSPrime;           // Reduced scattering coefficient (per RGB channel, 1/world unit)

            Material()
                : albedo(0.8, 0.8, 0.8), roughness(0.5), metallic(0.0), ao(1.0),
                emissive(0.0, 0.0, 0.0), opacity(1.0),
                albedoTex(-1), roughnessTex(-1), metallicTex(-1), aoTex(-1),
                emissiveTex(-1), opacityTex(-1),
                normalTex(-1), normalDir(0.0, 0.0, 0.0), normalStrength(1.0),
                subsurface(0.0), subsurfaceColor(1.0, 1.0, 1.0),
                scatterDistance(0.05), thicknessTex(-1),
                sigmaA(0.02, 0.07, 0.20), sigmaSPrime(0.60, 0.40, 0.25) {
            }
        };

        enum class NormalMode { Texture, UniformDir, Compute };

        static inline NormalMode NormalSourceMode(const Material& m) {
            if (m.normalTex >= 0) return NormalMode::Texture;
            const double e = 1e-12;
            if (std::fabs(m.normalDir.x) > e || std::fabs(m.normalDir.y) > e || std::fabs(m.normalDir.z) > e)
                return NormalMode::UniformDir;
            return NormalMode::Compute;
        }

        // Legacy-field inference: an explicit transparency wins; otherwise it is inferred from opacityTex/opacity
        static inline TransparencyMode EffectiveTransparency(const Material& m) {
            if (m.transparency != TransparencyMode::Opaque) return m.transparency;
            if (m.opacityTex >= 0) return TransparencyMode::Cutout;
            if (m.opacity < 1.0 - 1e-6) return TransparencyMode::Blend;
            return TransparencyMode::Opaque;
        }

        struct Light {
            enum Type { Point = 0, Directional = 1, Spot = 2 };
            Type type;
            Vec3 position;
            Vec3 direction;
            Vec3 color;
            double intensity;
            double cutoff;
            double spotExponent;
            Light()
                : type(Point), position(0.0, 5.0, 0.0), direction(0.0, -1.0, 0.0),
                color(1.0, 1.0, 1.0), intensity(1.0), cutoff(60.0), spotExponent(16.0) {
            }
        };

        struct Camera {
            Vec3 position;
            Vec3 forward;
            Vec3 up;
            double fov;
            double aspect;
            double nearPlane;
            double farPlane;
            Camera()
                : position(0.0, 1.0, 5.0), forward(0.0, 0.0, -1.0), up(0.0, 1.0, 0.0),
                fov(60.0), aspect(16.0 / 9.0), nearPlane(0.01), farPlane(1000.0) {
            }
        };

        struct StaticMesh {
            std::vector<Vec3> vertices;
            std::vector<Int3> indices;
            std::vector<TexCoord> uvs;
            std::vector<TriPatchBinding> patches;
            std::vector<TexCoord> lightmapUvs;   // Lightmap UVs (optional; when empty the bake is skipped)
            int materialId;
            StaticMesh() : materialId(0) {}
        };

        struct ConvexProxy {
            std::vector<Vec3> verts;
            std::vector<Int3> tris;
        };

        struct DynamicObject {
            std::vector<Vec3> vertices;
            std::vector<Vec3> normals;        // Vertex normals (optional; empty = the renderer falls back to flat face normals)
            std::vector<Vec3> prevVertices;   // Motion blur: positions from the previous state (empty = no blur)
            std::vector<Vec3> velocities;
            std::vector<double> invMass;
            std::vector<double> radius;
            std::vector<Int3> indices;
            std::vector<TexCoord> uvs;
            std::vector<TriPatchBinding> patches;
            int materialId;
            bool rigid;                  // true = rigid body (takes no part in PBD deformation, only contact response)
            ConvexProxy collisionProxy;  // Empty = fall back to the original mesh
            Vec3 comLocal;               // Rigid-body local center of mass (written by Sim; always 0 for soft bodies)
            Vec3 torque;                 // External torque on the rigid body (world coordinates; read by Sim every frame)
            Vec3 position;
            Vec3 rotation;
            Vec3 scale;
            DynamicObject()
                : materialId(0), rigid(false),
                comLocal(0.0, 0.0, 0.0),
                torque(0.0, 0.0, 0.0),
                position(0.0, 0.0, 0.0),
                rotation(0.0, 0.0, 0.0), scale(1.0, 1.0, 1.0) {
            }
        };

        struct ScenePoint {
            Vec3 position;
            Vec3 prevPosition;   // Motion blur (empty or unchanged position = no blur)
            Vec3 color;
            float radius;
            int materialId;
            ScenePoint() : position(0, 0, 0), prevPosition(0, 0, 0), color(1, 1, 1),
                radius(0.05f), materialId(-1) {
            }
        };

        struct SceneLine {
            Vec3 a, b;
            Vec3 prevA, prevB;   // Motion blur
            Vec3 color;
            float radius;
            int materialId;
            SceneLine() : a(0, 0, 0), b(0, 0, 1), prevA(0, 0, 0), prevB(0, 0, 1),
                color(1, 1, 1), radius(0.02f), materialId(-1) {
            }
        };

        // Instances (reused by the render layer, independent entities for the collision layer); sourceKind: 0 = staticMeshes, 1 = dynamicObjects
        struct Instance {
            int sourceKind;
            int sourceId;
            Mat4 transform;
            int materialOverride;   // -1 = use the source material
            Instance() : sourceKind(0), sourceId(0), materialOverride(-1) {}
        };
        // Range loading (runtime subset selection: every asset is already preloaded, this only decides what takes part in the current frame)
        struct RangeLoadCfg {
            bool enabled;
            Vec3 center;
            double radius;
            double hysteresis;
            RangeLoadCfg() : enabled(false), center(0, 0, 0), radius(1e30), hysteresis(0.0) {}
        };

        struct Scene {
            std::vector<StaticMesh> staticMeshes;
            std::vector<DynamicObject> dynamicObjects;
            std::vector<Material> materials;
            std::vector<Light> lights;
            Camera camera;
            Vec3 ambient;
            std::vector<ScenePoint> points;
            std::vector<SceneLine> lines;
            std::vector<Texture2D> textures;
            int environmentTex;
            double environmentIntensity;
            std::vector<Instance> instances;
            RangeLoadCfg rangeLoad;
            bool preloaded;   // Becomes true once Preload() has completed
            Scene() : ambient(0.05, 0.05, 0.05),
                environmentTex(-1), environmentIntensity(1.0),
                preloaded(false) {
            }
        };

        // ---- Texture loading / sampling ----
        static int LoadTexture(Scene& scene, const char* path) {
            File_Operator::BmpFile::bmp_24 bmp;
            if (!File_Operator::BmpFile::BMP_24::inA(bmp, path)) return -1;
            int W = (int)bmp.width, H = (int)bmp.height;
            int line = (int)File_Operator::BmpFile::BMP_24::get_linebyte(W);
            Texture2D tex;
            tex.width = W; tex.height = H; tex.channels = 3;
            tex.data.resize((size_t)W * H * 3);
            const unsigned char* src = bmp.data.data();
            for (int y = 0; y < H; ++y) {
                const unsigned char* row = src + (size_t)y * line;
                unsigned char* dst = &tex.data[(size_t)(H - 1 - y) * W * 3];
                for (int x = 0; x < W; ++x) {
                    dst[x * 3 + 0] = row[x * 3 + 2];
                    dst[x * 3 + 1] = row[x * 3 + 1];
                    dst[x * 3 + 2] = row[x * 3 + 0];
                }
            }
            scene.textures.push_back(std::move(tex));
            return (int)scene.textures.size() - 1;
        }

        static Vec3 SampleTextureNearest(const Texture2D& t, double u, double v) {
            if (t.width <= 0 || t.height <= 0) return Vec3(1.0, 1.0, 1.0);
            const int stride = (t.channels >= 3) ? t.channels : 3;
            u -= std::floor(u); v -= std::floor(v);
            int x = std::max(0, std::min(t.width - 1, (int)(u * t.width)));
            int y = std::max(0, std::min(t.height - 1, (int)(v * t.height)));
            const unsigned char* p = &t.data[(size_t)((y * t.width + x) * stride)];
            return Vec3(p[0] / 255.0, p[1] / 255.0, p[2] / 255.0);
        }
        static double SampleTextureNearestScalar(const Texture2D& t, double u, double v) {
            return SampleTextureNearest(t, u, v).x;
        }
        static Vec3 SampleNormalMap(const Texture2D& t, double u, double v) {
            if (t.width <= 0 || t.height <= 0) return Vec3(0.0, 0.0, 1.0);
            const int stride = (t.channels >= 3) ? t.channels : 3;
            u -= std::floor(u); v -= std::floor(v);
            int x = std::max(0, std::min(t.width - 1, (int)(u * t.width)));
            int y = std::max(0, std::min(t.height - 1, (int)(v * t.height)));
            const unsigned char* p = &t.data[(size_t)((y * t.width + x) * stride)];
            return Vec3(p[0] / 127.5 - 1.0, p[1] / 127.5 - 1.0, p[2] / 127.5 - 1.0);
        }
        static double SampleTextureNearestA(const Texture2D& t, double u, double v) {
            if (t.width <= 0 || t.height <= 0 || t.channels < 4) return 1.0;
            u -= std::floor(u); v -= std::floor(v);
            int x = std::max(0, std::min(t.width - 1, (int)(u * t.width)));
            int y = std::max(0, std::min(t.height - 1, (int)(v * t.height)));
            const unsigned char* p = &t.data[(size_t)((y * t.width + x) * t.channels)];
            return p[3] / 255.0;
        }

        // ---- Mipmap / bilinear / trilinear ----
        static void BuildMips(Texture2D& t, int maxLevels = 0) {
            t.mips.clear();
            if (t.width <= 0 || t.height <= 0 || t.channels <= 0) return;
            int w = t.width, h = t.height;
            const int ch = t.channels;
            int level = 1;
            while ((w > 1 || h > 1) && (maxLevels <= 0 || level <= maxLevels)) {
                const int nw = std::max(1, w / 2);
                const int nh = std::max(1, h / 2);
                MipLevel m;
                m.width = nw; m.height = nh;
                m.data.resize((size_t)nw * nh * ch);
                for (int y = 0; y < nh; ++y)
                    for (int x = 0; x < nw; ++x) {
                        const int x0 = x * 2, y0 = y * 2;
                        const int x1 = std::min(w - 1, x0 + 1), y1 = std::min(h - 1, y0 + 1);
                        const int n = (x1 - x0 + 1) * (y1 - y0 + 1);
                        for (int c = 0; c < ch; ++c) {
                            int sum = 0;
                            for (int sy = y0; sy <= y1; ++sy)
                                for (int sx = x0; sx <= x1; ++sx)
                                    sum += (int)t.data[(size_t)(sy * w + sx) * ch + c];
                            m.data[(size_t)(y * nw + x) * ch + c] = (unsigned char)((sum + n / 2) / n);
                        }
                    }
                t.mips.push_back(std::move(m));
                w = nw; h = nh; ++level;
            }
        }
        static int MipCount(const Texture2D& t) { return (int)t.mips.size() + 1; }
        static void TextureLevelInfo(const Texture2D& t, int level,
            const unsigned char*& data, int& W, int& H) {
            if (level <= 0) { data = t.data.data(); W = t.width; H = t.height; return; }
            const int idx = std::min(level - 1, (int)t.mips.size() - 1);
            data = t.mips[idx].data.data();
            W = t.mips[idx].width;
            H = t.mips[idx].height;
        }
        static void BilinearLevel(const Texture2D& t, int level, double u, double v, double* out) {
            if (t.width <= 0 || t.height <= 0) {
                for (int c = 0; c < t.channels; ++c) out[c] = 255.0;
                return;
            }
            const unsigned char* data = nullptr;
            int W = 0, H = 0;
            TextureLevelInfo(t, level, data, W, H);
            u -= std::floor(u); v -= std::floor(v);
            const double fx = std::max(0.0, std::min((double)(W - 1), u * (double)W - 0.5));
            const double fy = std::max(0.0, std::min((double)(H - 1), v * (double)H - 0.5));
            const int x0 = (int)std::floor(fx), y0 = (int)std::floor(fy);
            const int x1 = std::min(W - 1, x0 + 1), y1 = std::min(H - 1, y0 + 1);
            const double tx = fx - (double)x0, ty = fy - (double)y0;
            const int ch = t.channels;
            for (int c = 0; c < ch; ++c) {
                const double p00 = (double)data[(size_t)(y0 * W + x0) * ch + c];
                const double p10 = (double)data[(size_t)(y0 * W + x1) * ch + c];
                const double p01 = (double)data[(size_t)(y1 * W + x0) * ch + c];
                const double p11 = (double)data[(size_t)(y1 * W + x1) * ch + c];
                const double top = p00 + (p10 - p00) * tx;
                const double bot = p01 + (p11 - p01) * tx;
                out[c] = top + (bot - top) * ty;
            }
        }
        static Vec3 SampleTextureTrilinear(const Texture2D& t, double u, double v, double lod) {
            if (t.width <= 0 || t.height <= 0) return Vec3(1.0, 1.0, 1.0);
            const int n = MipCount(t);
            const double l = std::max(0.0, std::min((double)(n - 1), lod));
            const int l0 = (int)std::floor(l), l1 = std::min(n - 1, l0 + 1);
            const double f = l - (double)l0;
            double s0[4] = { 0,0,0,0 }, s1[4] = { 0,0,0,0 };
            BilinearLevel(t, l0, u, v, s0);
            BilinearLevel(t, l1, u, v, s1);
            double c[3];
            for (int k = 0; k < 3; ++k) c[k] = (s0[k] + (s1[k] - s0[k]) * f) / 255.0;
            return Vec3(c[0], c[1], c[2]);
        }
        static double SampleTextureTrilinearScalar(const Texture2D& t, double u, double v, double lod) {
            return SampleTextureTrilinear(t, u, v, lod).x;
        }
        static double SampleTextureTrilinearA(const Texture2D& t, double u, double v, double lod) {
            if (t.width <= 0 || t.height <= 0 || t.channels < 4) return 1.0;
            const int n = MipCount(t);
            const double l = std::max(0.0, std::min((double)(n - 1), lod));
            const int l0 = (int)std::floor(l), l1 = std::min(n - 1, l0 + 1);
            const double f = l - (double)l0;
            double s0[4] = { 0,0,0,0 }, s1[4] = { 0,0,0,0 };
            BilinearLevel(t, l0, u, v, s0);
            BilinearLevel(t, l1, u, v, s1);
            return (s0[3] + (s1[3] - s0[3]) * f) / 255.0;
        }
        static Vec3 SampleNormalMapTrilinear(const Texture2D& t, double u, double v, double lod) {
            const Vec3 c = SampleTextureTrilinear(t, u, v, lod);
            return Vec3(c.x * 2.0 - 1.0, c.y * 2.0 - 1.0, c.z * 2.0 - 1.0);
        }

        // ---- Environment direction mapping / memory guard ----
        static void DirectionToEquirectUV(const Vec3& d, double& u, double& v) {
            const double phi = std::atan2(d.z, d.x);
            u = (phi + Pi<double>()) / (2.0 * Pi<double>());
            const double theta = std::acos(Clamp(d.y, -1.0, 1.0));
            v = theta / Pi<double>();
        }
        static Vec3 SampleEnvironmentDir(const Texture2D& t, const Vec3& dir, double lod = 0.0) {
            if (t.width <= 0 || t.height <= 0) return Vec3(0.0, 0.0, 0.0);
            double u, v;
            DirectionToEquirectUV(dir, u, v);
            return SampleTextureTrilinear(t, u, v, lod);
        }

        static constexpr size_t MemoryBudget4GB = ((size_t)4) << 30;
        static bool AvailablePhysicalMB(double& availMB) {
            MEMORYSTATUSEX m;
            m.dwLength = sizeof(m);
            if (!GlobalMemoryStatusEx(&m)) return false;
            availMB = (double)m.ullAvailPhys / (1024.0 * 1024.0);
            return true;
        }
        static bool CheckMemoryBudget(size_t wantBytes, size_t limitBytes, std::string& err) {
            if (wantBytes > limitBytes) {
                err = "allocation exceeds budget (" + std::to_string((unsigned long long)wantBytes) +
                    " > " + std::to_string((unsigned long long)limitBytes) + ")";
                return false;
            }
            double availMB = 0.0;
            if (AvailablePhysicalMB(availMB)) {
                const double wantMB = (double)wantBytes / (1024.0 * 1024.0);
                if (wantMB > availMB * 0.9) {
                    err = "insufficient physical memory";
                    return false;
                }
            }
            return true;
        }

        // ---- Tangent space ----
        static void ComputeTBN(const TexCoord& uv0, const TexCoord& uv1, const TexCoord& uv2,
            const Vec3& e1, const Vec3& e2, Vec3& T, Vec3& B, Vec3& N) {
            const double du1 = uv1.u - uv0.u, dv1 = uv1.v - uv0.v;
            const double du2 = uv2.u - uv0.u, dv2 = uv2.v - uv0.v;
            const double r = du1 * dv2 - du2 * dv1;
            if (std::fabs(r) < 1e-12) {
                const double l1 = LenSq(e1);
                if (l1 < 1e-30) { T = Vec3(1, 0, 0); B = Vec3(0, 1, 0); N = Vec3(0, 0, 1); return; }
                T = Normalize(e1);
                B = Normalize(Sub(e2, Mul(e1, Dot(e2, e1) / l1)));
                N = Normalize(Cross(T, B));
                return;
            }
            const double inv = 1.0 / r;
            T = Normalize(Sub(Mul(e1, dv2 * inv), Mul(e2, dv1 * inv)));
            B = Normalize(Sub(Mul(e2, du1 * inv), Mul(e1, du2 * inv)));
            N = Normalize(Cross(T, B));
        }

        // ---- Extract a small texture from a large one ----
        static bool ExtractTriPatch(Scene& scene, int atlasTexId,
            const TexCoord uv[3], const int cornerOfVertex[3],
            TriPatchBinding& out, std::string& err) {
            err.clear();
            out = TriPatchBinding();
            if (atlasTexId < 0 || atlasTexId >= (int)scene.textures.size()) {
                err = "atlas tex id out of range"; return false;
            }
            const Texture2D& atlas = scene.textures[atlasTexId];
            if (atlas.width <= 0 || atlas.height <= 0) { err = "empty atlas"; return false; }
            const int ch = atlas.channels;
            if (ch != 3 && ch != 4) { err = "unsupported channels"; return false; }
            for (int i = 0; i < 3; ++i)
                if (cornerOfVertex[i] < 0 || cornerOfVertex[i] > 2) {
                    err = "cornerOfVertex out of range"; return false;
                }
            const int aW = atlas.width, aH = atlas.height;
            const unsigned char* src = atlas.data.data();
            double px[3], py[3];
            for (int i = 0; i < 3; ++i) {
                if (uv[i].u < 0.0 || uv[i].u > 1.0 || uv[i].v < 0.0 || uv[i].v > 1.0) {
                    err = "uv outside [0,1]"; return false;
                }
                px[i] = uv[i].u * (double)aW;
                py[i] = uv[i].v * (double)aH;
            }
            const double denom = (py[1] - py[2]) * (px[0] - px[2]) + (px[2] - px[1]) * (py[0] - py[2]);
            if (std::fabs(denom) < 1e-12) { err = "degenerate triangle region"; return false; }
            const int x0 = std::max(0, (int)std::floor(std::min(std::min(px[0], px[1]), px[2])));
            const int x1 = std::min(aW - 1, (int)std::ceil(std::max(std::max(px[0], px[1]), px[2])));
            const int y0 = std::max(0, (int)std::floor(std::min(std::min(py[0], py[1]), py[2])));
            const int y1 = std::min(aH - 1, (int)std::ceil(std::max(std::max(py[0], py[1]), py[2])));
            if (x0 > x1 || y0 > y1) { err = "empty region bbox"; return false; }
            const int W = x1 - x0 + 1, H = y1 - y0 + 1;
            Texture2D tex;
            tex.width = W; tex.height = H; tex.channels = ch;
            tex.data.assign((size_t)W * H * ch, 0);
            const double eps = 1e-9;
            for (int y = 0; y < H; ++y)
                for (int x = 0; x < W; ++x) {
                    const double qx = (double)(x0 + x) + 0.5;
                    const double qy = (double)(y0 + y) + 0.5;
                    const double a = ((py[1] - py[2]) * (qx - px[2]) + (px[2] - px[1]) * (qy - py[2])) / denom;
                    const double b = ((py[2] - py[0]) * (qx - px[2]) + (px[0] - px[2]) * (qy - py[2])) / denom;
                    const double c = 1.0 - a - b;
                    if (a < -eps || b < -eps || c < -eps) continue;
                    const int sx = std::max(0, std::min(aW - 1, (int)qx));
                    const int sy = std::max(0, std::min(aH - 1, (int)qy));
                    const unsigned char* s = &src[(size_t)(sy * aW + sx) * ch];
                    unsigned char* d = &tex.data[(size_t)(y * W + x) * ch];
                    for (int k = 0; k < ch; ++k) d[k] = s[k];
                }
            scene.textures.push_back(std::move(tex));
            const int newId = (int)scene.textures.size() - 1;
            out.triIndex = -1;
            out.atlasTexId = atlasTexId;
            out.textureId = newId;
            for (int i = 0; i < 3; ++i) {
                out.uv[i].u = (px[i] - (double)x0) / (double)W;
                out.uv[i].v = (py[i] - (double)y0) / (double)H;
                out.cornerOfVertex[i] = cornerOfVertex[i];
            }
            return true;
        }
        static void SampleTriPatchUV(const TriPatchBinding& b, double w0, double w1, double w2,
            double& u, double& v) {
            const int c0 = b.cornerOfVertex[0];
            const int c1 = b.cornerOfVertex[1];
            const int c2 = b.cornerOfVertex[2];
            u = w0 * b.uv[c0].u + w1 * b.uv[c1].u + w2 * b.uv[c2].u;
            v = w0 * b.uv[c0].v + w1 * b.uv[c1].v + w2 * b.uv[c2].v;
        }
        static Vec3 SampleTriPatch(const Scene& scene, const TriPatchBinding& b,
            double w0, double w1, double w2) {
            if (b.textureId < 0 || b.textureId >= (int)scene.textures.size())
                return Vec3(1.0, 1.0, 1.0);
            double u, v;
            SampleTriPatchUV(b, w0, w1, w2, u, v);
            return SampleTextureNearest(scene.textures[b.textureId], u, v);
        }
        // Synchronous preload of all assets: validates instance references, generates texture mips and enforces the 4 GB guard.
// Range loading only performs runtime subset selection and no longer does asynchronous IO.
        static bool Preload(Scene& scene, std::string& err) {
            err.clear();
            size_t texBytes = 0;
            for (auto& t : scene.textures) {
                texBytes += t.data.size();
                if (t.width > 0 && t.height > 0 && t.mips.empty())
                    BuildMips(t);
                for (const auto& m : t.mips) texBytes += m.data.size();
            }
            for (const auto& ins : scene.instances) {
                if (ins.sourceKind == 0) {
                    if (ins.sourceId < 0 || ins.sourceId >= (int)scene.staticMeshes.size()) {
                        err = "instance static mesh id out of range"; return false;
                    }
                }
                else {
                    if (ins.sourceId < 0 || ins.sourceId >= (int)scene.dynamicObjects.size()) {
                        err = "instance dynamic object id out of range"; return false;
                    }
                }
            }
            if (!CheckMemoryBudget(texBytes + ((size_t)64 << 20), MemoryBudget4GB, err))
                return false;
            scene.preloaded = true;
            return true;
        }
    } // namespace SceneData
} // namespace Mathematics_and_Physics
#pragma warning(pop)
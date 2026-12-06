#pragma once
#include "BasicHeaders.h"
#include "Config_Sim.h"
#include "Simulate_Type.h"
#include "Simulate_Collision.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- rigid body subsystem (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {
        namespace Cfg = Mathematics_and_Physics::Config;

        // ---------------- Quaternion (internal rigid-body rotation representation, w-first) ----------------
        struct Quat {
            double w, x, y, z;
            Quat() : w(1.0), x(0.0), y(0.0), z(0.0) {}
            Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}
        };
        static Quat QuatMul(const Quat& a, const Quat& b) {
            return Quat(
                a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w);
        }
        static Quat QuatNormalize(const Quat& q) {
            const double l = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
            if (l < 1e-12) return Quat(1.0, 0.0, 0.0, 0.0);
            return Quat(q.w / l, q.x / l, q.y / l, q.z / l);
        }
        static Vec3 QuatRotate(const Quat& q, const Vec3& v) {
            const Vec3 qv(q.x, q.y, q.z);
            const Vec3 t = Mul(Cross(qv, v), 2.0);
            return Add(Add(v, Mul(t, q.w)), Cross(qv, t));
        }
        static Quat QuatIntegrate(const Quat& q, const Vec3& omega, double h) {
            const double ang = Len(omega) * h;
            Quat dq;
            if (ang < 1e-12) {
                dq = Quat(1.0, 0.0, 0.0, 0.0);
            }
            else {
                const double s = std::sin(ang * 0.5) / ang;
                dq = Quat(std::cos(ang * 0.5), omega.x * s * h, omega.y * s * h, omega.z * s * h);
            }
            return QuatNormalize(QuatMul(dq, q));
        }
        static Vec3 QuatToEulerXYZ(const Quat& q) {
            const double sr_cp = 2.0 * (q.w * q.x + q.y * q.z);
            const double cr_cp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
            const double roll = std::atan2(sr_cp, cr_cp);
            const double sinp = 2.0 * (q.w * q.y - q.z * q.x);
            double pitch = std::asin(Clamp(sinp, -1.0, 1.0));
            const double sy_cp = 2.0 * (q.w * q.z + q.x * q.y);
            const double cy_cp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
            const double yaw = std::atan2(sy_cp, cy_cp);
            return Vec3(roll, pitch, yaw);
        }

        // ---------------- 3x3 matrix (row-major) ----------------
        struct Mat3 {
            double m[9];
            Mat3() { for (int i = 0; i < 9; ++i) m[i] = 0.0; }
        };
        static Mat3 Mat3Identity() {
            Mat3 r; r.m[0] = r.m[4] = r.m[8] = 1.0; return r;
        }
        static Mat3 Mat3Outer(const Vec3& a, const Vec3& b) {
            Mat3 r;
            r.m[0] = a.x * b.x; r.m[1] = a.x * b.y; r.m[2] = a.x * b.z;
            r.m[3] = a.y * b.x; r.m[4] = a.y * b.y; r.m[5] = a.y * b.z;
            r.m[6] = a.z * b.x; r.m[7] = a.z * b.y; r.m[8] = a.z * b.z;
            return r;
        }
        static Mat3 Mat3Add(const Mat3& a, const Mat3& b) {
            Mat3 r; for (int i = 0; i < 9; ++i) r.m[i] = a.m[i] + b.m[i]; return r;
        }
        static Mat3 Mat3Scale(const Mat3& a, double s) {
            Mat3 r; for (int i = 0; i < 9; ++i) r.m[i] = a.m[i] * s; return r;
        }
        static Vec3 Mat3MulVec(const Mat3& a, const Vec3& v) {
            return Vec3(
                a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z,
                a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
                a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z);
        }
        static Mat3 Mat3Inverse(const Mat3& a) {
            const double det = a.m[0] * (a.m[4] * a.m[8] - a.m[5] * a.m[7])
                - a.m[1] * (a.m[3] * a.m[8] - a.m[5] * a.m[6])
                + a.m[2] * (a.m[3] * a.m[7] - a.m[4] * a.m[6]);
            if (std::fabs(det) < 1e-12) return Mat3Identity();
            Mat3 r;
            r.m[0] = (a.m[4] * a.m[8] - a.m[5] * a.m[7]) / det;
            r.m[1] = (a.m[2] * a.m[7] - a.m[1] * a.m[8]) / det;
            r.m[2] = (a.m[1] * a.m[5] - a.m[2] * a.m[4]) / det;
            r.m[3] = (a.m[5] * a.m[6] - a.m[3] * a.m[8]) / det;
            r.m[4] = (a.m[0] * a.m[8] - a.m[2] * a.m[6]) / det;
            r.m[5] = (a.m[2] * a.m[3] - a.m[0] * a.m[5]) / det;
            r.m[6] = (a.m[3] * a.m[7] - a.m[4] * a.m[6]) / det;
            r.m[7] = (a.m[1] * a.m[6] - a.m[0] * a.m[7]) / det;
            r.m[8] = (a.m[0] * a.m[4] - a.m[1] * a.m[3]) / det;
            return r;
        }

        struct RigidState {
            Vec3 pos;
            Vec3 linVel;
            Quat orient;
            Vec3 angVel;
            Vec3 torque;
            double invMass;
            Mat3 invInertia;
            Vec3 comLocal;
            RigidState()
                : pos(0, 0, 0), linVel(0, 0, 0), orient(), angVel(0, 0, 0),
                torque(0, 0, 0),
                invMass(1.0), invInertia(Mat3Identity()), comLocal(0, 0, 0) {
            }
        };

        struct ConvexShape {
            std::vector<Vec3> verts;
            std::vector<Int3> tris;
        };

        // ---------------- Convex hull mass properties ----------------
        struct MassProps {
            double mass;
            Vec3 com;
            Mat3 inertiaCom;
            MassProps() : mass(0.0), com(0, 0, 0), inertiaCom() {}
        };

        static MassProps ComputeConvexMassProps(const ConvexShape& shape, double density) {
            MassProps mp;
            if (shape.tris.empty() || shape.verts.size() < 4) {
                Vec3 sum(0, 0, 0);
                for (const auto& v : shape.verts) sum = Add(sum, v);
                mp.com = Mul(sum, 1.0 / (double)std::max((size_t)1, shape.verts.size()));
                mp.mass = density * (double)shape.verts.size();
                Mat3 J;
                for (const auto& v : shape.verts) {
                    const Vec3 r = Sub(v, mp.com);
                    const double r2 = LenSq(r);
                    Mat3 I = Mat3Scale(Mat3Identity(), r2);
                    I = Mat3Add(I, Mat3Scale(Mat3Outer(r, r), -1.0));
                    J = Mat3Add(J, I);
                }
                mp.inertiaCom = Mat3Scale(J, density);
                return mp;
            }

            Vec3 avg(0, 0, 0);
            for (const auto& v : shape.verts) avg = Add(avg, v);
            avg = Mul(avg, 1.0 / (double)shape.verts.size());

            double signedVol = 0.0;
            Vec3 comSum(0, 0, 0);
            Mat3 J;

            for (const auto& tri : shape.tris) {
                if (tri.a < 0 || tri.a >= (int)shape.verts.size() ||
                    tri.b < 0 || tri.b >= (int)shape.verts.size() ||
                    tri.c < 0 || tri.c >= (int)shape.verts.size()) continue;
                const Vec3 p1 = Sub(shape.verts[tri.a], avg);
                const Vec3 p2 = Sub(shape.verts[tri.b], avg);
                const Vec3 p3 = Sub(shape.verts[tri.c], avg);
                const double det6 = Dot(p1, Cross(p2, p3));
                const double V = det6 / 6.0;
                const double Va = std::fabs(V);
                if (Va < 1e-15) continue;
                signedVol += V;
                const Vec3 S = Add(Add(p1, p2), p3);
                comSum = Add(comSum, Mul(S, V * 0.25));
                const double ssum = LenSq(p1) + LenSq(p2) + LenSq(p3);
                Mat3 xxsum = Mat3Add(Mat3Add(Mat3Outer(p1, p1), Mat3Outer(p2, p2)), Mat3Outer(p3, p3));
                Mat3 Mterm = Mat3Add(xxsum, Mat3Outer(S, S));
                Mat3 I = Mat3Scale(Mat3Identity(), (ssum + LenSq(S)) * (Va / 20.0));
                I = Mat3Add(I, Mat3Scale(Mterm, -(Va / 20.0)));
                J = Mat3Add(J, I);
            }

            const double volAbs = std::fabs(signedVol);
            if (volAbs < 1e-12) {
                mp.com = avg;
                mp.mass = density * (double)shape.verts.size();
                mp.inertiaCom = Mat3Scale(Mat3Identity(), 1.0);
                return mp;
            }

            const Vec3 comLocal = Mul(comSum, 1.0 / signedVol);
            const double c2 = LenSq(comLocal);
            Mat3 T = Mat3Scale(Mat3Identity(), c2);
            T = Mat3Add(T, Mat3Scale(Mat3Outer(comLocal, comLocal), -1.0));
            Mat3 Icom1 = Mat3Add(J, Mat3Scale(T, -volAbs));

            mp.mass = density * volAbs;
            mp.com = Add(comLocal, avg);
            mp.inertiaCom = Mat3Scale(Icom1, density);
            return mp;
        }

        // ---------------- Convex hull generation (simplified QuickHull) ----------------
        static bool BuildConvexHull(const std::vector<Vec3>& input,
            std::vector<Vec3>& hullVerts, std::vector<Int3>& hullTris) {
            hullVerts.clear(); hullTris.clear();
            std::vector<Vec3> P;
            P.reserve(input.size());
            for (const auto& v : input) {
                bool dup = false;
                for (const auto& u : P) if (LenSq(Sub(v, u)) < 1e-18) { dup = true; break; }
                if (!dup) P.push_back(v);
            }
            if (P.size() < 4) return false;

            int i0 = 0, i1 = 1, i2 = 2, i3 = 3;
            {
                double best = -1.0;
                for (int i = 0; i < (int)P.size(); ++i)
                    for (int j = i + 1; j < (int)P.size(); ++j) {
                        double d2 = LenSq(Sub(P[i], P[j]));
                        if (d2 > best) { best = d2; i0 = i; i1 = j; }
                    }
                const Vec3 ln = Normalize(Sub(P[i1], P[i0]));
                double b2 = -1.0;
                for (int i = 0; i < (int)P.size(); ++i) {
                    if (i == i0 || i == i1) continue;
                    Vec3 d = Sub(P[i], P[i0]);
                    double dist = LenSq(Sub(d, Mul(ln, Dot(d, ln))));
                    if (dist > b2) { b2 = dist; i2 = i; }
                }
                const Vec3 np = Normalize(Cross(Sub(P[i1], P[i0]), Sub(P[i2], P[i0])));
                double b3 = -1.0;
                for (int i = 0; i < (int)P.size(); ++i) {
                    if (i == i0 || i == i1 || i == i2) continue;
                    double dist = std::fabs(Dot(np, Sub(P[i], P[i0])));
                    if (dist > b3) { b3 = dist; i3 = i; }
                }
                if (b3 < 1e-12) return false;
            }

            struct QHFace {
                int a, b, c;
                Vec3 n; double d;
                std::vector<int> outside;
                bool dead;
            };
            std::vector<QHFace> faces;
            const Vec3 center = Mul(Add(Add(P[i0], P[i1]), Add(P[i2], P[i3])), 0.25);

            auto makeFace = [&](int a, int b, int c) {
                QHFace f; f.a = a; f.b = b; f.c = c; f.dead = false;
                Vec3 e1 = Sub(P[b], P[a]), e2 = Sub(P[c], P[a]);
                f.n = Normalize(Cross(e1, e2));
                f.d = Dot(f.n, P[a]);
                if (Dot(f.n, center) - f.d > 0.0) { f.n = Neg(f.n); f.d = Dot(f.n, P[a]); }
                return f;
                };
            faces.push_back(makeFace(i0, i1, i2));
            faces.push_back(makeFace(i0, i2, i3));
            faces.push_back(makeFace(i0, i3, i1));
            faces.push_back(makeFace(i1, i3, i2));

            auto assignPoint = [&](int pi) {
                for (auto& f : faces) {
                    if (f.dead) continue;
                    if (Dot(f.n, P[pi]) - f.d > 1e-9) { f.outside.push_back(pi); return; }
                }
                };
            for (int i = 0; i < (int)P.size(); ++i) {
                if (i == i0 || i == i1 || i == i2 || i == i3) continue;
                assignPoint(i);
            }

            auto sharesEdge = [&](const QHFace& f, const QHFace& g) {
                int fe[3][2] = { { f.a,f.b },{ f.b,f.c },{ f.c,f.a } };
                int ge[3][2] = { { g.a,g.b },{ g.b,g.c },{ g.c,g.a } };
                for (auto& e1 : fe) for (auto& e2 : ge) {
                    if ((e1[0] == e2[0] && e1[1] == e2[1]) || (e1[0] == e2[1] && e1[1] == e2[0])) return true;
                }
                return false;
                };

            for (;;) {
                int fi = -1, pi = -1; double best = 1e-9;
                for (int k = 0; k < (int)faces.size(); ++k) {
                    if (faces[k].dead) continue;
                    for (int p : faces[k].outside) {
                        double dist = Dot(faces[k].n, P[p]) - faces[k].d;
                        if (dist > best) { best = dist; fi = k; pi = p; }
                    }
                }
                if (fi < 0) break;

                std::vector<int> visible;
                std::vector<char> vis(faces.size(), 0);
                std::vector<int> stack{ fi };
                vis[fi] = 1;
                while (!stack.empty()) {
                    int k = stack.back(); stack.pop_back();
                    visible.push_back(k);
                    for (int m = 0; m < (int)faces.size(); ++m) {
                        if (faces[m].dead || vis[m]) continue;
                        if (sharesEdge(faces[k], faces[m]) &&
                            (Dot(faces[m].n, P[pi]) - faces[m].d > 1e-9)) {
                            vis[m] = 1; stack.push_back(m);
                        }
                    }
                }

                std::vector<std::pair<int, int>> horizon;
                for (int k : visible) {
                    int fe[3][2] = { { faces[k].a,faces[k].b },{ faces[k].b,faces[k].c },{ faces[k].c,faces[k].a } };
                    for (auto& e : fe) {
                        bool border = true;
                        for (int m : visible) {
                            if (m == k) continue;
                            int ge[3][2] = { { faces[m].a,faces[m].b },{ faces[m].b,faces[m].c },{ faces[m].c,faces[m].a } };
                            for (auto& e2 : ge) {
                                if ((e[0] == e2[0] && e[1] == e2[1]) || (e[0] == e2[1] && e[1] == e2[0])) {
                                    border = false; break;
                                }
                            }
                            if (!border) break;
                        }
                        if (border) horizon.push_back({ e[0], e[1] });
                    }
                }

                std::vector<int> orphan;
                for (int k : visible) {
                    orphan.insert(orphan.end(), faces[k].outside.begin(), faces[k].outside.end());
                    faces[k].dead = true;
                    faces[k].outside.clear();
                }
                std::vector<int> newIds;
                for (auto& e : horizon) {
                    faces.push_back(makeFace(e.first, e.second, pi));
                    newIds.push_back((int)faces.size() - 1);
                }
                for (int p : orphan) {
                    if (p == pi) continue;
                    for (int k : newIds) {
                        if (faces[k].dead) continue;
                        if (Dot(faces[k].n, P[p]) - faces[k].d > 1e-9) { faces[k].outside.push_back(p); break; }
                    }
                }
            }

            std::map<int, int> vmap;
            auto vid = [&](int src) {
                auto it = vmap.find(src);
                if (it != vmap.end()) return it->second;
                int id = (int)hullVerts.size();
                hullVerts.push_back(P[src]);
                vmap[src] = id;
                return id;
                };
            for (auto& f : faces) {
                if (f.dead) continue;
                Vec3 n2 = Normalize(Cross(Sub(P[f.b], P[f.a]), Sub(P[f.c], P[f.a])));
                if (Dot(n2, f.n) < 0) std::swap(f.b, f.c);
                hullTris.push_back(Int3(vid(f.a), vid(f.b), vid(f.c)));
            }
            return (int)hullTris.size() >= 4;
        }

        // ---------------- Proxy construction ----------------
        static bool BuildProxyFromObject(const SceneData::DynamicObject& obj,
            Cfg::SimProxyMode mode, int maxTris,
            std::vector<Vec3>& proxyVerts, std::vector<Int3>& proxyTris) {
            proxyVerts.clear(); proxyTris.clear();
            if (!obj.collisionProxy.verts.empty()) {
                proxyVerts = obj.collisionProxy.verts;
                if (!obj.collisionProxy.tris.empty()) {
                    proxyTris = obj.collisionProxy.tris;
                    return true;
                }
                return BuildConvexHull(proxyVerts, proxyVerts, proxyTris);
            }
            if (mode == Cfg::SimProxyMode::None) return false;
            if (mode == Cfg::SimProxyMode::ConvexHull) {
                if (BuildConvexHull(obj.vertices, proxyVerts, proxyTris)) return true;
                mode = Cfg::SimProxyMode::SimplifiedMesh;
            }
            if (mode == Cfg::SimProxyMode::SimplifiedMesh) {
                std::vector<Int3> tris = obj.indices;
                if (maxTris > 0 && (int)tris.size() > maxTris) tris.resize((size_t)maxTris);
                proxyVerts = obj.vertices;
                proxyTris = std::move(tris);
                return !proxyTris.empty();
            }
            return false;
        }

        // Generic point-triangle closest point (reused by rigid proxies and soft body against soft body)
        static Vec3 ClosestPointOnTriGeneric(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
            Vec3 n = Normalize(Cross(Sub(b, a), Sub(c, a)));
            Vec3 q = Sub(p, Mul(n, Dot(Sub(p, a), n)));
            if (PointInTriangle(q, a, b, c)) return q;
            Vec3 best = ClosestPointOnSegment(p, a, b);
            double bestD = LenSq(Sub(p, best));
            Vec3 tmp = ClosestPointOnSegment(p, b, c);
            double d = LenSq(Sub(p, tmp)); if (d < bestD) { bestD = d; best = tmp; }
            tmp = ClosestPointOnSegment(p, c, a);
            d = LenSq(Sub(p, tmp)); if (d < bestD) best = tmp;
            return best;
        }

        // ---------------- Rigid proxy collision (soft body vs rigid body) ----------------
        struct RigidProxyTri { Vec3 a, b, c, n; };
        struct RigidProxyCollision {
            std::vector<RigidProxyTri> tris;
            double cellSize;
            Vec3 origin;
            std::unordered_map<long long, std::vector<int>> grid;
            RigidProxyCollision() : cellSize(0.1), origin(0.0, 0.0, 0.0) {}
        };

        static void BuildRigidProxyCollision(const SceneData::Scene& scene,
            const Cfg::SimCfg& cfg, RigidProxyCollision& out) {
            out.tris.clear(); out.grid.clear();
            out.cellSize = std::max(cfg.cloth.collisionRadius * 2.0, 1e-3);
            out.origin = Vec3(0.0, 0.0, 0.0);
            for (const auto& obj : scene.dynamicObjects) {
                if (!obj.rigid) continue;
                std::vector<Vec3> pv; std::vector<Int3> pt;
                if (!BuildProxyFromObject(obj, cfg.collision.proxyMode, cfg.collision.proxyMaxTris, pv, pt)) continue;
                for (const auto& tri : pt) {
                    if (tri.a < 0 || tri.a >= (int)pv.size() ||
                        tri.b < 0 || tri.b >= (int)pv.size() ||
                        tri.c < 0 || tri.c >= (int)pv.size()) continue;
                    Vec3 a = Add(pv[tri.a], obj.position);
                    Vec3 b = Add(pv[tri.b], obj.position);
                    Vec3 c = Add(pv[tri.c], obj.position);
                    Vec3 n = Cross(Sub(b, a), Sub(c, a));
                    double len = Len(n);
                    if (len < 1e-12) continue;
                    RigidProxyTri r; r.a = a; r.b = b; r.c = c; r.n = Mul(n, 1.0 / len);
                    out.tris.push_back(r);
                }
            }
            for (int t = 0; t < (int)out.tris.size(); ++t) {
                const RigidProxyTri& r = out.tris[t];
                Vec3 pad(cfg.cloth.collisionRadius, cfg.cloth.collisionRadius, cfg.cloth.collisionRadius);
                Vec3 mn = Sub(MinV(MinV(r.a, r.b), r.c), pad);
                Vec3 mx = Add(MaxV(MaxV(r.a, r.b), r.c), pad);
                int cx0 = (int)std::floor((mn.x - out.origin.x) / out.cellSize);
                int cy0 = (int)std::floor((mn.y - out.origin.y) / out.cellSize);
                int cz0 = (int)std::floor((mn.z - out.origin.z) / out.cellSize);
                int cx1 = (int)std::floor((mx.x - out.origin.x) / out.cellSize);
                int cy1 = (int)std::floor((mx.y - out.origin.y) / out.cellSize);
                int cz1 = (int)std::floor((mx.z - out.origin.z) / out.cellSize);
                for (int cx = cx0; cx <= cx1; ++cx)
                    for (int cy = cy0; cy <= cy1; ++cy)
                        for (int cz = cz0; cz <= cz1; ++cz)
                            out.grid[CellKey(cx, cy, cz)].push_back(t);
            }
        }

        static void CollideRigid(Particle& p, const RigidProxyCollision& col,
            Vec3& normal, SimulateStats& stats) {
            int cx = (int)std::floor((p.x.x - col.origin.x) / col.cellSize);
            int cy = (int)std::floor((p.x.y - col.origin.y) / col.cellSize);
            int cz = (int)std::floor((p.x.z - col.origin.z) / col.cellSize);
            int span = (int)std::ceil(p.radius / col.cellSize) + 1;
            std::vector<int> cand;
            for (int dx = -span; dx <= span; ++dx)
                for (int dy = -span; dy <= span; ++dy)
                    for (int dz = -span; dz <= span; ++dz) {
                        auto it = col.grid.find(CellKey(cx + dx, cy + dy, cz + dz));
                        if (it != col.grid.end())
                            cand.insert(cand.end(), it->second.begin(), it->second.end());
                    }
            std::sort(cand.begin(), cand.end());
            cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
            for (int tid : cand) {
                const RigidProxyTri& r = col.tris[tid];
                stats.rigidTests++;
                Vec3 closest = ClosestPointOnTriGeneric(p.x, r.a, r.b, r.c);
                Vec3 diff = Sub(p.x, closest);
                double dist = Len(diff);
                if (dist < p.radius) {
                    Vec3 n = (dist > 1e-12) ? Mul(diff, 1.0 / dist) : r.n;
                    if (Dot(n, r.n) < 0.0) n = r.n;
                    p.x = Add(closest, Mul(n, p.radius));
                    normal = n;
                    stats.rigidHits++;
                }
            }
        }

        // ---------------- Rigid body against rigid body (SAT) ----------------
        static bool SepAxis(const ConvexShape& A, const ConvexShape& B,
            const Vec3& offsetB, const Vec3& axRaw) {
            Vec3 ax = axRaw;
            const double l = Len(ax);
            if (l < 1e-12) return false;
            ax = Mul(ax, 1.0 / l);
            double mnA = 1e30, mxA = -1e30, mnB = 1e30, mxB = -1e30;
            for (const auto& p : A.verts) { const double d = Dot(p, ax); mnA = std::min(mnA, d); mxA = std::max(mxA, d); }
            for (const auto& p : B.verts) { const double d = Dot(Add(p, offsetB), ax); mnB = std::min(mnB, d); mxB = std::max(mxB, d); }
            return (std::max(mnA, mnB) > std::min(mxA, mxB) + 1e-9);
        }

        static Vec3 FaceNormal(const ConvexShape& S, int t) {
            const Int3& f = S.tris[t];
            return Cross(Sub(S.verts[f.b], S.verts[f.a]), Sub(S.verts[f.c], S.verts[f.a]));
        }

        static bool ConvexSeparated(const ConvexShape& A, const ConvexShape& B, const Vec3& offsetB) {
            for (int t = 0; t < (int)A.tris.size(); ++t) if (SepAxis(A, B, offsetB, FaceNormal(A, t))) return true;
            for (int t = 0; t < (int)B.tris.size(); ++t) if (SepAxis(A, B, offsetB, FaceNormal(B, t))) return true;
            for (int t = 0; t < (int)A.tris.size(); ++t) {
                const Int3 fa = A.tris[t];
                const Vec3 eA[3] = {
                    Sub(A.verts[fa.b], A.verts[fa.a]),
                    Sub(A.verts[fa.c], A.verts[fa.b]),
                    Sub(A.verts[fa.a], A.verts[fa.c]) };
                for (int s = 0; s < (int)B.tris.size(); ++s) {
                    const Int3 fb = B.tris[s];
                    const Vec3 eB[3] = {
                        Sub(B.verts[fb.b], B.verts[fb.a]),
                        Sub(B.verts[fb.c], B.verts[fb.b]),
                        Sub(B.verts[fb.a], B.verts[fb.c]) };
                    for (int i = 0; i < 3; ++i)
                        for (int j = 0; j < 3; ++j)
                            if (SepAxis(A, B, offsetB, Cross(eA[i], eB[j]))) return true;
                }
            }
            return false;
        }

        static double ConvexOverlapMTV(const ConvexShape& A, const ConvexShape& B,
            const Vec3& offsetB, Vec3& mtv) {
            double bestOverlap = 1e30;
            mtv = Vec3(0, 0, 0);
            auto testAxis = [&](const Vec3& axRaw) {
                Vec3 ax = axRaw;
                const double l = Len(ax);
                if (l < 1e-12) return;
                ax = Mul(ax, 1.0 / l);
                double mnA = 1e30, mxA = -1e30, mnB = 1e30, mxB = -1e30;
                for (const auto& p : A.verts) { const double d = Dot(p, ax); mnA = std::min(mnA, d); mxA = std::max(mxA, d); }
                for (const auto& p : B.verts) { const double d = Dot(Add(p, offsetB), ax); mnB = std::min(mnB, d); mxB = std::max(mxB, d); }
                const double overlap = std::min(mxA, mxB) - std::max(mnA, mnB);
                if (overlap < bestOverlap) { bestOverlap = overlap; mtv = ax; }
                };
            for (int t = 0; t < (int)A.tris.size(); ++t) testAxis(FaceNormal(A, t));
            for (int t = 0; t < (int)B.tris.size(); ++t) testAxis(FaceNormal(B, t));
            for (int t = 0; t < (int)A.tris.size(); ++t) {
                const Int3 fa = A.tris[t];
                const Vec3 eA[3] = {
                    Sub(A.verts[fa.b], A.verts[fa.a]),
                    Sub(A.verts[fa.c], A.verts[fa.b]),
                    Sub(A.verts[fa.a], A.verts[fa.c]) };
                for (int s = 0; s < (int)B.tris.size(); ++s) {
                    const Int3 fb = B.tris[s];
                    const Vec3 eB[3] = {
                        Sub(B.verts[fb.b], B.verts[fb.a]),
                        Sub(B.verts[fb.c], B.verts[fb.b]),
                        Sub(B.verts[fb.a], B.verts[fb.c]) };
                    for (int i = 0; i < 3; ++i)
                        for (int j = 0; j < 3; ++j)
                            testAxis(Cross(eA[i], eB[j]));
                }
            }
            return bestOverlap;
        }

        static void ApplyRigidContact(RigidState& a, RigidState& b,
            const Vec3& n, const Vec3& p, double e, double mu) {
            const Vec3 rA = Sub(p, a.pos);
            const Vec3 rB = Sub(p, b.pos);
            Vec3 relV = Sub(Add(a.linVel, Cross(a.angVel, rA)),
                Add(b.linVel, Cross(b.angVel, rB)));
            const double vn = Dot(relV, n);
            if (vn <= 0.0) return;

            const Vec3 rAxN = Cross(rA, n);
            const Vec3 rBxN = Cross(rB, n);
            const double denom = a.invMass + b.invMass
                + Dot(rAxN, Mat3MulVec(a.invInertia, rAxN))
                + Dot(rBxN, Mat3MulVec(b.invInertia, rBxN));
            if (denom < 1e-12) return;

            const double j = -(1.0 + e) * vn / denom;
            const Vec3 J = Mul(n, j);
            a.linVel = Add(a.linVel, Mul(J, a.invMass));
            b.linVel = Sub(b.linVel, Mul(J, b.invMass));
            a.angVel = Add(a.angVel, Mat3MulVec(a.invInertia, Cross(rA, J)));
            b.angVel = Sub(b.angVel, Mat3MulVec(b.invInertia, Cross(rB, J)));

            relV = Sub(Add(a.linVel, Cross(a.angVel, rA)),
                Add(b.linVel, Cross(b.angVel, rB)));
            Vec3 vt = Sub(relV, Mul(n, Dot(relV, n)));
            const double vtLen = Len(vt);
            if (vtLen < 1e-9 || mu <= 0.0) return;
            const double jt = -vtLen * mu / denom;
            const Vec3 Jt = Mul(Mul(vt, 1.0 / vtLen), jt);
            a.linVel = Add(a.linVel, Mul(Jt, a.invMass));
            b.linVel = Sub(b.linVel, Mul(Jt, b.invMass));
            a.angVel = Add(a.angVel, Mat3MulVec(a.invInertia, Cross(rA, Jt)));
            b.angVel = Sub(b.angVel, Mat3MulVec(b.invInertia, Cross(rB, Jt)));
        }

        static void CollideRigidRigid(std::vector<RigidState>& states,
            const std::vector<ConvexShape>& shapes,
            const Cfg::SimCfg& cfg, SimulateStats& stats) {
            const int nr = (int)states.size();
            for (int i = 0; i < nr; ++i) {
                for (int j = i + 1; j < nr; ++j) {
                    stats.rigidRigidTests++;
                    const Vec3 offset = Sub(states[j].pos, states[i].pos);
                    if (ConvexSeparated(shapes[i], shapes[j], offset)) continue;
                    Vec3 mtv;
                    const double overlap = ConvexOverlapMTV(shapes[i], shapes[j], offset, mtv);
                    if (overlap <= 0.0 || LenSq(mtv) < 1e-20) continue;
                    if (Dot(mtv, offset) < 0.0) mtv = Neg(mtv);
                    const double wA = states[i].invMass;
                    const double wB = states[j].invMass;
                    const double wsum = wA + wB;
                    if (wsum < 1e-12) continue;
                    const double pushA = overlap * wA / wsum;
                    const double pushB = overlap * wB / wsum;
                    states[i].pos = Sub(states[i].pos, Mul(mtv, pushA));
                    states[j].pos = Add(states[j].pos, Mul(mtv, pushB));
                    const Vec3 contact = Mul(Add(states[i].pos, states[j].pos), 0.5);
                    ApplyRigidContact(states[i], states[j], mtv, contact,
                        cfg.rigid.rigidRestitution, cfg.rigid.rigidFriction);
                    stats.rigidRigidHits++;
                }
            }
        }

        // ---------------- Rigid body kinematics / write-back ----------------
        static void IntegrateRigids(std::vector<RigidState>& states,
            const Cfg::SimCfg& cfg, double h) {
            for (auto& rs : states) {
                rs.linVel = Add(rs.linVel, Mul(cfg.solver.gravity, h));
                rs.pos = Add(rs.pos, Mul(rs.linVel, h));
                rs.angVel = Add(rs.angVel, Mul(Mat3MulVec(rs.invInertia, rs.torque), h));
                rs.orient = QuatIntegrate(rs.orient, rs.angVel, h);
            }
        }

        static void WriteRigidsToScene(SceneData::Scene& scene,
            const std::vector<int>& rigidIdx, const std::vector<RigidState>& states) {
            for (int k = 0; k < (int)rigidIdx.size(); ++k) {
                auto& obj = scene.dynamicObjects[rigidIdx[k]];
                obj.position = Sub(states[k].pos, states[k].comLocal);
                obj.comLocal = states[k].comLocal;
                obj.rotation = QuatToEulerXYZ(states[k].orient);
                if (!obj.velocities.empty()) obj.velocities[0] = states[k].linVel;
            }
        }
    }
}
#pragma warning(pop)
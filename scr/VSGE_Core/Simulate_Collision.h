#pragma once
#include "BasicHeaders.h"
#include "Simulate_Type.h"
#include "Simulate_SpatialHash.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- collision (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {

        static void BuildStaticCollision(const SceneData::Scene& scene,
            double radius, StaticCollision& col) {
            col.tris.clear();
            col.grid.clear();
            col.cellSize = std::max(radius * 2.0, 1e-3);
            col.origin = Vec3(0.0, 0.0, 0.0);

            int id = 0;
            for (const auto& mesh : scene.staticMeshes) {
                for (const auto& idx : mesh.indices) {
                    Vec3 a = mesh.vertices[idx.a];
                    Vec3 b = mesh.vertices[idx.b];
                    Vec3 c = mesh.vertices[idx.c];
                    Vec3 n = Cross(Sub(b, a), Sub(c, a));
                    double len = Len(n);
                    if (len < 1e-12) continue;

                    StaticTri st;
                    st.a = a; st.b = b; st.c = c;
                    st.n = Mul(n, 1.0 / len);
                    st.id = id++;
                    col.tris.push_back(st);
                }
            }

            for (int t = 0; t < (int)col.tris.size(); ++t) {
                const StaticTri& st = col.tris[t];
                Vec3 pad(radius, radius, radius);
                Vec3 mn = Sub(MinV(MinV(st.a, st.b), st.c), pad);
                Vec3 mx = Add(MaxV(MaxV(st.a, st.b), st.c), pad);

                int cx0 = (int)std::floor((mn.x - col.origin.x) / col.cellSize);
                int cy0 = (int)std::floor((mn.y - col.origin.y) / col.cellSize);
                int cz0 = (int)std::floor((mn.z - col.origin.z) / col.cellSize);
                int cx1 = (int)std::floor((mx.x - col.origin.x) / col.cellSize);
                int cy1 = (int)std::floor((mx.y - col.origin.y) / col.cellSize);
                int cz1 = (int)std::floor((mx.z - col.origin.z) / col.cellSize);

                for (int cx = cx0; cx <= cx1; ++cx)
                    for (int cy = cy0; cy <= cy1; ++cy)
                        for (int cz = cz0; cz <= cz1; ++cz)
                            col.grid[CellKey(cx, cy, cz)].push_back(t);
            }
        }

        static bool PointInTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
            Vec3 v0 = Sub(c, a);
            Vec3 v1 = Sub(b, a);
            Vec3 v2 = Sub(p, a);

            double d00 = Dot(v0, v0), d01 = Dot(v0, v1), d02 = Dot(v0, v2);
            double d11 = Dot(v1, v1), d12 = Dot(v1, v2);
            double denom = d00 * d11 - d01 * d01;
            if (std::fabs(denom) < 1e-14) return false;

            double inv = 1.0 / denom;
            double u = (d11 * d02 - d01 * d12) * inv;
            double v = (d00 * d12 - d01 * d02) * inv;
            return (u >= -1e-10 && v >= -1e-10 && (u + v) <= 1.0 + 1e-10);
        }

        static Vec3 ClosestPointOnSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
            Vec3 ab = Sub(b, a);
            double denom = LenSq(ab);
            if (denom < 1e-14) return a;
            double t = Dot(Sub(p, a), ab) / denom;
            t = Clamp(t, 0.0, 1.0);
            return Add(a, Mul(ab, t));
        }

        static Vec3 ClosestPointOnTriangle(const Vec3& p, const StaticTri& t) {
            Vec3 q = Sub(p, Mul(t.n, Dot(Sub(p, t.a), t.n)));
            if (PointInTriangle(q, t.a, t.b, t.c)) return q;

            Vec3 best = ClosestPointOnSegment(p, t.a, t.b);
            double bestD = LenSq(Sub(p, best));

            Vec3 tmp = ClosestPointOnSegment(p, t.b, t.c);
            double d = LenSq(Sub(p, tmp));
            if (d < bestD) { bestD = d; best = tmp; }

            tmp = ClosestPointOnSegment(p, t.c, t.a);
            d = LenSq(Sub(p, tmp));
            if (d < bestD) best = tmp;

            return best;
        }

        static void CollideStatic(Particle& p, const StaticCollision& col,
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
            stats.staticQueries += (long long)cand.size();

            for (int tid : cand) {
                const StaticTri& st = col.tris[tid];
                stats.triTests++;

                Vec3 closest = ClosestPointOnTriangle(p.x, st);
                Vec3 diff = Sub(p.x, closest);
                double dist = Len(diff);

                if (dist < p.radius) {
                    Vec3 n = (dist > 1e-12) ? Mul(diff, 1.0 / dist) : st.n;
                    p.x = Add(closest, Mul(n, p.radius));
                    normal = n;
                    stats.triHits++;
                }
            }
        }

        // ---------------- Edge-triangle (discrete, shares the foundation with CCD) ----------------
        static double SegmentSegmentDistance(const Vec3& p1, const Vec3& p2,
            const Vec3& q1, const Vec3& q2, Vec3& cp1, Vec3& cp2) {
            Vec3 d1 = Sub(p2, p1);
            Vec3 d2 = Sub(q2, q1);
            Vec3 r = Sub(p1, q1);
            double a = LenSq(d1);
            double e = LenSq(d2);
            double f = Dot(d2, r);
            const double eps = 1e-12;
            double s = 0.0, t = 0.0;
            if (a <= eps && e <= eps) { cp1 = p1; cp2 = q1; return Len(Sub(p1, q1)); }
            if (a <= eps) { s = 0.0; t = Clamp(f / e, 0.0, 1.0); }
            else {
                double c = Dot(d1, r);
                if (e <= eps) { t = 0.0; s = Clamp(-c / a, 0.0, 1.0); }
                else {
                    double b = Dot(d1, d2);
                    double denom = a * e - b * b;
                    if (denom > eps) s = Clamp((b * f - c * e) / denom, 0.0, 1.0);
                    else s = 0.0;
                    t = (b * s + f) / e;
                    if (t < 0.0) { t = 0.0; s = Clamp(-c / a, 0.0, 1.0); }
                    else if (t > 1.0) { t = 1.0; s = Clamp((b - c) / a, 0.0, 1.0); }
                }
            }
            cp1 = Add(p1, Mul(d1, s));
            cp2 = Add(q1, Mul(d2, t));
            return Len(Sub(cp1, cp2));
        }

        static double SegmentTriangleDistance(const Vec3& a, const Vec3& b,
            const StaticTri& t, Vec3& ptSeg, Vec3& ptTri) {
            double d0 = Dot(Sub(a, t.a), t.n);
            double d1 = Dot(Sub(b, t.a), t.n);
            if (d0 * d1 < 0.0) {
                double s = d0 / (d0 - d1);
                Vec3 P = Add(a, Mul(Sub(b, a), s));
                if (PointInTriangle(P, t.a, t.b, t.c)) { ptSeg = P; ptTri = P; return 0.0; }
            }
            Vec3 pA = ClosestPointOnTriangle(a, t);
            double best = Len(Sub(a, pA));
            ptSeg = a; ptTri = pA;
            Vec3 pB = ClosestPointOnTriangle(b, t);
            double dE = Len(Sub(b, pB));
            if (dE < best) { best = dE; ptSeg = b; ptTri = pB; }

            Vec3 p1, p2;
            dE = SegmentSegmentDistance(a, b, t.a, t.b, p1, p2);
            if (dE < best) { best = dE; ptSeg = p1; ptTri = p2; }
            dE = SegmentSegmentDistance(a, b, t.b, t.c, p1, p2);
            if (dE < best) { best = dE; ptSeg = p1; ptTri = p2; }
            dE = SegmentSegmentDistance(a, b, t.c, t.a, p1, p2);
            if (dE < best) { best = dE; ptSeg = p1; ptTri = p2; }
            Vec3 q = ClosestPointOnSegment(t.a, a, b);
            dE = Len(Sub(t.a, q)); if (dE < best) { best = dE; ptSeg = q; ptTri = t.a; }
            q = ClosestPointOnSegment(t.b, a, b);
            dE = Len(Sub(t.b, q)); if (dE < best) { best = dE; ptSeg = q; ptTri = t.b; }
            q = ClosestPointOnSegment(t.c, a, b);
            dE = Len(Sub(t.c, q)); if (dE < best) { best = dE; ptSeg = q; ptTri = t.c; }
            return best;
        }

        static void CollideEdgesStatic(Cloth& cloth, const StaticCollision& col,
            SimulateStats& stats) {
            for (const auto& c : cloth.constraints) {
                Particle& pa = cloth.particles[c.a];
                Particle& pb = cloth.particles[c.b];
                if (pa.invMass <= 0.0 && pb.invMass <= 0.0) continue;
                const double er = 0.5 * (pa.radius + pb.radius);
                Vec3 mn = Sub(MinV(pa.x, pb.x), Vec3(er, er, er));
                Vec3 mx = Add(MaxV(pa.x, pb.x), Vec3(er, er, er));
                int cx0 = (int)std::floor((mn.x - col.origin.x) / col.cellSize);
                int cy0 = (int)std::floor((mn.y - col.origin.y) / col.cellSize);
                int cz0 = (int)std::floor((mn.z - col.origin.z) / col.cellSize);
                int cx1 = (int)std::floor((mx.x - col.origin.x) / col.cellSize);
                int cy1 = (int)std::floor((mx.y - col.origin.y) / col.cellSize);
                int cz1 = (int)std::floor((mx.z - col.origin.z) / col.cellSize);
                std::vector<int> cand;
                for (int x = cx0; x <= cx1; ++x)
                    for (int y = cy0; y <= cy1; ++y)
                        for (int z = cz0; z <= cz1; ++z) {
                            auto it = col.grid.find(CellKey(x, y, z));
                            if (it != col.grid.end())
                                cand.insert(cand.end(), it->second.begin(), it->second.end());
                        }
                std::sort(cand.begin(), cand.end());
                cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
                for (int tid : cand) {
                    const StaticTri& st = col.tris[tid];
                    stats.lineTriTests++;
                    Vec3 ptSeg, ptTri;
                    double dist = SegmentTriangleDistance(pa.x, pb.x, st, ptSeg, ptTri);
                    if (dist < er) {
                        stats.lineTriHits++;
                        Vec3 nrm = (dist > 1e-12) ? Mul(Sub(ptSeg, ptTri), 1.0 / dist) : st.n;
                        double corr = er - dist;
                        Vec3 ab = Sub(pb.x, pa.x);
                        double lenSq = LenSq(ab);
                        double s = 0.5;
                        if (lenSq > 1e-14) s = Clamp(Dot(Sub(ptSeg, pa.x), ab) / lenSq, 0.0, 1.0);
                        double wsum = pa.invMass + pb.invMass;
                        if (wsum < 1e-12) continue;
                        pa.x = Add(pa.x, Mul(nrm, corr * (1.0 - s) * pa.invMass / wsum));
                        pb.x = Add(pb.x, Mul(nrm, corr * s * pb.invMass / wsum));
                    }
                }
            }
        }

        // ---------------- Point-triangle CCD ----------------
        static double PointTriDist(const Vec3& p, const StaticTri& t) {
            return Len(Sub(p, ClosestPointOnTriangle(p, t)));
        }

        static bool SweptSphereTriContact(const Vec3& p0, const Vec3& p1, double r,
            const StaticTri& tri, double& outT, Vec3& outContact, Vec3& outNormal) {
            const Vec3 disp = Sub(p1, p0);
            const double d0 = PointTriDist(p0, tri);
            if (d0 <= r) {
                outT = 0.0;
                outContact = ClosestPointOnTriangle(p0, tri);
                Vec3 diff = Sub(p0, outContact);
                double len = Len(diff);
                outNormal = (len > 1e-12) ? Mul(diff, 1.0 / len) : tri.n;
                return true;
            }
            if (LenSq(disp) < 1e-20) return false;
            double lo = 0.0, hi = 1.0;
            for (int it = 0; it < 80; ++it) {
                const double m1 = lo + (hi - lo) / 3.0;
                const double m2 = hi - (hi - lo) / 3.0;
                const double f1 = PointTriDist(Add(p0, Mul(disp, m1)), tri);
                const double f2 = PointTriDist(Add(p0, Mul(disp, m2)), tri);
                if (f1 < f2) hi = m2; else lo = m1;
            }
            const double tmin = 0.5 * (lo + hi);
            const double dmin = PointTriDist(Add(p0, Mul(disp, tmin)), tri);
            if (dmin > r) return false;
            double a = 0.0, b = tmin;
            for (int it = 0; it < 80; ++it) {
                const double mid = 0.5 * (a + b);
                const double d = PointTriDist(Add(p0, Mul(disp, mid)), tri);
                if (d <= r) b = mid; else a = mid;
            }
            outT = b;
            const Vec3 P = Add(p0, Mul(disp, outT));
            outContact = ClosestPointOnTriangle(P, tri);
            Vec3 diff = Sub(P, outContact);
            const double len = Len(diff);
            outNormal = (len > 1e-12) ? Mul(diff, 1.0 / len) : tri.n;
            return true;
        }

        static void CollideStaticCCD(Particle& p, const StaticCollision& col,
            Vec3& normal, SimulateStats& stats) {
            if (LenSq(Sub(p.x, p.oldX)) < 1e-20) { CollideStatic(p, col, normal, stats); return; }
            Vec3 mn = Sub(MinV(p.oldX, p.x), Vec3(p.radius, p.radius, p.radius));
            Vec3 mx = Add(MaxV(p.oldX, p.x), Vec3(p.radius, p.radius, p.radius));
            int cx0 = (int)std::floor((mn.x - col.origin.x) / col.cellSize);
            int cy0 = (int)std::floor((mn.y - col.origin.y) / col.cellSize);
            int cz0 = (int)std::floor((mn.z - col.origin.z) / col.cellSize);
            int cx1 = (int)std::floor((mx.x - col.origin.x) / col.cellSize);
            int cy1 = (int)std::floor((mx.y - col.origin.y) / col.cellSize);
            int cz1 = (int)std::floor((mx.z - col.origin.z) / col.cellSize);
            std::vector<int> cand;
            for (int x = cx0; x <= cx1; ++x)
                for (int y = cy0; y <= cy1; ++y)
                    for (int z = cz0; z <= cz1; ++z) {
                        auto it = col.grid.find(CellKey(x, y, z));
                        if (it != col.grid.end())
                            cand.insert(cand.end(), it->second.begin(), it->second.end());
                    }
            std::sort(cand.begin(), cand.end());
            cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
            double bestT = 1e30;
            Vec3 bestContact(0, 0, 0), bestNormal(0, 0, 0);
            bool any = false;
            for (int tid : cand) {
                const StaticTri& st = col.tris[tid];
                stats.ccdTests++;
                double t; Vec3 contact, nrm;
                if (SweptSphereTriContact(p.oldX, p.x, p.radius, st, t, contact, nrm)) {
                    stats.ccdHits++;
                    if (t < bestT) { bestT = t; bestContact = contact; bestNormal = nrm; any = true; }
                }
            }
            if (any) {
                p.x = Add(bestContact, Mul(bestNormal, p.radius));
                normal = bestNormal;
            }
        }

        // ---------------- Point-point self collision CCD ----------------
        static void SelfCollideCCD(Cloth& cloth, SimulateStats& stats) {
            const double cell = std::max(cloth.radius * 2.0, 1e-3);
            std::unordered_map<long long, std::vector<int>> grid;
            auto putCell = [&](const Vec3& pos, int i) {
                int cx = (int)std::floor(pos.x / cell);
                int cy = (int)std::floor(pos.y / cell);
                int cz = (int)std::floor(pos.z / cell);
                grid[CellKey(cx, cy, cz)].push_back(i);
                };
            for (int i = 0; i < (int)cloth.particles.size(); ++i) {
                putCell(cloth.particles[i].oldX, i);
                putCell(cloth.particles[i].x, i);
            }
            for (int i = 0; i < (int)cloth.particles.size(); ++i) {
                Particle& pi = cloth.particles[i];
                if (pi.invMass <= 0.0) continue;
                Vec3 mn = Sub(MinV(pi.oldX, pi.x), Vec3(pi.radius, pi.radius, pi.radius));
                Vec3 mx = Add(MaxV(pi.oldX, pi.x), Vec3(pi.radius, pi.radius, pi.radius));
                int cx0 = (int)std::floor(mn.x / cell), cx1 = (int)std::floor(mx.x / cell);
                int cy0 = (int)std::floor(mn.y / cell), cy1 = (int)std::floor(mx.y / cell);
                int cz0 = (int)std::floor(mn.z / cell), cz1 = (int)std::floor(mx.z / cell);
                std::vector<int> cand;
                for (int x = cx0; x <= cx1; ++x)
                    for (int y = cy0; y <= cy1; ++y)
                        for (int z = cz0; z <= cz1; ++z) {
                            auto it = grid.find(CellKey(x, y, z));
                            if (it != grid.end())
                                cand.insert(cand.end(), it->second.begin(), it->second.end());
                        }
                std::sort(cand.begin(), cand.end());
                cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
                for (int j : cand) {
                    if (j <= i) continue;
                    Particle& pj = cloth.particles[j];
                    if (pj.invMass <= 0.0) continue;
                    const double rsum = pi.radius + pj.radius;
                    const Vec3 rel0 = Sub(pj.oldX, pi.oldX);
                    const Vec3 rel1 = Sub(pj.x, pi.x);
                    stats.ccdSelfTests++;
                    const double d0 = LenSq(rel0);
                    if (d0 < rsum * rsum) {
                        stats.ccdSelfHits++;
                        double dist = std::sqrt(std::max(d0, 1e-20));
                        Vec3 n = (dist > 1e-12) ? Mul(rel0, 1.0 / dist) : Vec3(0.001, 0, 0);
                        double corr = 0.5 * (rsum - dist);
                        double wsum = pi.invMass + pj.invMass;
                        if (wsum < 1e-12) continue;
                        pi.x = Sub(pi.x, Mul(n, corr * pi.invMass / wsum));
                        pj.x = Add(pj.x, Mul(n, corr * pj.invMass / wsum));
                        continue;
                    }
                    const Vec3 D = Sub(rel1, rel0);
                    const double a = LenSq(D);
                    if (a < 1e-20) continue;
                    const double b = 2.0 * Dot(rel0, D);
                    const double c = d0 - rsum * rsum;
                    const double disc = b * b - 4.0 * a * c;
                    if (disc < 0.0) continue;
                    const double sq = std::sqrt(disc);
                    double t = (-b - sq) / (2.0 * a);
                    if (t < 0.0) t = (-b + sq) / (2.0 * a);
                    if (t < 0.0 || t > 1.0) continue;
                    stats.ccdSelfHits++;
                    const Vec3 contact = Add(rel0, Mul(D, t));
                    double clen = Len(contact);
                    if (clen < 1e-12) { clen = 1e-12; }
                    const Vec3 n = Mul(contact, 1.0 / clen);
                    const double corr = 0.5 * (rsum - clen);
                    double wsum = pi.invMass + pj.invMass;
                    if (wsum < 1e-12) continue;
                    pi.x = Sub(pi.x, Mul(n, corr * pi.invMass / wsum));
                    pj.x = Add(pj.x, Mul(n, corr * pj.invMass / wsum));
                }
            }
        }

        // ---------------- Edge-triangle CCD ----------------
        static double SweptSegmentTriMin(const Vec3& a0, const Vec3& b0,
            const Vec3& dA, const Vec3& dB, const StaticTri& st,
            double& outT, Vec3& outSeg, Vec3& outTri) {
            auto f = [&](double t) {
                Vec3 a = Add(a0, Mul(dA, t));
                Vec3 b = Add(b0, Mul(dB, t));
                Vec3 ps, pt;
                return SegmentTriangleDistance(a, b, st, ps, pt);
                };
            const double phi = 0.6180339887498949;
            double lo = 0.0, hi = 1.0;
            double m1 = hi - phi * (hi - lo);
            double m2 = lo + phi * (hi - lo);
            double f1 = f(m1), f2 = f(m2);
            for (int it = 0; it < 60; ++it) {
                if (f1 < f2) { hi = m2; m2 = m1; f2 = f1; m1 = hi - phi * (hi - lo); f1 = f(m1); }
                else { lo = m1; m1 = m2; f1 = f2; m2 = lo + phi * (hi - lo); f2 = f(m2); }
            }
            const double tmin = 0.5 * (lo + hi);
            const double dmin = f(tmin);
            outT = tmin;
            Vec3 a = Add(a0, Mul(dA, tmin));
            Vec3 b = Add(b0, Mul(dB, tmin));
            SegmentTriangleDistance(a, b, st, outSeg, outTri);
            return dmin;
        }

        static void CollideEdgesStaticCCD(Cloth& cloth, const StaticCollision& col,
            SimulateStats& stats, int K = 8) {
            (void)K;
            for (const auto& c : cloth.constraints) {
                Particle& pa = cloth.particles[c.a];
                Particle& pb = cloth.particles[c.b];
                if (pa.invMass <= 0.0 && pb.invMass <= 0.0) continue;
                const double er = 0.5 * (pa.radius + pb.radius);
                const Vec3 dispA = Sub(pa.x, pa.oldX);
                const Vec3 dispB = Sub(pb.x, pb.oldX);
                const double sweepLen = std::max(Len(dispA), Len(dispB));
                if (sweepLen < er * 0.05) continue;
                Vec3 mn = Sub(MinV(MinV(pa.oldX, pa.x), MinV(pb.oldX, pb.x)), Vec3(er, er, er));
                Vec3 mx = Add(MaxV(MaxV(pa.oldX, pa.x), MaxV(pb.oldX, pb.x)), Vec3(er, er, er));
                int cx0 = (int)std::floor((mn.x - col.origin.x) / col.cellSize);
                int cy0 = (int)std::floor((mn.y - col.origin.y) / col.cellSize);
                int cz0 = (int)std::floor((mn.z - col.origin.z) / col.cellSize);
                int cx1 = (int)std::floor((mx.x - col.origin.x) / col.cellSize);
                int cy1 = (int)std::floor((mx.y - col.origin.y) / col.cellSize);
                int cz1 = (int)std::floor((mx.z - col.origin.z) / col.cellSize);
                std::vector<int> cand;
                for (int x = cx0; x <= cx1; ++x)
                    for (int y = cy0; y <= cy1; ++y)
                        for (int z = cz0; z <= cz1; ++z) {
                            auto it = col.grid.find(CellKey(x, y, z));
                            if (it != col.grid.end())
                                cand.insert(cand.end(), it->second.begin(), it->second.end());
                        }
                std::sort(cand.begin(), cand.end());
                cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
                for (int tid : cand) {
                    const StaticTri& st = col.tris[tid];
                    stats.ccdEdgeTests++;
                    double tBest; Vec3 ps, pt;
                    const double dmin = SweptSegmentTriMin(pa.oldX, pb.oldX, dispA, dispB,
                        st, tBest, ps, pt);
                    if (dmin < er) {
                        stats.ccdEdgeHits++;
                        Vec3 nrm;
                        const double dlen = Len(Sub(ps, pt));
                        nrm = (dlen > 1e-12) ? Mul(Sub(ps, pt), 1.0 / dlen) : st.n;
                        const double corr = er - dmin;
                        const Vec3 aC = Add(pa.oldX, Mul(dispA, tBest));
                        const Vec3 bC = Add(pb.oldX, Mul(dispB, tBest));
                        pa.x = Add(aC, Mul(nrm, corr));
                        pb.x = Add(bC, Mul(nrm, corr));
                    }
                }
            }
        }

        // ---------------- Self collision (discrete) ----------------
        static void SelfCollide(Cloth& cloth, SimulateStats& stats) {
            double cell = std::max(cloth.radius * 2.0, 1e-3);
            std::unordered_map<long long, std::vector<int>> grid;

            for (int i = 0; i < (int)cloth.particles.size(); ++i) {
                const Particle& p = cloth.particles[i];
                int cx = (int)std::floor(p.x.x / cell);
                int cy = (int)std::floor(p.x.y / cell);
                int cz = (int)std::floor(p.x.z / cell);
                grid[CellKey(cx, cy, cz)].push_back(i);
            }

            for (int i = 0; i < (int)cloth.particles.size(); ++i) {
                Particle& pi = cloth.particles[i];
                if (pi.invMass <= 0.0) continue;

                int cx = (int)std::floor(pi.x.x / cell);
                int cy = (int)std::floor(pi.x.y / cell);
                int cz = (int)std::floor(pi.x.z / cell);

                for (int dx = -1; dx <= 1; ++dx)
                    for (int dy = -1; dy <= 1; ++dy)
                        for (int dz = -1; dz <= 1; ++dz) {
                            auto it = grid.find(CellKey(cx + dx, cy + dy, cz + dz));
                            if (it == grid.end()) continue;
                            for (int j : it->second) {
                                if (j <= i) continue;
                                Particle& pj = cloth.particles[j];
                                if (pj.invMass <= 0.0) continue;

                                Vec3 d = Sub(pj.x, pi.x);
                                double dist2 = LenSq(d);
                                double rsum = pi.radius + pj.radius;
                                if (dist2 >= rsum * rsum) continue;

                                stats.selfPairs++;
                                double dist = std::sqrt(dist2);
                                if (dist < 1e-12) { d = Vec3(0.001, 0.0, 0.0); dist = 0.001; }

                                Vec3 n = Mul(d, 1.0 / dist);
                                double corr = 0.5 * (rsum - dist);
                                double wsum = pi.invMass + pj.invMass;
                                if (wsum < 1e-12) continue;

                                pi.x = Sub(pi.x, Mul(n, corr * pi.invMass / wsum));
                                pj.x = Add(pj.x, Mul(n, corr * pj.invMass / wsum));
                            }
                        }
            }
        }
    }
}
#pragma warning(pop)
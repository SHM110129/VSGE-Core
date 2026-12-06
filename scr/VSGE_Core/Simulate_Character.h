#pragma once
#include "BasicHeaders.h"
#include "Config_Sim.h"
#include "Simulate_Type.h"
#include "Simulate_Collision.h"
#include "Simulate_Rigid.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- character collision (migrated from Simulation; the old library is frozen and this is the new source of truth).
// Covers: world-space capsules, soft body vs capsule (discrete plus CCD), capsule vs capsule, and Pro bone bounds vs rigid body.
namespace Mathematics_and_Physics {
    namespace Simulate {
        namespace Cfg = Mathematics_and_Physics::Config;

        // World-space capsule (fast-mode character collider)
        struct WorldCapsule {
            Vec3 a, b;
            double radius;
            int ownerIndex;   // Index into scene.dynamicObjects; -1 = none (the pushed-out position is not written back)
            WorldCapsule() : a(0.0, 0.0, 0.0), b(0.0, 1.0, 0.0), radius(0.1), ownerIndex(-1) {}
        };

        // Local capsule plus character world TRS -> world capsule (intrinsic XYZ, consistent with SceneData::TransformPoint)
        static void TransformCharacterCapsules(
            const std::vector<SceneData::CollisionCapsule>& local,
            const Vec3& position, const Vec3& rotation, const Vec3& scale,
            std::vector<WorldCapsule>& out, int ownerIndex = -1) {
            out.clear();
            out.reserve(local.size());
            for (const auto& c : local) {
                WorldCapsule w;
                w.a = SceneData::TransformPoint(c.a, position, rotation, scale);
                w.b = SceneData::TransformPoint(c.b, position, rotation, scale);
                // The radius is approximated under uniform scaling (character scale is usually uniform; the largest component is used otherwise)
                const double s = std::max(std::max(std::fabs(scale.x), std::fabs(scale.y)), std::fabs(scale.z));
                w.radius = c.radius * s;
                w.ownerIndex = ownerIndex;
                out.push_back(w);
            }
        }

        // Capsule collision: soft-body particles vs capsules (spatial hash plus point-capsule push-out, writing back particle positions)
        static void CollideCapsules(Cloth& cloth, const std::vector<WorldCapsule>& capsules,
            const Cfg::SimCfg& cfg, SimulateStats& stats) {
            if (!cfg.character.capsuleCollision || capsules.empty()) return;
            const double cell = std::max(cfg.cloth.collisionRadius * 2.0, 1e-3);
            std::unordered_map<long long, std::vector<int>> grid;
            for (int i = 0; i < (int)capsules.size(); ++i) {
                const WorldCapsule& c = capsules[i];
                Vec3 pad(c.radius, c.radius, c.radius);
                Vec3 mn = Sub(MinV(c.a, c.b), pad);
                Vec3 mx = Add(MaxV(c.a, c.b), pad);
                int cx0 = (int)std::floor(mn.x / cell), cx1 = (int)std::floor(mx.x / cell);
                int cy0 = (int)std::floor(mn.y / cell), cy1 = (int)std::floor(mx.y / cell);
                int cz0 = (int)std::floor(mn.z / cell), cz1 = (int)std::floor(mx.z / cell);
                for (int cx = cx0; cx <= cx1; ++cx)
                    for (int cy = cy0; cy <= cy1; ++cy)
                        for (int cz = cz0; cz <= cz1; ++cz)
                            grid[CellKey(cx, cy, cz)].push_back(i);
            }
            for (auto& p : cloth.particles) {
                if (p.invMass <= 0.0) continue;
                int cx = (int)std::floor(p.x.x / cell);
                int cy = (int)std::floor(p.x.y / cell);
                int cz = (int)std::floor(p.x.z / cell);
                int span = (int)std::ceil(p.radius / cell) + 1;
                std::vector<int> cand;
                for (int dx = -span; dx <= span; ++dx)
                    for (int dy = -span; dy <= span; ++dy)
                        for (int dz = -span; dz <= span; ++dz) {
                            auto it = grid.find(CellKey(cx + dx, cy + dy, cz + dz));
                            if (it != grid.end())
                                cand.insert(cand.end(), it->second.begin(), it->second.end());
                        }
                std::sort(cand.begin(), cand.end());
                cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
                for (int ci : cand) {
                    const WorldCapsule& cap = capsules[ci];
                    stats.rigidTests++;
                    Vec3 closest = ClosestPointOnSegment(p.x, cap.a, cap.b);
                    Vec3 diff = Sub(p.x, closest);
                    double dist = Len(diff);
                    const double rsum = cap.radius + p.radius;
                    if (dist < rsum) {
                        Vec3 n = (dist > 1e-12) ? Mul(diff, 1.0 / dist) : Vec3(0.0, 1.0, 0.0);
                        p.x = Add(closest, Mul(n, rsum));
                        stats.rigidHits++;
                    }
                }
            }
        }

        // Swept point vs capsule: finds the earliest contact time within [0,1] and the contact normal.
        // R = capsule radius plus particle radius; p0 -> p1 is the particle center motion (that is, oldX -> x).
        static bool SweptPointCapsule(const Vec3& p0, const Vec3& p1,
            const Vec3& a, const Vec3& b, double R, double& tHit, Vec3& nrm) {
            const Vec3 d = Sub(p1, p0);
            if (LenSq(d) < 1e-20) {
                const Vec3 closest = ClosestPointOnSegment(p0, a, b);
                const Vec3 diff = Sub(p0, closest);
                const double dist = Len(diff);
                if (dist < R) {
                    tHit = 0.0;
                    nrm = (dist > 1e-12) ? Mul(diff, 1.0 / dist) : Vec3(0.0, 1.0, 0.0);
                    return true;
                }
                return false;
            }
            double best = 2.0;
            bool found = false;
            Vec3 bestN(0.0, 1.0, 0.0);
            auto consider = [&](double t, const Vec3& n) {
                if (t >= 0.0 && t <= 1.0 && t < best) { best = t; bestN = n; found = true; }
                };
            // Spherical cap: |p(t) - center|^2 = R^2
            auto capCandidates = [&](const Vec3& center) {
                const Vec3 w = Sub(p0, center);
                const double A = LenSq(d), B = 2.0 * Dot(w, d), C = LenSq(w) - R * R;
                if (std::fabs(A) < 1e-18) return;
                const double disc = B * B - 4.0 * A * C;
                if (disc < 0.0) return;
                const double sq = std::sqrt(disc);
                double t0 = (-B - sq) / (2.0 * A), t1 = (-B + sq) / (2.0 * A);
                if (t0 > t1) std::swap(t0, t1);
                for (double t : { t0, t1 }) {
                    if (t < 0.0 || t > 1.0) continue;
                    const Vec3 cp = Add(p0, Mul(d, t));
                    const Vec3 diff = Sub(cp, center);
                    const double dist = Len(diff);
                    consider(t, (dist > 1e-12) ? Mul(diff, 1.0 / dist) : Vec3(0.0, 1.0, 0.0));
                }
                };
            capCandidates(a);
            capCandidates(b);

            // Side of the finite cylinder: |perp(p(t))|^2 = R^2 and the axial projection lies in [0, lenAxis]
            const Vec3 m = Sub(b, a);
            const double len2 = LenSq(m);
            if (len2 > 1e-12) {
                const double lenAxis = std::sqrt(len2);
                const Vec3 u = Mul(m, 1.0 / lenAxis);
                const Vec3 w = Sub(p0, a);
                const Vec3 wPerp = Sub(w, Mul(u, Dot(w, u)));
                const Vec3 dPerp = Sub(d, Mul(u, Dot(d, u)));
                const double A = LenSq(dPerp), B = 2.0 * Dot(wPerp, dPerp), C = LenSq(wPerp) - R * R;
                if (std::fabs(A) > 1e-18) {
                    const double disc = B * B - 4.0 * A * C;
                    if (disc >= 0.0) {
                        const double sq = std::sqrt(disc);
                        double t0 = (-B - sq) / (2.0 * A), t1 = (-B + sq) / (2.0 * A);
                        if (t0 > t1) std::swap(t0, t1);
                        for (double t : { t0, t1 }) {
                            if (t < 0.0 || t > 1.0) continue;
                            const Vec3 cp = Add(p0, Mul(d, t));
                            const double axial = Dot(Sub(cp, a), u);
                            if (axial < -1e-12 || axial > lenAxis + 1e-12) continue;
                            const Vec3 perp = Sub(Sub(cp, a), Mul(u, axial));
                            const double dist = Len(perp);
                            consider(t, (dist > 1e-12) ? Mul(perp, 1.0 / dist) : Vec3(0.0, 1.0, 0.0));
                        }
                    }
                }
                else if (std::fabs(B) > 1e-18) {
                    const double t = -C / B;
                    if (t >= 0.0 && t <= 1.0) {
                        const Vec3 cp = Add(p0, Mul(d, t));
                        const double axial = Dot(Sub(cp, a), u);
                        if (axial >= -1e-12 && axial <= lenAxis + 1e-12) {
                            const Vec3 perp = Sub(Sub(cp, a), Mul(u, axial));
                            const double dist = Len(perp);
                            consider(t, (dist > 1e-12) ? Mul(perp, 1.0 / dist) : Vec3(0.0, 1.0, 0.0));
                        }
                    }
                }
            }
            if (!found) return false;
            tHit = best;
            nrm = bestN;
            return true;
        }

        // Capsule collision (CCD version): the soft-body particle is swept from oldX to x and its position is rewound to the contact time on a hit.
        static void CollideCapsulesCCD(Cloth& cloth, const std::vector<WorldCapsule>& capsules,
            const Cfg::SimCfg& cfg, SimulateStats& stats) {
            if (!cfg.character.capsuleCollision || capsules.empty()) return;
            const double cell = std::max(cfg.cloth.collisionRadius * 2.0, 1e-3);
            std::unordered_map<long long, std::vector<int>> grid;
            for (int i = 0; i < (int)capsules.size(); ++i) {
                const WorldCapsule& c = capsules[i];
                Vec3 pad(c.radius, c.radius, c.radius);
                Vec3 mn = Sub(MinV(c.a, c.b), pad);
                Vec3 mx = Add(MaxV(c.a, c.b), pad);
                int cx0 = (int)std::floor(mn.x / cell), cx1 = (int)std::floor(mx.x / cell);
                int cy0 = (int)std::floor(mn.y / cell), cy1 = (int)std::floor(mx.y / cell);
                int cz0 = (int)std::floor(mn.z / cell), cz1 = (int)std::floor(mx.z / cell);
                for (int cx = cx0; cx <= cx1; ++cx)
                    for (int cy = cy0; cy <= cy1; ++cy)
                        for (int cz = cz0; cz <= cz1; ++cz)
                            grid[CellKey(cx, cy, cz)].push_back(i);
            }
            for (auto& p : cloth.particles) {
                if (p.invMass <= 0.0) continue;
                const double sweepLen = Len(Sub(p.x, p.oldX));
                if (sweepLen < cfg.cloth.collisionRadius * 0.05) continue;

                Vec3 mn = Sub(MinV(p.oldX, p.x), Vec3(p.radius, p.radius, p.radius));
                Vec3 mx = Add(MaxV(p.oldX, p.x), Vec3(p.radius, p.radius, p.radius));
                int cx0 = (int)std::floor(mn.x / cell), cx1 = (int)std::floor(mx.x / cell);
                int cy0 = (int)std::floor(mn.y / cell), cy1 = (int)std::floor(mx.y / cell);
                int cz0 = (int)std::floor(mn.z / cell), cz1 = (int)std::floor(mx.z / cell);
                int span = (int)std::ceil(p.radius / cell) + 1;
                std::vector<int> cand;
                for (int cx = cx0; cx <= cx1; ++cx)
                    for (int cy = cy0; cy <= cy1; ++cy)
                        for (int cz = cz0; cz <= cz1; ++cz)
                            for (int dx = -span; dx <= span; ++dx)
                                for (int dy = -span; dy <= span; ++dy)
                                    for (int dz = -span; dz <= span; ++dz) {
                                        auto it = grid.find(CellKey(cx + dx, cy + dy, cz + dz));
                                        if (it != grid.end())
                                            cand.insert(cand.end(), it->second.begin(), it->second.end());
                                    }
                std::sort(cand.begin(), cand.end());
                cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
                for (int ci : cand) {
                    const WorldCapsule& cap = capsules[ci];
                    stats.ccdCapsuleTests++;
                    double t = 1.0;
                    Vec3 nrm;
                    const double R = cap.radius + p.radius;
                    if (SweptPointCapsule(p.oldX, p.x, cap.a, cap.b, R, t, nrm)) {
                        p.x = Add(p.oldX, Mul(Sub(p.x, p.oldX), t));   // Rewind to the first contact time
                        stats.ccdCapsuleHits++;
                        break;   // Stop after the first hit in this substep and let the remaining constraints run
                    }
                }
            }
        }

        // Capsule vs capsule: segment-to-segment distance test plus bidirectional separation (each side is pushed half way and the displacement is written back to the owner position).
        static void CollideCapsuleCapsules(SceneData::Scene& scene,
            std::vector<WorldCapsule>& capsules, const Cfg::SimCfg& cfg, SimulateStats& stats) {
            if (!cfg.character.capsuleCollision) return;
            for (size_t i = 0; i < capsules.size(); ++i) {
                for (size_t j = i + 1; j < capsules.size(); ++j) {
                    stats.rigidTests++;
                    Vec3 cp1, cp2;
                    const double dist = SegmentSegmentDistance(capsules[i].a, capsules[i].b,
                        capsules[j].a, capsules[j].b, cp1, cp2);
                    const double rsum = capsules[i].radius + capsules[j].radius;
                    if (dist >= rsum) continue;
                    const Vec3 n = (dist > 1e-12) ? Mul(Sub(cp2, cp1), 1.0 / dist) : Vec3(1.0, 0.0, 0.0);
                    const double overlap = rsum - dist;
                    const Vec3 pushI = Mul(n, -overlap * 0.5);
                    const Vec3 pushJ = Mul(n, overlap * 0.5);
                    capsules[i].a = Add(capsules[i].a, pushI);
                    capsules[i].b = Add(capsules[i].b, pushI);
                    capsules[j].a = Add(capsules[j].a, pushJ);
                    capsules[j].b = Add(capsules[j].b, pushJ);
                    if (capsules[i].ownerIndex >= 0 && capsules[i].ownerIndex < (int)scene.dynamicObjects.size())
                        scene.dynamicObjects[(size_t)capsules[i].ownerIndex].position =
                        Add(scene.dynamicObjects[(size_t)capsules[i].ownerIndex].position, pushI);
                    if (capsules[j].ownerIndex >= 0 && capsules[j].ownerIndex < (int)scene.dynamicObjects.size())
                        scene.dynamicObjects[(size_t)capsules[j].ownerIndex].position =
                        Add(scene.dynamicObjects[(size_t)capsules[j].ownerIndex].position, pushJ);
                    stats.rigidHits++;
                }
            }
        }

        // Bone bounds: local ConvexProxy plus character world TRS -> world ConvexShape
        static void TransformBoneBoundsWorld(
            const std::vector<SceneData::ConvexProxy>& localBounds,
            const Vec3& position, const Vec3& rotation, const Vec3& scale,
            std::vector<ConvexShape>& out) {
            out.clear();
            out.reserve(localBounds.size());
            for (const auto& bb : localBounds) {
                ConvexShape sh;
                sh.verts.reserve(bb.verts.size());
                for (const auto& v : bb.verts)
                    sh.verts.push_back(SceneData::TransformPoint(v, position, rotation, scale));
                sh.tris = bb.tris;
                out.push_back(std::move(sh));
            }
        }

        // Bone bounds vs rigid body: single-pair SAT (both bone and rigid are already translated to their own origin, and offset is the world offset from A to B)
        static bool CollideBoneBoundsRigidPair(const ConvexShape& bone, const ConvexShape& rigid,
            const Vec3& offset, Vec3& mtv, double& overlap) {
            if (ConvexSeparated(bone, rigid, offset)) return false;
            overlap = ConvexOverlapMTV(bone, rigid, offset, mtv);
            if (overlap <= 0.0 || LenSq(mtv) < 1e-20) return false;
            if (Dot(mtv, offset) < 0.0) mtv = Neg(mtv);
            return true;
        }
    }
}
#pragma warning(pop)
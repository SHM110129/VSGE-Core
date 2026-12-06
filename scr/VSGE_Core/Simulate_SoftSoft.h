#pragma once
#include "BasicHeaders.h"
#include "Simulate_Type.h"
#include "Simulate_Rigid.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- soft body against soft body across objects via point-triangle tests (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {
        namespace Cfg = Mathematics_and_Physics::Config;

        struct SoftTriStore {
            std::vector<int> triObj;
            std::vector<Vec3> va, vb, vc, vn;
            double cellSize;
            std::unordered_map<long long, std::vector<int>> grid;
            SoftTriStore() : cellSize(0.1) {}
        };

        static void BuildSoftTriStore(const SceneData::Scene& scene,
            const std::vector<int>& softIdx, const std::vector<Cloth>& cloths,
            const Cfg::SimCfg& cfg, SoftTriStore& out) {
            out.triObj.clear(); out.va.clear(); out.vb.clear(); out.vc.clear(); out.vn.clear();
            out.grid.clear();
            out.cellSize = std::max(cfg.cloth.collisionRadius * 2.0, 1e-3);
            for (int k = 0; k < (int)softIdx.size(); ++k) {
                const auto& obj = scene.dynamicObjects[softIdx[k]];
                const Cloth& cloth = cloths[k];
                for (const auto& tri : obj.indices) {
                    if (tri.a < 0 || tri.a >= (int)cloth.particles.size() ||
                        tri.b < 0 || tri.b >= (int)cloth.particles.size() ||
                        tri.c < 0 || tri.c >= (int)cloth.particles.size()) continue;
                    Vec3 a = cloth.particles[tri.a].x;
                    Vec3 b = cloth.particles[tri.b].x;
                    Vec3 c = cloth.particles[tri.c].x;
                    Vec3 n = Cross(Sub(b, a), Sub(c, a));
                    double len = Len(n);
                    if (len < 1e-12) continue;
                    out.triObj.push_back(k);
                    out.va.push_back(a); out.vb.push_back(b); out.vc.push_back(c);
                    out.vn.push_back(Mul(n, 1.0 / len));
                }
            }
            for (int t = 0; t < (int)out.va.size(); ++t) {
                Vec3 pad(cfg.cloth.collisionRadius, cfg.cloth.collisionRadius, cfg.cloth.collisionRadius);
                Vec3 mn = Sub(MinV(MinV(out.va[t], out.vb[t]), out.vc[t]), pad);
                Vec3 mx = Add(MaxV(MaxV(out.va[t], out.vb[t]), out.vc[t]), pad);
                int cx0 = (int)std::floor(mn.x / out.cellSize);
                int cy0 = (int)std::floor(mn.y / out.cellSize);
                int cz0 = (int)std::floor(mn.z / out.cellSize);
                int cx1 = (int)std::floor(mx.x / out.cellSize);
                int cy1 = (int)std::floor(mx.y / out.cellSize);
                int cz1 = (int)std::floor(mx.z / out.cellSize);
                for (int cx = cx0; cx <= cx1; ++cx)
                    for (int cy = cy0; cy <= cy1; ++cy)
                        for (int cz = cz0; cz <= cz1; ++cz)
                            out.grid[CellKey(cx, cy, cz)].push_back(t);
            }
        }

        static void CollideSoftSoft(Cloth& cloth, int objIdx, const SoftTriStore& store,
            SimulateStats& stats) {
            for (auto& p : cloth.particles) {
                if (p.invMass <= 0.0) continue;
                int cx = (int)std::floor(p.x.x / store.cellSize);
                int cy = (int)std::floor(p.x.y / store.cellSize);
                int cz = (int)std::floor(p.x.z / store.cellSize);
                int span = (int)std::ceil(p.radius / store.cellSize) + 1;
                std::vector<int> cand;
                for (int dx = -span; dx <= span; ++dx)
                    for (int dy = -span; dy <= span; ++dy)
                        for (int dz = -span; dz <= span; ++dz) {
                            auto it = store.grid.find(CellKey(cx + dx, cy + dy, cz + dz));
                            if (it != store.grid.end())
                                cand.insert(cand.end(), it->second.begin(), it->second.end());
                        }
                std::sort(cand.begin(), cand.end());
                cand.erase(std::unique(cand.begin(), cand.end()), cand.end());
                for (int tid : cand) {
                    if (store.triObj[tid] == objIdx) continue;
                    stats.softSoftTests++;
                    Vec3 closest = ClosestPointOnTriGeneric(p.x, store.va[tid], store.vb[tid], store.vc[tid]);
                    Vec3 diff = Sub(p.x, closest);
                    double dist = Len(diff);
                    if (dist < p.radius) {
                        Vec3 n = (dist > 1e-12) ? Mul(diff, 1.0 / dist) : store.vn[tid];
                        p.x = Add(closest, Mul(n, p.radius));
                        stats.softSoftHits++;
                    }
                }
            }
        }
    }
}
#pragma warning(pop)
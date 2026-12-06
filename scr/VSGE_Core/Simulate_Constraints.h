#pragma once
#include "BasicHeaders.h"
#include "Config_Sim.h"
#include "Simulate_Type.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- PBD constraints (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {
        namespace Cfg = Mathematics_and_Physics::Config;

        static void SolveConstraint(Particle& a, Particle& b, const Constraint& c) {
            Vec3 d = Sub(b.x, a.x);
            double len = Len(d);
            if (len < 1e-12) return;

            double w = a.invMass + b.invMass;
            if (w < 1e-12) return;

            Vec3 n = Mul(d, 1.0 / len);
            double C = len - c.rest;
            double lambda = -C / (w + c.compliance);
            Vec3 corr = Mul(n, lambda);

            a.x = Sub(a.x, Mul(corr, a.invMass));
            b.x = Add(b.x, Mul(corr, b.invMass));
        }

        // Builds bending and shear constraints from the shared edges of the triangle mesh (a distance-constraint approximation that reuses SolveConstraint).
        // For each shared edge (a,b) and its two opposite vertices c,d: bending = |c-d|; shear = |a-d| and |b-c|.
        // Compliance comes from Config::SimClothCfg.bendCompliance / shearCompliance.
        static void BuildBendShearConstraints(const SceneData::DynamicObject& obj,
            const Cloth& cloth, const Cfg::SimClothCfg& clothCfg,
            std::vector<Constraint>& bend, std::vector<Constraint>& shear) {
            bend.clear(); shear.clear();
            std::map<std::pair<int, int>, std::vector<int>> edgeTris;
            for (int t = 0; t < (int)obj.indices.size(); ++t) {
                const Int3& tri = obj.indices[t];
                int v[3] = { tri.a, tri.b, tri.c };
                for (int k = 0; k < 3; ++k) {
                    int u = v[k], w = v[(k + 1) % 3];
                    if (u > w) std::swap(u, w);
                    edgeTris[std::make_pair(u, w)].push_back(t);
                }
            }
            for (const auto& kv : edgeTris) {
                const std::vector<int>& tris = kv.second;
                if (tris.size() != 2) continue;
                const int a = kv.first.first, b = kv.first.second;
                const Int3& t1 = obj.indices[tris[0]];
                const Int3& t2 = obj.indices[tris[1]];
                int c = -1;
                for (int v : { t1.a, t1.b, t1.c }) if (v != a && v != b) c = v;
                int d = -1;
                for (int v : { t2.a, t2.b, t2.c }) if (v != a && v != b) d = v;
                if (c < 0 || d < 0) continue;

                Constraint bc;
                bc.a = c; bc.b = d;
                bc.rest = Len(Sub(cloth.particles[c].x, cloth.particles[d].x));
                bc.compliance = clothCfg.bendCompliance;
                bend.push_back(bc);

                Constraint s1;
                s1.a = a; s1.b = d;
                s1.rest = Len(Sub(cloth.particles[a].x, cloth.particles[d].x));
                s1.compliance = clothCfg.shearCompliance;
                shear.push_back(s1);

                Constraint s2;
                s2.a = b; s2.b = c;
                s2.rest = Len(Sub(cloth.particles[b].x, cloth.particles[c].x));
                s2.compliance = clothCfg.shearCompliance;
                shear.push_back(s2);
            }
        }
    }
}
#pragma warning(pop)
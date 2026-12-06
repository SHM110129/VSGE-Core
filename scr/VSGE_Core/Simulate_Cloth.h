#pragma once
#include "BasicHeaders.h"
#include "Config_Sim.h"
#include "Simulate_Type.h"
#include "Simulate_Constraints.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- cloth extraction / write-back / energy diagnostics (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {
        namespace Cfg = Mathematics_and_Physics::Config;

        static Cloth ClothFromObject(const SceneData::DynamicObject& obj,
            const Cfg::SimCfg& cfg) {
            Cloth cloth;
            size_t n = obj.vertices.size();
            cloth.particles.resize(n);

            double maxR = cfg.cloth.collisionRadius;
            for (size_t i = 0; i < n; ++i) {
                Particle& p = cloth.particles[i];
                p.x = obj.vertices[i];
                p.oldX = p.x;
                p.v = (i < obj.velocities.size()) ? obj.velocities[i] : Vec3(0.0, 0.0, 0.0);
                p.invMass = (i < obj.invMass.size()) ? obj.invMass[i] : 1.0;
                p.radius = (i < obj.radius.size() && obj.radius[i] > 0.0)
                    ? obj.radius[i] : cfg.cloth.collisionRadius;
                if (p.radius > maxR) maxR = p.radius;
            }
            cloth.radius = maxR;

            std::vector<std::pair<int, int>> edges;
            for (const auto& tri : obj.indices) {
                int a = tri.a, b = tri.b, c = tri.c;
                edges.push_back(std::make_pair(std::min(a, b), std::max(a, b)));
                edges.push_back(std::make_pair(std::min(b, c), std::max(b, c)));
                edges.push_back(std::make_pair(std::min(c, a), std::max(c, a)));
            }
            std::sort(edges.begin(), edges.end());
            edges.erase(std::unique(edges.begin(), edges.end()), edges.end());

            cloth.constraints.reserve(edges.size());
            for (const auto& e : edges) {
                Constraint c;
                c.a = e.first;
                c.b = e.second;
                c.rest = Len(Sub(cloth.particles[c.a].x, cloth.particles[c.b].x));
                c.compliance = cfg.cloth.stretchCompliance;
                cloth.constraints.push_back(c);
            }
            BuildBendShearConstraints(obj, cloth, cfg.cloth,
                cloth.bendConstraints, cloth.shearConstraints);
            return cloth;
        }

        static void WriteClothToObject(const Cloth& cloth, SceneData::DynamicObject& obj) {
            size_t n = cloth.particles.size();
            if (obj.vertices.size() != n) obj.vertices.resize(n);
            if (obj.velocities.size() != n) obj.velocities.resize(n, Vec3(0.0, 0.0, 0.0));
            for (size_t i = 0; i < n; ++i) {
                obj.vertices[i] = cloth.particles[i].x;
                obj.velocities[i] = cloth.particles[i].v;
            }
        }

        // Energy diagnostics (Kahan summation): soft-body kinetic energy plus gravitational potential energy
        static double ClothEnergy(const Cloth& cloth, const Cfg::SimCfg& cfg) {
            const double g = -cfg.solver.gravity.y;
            double ke = 0.0, pe = 0.0, cke = 0.0, cpe = 0.0;
            for (const auto& p : cloth.particles) {
                if (p.invMass <= 0.0) continue;
                const double m = 1.0 / p.invMass;
                const double y1 = 0.5 * m * LenSq(p.v) - cke;
                const double t1 = ke + y1;
                cke = (t1 - ke) - y1; ke = t1;
                const double y2 = m * g * p.x.y - cpe;
                const double t2 = pe + y2;
                cpe = (t2 - pe) - y2; pe = t2;
            }
            return ke + pe;
        }
    }
}
#pragma warning(pop)
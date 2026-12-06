#pragma once
#include "BasicHeaders.h"
#include "Config_Sim.h"
#include "Simulate_Type.h"
#include "Simulate_Collision.h"
#include "Simulate_Rigid.h"
#include "Simulate_SoftSoft.h"
#include "Simulate_Character.h"
#include "Simulate_Cloth.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- main entry / substeps / statistics / spring attachments (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {
        namespace Cfg = Mathematics_and_Physics::Config;

        static void SimulateSubstep(Cloth& cloth, const Cfg::SimCfg& cfg, double h,
            const StaticCollision& staticCol, const RigidProxyCollision* rigidCol,
            const SoftTriStore* softStore, int objIdx, SimulateStats& stats,
            const std::vector<WorldCapsule>* capsules = nullptr) {
            size_t n = cloth.particles.size();
            std::vector<Vec3> cn(n, Vec3(0.0, 0.0, 0.0));

            // Predict
            for (size_t i = 0; i < n; ++i) {
                Particle& p = cloth.particles[i];
                p.oldX = p.x;
                if (p.invMass <= 0.0) { p.v = Vec3(0.0, 0.0, 0.0); continue; }
                p.v = Add(p.v, Mul(cfg.solver.gravity, h));
                const double damp = std::pow(std::max(0.0, cfg.solver.damping), h / cfg.solver.dt);
                p.v = Mul(p.v, damp);
                p.x = Add(p.oldX, Mul(p.v, h));
            }

            // Distance constraints
            for (int iter = 0; iter < cfg.solver.iterations; ++iter) {
                stats.iterations++;
                for (const auto& c : cloth.constraints)
                    SolveConstraint(cloth.particles[c.a], cloth.particles[c.b], c);
                for (const auto& c : cloth.bendConstraints)
                    SolveConstraint(cloth.particles[c.a], cloth.particles[c.b], c);
                for (const auto& c : cloth.shearConstraints)
                    SolveConstraint(cloth.particles[c.a], cloth.particles[c.b], c);
            }

            // Ground plus static plus rigid-body proxies (optional point-triangle CCD)
            for (size_t i = 0; i < n; ++i) {
                Particle& p = cloth.particles[i];
                if (p.invMass <= 0.0) continue;
                if (p.x.y < cfg.solver.groundY + p.radius) {
                    p.x.y = cfg.solver.groundY + p.radius;
                    cn[i] = Vec3(0.0, 1.0, 0.0);
                }
                if (cfg.cloth.accurateCcd)
                    CollideStaticCCD(p, staticCol, cn[i], stats);
                else
                    CollideStatic(p, staticCol, cn[i], stats);
                if (rigidCol && !rigidCol->tris.empty())
                    CollideRigid(p, *rigidCol, cn[i], stats);
            }

            // Self collision (point-point; CCD optional)
            if (cfg.cloth.selfCollision) {
                if (cfg.cloth.accurateCcd) SelfCollideCCD(cloth, stats);
                else SelfCollide(cloth, stats);
            }

            // Edge-triangle static collision (CCD optional)
            if (cfg.cloth.accurateCcd)
                CollideEdgesStaticCCD(cloth, staticCol, stats, cfg.cloth.ccdEdgeSubdiv);
            else
                CollideEdgesStatic(cloth, staticCol, stats);

            // Character capsule collision (Phase C; accurateCcd selects CCD or discrete handling)
            if (capsules) {
                if (cfg.cloth.accurateCcd)
                    CollideCapsulesCCD(cloth, *capsules, cfg, stats);
                else
                    CollideCapsules(cloth, *capsules, cfg, stats);
            }

            // Soft body against soft body across objects
            if (softStore) CollideSoftSoft(cloth, objIdx, *softStore, stats);

            // Velocity update
            for (size_t i = 0; i < n; ++i) {
                Particle& p = cloth.particles[i];
                if (p.invMass <= 0.0) continue;

                p.v = Mul(Sub(p.x, p.oldX), 1.0 / h);

                if (LenSq(cn[i]) > 0.0) {
                    Vec3 norm = Normalize(cn[i]);
                    double vn = Dot(p.v, norm);
                    if (vn < 0.0) {
                        p.v = Sub(p.v, Mul(norm, vn * (1.0 + cfg.cloth.restitution)));
                        if (cfg.cloth.friction > 0.0) {
                            Vec3 vt = Sub(p.v, Mul(norm, Dot(p.v, norm)));
                            p.v = Sub(p.v, Mul(vt, cfg.cloth.friction));
                        }
                    }
                }

                if (!std::isfinite(p.x.x) || !std::isfinite(p.x.y) || !std::isfinite(p.x.z)) {
                    p.x = p.oldX;
                    p.v = Vec3(0.0, 0.0, 0.0);
                    stats.nanCount++;
                    stats.hasNaN = true;
                }
            }

            stats.substeps++;
        }

        static void DumpParticlesCSV(const SceneData::DynamicObject& obj, const char* path) {
            FILE* f = std::fopen(path, "w");
            if (!f) return;
            std::fprintf(f, "index,x,y,z\n");
            for (size_t i = 0; i < obj.vertices.size(); ++i)
                std::fprintf(f, "%d,%.8f,%.8f,%.8f\n",
                    (int)i, obj.vertices[i].x, obj.vertices[i].y, obj.vertices[i].z);
            std::fclose(f);
            std::printf("[Sim][Dump] particles CSV -> %s\n", path);
        }

        // ---------------- Main entry ----------------
        static void Simulate(SceneData::Scene& scene, const Cfg::SimCfg& cfg,
            int steps, SimulateStats& stats,
            const std::vector<WorldCapsule>* characterCapsules = nullptr) {
            stats = SimulateStats();

            StaticCollision staticCol;
            BuildStaticCollision(scene, cfg.cloth.collisionRadius, staticCol);

            // Collect the soft-body objects (non-rigid)
            std::vector<int> softIdx;
            for (int o = 0; o < (int)scene.dynamicObjects.size(); ++o) {
                const auto& obj = scene.dynamicObjects[o];
                if (!obj.vertices.empty() && !obj.rigid) softIdx.push_back(o);
            }
            std::vector<Cloth> cloths(softIdx.size());
            for (int k = 0; k < (int)softIdx.size(); ++k)
                cloths[k] = ClothFromObject(scene.dynamicObjects[softIdx[k]], cfg);

            std::vector<int> rigidIdx;
            std::vector<RigidState> rigidStates;
            std::vector<ConvexShape> rigidShapes;
            for (int o = 0; o < (int)scene.dynamicObjects.size(); ++o) {
                const auto& obj = scene.dynamicObjects[o];
                if (obj.rigid && !obj.vertices.empty()) {
                    rigidIdx.push_back(o);
                    ConvexShape sh;
                    if (!BuildProxyFromObject(obj, cfg.collision.proxyMode, cfg.collision.proxyMaxTris, sh.verts, sh.tris)
                        || sh.tris.empty()) {
                        sh.verts = obj.vertices;
                        if (!BuildConvexHull(sh.verts, sh.verts, sh.tris)) {
                            sh.verts = obj.vertices;
                            sh.tris = obj.indices;
                        }
                    }
                    MassProps mp = ComputeConvexMassProps(sh, 1.0);
                    for (auto& v : sh.verts) v = Sub(v, mp.com);
                    RigidState rs;
                    rs.pos = Add(obj.position, mp.com);
                    rs.comLocal = mp.com;
                    rs.invMass = (mp.mass > 1e-9) ? 1.0 / mp.mass : 1.0;
                    rs.invInertia = Mat3Inverse(mp.inertiaCom);
                    rs.torque = obj.torque;
                    if (!obj.velocities.empty()) rs.linVel = obj.velocities[0];
                    rigidStates.push_back(rs);
                    rigidShapes.push_back(sh);
                }
            }

            const double h = cfg.solver.dt / cfg.solver.substeps;
            for (int k = 0; k < (int)softIdx.size(); ++k)
                stats.initialEnergy += ClothEnergy(cloths[k], cfg);

            for (int s = 0; s < steps; ++s) {
                RigidProxyCollision rigidCol;
                if (cfg.collision.softRigidCollision)
                    BuildRigidProxyCollision(scene, cfg, rigidCol);

                for (int k = 0; k < (int)softIdx.size(); ++k)
                    scene.dynamicObjects[softIdx[k]].prevVertices =
                    scene.dynamicObjects[softIdx[k]].vertices;

                for (int sub = 0; sub < cfg.solver.substeps; ++sub) {
                    if (cfg.rigid.rigidKinematics && !rigidIdx.empty()) {
                        IntegrateRigids(rigidStates, cfg, h);
                        CollideRigidRigid(rigidStates, rigidShapes, cfg, stats);
                        WriteRigidsToScene(scene, rigidIdx, rigidStates);
                    }

                    SoftTriStore softStore;
                    if (cfg.collision.softSoftCollision)
                        BuildSoftTriStore(scene, softIdx, cloths, cfg, softStore);

                    for (int k = 0; k < (int)softIdx.size(); ++k)
                        SimulateSubstep(cloths[k], cfg, h, staticCol,
                            (rigidCol.tris.empty() ? nullptr : &rigidCol),
                            (cfg.collision.softSoftCollision ? &softStore : nullptr),
                            k, stats, characterCapsules);
                }

                stats.steps++;
                for (int k = 0; k < (int)softIdx.size(); ++k) {
                    WriteClothToObject(cloths[k], scene.dynamicObjects[softIdx[k]]);
                    double minY = 1e30, maxY = -1e30;
                    for (const auto& p : cloths[k].particles) {
                        if (p.x.y < minY) minY = p.x.y;
                        if (p.x.y > maxY) maxY = p.x.y;
                    }
                    if (minY < stats.minY) stats.minY = minY;
                    if (maxY > stats.maxY) stats.maxY = maxY;
                    if (cfg.output.verboseInterval > 0 && (s % cfg.output.verboseInterval == 0)) {
                        std::printf("[Sim] frame=%d obj=%d particles=%d miny=%.2f maxy=%.2f\n",
                            s, k, (int)cloths[k].particles.size(), minY, maxY);
                    }
                }
            }

            for (int k = 0; k < (int)softIdx.size(); ++k) {
                stats.finalEnergy += ClothEnergy(cloths[k], cfg);
                if (cfg.output.dumpCsv) DumpParticlesCSV(scene.dynamicObjects[softIdx[k]], cfg.output.csvPath.c_str());
            }
            stats.energyDrift = std::fabs(stats.finalEnergy - stats.initialEnergy)
                / std::max(std::fabs(stats.initialEnergy), 1e-9);
        }

        static void PrintStats(const SimulateStats& s) {
            std::printf("[Sim][Stats] steps=%lld substeps=%lld tri_tests=%lld tri_hits=%lld rigid_tests=%lld rigid_hits=%lld softsoft_tests=%lld softsoft_hits=%lld rigidrigid_tests=%lld rigidrigid_hits=%lld ccd_tests=%lld ccd_hits=%lld ccd_edge_tests=%lld ccd_edge_hits=%lld ccd_self_tests=%lld ccd_self_hits=%lld line_tests=%lld line_hits=%lld static_queries=%lld self_pairs=%lld nan=%lld energy=%.6f drift=%.6f\n",
                (long long)s.steps, (long long)s.substeps,
                (long long)s.triTests, (long long)s.triHits,
                (long long)s.rigidTests, (long long)s.rigidHits,
                (long long)s.softSoftTests, (long long)s.softSoftHits,
                (long long)s.rigidRigidTests, (long long)s.rigidRigidHits,
                (long long)s.ccdTests, (long long)s.ccdHits,
                (long long)s.ccdEdgeTests, (long long)s.ccdEdgeHits,
                (long long)s.ccdSelfTests, (long long)s.ccdSelfHits,
                (long long)s.lineTriTests, (long long)s.lineTriHits,
                (long long)s.staticQueries, (long long)s.selfPairs,
                (long long)s.nanCount, s.finalEnergy, s.energyDrift);
        }

        // ---------------- Attachment springs (WorldAnchorSpring) ----------------
        struct SpringAttachmentState {
            Vec3 pos;
            Vec3 vel;
            SpringAttachmentState() : pos(0.0, 0.0, 0.0), vel(0.0, 0.0, 0.0) {}
            SpringAttachmentState(const Vec3& p, const Vec3& v) : pos(p), vel(v) {}
        };

        static void SpringAttachmentStep(SpringAttachmentState& st, const Vec3& anchorWorld,
            double mass, double stiffness, double damping, double restLength, double dt) {
            if (mass <= 0.0 || dt <= 0.0) return;
            const Vec3 d = Sub(st.pos, anchorWorld);
            const double dist = Len(d);
            Vec3 spring(0.0, 0.0, 0.0);
            if (dist > 1e-12) {
                const double f = -stiffness * (dist - restLength);
                spring = Mul(d, f / dist);
            }
            const Vec3 damp = Mul(st.vel, -damping);
            const Vec3 acc = Mul(Add(spring, damp), 1.0 / mass);
            st.vel = Add(st.vel, Mul(acc, dt));
            st.pos = Add(st.pos, Mul(st.vel, dt));
        }

        struct SpringAttachmentRuntime {
            int objectIndex;
            double mass, stiffness, damping, restLength;
            SpringAttachmentState state;
            SpringAttachmentRuntime()
                : objectIndex(-1), mass(1.0), stiffness(10.0), damping(1.0), restLength(0.0) {
            }
        };

        static void IntegrateSpringAttachments(SceneData::Scene& scene,
            std::vector<SpringAttachmentRuntime>& runtimes,
            const std::vector<Vec3>& anchors, double dt) {
            if (runtimes.size() != anchors.size() || dt <= 0.0) return;
            for (size_t i = 0; i < runtimes.size(); ++i) {
                auto& r = runtimes[i];
                if (r.objectIndex < 0 || r.objectIndex >= (int)scene.dynamicObjects.size()) continue;
                SpringAttachmentStep(r.state, anchors[i], r.mass, r.stiffness, r.damping, r.restLength, dt);
                scene.dynamicObjects[(size_t)r.objectIndex].position = r.state.pos;
            }
        }
    }
}
#pragma warning(pop)
#pragma once
#include "BasicHeaders.h"
#include "SceneData.h"

namespace Mathematics_and_Physics {
    namespace Config {
        using SimVec3 = Mathematics_and_Physics::SceneData::Vec3;

        // Collision proxy mode (used for object-to-object collision; static point/edge-triangle collision is unaffected)
        enum class SimProxyMode : uint8_t { ConvexHull = 0, SimplifiedMesh = 1, None = 2 };

        struct SimSolverCfg {
            double dt;
            int substeps;
            int iterations;
            SimVec3 gravity;
            double damping;
            double groundY;
            SimSolverCfg() : dt(1.0 / 60.0), substeps(48), iterations(2),
                gravity(0.0, -9.81, 0.0), damping(0.98), groundY(0.0) {
            }
        };

        struct SimClothCfg {
            double stretchCompliance;
            double bendCompliance;
            double shearCompliance;
            double collisionRadius;
            bool selfCollision;
            double restitution;
            double friction;
            bool accurateCcd;
            int ccdEdgeSubdiv;
            SimClothCfg() : stretchCompliance(0.0), bendCompliance(0.01), shearCompliance(0.01),
                collisionRadius(0.05), selfCollision(true),
                restitution(0.0), friction(0.0),
                accurateCcd(false), ccdEdgeSubdiv(8) {
            }
        };

        struct SimCollisionCfg {
            SimProxyMode proxyMode;
            bool softRigidCollision;
            bool softSoftCollision;
            int proxyMaxTris;
            SimCollisionCfg() : proxyMode(SimProxyMode::ConvexHull),
                softRigidCollision(true), softSoftCollision(true), proxyMaxTris(0) {
            }
        };

        struct SimRigidCfg {
            bool rigidKinematics;
            double rigidRestitution;
            double rigidFriction;
            SimRigidCfg() : rigidKinematics(true), rigidRestitution(0.0), rigidFriction(0.0) {}
        };

        struct SimCharacterCfg {
            bool capsuleCollision;
            bool boneBoundsCollision;
            SimCharacterCfg() : capsuleCollision(true), boneBoundsCollision(false) {}
        };

        struct SimOutputCfg {
            int verboseInterval;
            bool dumpCsv;
            std::string csvPath;
            SimOutputCfg() : verboseInterval(60), dumpCsv(true), csvPath("particles.csv") {}
        };

        struct SimCfg {
            SimSolverCfg solver;
            SimClothCfg cloth;
            SimCollisionCfg collision;
            SimRigidCfg rigid;
            SimCharacterCfg character;
            SimOutputCfg output;
            SimCfg() {}
        };
    }
}
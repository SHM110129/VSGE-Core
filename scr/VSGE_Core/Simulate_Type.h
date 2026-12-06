#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- simulation backend types (migrated from Simulation; the old library is frozen and this is the new source of truth).
// Parameter switches moved into Config::SimCfg; this file only holds runtime data structures.
namespace Mathematics_and_Physics {
    namespace Simulate {

        using Vec3 = SceneData::Vec3;
        using Int3 = SceneData::Int3;

        using Mathematics_and_Physics::Add;
        using Mathematics_and_Physics::Sub;
        using Mathematics_and_Physics::Mul;
        using Mathematics_and_Physics::Dot;
        using Mathematics_and_Physics::Cross;
        using Mathematics_and_Physics::Len;
        using Mathematics_and_Physics::LenSq;
        using Mathematics_and_Physics::Normalize;
        using Mathematics_and_Physics::Clamp;
        using Mathematics_and_Physics::Pi;
        using SceneData::CMul;
        using SceneData::Neg;
        using SceneData::MinV;
        using SceneData::MaxV;
        using SceneData::Deg2Rad;

        static const double PI = Pi<double>();
        static const long long CELL_BIAS = (1LL << 20);

        struct Particle {
            Vec3 x, oldX, v;
            double invMass, radius;
            Particle() : invMass(1.0), radius(0.05) {}
        };

        struct Constraint {
            int a, b;
            double rest, compliance;
            Constraint() : a(0), b(0), rest(0.0), compliance(0.0) {}
        };

        struct Cloth {
            std::vector<Particle> particles;
            std::vector<Constraint> constraints;
            std::vector<Constraint> bendConstraints;
            std::vector<Constraint> shearConstraints;
            double radius;
            Cloth() : radius(0.05) {}
        };

        struct StaticTri {
            Vec3 a, b, c, n;
            int id;
        };

        struct StaticCollision {
            std::vector<StaticTri> tris;
            double cellSize;
            Vec3 origin;
            std::unordered_map<long long, std::vector<int>> grid;
            StaticCollision() : cellSize(0.1), origin(0.0, 0.0, 0.0) {}
        };

        // Former SimStats became SimulateStats
        struct SimulateStats {
            long long steps, substeps, iterations;
            long long triTests, triHits, staticQueries, selfPairs, nanCount;
            long long rigidTests, rigidHits;
            long long softSoftTests, softSoftHits;
            long long rigidRigidTests, rigidRigidHits;
            long long ccdTests, ccdHits;
            long long ccdEdgeTests, ccdEdgeHits;
            long long ccdSelfTests, ccdSelfHits;
            long long lineTriTests, lineTriHits;
            long long ccdCapsuleTests, ccdCapsuleHits;
            double minY, maxY;
            bool hasNaN;
            double initialEnergy, finalEnergy, energyDrift;
            SimulateStats()
                : steps(0), substeps(0), iterations(0),
                triTests(0), triHits(0), staticQueries(0),
                selfPairs(0), nanCount(0),
                rigidTests(0), rigidHits(0),
                softSoftTests(0), softSoftHits(0),
                rigidRigidTests(0), rigidRigidHits(0),
                ccdTests(0), ccdHits(0),
                ccdEdgeTests(0), ccdEdgeHits(0),
                ccdSelfTests(0), ccdSelfHits(0),
                lineTriTests(0), lineTriHits(0),
                ccdCapsuleTests(0), ccdCapsuleHits(0),
                minY(1e30), maxY(-1e30), hasNaN(false),
                initialEnergy(0.0), finalEnergy(0.0), energyDrift(0.0) {
            }
        };
    }
}
#pragma warning(pop)
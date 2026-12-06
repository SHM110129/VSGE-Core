#pragma once
#include "BasicHeaders.h"
#include "Simulate_Type.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// Simulate -- scene construction (migrated from Simulation; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace Simulate {

        static void MakeGroundPlane(SceneData::Scene& scene, double size = 100.0,
            double y = 0.0, int matId = 0) {
            SceneData::StaticMesh sm;
            sm.materialId = matId;
            double h = size * 0.5;
            sm.vertices = {
                Vec3(-h, y, -h), Vec3(h, y, -h),
                Vec3(h, y,  h), Vec3(-h, y,  h)
            };
            sm.indices = { Int3(0, 2, 1), Int3(0, 3, 2) };
            scene.staticMeshes.push_back(sm);
        }

        static void MakeClothPatch(SceneData::Scene& scene, int nx, int ny,
            double spacing = 1.0, int matId = 0,
            double y = 0.02) {
            SceneData::DynamicObject obj;
            obj.materialId = matId;
            obj.vertices.reserve((size_t)nx * ny);
            obj.velocities.reserve((size_t)nx * ny);
            obj.invMass.reserve((size_t)nx * ny);
            obj.radius.reserve((size_t)nx * ny);

            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    double px = (i - (nx - 1) * 0.5) * spacing;
                    double pz = (j - (ny - 1) * 0.5) * spacing;
                    obj.vertices.push_back(Vec3(px, y, pz));
                    obj.velocities.push_back(Vec3(0.0, 0.0, 0.0));
                    obj.invMass.push_back(1.0);
                    obj.radius.push_back(spacing * 0.25);
                }

            obj.indices.reserve((size_t)(nx - 1) * (ny - 1) * 2);
            for (int j = 0; j < ny - 1; ++j)
                for (int i = 0; i < nx - 1; ++i) {
                    int a = j * nx + i;
                    int b = j * nx + i + 1;
                    int c = (j + 1) * nx + i + 1;
                    int d = (j + 1) * nx + i;
                    obj.indices.push_back(Int3(a, c, b));
                    obj.indices.push_back(Int3(a, d, c));
                }

            scene.dynamicObjects.push_back(obj);
        }

        static void MakeDemoScene(SceneData::Scene& scene, int clothNx = 8, int clothNy = 8) {
            scene.materials.clear();
            scene.staticMeshes.clear();
            scene.dynamicObjects.clear();
            scene.lights.clear();

            SceneData::Material ground;
            ground.albedo = Vec3(0.6, 0.6, 0.6);
            scene.materials.push_back(ground);

            SceneData::Material cloth;
            cloth.albedo = Vec3(1.0, 0.05, 0.05);
            scene.materials.push_back(cloth);

            MakeGroundPlane(scene, 20.0, 0.0, 0);
            MakeClothPatch(scene, clothNx, clothNy, 1.0, 1, 0.5);

            SceneData::Light light;
            light.type = SceneData::Light::Directional;
            light.direction = Vec3(0.3, -1.0, 0.2);
            light.color = Vec3(1.0, 1.0, 1.0);
            light.intensity = 3.0;
            scene.lights.push_back(light);

            scene.camera.position = Vec3(0.0, 4.0, 12.0);
            scene.camera.forward = Normalize(Neg(scene.camera.position));
            scene.camera.up = Vec3(0.0, 1.0, 0.0);
            scene.camera.fov = 60.0;
            scene.camera.nearPlane = 0.1;
            scene.camera.farPlane = 1000.0;
        }
    }
}
#pragma warning(pop)
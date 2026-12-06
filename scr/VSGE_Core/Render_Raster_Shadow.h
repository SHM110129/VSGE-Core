#pragma once
#include "BasicHeaders.h"
#include "Render_Raster_Type.h"
#include "Render_Raster_Geometry.h"
#include "Render_Raster_Raster.h"
#include "Config_Render.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- shadows (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
// Covers: scene bounding box, light basis, shadow vertex projection and shadow-map rasterization.
// LightMap pre-baking and caching are in Render_Raster_Lightmap.h.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            using ShadowCfg = Mathematics_and_Physics::Config::RenderRasterShadow;
            using FlashOptCfg = Mathematics_and_Physics::Config::RenderRasterOpt;

            static void SceneBounds(const SceneData::Scene& scene, Vec3& mn, Vec3& mx) {
                bool first = true;
                for (const auto& mesh : scene.staticMeshes)
                    for (const auto& v : mesh.vertices) {
                        if (first) { mn = mx = v; first = false; }
                        else { mn = MinV(mn, v); mx = MaxV(mx, v); }
                    }
                for (const auto& obj : scene.dynamicObjects)
                    for (const auto& v : obj.vertices) {
                        if (first) { mn = mx = v; first = false; }
                        else { mn = MinV(mn, v); mx = MaxV(mx, v); }
                    }
                if (first) mn = mx = Vec3(0, 0, 0);
            }

            static void BuildLightBasis(const SceneData::Scene& scene, const ShadowCfg& cfg, ShadowMap& sm) {
                Vec3 ld = Normalize(cfg.lightDir);
                Vec3 mn, mx;
                SceneBounds(scene, mn, mx);
                Vec3 center = Mul(Add(mn, mx), 0.5);
                double radius = Len(Sub(mx, mn)) * 0.5 + 1.0;
                sm.orthoHalf = radius;
                sm.farRange = radius * 2.0;
                sm.pos = Sub(center, Mul(ld, radius));
                sm.fwd = ld;
                Vec3 worldUp = (std::fabs(ld.y) < 0.9) ? Vec3(0, 1, 0) : Vec3(1, 0, 0);
                sm.right = Normalize(Cross(ld, worldUp));
                sm.up = Normalize(Cross(sm.right, ld));
            }

            static void ProjectShadowVertex(const ShadowMap& sm, const Vec3& world,
                float& u, float& v, float& d) {
                Vec3 dv = Sub(world, sm.pos);
                double cx = Dot(dv, sm.right);
                double cy = Dot(dv, sm.up);
                double cz = Dot(dv, sm.fwd);
                u = (float)((cx / sm.orthoHalf + 1.0) * 0.5);
                v = (float)((cy / sm.orthoHalf + 1.0) * 0.5);
                d = (float)(cz / sm.farRange);
            }

            static void RenderShadowMap(const SceneData::Scene& scene, const ShadowCfg& cfg, ShadowMap& sm) {
                BuildLightBasis(scene, cfg, sm);
                int S = cfg.mapSize;
                sm.depth = DepthBuffer(S, S);
                for (size_t i = 0; i < sm.depth.z.size(); ++i) sm.depth.z[i] = 1e30f;
                std::vector<TriJob> jobs;
                // Shadow casting needs the full scene geometry, so there is no instancing deduplication and no range culling
                BuildJobs(scene, nullptr, jobs, nullptr);
                for (const auto& job : jobs) {
                    Vec3 a, b, c;
                    int matId;
                    FetchTriangle(scene, job, a, b, c, matId);
                    ShadowVertex va, vb, vc;
                    ProjectShadowVertex(sm, a, va.u, va.v, va.d);
                    ProjectShadowVertex(sm, b, vb.u, vb.v, vb.d);
                    ProjectShadowVertex(sm, c, vc.u, vc.v, vc.d);
                    RasterizeTriangleShadow(va, vb, vc, sm.depth);
                }
                sm.ready = true;
            }
        }
    }
}
#pragma warning(pop)
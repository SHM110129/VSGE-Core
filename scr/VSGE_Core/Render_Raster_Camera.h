#pragma once
#include "BasicHeaders.h"
#include "Render_Common.h"
#include "Render_Raster_Type.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::Raster -- camera / clipping (migrated from Render_Flash; the old library is frozen and this is the new source of truth).
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace Raster {

            static CameraBasis MakeCameraBasis(const SceneData::Camera& cam, int W, int H) {
                CameraBasis cb;
                Common::MakeCameraBasisCommon(cam, W, H, cb);
                return cb;
            }

            static Vec3 WorldToCamera(const CameraBasis& cb, const Vec3& p) {
                Vec3 d = Sub(p, cb.pos);
                return Vec3(Dot(d, cb.right), Dot(d, cb.up), -Dot(d, cb.fwd));
            }

            static bool ProjectVertex(const CameraBasis& cb, const Vec3& world, int W, int H, VertexOut& out) {
                Vec3 cam = WorldToCamera(cb, world);
                double zView = -cam.z;
                if (zView <= cb.nearPlane) return false;
                double ndcX = cam.x / (zView * cb.tanF * cb.aspect);
                double ndcY = cam.y / (zView * cb.tanF);
                out.x = (float)((ndcX * 0.5 + 0.5) * (double)W);
                out.y = (float)((1.0 - (ndcY * 0.5 + 0.5)) * (double)H);
                out.z = (float)zView;
                return true;
            }

            static ClipVert MakeClipVert(const CameraBasis& cb, const Vec3& world, const VertexOut& proto) {
                Vec3 d = Sub(world, cb.pos);
                const double cx = Dot(d, cb.right);
                const double cy = Dot(d, cb.up);
                // zView = Dot(d, fwd): positive in front, consistent with the original ProjectVertex zView convention
                const double cz = Dot(d, cb.fwd);
                ClipVert cv;
                cv.cx = (float)(cx / (cb.tanF * cb.aspect));
                cv.cy = (float)(cy / cb.tanF);
                cv.cw = (float)cz;
                cv.er = proto.er; cv.eg = proto.eg; cv.eb = proto.eb;
                cv.ar = proto.ar; cv.ag = proto.ag; cv.ab = proto.ab;
                cv.br = proto.br; cv.bg = proto.bg; cv.bb = proto.bb;
                cv.dr = proto.dr; cv.dg = proto.dg; cv.db = proto.db;
                cv.sr = proto.sr; cv.sg = proto.sg; cv.sb = proto.sb;
                cv.nx = proto.nx; cv.ny = proto.ny; cv.nz = proto.nz;
                cv.wx = proto.wx; cv.wy = proto.wy; cv.wz = proto.wz;
                cv.ao = proto.ao; cv.rough = proto.rough; cv.metal = proto.metal;
                cv.tu = proto.tu; cv.tv = proto.tv;cv.sr = proto.sr; cv.sg = proto.sg; cv.sb = proto.sb;
                cv.tu = proto.tu; cv.tv = proto.tv;
                cv.ou = proto.ou; cv.ov = proto.ov;
                cv.su = proto.su; cv.sv = proto.sv; cv.sd = proto.sd;
                cv.texId = proto.texId; cv.opTex = proto.opTex;
                cv.aoTex = proto.aoTex; cv.aoU = proto.aoU;
                cv.emTex = proto.emTex; cv.emU = proto.emU; cv.emV = proto.emV;
                return cv;
            }

            static ClipVert LerpClip(const ClipVert& a, const ClipVert& b, float t) {
                ClipVert r = a;
                r.cx = a.cx + (b.cx - a.cx) * t;
                r.cy = a.cy + (b.cy - a.cy) * t;
                r.cw = a.cw + (b.cw - a.cw) * t;
                r.er = a.er + (b.er - a.er) * t; r.eg = a.eg + (b.eg - a.eg) * t; r.eb = a.eb + (b.eb - a.eb) * t;
                r.ar = a.ar + (b.ar - a.ar) * t; r.ag = a.ag + (b.ag - a.ag) * t; r.ab = a.ab + (b.ab - a.ab) * t;
                r.br = a.br + (b.br - a.br) * t; r.bg = a.bg + (b.bg - a.bg) * t; r.bb = a.bb + (b.bb - a.bb) * t;
                r.dr = a.dr + (b.dr - a.dr) * t; r.dg = a.dg + (b.dg - a.dg) * t; r.db = a.db + (b.db - a.db) * t;
                r.sr = a.sr + (b.sr - a.sr) * t; r.sg = a.sg + (b.sg - a.sg) * t; r.sb = a.sb + (b.sb - a.sb) * t;
                r.nx = a.nx + (b.nx - a.nx) * t; r.ny = a.ny + (b.ny - a.ny) * t; r.nz = a.nz + (b.nz - a.nz) * t;
                r.wx = a.wx + (b.wx - a.wx) * t; r.wy = a.wy + (b.wy - a.wy) * t; r.wz = a.wz + (b.wz - a.wz) * t;
                r.ao = a.ao + (b.ao - a.ao) * t; r.rough = a.rough + (b.rough - a.rough) * t; r.metal = a.metal + (b.metal - a.metal) * t;
                r.tu = a.tu + (b.tu - a.tu) * t; r.tv = a.tv + (b.tv - a.tv) * t;
                r.ou = a.ou + (b.ou - a.ou) * t; r.ov = a.ov + (b.ov - a.ov) * t;
                r.su = a.su + (b.su - a.su) * t; r.sv = a.sv + (b.sv - a.sv) * t;
                r.sd = a.sd + (b.sd - a.sd) * t;
                r.aoU = a.aoU + (b.aoU - a.aoU) * t;
                r.aoTex = a.aoTex;
                r.emTex = a.emTex;   // Texture index matches the triangle
                r.emU = a.emU + (b.emU - a.emU) * t;
                r.emV = a.emV + (b.emV - a.emV) * t;
                return r;
            }

            // Sutherland-Hodgman: clip to cw >= nearPlane, producing 0, 3 or 4 vertices
            static int ClipNearPlane(const ClipVert in[3], ClipVert out[4], double nearPlane) {
                int n = 0;
                for (int i = 0; i < 3; ++i) {
                    const ClipVert& a = in[i];
                    const ClipVert& b = in[(i + 1) % 3];
                    const bool ain = (double)a.cw >= nearPlane;
                    const bool bin = (double)b.cw >= nearPlane;
                    if (ain) out[n++] = a;
                    if (ain != bin) {
                        const float t = (float)((nearPlane - (double)a.cw) / ((double)b.cw - (double)a.cw));
                        out[n++] = LerpClip(a, b, t);
                    }
                }
                return n;
            }

            static void ClipToScreen(const ClipVert& cv, int W, int H, VertexOut& vo) {
                const float invW = 1.0f / cv.cw;
                vo.x = (cv.cx * invW * 0.5f + 0.5f) * (float)W;
                vo.y = (1.0f - (cv.cy * invW * 0.5f + 0.5f)) * (float)H;
                vo.z = cv.cw;
                vo.er = cv.er; vo.eg = cv.eg; vo.eb = cv.eb;
                vo.ar = cv.ar; vo.ag = cv.ag; vo.ab = cv.ab;
                vo.br = cv.br; vo.bg = cv.bg; vo.bb = cv.bb;
                vo.dr = cv.dr; vo.dg = cv.dg; vo.db = cv.db;
                vo.sr = cv.sr; vo.sg = cv.sg; vo.sb = cv.sb;
                vo.nx = cv.nx; vo.ny = cv.ny; vo.nz = cv.nz;
                vo.wx = cv.wx; vo.wy = cv.wy; vo.wz = cv.wz;
                vo.ao = cv.ao; vo.rough = cv.rough; vo.metal = cv.metal;
                vo.tu = cv.tu; vo.tv = cv.tv;
                vo.ou = cv.ou; vo.ov = cv.ov;
                vo.su = cv.su; vo.sv = cv.sv; vo.sd = cv.sd;
                vo.texId = cv.texId; vo.opTex = cv.opTex;
                vo.aoTex = cv.aoTex; vo.aoU = cv.aoU;
                vo.emTex = cv.emTex; vo.emU = cv.emU; vo.emV = cv.emV;
                // Flat color (used only by the OpenCL kernel)
                vo.r = vo.er + vo.ar * (vo.br + vo.dr) + vo.sr;
                vo.g = vo.eg + vo.ag * (vo.bg + vo.dg) + vo.sg;
                vo.b = vo.eb + vo.ab * (vo.bb + vo.db) + vo.sb;
            }

            static float SignedArea2D(const VertexOut& a, const VertexOut& b, const VertexOut& c) {
                return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            }
        }
    }
}
#pragma warning(pop)
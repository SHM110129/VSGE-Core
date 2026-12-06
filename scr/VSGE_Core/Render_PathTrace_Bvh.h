#pragma once
#include "BasicHeaders.h"
#include "Render_PathTrace_Type.h"
#include "Render_PathTrace_Sampler.h"
#pragma warning(push)
#pragma warning(disable: 4505)

// RenderInfo::PathTrace -- geometry / intersection / BVH (migrated from Render_Pro; the old library is frozen and this is the new source of truth).
// Covers: point/line BVH, triangle BVH, ray intersection and occlusion, and basic geometry utilities.
// Material resolution and scene triangle construction are in Render_PathTrace_Build.h.
namespace Mathematics_and_Physics {
    namespace RenderInfo {
        namespace PathTrace {

            // ================== Point / line BVH ==================
            struct Prim {
                AABB box;
                Vec3R centroid;
                int type;   // 0 = point, 1 = line
                int idx;
            };
            static int PrimCodeR(int type, int idx) { return (type << 30) | (idx & 0x3FFFFFFF); }
            static void PrimDecodeR(int code, int& type, int& idx) {
                type = code >> 30; idx = code & 0x3FFFFFFF;
            }
            // Points and lines take their interpolated current/previous frame position (for motion blur)
            static Vec3R LerpR(const Vec3R& a, const Vec3R& b, Real t) {
                return Add(a, Mul(Sub(b, a), t));
            }
            static Vec3R PointPosAt(const SceneData::ScenePoint& p, Real t) {
                Vec3R c(ToR(p.position.x), ToR(p.position.y), ToR(p.position.z));
                Vec3R pr(ToR(p.prevPosition.x), ToR(p.prevPosition.y), ToR(p.prevPosition.z));
                if (std::fabs(pr.x - c.x) < (Real)1e-30 && std::fabs(pr.y - c.y) < (Real)1e-30 && std::fabs(pr.z - c.z) < (Real)1e-30)
                    return c;
                return LerpR(pr, c, t);
            }
            static Vec3R LineAAt(const SceneData::SceneLine& l, Real t) {
                Vec3R a(ToR(l.a.x), ToR(l.a.y), ToR(l.a.z));
                Vec3R pa(ToR(l.prevA.x), ToR(l.prevA.y), ToR(l.prevA.z));
                return LerpR(pa, a, t);
            }
            static Vec3R LineBAt(const SceneData::SceneLine& l, Real t) {
                Vec3R b(ToR(l.b.x), ToR(l.b.y), ToR(l.b.z));
                Vec3R pb(ToR(l.prevB.x), ToR(l.prevB.y), ToR(l.prevB.z));
                return LerpR(pb, b, t);
            }
            static AABB PointAABBAt(const SceneData::ScenePoint& p, Real t) {
                Vec3R c = PointPosAt(p, t);
                AABB b;
                Real r = (Real)p.radius;
                b.mn = Sub(c, Vec3R(r, r, r));
                b.mx = Add(c, Vec3R(r, r, r));
                return b;
            }
            static AABB LineAABBAt(const SceneData::SceneLine& l, Real t) {
                Vec3R a = LineAAt(l, t), b = LineBAt(l, t);
                AABB bx;
                Vec3R mn(std::min(a.x, b.x), std::min(a.y, b.y), std::min(a.z, b.z));
                Vec3R mx(std::max(a.x, b.x), std::max(a.y, b.y), std::max(a.z, b.z));
                Real r = (Real)l.radius;
                bx.mn = Sub(mn, Vec3R(r, r, r));
                bx.mx = Add(mx, Vec3R(r, r, r));
                return bx;
            }

            static AABB UnionBoxR(const AABB& a, const AABB& b) {
                AABB r;
                r.mn = Vector3<Real>(std::min(a.mn.x, b.mn.x), std::min(a.mn.y, b.mn.y), std::min(a.mn.z, b.mn.z));
                r.mx = Vector3<Real>(std::max(a.mx.x, b.mx.x), std::max(a.mx.y, b.mx.y), std::max(a.mx.z, b.mx.z));
                return r;
            }
            // Union of the two-frame AABBs of a point or line: under motion blur it must cover the whole swept interval, otherwise fast primitives are missed
            static AABB ComputePrimAABBR(const SceneData::ScenePoint& p, Real t0, Real t1) {
                return (t0 == t1) ? PointAABBAt(p, t0) : UnionBoxR(PointAABBAt(p, t0), PointAABBAt(p, t1));
            }
            static AABB ComputePrimAABBR(const SceneData::SceneLine& l, Real t0, Real t1) {
                return (t0 == t1) ? LineAABBAt(l, t0) : UnionBoxR(LineAABBAt(l, t0), LineAABBAt(l, t1));
            }

            static Real VecAxisR(const Vec3R& v, int a) { return a == 0 ? v.x : (a == 1 ? v.y : v.z); }

            static int BuildPrimNodeR(std::vector<Prim>& prims, int start, int end,
                std::vector<BVHNode>& nodes, std::vector<int>& order, int depth) {
                AABB box;
                for (int i = start; i < end; ++i) box = UnionBoxR(box, prims[i].box);
                int idx = (int)nodes.size();
                nodes.push_back(BVHNode());
                nodes[idx].box = box;
                int count = end - start;
                if (count <= 4 || depth >= 32) {
                    int s = (int)order.size();
                    for (int i = start; i < end; ++i) order.push_back(PrimCodeR(prims[i].type, prims[i].idx));
                    nodes[idx].start = s;
                    nodes[idx].end = (int)order.size();
                    nodes[idx].left = nodes[idx].right = -1;
                    return idx;
                }
                int axis = 0;
                Vec3R ext = Sub(box.mx, box.mn);
                if (ext.y > ext.x) axis = 1;
                if (ext.z > VecAxisR(ext, axis)) axis = 2;
                int mid = start + count / 2;
                std::nth_element(prims.begin() + start, prims.begin() + mid, prims.begin() + end,
                    [axis](const Prim& x, const Prim& y) {
                        return VecAxisR(x.centroid, axis) < VecAxisR(y.centroid, axis);
                    });
                int left = BuildPrimNodeR(prims, start, mid, nodes, order, depth + 1);
                int right = BuildPrimNodeR(prims, mid, end, nodes, order, depth + 1);
                nodes[idx].left = left;
                nodes[idx].right = right;
                nodes[idx].start = nodes[idx].end = -1;
                return idx;
            }
            static void BuildPrimBVHR(const SceneData::Scene& scene, Real t0, Real t1,
                std::vector<BVHNode>& nodes, std::vector<int>& order) {
                nodes.clear();
                order.clear();
                std::vector<Prim> prims;
                // The centroid uses the midpoint in time of the two frames so the split-axis ordering matches the swept bounding boxes
                const Real tm = (t0 + t1) * (Real)0.5;
                for (int i = 0; i < (int)scene.points.size(); ++i) {
                    Prim p;
                    p.box = ComputePrimAABBR(scene.points[i], t0, t1);
                    p.centroid = PointPosAt(scene.points[i], tm);
                    p.type = 0; p.idx = i;
                    prims.push_back(p);
                }
                for (int i = 0; i < (int)scene.lines.size(); ++i) {
                    Prim p;
                    p.box = ComputePrimAABBR(scene.lines[i], t0, t1);
                    p.centroid = Mul(Add(LineAAt(scene.lines[i], tm), LineBAt(scene.lines[i], tm)), (Real)0.5);
                    p.type = 1; p.idx = i;
                    prims.push_back(p);
                }
                if (!prims.empty()) BuildPrimNodeR(prims, 0, (int)prims.size(), nodes, order, 0);
            }
            static void LineHitNormalAt(const SceneData::SceneLine& ln, const Vec3R& p, Real t, Vec3R& n) {
                Vec3R a = LineAAt(ln, t), b = LineBAt(ln, t);
                Vec3R ab = Sub(b, a);
                Real len = Len(ab);
                Vec3R dir = (len > (Real)1e-12) ? Mul(ab, (Real)1 / len) : Vec3R(0, 0, 1);
                Vec3R axp = Add(a, Mul(dir, ClampR(Dot(Sub(p, a), dir), (Real)0, len)));
                Vec3R d = Sub(p, axp);
                n = (LenSq(d) > (Real)1e-15) ? Normalize(d) : Vec3R(0, 1, 0);
            }

            static bool RaySphereR(const Ray& ray, const Vec3R& c, Real radius, Real& t) {
                Vec3R oc = Sub(ray.o, c);
                Real b = Dot(oc, ray.d);
                Real cc = LenSq(oc) - radius * radius;
                Real disc = b * b - cc;
                if (disc < 0) return false;
                Real sq = std::sqrt(disc);
                Real t0 = -b - sq, t1 = -b + sq;
                if (t0 > ray.tMin && t0 < ray.tMax) { t = t0; return true; }
                if (t1 > ray.tMin && t1 < ray.tMax) { t = t1; return true; }
                return false;
            }

            static bool RayCapsuleR(const Ray& ray, const Vec3R& a, const Vec3R& b,
                Real radius, Real& t) {
                Real best = ray.tMax;
                bool hit = false;
                Vec3R ab = Sub(b, a);
                Real len = Len(ab);
                Vec3R dir = (len > (Real)1e-12) ? Mul(ab, (Real)1 / len) : Vec3R(0, 0, 1);
                Vec3R oc = Sub(ray.o, a);
                Real dd = Dot(ray.d, dir);
                Real od = Dot(oc, dir);
                Vec3R pd = Sub(ray.d, Mul(dir, dd));
                Vec3R po = Sub(oc, Mul(dir, od));
                Real A = LenSq(pd);
                Real B = 2 * Dot(pd, po);
                Real C = LenSq(po) - radius * radius;
                if (A > (Real)1e-12) {
                    Real disc = B * B - 4 * A * C;
                    if (disc >= 0) {
                        Real sq = std::sqrt(disc);
                        for (int k = 0; k < 2; ++k) {
                            Real tt = (-B + (k ? sq : -sq)) / (2 * A);
                            if (tt > ray.tMin && tt < ray.tMax) {
                                Real s = od + dd * tt;
                                if (s >= 0 && s <= len && tt < best) { best = tt; hit = true; }
                            }
                        }
                    }
                }
                Real tc;
                if (RaySphereR(ray, a, radius, tc) && tc < best) { best = tc; hit = true; }
                if (RaySphereR(ray, b, radius, tc) && tc < best) { best = tc; hit = true; }
                if (hit) { t = best; return true; }
                return false;
            }

            static bool IntersectAABBR(const Ray& ray, const AABB& box, Real& t0, Real& t1) {
                t0 = ray.tMin; t1 = ray.tMax;
                for (int a = 0; a < 3; ++a) {
                    Real o = VecAxisR(ray.o, a), d = VecAxisR(ray.d, a);
                    Real mn = VecAxisR(box.mn, a), mx = VecAxisR(box.mx, a);
                    if (std::fabs(d) < (Real)1e-15) {
                        if (o < mn || o > mx) return false;
                    }
                    else {
                        Real inv = ray.invD[a];
                        Real ta = (mn - o) * inv, tb = (mx - o) * inv;
                        if (ta > tb) std::swap(ta, tb);
                        t0 = std::max(t0, ta);
                        t1 = std::min(t1, tb);
                        if (t0 > t1) return false;
                    }
                }
                return true;
            }

            static bool IntersectPrimBVHR(const Ray& ray, const SceneData::Scene& scene, Real t,
                const std::vector<BVHNode>& nodes, const std::vector<int>& order, Hit& hit) {
                if (nodes.empty()) return false;
                bool any = false;
                Real best = hit.t;
                int stack[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    int id = stack[--sp];
                    const BVHNode& n = nodes[id];
                    Real t0, t1;
                    if (!IntersectAABBR(ray, n.box, t0, t1) || t0 > best) continue;
                    if (n.left < 0) {
                        for (int i = n.start; i < n.end; ++i) {
                            int type, idx;
                            PrimDecodeR(order[i], type, idx);
                            Real tt;
                            if (type == 0) {
                                Vec3R c = PointPosAt(scene.points[idx], t);
                                if (RaySphereR(ray, c, (Real)scene.points[idx].radius, tt) && tt < best) {
                                    best = tt; any = true;
                                    hit.hit = true; hit.t = tt; hit.type = 1; hit.idx = idx;
                                    hit.p = Add(ray.o, Mul(ray.d, tt));
                                    hit.n = Normalize(Sub(hit.p, c));
                                }
                            }
                            else {
                                Vec3R a = LineAAt(scene.lines[idx], t), b = LineBAt(scene.lines[idx], t);
                                if (RayCapsuleR(ray, a, b, (Real)scene.lines[idx].radius, tt) && tt < best) {
                                    best = tt; any = true;
                                    hit.hit = true; hit.t = tt; hit.type = 2; hit.idx = idx;
                                    hit.p = Add(ray.o, Mul(ray.d, tt));
                                    LineHitNormalAt(scene.lines[idx], hit.p, t, hit.n);
                                }
                            }
                        }
                    }
                    else {
                        Real tl0, tl1, tr0, tr1;
                        bool hl = IntersectAABBR(ray, nodes[n.left].box, tl0, tl1);
                        bool hr = IntersectAABBR(ray, nodes[n.right].box, tr0, tr1);
                        if (hl && hr) {
                            if (tl0 <= tr0) { stack[sp++] = n.right; stack[sp++] = n.left; }
                            else { stack[sp++] = n.left; stack[sp++] = n.right; }
                        }
                        else if (hl) stack[sp++] = n.left;
                        else if (hr) stack[sp++] = n.right;
                    }
                }
                return any;
            }
            static bool OccludedPrimBVHR(const Ray& ray, const SceneData::Scene& scene, Real t,
                const std::vector<BVHNode>& nodes, const std::vector<int>& order) {
                if (nodes.empty()) return false;
                int stack[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    int id = stack[--sp];
                    const BVHNode& n = nodes[id];
                    Real t0, t1;
                    if (!IntersectAABBR(ray, n.box, t0, t1)) continue;
                    if (n.left < 0) {
                        for (int i = n.start; i < n.end; ++i) {
                            int type, idx;
                            PrimDecodeR(order[i], type, idx);
                            Real tt;
                            if (type == 0) { if (RaySphereR(ray, PointPosAt(scene.points[idx], t), (Real)scene.points[idx].radius, tt)) return true; }
                            else { if (RayCapsuleR(ray, LineAAt(scene.lines[idx], t), LineBAt(scene.lines[idx], t), (Real)scene.lines[idx].radius, tt)) return true; }
                        }
                    }
                    else {
                        Real tl0, tl1, tr0, tr1;
                        if (IntersectAABBR(ray, nodes[n.left].box, tl0, tl1)) stack[sp++] = n.left;
                        if (IntersectAABBR(ray, nodes[n.right].box, tr0, tr1)) stack[sp++] = n.right;
                    }
                }
                return false;
            }

            // ================== Utilities ==================
            static Ray MakeRayR(const Vec3R& o, const Vec3R& d, Real tMin, Real tMax) {
                Ray r;
                r.o = o; r.d = d; r.tMin = tMin; r.tMax = tMax;
                for (int i = 0; i < 3; ++i) {
                    Real di = VecAxisR(d, i);
                    r.invD[i] = (std::fabs(di) > (Real)1e-15) ? ((Real)1 / di) : (Real)0;
                }
                return r;
            }
            static Real TriangleAreaR(const Vec3R& a, const Vec3R& b, const Vec3R& c) {
                return (Real)0.5 * Len(Cross(Sub(b, a), Sub(c, a)));
            }
            static void ExtendR(AABB& box, const Vec3R& v) {
                if (v.x < box.mn.x) box.mn.x = v.x;
                if (v.y < box.mn.y) box.mn.y = v.y;
                if (v.z < box.mn.z) box.mn.z = v.z;
                if (v.x > box.mx.x) box.mx.x = v.x;
                if (v.y > box.mx.y) box.mx.y = v.y;
                if (v.z > box.mx.z) box.mx.z = v.z;
            }

            static AABB ComputeTriAABBR(const Tri& t) {
                AABB b;
                ExtendR(b, t.v0); ExtendR(b, t.v1); ExtendR(b, t.v2);
                ExtendR(b, t.pv0); ExtendR(b, t.pv1); ExtendR(b, t.pv2);
                return b;
            }

            // ---- Double-precision recheck helpers (always double, independent of Real) ----
            static bool RayTriIntersectD(const Vector3<double>& o, const Vector3<double>& d,
                const Vector3<double>& v0, const Vector3<double>& v1, const Vector3<double>& v2,
                double tMin, double tMax, double& t, double& u, double& v) {
                Vector3<double> e1 = Sub(v1, v0), e2 = Sub(v2, v0);
                Vector3<double> h = Cross(d, e2);
                double a = Dot(e1, h);
                if (std::fabs(a) < 1e-12) return false;
                double f = 1.0 / a;
                Vector3<double> s = Sub(o, v0);
                u = f * Dot(s, h);
                if (u < 0.0 || u > 1.0) return false;
                Vector3<double> q = Cross(s, e1);
                v = f * Dot(d, q);
                if (v < 0.0 || u + v > 1.0) return false;
                double tt = f * Dot(e2, q);
                if (tt <= tMin || tt >= tMax) return false;
                t = tt;
                return true;
            }
            static void TriVertsAt(const Tri& tri, Real time, Vec3R& a, Vec3R& b, Vec3R& c) {
                a = LerpR(tri.pv0, tri.v0, time);
                b = LerpR(tri.pv1, tri.v1, time);
                c = LerpR(tri.pv2, tri.v2, time);
            }
            static bool RayTriIntersectR(const Ray& ray, const Tri& tri, Real& t, Vec3R& p, Vec3R& n) {
                Vec3R a, b, c;
                TriVertsAt(tri, ray.time, a, b, c);
                Vec3R e1 = Sub(b, a);
                Vec3R e2 = Sub(c, a);
                Vec3R h = Cross(ray.d, e2);
                Real det = Dot(e1, h);
                if (std::fabs(det) < (Real)1e-12) return false;
                Real f = (Real)1 / det;
                Vec3R s = Sub(ray.o, a);
                Real u = f * Dot(s, h);
                if (u < 0 || u > 1) return false;
                Vec3R q = Cross(s, e1);
                Real v = f * Dot(ray.d, q);
                if (v < 0 || u + v > 1) return false;
                Real tt = f * Dot(e2, q);
                if (tt <= ray.tMin || tt >= ray.tMax) return false;
                t = tt;
                p = Add(ray.o, Mul(ray.d, tt));
                n = Normalize(Cross(e1, e2));
                if (Dot(n, ray.d) > 0) n = NegR(n);
                return true;
            }
            static bool RayTriOccludedR(const Ray& ray, const Tri& tri) {
                Vec3R a, b, c;
                TriVertsAt(tri, ray.time, a, b, c);
                Vec3R e1 = Sub(b, a), e2 = Sub(c, a), h = Cross(ray.d, e2);
                Real det = Dot(e1, h);
                if (std::fabs(det) < (Real)1e-12) return false;
                Real f = (Real)1 / det;
                Vec3R s = Sub(ray.o, a);
                Real u = f * Dot(s, h);
                if (u < 0 || u > 1) return false;
                Vec3R q = Cross(s, e1);
                Real v = f * Dot(ray.d, q);
                if (v < 0 || u + v > 1) return false;
                Real tt = f * Dot(e2, q);
                return (tt > ray.tMin && tt < ray.tMax);
            }

            // ---- AABB / BVH ----
            struct BuildItem {
                AABB box;
                Vec3R centroid;
                int triId;
            };
            static int BuildNodeR(std::vector<BuildItem>& items, int start, int end,
                std::vector<BVHNode>& nodes, std::vector<int>& order, int depth) {
                AABB box;
                for (int i = start; i < end; ++i) box = UnionBoxR(box, items[i].box);
                int idx = (int)nodes.size();
                nodes.push_back(BVHNode());
                nodes[idx].box = box;
                int count = end - start;
                if (count <= 4 || depth >= 32) {
                    int s = (int)order.size();
                    for (int i = start; i < end; ++i) order.push_back(items[i].triId);
                    nodes[idx].start = s;
                    nodes[idx].end = (int)order.size();
                    nodes[idx].left = nodes[idx].right = -1;
                    return idx;
                }
                int axis = 0;
                Vec3R ext = Sub(box.mx, box.mn);
                if (ext.y > ext.x) axis = 1;
                if (ext.z > VecAxisR(ext, axis)) axis = 2;
                int mid = start + count / 2;
                std::nth_element(items.begin() + start, items.begin() + mid, items.begin() + end,
                    [axis](const BuildItem& x, const BuildItem& y) {
                        return VecAxisR(x.centroid, axis) < VecAxisR(y.centroid, axis);
                    });
                int left = BuildNodeR(items, start, mid, nodes, order, depth + 1);
                int right = BuildNodeR(items, mid, end, nodes, order, depth + 1);
                nodes[idx].left = left;
                nodes[idx].right = right;
                nodes[idx].start = nodes[idx].end = -1;
                return idx;
            }
            static void BuildBVHR(std::vector<Tri>& tris, std::vector<BVHNode>& nodes, std::vector<int>& order) {
                nodes.clear();
                order.clear();
                std::vector<BuildItem> items(tris.size());
                for (int i = 0; i < (int)tris.size(); ++i) {
                    items[i].box = ComputeTriAABBR(tris[i]);
                    items[i].centroid = Mul(Add(Add(tris[i].v0, tris[i].v1), tris[i].v2), (Real)(1.0 / 3.0));
                    items[i].triId = i;
                }
                if (!items.empty()) BuildNodeR(items, 0, (int)items.size(), nodes, order, 0);
            }
            static bool IntersectBVHR(const Ray& ray, const std::vector<Tri>& tris,
                const std::vector<BVHNode>& nodes, const std::vector<int>& order, Hit& hit) {
                bool any = false;
                Real best = ray.tMax;
                int stack[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    int idx = stack[--sp];
                    const BVHNode& n = nodes[idx];
                    Real t0, t1;
                    if (!IntersectAABBR(ray, n.box, t0, t1) || t0 > best) continue;
                    if (n.left < 0) {
                        for (int i = n.start; i < n.end; ++i) {
                            int triId = order[i];
                            Real t; Vec3R p, nrm;
                            if (RayTriIntersectR(ray, tris[triId], t, p, nrm) && t < best) {
                                best = t; any = true;
                                hit.hit = true; hit.t = t; hit.p = p; hit.n = nrm;
                                hit.triId = triId; hit.type = 0; hit.idx = triId;
                            }
                        }
                    }
                    else {
                        Real tl0, tl1, tr0, tr1;
                        bool hl = IntersectAABBR(ray, nodes[n.left].box, tl0, tl1);
                        bool hr = IntersectAABBR(ray, nodes[n.right].box, tr0, tr1);
                        if (hl && hr) {
                            if (tl0 <= tr0) { stack[sp++] = n.right; stack[sp++] = n.left; }
                            else { stack[sp++] = n.left; stack[sp++] = n.right; }
                        }
                        else if (hl) stack[sp++] = n.left;
                        else if (hr) stack[sp++] = n.right;
                    }
                }
                return any;
            }
            static bool OccludedBVHR(const Ray& ray, const std::vector<Tri>& tris,
                const std::vector<BVHNode>& nodes, const std::vector<int>& order) {
                int stack[128];
                int sp = 0;
                stack[sp++] = 0;
                while (sp > 0) {
                    int idx = stack[--sp];
                    const BVHNode& n = nodes[idx];
                    Real t0, t1;
                    if (!IntersectAABBR(ray, n.box, t0, t1)) continue;
                    if (n.left < 0) {
                        for (int i = n.start; i < n.end; ++i)
                            if (RayTriOccludedR(ray, tris[order[i]])) return true;
                    }
                    else {
                        Real tl0, tl1, tr0, tr1;
                        if (IntersectAABBR(ray, nodes[n.left].box, tl0, tl1)) stack[sp++] = n.left;
                        if (IntersectAABBR(ray, nodes[n.right].box, tr0, tr1)) stack[sp++] = n.right;
                    }
                }
                return false;
            }
        }
    }
}
#pragma warning(pop)
#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"
#include "Anim_Pro.h"

// Phase B wrap-up: procedural humanoid generator.
//   Standard template = VRM 0.x humanoid bone names plus hierarchy (fingers included; mandatory for Pro).
//   Simplified template = derived from the standard one: no fingers or toes, upperChest merged into chest (optional for Flash at runtime).
//   Constraints: at most 256 bones; at most 128 for the simplified one (Flash GPU skinning limit); T-pose bind pose; Y-up, +Z forward, meters.
//   One-way data flow: this module only produces assets; rendering and simulation only read them.
namespace Mathematics_and_Physics {
    namespace AnimInfo {
        namespace SD = Mathematics_and_Physics::SceneData;

        struct HumanoidBundle {
            SD::Skeleton skeleton;             // Standard template (mandatory for Pro)
            SD::Skeleton skeletonSimplified;   // Simplified template (optional for Flash)
            SD::SkinnedMesh mesh;              // T-pose skinned mesh (jointNames is the common subset)
            SD::AnimClip idle, walk, run;      // Three procedural motions
            SD::IkConfig ik;                   // Default two-leg IK chains
            SD::GaitConfig gaitWalk, gaitRun;
            bool hasSimplified;
            HumanoidBundle() : hasSimplified(false) {}
        };

        // ---------------- Skeleton ----------------

        static int BoneIdx(const SD::Skeleton& s, const std::string& n) {
            for (size_t i = 0; i < s.bones.size(); ++i)
                if (s.bones[i].name == n) return (int)i;
            return -1;
        }
        static void AddBone(SD::Skeleton& s, const std::string& name, const std::string& parent, const SD::Vec3& t) {
            SD::Bone b;
            b.name = name;
            b.parent = parent.empty() ? -1 : BoneIdx(s, parent);
            b.translation = t;
            b.rotation = SD::QuatD(0.0, 0.0, 0.0, 1.0);
            b.scale = SD::Vec3(1.0, 1.0, 1.0);
            s.bones.push_back(std::move(b));
        }
        static void AddFingers(SD::Skeleton& s, const std::string& hand, double sign) {
            const char* fingers[5] = { "Thumb", "Index", "Middle", "Ring", "Little" };
            const char* joints[3] = { "Proximal", "Intermediate", "Distal" };
            // Three-segment offset of each finger from the hand bone (approximate; used only to keep the structure valid, never rendered or animated)
            const SD::Vec3 dirs[5] = {
                SD::Vec3(-0.01,  0.010, -0.040),
                SD::Vec3(-0.01, -0.010, -0.030),
                SD::Vec3(-0.01, -0.030, -0.020),
                SD::Vec3(-0.01, -0.050, -0.010),
                SD::Vec3(-0.01, -0.070,  0.000),
            };
            for (int f = 0; f < 5; ++f) {
                std::string prev = hand;
                for (int j = 0; j < 3; ++j) {
                    const std::string nm = hand + fingers[f] + joints[j];
                    const SD::Vec3 t(dirs[f].x * sign, dirs[f].y, dirs[f].z);
                    AddBone(s, nm, prev, t);
                    prev = nm;
                }
            }
        }
        static void ComputeBindInv(SD::Skeleton& s) {
            const size_t n = s.bones.size();
            std::vector<SD::Mat4> g(n);
            for (size_t i = 0; i < n; ++i) {
                SD::Mat4 local;
                SD::AnimMatFromTRS(s.bones[i].translation, s.bones[i].rotation, s.bones[i].scale, local);
                g[i] = (s.bones[i].parent < 0) ? local : Mul(g[(size_t)s.bones[i].parent], local);
            }
            for (size_t i = 0; i < n; ++i) {
                SD::Mat4 inv;
                SD::AnimMatInverse(g[i], inv);
                s.bones[i].invBindMatrix = inv;
            }
        }
        static void BuildHumanoidSkeleton(SD::Skeleton& s, bool withFingers) {
            s = SD::Skeleton();
            s.name = "vrm_humanoid";
            AddBone(s, "hips", "", SD::Vec3(0.0, 0.95, 0.0));
            AddBone(s, "spine", "hips", SD::Vec3(0.0, 0.10, 0.0));
            AddBone(s, "chest", "spine", SD::Vec3(0.0, 0.15, 0.0));
            AddBone(s, "upperChest", "chest", SD::Vec3(0.0, 0.12, 0.0));
            AddBone(s, "neck", "upperChest", SD::Vec3(0.0, 0.10, 0.0));
            AddBone(s, "head", "neck", SD::Vec3(0.0, 0.13, 0.0));
            AddBone(s, "leftEye", "head", SD::Vec3(-0.03, 0.04, 0.14));
            AddBone(s, "rightEye", "head", SD::Vec3(0.03, 0.04, 0.14));
            AddBone(s, "jaw", "head", SD::Vec3(0.0, -0.05, 0.0));
            AddBone(s, "leftShoulder", "upperChest", SD::Vec3(-0.18, 0.05, 0.0));
            AddBone(s, "rightShoulder", "upperChest", SD::Vec3(0.18, 0.05, 0.0));
            AddBone(s, "leftUpperArm", "leftShoulder", SD::Vec3(-0.28, 0.0, 0.0));
            AddBone(s, "leftLowerArm", "leftUpperArm", SD::Vec3(-0.26, 0.0, 0.0));
            AddBone(s, "leftHand", "leftLowerArm", SD::Vec3(-0.16, 0.0, 0.0));
            AddBone(s, "rightUpperArm", "rightShoulder", SD::Vec3(0.28, 0.0, 0.0));
            AddBone(s, "rightLowerArm", "rightUpperArm", SD::Vec3(0.26, 0.0, 0.0));
            AddBone(s, "rightHand", "rightLowerArm", SD::Vec3(0.16, 0.0, 0.0));
            AddBone(s, "leftUpperLeg", "hips", SD::Vec3(-0.09, -0.42, 0.0));
            AddBone(s, "leftLowerLeg", "leftUpperLeg", SD::Vec3(0.0, -0.42, 0.0));
            AddBone(s, "leftFoot", "leftLowerLeg", SD::Vec3(0.0, -0.08, 0.06));
            AddBone(s, "leftToes", "leftFoot", SD::Vec3(0.0, -0.02, 0.08));
            AddBone(s, "rightUpperLeg", "hips", SD::Vec3(0.09, -0.42, 0.0));
            AddBone(s, "rightLowerLeg", "rightUpperLeg", SD::Vec3(0.0, -0.42, 0.0));
            AddBone(s, "rightFoot", "rightLowerLeg", SD::Vec3(0.0, -0.08, 0.06));
            AddBone(s, "rightToes", "rightFoot", SD::Vec3(0.0, -0.02, 0.08));
            if (withFingers) {
                AddFingers(s, "left", -1.0);
                AddFingers(s, "right", 1.0);
            }
            ComputeBindInv(s);
        }

        static bool IsFingerBone(const std::string& n) {
            return n.find("Thumb") != std::string::npos ||
                n.find("Index") != std::string::npos ||
                n.find("Middle") != std::string::npos ||
                n.find("Ring") != std::string::npos ||
                n.find("Little") != std::string::npos;
        }
        static bool IsDroppedBone(const std::string& n) {
            return IsFingerBone(n) || n == "leftToes" || n == "rightToes" || n == "upperChest";
        }

        // Derives the simplified template from the standard one: drops fingers and toes and merges upperChest; the global bind pose stays identical.
        static bool DeriveSimplifiedSkeleton(const SD::Skeleton& full, SD::Skeleton& out, std::string& err) {
            if (!SD::AnimValidateSkeleton(full, err)) return false;
            const size_t n = full.bones.size();
            std::vector<SD::Mat4> g(n);
            for (size_t i = 0; i < n; ++i) {
                SD::Mat4 local;
                SD::AnimMatFromTRS(full.bones[i].translation, full.bones[i].rotation, full.bones[i].scale, local);
                g[i] = (full.bones[i].parent < 0) ? local : Mul(g[(size_t)full.bones[i].parent], local);
            }
            auto gp = [&](size_t i) { return SD::Vec3(g[i].v[12], g[i].v[13], g[i].v[14]); };
            out = SD::Skeleton();
            out.name = full.name + "_simplified";
            std::vector<int> remap(n, -1);
            for (size_t i = 0; i < n; ++i) {
                if (IsDroppedBone(full.bones[i].name)) continue;
                remap[i] = (int)out.bones.size();
                out.bones.push_back(full.bones[i]);
            }
            for (size_t j = 0; j < out.bones.size(); ++j) {
                SD::Bone& b = out.bones[j];
                int anc = b.parent;
                while (anc >= 0 && remap[(size_t)anc] < 0)
                    anc = full.bones[(size_t)anc].parent;
                b.parent = (anc < 0) ? -1 : remap[(size_t)anc];
                if (b.parent < 0) b.translation = gp(j < n ? (size_t)SD::AnimFindBoneIndex(full, b.name) : 0);
                else b.translation = Sub(gp((size_t)SD::AnimFindBoneIndex(full, b.name)),
                    gp((size_t)SD::AnimFindBoneIndex(full, out.bones[(size_t)b.parent].name)));
            }
            ComputeBindInv(out);
            return SD::AnimValidateSkeleton(out, err);
        }

        // ---------------- Mesh (T-pose assembled from box segments) ----------------

        static void AddBoxSegment(SD::SkinnedMesh& m, int slot, const SD::Vec3& p0, const SD::Vec3& p1, double radius) {
            const SD::Vec3 axis = Sub(p1, p0);
            const double L = Len(axis);
            if (L < 1e-9) return;
            const SD::Vec3 dir = Mul(axis, 1.0 / L);
            const SD::Vec3 center = Mul(Add(p0, p1), 0.5);
            const SD::QuatD rot = SD::AnimQuatFromTo(SD::Vec3(0.0, 1.0, 0.0), dir);
            const double hy = L * 0.5;
            const int N = 32;   // Cross-section edge count; larger means rounder
            const size_t base = m.vertices.size();

            auto push = [&](const SD::Vec3& localPos, const SD::Vec3& localNrm, double u, double v) {
                m.vertices.push_back(Add(center, SD::AnimQuatRotate(rot, localPos)));
                m.normals.push_back(SD::AnimQuatRotate(rot, localNrm));
                m.uvs.push_back(SD::TexCoord(u, v));
                SD::SkinVertex sv; sv.inf[0] = SD::SkinInfluence((uint8_t)slot, 255);
                m.skin.push_back(std::move(sv));
                };

            // Vertex layout:
            //   Side bottom ring (0..N-1)      normals radial (used by the side surface)
            //   Side top ring (N..2N-1)        normals radial
            //   Bottom cap ring (2N..3N-1)     normals -Y (the cap is separate, removing the normal seam between cap and side)
            //   Top cap ring (3N..4N-1)        normals +Y
            //   Bottom cap center (4N) / top cap center (4N+1)
            for (int i = 0; i < N; ++i) {
                const double a = 2.0 * Pi<double>() * (double)i / (double)N;
                const double cx = std::cos(a), sx = std::sin(a);
                push(SD::Vec3(cx * radius, -hy, sx * radius), SD::Vec3(cx, 0.0, sx), (double)i / N, 0.0);  // Side bottom ring
            }
            for (int i = 0; i < N; ++i) {
                const double a = 2.0 * Pi<double>() * (double)i / (double)N;
                const double cx = std::cos(a), sx = std::sin(a);
                push(SD::Vec3(cx * radius, +hy, sx * radius), SD::Vec3(cx, 0.0, sx), (double)i / N, 1.0);  // Side top ring
            }
            for (int i = 0; i < N; ++i) {
                const double a = 2.0 * Pi<double>() * (double)i / (double)N;
                const double cx = std::cos(a), sx = std::sin(a);
                push(SD::Vec3(cx * radius, -hy, sx * radius), SD::Vec3(0.0, -1.0, 0.0), (double)i / N, 0.0);  // Bottom cap ring
            }
            for (int i = 0; i < N; ++i) {
                const double a = 2.0 * Pi<double>() * (double)i / (double)N;
                const double cx = std::cos(a), sx = std::sin(a);
                push(SD::Vec3(cx * radius, +hy, sx * radius), SD::Vec3(0.0, +1.0, 0.0), (double)i / N, 1.0);  // Top cap ring
            }
            push(SD::Vec3(0.0, -hy, 0.0), SD::Vec3(0.0, -1.0, 0.0), 0.5, 0.5);  // Bottom cap center
            push(SD::Vec3(0.0, +hy, 0.0), SD::Vec3(0.0, +1.0, 0.0), 0.5, 0.5);  // Top cap center

            // Side surface (outward winding, so the geometric Cross normal points outward)
            for (int i = 0; i < N; ++i) {
                const int i1 = (i + 1) % N;
                const int b0 = (int)base + i, b1 = (int)base + i1;
                const int t0 = (int)base + N + i, t1 = (int)base + N + i1;
                m.triangles.push_back(SD::Int3(b0, b1, t1));
                m.triangles.push_back(SD::Int3(b0, t1, t0));
            }
            // Caps (fan, using the dedicated cap rings; winding matches the original implementation)
            const int cbBot = (int)base + 2 * N, cbTop = (int)base + 3 * N;
            const int cBot = (int)base + 4 * N, cTop = (int)base + 4 * N + 1;
            for (int i = 0; i < N; ++i) {
                const int i1 = (i + 1) % N;
                m.triangles.push_back(SD::Int3(cBot, cbBot + i1, cbBot + i));            // Bottom cap (-Y)
                m.triangles.push_back(SD::Int3(cTop, cbTop + i, cbTop + i1));            // Top cap (+Y)
            }
        }
        // icosphere (bound to a single slot), used for rounded parts such as the head and eyeballs.
        static void AddIcosphereSegment(SD::SkinnedMesh& m, int slot,
            const SD::Vec3& center, double radius, int subdiv) {
            std::vector<SD::Vec3> dirs;
            dirs.push_back(Normalize(SD::Vec3(0.0, 0.0, 1.0)));
            dirs.push_back(Normalize(SD::Vec3(0.0, 0.0, -1.0)));
            dirs.push_back(Normalize(SD::Vec3(1.0, 0.0, 0.0)));
            dirs.push_back(Normalize(SD::Vec3(-1.0, 0.0, 0.0)));
            dirs.push_back(Normalize(SD::Vec3(0.0, 1.0, 0.0)));
            dirs.push_back(Normalize(SD::Vec3(0.0, -1.0, 0.0)));
            std::vector<SD::Int3> tris = {
                SD::Int3(0, 2, 4), SD::Int3(0, 5, 2), SD::Int3(0, 3, 5), SD::Int3(0, 4, 3),
                SD::Int3(1, 4, 2), SD::Int3(1, 2, 5), SD::Int3(1, 5, 3), SD::Int3(1, 3, 4),
            };
            for (int s = 0; s < subdiv; ++s) {
                std::vector<SD::Int3> next;
                next.reserve(tris.size() * 4);
                std::map<std::pair<int, int>, int> cache;
                auto mid = [&](int a, int b) -> int {
                    const std::pair<int, int> key = (a < b) ? std::make_pair(a, b) : std::make_pair(b, a);
                    auto it = cache.find(key);
                    if (it != cache.end()) return it->second;
                    const int idx = (int)dirs.size();
                    dirs.push_back(Normalize(Add(dirs[(size_t)a], dirs[(size_t)b])));
                    cache[key] = idx;
                    return idx;
                    };
                for (const auto& t : tris) {
                    const int ab = mid(t.a, t.b);
                    const int bc = mid(t.b, t.c);
                    const int ca = mid(t.c, t.a);
                    next.push_back(SD::Int3(t.a, ab, ca));
                    next.push_back(SD::Int3(t.b, bc, ab));
                    next.push_back(SD::Int3(t.c, ca, bc));
                    next.push_back(SD::Int3(ab, bc, ca));
                }
                tris = std::move(next);
            }
            const size_t base = m.vertices.size();
            const double inv2pi = 0.5 / Pi<double>();
            for (const auto& d : dirs) {
                m.vertices.push_back(Add(center, Mul(d, radius)));
                m.normals.push_back(d);
                const double u = 0.5 + std::atan2(d.z, d.x) * inv2pi;
                const double v = 0.5 + std::asin(Clamp(d.y, -1.0, 1.0)) / Pi<double>();
                m.uvs.push_back(SD::TexCoord(u, v));
                SD::SkinVertex sv;
                sv.inf[0] = SD::SkinInfluence((uint8_t)slot, 255);
                m.skin.push_back(std::move(sv));
            }
            for (const auto& t : tris)
                m.triangles.push_back(SD::Int3(t.a + (int)base, t.b + (int)base, t.c + (int)base));
        }

        // jointNames takes the "common subset" (no fingers, toes or upperChest) so both the standard and the simplified skeleton resolve by name.
        
        static bool BuildHumanoidMesh(const SD::Skeleton& skel, SD::SkinnedMesh& mesh, std::string& err) {
            static const char* kBones[22] = {
                "hips","spine","chest","neck","head","leftEye","rightEye","jaw",
                "leftShoulder","rightShoulder","leftUpperArm","leftLowerArm","leftHand",
                "rightUpperArm","rightLowerArm","rightHand",
                "leftUpperLeg","leftLowerLeg","leftFoot",
                "rightUpperLeg","rightLowerLeg","rightFoot",
            };
            mesh = SD::SkinnedMesh();
            mesh.name = "humanoid_mesh";
            mesh.materialId = -1;
            mesh.jointNames.assign(kBones, kBones + 22);
            std::map<std::string, int> slot;
            for (int i = 0; i < 22; ++i) slot[kBones[i]] = i;
            for (int i = 0; i < 22; ++i)
                if (SD::AnimFindBoneIndex(skel, kBones[i]) < 0) { err = std::string("bone not found: ") + kBones[i]; return false; }

            std::vector<SD::Mat4> g(skel.bones.size());
            for (size_t i = 0; i < skel.bones.size(); ++i) {
                SD::Mat4 local;
                SD::AnimMatFromTRS(skel.bones[i].translation, skel.bones[i].rotation, skel.bones[i].scale, local);
                g[i] = (skel.bones[i].parent < 0) ? local : Mul(g[(size_t)skel.bones[i].parent], local);
            }
            auto pos = [&](const char* n, bool& ok) -> SD::Vec3 {
                const int i = SD::AnimFindBoneIndex(skel, n);
                if (i < 0) { ok = false; return SD::Vec3(0.0, 0.0, 0.0); }
                ok = true;
                return SD::Vec3(g[(size_t)i].v[12], g[(size_t)i].v[13], g[(size_t)i].v[14]);
                };
            auto seg = [&](const char* bone, const char* from, const char* to, double r) {
                bool o1 = false, o2 = false;
                const SD::Vec3 p0 = pos(from, o1), p1 = pos(to, o2);
                if (o1 && o2) AddBoxSegment(mesh, slot[bone], p0, p1, r);
                };
            auto cap = [&](const char* bone, const char* from, const SD::Vec3& dir, double r) {
                bool o1 = false;
                const SD::Vec3 p0 = pos(from, o1);
                if (o1) AddBoxSegment(mesh, slot[bone], p0, Add(p0, dir), r);
                };

            seg("hips", "hips", "spine", 0.15);
            seg("chest", "spine", "chest", 0.15);
            seg("neck", "chest", "neck", 0.055);
            // Head: sphere facing forward (+Z is the face); the eyeball spheres protrude from the head surface at the eye bones
            {
                bool oh = false;
                const SD::Vec3 hd = pos("head", oh);
                if (oh) AddIcosphereSegment(mesh, slot["head"], hd, 0.09, 2);
            }/*
            {
                bool ol = false, or_ = false;
                const SD::Vec3 le = pos("leftEye", ol);
                const SD::Vec3 re = pos("rightEye", or_);
                if (ol) AddIcosphereSegment(mesh, slot["leftEye"], le, 0.05, 2);
                if (or_) AddIcosphereSegment(mesh, slot["rightEye"], re, 0.05, 2);
            }*/
            seg("leftUpperArm", "leftShoulder", "leftUpperArm", 0.045);
            seg("leftLowerArm", "leftUpperArm", "leftLowerArm", 0.038);
            seg("leftHand", "leftLowerArm", "leftHand", 0.036);
            cap("leftHand", "leftHand", SD::Vec3(-0.06, 0.0, 0.0), 0.032);
            seg("rightUpperArm", "rightShoulder", "rightUpperArm", 0.045);
            seg("rightLowerArm", "rightUpperArm", "rightLowerArm", 0.038);
            seg("rightHand", "rightLowerArm", "rightHand", 0.036);
            cap("rightHand", "rightHand", SD::Vec3(0.06, 0.0, 0.0), 0.032);
            seg("leftUpperLeg", "hips", "leftUpperLeg", 0.065);
            seg("leftLowerLeg", "leftUpperLeg", "leftLowerLeg", 0.05);
            seg("leftFoot", "leftLowerLeg", "leftFoot", 0.048);
            cap("leftFoot", "leftFoot", SD::Vec3(0.0, 0.0, 0.10), 0.04);
            seg("rightUpperLeg", "hips", "rightUpperLeg", 0.065);
            seg("rightLowerLeg", "rightUpperLeg", "rightLowerLeg", 0.05);
            seg("rightFoot", "rightLowerLeg", "rightFoot", 0.048);
            cap("rightFoot", "rightFoot", SD::Vec3(0.0, 0.0, 0.10), 0.04);

            if (mesh.skin.size() != mesh.vertices.size()) { err = "mesh skin size mismatch"; return false; }
            return true;
        }

        // ---------------- Animation clips (procedural keyframes) ----------------

        static SD::QuatD EulerQ(double rx, double ry, double rz) {
            const SD::QuatD qx = SD::AnimQuatFromAxisAngle(SD::Vec3(1.0, 0.0, 0.0), rx);
            const SD::QuatD qy = SD::AnimQuatFromAxisAngle(SD::Vec3(0.0, 1.0, 0.0), ry);
            const SD::QuatD qz = SD::AnimQuatFromAxisAngle(SD::Vec3(0.0, 0.0, 1.0), rz);
            return SD::AnimQuatNormalize(SD::AnimQuatMul(qx, SD::AnimQuatMul(qy, qz)));
        }
        static void AddRotChan(SD::AnimClip& clip, const std::string& bone, const double ts[4], const SD::Vec3 eul[4]) {
            SD::AnimChannel ch;
            ch.targetPath = "rotation";
            ch.boneName = bone;
            ch.interp = SD::AnimInterp::Linear;
            for (int k = 0; k < 4; ++k) {
                SD::AnimQuatKey key;
                key.time = ts[k];
                key.value = EulerQ(eul[k].x, eul[k].y, eul[k].z);
                ch.quatKeys.push_back(key);
            }
            clip.channels.push_back(std::move(ch));
        }
        static void AddScaleChan(SD::AnimClip& clip, const std::string& bone, const double ts[4], const SD::Vec3 sc[4]) {
            SD::AnimChannel ch;
            ch.targetPath = "scale";
            ch.boneName = bone;
            ch.interp = SD::AnimInterp::Linear;
            for (int k = 0; k < 4; ++k) {
                SD::AnimVec3Key key;
                key.time = ts[k];
                key.value = sc[k];
                ch.vecKeys.push_back(key);
            }
            clip.channels.push_back(std::move(ch));
        }
        static void AddTransChan(SD::AnimClip& clip, const std::string& bone, const double ts[4], const SD::Vec3 tr[4]) {
            SD::AnimChannel ch;
            ch.targetPath = "translation";
            ch.boneName = bone;
            ch.interp = SD::AnimInterp::Linear;
            for (int k = 0; k < 4; ++k) {
                SD::AnimVec3Key key;
                key.time = ts[k];
                key.value = tr[k];
                ch.vecKeys.push_back(key);
            }
            clip.channels.push_back(std::move(ch));
        }

        static void MakeHumanoidClip(SD::GaitStyle style, double duration, SD::AnimClip& clip) {
            clip = SD::AnimClip();
            clip.duration = duration;
            clip.name = (style == SD::GaitStyle::Idle) ? "idle"
                : (style == SD::GaitStyle::Run ? "run" : "walk");
            const double ts[4] = { 0.0, duration / 3.0, duration * 2.0 / 3.0, duration };
            if (style == SD::GaitStyle::Idle) {
                SD::Vec3 chest[4], la[4], ra[4], hip[4];
                for (int k = 0; k < 4; ++k) {
                    const double ph = 2.0 * Pi<double>() * (ts[k] / duration);
                    chest[k] = SD::Vec3(1.0, 1.0 + 0.012 * std::sin(ph), 1.0);
                    la[k] = SD::Vec3(0.02 * std::sin(ph), 0.0, 0.0);
                    ra[k] = SD::Vec3(-0.02 * std::sin(ph), 0.0, 0.0);
                    hip[k] = SD::Vec3(0.0, 0.005 * std::sin(ph), 0.0);
                }
                AddScaleChan(clip, "chest", ts, chest);
                AddRotChan(clip, "leftUpperArm", ts, la);
                AddRotChan(clip, "rightUpperArm", ts, ra);
                AddTransChan(clip, "hips", ts, hip);
                return;
            }
            const bool run = (style == SD::GaitStyle::Run);
            const double A = run ? 0.7 : 0.45;
            const double K = run ? 1.1 : 0.6;
            const double arm = run ? 0.7 : 0.35;
            const double bob = run ? 0.05 : 0.025;
            const double sway = run ? 0.03 : 0.02;
            const double lean = run ? 0.18 : 0.05;
            SD::Vec3 lul[4], rul[4], lll[4], rll[4], lft[4], rft[4];
            SD::Vec3 lua[4], rua[4], chest[4], hip[4];
            for (int k = 0; k < 4; ++k) {
                const double ph = 2.0 * Pi<double>() * (ts[k] / duration);
                const double cosP = std::cos(ph), sinP = std::sin(ph);
                lul[k] = SD::Vec3(-A * cosP, 0.0, 0.0);
                rul[k] = SD::Vec3(A * cosP, 0.0, 0.0);
                lll[k] = SD::Vec3(-K * std::max(0.0, sinP), 0.0, 0.0);
                rll[k] = SD::Vec3(-K * std::max(0.0, -sinP), 0.0, 0.0);
                lft[k] = SD::Vec3(-0.5 * K * std::max(0.0, sinP), 0.0, 0.0);
                rft[k] = SD::Vec3(-0.5 * K * std::max(0.0, -sinP), 0.0, 0.0);
                lua[k] = SD::Vec3(arm * cosP, 0.0, 0.0);
                rua[k] = SD::Vec3(-arm * cosP, 0.0, 0.0);
                chest[k] = SD::Vec3(lean, 0.04 * sinP, 0.0);
                hip[k] = SD::Vec3(sway * sinP, bob * std::fabs(sinP), 0.0);
            }
            AddRotChan(clip, "leftUpperLeg", ts, lul);
            AddRotChan(clip, "rightUpperLeg", ts, rul);
            AddRotChan(clip, "leftLowerLeg", ts, lll);
            AddRotChan(clip, "rightLowerLeg", ts, rll);
            AddRotChan(clip, "leftFoot", ts, lft);
            AddRotChan(clip, "rightFoot", ts, rft);
            AddRotChan(clip, "leftUpperArm", ts, lua);
            AddRotChan(clip, "rightUpperArm", ts, rua);
            AddRotChan(clip, "chest", ts, chest);
            AddTransChan(clip, "hips", ts, hip);
        }

        static bool BuildHumanoidBundle(HumanoidBundle& b, std::string& err) {
            SD::Skeleton standard;
            BuildHumanoidSkeleton(standard, true);
            if (!SD::AnimValidateSkeleton(standard, err)) return false;
            SD::Skeleton simplified;
            if (!DeriveSimplifiedSkeleton(standard, simplified, err)) return false;
            b.skeleton = std::move(standard);
            b.skeletonSimplified = std::move(simplified);
            b.hasSimplified = true;
            if (!BuildHumanoidMesh(b.skeleton, b.mesh, err)) return false;
            MakeHumanoidClip(SD::GaitStyle::Idle, 2.0, b.idle);
            MakeHumanoidClip(SD::GaitStyle::Walk, 1.0, b.walk);
            MakeHumanoidClip(SD::GaitStyle::Run, 0.6, b.run);
            b.ik = SD::IkConfig();
            b.ik.id = "default_legs";
            b.ik.name = "default_legs";
            b.ik.enabled = true;
            SD::IkChain c1, c2;
            c1.rootBone = "leftUpperLeg"; c1.midBone = "leftLowerLeg"; c1.tipBone = "leftFoot";
            c1.pole = SD::Vec3(-0.2, 0.4, 0.3); c1.bendSign = -1.0;
            c2.rootBone = "rightUpperLeg"; c2.midBone = "rightLowerLeg"; c2.tipBone = "rightFoot";
            c2.pole = SD::Vec3(0.2, 0.4, 0.3); c2.bendSign = 1.0;
            b.ik.chains.push_back(c1);
            b.ik.chains.push_back(c2);
            b.gaitWalk = SD::GaitConfig();
            b.gaitWalk.id = "walk"; b.gaitWalk.style = SD::GaitStyle::Walk; b.gaitWalk.cycleDuration = 1.0;
            b.gaitRun = SD::GaitConfig();
            b.gaitRun.id = "run"; b.gaitRun.style = SD::GaitStyle::Run; b.gaitRun.cycleDuration = 0.6;
            b.gaitRun.stepLength = 1.1; b.gaitRun.stepHeight = 0.15; b.gaitRun.armSwing = 0.7; b.gaitRun.bobHeight = 0.05;
            return true;
        }

        // Runtime template selection: Flash may use preferSimplified (<= 128); Pro forces preferSimplified = false (standard template).
        static bool PickHumanoidTemplate(const HumanoidBundle& b, bool preferSimplified, const SD::Skeleton*& out) {
            if (preferSimplified && b.hasSimplified) { out = &b.skeletonSimplified; return true; }
            out = &b.skeleton;
            return false;
        }

        // ---------------- Procedural eyeball (icosphere bound to a single bone) ----------------

        static int EyeballMid(std::vector<SD::Vec3>& dirs,
            std::map<std::pair<int, int>, int>& cache, int a, int b) {
            const std::pair<int, int> key = (a < b) ? std::make_pair(a, b) : std::make_pair(b, a);
            const auto it = cache.find(key);
            if (it != cache.end()) return it->second;
            const int idx = (int)dirs.size();
            dirs.push_back(Normalize(Add(dirs[(size_t)a], dirs[(size_t)b])));
            cache[key] = idx;
            return idx;
        }

        /// Builds an icosphere eyeball bound to a single bone: vertices are in model space (sphere center = centerModel) and normals follow the sphere direction.
        /// In bind pose the skinning matrix is identity, so the sphere follows the bone rotation; all skin influences bind to slot 0 (jointNames = {boneName}).
        static bool BuildEyeballMesh(const std::string& boneName, const SD::Vec3& centerModel,
            double radius, int subdiv, int materialId, SD::SkinnedMesh& mesh, std::string& err) {
            if (boneName.empty() || radius <= 0.0 || subdiv < 0 || subdiv > 5) {
                err = "invalid eyeball params";
                return false;
            }
            mesh = SD::SkinnedMesh();
            mesh.name = "eyeball_" + boneName;
            mesh.materialId = materialId;
            mesh.jointNames = { boneName };

            std::vector<SD::Vec3> dirs;
            dirs.push_back(Normalize(SD::Vec3(0.0, 0.0, 1.0)));
            dirs.push_back(Normalize(SD::Vec3(0.0, 0.0, -1.0)));
            dirs.push_back(Normalize(SD::Vec3(1.0, 0.0, 0.0)));
            dirs.push_back(Normalize(SD::Vec3(-1.0, 0.0, 0.0)));
            dirs.push_back(Normalize(SD::Vec3(0.0, 1.0, 0.0)));
            dirs.push_back(Normalize(SD::Vec3(0.0, -1.0, 0.0)));
            std::vector<SD::Int3> tris = {
                // Outward winding (counter-clockwise seen from outside): geometric normals point away from the sphere center
                SD::Int3(0, 2, 4), SD::Int3(0, 5, 2), SD::Int3(0, 3, 5), SD::Int3(0, 4, 3),
                SD::Int3(1, 4, 2), SD::Int3(1, 2, 5), SD::Int3(1, 5, 3), SD::Int3(1, 3, 4),
            };
            for (int s = 0; s < subdiv; ++s) {
                std::vector<SD::Int3> next;
                next.reserve(tris.size() * 4);
                std::map<std::pair<int, int>, int> cache;
                for (const auto& t : tris) {
                    const int ab = EyeballMid(dirs, cache, t.a, t.b);
                    const int bc = EyeballMid(dirs, cache, t.b, t.c);
                    const int ca = EyeballMid(dirs, cache, t.c, t.a);
                    next.push_back(SD::Int3(t.a, ab, ca));
                    next.push_back(SD::Int3(t.b, bc, ab));
                    next.push_back(SD::Int3(t.c, ca, bc));
                    next.push_back(SD::Int3(ab, bc, ca));
                }
                tris = std::move(next);
            }

            const double inv2pi = 0.5 / Pi<double>();
            for (const auto& d : dirs) {
                mesh.vertices.push_back(Add(centerModel, Mul(d, radius)));
                mesh.normals.push_back(d);
                const double u = 0.5 + std::atan2(d.z, d.x) * inv2pi;
                const double v = 0.5 + std::asin(Clamp(d.y, -1.0, 1.0)) / Pi<double>();
                mesh.uvs.push_back(SD::TexCoord(u, v));
                SD::SkinVertex sv;
                sv.inf[0] = SD::SkinInfluence(0, 255);
                mesh.skin.push_back(std::move(sv));
            }
            mesh.triangles = std::move(tris);
            if (mesh.skin.size() != mesh.vertices.size()) { err = "eyeball skin size mismatch"; return false; }
            return true;
        }
    }
}
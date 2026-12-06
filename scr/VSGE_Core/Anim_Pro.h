#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

// Phase B: Anim_Pro -- double-precision reference implementation of bone evaluation and skinning.
// One-way data flow: this module only writes the output buffers (outPos/outNrm); it never modifies or retains poseOverride and never writes back to SkinnedMesh.
namespace Mathematics_and_Physics {
    namespace AnimInfo {
        namespace SD = Mathematics_and_Physics::SceneData;

        /// Quaternion spherical linear interpolation (slerp); a negative dot product flips one input to take the shortest path, and nearly parallel inputs fall back to nlerp.
        /// @param a Start quaternion (x,y,z,w)
        /// @param b Target quaternion (x,y,z,w)
        /// @param t Interpolation factor in [0,1]
        /// @return The interpolated, normalized quaternion
        static SD::QuatD AnimSlerp(const SD::QuatD& a, const SD::QuatD& b, double t) {
            double dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
            SD::QuatD b2 = b;
            if (dot < 0.0) { dot = -dot; b2 = SD::QuatD(-b.x, -b.y, -b.z, -b.w); }
            if (dot > 0.9995) {
                const SD::QuatD r(a.x + (b2.x - a.x) * t, a.y + (b2.y - a.y) * t,
                    a.z + (b2.z - a.z) * t, a.w + (b2.w - a.w) * t);
                return SD::AnimQuatNormalize(r);
            }
            const double theta0 = std::acos(dot);
            const double theta = theta0 * t;
            const double sinTheta0 = std::sin(theta0);
            const double s0 = std::cos(theta) - dot * std::sin(theta) / sinTheta0;
            const double s1 = std::sin(theta) / sinTheta0;
            return SD::QuatD(a.x * s0 + b2.x * s1, a.y * s0 + b2.y * s1,
                a.z * s0 + b2.z * s1, a.w * s0 + b2.w * s1);
        }

        /// Samples a Vec3 channel (translation/scale); supports Step, Linear and CubicSpline interpolation.
        /// @param keys Keyframe sequence sorted ascending by time
        /// @param interp Interpolation mode
        /// @param time Sample time in seconds
        /// @return The sampled Vec3 value
        static SD::Vec3 AnimSampleVec3(const std::vector<SD::AnimVec3Key>& keys,
            SD::AnimInterp interp, double time) {
            if (keys.empty()) return SD::Vec3(0.0, 0.0, 0.0);
            if (keys.size() == 1) return keys[0].value;
            if (time <= keys.front().time) return keys.front().value;
            if (time >= keys.back().time) return keys.back().value;
            size_t k = 0;
            while (k + 1 < keys.size() && keys[k + 1].time < time) ++k;
            const SD::AnimVec3Key& a = keys[k];
            const SD::AnimVec3Key& b = keys[k + 1];
            const double dt = b.time - a.time;
            if (dt <= 0.0) return a.value;
            const double t = (time - a.time) / dt;
            if (interp == SD::AnimInterp::Step) return a.value;
            if (interp == SD::AnimInterp::CubicSpline) {
                // glTF CUBICSPLINE tangents must be scaled by the time interval (Hermite basis functions)
                const double t2 = t * t, t3 = t2 * t;
                const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
                const double h10 = t3 - 2.0 * t2 + t;
                const double h01 = -2.0 * t3 + 3.0 * t2;
                const double h11 = t3 - t2;
                return SD::Vec3(
                    h00 * a.value.x + h10 * a.outTangent.x * dt + h01 * b.value.x + h11 * b.inTangent.x * dt,
                    h00 * a.value.y + h10 * a.outTangent.y * dt + h01 * b.value.y + h11 * b.inTangent.y * dt,
                    h00 * a.value.z + h10 * a.outTangent.z * dt + h01 * b.value.z + h11 * b.inTangent.z * dt);
            }
            // Linear
            return SD::Vec3(a.value.x + (b.value.x - a.value.x) * t,
                a.value.y + (b.value.y - a.value.y) * t,
                a.value.z + (b.value.z - a.value.z) * t);
        }

        /// Samples a Quat channel (rotation); supports Step, Linear and CubicSpline interpolation.
        /// @param keys Keyframe sequence sorted ascending by time
        /// @param interp Interpolation mode
        /// @param time Sample time in seconds
        /// @return The sampled, normalized quaternion
        static SD::QuatD AnimSampleQuat(const std::vector<SD::AnimQuatKey>& keys,
            SD::AnimInterp interp, double time) {
            if (keys.empty()) return SD::QuatD(0.0, 0.0, 0.0, 1.0);
            if (keys.size() == 1) return keys[0].value;
            if (time <= keys.front().time) return keys.front().value;
            if (time >= keys.back().time) return keys.back().value;
            size_t k = 0;
            while (k + 1 < keys.size() && keys[k + 1].time < time) ++k;
            const SD::AnimQuatKey& a = keys[k];
            const SD::AnimQuatKey& b = keys[k + 1];
            const double dt = b.time - a.time;
            if (dt <= 0.0) return a.value;
            const double t = (time - a.time) / dt;
            if (interp == SD::AnimInterp::Step) return a.value;
            if (interp == SD::AnimInterp::CubicSpline) {
                // The quaternion cubic spline uses per-component Hermite plus normalization (Phase B approximation)
                const double t2 = t * t, t3 = t2 * t;
                const double h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
                const double h10 = t3 - 2.0 * t2 + t;
                const double h01 = -2.0 * t3 + 3.0 * t2;
                const double h11 = t3 - t2;
                const SD::QuatD q(
                    h00 * a.value.x + h10 * a.outTangent.x * dt + h01 * b.value.x + h11 * b.inTangent.x * dt,
                    h00 * a.value.y + h10 * a.outTangent.y * dt + h01 * b.value.y + h11 * b.inTangent.y * dt,
                    h00 * a.value.z + h10 * a.outTangent.z * dt + h01 * b.value.z + h11 * b.inTangent.z * dt,
                    h00 * a.value.w + h10 * a.outTangent.w * dt + h01 * b.value.w + h11 * b.inTangent.w * dt);
                return SD::AnimQuatNormalize(q);
            }
            return AnimSlerp(a.value, b.value, t);
        }

        /// Samples an AnimClip into a local TRS Pose.
        /// Bones absent from the clip fall back to the bind pose (the TRS stored in skel.bones); a channel whose bone cannot be resolved is skipped and recorded in err.
        /// @param skel Target skeleton
        /// @param clip Animation clip (times in seconds)
        /// @param time Sample time in seconds
        /// @param loop Whether to loop (when true, time is wrapped modulo clip.duration)
        /// @param out Output Pose (one entry per bone)
        /// @param err Error message (including unresolved channel bones)
        /// @return true on success; false when the skeleton is invalid or when loop is set and duration <= 0
        static bool SamplePose(const SD::Skeleton& skel, const SD::AnimClip& clip,
            double time, bool loop, SD::Pose& out, std::string& err) {
            if (!SD::AnimValidateSkeleton(skel, err)) return false;
            double t = time;
            if (loop) {
                if (clip.duration <= 0.0) { err = "clip duration <= 0 for loop"; return false; }
                t = std::fmod(t, clip.duration);
                if (t < 0.0) t += clip.duration;
            }
            out.rotations.resize(skel.bones.size());
            out.translations.resize(skel.bones.size());
            out.scales.resize(skel.bones.size());
            for (size_t i = 0; i < skel.bones.size(); ++i) {
                out.translations[i] = skel.bones[i].translation;
                out.rotations[i] = skel.bones[i].rotation;
                out.scales[i] = skel.bones[i].scale;
            }
            for (const auto& ch : clip.channels) {
                int bi = ch.boneIndex;
                if (bi < 0 || bi >= (int)skel.bones.size())
                    bi = SD::AnimFindBoneIndex(skel, ch.boneName);
                if (bi < 0) { err = "channel bone '" + ch.boneName + "' not found"; continue; }
                if (ch.targetPath == "rotation") {
                    out.rotations[(size_t)bi] = AnimSampleQuat(ch.quatKeys, ch.interp, t);
                }
                else if (ch.targetPath == "translation") {
                    out.translations[(size_t)bi] = AnimSampleVec3(ch.vecKeys, ch.interp, t);
                }
                else if (ch.targetPath == "scale") {
                    out.scales[(size_t)bi] = AnimSampleVec3(ch.vecKeys, ch.interp, t);
                }
            }
            return true;
        }
        /// MMD IK (CCD): pulls the tip of every IK chain toward its target bone position.
/// links are ordered tip -> root; the links are rotated one at a time, constrained by ik.angleLimit (per-step angle cap) and the per-link limits.
/// Input inRot = local rotations after the "append" pass; output outRot = local rotations after "append + IK".
/// When the tip already coincides with the target in bind pose the angle stays near zero, so bind is untouched (skin identity is preserved).
        static bool SolveIkChains(const SD::Skeleton& skel,
            const std::vector<SD::QuatD>& inRot, const std::vector<SD::Vec3>& inTrans,
            const std::vector<SD::Vec3>& scales, std::vector<SD::QuatD>& outRot) {
            const size_t n = skel.bones.size();
            outRot = inRot;
            if (skel.iks.empty()) return true;

            // 1) Bind global matrices/positions (computed once, used to determine the effector of each chain)
            std::vector<SD::Mat4> bindG(n);
            {
                std::vector<char> bdone(n, 0);
                std::function<void(size_t)> bcalc = [&](size_t i) {
                    if (bdone[i]) return;
                    const int p = skel.bones[i].parent;
                    if (p >= 0 && !bdone[(size_t)p]) bcalc((size_t)p);
                    SD::Mat4 local;
                    SD::AnimMatFromTRS(skel.bones[i].translation, skel.bones[i].rotation,
                        skel.bones[i].scale, local);
                    bindG[i] = (p < 0) ? local : Mathematics_and_Physics::Mul(bindG[(size_t)p], local);
                    bdone[i] = 1;
                    };
                for (size_t i = 0; i < n; ++i) bcalc(i);
            }
            auto bindPos = [&](int b) -> SD::Vec3 {
                return SD::Vec3(bindG[(size_t)b].v[12], bindG[(size_t)b].v[13], bindG[(size_t)b].v[14]);
                };

            // 2) Current globals (parent-before-child recursion, tolerant of unordered bone indices)
            std::vector<SD::Mat4> g(n);
            std::vector<char> gDone(n, 0);
            auto computeGlobals = [&]() {
                std::fill(gDone.begin(), gDone.end(), 0);
                std::function<void(size_t)> calc = [&](size_t i) {
                    if (gDone[i]) return;
                    const int p = skel.bones[i].parent;
                    if (p >= 0 && !gDone[(size_t)p]) calc((size_t)p);
                    SD::Mat4 local;
                    SD::AnimMatFromTRS(inTrans[i], outRot[i], scales[i], local);
                    g[i] = (p < 0) ? local : Mathematics_and_Physics::Mul(g[(size_t)p], local);
                    gDone[i] = 1;
                    };
                for (size_t i = 0; i < n; ++i) calc(i);
                };
            computeGlobals();
            auto worldPos = [&](int b) -> SD::Vec3 {
                return SD::Vec3(g[(size_t)b].v[12], g[(size_t)b].v[13], g[(size_t)b].v[14]);
                };

            for (const auto& ik : skel.iks) {
                if (ik.targetBone < 0 || ik.targetBone >= (int)n || ik.links.empty()) continue;
                // effector = a child of links[0] that is not itself part of links; among several candidates pick the one closest to the target in bind pose; fall back to links[0] when none exists.
// Leg IK: links[0] = knee (hiza) -> effector = ankle. Never search globally for "the bone nearest to the target", because that can pick a bone outside the chain.
                std::set<int> linkSet;
                for (const auto& l : ik.links) linkSet.insert(l.bone);
                const int l0 = ik.links[0].bone;
                const SD::Vec3 tgtBind = bindPos(ik.targetBone);
                int effector = -1;
                double bestD = 1e30;
                for (int b = 0; b < (int)n; ++b) {
                    if (b == l0 || skel.bones[b].parent != l0 || linkSet.count(b)) continue;
                    const double d = LenSq(Sub(bindPos(b), tgtBind));
                    if (d < bestD) { bestD = d; effector = b; }
                }
                if (effector < 0) effector = l0;

                const int iterations = ik.loopCount > 0 ? ik.loopCount : 1;
                for (int it = 0; it < iterations; ++it) {
                    const SD::Vec3 goal = worldPos(ik.targetBone);
                    bool changed = false;
                    // links are ordered from near the tip to the root (knee -> foot); each bone pulls the effector toward the goal
                    for (const auto& link : ik.links) {
                        const int b = link.bone;
                        if (b < 0 || b >= (int)n) continue;
                        const SD::Vec3 tipPos = worldPos(effector);   // Re-read the end position before rotating each bone
                        const SD::Vec3 posB = worldPos(b);
                        SD::Vec3 toTip = Sub(tipPos, posB);
                        SD::Vec3 toGoal = Sub(goal, posB);
                        const double lt = Len(toTip), lg = Len(toGoal);
                        if (lt < 1e-9 || lg < 1e-9) continue;
                        toTip = Mul(toTip, 1.0 / lt);
                        toGoal = Mul(toGoal, 1.0 / lg);
                        const double cosA = Clamp(Dot(toTip, toGoal), -1.0, 1.0);
                        if (cosA > 0.999999) continue;
                        double ang = std::acos(cosA);
                        if (ik.angleLimit > 0.0) ang = std::min(ang, ik.angleLimit);
                        SD::Vec3 axis = Cross(toTip, toGoal);
                        const double al = Len(axis);
                        if (al < 1e-9) continue;
                        axis = Mul(axis, 1.0 / al);

                        const SD::QuatD worldDelta = SD::AnimQuatFromAxisAngle(axis, ang);
                        // World delta -> parent space of bone b: localDelta = RotParent⁻¹ · worldDelta · RotParent
                        SD::QuatD rotParent(0.0, 0.0, 0.0, 1.0);
                        const int par = skel.bones[b].parent;
                        if (par >= 0) rotParent = SD::AnimMatToQuat(g[(size_t)par]);
                        const SD::QuatD rotParentInv = SD::AnimQuatInverse(rotParent);
                        SD::QuatD localDelta = SD::AnimQuatNormalize(
                            SD::AnimQuatMul(SD::AnimQuatMul(rotParentInv, worldDelta), rotParent));
                        if (link.hasLimit) {
                            const SD::Vec3 e = SD::AnimQuatToEulerXYZ(localDelta);
                            const SD::Vec3 ce(Clamp(e.x, link.limitLow.x, link.limitHigh.x),
                                Clamp(e.y, link.limitLow.y, link.limitHigh.y),
                                Clamp(e.z, link.limitLow.z, link.limitHigh.z));
                            localDelta = SD::AnimEulerToQuatXYZ(ce);
                        }
                        outRot[(size_t)b] = SD::AnimQuatNormalize(
                            SD::AnimQuatMul(localDelta, outRot[(size_t)b]));
                        computeGlobals();
                        changed = true;
                    }
                    if (!changed) break;
                }
            }
            return true;
        }
        /// Computes the global matrix and skinning matrix of every bone from Skeleton + Pose.
        /// local[i] = TRS(pose)；global[i] = parent==-1 ? local[i] : Mul(global[parent], local[i])；skin[i] = Mul(global[i], invBindMatrix[i])。
        /// @param skel Skeleton
        /// @param pose Local TRS values (one entry per bone)
        /// @param outGlobal Output global matrices
        /// @param outSkin Output skinning matrices (global * invBind)
        /// @param err Error message
        /// @return true on success; false when the Pose size does not match the skeleton
        static bool ComputeSkinMatrices(const SD::Skeleton& skel, const SD::Pose& pose,
            std::vector<SD::Mat4>& outGlobal, std::vector<SD::Mat4>& outSkin, std::string& err) {
            if (!SD::AnimValidatePose(skel, pose, err)) return false;
            const size_t n = skel.bones.size();
            outGlobal.resize(n);
            outSkin.resize(n);

            // ---- Effective local TRS: copy the pose first, then stack MMD "append" (grant) in dependency order ----
            std::vector<SD::QuatD> effRot(n);
            std::vector<SD::Vec3> effTrans(n);
            for (size_t i = 0; i < n; ++i) {
                effRot[i] = pose.rotations[i];
                effTrans[i] = pose.translations[i];
            }
            std::vector<char> grantDone(n, 0);
            std::function<void(size_t)> applyGrant = [&](size_t i) {
                if (grantDone[i]) return;
                grantDone[i] = 1;   // Mark first to guard against cycles (the append graph must be a DAG)
                const SD::Bone& b = skel.bones[i];
                if (b.appendParent >= 0 && b.appendParent < (int)n) {
                    applyGrant((size_t)b.appendParent);
                    const double r = Clamp(b.appendRatio, 0.0, 1.0);
                    if (b.appendRotation) {
                        // three.js GrantSolver: first slerp(identity, append-parent rotation, ratio), then premultiply
                        const SD::QuatD scaled = SD::AnimQuatSlerp(
                            SD::QuatD(0.0, 0.0, 0.0, 1.0), effRot[(size_t)b.appendParent], r);
                        effRot[i] = SD::AnimQuatNormalize(SD::AnimQuatMul(scaled, effRot[i]));
                    }
                    if (b.appendTranslation) {
                        // Translation append: add the append-parent displacement relative to bind scaled by ratio (inherit the parent motion, not its absolute position)
                        const SD::Vec3 delta = Sub(effTrans[(size_t)b.appendParent],
                            skel.bones[(size_t)b.appendParent].translation);
                        effTrans[i] = SD::Vec3(effTrans[i].x + delta.x * r,
                            effTrans[i].y + delta.y * r, effTrans[i].z + delta.z * r);
                    }
                }
                };
            for (size_t i = 0; i < n; ++i)
                if (skel.bones[i].appendRotation || skel.bones[i].appendTranslation)
                    applyGrant(i);

// ---- MMD IK (CCD): after the append pass and before computing globals ----
            std::vector<SD::QuatD> ikRot;
            if (!SolveIkChains(skel, effRot, effTrans, pose.scales, ikRot)) return false;
            effRot = std::move(ikRot);

            std::vector<char> done(n, 0);
            // Compute globals recursively along the parent chain first, tolerant of unordered bone indices
            std::function<void(size_t)> calc = [&](size_t i) {
                if (done[i]) return;
                const int p = skel.bones[i].parent;
                if (p >= 0 && !done[(size_t)p]) calc((size_t)p);
                SD::Mat4 local;
                SD::AnimMatFromTRS(effTrans[i], effRot[i], pose.scales[i], local);
                outGlobal[i] = (p < 0) ? local : Mathematics_and_Physics::Mul(outGlobal[(size_t)p], local);
                outSkin[i] = Mathematics_and_Physics::Mul(outGlobal[i], skel.bones[i].invBindMatrix);
                done[i] = 1;
                };
            for (size_t i = 0; i < n; ++i) calc(i);
            return true;
        }

        /// Performs linear blend skinning of a SkinnedMesh with the skinning matrices and outputs vertices plus optional normals.
        /// Normals use only the upper-left 3x3 rotation/scale block of the skinning matrix (no translation); with non-uniform scale the result is approximate and a warning is written to err.
        /// @param skel Skeleton
        /// @param mesh Skinned mesh
        /// @param skinMats Skinning matrices (size == bones.size())
        /// @param outPos Output skinned vertices
        /// @param outNrm Output skinned normals (stays empty when mesh.normals is empty)
        /// @param err Error message (including the non-uniform scale approximation warning)
        /// @return true on success; false when matrix or skin sizes mismatch or a joint cannot be resolved
        static bool SkinMesh(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, std::vector<SD::Vec3>& outPos,
            std::vector<SD::Vec3>& outNrm, std::string& err) {
            if (skinMats.size() != skel.bones.size()) { err = "skin matrix count mismatch"; return false; }
            std::vector<uint8_t> slotToBone;
            if (!SD::AnimResolveSkinJointIndices(skel, mesh, slotToBone, err)) return false;
            const size_t vn = mesh.vertices.size();
            if (mesh.skin.size() != vn) { err = "skin size mismatch with vertices"; return false; }
            outPos.resize(vn);
            outNrm.clear();
            const bool hasNormals = mesh.normals.size() == vn;
            if (hasNormals) outNrm.resize(vn);
            bool nonUniform = false;
                        for (const auto& b : skel.bones) {
                if (std::fabs(b.scale.x - 1.0) > 1e-9 || std::fabs(b.scale.y - 1.0) > 1e-9 ||
                    std::fabs(b.scale.z - 1.0) > 1e-9) { nonUniform = true; break; }
            }
            const bool hasSdef = (mesh.sdefC.size() == vn && mesh.sdefR0.size() == vn && mesh.sdefR1.size() == vn);
            for (size_t i = 0; i < vn; ++i) {
                const SD::SkinVertex& sv = mesh.skin[i];
                // ---- SDEF branch (PMX spherical deformation): inf[0]/inf[1] follow the bone0/bone1 order (not sorted by weight) ----
                if (hasSdef && sv.sdef != 0 && sv.inf[0].weight != 0 && sv.inf[1].weight != 0) {
                    const double w0 = (double)sv.inf[0].weight / 255.0;
                    const double w1 = 1.0 - w0;
                    const SD::Mat4& m0 = skinMats[slotToBone[sv.inf[0].joint]];
                    const SD::Mat4& m1 = skinMats[slotToBone[sv.inf[1].joint]];
                    const SD::Vec3 C = mesh.sdefC[i], R0 = mesh.sdefR0[i], R1 = mesh.sdefR1[i];
                    const SD::Vec3 r0p = Add(R0, C), r1p = Add(R1, C);
                    const double l0 = Len(r0p), l1 = Len(r1p);
                    // Influence ratio: |R0+C| against |R1+C| (standard MMD SDEF)
                    const double w3 = (std::fabs(l0 - l1) < 1e-4) ? 0.5 : Clamp(l0 / (l0 + l1), 0.0, 1.0);
                    const double w2 = 1.0 - w3;
                    SD::Mat4 mrc, dm;
                    for (int k = 0; k < 16; ++k) {
                        mrc.v[k] = m0.v[k] * w0 + m1.v[k] * w1;   // Center point uses the blended matrix
                        dm.v[k] = m0.v[k] - m1.v[k];
                    }
                    SD::Vec3 prc = SD::TransformPointM(mrc, C);
                    const SD::Vec3 d0 = SD::TransformPointM(dm, r0p);   // (m0-m1)·(R0+C)
                    const SD::Vec3 d1 = SD::TransformPointM(dm, r1p);   // (m0-m1)·(R1+C)
                    const double f = w0 * w1;   // Differential correction = w0·w1·(w2·d0 − w3·d1)
                    prc.x += f * (w2 * d0.x - w3 * d1.x);
                    prc.y += f * (w2 * d0.y - w3 * d1.y);
                    prc.z += f * (w2 * d0.z - w3 * d1.z);
                    // Rotation part: slerp(bone0 rotation, bone1 rotation, w3) applied to (P - C)
                    const SD::QuatD qr = SD::AnimQuatSlerp(SD::AnimMatToQuat(m0), SD::AnimMatToQuat(m1), w3);
                    const SD::Vec3 dv = SD::AnimQuatRotate(qr, Sub(mesh.vertices[i], C));
                    outPos[i] = SD::Vec3(prc.x + dv.x, prc.y + dv.y, prc.z + dv.z);
                    if (hasNormals) {
                        const SD::Vec3 n = SD::AnimQuatRotate(qr, mesh.normals[i]);
                        const double nl = Len(n);
                        outNrm[i] = (nl > 1e-12) ? Normalize(n) : SD::Vec3(0.0, 0.0, 1.0);
                    }
                    continue;
                }
                // ---- LBS branch (original logic unchanged) ----
                SD::Vec3 acc(0.0, 0.0, 0.0);
                for (int k = 0; k < 4; ++k) {
                    const uint8_t w = sv.inf[k].weight;
                    if (w == 0) continue;
                    const uint8_t bone = slotToBone[sv.inf[k].joint];
                    const double wf = (double)w / 255.0;
                    const SD::Vec3 p = SD::TransformPointM(skinMats[bone], mesh.vertices[i]);
                    acc.x += wf * p.x; acc.y += wf * p.y; acc.z += wf * p.z;
                }
                outPos[i] = acc;
                if (hasNormals) {
                    SD::Vec3 nacc(0.0, 0.0, 0.0);
                    for (int k = 0; k < 4; ++k) {
                        const uint8_t w = sv.inf[k].weight;
                        if (w == 0) continue;
                        const uint8_t bone = slotToBone[sv.inf[k].joint];
                        const double wf = (double)w / 255.0;
                        const SD::Mat4& m = skinMats[bone];
                        const SD::Vec3& n = mesh.normals[i];
                        // Upper-left 3x3 rotation/scale block (column-major: column 1 = v[0..2], column 2 = v[4..6], column 3 = v[8..10])
                        const SD::Vec3 tn(m.v[0] * n.x + m.v[4] * n.y + m.v[8] * n.z,
                            m.v[1] * n.x + m.v[5] * n.y + m.v[9] * n.z,
                            m.v[2] * n.x + m.v[6] * n.y + m.v[10] * n.z);
                        nacc.x += wf * tn.x; nacc.y += wf * tn.y; nacc.z += wf * tn.z;
                    }
                    const double l = Len(nacc);
                    outNrm[i] = (l > 1e-12) ? Normalize(nacc) : SD::Vec3(0.0, 0.0, 1.0);
                }
            }
            if (nonUniform && hasNormals)
                err = "non-uniform scale normal approximation";
            return true;
        }

        // ---------------- Phase E: DQS (dual quaternion skinning) ----------------

        struct DualQuat {
            SD::QuatD real;   // Rotation (unit quaternion)
            SD::QuatD dual;   // Dual part = 0.5 · qt ⊗ real
            DualQuat() : real(0.0, 0.0, 0.0, 1.0), dual(0.0, 0.0, 0.0, 0.0) {}
        };

        /// Mat4 (rigid) -> dual quaternion: real = rotation quaternion, dual = 0.5 * (translation quaternion * real).
        static void AnimMatToDualQuat(const SD::Mat4& m, DualQuat& dq) {
            dq.real = SD::AnimMatToQuat(m);   // Already normalized
            const SD::QuatD qt(m.v[12], m.v[13], m.v[14], 0.0);
            const SD::QuatD qe = SD::AnimQuatMul(qt, dq.real);
            dq.dual = SD::QuatD(0.5 * qe.x, 0.5 * qe.y, 0.5 * qe.z, 0.5 * qe.w);
        }

        /// Dual quaternion point transform: the vector part of p' = R(real) * p + 2 * (dual * conj(real)).
        static SD::Vec3 AnimDualQuatTransform(const DualQuat& dq, const SD::Vec3& p) {
            const SD::Vec3 rot = SD::AnimQuatRotate(dq.real, p);
            const SD::QuatD conj = SD::AnimQuatConjugate(dq.real);
            const SD::QuatD tq = SD::AnimQuatMul(dq.dual, conj);
            return SD::Vec3(rot.x + 2.0 * tq.x, rot.y + 2.0 * tq.y, rot.z + 2.0 * tq.z);
        }

        /// Pure DQS skinning: the influence dual quaternions are blended by weight (sign correction avoids cancellation) and the point is transformed by the normalized real part.
        /// With non-uniform scale the transform is approximated as rigid and a warning is written to err.
        static bool SkinMeshDQS(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, std::vector<SD::Vec3>& outPos,
            std::vector<SD::Vec3>& outNrm, std::string& err) {
            if (skinMats.size() != skel.bones.size()) { err = "skin matrix count mismatch"; return false; }
            std::vector<uint8_t> slotToBone;
            if (!SD::AnimResolveSkinJointIndices(skel, mesh, slotToBone, err)) return false;
            const size_t vn = mesh.vertices.size();
            if (mesh.skin.size() != vn) { err = "skin size mismatch with vertices"; return false; }
            const bool hasNormals = mesh.normals.size() == vn;
            std::vector<DualQuat> dqs(skel.bones.size());
            for (size_t b = 0; b < skel.bones.size(); ++b)
                AnimMatToDualQuat(skinMats[b], dqs[b]);

            outPos.resize(vn);
            outNrm.clear();
            if (hasNormals) outNrm.resize(vn);
            for (size_t i = 0; i < vn; ++i) {
                const SD::SkinVertex& sv = mesh.skin[i];
                SD::QuatD sumR(0.0, 0.0, 0.0, 0.0);
                SD::QuatD sumD(0.0, 0.0, 0.0, 0.0);
                SD::QuatD ref(0.0, 0.0, 0.0, 1.0);
                bool first = true;
                for (int k = 0; k < 4; ++k) {
                    const uint8_t w = sv.inf[k].weight;
                    if (w == 0) continue;
                    const uint8_t bone = slotToBone[sv.inf[k].joint];
                    const double wf = (double)w / 255.0;
                    const DualQuat& dq = dqs[bone];
                    double sign = 1.0;
                    if (first) { ref = dq.real; first = false; }
                    else {
                        const double dot = ref.x * dq.real.x + ref.y * dq.real.y
                            + ref.z * dq.real.z + ref.w * dq.real.w;
                        if (dot < 0.0) sign = -1.0;
                    }
                    sumR = SD::QuatD(sumR.x + wf * sign * dq.real.x, sumR.y + wf * sign * dq.real.y,
                        sumR.z + wf * sign * dq.real.z, sumR.w + wf * sign * dq.real.w);
                    sumD = SD::QuatD(sumD.x + wf * sign * dq.dual.x, sumD.y + wf * sign * dq.dual.y,
                        sumD.z + wf * sign * dq.dual.z, sumD.w + wf * sign * dq.dual.w);
                }
                const double sumLen = std::sqrt(
                    sumR.x * sumR.x + sumR.y * sumR.y + sumR.z * sumR.z + sumR.w * sumR.w);
                if (sumLen < 1e-12) {
                    outPos[i] = mesh.vertices[i];
                    if (hasNormals) outNrm[i] = mesh.normals[i];
                    continue;
                }
                const SD::QuatD qr(sumR.x / sumLen, sumR.y / sumLen,
                    sumR.z / sumLen, sumR.w / sumLen);
                DualQuat dq;
                dq.real = qr;
                dq.dual = SD::QuatD(sumD.x / sumLen, sumD.y / sumLen,
                    sumD.z / sumLen, sumD.w / sumLen);
                outPos[i] = AnimDualQuatTransform(dq, mesh.vertices[i]);
                if (hasNormals) {
                    const SD::Vec3 n = SD::AnimQuatRotate(qr, mesh.normals[i]);
                    const double l = Len(n);
                    outNrm[i] = (l > 1e-12) ? Normalize(n) : SD::Vec3(0.0, 0.0, 1.0);
                }
            }
            bool nonUniform = false;
            for (const auto& b : skel.bones)
                if (std::fabs(b.scale.x - 1.0) > 1e-9 || std::fabs(b.scale.y - 1.0) > 1e-9 ||
                    std::fabs(b.scale.z - 1.0) > 1e-9) { nonUniform = true; break; }
            if (nonUniform && hasNormals) err = "non-uniform scale normal approximation (DQS rigid approx)";
            return true;
        }

        /// Mixed skinning: computes the DQS weight from dqsMask (per slot) and linearly blends LBS with DQS.
        /// When dqsMask is empty or the size mismatches, falls back to pure LBS and writes err.
        /// dqsW = Sum(wi * mask[slot]); mask = 1 at the joints (DQS avoids collapse) and mask = 0 on the torso (LBS).
        static bool SkinMeshHybrid(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, std::vector<SD::Vec3>& outPos,
            std::vector<SD::Vec3>& outNrm, std::string& err) {
            std::vector<SD::Vec3> lbsPos, lbsNrm;
            if (!SkinMesh(skel, mesh, skinMats, lbsPos, lbsNrm, err)) return false;
            if (mesh.dqsMask.empty()) {
                outPos = std::move(lbsPos);
                outNrm = std::move(lbsNrm);
                return true;
            }
            if (mesh.dqsMask.size() != mesh.jointNames.size()) {
                err = "dqsMask size mismatch with jointNames; LBS fallback";
                outPos = std::move(lbsPos);
                outNrm = std::move(lbsNrm);
                return false;
            }
            std::vector<SD::Vec3> dqsPos, dqsNrm;
            if (!SkinMeshDQS(skel, mesh, skinMats, dqsPos, dqsNrm, err)) return false;

            std::vector<uint8_t> slotToBone;
            if (!SD::AnimResolveSkinJointIndices(skel, mesh, slotToBone, err)) return false;
            const size_t vn = mesh.vertices.size();
            const bool hasNormals = mesh.normals.size() == vn;
            outPos.resize(vn);
            outNrm.clear();
            if (hasNormals) outNrm.resize(vn);
            for (size_t i = 0; i < vn; ++i) {
                const SD::SkinVertex& sv = mesh.skin[i];
                double dqsW = 0.0;
                for (int k = 0; k < 4; ++k) {
                    const uint8_t w = sv.inf[k].weight;
                    if (w == 0) continue;
                    const double wf = (double)w / 255.0;
                    if (mesh.dqsMask[sv.inf[k].joint] != 0) dqsW += wf;
                }
                dqsW = Clamp(dqsW, 0.0, 1.0);
                outPos[i] = SD::Vec3(
                    lbsPos[i].x * (1.0 - dqsW) + dqsPos[i].x * dqsW,
                    lbsPos[i].y * (1.0 - dqsW) + dqsPos[i].y * dqsW,
                    lbsPos[i].z * (1.0 - dqsW) + dqsPos[i].z * dqsW);
                if (hasNormals) {
                    SD::Vec3 n(
                        lbsNrm[i].x * (1.0 - dqsW) + dqsNrm[i].x * dqsW,
                        lbsNrm[i].y * (1.0 - dqsW) + dqsNrm[i].y * dqsW,
                        lbsNrm[i].z * (1.0 - dqsW) + dqsNrm[i].z * dqsW);
                    const double l = Len(n);
                    outNrm[i] = (l > 1e-12) ? Normalize(n) : SD::Vec3(0.0, 0.0, 1.0);
                }
            }
            return true;
        }

        /// Writes the skinning result into a DynamicObject (model-local vertices plus world TRS) and hooks it into rendering with no extra buffers.

        /// Writes the skinning result into a DynamicObject (model-local vertices plus character world TRS) and hooks it into rendering with no extra buffers.
        /// Flash FetchTriangle converts non-rigid dynamicObjects to world space with TransformPoint(vertices, position, rotation, scale),
        /// and Pro feeds DynamicObject vertices into its BVH; therefore only local vertices plus the world TRS are written and normals are left out (the renderer derives them from the triangle geometry).
        /// @param skel Skeleton
        /// @param mesh Skinned mesh
        /// @param skinMats Skinning matrices (size == bones.size())
        /// @param position Character world translation
        /// @param rotation Character world rotation (intrinsic XYZ Euler)
        /// @param scale Character world scale
        /// @param out Output DynamicObject (vertices/indices/uvs/materialId/position/rotation/scale)
        /// @param err Error message
        /// @return true on success
        static bool BuildSkinnedObject(const SD::Skeleton& skel, const SD::SkinnedMesh& mesh,
            const std::vector<SD::Mat4>& skinMats, const SD::Vec3& position,
            const SD::Vec3& rotation, const SD::Vec3& scale,
            SD::DynamicObject& out, std::string& err) {
            std::vector<SD::Vec3> pos, nrm;
            if (!SkinMesh(skel, mesh, skinMats, pos, nrm, err)) return false;
            out = SD::DynamicObject();
            out.vertices = std::move(pos);
            out.normals = std::move(nrm);   // Smooth normals are handed to the renderer together with the vertices (otherwise flat shading would result)
            out.indices = mesh.triangles;
            out.uvs = mesh.uvs;
            out.materialId = mesh.materialId;
            out.position = position;
            out.rotation = rotation;
            out.scale = scale;
            out.rigid = false;
            return true;
        }

        // ---------------- Phase B: bind / blend / morph / IK / gait / evaluation pipeline ----------------

        /// bind pose: builds the local Pose directly from the skeleton TRS
        static SD::Pose BindPose(const SD::Skeleton& skel) {
            SD::Pose p;
            p.translations.reserve(skel.bones.size());
            p.rotations.reserve(skel.bones.size());
            p.scales.reserve(skel.bones.size());
            for (const auto& b : skel.bones) {
                p.translations.push_back(b.translation);
                p.rotations.push_back(b.rotation);
                p.scales.push_back(b.scale);
            }
            return p;
        }

        /// Blends two Poses by weight: translation/scale linearly, rotation with slerp.
        static bool BlendPoses(const SD::Pose& a, const SD::Pose& b, double w, SD::Pose& out) {
            const size_t n = a.rotations.size();
            if (b.rotations.size() != n || a.translations.size() != n ||
                b.translations.size() != n || a.scales.size() != n || b.scales.size() != n) return false;
            const double wa = 1.0 - w;
            out.rotations.resize(n);
            out.translations.resize(n);
            out.scales.resize(n);
            for (size_t i = 0; i < n; ++i) {
                out.translations[i] = SD::Vec3(
                    a.translations[i].x * wa + b.translations[i].x * w,
                    a.translations[i].y * wa + b.translations[i].y * w,
                    a.translations[i].z * wa + b.translations[i].z * w);
                out.scales[i] = SD::Vec3(
                    a.scales[i].x * wa + b.scales[i].x * w,
                    a.scales[i].y * wa + b.scales[i].y * w,
                    a.scales[i].z * wa + b.scales[i].z * w);
                out.rotations[i] = AnimSlerp(a.rotations[i], b.rotations[i], w);
            }
            return true;
        }

        /// Blends several Poses by normalized weights (rotations accumulate pairwise in order via slerp, which is an approximation).
        static bool BlendPoseList(const std::vector<SD::Pose>& poses,
            const std::vector<double>& weights, SD::Pose& out) {
            if (poses.empty() || poses.size() != weights.size()) return false;
            double sum = 0.0;
            for (double w : weights) sum += w;
            if (sum <= 0.0) return false;
            const size_t n = poses[0].rotations.size();
            for (const auto& p : poses)
                if (p.rotations.size() != n || p.translations.size() != n || p.scales.size() != n) return false;
            out.translations.assign(n, SD::Vec3(0.0, 0.0, 0.0));
            out.scales.assign(n, SD::Vec3(0.0, 0.0, 0.0));
            for (size_t i = 0; i < n; ++i) {
                double tx = 0.0, ty = 0.0, tz = 0.0, sx = 0.0, sy = 0.0, sz = 0.0;
                for (size_t p = 0; p < poses.size(); ++p) {
                    const double w = weights[p] / sum;
                    tx += poses[p].translations[i].x * w;
                    ty += poses[p].translations[i].y * w;
                    tz += poses[p].translations[i].z * w;
                    sx += poses[p].scales[i].x * w;
                    sy += poses[p].scales[i].y * w;
                    sz += poses[p].scales[i].z * w;
                }
                out.translations[i] = SD::Vec3(tx, ty, tz);
                out.scales[i] = SD::Vec3(sx, sy, sz);
            }
            out.rotations.resize(n);
            for (size_t i = 0; i < n; ++i) {
                size_t first = 0;
                while (first < weights.size() && weights[first] <= 0.0) ++first;
                if (first >= weights.size()) { out.rotations[i] = SD::QuatD(0.0, 0.0, 0.0, 1.0); continue; }
                SD::QuatD q = poses[first].rotations[i];
                double acc = weights[first];
                for (size_t p = first + 1; p < weights.size(); ++p) {
                    if (weights[p] <= 0.0) continue;
                    const double t = weights[p] / (acc + weights[p]);
                    q = AnimSlerp(q, poses[p].rotations[i], t);
                    acc += weights[p];
                }
                out.rotations[i] = q;
            }
            return true;
        }

        /// Applies morph deltas and returns the resulting mesh copy (skin/uv/triangles/materials unchanged).
        static bool ApplyMorph(const SD::SkinnedMesh& mesh, const std::vector<double>& weights,
            SD::SkinnedMesh& out, std::string& err) {
            if (weights.size() > mesh.morphs.size()) { err = "morph weight count exceeds morph targets"; return false; }
            out = mesh;
            for (size_t m = 0; m < weights.size(); ++m) {
                const double w = weights[m];
                if (w == 0.0) continue;
                const SD::MorphTarget& mt = mesh.morphs[m];
                if (mt.positionDelta.size() == out.vertices.size())
                    for (size_t i = 0; i < out.vertices.size(); ++i)
                        out.vertices[i] = Add(out.vertices[i], Mul(mt.positionDelta[i], w));
                if (mt.normalDelta.size() == out.normals.size())
                    for (size_t i = 0; i < out.normals.size(); ++i)
                        out.normals[i] = Normalize(Add(out.normals[i], Mul(mt.normalDelta[i], w)));
                if (mt.tangentDelta.size() == out.tangents.size())
                    for (size_t i = 0; i < out.tangents.size(); ++i)
                        out.tangents[i] = Normalize(Add(out.tangents[i], Mul(mt.tangentDelta[i], w)));
                auto applyUvDelta = [&](std::vector<SD::TexCoord>& uvs,
                    const std::vector<SD::TexCoord>& deltas) {
                        if (deltas.size() == uvs.size())
                            for (size_t i = 0; i < uvs.size(); ++i) {
                                uvs[i].u += deltas[i].u * w;
                                uvs[i].v += deltas[i].v * w;
                            }
                    };
                applyUvDelta(out.uvs, mt.uvDelta);
                applyUvDelta(out.uvs1, mt.uvDelta1);
                applyUvDelta(out.uvs2, mt.uvDelta2);
                applyUvDelta(out.uvs3, mt.uvDelta3);
                applyUvDelta(out.uvs4, mt.uvDelta4);
            }
            return true;
        }

        /// Analytic two-bone IK (root -> mid -> tip) that modifies the local rotations of the pose in place.
        /// Assumes bones have unit scale (the upper-left 3x3 of each global matrix is pure rotation).
        static bool SolveTwoBoneIk(const SD::Skeleton& skel, const SD::IkChain& chain,
            const SD::Vec3& target, SD::Pose& pose, std::string& err) {
            const int rootIdx = SD::AnimFindBoneIndex(skel, chain.rootBone);
            const int midIdx = SD::AnimFindBoneIndex(skel, chain.midBone);
            const int tipIdx = SD::AnimFindBoneIndex(skel, chain.tipBone);
            if (rootIdx < 0 || midIdx < 0 || tipIdx < 0) { err = "ik chain bone not found"; return false; }
            if (!SD::AnimValidatePose(skel, pose, err)) return false;

            std::vector<SD::Mat4> g, unused;
            if (!ComputeSkinMatrices(skel, pose, g, unused, err)) return false;
            auto pos = [&](int i) { return SD::Vec3(g[(size_t)i].v[12], g[(size_t)i].v[13], g[(size_t)i].v[14]); };
            const SD::Vec3 r0 = pos(rootIdx), m0 = pos(midIdx), t0 = pos(tipIdx);
            const double L1 = Len(Sub(m0, r0)), L2 = Len(Sub(t0, m0));
            if (L1 < 1e-9 || L2 < 1e-9) { err = "degenerate ik chain"; return false; }
            const double reach = Len(Sub(target, r0));
            if (reach < 1e-9) { err = "ik target at root"; return false; }
            const SD::Vec3 dir = Normalize(Sub(target, r0));
            const double d = Clamp(reach, std::fabs(L1 - L2) + 1e-6, L1 + L2 - 1e-6);
            SD::Vec3 n = Cross(dir, Sub(chain.pole, r0));
            if (LenSq(n) < 1e-12) n = Cross(dir, SD::Vec3(0.0, 1.0, 0.0));
            if (LenSq(n) < 1e-12) n = Cross(dir, SD::Vec3(1.0, 0.0, 0.0));
            n = Normalize(n);
            const double cosA = Clamp((L1 * L1 + d * d - L2 * L2) / (2.0 * L1 * d), -1.0, 1.0);
            const double A = std::acos(cosA) * chain.bendSign;
            const SD::Vec3 mDir0 = Normalize(Sub(m0, r0));
            const SD::Vec3 newMidDir = SD::AnimQuatRotate(SD::AnimQuatFromAxisAngle(n, A), dir);
            const SD::Vec3 newMid = Add(r0, Mul(newMidDir, L1));
            const SD::Vec3 newTipDir = Normalize(Sub(target, newMid));
            const SD::Vec3 tipDir0 = Normalize(Sub(t0, m0));

            const SD::QuatD Rroot = SD::AnimMatToQuat(g[(size_t)rootIdx]);
            const SD::QuatD Rmid = SD::AnimMatToQuat(g[(size_t)midIdx]);
            const SD::QuatD dqRoot = SD::AnimQuatFromTo(mDir0, newMidDir);
            const SD::QuatD dqMid = SD::AnimQuatFromTo(tipDir0, newTipDir);
            const SD::QuatD Rroot2 = SD::AnimQuatMul(dqRoot, Rroot);
            const SD::QuatD Rmid2 = SD::AnimQuatMul(dqMid, Rmid);

            const int parentRoot = skel.bones[(size_t)rootIdx].parent;
            const SD::QuatD Rparent = (parentRoot < 0) ? SD::QuatD(0.0, 0.0, 0.0, 1.0)
                : SD::AnimMatToQuat(g[(size_t)parentRoot]);
            pose.rotations[(size_t)rootIdx] = SD::AnimQuatNormalize(SD::AnimQuatMul(SD::AnimQuatInverse(Rparent), Rroot2));
            pose.rotations[(size_t)midIdx] = SD::AnimQuatNormalize(SD::AnimQuatMul(SD::AnimQuatInverse(Rroot2), Rmid2));
            return true;
        }

        /// Applies multi-chain IK from an IkConfig (targets are matched to chains by tipBone; a chain without a target is skipped).
        static bool ApplyIk(const SD::Skeleton& skel, const SD::IkConfig& cfg,
            const std::vector<SD::IkTarget>& targets, const SD::Pose& src, SD::Pose& out, std::string& err) {
            out = src;
            if (!cfg.enabled) return true;
            for (const auto& chain : cfg.chains) {
                const SD::IkTarget* tgt = nullptr;
                for (const auto& t : targets)
                    if (t.tipBone == chain.tipBone) { tgt = &t; break; }
                if (!tgt) continue;
                std::string e;
                if (!SolveTwoBoneIk(skel, chain, tgt->worldTarget, out, e)) {
                    if (!err.empty()) err += "; ";
                    err += e;
                }
            }
            return true;
        }

        /// Procedural gait Pose (bones located by VRM 0.x standard bone names; missing bones are skipped silently).
        static bool BuildGaitPose(const SD::Skeleton& skel, const SD::GaitConfig& cfg,
            double phaseTime, SD::Pose& out, std::string& err) {
            if (!SD::AnimValidateSkeleton(skel, err)) return false;
            if (cfg.cycleDuration <= 0.0) { err = "gait cycleDuration <= 0"; return false; }
            out = BindPose(skel);
            double ph = std::fmod(phaseTime, cfg.cycleDuration);
            if (ph < 0.0) ph += cfg.cycleDuration;
            const double phi = ph / cfg.cycleDuration;
            const double ang = 2.0 * Pi<double>() * phi;
            const double stride = cfg.strideAngle > 0.0 ? cfg.strideAngle : (cfg.stepLength / 0.9);
            const double bob = cfg.bobHeight * std::fabs(std::sin(ang));
            const double sway = cfg.hipSway * std::sin(ang);
            auto setT = [&](const char* name, const SD::Vec3& t) {
                const int i = SD::AnimFindBoneIndex(skel, name);
                if (i >= 0) out.translations[(size_t)i] = Add(out.translations[(size_t)i], t);
                };
            auto setR = [&](const char* name, const SD::Vec3& euler) {
                const int i = SD::AnimFindBoneIndex(skel, name);
                if (i < 0) return;
                const SD::QuatD qx = SD::AnimQuatFromAxisAngle(SD::Vec3(1.0, 0.0, 0.0), euler.x);
                const SD::QuatD qy = SD::AnimQuatFromAxisAngle(SD::Vec3(0.0, 1.0, 0.0), euler.y);
                const SD::QuatD qz = SD::AnimQuatFromAxisAngle(SD::Vec3(0.0, 0.0, 1.0), euler.z);
                out.rotations[(size_t)i] = SD::AnimQuatNormalize(SD::AnimQuatMul(qx, SD::AnimQuatMul(qy, qz)));
                };
            const double phiL = phi;
            const double phiR = std::fmod(phi + 0.5, 1.0);
            auto footLift = [&](double p) { return cfg.stepHeight * std::max(0.0, std::sin(2.0 * Pi<double>() * p)); };
            auto legAng = [&](double p) { return -stride * std::cos(2.0 * Pi<double>() * p); };
            setT("hips", SD::Vec3(sway, bob, 0.0));
            setR("leftUpperLeg", SD::Vec3(legAng(phiL), 0.0, 0.0));
            setR("rightUpperLeg", SD::Vec3(legAng(phiR), 0.0, 0.0));
            setR("leftLowerLeg", SD::Vec3(-cfg.kneeBend * footLift(phiL), 0.0, 0.0));
            setR("rightLowerLeg", SD::Vec3(-cfg.kneeBend * footLift(phiR), 0.0, 0.0));
            setR("leftFoot", SD::Vec3(-0.5 * cfg.kneeBend * footLift(phiL), 0.0, 0.0));
            setR("rightFoot", SD::Vec3(-0.5 * cfg.kneeBend * footLift(phiR), 0.0, 0.0));
            setR("leftUpperArm", SD::Vec3(cfg.armSwing * std::sin(ang), 0.0, 0.0));
            setR("rightUpperArm", SD::Vec3(-cfg.armSwing * std::sin(ang), 0.0, 0.0));
            return true;
        }

        /// Evaluation pipeline: poseOverride wins; otherwise sample -> blend -> gait -> IK.
        /// On success err may still carry non-fatal warnings (such as a missing channel bone); the return value is authoritative.
        static bool EvaluatePose(const SD::Skeleton& skel,
            const std::vector<SD::AnimClip>& clips, const SD::AnimState& state,
            const SD::Pose* overridePose, const SD::IkConfig* ik,
            const std::vector<SD::IkTarget>* ikTargets, const SD::GaitConfig* gait,
            double gaitTime, SD::Pose& out, std::string& err) {
            if (!SD::AnimValidateSkeleton(skel, err)) return false;
            if (overridePose) {
                if (SD::AnimValidatePose(skel, *overridePose, err)) { out = *overridePose; return true; }
                return false;
            }
            std::vector<SD::Pose> poses;
            std::vector<double> weights;
            for (const auto& ref : state.clips) {
                const SD::AnimClip* clip = nullptr;
                for (const auto& c : clips) if (c.name == ref.clipId) { clip = &c; break; }
                if (!clip) {
                    if (!err.empty()) err += "; ";
                    err += "clip '" + ref.clipId + "' not found";
                    continue;
                }
                SD::Pose p;
                std::string e;
                if (SamplePose(skel, *clip, ref.time, state.looping, p, e)) {
                    poses.push_back(std::move(p));
                    weights.push_back(ref.weight);
                }
                else if (!e.empty()) {
                    if (!err.empty()) err += "; ";
                    err += e;
                }
            }
            if (poses.empty()) {
                out = BindPose(skel);
                if (!err.empty()) err += "; ";
                err += "no valid clips";
                return false;
            }
            if (!BlendPoseList(poses, weights, out)) { out = BindPose(skel); return false; }
            if (gait) {
                SD::Pose gp;
                std::string e;
                if (BuildGaitPose(skel, *gait, gaitTime, gp, e)) {
                    SD::Pose merged;
                    if (BlendPoses(out, gp, Clamp(gait->blend, 0.0, 1.0), merged)) out = std::move(merged);
                }
                else if (!e.empty()) {
                    if (!err.empty()) err += "; ";
                    err += e;
                }
            }
            if (ik && ikTargets && ik->enabled) {
                SD::Pose ikOut;
                std::string e;
                if (ApplyIk(skel, *ik, *ikTargets, out, ikOut, e)) out = std::move(ikOut);
                if (!e.empty()) { if (!err.empty()) err += "; "; err += e; }
            }
            return true;
        }

        // ---------------- Phase B wrap-up: runtime character update pipeline ----------------

        /// Resolves the skeleton by its cached index, falling back to a name match on skeletonRef when that fails.
        static const SD::Skeleton* FindSkeleton(const SD::CharacterAssetPack& pack,
            const SD::CharacterDefinition& cd) {
            if (cd.skeletonId >= 0 && cd.skeletonId < (int)pack.skeletons.size())
                return &pack.skeletons[(size_t)cd.skeletonId];
            if (!cd.skeletonRef.empty())
                for (const auto& s : pack.skeletons) if (s.name == cd.skeletonRef) return &s;
            return nullptr;
        }

        /// Resolves the skinned mesh by its cached index, falling back to a name match on meshRef when that fails.
        static const SD::SkinnedMesh* FindMesh(const SD::CharacterAssetPack& pack,
            const SD::CharacterDefinition& cd) {
            if (cd.meshId >= 0 && cd.meshId < (int)pack.skinnedMeshes.size())
                return &pack.skinnedMeshes[(size_t)cd.meshId];
            if (!cd.meshRef.empty())
                for (const auto& m : pack.skinnedMeshes) if (m.name == cd.meshRef) return &m;
            return nullptr;
        }

        static const SD::IkConfig* FindIkConfig(const SD::CharacterAssetPack& pack, const std::string& id) {
            if (id.empty()) return nullptr;
            for (const auto& c : pack.ikConfigs) if (c.id == id) return &c;
            return nullptr;
        }
        static const SD::GaitConfig* FindGaitConfig(const SD::CharacterAssetPack& pack, const std::string& id) {
            if (id.empty()) return nullptr;
            for (const auto& c : pack.gaitConfigs) if (c.id == id) return &c;
            return nullptr;
        }

        /// Advances the time of every clip in an AnimState; when looping is true and duration > 0 the result is wrapped modulo duration (always non-negative).
        static void AdvanceAnimState(SD::AnimState& st, double dt, double duration) {
            for (auto& r : st.clips) {
                r.time += dt;
                if (st.looping && duration > 0.0) {
                    r.time = std::fmod(r.time, duration);
                    if (r.time < 0.0) r.time += duration;
                }
            }
        }

        /// Runtime character update pipeline: SkinnedInstance -> DynamicObject.
        /// Flow: resolve assets -> EvaluatePose -> ApplyMorph -> ComputeSkinMatrices -> BuildSkinnedObject.
        /// One-way data flow: only out is written; pack / inst / poseOverride are left untouched.
        /// @param pack      Asset pool (read-only)
        /// @param inst      Character instance (read-only; poseOverride is owned by main)
        /// @param ikTargets IK targets (may be empty)
        /// @param gaitTime  Gait phase time in seconds
        /// @param out       Output skinned DynamicObject (model-local vertices plus world TRS)
        /// @param err       Error message; on success it may still carry non-fatal warnings (the return value is authoritative)
        /// @return true on success
        static bool UpdateSkinnedInstance(const SD::CharacterAssetPack& pack,
            const SD::SkinnedInstance& inst, const std::vector<SD::IkTarget>* ikTargets,
            double gaitTime, SD::DynamicObject& out, std::string& err) {
            if (inst.characterId < 0 || inst.characterId >= (int)pack.characters.size()) {
                err = "characterId out of range";
                return false;
            }
            const SD::CharacterDefinition& cd = pack.characters[(size_t)inst.characterId];
            const SD::Skeleton* skel = FindSkeleton(pack, cd);
            if (!skel) { err = "skeleton not resolved ('" + cd.skeletonRef + "')"; return false; }
            const SD::SkinnedMesh* mesh = FindMesh(pack, cd);
            if (!mesh) { err = "mesh not resolved ('" + cd.meshRef + "')"; return false; }
            const SD::IkConfig* ik = FindIkConfig(pack, cd.ikConfigId);
            const SD::GaitConfig* gait = FindGaitConfig(pack, cd.gaitConfigId);

            SD::Pose pose;
            if (!EvaluatePose(*skel, pack.animClips, inst.animState, inst.poseOverride,
                ik, ikTargets, gait, gaitTime, pose, err)) {
                return false;
            }

            SD::SkinnedMesh morphed;
            const SD::SkinnedMesh* meshToSkin = mesh;
            if (!inst.morphWeights.empty() && !mesh->morphs.empty()) {
                if (!ApplyMorph(*mesh, inst.morphWeights, morphed, err)) return false;
                meshToSkin = &morphed;
            }

            std::vector<SD::Mat4> g, skin;
            if (!ComputeSkinMatrices(*skel, pose, g, skin, err)) return false;
            return BuildSkinnedObject(*skel, *meshToSkin, skin,
                inst.position, inst.rotation, inst.scale, out, err);
        }

        /// Multi-mesh pipeline (option A): a character may own several SkinnedMesh entries (split by primitive).
/// The skeleton, Pose and skinning matrices are computed once, then BuildSkinnedObject runs per mesh to produce multiple DynamicObjects.
/// Mesh list resolution: when cd.meshIds is non-empty use it, otherwise fall back to the single mesh cd.meshId.
/// @return true on success; a failure of any single mesh fails the whole call
        static bool UpdateSkinnedInstanceMulti(const SD::CharacterAssetPack& pack,
            const SD::SkinnedInstance& inst, const std::vector<SD::IkTarget>* ikTargets,
            double gaitTime, std::vector<SD::DynamicObject>& outs, std::string& err) {
            outs.clear();
            if (inst.characterId < 0 || inst.characterId >= (int)pack.characters.size()) {
                err = "characterId out of range";
                return false;
            }
            const SD::CharacterDefinition& cd = pack.characters[(size_t)inst.characterId];
            const SD::Skeleton* skel = FindSkeleton(pack, cd);
            if (!skel) { err = "skeleton not resolved ('" + cd.skeletonRef + "')"; return false; }
            const SD::IkConfig* ik = FindIkConfig(pack, cd.ikConfigId);
            const SD::GaitConfig* gait = FindGaitConfig(pack, cd.gaitConfigId);

            std::vector<const SD::SkinnedMesh*> meshes;
            if (!cd.meshIds.empty()) {
                for (int mid : cd.meshIds) {
                    if (mid >= 0 && mid < (int)pack.skinnedMeshes.size())
                        meshes.push_back(&pack.skinnedMeshes[(size_t)mid]);
                }
            }
            else {
                const SD::SkinnedMesh* m0 = FindMesh(pack, cd);
                if (m0) meshes.push_back(m0);
            }
            if (meshes.empty()) { err = "no meshes resolved for character"; return false; }

            SD::Pose pose;
            if (!EvaluatePose(*skel, pack.animClips, inst.animState, inst.poseOverride,
                ik, ikTargets, gait, gaitTime, pose, err)) {
                return false;
            }
            std::vector<SD::Mat4> g, skin;
            if (!ComputeSkinMatrices(*skel, pose, g, skin, err)) return false;

            outs.reserve(meshes.size());
            for (const SD::SkinnedMesh* mesh : meshes) {
                SD::SkinnedMesh morphed;
                const SD::SkinnedMesh* meshToSkin = mesh;
                if (!inst.morphWeights.empty() && !mesh->morphs.empty()) {
                    if (!ApplyMorph(*mesh, inst.morphWeights, morphed, err)) return false;
                    meshToSkin = &morphed;
                }
                SD::DynamicObject obj;
                if (!BuildSkinnedObject(*skel, *meshToSkin, skin,
                    inst.position, inst.rotation, inst.scale, obj, err)) return false;
                outs.push_back(std::move(obj));
            }
            return true;
        }

        /// Builds the face render data from the skeleton global matrices: the "world -> eye local" matrix of every eye bone.
        /// Lets the Flash/Pro renderers transform a world point into eye local space per vertex or per pixel before calling FaceShade.
        /// @param skel       Skeleton
        /// @param globalMats Skeleton global matrices (outGlobal of ComputeSkinMatrices)
        /// @param cfg        Face configuration (read-only)
        /// @param out        Output FaceRenderData
        /// @param err        Error message
        /// @return true on success
        static bool ComputeFaceRenderData(const SD::Skeleton& skel,
            const std::vector<SD::Mat4>& globalMats, const SD::FaceConfig& cfg,
            SD::FaceRenderData& out, std::string& err) {
            if (globalMats.size() != skel.bones.size()) { err = "global matrix count mismatch"; return false; }
            out = SD::FaceRenderData();
            out.eyeWorldToLocal.reserve(cfg.eyeballHighlight.eyes.size());
            for (const auto& eye : cfg.eyeballHighlight.eyes) {
                int bi = eye.boneId;
                if (bi < 0 || bi >= (int)skel.bones.size())
                    bi = SD::AnimFindBoneIndex(skel, eye.boneName);
                if (bi < 0) { err = "eye bone '" + eye.boneName + "' not found"; return false; }
                SD::Mat4 inv;
                if (!SD::AnimMatInverse(globalMats[(size_t)bi], inv)) {
                    err = "cannot invert eye bone matrix";
                    return false;
                }
                out.eyeWorldToLocal.push_back(inv);
            }
            // World position of the hair root (optional input; used by the NearestBoneRootDistance mode)
            if (cfg.hairAlpha.rootSource == SD::HairRootSource::NearestBoneRootDistance
                && !cfg.hairAlpha.rootBoneName.empty()) {
                int bi = cfg.hairAlpha.rootBoneIndex;
                if (bi < 0 || bi >= (int)skel.bones.size())
                    bi = SD::AnimFindBoneIndex(skel, cfg.hairAlpha.rootBoneName);
                if (bi >= 0)
                    out.hairRootWorld = SD::Vec3(globalMats[(size_t)bi].v[12],
                        globalMats[(size_t)bi].v[13], globalMats[(size_t)bi].v[14]);
            }
            // World position of the head bone (anchor of the faceShadow front-hair projection)
            if (cfg.faceShadow.mode == SD::FaceFeatureMode::Procedural
                && !cfg.faceShadow.headBoneName.empty()) {
                int bi = cfg.faceShadow.headBoneId;
                if (bi < 0 || bi >= (int)skel.bones.size())
                    bi = SD::AnimFindBoneIndex(skel, cfg.faceShadow.headBoneName);
                if (bi >= 0) {
                    const SD::Mat4& m = globalMats[(size_t)bi];
                    out.headWorld = SD::Vec3(m.v[12], m.v[13], m.v[14]);
                    out.headRight = Normalize(SD::Vec3(m.v[0], m.v[1], m.v[2]));
                    out.headUp = Normalize(SD::Vec3(m.v[4], m.v[5], m.v[6]));
                    out.headForward = Normalize(SD::Vec3(m.v[8], m.v[9], m.v[10]));
                }
            }
            return true;
        }
    }
}
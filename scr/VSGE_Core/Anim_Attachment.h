#pragma once
#include "BasicHeaders.h"
#include "SceneData_Character.h"

// Phase C: attachment mounting evaluation (kinematic part).
//   BoneAnchor          -> ComputeAttachmentTransform evaluates the anchor world matrix
//   SkinnedVertexSubset -> reuses Anim_Pro::SkinMesh (see Anim_Pro.h) and is not reimplemented here
//   WorldAnchorSpring   -> ComputeAttachmentTransform evaluates the anchor world matrix; the spring dynamics are solved inside Sim,
//                          and this file only provides the anchor/target matrices, not the spring integration (keeping the one-way data flow).
// One-way data flow: this module only writes outputs (outMat / obj) and never modifies skeleton / attachment / pose.
namespace Mathematics_and_Physics {
    namespace AnimInfo {
        namespace SD = Mathematics_and_Physics::SceneData;

        /// Computes the attachment anchor world matrix (BoneAnchor mount point / WorldAnchorSpring anchor): out = global[bone] * localTRS.
        static bool ComputeAttachmentTransform(const SD::Skeleton& skel,
            const std::vector<SD::Mat4>& globalMats, const SD::Attachment& att,
            SD::Mat4& out, std::string& err) {
            if (globalMats.size() != skel.bones.size()) { err = "global matrix count mismatch"; return false; }
            int bi = att.boneId;
            if (bi < 0 || bi >= (int)skel.bones.size())
                bi = SD::AnimFindBoneIndex(skel, att.boneName);
            if (bi < 0) { err = "attachment bone '" + att.boneName + "' not found"; return false; }
            SD::Mat4 local;
            SD::AnimMatFromTRS(att.localTranslation, att.localRotation, att.localScale, local);
            out = Mathematics_and_Physics::Mul(globalMats[(size_t)bi], local);
            return true;
        }

        /// Decomposes the attachment anchor world matrix into the world TRS (position/rotation/scale) of a DynamicObject for rendering and physics.
        static bool AttachmentAnchorToObject(const SD::Mat4& world, SD::DynamicObject& obj, std::string& err) {
            SD::Vec3 t;
            SD::QuatD r;
            SD::Vec3 s;
            if (!SD::AnimMatDecompose(world, t, r, s)) { err = "cannot decompose attachment matrix"; return false; }
            obj.position = t;
            obj.rotation = SD::AnimQuatToEulerXYZ(r);   // Uses the authoritative SceneData implementation (consistent with the Sim/TransformPoint convention)
            obj.scale = s;
            return true;
        }

        /// Computes the anchor world positions of all WorldAnchorSpring attachments (the translation column of global[bone] * localTRS).
        /// anchors corresponds one-to-one with the mode == WorldAnchorSpring entries of attachments; other modes are skipped.
        static bool ComputeAttachmentAnchors(const SD::Skeleton& skel,
            const std::vector<SD::Mat4>& globalMats,
            const std::vector<SD::Attachment>& attachments,
            std::vector<SD::Vec3>& anchors, std::string& err) {
            anchors.clear();
            for (const auto& att : attachments) {
                if (att.mode != SD::AttachmentMode::WorldAnchorSpring) continue;
                SD::Mat4 world;
                if (!ComputeAttachmentTransform(skel, globalMats, att, world, err)) return false;
                anchors.push_back(SD::Vec3(world.v[12], world.v[13], world.v[14]));
            }
            return true;
        }
    }
}
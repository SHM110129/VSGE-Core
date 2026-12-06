#pragma once
#include "BasicHeaders.h"
#include "SceneData.h"

namespace Mathematics_and_Physics {
    namespace SceneData {

        // Character quaternion: component order is (x, y, z, w) (differs from Sim::Quat's w-first order; do not mix them up)
        struct QuatD {
            double x, y, z, w;
            QuatD() : x(0.0), y(0.0), z(0.0), w(1.0) {}
            QuatD(double nx, double ny, double nz, double nw) : x(nx), y(ny), z(nz), w(nw) {}
        };

        struct BoneIkLink {
            int bone;           // Bone index inside the chain (ordered tip -> root)
            bool hasLimit;      // Per-link angle limit (radians)
            Vec3 limitLow, limitHigh;
            BoneIkLink() : bone(-1), hasLimit(false), limitLow(0, 0, 0), limitHigh(0, 0, 0) {}
        };
        struct BoneIk {         // Raw IK chain (PMX); unlike the two-bone IkChain it keeps arbitrary chain length and per-link limits
            int targetBone;     // IK target bone index
            int loopCount;      // Solver iteration count
            double angleLimit;  // Per-step angle limit (radians)
            std::vector<BoneIkLink> links;
            BoneIk() : targetBone(-1), loopCount(0), angleLimit(0.0) {}
        };

        struct Bone {
            std::string name;       // Stable identity (unique)
            int parent;             // -1 = root
            Vec3 translation;       // Local TRS (meters, Y-up, +Z forward)
            QuatD rotation;
            Vec3 scale;
            Mat4 invBindMatrix;     // World-space inverse bind matrix (column-major)

            // ---- MMD/PMX append-bone features (disabled by default for non-PMX sources; applied at runtime in B2b) ----
            int appendParent;        // Parent bone index used for appended rotation/translation; -1 = none
            double appendRatio;      // Append ratio 0..1
            bool appendLocal;        // Local append (applied in local space)
            bool appendRotation;     // Append rotation
            bool appendTranslation;  // Append translation
            bool hasFixedAxis;       // Fixed axis: clamp the rotation onto this axis
            Vec3 fixedAxis;
            bool hasLocalFrame;      // Local frame: rotation space defined by localX/localZ
            Vec3 localX, localZ;     // localY = Cross(localZ, localX)
            bool hasIk;              // This bone is an IK target (chains are defined in Skeleton::iks)

            Bone() : parent(-1), translation(0.0, 0.0, 0.0), rotation(0.0, 0.0, 0.0, 1.0), scale(1.0, 1.0, 1.0),
                appendParent(-1), appendRatio(1.0),
                appendLocal(false), appendRotation(false), appendTranslation(false),
                hasFixedAxis(false), fixedAxis(0.0, 0.0, 0.0),
                hasLocalFrame(false), localX(1.0, 0.0, 0.0), localZ(0.0, 0.0, 1.0),
                hasIk(false) {
            }
        };

        struct Skeleton {
            std::string name;
            std::vector<Bone> bones;   // Limit 256 (Pro soft cap; the Flash GPU skinning cap of <=128 is handled at runtime in Phase E)
            std::vector<BoneIk> iks;   // PMX IK chains (empty for non-PMX sources)
            Skeleton() {}
        };

        struct SkinInfluence {
            uint8_t joint;   // Slot index into SkinnedMesh::jointNames
            uint8_t weight;  // 0..255, already normalized; the four slot weights sum to 255
            SkinInfluence() : joint(0), weight(0) {}
            SkinInfluence(uint8_t j, uint8_t w) : joint(j), weight(w) {}
        };

        struct SkinVertex {
            SkinInfluence inf[4];
            uint8_t sdef;   // 1 = SDEF (inf[0]/inf[1] hold the two bones in bone0/bone1 order, not weight-sorted; C/R0/R1 live in SkinnedMesh::sdef*)
            SkinVertex() : sdef(0) {}
        };

        struct MorphTarget {
            std::string name;
            std::vector<Vec3> positionDelta;
            std::vector<Vec3> normalDelta;   // May be empty
            std::vector<Vec3> tangentDelta;  // May be empty
            std::vector<TexCoord> uvDelta;    // UV morph (PMX type 7, base UV); may be empty
            std::vector<TexCoord> uvDelta1, uvDelta2, uvDelta3, uvDelta4;  // Extra UV morphs (types 3-6)
            MorphTarget() {}
        };

        struct SkinnedMesh {
            std::string name;
            std::vector<Vec3> vertices;      // Bind pose, model local space
            std::vector<Vec3> normals;
            std::vector<Vec3> tangents;      // May be empty
            std::vector<TexCoord> uvs;       // May be empty
            std::vector<TexCoord> uvs1, uvs2, uvs3, uvs4;   // Extra UVs (PMX UVA1-4; empty = channel absent)
            std::vector<Int3> triangles;
            std::vector<std::string> jointNames;  // Authoritative slot -> bone name mapping
            std::vector<SkinVertex> skin;         // Size == vertices.size()
            std::vector<uint8_t> dqsMask;         // Per-slot DQS switch: 1 = DQS, 0 = LBS; empty = all LBS; size == jointNames.size()
            // SDEF (PMX spherical deformation): the three vectors share one length; empty = this mesh has no SDEF; when non-empty the size == vertices.size()
            // Non-SDEF vertices are filled with (0,0,0); the SkinVertex::sdef flag decides per vertex whether SDEF is applied.
            std::vector<Vec3> sdefC;   // Sphere center (model space)
            std::vector<Vec3> sdefR0;  // Vertex position minus sphere center
            std::vector<Vec3> sdefR1;  // Normal direction vector
            std::vector<MorphTarget> morphs;
            int materialId;                  // Material pool index; -1 = default material
            SkinnedMesh() : materialId(-1) {}
        };

        struct Pose {
            std::vector<QuatD> rotations;
            std::vector<Vec3> translations;
            std::vector<Vec3> scales;
            Pose() {}
        };

        enum class AnimInterp : uint8_t { Step = 0, Linear = 1, CubicSpline = 2 };

        struct AnimVec3Key {
            double time;
            Vec3 value;
            Vec3 inTangent;   // Used by CUBICSPLINE
            Vec3 outTangent;
            AnimVec3Key() : time(0.0) {}
        };

        struct AnimQuatKey {
            double time;
            QuatD value;
            QuatD inTangent;
            QuatD outTangent;
            AnimQuatKey() : time(0.0) {}
        };

        struct AnimChannel {
            std::string targetPath;   // "translation" | "rotation" | "scale"
            int boneIndex;            // Runtime cache; the authoritative identity is boneName
            std::string boneName;
            AnimInterp interp;
            std::vector<AnimVec3Key> vecKeys;    // translation/scale
            std::vector<AnimQuatKey> quatKeys;   // rotation
            AnimChannel() : targetPath("translation"), boneIndex(-1), interp(AnimInterp::Linear) {}
        };

        struct AnimClip {
            std::string name;
            double duration;   // Seconds
            std::vector<AnimChannel> channels;
            AnimClip() : duration(0.0) {}
        };

        enum class FaceFeatureMode : uint8_t { Disabled = 0, Texture = 1, Procedural = 2 };

        struct EyeBallRecord {
            int materialId;
            int boneId;            // Cache; the authoritative identity is boneName
            std::string boneName;
            Vec3 centerLocal;      // Eyeball center (eye local space; allowed to deviate from the bone origin)
            Vec3 axisLocal;        // Eye axis direction (unit vector)
            double irisRadius;     // Iris boundary radius (local space, meters)
            EyeBallRecord() : materialId(-1), boneId(-1), centerLocal(0.0, 0.0, 0.0), axisLocal(0.0, 0.0, 1.0), irisRadius(0.03) {}
        };

        struct HighLightParam {
            Vec3 color;
            double intensity;
            double radius;      // Radius in local space
            double softness;    // Soft edge width (fraction of the radius)
            Vec3 offset;        // Offset in eye local space
            HighLightParam() : color(1.0, 1.0, 1.0), intensity(1.0), radius(0.005), softness(0.3), offset(0.01, 0.005, 0.0) {}
        };

        struct IrisMaskCfg {
            bool enabled;
            double radius;       // Fallback used when record.irisRadius <= 0
            double softness;
            int prebakeSize;     // Flash pre-baked mask resolution (N x N)
            IrisMaskCfg() : enabled(true), radius(0.03), softness(0.2), prebakeSize(64) {}
        };

        struct EyeballHighlightCfg {
            FaceFeatureMode mode;
            int textureIndex;
            std::vector<EyeBallRecord> eyes;   // Material plus bone pairing records
            HighLightParam primary;
            HighLightParam secondary;
            IrisMaskCfg iris;
            Vec3 irisColor;   // Flat iris color (Procedural mode overrides the base irradiance inside the iris; anime style)
            EyeballHighlightCfg() : mode(FaceFeatureMode::Disabled), textureIndex(-1),
                irisColor(0.30, 0.20, 0.12) {
            }
        };

        enum class HairRootSource : uint8_t { Disabled = 0, VertexColorR = 1, ExtraUv = 2, NearestBoneRootDistance = 3 };

        struct HairAlphaCfg {
            FaceFeatureMode mode;
            int textureIndex;
            double fresnelPower;
            double fresnelMinAlpha;
            double fresnelMaxAlpha;
            double tipFadeV0;        // V coordinate where the hair strand fade starts
            double tipFadeV1;        // Fade start/end of the V coordinate
            HairRootSource rootSource;
            int rootBoneIndex;       // Cache; the authoritative identity is rootBoneName
            std::string rootBoneName;
            double rootDistanceMin;  // Distance of fully opaque hair root (meters)
            double rootDistanceMax;  // Distance where the fade completes (meters)
            bool ditherEnabled;
            int ditherSize;          // 4 or 8
            double ditherScale;
            bool taaAware;
            std::vector<int> hairMaterialIds;   // Hair material id list (-1 = all); empty = matches no material
            HairAlphaCfg() : mode(FaceFeatureMode::Disabled), textureIndex(-1),
                fresnelPower(2.0), fresnelMinAlpha(0.2), fresnelMaxAlpha(1.0),
                tipFadeV0(0.85), tipFadeV1(1.0), rootSource(HairRootSource::Disabled),
                rootBoneIndex(-1), rootDistanceMin(0.05), rootDistanceMax(0.30),
                ditherEnabled(true), ditherSize(4), ditherScale(0.5), taaAware(true) {
            }
        };

        struct FaceShadowCfg {
            FaceFeatureMode mode;   // Procedural = projection of the front hair
            std::string headBoneName;   // Head bone name (authoritative identity; projection anchor)
            int headBoneId;             // Runtime cache index; -1 = not resolved
            int textureIndex;
            bool lightFollow;       // Affected by lighting
            int maskWidth;          // Flash pre-baked mask resolution
            int maskHeight;
            double softness;        // Soft edge width (also blended into the band and lateral falloffs)
            double strength;
            double selfShadowBias;
            double maxDistance;     // Maximum shadow projection distance (meters)
            // Hairline / face frame geometry (head local frame: +Z forward, +Y up, +X right; meters)
            double hairlineUp;       // Upward offset of the hairline anchor from the head bone center
            double hairlineForward;  // Forward offset of the hairline anchor
            double faceHalfWidth;    // Left/right half width of the face
            double faceHeight;       // Height from the hairline down to the bottom of the face
            double bandDepth;        // V depth covered by the shadow band downward from the hairline (0..1)
            double lateralSoft;      // Normalized width of the falloff from the center line to both sides (0..1)
            FaceShadowCfg() : mode(FaceFeatureMode::Disabled), headBoneName("head"), headBoneId(-1),
                textureIndex(-1), lightFollow(true), maskWidth(256), maskHeight(256),
                softness(0.05), strength(0.7), selfShadowBias(0.001), maxDistance(0.5),
                hairlineUp(0.05), hairlineForward(0.04), faceHalfWidth(0.06), faceHeight(0.10),
                bandDepth(0.30), lateralSoft(0.45) {
            }
        };

        struct FaceConfig {
            EyeballHighlightCfg eyeballHighlight;
            HairAlphaCfg hairAlpha;
            FaceShadowCfg faceShadow;
            FaceConfig() {}
        };

        struct FaceRuntimeParams {   // C21: all dynamic parameters bundled in one struct
            int eyeballHighlightCount;      // 1 or 2
            bool eyeballHighlightFollowLight;
            double eyeballHighlightIntensityScale;
            double hairAlphaStrengthScale;
            double faceShadowStrengthScale;
            FaceRuntimeParams() : eyeballHighlightCount(2), eyeballHighlightFollowLight(true),
                eyeballHighlightIntensityScale(1.0), hairAlphaStrengthScale(1.0), faceShadowStrengthScale(1.0) {
            }
        };

        // Render-side face runtime data (written by the Anim evaluation layer, read-only for Flash/Pro; strictly one-way data flow).
        struct FaceRenderData {
            std::vector<Mat4> eyeWorldToLocal;
            Vec3 hairRootWorld;
            Vec3 headWorld;                      // Head bone world position (faceShadow projection anchor)
            Vec3 headForward, headRight, headUp; // Head bone global axes (+Z forward / +X right / +Y up, normalized; used for the tangent-plane quad)
            std::vector<double> faceShadowMask;
            int faceShadowW, faceShadowH;
            FaceRuntimeParams runtime;
            FaceRenderData() : hairRootWorld(0.0, 0.0, 0.0), headWorld(0.0, 0.0, 0.0),
                headForward(0.0, 0.0, 1.0), headRight(1.0, 0.0, 0.0), headUp(0.0, 1.0, 0.0),
                faceShadowW(0), faceShadowH(0) {
            }
        };
        // Character definition: pure asset container plus identity declaration (motion solver fields only store reference ids)
        struct CharacterDefinition {
            std::string id;
            std::string name;
            uint32_t version;          // Asset definition version (independent of the program version)

            int skeletonId;            // Runtime cache index (-1 = not resolved)
            int meshId;                // Compatibility: primary mesh (used when meshIds is empty; otherwise equals meshIds[0])
            std::string skeletonRef;   // Authoritative reference (asset id)
            std::string meshRef;       // Compatibility: primary mesh reference
            std::vector<int> meshIds;          // Multi-mesh references (split by primitive; empty = single mesh via meshId)
            std::vector<std::string> meshRefs; // Authoritative references for meshIds (index-aligned with meshIds)
            std::vector<int> materialIds;
            std::vector<std::string> materialRefs;
            std::vector<std::string> animClipIds;
            std::string faceConfigId;
            std::vector<std::string> attachmentIds;  // Phase C attachments
            std::string ikConfigId;                  // Reference isolation
            std::string gaitConfigId;
            CharacterDefinition() : version(0), skeletonId(-1), meshId(-1) {}
        };

        // ---------------- Procedural IK / gait (Phase B; assets separated from motion solving) ----------------

        struct IkChain {
            std::string rootBone;    // Chain start (hip / shoulder)
            std::string midBone;     // Chain middle (knee / elbow)
            std::string tipBone;     // Chain end (ankle / wrist)
            Vec3 pole;               // Pole reference point (world space; decides the bend direction)
            double bendSign;         // +1 / -1, bend direction around the pole axis
            double tolerance;        // Distance tolerance for the end effector reaching the target (meters)
            IkChain() : bendSign(1.0), tolerance(1e-4) {}
        };

        struct IkTarget {            // Runtime target (not an asset; passed explicitly)
            std::string tipBone;     // Name of the chain end bone this target is bound to
            Vec3 worldTarget;        // World-space target position of the chain end
            IkTarget() {}
        };

        struct IkConfig {
            std::string id;
            std::string name;
            bool enabled;
            std::vector<IkChain> chains;
            IkConfig() : enabled(true) {}
        };

        enum class GaitStyle : uint8_t { Idle = 0, Walk = 1, Run = 2 };

        struct GaitConfig {
            std::string id;
            std::string name;
            GaitStyle style;
            double cycleDuration;   // Full cycle duration (seconds): walk approx 1.0, run approx 0.6
            double stepLength;      // Step length (meters)
            double stepHeight;      // Foot lift height (meters)
            double strideAngle;     // Leg swing amplitude (rad; estimated from stepLength when <= 0)
            double armSwing;        // Arm swing amplitude (rad)
            double hipSway;         // Lateral hip sway (meters)
            double bobHeight;       // Vertical body bob (meters)
            double kneeBend;        // Knee bend factor while lifting the foot (rad per unit lift height)
            double blend;           // 0 = pure keyframe, 1 = pure procedural gait
            GaitConfig() : style(GaitStyle::Walk), cycleDuration(1.0), stepLength(0.7),
                stepHeight(0.12), strideAngle(0.0), armSwing(0.4), hipSway(0.03),
                bobHeight(0.03), kneeBend(2.0), blend(0.5) {
            }
        };

        // Attachment mounting mode: bone anchor (follows the bone rigid transform) / skin follow (reuses skin weights) / independent rigid body
        enum class AttachmentMode : uint8_t { BoneAnchor = 0, SkinnedVertexSubset = 1, WorldAnchorSpring = 2 };

        // Attachment: pure asset container plus anchor references (motion solver fields are isolated as references, same convention as CharacterDefinition)
        struct Attachment {
            std::string id;
            std::string name;
            AttachmentMode mode;
            std::string meshRef;       // Authoritative reference (SkinnedMesh or StaticMesh asset id)
            int meshId;                // Runtime cache index; -1 = none
            std::string boneName;      // Anchor bone (used by BoneAnchor/WorldAnchorSpring); authoritative identity
            int boneId;                // Runtime cache
            Vec3 localTranslation;     // Anchor local TRS (relative to the bone; used by BoneAnchor)
            QuatD localRotation;
            Vec3 localScale;
            double mass;               // Spring point mass (used by WorldAnchorSpring)
            double springStiffness;    // Spring stiffness k (scalar parameter of WorldAnchorSpring)
            double springDamping;      // Damping c (scalar parameter of WorldAnchorSpring)
            double springRestLength;   // Rest length (scalar parameter of WorldAnchorSpring)
            Attachment() : mode(AttachmentMode::BoneAnchor), meshId(-1), boneId(-1),
                localTranslation(0.0, 0.0, 0.0), localRotation(0.0, 0.0, 0.0, 1.0),
                localScale(1.0, 1.0, 1.0), mass(1.0),
                springStiffness(10.0), springDamping(1.0), springRestLength(0.0) {
            }
        };

        // Capsule (model local space): fast Flash-mode character collision proxy
        struct CollisionCapsule {
            Vec3 a, b;        // Segment endpoints
            double radius;
            int boneId;       // Associated bone; -1 = standalone
            CollisionCapsule() : a(0.0, 0.0, 0.0), b(0.0, 1.0, 0.0), radius(0.1), boneId(-1) {}
        };

        // Character collision proxy: useCapsules=true uses capsules (fast Flash mode), false uses per-bone bounds (precise Pro mode)
        struct CharacterCollision {
            std::vector<CollisionCapsule> capsules;   // Fast Flash mode
            std::vector<ConvexProxy> boneBounds;      // Precise Pro mode (one per bone)
            bool useCapsules;
            CharacterCollision() : useCapsules(true) {}
        };

        // Material morph (PMX type 8): modifies materials at runtime by weight (recolor / opacity change / texture tinting).
// op: 0 = multiplicative base*(1+(v-1)w), 1 = additive base+v*w; materialIndex = -1 = all materials.
        struct MaterialMorphOffset {
            int materialIndex;
            uint8_t op;
            double diffuse[4];    // RGBA (A maps to opacity)
            double specular[3];   // No matching field; kept for parsing round-trip
            double shininess;     // No matching field; kept for parsing round-trip
            double ambient[3];    // No matching field; kept for parsing round-trip
            double edgeColor[4];  // No matching field; kept for parsing round-trip
            double edgeSize;      // No matching field; kept for parsing round-trip
            double texTint[4];    // Texture tint (multiplied into albedo)
            double sphereTint[4]; // No matching field; kept for parsing round-trip
            double toonTint[4];   // No matching field; kept for parsing round-trip
            MaterialMorphOffset() : materialIndex(-1), op(0), shininess(0.0), edgeSize(0.0) {
                for (int i = 0; i < 4; ++i) {
                    diffuse[i] = 0.0; edgeColor[i] = 0.0;
                    texTint[i] = 1.0; sphereTint[i] = 1.0; toonTint[i] = 1.0;
                }
                for (int i = 0; i < 3; ++i) { specular[i] = 0.0; ambient[i] = 0.0; }
            }
        };
        struct MaterialMorph {
            std::string name;
            std::vector<MaterialMorphOffset> offsets;
            MaterialMorph() {}
        };

        struct CharacterAssetPack {   // Runtime asset pool
            std::vector<Skeleton> skeletons;
            std::vector<SkinnedMesh> skinnedMeshes;
            std::vector<AnimClip> animClips;
            std::vector<Material> materials;
            std::vector<Texture2D> textures;    // Texture pool; Material.*Tex indices point here
            std::vector<FaceConfig> faceConfigs;
            std::vector<CharacterDefinition> characters;
            std::vector<Attachment> attachments;        // Phase C attachments
            std::vector<CharacterCollision> collisions; // Phase C collision proxies
            std::vector<IkConfig> ikConfigs;            // Phase B (procedural IK assets)
            std::vector<GaitConfig> gaitConfigs;        // Phase B (gait assets)
            std::vector<MaterialMorph> materialMorphs;  // PMX material morphs (expression recolor / opacity)
            CharacterAssetPack() {}
        };

        struct AnimClipRef {
            std::string clipId;
            double time;
            double weight;
            AnimClipRef() : time(0.0), weight(1.0) {}
        };
        
        struct AnimState {
            std::vector<AnimClipRef> clips;   // Layered cross-fade
            bool looping;
            AnimState() : looping(true) {}
        };

        struct SkinnedInstance {
            int characterId;            // Index into CharacterAssetPack.characters; -1 = none
            Vec3 position;              // World TRS
            Vec3 rotation;              // Intrinsic XYZ rotation, consistent with TransformPoint
            Vec3 scale;
            const Pose* poseOverride;   // Owned by main; nullptr = bind pose; a size mismatch falls back to bind pose and sets err
            std::vector<double> morphWeights;
            AnimState animState;
            FaceRuntimeParams faceRuntime;
            SkinnedInstance() : characterId(-1), position(0.0, 0.0, 0.0), rotation(0.0, 0.0, 0.0),
                scale(1.0, 1.0, 1.0), poseOverride(nullptr) {
            }
        };

        // ---------------- Character math / shared helpers (static free functions outside the structs) ----------------

        static constexpr double SkinWeightEpsilon = 1e-3;   // Threshold relative to the total; pruned influences are renormalized afterwards

        static QuatD AnimQuatNormalize(const QuatD& q) {
            const double l = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            if (l <= 1e-15) return QuatD(0.0, 0.0, 0.0, 1.0);
            return QuatD(q.x / l, q.y / l, q.z / l, q.w / l);
        }

        // TRS -> 4x4 (column-major; consistent with SceneData::TransformPointM / Mul(Matrix44,Point3))
        static void AnimMatFromTRS(const Vec3& t, const QuatD& r, const Vec3& s, Mat4& out) {
            const QuatD q = AnimQuatNormalize(r);
            const double x = q.x, y = q.y, z = q.z, w = q.w;
            const double x2 = x + x, y2 = y + y, z2 = z + z;
            const double xx = x * x2, xy = x * y2, xz = x * z2;
            const double yy = y * y2, yz = y * z2, zz = z * z2;
            const double wx = w * x2, wy = w * y2, wz = w * z2;
            out.v[0] = (1.0 - (yy + zz)) * s.x;
            out.v[1] = (xy + wz) * s.x;
            out.v[2] = (xz - wy) * s.x;
            out.v[3] = 0.0;
            out.v[4] = (xy - wz) * s.y;
            out.v[5] = (1.0 - (xx + zz)) * s.y;
            out.v[6] = (yz + wx) * s.y;
            out.v[7] = 0.0;
            out.v[8] = (xz + wy) * s.z;
            out.v[9] = (yz - wx) * s.z;
            out.v[10] = (1.0 - (xx + yy)) * s.z;
            out.v[11] = 0.0;
            out.v[12] = t.x;
            out.v[13] = t.y;
            out.v[14] = t.z;
            out.v[15] = 1.0;
        }

        static bool AnimMatInverse(const Mat4& m, Mat4& out) {
            double a[16];
            for (int c = 0; c < 4; ++c)
                for (int r = 0; r < 4; ++r)
                    a[r * 4 + c] = m.v[c * 4 + r];
            double inv[16] = { 1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1 };
            for (int col = 0; col < 4; ++col) {
                int piv = col;
                double best = std::fabs(a[col * 4 + col]);
                for (int r = col + 1; r < 4; ++r) {
                    const double v = std::fabs(a[r * 4 + col]);
                    if (v > best) { best = v; piv = r; }
                }
                if (best < 1e-15) return false;
                if (piv != col) {
                    for (int k = 0; k < 4; ++k) {
                        std::swap(a[piv * 4 + k], a[col * 4 + k]);
                        std::swap(inv[piv * 4 + k], inv[col * 4 + k]);
                    }
                }
                const double d = a[col * 4 + col];
                for (int k = 0; k < 4; ++k) { a[col * 4 + k] /= d; inv[col * 4 + k] /= d; }
                for (int r = 0; r < 4; ++r) {
                    if (r == col) continue;
                    const double f = a[r * 4 + col];
                    if (std::fabs(f) < 1e-18) continue;
                    for (int k = 0; k < 4; ++k) {
                        a[r * 4 + k] -= f * a[col * 4 + k];
                        inv[r * 4 + k] -= f * inv[col * 4 + k];
                    }
                }
            }
            for (int c = 0; c < 4; ++c)
                for (int r = 0; r < 4; ++r)
                    out.v[c * 4 + r] = inv[r * 4 + c];
            return true;
        }

        static QuatD AnimMatToQuat(const Mat4& m) {
            const double m00 = m.v[0], m01 = m.v[4], m02 = m.v[8];
            const double m10 = m.v[1], m11 = m.v[5], m12 = m.v[9];
            const double m20 = m.v[2], m21 = m.v[6], m22 = m.v[10];
            const double tr = m00 + m11 + m22;
            double w, x, y, z;
            if (tr > 0.0) {
                const double s = std::sqrt(tr + 1.0) * 2.0;
                w = 0.25 * s; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s;
            }
            else if (m00 > m11 && m00 > m22) {
                const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
                w = (m21 - m12) / s; x = 0.25 * s; y = (m01 + m10) / s; z = (m02 + m20) / s;
            }
            else if (m11 > m22) {
                const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
                w = (m02 - m20) / s; x = (m01 + m10) / s; y = 0.25 * s; z = (m12 + m21) / s;
            }
            else {
                const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
                w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = 0.25 * s;
            }
            return AnimQuatNormalize(QuatD(x, y, z, w));
        }

        static bool AnimMatDecompose(const Mat4& m, Vec3& t, QuatD& r, Vec3& s) {
            t = Vec3(m.v[12], m.v[13], m.v[14]);
            const Vec3 c0(m.v[0], m.v[1], m.v[2]);
            const Vec3 c1(m.v[4], m.v[5], m.v[6]);
            const Vec3 c2(m.v[8], m.v[9], m.v[10]);
            s = Vec3(Len(c0), Len(c1), Len(c2));
            if (s.x < 1e-15 || s.y < 1e-15 || s.z < 1e-15) {
                r = QuatD(0.0, 0.0, 0.0, 1.0);
                return false;
            }
            Mat4 rn = m;
            for (int i = 0; i < 3; ++i) rn.v[i] /= s.x;
            for (int i = 0; i < 3; ++i) rn.v[4 + i] /= s.y;
            for (int i = 0; i < 3; ++i) rn.v[8 + i] /= s.z;
            r = AnimMatToQuat(rn);
            return true;
        }

        static int AnimFindBoneIndex(const Skeleton& s, const std::string& name) {
            for (size_t i = 0; i < s.bones.size(); ++i)
                if (s.bones[i].name == name) return (int)i;
            return -1;
        }

        static bool AnimValidateSkeleton(const Skeleton& s, std::string& err) {
            if (s.bones.size() > 256) { err = "skeleton exceeds 256 bones"; return false; }
            std::set<std::string> names;
            for (size_t i = 0; i < s.bones.size(); ++i) {
                const Bone& b = s.bones[i];
                if (b.name.empty()) { err = "bone " + std::to_string(i) + " has empty name"; return false; }
                if (!names.insert(b.name).second) { err = "duplicate bone name '" + b.name + "'"; return false; }
                if (b.parent < -1 || b.parent >= (int)s.bones.size()) { err = "bone '" + b.name + "' has invalid parent"; return false; }
                if (b.parent == (int)i) { err = "bone '" + b.name + "' is its own parent"; return false; }
            }
            for (size_t i = 0; i < s.bones.size(); ++i) {
                int cur = (int)i, hops = 0;
                while (s.bones[cur].parent != -1) {
                    cur = s.bones[cur].parent;
                    if (++hops > (int)s.bones.size()) { err = "skeleton parent cycle at bone '" + s.bones[i].name + "'"; return false; }
                }
            }
            return true;
        }

        static bool AnimValidatePose(const Skeleton& s, const Pose& p, std::string& err) {
            if (p.translations.size() != s.bones.size() ||
                p.rotations.size() != s.bones.size() ||
                p.scales.size() != s.bones.size()) {
                err = "pose size mismatch (bones=" + std::to_string(s.bones.size()) + ")";
                return false;
            }
            return true;
        }

        static bool AnimResolveSkinJointIndices(const Skeleton& s, const SkinnedMesh& m,
            std::vector<uint8_t>& boneIndexPerSlot, std::string& err) {
            boneIndexPerSlot.assign(m.jointNames.size(), 0xFF);
            for (size_t slot = 0; slot < m.jointNames.size(); ++slot) {
                const int bi = AnimFindBoneIndex(s, m.jointNames[slot]);
                if (bi < 0 || bi > 255) { err = "skin joint '" + m.jointNames[slot] + "' not found in skeleton"; return false; }
                boneIndexPerSlot[slot] = (uint8_t)bi;
            }
            return true;
        }

        // Normalize -> prune weights below epsilon (relative to the total) -> fail when more than 4 remain (err carries the vertex index) -> renormalize -> quantize to uint8
        static bool AnimPackWeights(const std::vector<double>& weights, const std::vector<int>& joints,
            int vertexIndex, SkinVertex& out, std::string& err) {
            if (weights.size() != joints.size() || weights.empty()) {
                err = "vertex " + std::to_string(vertexIndex) + " has no skin data"; return false;
            }
            double sum = 0.0;
            for (double w : weights) {
                if (w < 0.0) { err = "vertex " + std::to_string(vertexIndex) + " has negative weight"; return false; }
                sum += w;
            }
            if (sum <= 0.0) { err = "vertex " + std::to_string(vertexIndex) + " has zero total weight"; return false; }
            struct P { double w; int j; };
            std::vector<P> ps;
            ps.reserve(weights.size());
            for (size_t i = 0; i < weights.size(); ++i) {
                const double wn = weights[i] / sum;
                if (wn < SkinWeightEpsilon) continue;
                if (joints[i] < 0 || joints[i] > 255) { err = "vertex " + std::to_string(vertexIndex) + " has joint index out of range"; return false; }
                ps.push_back({ wn, joints[i] });
            }
            if (ps.size() > 4) {
                err = "vertex " + std::to_string(vertexIndex) + " has " + std::to_string(ps.size()) + " influences (>4)";
                return false;
            }
            if (ps.empty()) { err = "vertex " + std::to_string(vertexIndex) + " has no influences after pruning"; return false; }
            std::sort(ps.begin(), ps.end(), [](const P& a, const P& b) { return a.w > b.w; });
            double s2 = 0.0;
            for (const auto& p : ps) s2 += p.w;
            int q[4] = { 0, 0, 0, 0 };
            int sumQ = 0, largest = 0;
            for (size_t k = 0; k < ps.size(); ++k) {
                int qv = (int)std::lround((ps[k].w / s2) * 255.0);
                if (qv < 0) qv = 0;
                if (qv > 255) qv = 255;
                q[k] = qv;
                sumQ += qv;
                if (qv > q[largest]) largest = (int)k;
            }
            q[largest] += (255 - sumQ);
            if (q[largest] < 0) q[largest] = 0;
            for (int k = 0; k < 4; ++k) {
                if (k < (int)ps.size()) out.inf[k] = SkinInfluence((uint8_t)ps[k].j, (uint8_t)q[k]);
                else out.inf[k] = SkinInfluence(0, 0);
            }
            return true;
        }

        static bool AnimValidateSkinVertex(const SkinVertex& v, int vertexIndex, std::string& err) {
            int sum = 0, used = 0;
            for (int k = 0; k < 4; ++k) {
                sum += (int)v.inf[k].weight;
                if (v.inf[k].weight != 0) ++used;
            }
            if (sum < 250 || sum > 256) {
                err = "vertex " + std::to_string(vertexIndex) + " has non-normalized skin weights";
                return false;
            }
            if (used > 4) {
                err = "vertex " + std::to_string(vertexIndex) + " has too many influences";
                return false;
            }
            return true;
        }

        // ---------------- Quaternion algebra (QuatD, component order x,y,z,w) ----------------

        static QuatD AnimQuatMul(const QuatD& a, const QuatD& b) {
            return QuatD(
                a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
        }
        static QuatD AnimQuatConjugate(const QuatD& q) { return QuatD(-q.x, -q.y, -q.z, q.w); }
        static QuatD AnimQuatInverse(const QuatD& q) {
            const double l2 = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
            if (l2 <= 1e-18) return QuatD(0.0, 0.0, 0.0, 1.0);
            const QuatD c = AnimQuatConjugate(q);
            return QuatD(c.x / l2, c.y / l2, c.z / l2, c.w / l2);
        }
        static QuatD AnimQuatFromAxisAngle(const Vec3& axis, double angle) {
            const Vec3 a = Normalize(axis);
            const double h = angle * 0.5;
            const double s = std::sin(h);
            return QuatD(a.x * s, a.y * s, a.z * s, std::cos(h));
        }
        static Vec3 AnimQuatRotate(const QuatD& q, const Vec3& v) {
            const QuatD p(v.x, v.y, v.z, 0.0);
            const QuatD r = AnimQuatMul(AnimQuatMul(q, p), AnimQuatConjugate(q));
            return Vec3(r.x, r.y, r.z);
        }
        static QuatD AnimQuatFromTo(const Vec3& from, const Vec3& to) {
            const Vec3 a = Normalize(from), b = Normalize(to);
            const double d = Dot(a, b);
            if (d > 0.999999) return QuatD(0.0, 0.0, 0.0, 1.0);
            if (d < -0.999999) {
                Vec3 axis = Cross(a, Vec3(0.0, 1.0, 0.0));
                if (LenSq(axis) < 1e-12) axis = Cross(a, Vec3(1.0, 0.0, 0.0));
                return AnimQuatFromAxisAngle(Normalize(axis), Pi<double>());
            }
            const Vec3 axis = Normalize(Cross(a, b));
            const double angle = std::atan2(Len(Cross(a, b)), d);
            return AnimQuatFromAxisAngle(axis, angle);
        }

        // Spherical linear interpolation (a and b are unit quaternions, t in [0,1]; takes the shortest path and degrades to linear when nearly collinear)
        static QuatD AnimQuatSlerp(const QuatD& a, const QuatD& b, double t) {
            double dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
            QuatD bb = b;
            if (dot < 0.0) { dot = -dot; bb = QuatD(-b.x, -b.y, -b.z, -b.w); }
            if (dot > 0.9995) {
                return AnimQuatNormalize(QuatD(
                    a.x + (bb.x - a.x) * t, a.y + (bb.y - a.y) * t,
                    a.z + (bb.z - a.z) * t, a.w + (bb.w - a.w) * t));
            }
            const double th = std::acos(Clamp(dot, -1.0, 1.0));
            const double s = std::sin(th);
            const double wa = std::sin((1.0 - t) * th) / s;
            const double wb = std::sin(t * th) / s;
            return QuatD(a.x * wa + bb.x * wb, a.y * wa + bb.y * wb,
                a.z * wa + bb.z * wb, a.w * wa + bb.w * wb);
        }

        // Euler angles (intrinsic XYZ: roll*pitch*yaw, consistent with AnimMatFromTRS / TransformPoint) <-> quaternion
        static QuatD AnimEulerToQuatXYZ(const Vec3& e) {
            const QuatD qx = AnimQuatFromAxisAngle(Vec3(1.0, 0.0, 0.0), e.x);
            const QuatD qy = AnimQuatFromAxisAngle(Vec3(0.0, 1.0, 0.0), e.y);
            const QuatD qz = AnimQuatFromAxisAngle(Vec3(0.0, 0.0, 1.0), e.z);
            return AnimQuatNormalize(AnimQuatMul(qx, AnimQuatMul(qy, qz)));
        }
        static Vec3 AnimQuatToEulerXYZ(const QuatD& q) {
            const QuatD n = AnimQuatNormalize(q);
            const double x = n.x, y = n.y, z = n.z, w = n.w;
            const double sinr_cosp = 2.0 * (w * x + y * z);
            const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
            const double roll = std::atan2(sinr_cosp, cosr_cosp);
            const double sinp = 2.0 * (w * y - z * x);
            double pitch;
            if (std::fabs(sinp) >= 1.0) pitch = std::copysign(3.14159265358979323846 / 2.0, sinp);
            else pitch = std::asin(sinp);
            const double siny_cosp = 2.0 * (w * z + x * y);
            const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
                        const double yaw = std::atan2(siny_cosp, cosy_cosp);
            return Vec3(roll, pitch, yaw);
        }

        // Material morph application: base materials plus weight-scaled morph offsets -> overwritten materials (same order).
        // Only albedo (diffuse RGB * texTint) and opacity (diffuse A) are mapped; spec/ambient/edge/sphere/toon are ignored.
        static void ApplyMaterialMorphs(const std::vector<Material>& base,
            const std::vector<MaterialMorph>& morphs, const std::vector<double>& weights,
            std::vector<Material>& out) {
            out = base;
            auto mixMul = [](double b, double v, double w) { return b * (1.0 + (v - 1.0) * w); };
            auto mixAdd = [](double b, double v, double w) { return b + v * w; };
            for (size_t m = 0; m < morphs.size() && m < weights.size(); ++m) {
                const double w = Clamp(weights[m], 0.0, 1.0);
                if (w <= 1e-6) continue;
                for (const auto& o : morphs[m].offsets) {
                    // Vec3 component read/write helpers (do not modify the core Vector3 type; local to this function only)
                    auto get3 = [](const Vec3& v, int c) {
                        return c == 0 ? v.x : (c == 1 ? v.y : v.z);
                        };
                    auto set3 = [](Vec3& v, int c, double val) {
                        if (c == 0) v.x = val; else if (c == 1) v.y = val; else v.z = val;
                        };
                    auto apply = [&](Material& mat) {
                        for (int c = 0; c < 3; ++c) {
                            const double baseCh = get3(mat.albedo, c);
                            // diffuse: multiplicative base*(1+(v-1)w), additive base+v*w
                            const double diff = (o.op == 0)
                                ? mixMul(baseCh, o.diffuse[c], w)
                                : mixAdd(baseCh, o.diffuse[c], w);
                            // Texture tint: multiplicative 1+(v-1)w, additive 1+v*w (1 is the neutral base, so additive with v=0 leaves it unchanged)
                            const double tint = (o.op == 0)
                                ? mixMul(1.0, o.texTint[c], w)
                                : mixAdd(1.0, o.texTint[c], w);
                            set3(mat.albedo, c, Clamp(diff * tint, 0.0, 1.0));
                        }
                        // diffuse A -> opacity
                        const double op = (o.op == 0)
                            ? mixMul(mat.opacity, o.diffuse[3], w)
                            : mixAdd(mat.opacity, o.diffuse[3], w);
                        mat.opacity = Clamp(op, 0.0, 1.0);
                        };
                    if (o.materialIndex < 0) {
                        for (auto& mat : out) apply(mat);
                    }
                    else if (o.materialIndex < (int)out.size()) {
                        apply(out[(size_t)o.materialIndex]);
                    }
                }
            }
        }
    }
}
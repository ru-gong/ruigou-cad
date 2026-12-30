#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <string>
#include <vector>

namespace ugnx {

enum class BooleanMode {
    None,      // Create new independent body
    Unite,     // Boolean Fuse with target body
    Subtract,  // Boolean Cut from target body
    Intersect, // Boolean Common with target body
};

enum class ExtrudeLimitType {
    Value,
    SymmetricValue,
    ThroughAll,
    UntilNext,
    UntilSelectedFace,
};

struct ExtrudeParams {
    ExtrudeLimitType limitType = ExtrudeLimitType::Value;
    double startDistanceMm = 0.0;
    double endDistanceMm = 25.0;
    Vec3 direction{0.0, 0.0, 1.0};
    bool reverseDirection = false;
    double draftAngleDeg = 0.0;
    bool thinWall = false;
    double thinWallInnerOffsetMm = 0.0;
    double thinWallOuterOffsetMm = 2.0;
    BooleanMode booleanMode = BooleanMode::None;
    int untilFaceIndex = 0; // One-based face on the target
    BrepBody untilCustomSurface;
};

struct RevolveParams {
    Vec3 axisOrigin{0.0, 0.0, 0.0};
    Vec3 axisDirection{0.0, 1.0, 0.0};
    double startAngleDeg = 0.0;
    double endAngleDeg = 360.0;
    BooleanMode booleanMode = BooleanMode::None;
};

enum class HoleType {
    Simple,
    Counterbore,
    Countersink,
    TappedMetric, // ISO basic minor diameter, optionally with a modeled helical cut
};

struct HoleParams {
    HoleType type = HoleType::Simple;
    std::vector<Vec3> centers;
    Vec3 axisDirection{0.0, 0.0, -1.0};
    double diameterMm = 10.0;
    double depthMm = 20.0;
    bool throughAll = false;
    double tipAngleDeg = 118.0; // Standard twist drill point angle (180 = flat bottom)
    // Counterbore
    double cboreDiameterMm = 16.0;
    double cboreDepthMm = 6.0;
    // Countersink
    double csinkDiameterMm = 18.0;
    double csinkAngleDeg = 90.0;
    // An explicit pitch in the designation wins. Use an empty designation
    // to specify a custom numeric diameter and pitch without a catalog lookup.
    std::string threadDesignation = "M8";
    double threadPitchMm = 1.25;
    double threadDepthMm = 16.0;
    bool modelHelicalThread = false;
};

struct EdgeBlendItem {
    int edgeIndex = 1;
    double radiusStartMm = 3.0;
    double radiusEndMm = 3.0; // Different from start => Variable-Radius Blend!
};

enum class ChamferMode {
    Symmetric,
    TwoDistances,
    OffsetAndAngle,
};

struct ChamferParams {
    ChamferMode mode = ChamferMode::Symmetric;
    std::vector<int> edgeIndices;
    double distance1Mm = 2.0;
    double distance2Mm = 2.0;
    double angleDeg = 45.0;
};

struct ShellParams {
    std::vector<int> openFaceIndices; // Faces pierced/removed
    double defaultThicknessMm = 2.0;  // Positive = inward hollow, negative = outward
    std::vector<std::pair<int, double>> customFaceThicknesses;
};

struct DraftFaceParams {
    Vec3 pullDirection{0.0, 0.0, 1.0};
    CoordinateSystem neutralPlane = CoordinateSystem::worldXY();
    std::vector<int> faceIndices;
    double angleDeg = 3.0;
};

struct PatternParams {
    enum class Type { Linear, Circular, AlongCurve } type = Type::Linear;
    // Linear dir 1 & dir 2
    Vec3 dir1{1.0, 0.0, 0.0};
    int count1 = 3;
    double pitch1Mm = 20.0;
    Vec3 dir2{0.0, 1.0, 0.0};
    int count2 = 1;
    double pitch2Mm = 20.0;
    // Circular
    Vec3 axisOrigin{0.0, 0.0, 0.0};
    Vec3 axisDir{0.0, 0.0, 1.0};
    int circularCount = 6;
    double spanAngleDeg = 360.0;
    BrepBody pathWireOrEdge;
    int pathCount = 5;
    bool alignToCurveTangent = true;
};

struct TextEmbossParams {
    std::string text = "RUGONG";
#ifdef __APPLE__
    std::string fontFamily = "PingFang SC";
#else
    std::string fontFamily = "Microsoft YaHei UI";
#endif
    double fontHeightMm = 12.0;
    double thicknessOrDepthMm = 2.0;
    bool bold = true;
    bool italic = false;
    CoordinateSystem placementFrame = CoordinateSystem::worldXY();
    bool wrapOnCylinder = false;
    CoordinateSystem cylinderAxisFrame = CoordinateSystem::worldXY();
    double cylinderRadiusMm = 30.0;
    BooleanMode booleanMode = BooleanMode::None;
};

enum class GrooveCrossSection { Rectangular, FullRadiusU, BallArc };

struct ShaftGrooveParams {
    GrooveCrossSection section = GrooveCrossSection::Rectangular;
    CoordinateSystem cylinderAxisFrame = CoordinateSystem::worldXY();
    double outerShaftDiaMm = 30.0;
    double grooveBottomDiaMm = 26.0;
    double grooveWidthMm = 3.0;
    bool externalGroove = true;
};

enum class MachinedSlotKind { RectangularStraight, ObroundKeyway, TSlot, DovetailSlot };

struct MachinedSlotParams {
    MachinedSlotKind kind = MachinedSlotKind::ObroundKeyway;
    CoordinateSystem placementFrame = CoordinateSystem::worldXY();
    double lengthMm = 36.0;
    double widthMm = 8.0;
    double totalDepthMm = 5.0;
    double bottomWidthMm = 14.0;
    double headHeightMm = 2.5;
    double dovetailAngleDeg = 60.0;
};

// Industrial B-Rep Solid & Feature Operations (backed by OCCT 8.0)
class ModelingOps {
public:
    // Analytic Design Primitives
    static Result<BrepBody> makeBlock(const Vec3& corner, double dx, double dy, double dz);
    static Result<BrepBody> makeCylinder(const CoordinateSystem& baseCsys, double diameter, double height);
    static Result<BrepBody> makeCone(const CoordinateSystem& baseCsys, double baseDia, double topDia, double height);
    static Result<BrepBody> makeSphere(const Vec3& center, double diameter);
    static Result<BrepBody> makeTorus(const CoordinateSystem& csys, double majorRadius, double minorRadius);

    // Nested loops alternate material and void. Disjoint regions form a compound.
    static Result<BrepBody> makePlanarProfileFace(
        const CoordinateSystem& plane,
        const std::vector<std::vector<Vec2>>& closedLoopsUV);

    // Swept / Sketched Solid Features
    static Result<BrepBody> extrude(
        const BrepBody& profileFaceOrWire,
        const ExtrudeParams& params,
        const BrepBody* targetBody = nullptr);

    static Result<BrepBody> revolve(
        const BrepBody& profileFaceOrWire,
        const RevolveParams& params,
        const BrepBody* targetBody = nullptr);

    static Result<BrepBody> sweepAlongPath(
        const BrepBody& sectionWireOrFace,
        const BrepBody& spineWire,
        bool makeSolid = true,
        const BrepBody* targetBody = nullptr,
        BooleanMode boolMode = BooleanMode::None);

    static Result<BrepBody> makeTube(
        const BrepBody& spineWire,
        double outerDiameterMm,
        double innerDiameterMm = 0.0);

    // Multi-loop sections must have corresponding outer, hole and island loops.
    static Result<BrepBody> loftSections(
        const std::vector<BrepBody>& sectionWires,
        bool makeSolid = true,
        bool ruled = false);

    // Engineering Detail Features
    static Result<BrepBody> makeHoles(const BrepBody& targetBody, const HoleParams& params);
    static Result<BrepBody> cutHelicalThread(
        const BrepBody& targetBody,
        const CoordinateSystem& axisCsys,
        double nominalDiaMm,
        double pitchMm,
        double lengthMm,
        bool internalThread);

    static Result<BrepBody> edgeBlend(const BrepBody& targetBody, const std::vector<EdgeBlendItem>& items);
    static Result<BrepBody> chamferEdges(const BrepBody& targetBody, const ChamferParams& params);
    static Result<BrepBody> shellSolid(const BrepBody& targetBody, const ShellParams& params);
    static Result<BrepBody> draftFaces(const BrepBody& targetBody, const DraftFaceParams& params);
    static Result<BrepBody> makeRib(
        const BrepBody& targetBody,
        const CoordinateSystem& sketchPlane,
        const std::vector<Vec2>& openSpinePointsUV,
        double thicknessMm,
        double depthMm);

    // Boolean, Split, Pattern & Mirror
    static Result<BrepBody> booleanOp(const BrepBody& targetBody, const BrepBody& toolBody, BooleanMode mode);
    static Result<std::vector<BrepBody>> splitBodyByPlane(const BrepBody& targetBody, const CoordinateSystem& splitPlane);
    static Result<BrepBody> patternBody(const BrepBody& seedBody, const PatternParams& params, bool uniteInstances = false);
    static Result<BrepBody> mirrorBody(const BrepBody& sourceBody, const CoordinateSystem& mirrorPlane, bool uniteWithOriginal = false);
    static Result<BrepBody> scaleBodyUniform(const BrepBody& sourceBody, const Vec3& center, double scaleFactor);
    // Includes the identity placement of the seed.
    static std::vector<RigidTransform> computePatternTransforms(const PatternParams& params);
    static Result<BrepBody> patternFeatureToolOnBody(const BrepBody& hostBody, const BrepBody& featureToolBody,
        BooleanMode toolBooleanMode, const PatternParams& params);
    static Result<BrepBody> mirrorFeatureToolOnBody(const BrepBody& hostBody, const BrepBody& featureToolBody,
        BooleanMode toolBooleanMode, const CoordinateSystem& mirrorPlane);
    static Result<BrepBody> make3DTextOrEmboss(const TextEmbossParams& params, const BrepBody* targetBody = nullptr);
    static Result<BrepBody> makeShaftGroove(const BrepBody& targetBody, const ShaftGrooveParams& params);
    static Result<BrepBody> makeMachinedSlot(const BrepBody& targetBody, const MachinedSlotParams& params);
    static Result<BrepBody> trimBodyBySheet(const BrepBody& targetBody, const BrepBody& toolSheetOrPlane,
        bool flipKeepSide = false);
    static Result<BrepBody> divideFaces(const BrepBody& targetBody, const BrepBody& splittingWireOrPlane);
    static Result<BrepBody> faceBlend(const BrepBody& targetBody, const std::vector<int>& faceSetA,
        const std::vector<int>& faceSetB, double radiusMm);
    static Result<BrepBody> scaleBodyAnisotropic(const BrepBody& sourceBody, const Vec3& center, const Vec3& scaleXYZ);
    static Result<BrepBody> extractGeometry(const BrepBody& sourceBody, const std::vector<int>& faceIndices,
        bool copyWholeBody = false);
};

} // namespace ugnx

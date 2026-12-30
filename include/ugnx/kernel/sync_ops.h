#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <vector>

namespace ugnx {

enum class SyncRelationKind {
    Coplanar,      // 设为共面
    Coaxial,       // 设为同轴
    Parallel,      // 设为平行
    Perpendicular, // 设为垂直
    Tangent,       // 设为相切
    Symmetric,     // 设为对称
};

// Synchronous Modeling (ADM) Direct B-Rep Editing on History-Free / Imported STEP Solids
class SyncModelingOps {
public:
    // Deletes selected faces (fillets, chamfers, holes, pockets, bosses) and heals surrounding faces into a closed solid
    // Uses OCCT 8.0 BRepAlgoAPI_Defeaturing!
    static Result<BrepBody> deleteFacesAndHeal(
        const BrepBody& body,
        const std::vector<int>& faceIndicesToRemove);

    // Pulls / offsets selected planar or analytic region along face normal (extending/trimming adjacent faces)
    static Result<BrepBody> pullOrOffsetFaces(
        const BrepBody& body,
        const std::vector<int>& faceIndices,
        double offsetDistanceMm);

    // Moves selected faces (e.g. relocating an imported hole/pocket/boss by translation or rotation)
    static Result<BrepBody> moveFaces(
        const BrepBody& body,
        const std::vector<int>& faceIndices,
        const RigidTransform& deltaTransform);

    // Resizes an imported cylindrical hole/boss face to a new diameter
    static Result<BrepBody> resizeCylindricalFace(
        const BrepBody& body,
        int cylindricalFaceIndex,
        double newDiameterMm);

    // Resizes an imported blend/fillet face by removing & re-blending or radial offset
    static Result<BrepBody> resizeBlendFace(
        const BrepBody& body,
        int blendFaceIndex,
        double newRadiusMm);

    // Selection indices refer to the original body for the entire edit.
    static Result<BrepBody> deleteFaces(const BrepBody& body, const std::vector<int>& faceIndices) {
        return deleteFacesAndHeal(body, faceIndices);
    }
    static Result<BrepBody> offsetFaces(const BrepBody& body, const std::vector<int>& faceIndices,
                                        double offsetDistanceMm) {
        return pullOrOffsetFaces(body, faceIndices, offsetDistanceMm);
    }
    static Result<BrepBody> resizeCylinderFaces(const BrepBody& body, const std::vector<int>& faceIndices,
                                                double newDiameterMm);
    static Result<BrepBody> editBlendRadius(const BrepBody& body, const std::vector<int>& faceIndices,
                                            double newRadiusMm);

    // Replaces target face(s) so they lie flush on referencePlane
    static Result<BrepBody> replaceFaceWithPlane(
        const BrepBody& body,
        int targetFaceIndex,
        const CoordinateSystem& referencePlane);

    // Extend or trim the selected walls to a planar face or a spanning sheet.
    static Result<BrepBody> replaceFacesWithSurface(
        const BrepBody& body,
        const std::vector<int>& targetFaceIndices,
        const BrepBody& replacementSurfaceOrFace);

    static Result<BrepBody> applyFaceRelation(
        const BrepBody& body,
        SyncRelationKind relation,
        const std::vector<int>& motionFaceIndices,
        int stationaryFaceIndex,
        const CoordinateSystem& symmetryPlane = CoordinateSystem::worldYZ());

    // Positive distances preserve the measured side of a stationary plane.
    static Result<BrepBody> driveLinearDimension(
        const BrepBody& body,
        int stationaryFaceIndex,
        const std::vector<int>& motionFaceIndices,
        double targetDistanceMm);

    // Angle between outward plane normals, in degrees.
    static Result<BrepBody> driveAngularDimension(
        const BrepBody& body,
        int stationaryFaceIndex,
        const std::vector<int>& motionFaceIndices,
        double targetAngleDeg);

    // The entered dimension is a diameter when isDiameter is true and a radius otherwise.
    static Result<BrepBody> driveRadialDimension(
        const BrepBody& body,
        int targetFaceIndex,
        double targetRadiusMm,
        bool isDiameter = true);

    // Copy the solid material added by a boss or removed by a hole/pocket.
    static Result<BrepBody> copyPasteFaces(
        const BrepBody& body,
        const std::vector<int>& sourceFaceIndices,
        const RigidTransform& pasteTransform);

    static Result<BrepBody> mirrorFaces(
        const BrepBody& body,
        const std::vector<int>& sourceFaceIndices,
        const CoordinateSystem& mirrorPlane);

    // Counts include the original feature in both pattern directions.
    static Result<BrepBody> patternFacesLinear(
        const BrepBody& body,
        const std::vector<int>& sourceFaceIndices,
        const Vec3& dir1, int count1, double pitch1Mm,
        const Vec3& dir2 = {0.0, 1.0, 0.0}, int count2 = 1, double pitch2Mm = 20.0);

    // A partial arc includes both endpoints. A full circle closes at the seed.
    static Result<BrepBody> patternFacesCircular(
        const BrepBody& body,
        const std::vector<int>& sourceFaceIndices,
        const Vec3& axisOrigin,
        const Vec3& axisDir,
        int totalCount,
        double spanAngleDeg = 360.0);

    static Result<BrepBody> resizeChamferFace(
        const BrepBody& body,
        int chamferFaceIndex,
        double newDistanceMm);

    static Result<BrepBody> radiateFaces(
        const BrepBody& body,
        const std::vector<int>& faceIndices,
        const Vec3& axisOrigin,
        const Vec3& axisDir,
        double radialDeltaMm);

    static Result<BrepBody> optimizeAndHealBody(
        const BrepBody& body,
        double toleranceMm = 1e-3);
};

} // namespace ugnx

#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <vector>

namespace ugnx {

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

    // Replaces target face(s) so they lie flush on referencePlane
    static Result<BrepBody> replaceFaceWithPlane(
        const BrepBody& body,
        int targetFaceIndex,
        const CoordinateSystem& referencePlane);
};

} // namespace ugnx

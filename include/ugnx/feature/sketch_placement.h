#pragma once

#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include <span>

namespace ugnx {

// Principal planes in the cyclic order XY, YZ, ZX of the owning coordinate system.
CoordinateSystem principalPlane(const CoordinateSystem& base, int index);
TopoRef datumPlaneRef(const PartDocument& doc, SafeTag tag, const CoordinateSystem& frame);
std::optional<CoordinateSystem> pickedPlane(const PartDocument& doc, const TopoRef& ref);

// Resolve a persistent pick against its owning prototype. Exact picks are
// expressed in the same world frame as worldXf, including in assemblies.
std::optional<ResolvedEntityInput> resolveDirectionEntity(
    const PartDocument& doc, const TopoRef& ref, const RigidTransform& worldXf = RigidTransform::identity());
ResolvedVector3D referenceDirection(const PartDocument& doc, std::span<const TopoRef> refs);
ResolvedVector3D datumAxisFromRefs(const PartDocument& doc, std::span<const TopoRef> refs);

// The host is the first feature reference. Optional direction and origin indices
// and the original expressions live in the feature's sketchPlacement parameters.
Result<SketchPlaneAttachment> evaluateSketchPlacement(
    const PartDocument& doc, const nlohmann::json& placement, const std::vector<TopoRef>& refs,
    std::string* directionSummary = nullptr);

} // namespace ugnx

#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sync_ops.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Defeaturing.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepFill.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakeFilling.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepOffset_Mode.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepProj_Projection.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GC_MakeSegment2d.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAbs_JoinType.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomConvert.hxx>
#include <GeomLib.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_BezierCurve.hxx>
#include <Geom_BoundedSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_Surface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>
#include <ShapeFix_Solid.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ugnx {

namespace {

using ShapeIndexedMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using ShapeList = NCollection_List<TopoDS_Shape>;

constexpr double kPi = std::numbers::pi;

inline gp_Pnt toGpPnt(const Vec3& v) noexcept {
    return gp_Pnt(v.x, v.y, v.z);
}

inline gp_Vec toGpVec(const Vec3& v) noexcept {
    return gp_Vec(v.x, v.y, v.z);
}

inline gp_Dir toGpDir(const Vec3& v) {
    const Vec3 n = v.normalized();
    return gp_Dir(n.x, n.y, n.z);
}

inline Vec3 toVec3(const gp_Pnt& p) noexcept {
    return {p.X(), p.Y(), p.Z()};
}

inline Vec3 toVec3(const gp_Vec& v) noexcept {
    return {v.X(), v.Y(), v.Z()};
}

inline gp_Ax2 toGpAx2(const CoordinateSystem& cs) {
    return gp_Ax2(toGpPnt(cs.origin), toGpDir(cs.zAxis), toGpDir(cs.xAxis));
}

inline gp_Ax3 toGpAx3(const CoordinateSystem& cs) {
    return gp_Ax3(toGpPnt(cs.origin), toGpDir(cs.zAxis), toGpDir(cs.xAxis));
}

gp_Trsf toGpTrsf(const RigidTransform& xf) {
    gp_Trsf trsf;
    trsf.SetValues(
        xf.rot[0], xf.rot[1], xf.rot[2], xf.trans.x,
        xf.rot[3], xf.rot[4], xf.rot[5], xf.trans.y,
        xf.rot[6], xf.rot[7], xf.rot[8], xf.trans.z);
    return trsf;
}

TopoDS_Shape unifyShape(const TopoDS_Shape& s) {
    if (s.IsNull()) {
        return s;
    }
    try {
        ShapeUpgrade_UnifySameDomain unifier(s, true, true, false);
        unifier.SetLinearTolerance(1e-4);
        unifier.SetAngularTolerance(1e-3);
        unifier.Build();
        if (!unifier.Shape().IsNull()) {
            return unifier.Shape();
        }
    } catch (const Standard_Failure&) {
    }
    return s;
}

double computeSolidVolume(const TopoDS_Shape& s) {
    if (s.IsNull()) {
        return 0.0;
    }
    GProp_GProps vprops;
    BRepGProp::VolumeProperties(s, vprops);
    return vprops.Mass();
}

TopoDS_Wire extractWireFromBody(const BrepBody& b) {
    const TopoDS_Shape& s = b.shape();
    if (s.IsNull()) {
        return {};
    }
    if (s.ShapeType() == TopAbs_WIRE) {
        return TopoDS::Wire(s);
    }
    if (s.ShapeType() == TopAbs_EDGE) {
        BRepBuilderAPI_MakeWire mw(TopoDS::Edge(s));
        return mw.IsDone() ? mw.Wire() : TopoDS_Wire();
    }
    if (s.ShapeType() == TopAbs_FACE) {
        return BRepTools::OuterWire(TopoDS::Face(s));
    }
    for (TopExp_Explorer exp(s, TopAbs_WIRE); exp.More(); exp.Next()) {
        return TopoDS::Wire(exp.Current());
    }
    ShapeList edges;
    for (TopExp_Explorer exp(s, TopAbs_EDGE); exp.More(); exp.Next()) {
        edges.Append(exp.Current());
    }
    if (!edges.IsEmpty()) {
        BRepBuilderAPI_MakeWire mw;
        mw.Add(edges);
        if (mw.IsDone()) {
            return mw.Wire();
        }
    }
    return {};
}

bool evaluateCurveEndpoint(const BrepBody& curveBody, bool atEnd, Vec3& outPt, Vec3& outForwardTan) {
    const TopoDS_Wire w = extractWireFromBody(curveBody);
    if (w.IsNull()) {
        return false;
    }

    std::vector<std::pair<TopoDS_Edge, bool>> orderedEdges;
    for (BRepTools_WireExplorer wexp(w); wexp.More(); wexp.Next()) {
        if (!BRep_Tool::Degenerated(wexp.Current())) {
            orderedEdges.emplace_back(wexp.Current(), wexp.Orientation() == TopAbs_REVERSED);
        }
    }
    if (orderedEdges.empty()) {
        return false;
    }

    const auto& [edge, isRev] = atEnd ? orderedEdges.back() : orderedEdges.front();
    BRepAdaptor_Curve c(edge);
    const double u0 = c.FirstParameter();
    const double u1 = c.LastParameter();

    double evalU = 0.0;
    if (atEnd) {
        evalU = isRev ? u0 : u1;
    } else {
        evalU = isRev ? u1 : u0;
    }

    gp_Pnt p;
    gp_Vec d1;
    c.D1(evalU, p, d1);
    if (d1.SquareMagnitude() < 1e-18) {
        return false;
    }
    if (isRev) {
        d1.Reverse();
    }
    outPt = toVec3(p);
    outForwardTan = toVec3(d1).normalized();
    return true;
}

bool isPureTranslation(const RigidTransform& xf) noexcept {
    return std::abs(xf.rot[0] - 1.0) < 1e-6 &&
           std::abs(xf.rot[4] - 1.0) < 1e-6 &&
           std::abs(xf.rot[8] - 1.0) < 1e-6 &&
           std::abs(xf.rot[1]) < 1e-6 &&
           std::abs(xf.rot[2]) < 1e-6 &&
           std::abs(xf.rot[3]) < 1e-6 &&
           std::abs(xf.rot[5]) < 1e-6 &&
           std::abs(xf.rot[6]) < 1e-6 &&
           std::abs(xf.rot[7]) < 1e-6;
}

} // namespace

// ============================================================================
// SyncModelingOps (Synchronous Direct B-Rep Editing)
// ============================================================================

Result<BrepBody> SyncModelingOps::deleteFacesAndHeal(
    const BrepBody& body,
    const std::vector<int>& faceIndicesToRemove) {
    if (body.isNull() || faceIndicesToRemove.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "DeleteFaces requires valid solid and face indices");
    }

    try {
        BRepAlgoAPI_Defeaturing defAlgo;
        defAlgo.SetShape(body.shape());
        defAlgo.SetRunParallel(true);
        defAlgo.SetToFillHistory(true);

        const int nFaces = body.faceCount();
        int added = 0;
        for (const int idx : faceIndicesToRemove) {
            if (idx >= 1 && idx <= nFaces) {
                defAlgo.AddFaceToRemove(body.faceAt(idx));
                ++added;
            }
        }
        if (added == 0) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "No valid face indices for Defeaturing");
        }

        defAlgo.Build();
        if (!defAlgo.IsDone() || defAlgo.Shape().IsNull()) {
            return Result<BrepBody>::failure(
                ErrorCode::BooleanFailed,
                "BRepAlgoAPI_Defeaturing could not heal surrounding faces");
        }

        const BrepBody healed(unifyShape(defAlgo.Shape()));
        if (!healed.isValidSolid()) {
            return Result<BrepBody>::failure(
                ErrorCode::DegenerateGeometry,
                "Defeatured shape is not a valid closed solid");
        }
        return Result<BrepBody>::success(healed);
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT BRepAlgoAPI_Defeaturing failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> SyncModelingOps::pullOrOffsetFaces(
    const BrepBody& body,
    const std::vector<int>& faceIndices,
    double offsetDistanceMm) {
    if (body.isNull() || faceIndices.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Pull/Offset requires valid body and face indices");
    }
    if (std::abs(offsetDistanceMm) <= 1e-6) {
        return Result<BrepBody>::success(body);
    }

    try {
        const int nFaces = body.faceCount();

        // Strategy 1: Exact BRepOffset_MakeOffset with per-face offset (extends/trims adjacent faces natively!)
        for (const GeomAbs_JoinType joinType : {GeomAbs_Intersection, GeomAbs_Arc}) {
            try {
                BRepOffset_MakeOffset offAlgo;
                offAlgo.Initialize(
                    body.shape(),
                    0.0,
                    1e-4,
                    BRepOffset_Skin,
                    false,
                    false,
                    joinType,
                    false,
                    true);

                int validCount = 0;
                for (const int fIdx : faceIndices) {
                    if (fIdx >= 1 && fIdx <= nFaces) {
                        offAlgo.SetOffsetOnFace(body.faceAt(fIdx), offsetDistanceMm);
                        ++validCount;
                    }
                }
                if (validCount == 0) {
                    return Result<BrepBody>::failure(ErrorCode::InvalidInput, "No valid face indices for PullFace");
                }

                offAlgo.MakeOffsetShape();
                if (offAlgo.IsDone() && !offAlgo.Shape().IsNull()) {
                    BrepBody candidate(unifyShape(offAlgo.Shape()));
                    if (candidate.isValidSolid()) {
                        return Result<BrepBody>::success(std::move(candidate));
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        // Strategy 2: Local prism Fuse/Cut fallback for step/pocket topology changes
        BrepBody current = body;
        for (const int fIdx : faceIndices) {
            if (fIdx < 1 || fIdx > body.faceCount()) {
                continue;
            }
            const TopoDS_Face& face = body.faceAt(fIdx);
            const FaceInspectionInfo finfo = body.inspectFace(fIdx);
            const Vec3 n = finfo.outwardNormal.normalized();

            if (offsetDistanceMm > 0.0) {
                BRepPrimAPI_MakePrism prism(face, toGpVec(n * offsetDistanceMm), true);
                if (prism.IsDone()) {
                    auto fused = ModelingOps::booleanOp(current, BrepBody(prism.Shape()), BooleanMode::Unite);
                    if (fused.ok()) {
                        current = std::move(*fused.value);
                    }
                }
            } else {
                const double cutDepth = std::abs(offsetDistanceMm);
                const double pad = 0.25;
                gp_Trsf shiftOut;
                shiftOut.SetTranslation(toGpVec(n * pad));
                TopoDS_Shape shiftedFace = BRepBuilderAPI_Transform(face, shiftOut, true).Shape();
                BRepPrimAPI_MakePrism prism(shiftedFace, toGpVec(-n * (cutDepth + pad)), true);
                if (prism.IsDone()) {
                    auto cut = ModelingOps::booleanOp(current, BrepBody(prism.Shape()), BooleanMode::Subtract);
                    if (cut.ok()) {
                        current = std::move(*cut.value);
                    }
                }
            }
        }

        current = BrepBody(unifyShape(current.shape()));
        if (!current.isValidSolid()) {
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Pull/Offset did not produce a valid solid");
        }
        return Result<BrepBody>::success(std::move(current));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT pullOrOffsetFaces failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> SyncModelingOps::moveFaces(
    const BrepBody& body,
    const std::vector<int>& faceIndices,
    const RigidTransform& deltaTransform) {
    if (body.isNull() || faceIndices.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "MoveFaces requires valid body and face indices");
    }

    try {
        // Strategy 1: Relocate removable feature (hole, pocket, slot, boss) via Defeature + Transform + Re-apply!
        auto healedRes = deleteFacesAndHeal(body, faceIndices);
        if (healedRes.ok()) {
            const BrepBody& healedBase = *healedRes.value;
            const double origVol = computeSolidVolume(body.shape());
            const double healedVol = computeSolidVolume(healedBase.shape());
            const gp_Trsf trsf = toGpTrsf(deltaTransform);

            if (healedVol > origVol + 1e-4) {
                // Selected faces formed a depression / hole / pocket -> extract exact void tool solid!
                auto voidRes = ModelingOps::booleanOp(healedBase, body, BooleanMode::Subtract);
                if (voidRes.ok() && !voidRes.value->isNull()) {
                    BRepBuilderAPI_Transform xfVoid(voidRes.value->shape(), trsf, true);
                    if (xfVoid.IsDone()) {
                        auto recut = ModelingOps::booleanOp(
                            healedBase, BrepBody(xfVoid.Shape()), BooleanMode::Subtract);
                        if (recut.ok() && recut.value->isValidSolid()) {
                            return Result<BrepBody>::success(BrepBody(unifyShape(recut.value->shape())));
                        }
                    }
                }
            } else if (healedVol < origVol - 1e-4) {
                // Selected faces formed a boss / protrusion -> extract exact boss solid!
                auto bossRes = ModelingOps::booleanOp(body, healedBase, BooleanMode::Subtract);
                if (bossRes.ok() && !bossRes.value->isNull()) {
                    BRepBuilderAPI_Transform xfBoss(bossRes.value->shape(), trsf, true);
                    if (xfBoss.IsDone()) {
                        auto refused = ModelingOps::booleanOp(
                            healedBase, BrepBody(xfBoss.Shape()), BooleanMode::Unite);
                        if (refused.ok() && refused.value->isValidSolid()) {
                            return Result<BrepBody>::success(BrepBody(unifyShape(refused.value->shape())));
                        }
                    }
                }
            }
        }

        // Strategy 2: Outer boundary face translation / rotation
        const int primaryIdx = faceIndices.front();
        if (primaryIdx >= 1 && primaryIdx <= body.faceCount()) {
            const FaceInspectionInfo finfo = body.inspectFace(primaryIdx);
            if (isPureTranslation(deltaTransform)) {
                const double normalProj = deltaTransform.trans.dot(finfo.outwardNormal);
                if (std::abs(normalProj) > 1e-6) {
                    return pullOrOffsetFaces(body, faceIndices, normalProj);
                }
            }
            if (finfo.kind == AnalyticSurfaceKind::Plane) {
                CoordinateSystem targetPln;
                targetPln.origin = deltaTransform.applyPoint(finfo.localFrame.origin);
                targetPln.xAxis = deltaTransform.applyVector(finfo.localFrame.xAxis).normalized();
                targetPln.yAxis = deltaTransform.applyVector(finfo.localFrame.yAxis).normalized();
                targetPln.zAxis = deltaTransform.applyVector(finfo.localFrame.zAxis).normalized();
                return replaceFaceWithPlane(body, primaryIdx, targetPln);
            }
        }

        return Result<BrepBody>::failure(
            ErrorCode::UnsupportedOperation,
            "Selected faces could not be moved while maintaining manifold solid topology");
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT moveFaces failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> SyncModelingOps::resizeCylindricalFace(
    const BrepBody& body,
    int cylindricalFaceIndex,
    double newDiameterMm) {
    if (body.isNull() || newDiameterMm <= 1e-4 ||
        cylindricalFaceIndex < 1 || cylindricalFaceIndex > body.faceCount()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid cylindrical face or target diameter");
    }

    const FaceInspectionInfo info = body.inspectFace(cylindricalFaceIndex);
    if (info.kind != AnalyticSurfaceKind::Cylinder || info.radius <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Selected face is not cylindrical");
    }

    const double newRadius = 0.5 * newDiameterMm;
    const double deltaR = newRadius - info.radius;
    if (std::abs(deltaR) <= 1e-6) {
        return Result<BrepBody>::success(body);
    }

    try {
        // Check radial vector vs outwardNormal:
        // External boss: radialOut . outwardNormal > 0 => offset = +deltaR
        // Internal hole: radialOut . outwardNormal < 0 => offset = -deltaR (enlarging hole cuts into solid!)
        const Vec3 radialVec = info.centroid - info.localFrame.origin;
        const bool isExternalBoss = (radialVec.dot(info.outwardNormal) >= 0.0);
        const double signedOffset = isExternalBoss ? deltaR : -deltaR;

        // Collect all coaxial same-radius split cylindrical faces (e.g. two 180-deg half-cylinders from STEP!)
        std::vector<int> coaxialFaces;
        for (int i = 1; i <= body.faceCount(); ++i) {
            const FaceInspectionInfo cand = body.inspectFace(i);
            if (cand.kind == AnalyticSurfaceKind::Cylinder &&
                std::abs(cand.radius - info.radius) < 1e-4) {
                const double axisAlign = std::abs(cand.localFrame.zAxis.dot(info.localFrame.zAxis));
                const Vec3 axisDiff = cand.localFrame.origin - info.localFrame.origin;
                const double axisDist = axisDiff.cross(info.localFrame.zAxis).length();
                if (axisAlign > 0.9999 && axisDist < 1e-3) {
                    coaxialFaces.push_back(i);
                }
            }
        }
        if (coaxialFaces.empty()) {
            coaxialFaces.push_back(cylindricalFaceIndex);
        }

        // Strategy 1: Native per-face radial offset via pullOrOffsetFaces
        auto offsetRes = pullOrOffsetFaces(body, coaxialFaces, signedOffset);
        if (offsetRes.ok() && offsetRes.value->isValidSolid()) {
            return offsetRes;
        }

        // Strategy 2: Defeature cylinder + re-cut / re-fuse exact analytical cylinder
        auto healedRes = deleteFacesAndHeal(body, coaxialFaces);
        if (healedRes.ok()) {
            BoundingBox3D cylBox;
            for (const int fIdx : coaxialFaces) {
                for (const int eIdx : body.faceBoundaryEdges(fIdx)) {
                    const EdgeInspectionInfo einfo = body.inspectEdge(eIdx);
                    cylBox.expand(einfo.startPt);
                    cylBox.expand(einfo.midPt);
                    cylBox.expand(einfo.endPt);
                }
            }

            const Vec3 zDir = info.localFrame.zAxis.normalized();
            double tMin = 1e30, tMax = -1e30;
            for (int ix = 0; ix < 2; ++ix) {
                for (int iy = 0; iy < 2; ++iy) {
                    for (int iz = 0; iz < 2; ++iz) {
                        const Vec3 c{
                            ix ? cylBox.maxPt.x : cylBox.minPt.x,
                            iy ? cylBox.maxPt.y : cylBox.minPt.y,
                            iz ? cylBox.maxPt.z : cylBox.minPt.z,
                        };
                        const double t = (c - info.localFrame.origin).dot(zDir);
                        tMin = std::min(tMin, t);
                        tMax = std::max(tMax, t);
                    }
                }
            }
            const double pad = isExternalBoss ? 0.0 : 0.5;
            CoordinateSystem cylCsys = info.localFrame;
            cylCsys.origin = info.localFrame.origin + zDir * (tMin - pad);
            const double h = std::max(0.5, (tMax - tMin) + 2.0 * pad);

            auto newCyl = ModelingOps::makeCylinder(cylCsys, newDiameterMm, h);
            if (newCyl.ok()) {
                return ModelingOps::booleanOp(
                    *healedRes.value,
                    *newCyl.value,
                    isExternalBoss ? BooleanMode::Unite : BooleanMode::Subtract);
            }
        }

        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Failed to resize cylindrical face");
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT resizeCylindricalFace failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> SyncModelingOps::resizeBlendFace(
    const BrepBody& body,
    int blendFaceIndex,
    double newRadiusMm) {
    if (body.isNull() || newRadiusMm <= 1e-4 || blendFaceIndex < 1 || blendFaceIndex > body.faceCount()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid blend face index or radius");
    }

    try {
        const FaceInspectionInfo blendInfo = body.inspectFace(blendFaceIndex);

        // Collect original edge midpoints so we can identify the newly healed sharp edge(s) after defeaturing!
        std::vector<Vec3> origEdgeMidPts;
        origEdgeMidPts.reserve(static_cast<std::size_t>(body.edgeCount()));
        for (int e = 1; e <= body.edgeCount(); ++e) {
            origEdgeMidPts.push_back(body.inspectEdge(e).midPt);
        }

        // Defeature blend face to recover crisp sharp intersection edge(s)
        auto healedRes = deleteFacesAndHeal(body, {blendFaceIndex});
        if (healedRes.ok()) {
            const BrepBody& sharpBody = *healedRes.value;
            std::vector<EdgeBlendItem> newBlendItems;
            int closestFallbackEdge = 0;
            double closestDist = 1e30;

            for (int e = 1; e <= sharpBody.edgeCount(); ++e) {
                const EdgeInspectionInfo einfo = sharpBody.inspectEdge(e);
                const double distToBlend = (einfo.midPt - blendInfo.centroid).length();
                if (distToBlend < closestDist) {
                    closestDist = distToBlend;
                    closestFallbackEdge = e;
                }

                bool existedBefore = false;
                for (const Vec3& oldMid : origEdgeMidPts) {
                    if ((oldMid - einfo.midPt).length() < 1e-3) {
                        existedBefore = true;
                        break;
                    }
                }
                if (!existedBefore && distToBlend < std::max(25.0, blendInfo.radius * 6.0 + newRadiusMm * 3.0)) {
                    newBlendItems.push_back({e, newRadiusMm, newRadiusMm});
                }
            }

            if (newBlendItems.empty() && closestFallbackEdge >= 1) {
                newBlendItems.push_back({closestFallbackEdge, newRadiusMm, newRadiusMm});
            }

            if (!newBlendItems.empty()) {
                auto reblended = ModelingOps::edgeBlend(sharpBody, newBlendItems);
                if (reblended.ok() && reblended.value->isValidSolid()) {
                    return reblended;
                }
            }
        }

        // Fallback: radial offset on cylindrical/toroidal blend face
        if (blendInfo.radius > 1e-5) {
            const Vec3 radialVec = blendInfo.centroid - blendInfo.localFrame.origin;
            const bool convexBlend = (radialVec.dot(blendInfo.outwardNormal) >= 0.0);
            const double signedOff = convexBlend ? (newRadiusMm - blendInfo.radius) : -(newRadiusMm - blendInfo.radius);
            return pullOrOffsetFaces(body, {blendFaceIndex}, signedOff);
        }

        return Result<BrepBody>::failure(ErrorCode::FilletFailed, "Unable to resize blend face");
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::FilletFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT resizeBlendFace failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::FilletFailed, e.what());
    }
}

Result<BrepBody> SyncModelingOps::replaceFaceWithPlane(
    const BrepBody& body,
    int targetFaceIndex,
    const CoordinateSystem& referencePlane) {
    if (body.isNull() || targetFaceIndex < 1 || targetFaceIndex > body.faceCount()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid target face for ReplaceFaceWithPlane");
    }

    try {
        const FaceInspectionInfo finfo = body.inspectFace(targetFaceIndex);
        Vec3 outNormal = referencePlane.zAxis.normalized();
        if (outNormal.dot(finfo.outwardNormal) < 0.0) {
            outNormal = -outNormal;
        }

        // Measure signed distance of targetFace boundary vertices to referencePlane along outNormal
        double minSignedDist = 1e30;
        for (TopExp_Explorer vExp(body.faceAt(targetFaceIndex), TopAbs_VERTEX); vExp.More(); vExp.Next()) {
            const Vec3 vp = toVec3(BRep_Tool::Pnt(TopoDS::Vertex(vExp.Current())));
            const double d = (vp - referencePlane.origin).dot(outNormal);
            minSignedDist = std::min(minSignedDist, d);
        }
        if (minSignedDist > 1e29) {
            minSignedDist = (finfo.centroid - referencePlane.origin).dot(outNormal);
        }

        BrepBody workingBody = body;
        // Step 1: If any part of targetFace lies short of referencePlane, pull targetFace past referencePlane first!
        if (minSignedDist < -1e-5) {
            const double cosTilt = std::max(0.25, std::abs(outNormal.dot(finfo.outwardNormal)));
            const double extendDist = (std::abs(minSignedDist) / cosTilt) + 2.0;
            auto extRes = pullOrOffsetFaces(workingBody, {targetFaceIndex}, extendDist);
            if (extRes.ok()) {
                workingBody = std::move(*extRes.value);
            }
        }

        // Step 2: Cut away everything on the +outNormal (air) half-space of referencePlane
        const BoundingBox3D wb = workingBody.boundingBox();
        const double span = std::max(500.0, wb.diagonal() * 4.0);
        Vec3 xAx = (referencePlane.xAxis - outNormal * referencePlane.xAxis.dot(outNormal)).normalized();
        if (xAx.lengthSq() < 0.5) {
            const Vec3 hint = (std::abs(outNormal.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
            xAx = (hint - outNormal * hint.dot(outNormal)).normalized();
        }
        const CoordinateSystem alignedPlane{
            referencePlane.origin - xAx * span - outNormal.cross(xAx).normalized() * span,
            xAx,
            outNormal.cross(xAx).normalized(),
            outNormal,
        };

        BRepPrimAPI_MakeBox airHalfBox(toGpAx2(alignedPlane), span * 2.0, span * 2.0, span * 2.0);
        auto trimmed = ModelingOps::booleanOp(workingBody, BrepBody(airHalfBox.Shape()), BooleanMode::Subtract);
        if (!trimmed.ok()) {
            return trimmed;
        }
        return Result<BrepBody>::success(BrepBody(unifyShape(trimmed.value->shape())));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT replaceFaceWithPlane failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

// ============================================================================
// CurveSurfaceOps (3D Curves & Freeform Shape Studio Surfaces)
// ============================================================================

Result<BrepBody> CurveSurfaceOps::makeLine3D(const Vec3& p1, const Vec3& p2) {
    if ((p2 - p1).length() <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Line endpoints are coincident");
    }
    try {
        BRepBuilderAPI_MakeEdge me(toGpPnt(p1), toGpPnt(p2));
        if (!me.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct 3D line edge");
        }
        BRepBuilderAPI_MakeWire mw(me.Edge());
        return Result<BrepBody>::success(BrepBody(mw.Wire()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeLine3D failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeArc3Points(const Vec3& p1, const Vec3& pMid, const Vec3& p2) {
    try {
        GC_MakeArcOfCircle arc(toGpPnt(p1), toGpPnt(pMid), toGpPnt(p2));
        if (!arc.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "3-point arc points are collinear or coincident");
        }
        BRepBuilderAPI_MakeEdge me(arc.Value());
        BRepBuilderAPI_MakeWire mw(me.Edge());
        return Result<BrepBody>::success(BrepBody(mw.Wire()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeArc3Points failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeCircle3D(const CoordinateSystem& csys, double radiusMm) {
    if (radiusMm <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Circle radius must be positive");
    }
    try {
        const gp_Circ circ(toGpAx2(csys), radiusMm);
        BRepBuilderAPI_MakeEdge me(circ);
        BRepBuilderAPI_MakeWire mw(me.Edge());
        return Result<BrepBody>::success(BrepBody(mw.Wire()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeCircle3D failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeStudioSplineThroughPoints(
    const std::vector<Vec3>& points,
    bool closed,
    const std::optional<Vec3>& startTangent,
    const std::optional<Vec3>& endTangent) {
    std::vector<Vec3> clean;
    clean.reserve(points.size());
    for (const Vec3& p : points) {
        if (clean.empty() || (p - clean.back()).length() > 1e-6) {
            clean.push_back(p);
        }
    }
    if (closed && clean.size() >= 2 && (clean.front() - clean.back()).length() <= 1e-5) {
        clean.pop_back();
    }

    const std::size_t minPts = closed ? 3 : 2;
    if (clean.size() < minPts) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Studio Spline requires more distinct through-points");
    }

    try {
        const int n = static_cast<int>(clean.size());
        occ::handle<NCollection_HArray1<gp_Pnt>> hPts = new NCollection_HArray1<gp_Pnt>(1, n);
        for (int i = 1; i <= n; ++i) {
            hPts->SetValue(i, toGpPnt(clean[static_cast<std::size_t>(i - 1)]));
        }

        GeomAPI_Interpolate interp(hPts, closed, 1e-6);
        if (!closed && (startTangent.has_value() || endTangent.has_value())) {
            if (startTangent.has_value() && endTangent.has_value()) {
                interp.Load(toGpVec(*startTangent), toGpVec(*endTangent), true);
            } else {
                NCollection_Array1<gp_Vec> tangents(1, n);
                occ::handle<NCollection_HArray1<bool>> flags = new NCollection_HArray1<bool>(1, n);
                for (int i = 1; i <= n; ++i) {
                    flags->SetValue(i, false);
                    tangents.SetValue(i, gp_Vec(1.0, 0.0, 0.0));
                }
                if (startTangent.has_value() && startTangent->lengthSq() > 1e-12) {
                    tangents.SetValue(1, toGpVec(*startTangent));
                    flags->SetValue(1, true);
                }
                if (endTangent.has_value() && endTangent->lengthSq() > 1e-12) {
                    tangents.SetValue(n, toGpVec(*endTangent));
                    flags->SetValue(n, true);
                }
                interp.Load(tangents, flags, true);
            }
        }

        interp.Perform();
        if (!interp.IsDone() || interp.Curve().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "GeomAPI_Interpolate failed");
        }

        BRepBuilderAPI_MakeEdge me(interp.Curve());
        BRepBuilderAPI_MakeWire mw(me.Edge());
        return Result<BrepBody>::success(BrepBody(mw.Wire()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeStudioSplineThroughPoints failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeHelix(
    const CoordinateSystem& axisCsys,
    double radiusStartMm,
    double radiusEndMm,
    double pitchMm,
    double turns,
    bool rightHanded) {
    if (turns <= 1e-4 || radiusStartMm < 0.0 || radiusEndMm < 0.0 || (radiusStartMm + radiusEndMm) <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid helix radii or turns");
    }
    if (std::abs(pitchMm) <= 1e-5 && std::abs(radiusEndMm - radiusStartMm) <= 1e-5) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Zero-pitch constant-radius helix is degenerate");
    }

    try {
        const double uSign = rightHanded ? 1.0 : -1.0;
        const double totalAngle = uSign * turns * 2.0 * kPi;
        const double totalZ = turns * pitchMm;
        const double dR = radiusEndMm - radiusStartMm;

        // Planar Archimedean spiral fallback if pitchMm == 0 and radius changes
        if (std::abs(totalZ) <= 1e-5) {
            const int numSamples = std::max(32, static_cast<int>(std::ceil(turns * 36.0)));
            std::vector<Vec3> pts;
            pts.reserve(static_cast<std::size_t>(numSamples + 1));
            for (int i = 0; i <= numSamples; ++i) {
                const double s = static_cast<double>(i) / numSamples;
                const double ang = s * totalAngle;
                const double r = radiusStartMm + s * dR;
                pts.push_back(axisCsys.toWorld({r * std::cos(ang), r * std::sin(ang)}, 0.0));
            }
            return makeStudioSplineThroughPoints(pts, false);
        }

        occ::handle<Geom_Surface> supportSurf;
        double vSpan = totalZ;
        double angleSpan = totalAngle;

        if (std::abs(dR) <= 1e-5) {
            supportSurf = new Geom_CylindricalSurface(toGpAx3(axisCsys), radiusStartMm);
            vSpan = totalZ;
        } else {
            CoordinateSystem coneCs = axisCsys;
            double posZ = totalZ;
            if (posZ < 0.0) {
                coneCs.zAxis = -coneCs.zAxis;
                coneCs.yAxis = -coneCs.yAxis;
                posZ = -posZ;
                angleSpan = -totalAngle;
            }
            const double semiAng = std::atan2(dR, posZ);
            supportSurf = new Geom_ConicalSurface(toGpAx3(coneCs), semiAng, radiusStartMm);
            vSpan = std::hypot(dR, posZ);
        }

        BRepBuilderAPI_MakeWire wireMaker;
        const int numChunks = std::max(1, static_cast<int>(std::ceil(turns / 4.0)));
        for (int c = 0; c < numChunks; ++c) {
            const double s0 = static_cast<double>(c) / numChunks;
            const double s1 = static_cast<double>(c + 1) / numChunks;
            GC_MakeSegment2d seg2d(
                gp_Pnt2d(s0 * angleSpan, s0 * vSpan),
                gp_Pnt2d(s1 * angleSpan, s1 * vSpan));
            if (!seg2d.IsDone()) {
                continue;
            }
            BRepBuilderAPI_MakeEdge me(seg2d.Value(), supportSurf);
            if (me.IsDone()) {
                const TopoDS_Edge& e = me.Edge();
                BRepLib::BuildCurve3d(e, 1e-5, GeomAbs_C1, 14, 0);
                wireMaker.Add(e);
            }
        }

        if (!wireMaker.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to build 3D helix wire");
        }
        return Result<BrepBody>::success(BrepBody(wireMaker.Wire()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeHelix failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeBridgeCurve(
    const BrepBody& curveA,
    bool atEndOfA,
    const BrepBody& curveB,
    bool atStartOfB,
    double tangentMagnitudeScale) {
    if (curveA.isNull() || curveB.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "BridgeCurve inputs must be non-null");
    }

    try {
        Vec3 pA{}, tanA{};
        Vec3 pB{}, tanB{};
        if (!evaluateCurveEndpoint(curveA, atEndOfA, pA, tanA) ||
            !evaluateCurveEndpoint(curveB, !atStartOfB, pB, tanB)) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Failed to evaluate curve endpoints for BridgeCurve");
        }

        // Outgoing tangent from A into the bridge; incoming tangent from bridge into B
        const Vec3 outTanA = atEndOfA ? tanA : -tanA;
        const Vec3 inTanB = atStartOfB ? tanB : -tanB;

        const double chord = (pB - pA).length();
        if (chord <= 1e-6) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "BridgeCurve endpoints are coincident");
        }

        const double handleLen = (chord / 3.0) * std::max(0.05, tangentMagnitudeScale);
        NCollection_Array1<gp_Pnt> poles(1, 4);
        poles.SetValue(1, toGpPnt(pA));
        poles.SetValue(2, toGpPnt(pA + outTanA * handleLen));
        poles.SetValue(3, toGpPnt(pB - inTanB * handleLen));
        poles.SetValue(4, toGpPnt(pB));

        occ::handle<Geom_BezierCurve> bezier = new Geom_BezierCurve(poles);
        occ::handle<Geom_BSplineCurve> bspline = GeomConvert::CurveToBSplineCurve(bezier);
        BRepBuilderAPI_MakeEdge me(bspline);
        BRepBuilderAPI_MakeWire mw(me.Edge());
        return Result<BrepBody>::success(BrepBody(mw.Wire()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeBridgeCurve failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::projectCurveOntoBody(
    const BrepBody& wireOrEdge,
    const BrepBody& targetSurfaceOrSolid,
    const Vec3& projectionDir) {
    if (wireOrEdge.isNull() || targetSurfaceOrSolid.isNull() || projectionDir.lengthSq() <= 1e-12) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid inputs for projectCurveOntoBody");
    }

    try {
        const TopoDS_Wire w = extractWireFromBody(wireOrEdge);
        const TopoDS_Shape src = w.IsNull() ? wireOrEdge.shape() : TopoDS_Shape(w);
        BRepProj_Projection proj(src, targetSurfaceOrSolid.shape(), toGpDir(projectionDir));
        if (!proj.IsDone() || proj.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Curve projection did not intersect target");
        }
        BrepBody projected(proj.Shape());
        if (projected.edgeCount() == 0) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Curve projection produced zero edges");
        }
        return Result<BrepBody>::success(std::move(projected));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT projectCurveOntoBody failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::intersectionCurve(
    const BrepBody& bodyA,
    const BrepBody& bodyB) {
    if (bodyA.isNull() || bodyB.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "IntersectionCurve inputs must be non-null");
    }

    try {
        ShapeList args;
        ShapeList tools;
        args.Append(bodyA.shape());
        tools.Append(bodyB.shape());

        BRepAlgoAPI_Section sec;
        sec.SetArguments(args);
        sec.SetTools(tools);
        sec.SetRunParallel(true);
        sec.Approximation(true);
        sec.Build();
        if (!sec.IsDone() || sec.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "BRepAlgoAPI_Section failed");
        }

        BrepBody result(sec.Shape());
        if (result.edgeCount() == 0) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Bodies do not intersect along any curve");
        }
        return Result<BrepBody>::success(std::move(result));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT intersectionCurve failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeBoundedPlane(const BrepBody& closedPlanarWire) {
    if (closedPlanarWire.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "BoundedPlane wire is null");
    }
    try {
        const TopoDS_Wire w = extractWireFromBody(closedPlanarWire);
        if (w.IsNull() || !BRep_Tool::IsClosed(w)) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "BoundedPlane requires a closed wire");
        }
        BRepBuilderAPI_MakeFace mf(w, true);
        if (!mf.IsDone()) {
            BRepBuilderAPI_MakeFace mfAny(w, false);
            if (!mfAny.IsDone()) {
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Wire is not planar");
            }
            return Result<BrepBody>::success(BrepBody(mfAny.Face()));
        }
        return Result<BrepBody>::success(BrepBody(mf.Face()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeBoundedPlane failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeExtrudedSheet(
    const BrepBody& sectionWire,
    const Vec3& dir,
    double lengthMm) {
    if (sectionWire.isNull() || std::abs(lengthMm) <= 1e-6 || dir.lengthSq() <= 1e-12) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid extruded sheet parameters");
    }
    try {
        const TopoDS_Wire w = extractWireFromBody(sectionWire);
        const TopoDS_Shape src = !w.IsNull() ? TopoDS_Shape(w) : sectionWire.shape();
        BRepPrimAPI_MakePrism prism(src, toGpVec(dir.normalized() * lengthMm), true);
        prism.Build();
        if (!prism.IsDone() || prism.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to extrude sheet surface");
        }
        return Result<BrepBody>::success(BrepBody(prism.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeExtrudedSheet failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeRevolvedSheet(
    const BrepBody& sectionWire,
    const Vec3& axisOrigin,
    const Vec3& axisDir,
    double angleDeg) {
    if (sectionWire.isNull() || std::abs(angleDeg) <= 1e-5 || axisDir.lengthSq() <= 1e-12) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid revolved sheet parameters");
    }
    try {
        const TopoDS_Wire w = extractWireFromBody(sectionWire);
        const TopoDS_Shape src = !w.IsNull() ? TopoDS_Shape(w) : sectionWire.shape();
        gp_Ax1 axis(toGpPnt(axisOrigin), toGpDir(axisDir));
        double angRad = angleDeg * kPi / 180.0;
        if (angRad < 0.0) {
            axis.Reverse();
            angRad = -angRad;
        }
        angRad = std::min(2.0 * kPi, angRad);

        BRepPrimAPI_MakeRevol rev(src, axis, angRad, true);
        rev.Build();
        if (!rev.IsDone() || rev.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to revolve sheet surface");
        }
        return Result<BrepBody>::success(BrepBody(rev.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeRevolvedSheet failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeRuledSurface(const BrepBody& wire1, const BrepBody& wire2) {
    if (wire1.isNull() || wire2.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "RuledSurface requires two valid wires/edges");
    }
    try {
        const TopoDS_Wire w1 = extractWireFromBody(wire1);
        const TopoDS_Wire w2 = extractWireFromBody(wire2);
        if (!w1.IsNull() && !w2.IsNull()) {
            BRepOffsetAPI_ThruSections ruledLoft(false, true, 1e-5);
            ruledLoft.CheckCompatibility(true);
            ruledLoft.AddWire(w1);
            ruledLoft.AddWire(w2);
            ruledLoft.Build();
            if (ruledLoft.IsDone() && !ruledLoft.Shape().IsNull()) {
                return Result<BrepBody>::success(BrepBody(ruledLoft.Shape()));
            }
        }
        if (wire1.edgeCount() >= 1 && wire2.edgeCount() >= 1) {
            const TopoDS_Face f = BRepFill::Face(wire1.edgeAt(1), wire2.edgeAt(1));
            if (!f.IsNull()) {
                return Result<BrepBody>::success(BrepBody(f));
            }
        }
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to build ruled surface");
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeRuledSurface failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeThroughCurvesSurface(
    const std::vector<BrepBody>& sectionWires,
    bool smooth) {
    if (sectionWires.size() < 2) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "ThroughCurves requires at least 2 section wires");
    }
    try {
        BRepOffsetAPI_ThruSections surfBuilder(false, !smooth, 1e-5);
        surfBuilder.CheckCompatibility(true);

        int count = 0;
        for (const BrepBody& sec : sectionWires) {
            const TopoDS_Wire w = extractWireFromBody(sec);
            if (!w.IsNull()) {
                surfBuilder.AddWire(w);
                ++count;
            }
        }
        if (count < 2) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Insufficient valid wires for ThroughCurves");
        }

        surfBuilder.Build();
        if (!surfBuilder.IsDone() || surfBuilder.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "ThroughCurves surface construction failed");
        }
        return Result<BrepBody>::success(BrepBody(surfBuilder.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeThroughCurvesSurface failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::makeNSidedFillSurface(
    const std::vector<BrepBody>& boundaryEdgesOrWires,
    const std::vector<Vec3>& guideThroughPoints) {
    if (boundaryEdgesOrWires.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "N-Sided Fill requires boundary edges/wires");
    }
    try {
        BRepOffsetAPI_MakeFilling filling(3, 15, 2, false, 1e-5, 1e-4, 0.01, 0.1, 8, 9);
        int edgeCount = 0;
        for (const BrepBody& b : boundaryEdgesOrWires) {
            if (b.isNull()) {
                continue;
            }
            for (int i = 1; i <= b.edgeCount(); ++i) {
                const TopoDS_Edge& e = b.edgeAt(i);
                if (!e.IsNull() && !BRep_Tool::Degenerated(e)) {
                    filling.Add(e, GeomAbs_C0, true);
                    ++edgeCount;
                }
            }
        }
        if (edgeCount < 2) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "N-Sided Fill requires at least 2 boundary edges");
        }

        for (const Vec3& pt : guideThroughPoints) {
            filling.Add(toGpPnt(pt));
        }

        filling.Build();
        if (!filling.IsDone() || filling.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "BRepOffsetAPI_MakeFilling failed");
        }
        return Result<BrepBody>::success(BrepBody(filling.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeNSidedFillSurface failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::offsetSurface(const BrepBody& sheetBody, double offsetMm) {
    if (sheetBody.isNull() || sheetBody.faceCount() == 0) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "OffsetSurface requires a valid sheet body");
    }
    if (std::abs(offsetMm) <= 1e-7) {
        return Result<BrepBody>::success(sheetBody);
    }

    try {
        BRepOffsetAPI_MakeOffsetShape offMaker;
        try {
            offMaker.PerformByJoin(
                sheetBody.shape(),
                offsetMm,
                1e-4,
                BRepOffset_Skin,
                false,
                false,
                GeomAbs_Arc,
                true);
        } catch (const Standard_Failure&) {
        }
        if (!offMaker.IsDone() || offMaker.Shape().IsNull()) {
            offMaker.PerformBySimple(sheetBody.shape(), offsetMm);
        }
        if (!offMaker.IsDone() || offMaker.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::ShellFailed, "Failed to offset surface");
        }
        return Result<BrepBody>::success(BrepBody(offMaker.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::ShellFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT offsetSurface failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::ShellFailed, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::extendSheetUniform(const BrepBody& sheetBody, double extensionLengthMm) {
    if (sheetBody.isNull() || sheetBody.faceCount() == 0 || extensionLengthMm <= 1e-5) {
        return Result<BrepBody>::failure(
            ErrorCode::InvalidInput,
            "ExtendSheet requires valid sheet body and positive extension length");
    }

    try {
        BRepBuilderAPI_Sewing sewer(1e-4);
        int extendedCount = 0;

        for (int i = 1; i <= sheetBody.faceCount(); ++i) {
            const TopoDS_Face& face = sheetBody.faceAt(i);
            double uMin = 0.0, uMax = 0.0, vMin = 0.0, vMax = 0.0;
            BRepTools::UVBounds(face, uMin, uMax, vMin, vMax);

            occ::handle<Geom_Surface> surf = BRep_Tool::Surface(face);
            if (surf.IsNull()) {
                continue;
            }

            occ::handle<Geom_RectangularTrimmedSurface> trimmed =
                new Geom_RectangularTrimmedSurface(surf, uMin, uMax, vMin, vMax);
            occ::handle<Geom_BSplineSurface> bspline = GeomConvert::SurfaceToBSplineSurface(trimmed);
            occ::handle<Geom_BoundedSurface> bounded = bspline;

            GeomLib::ExtendSurfByLength(bounded, extensionLengthMm, 1, true, true);
            GeomLib::ExtendSurfByLength(bounded, extensionLengthMm, 1, true, false);
            GeomLib::ExtendSurfByLength(bounded, extensionLengthMm, 1, false, true);
            GeomLib::ExtendSurfByLength(bounded, extensionLengthMm, 1, false, false);

            BRepBuilderAPI_MakeFace mf(bounded, 1e-5);
            if (mf.IsDone()) {
                TopoDS_Face extFace = mf.Face();
                if (face.Orientation() == TopAbs_REVERSED) {
                    extFace.Reverse();
                }
                sewer.Add(extFace);
                ++extendedCount;
            }
        }

        if (extendedCount == 0) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to extend sheet faces");
        }
        sewer.Perform();
        return Result<BrepBody>::success(BrepBody(sewer.SewedShape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT extendSheetUniform failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::trimSheetByWireOrPlane(
    const BrepBody& sheetBody,
    const CoordinateSystem& trimPlane,
    bool keepPositiveNormalSide) {
    if (sheetBody.isNull() || sheetBody.faceCount() == 0) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "TrimSheet requires a valid sheet body");
    }

    try {
        const BoundingBox3D bbox = sheetBody.boundingBox();
        const double halfSpan = std::max(500.0, bbox.diagonal() * 5.0);
        const Vec2 cUV = trimPlane.projectToUV(bbox.center());

        BRepBuilderAPI_MakeFace cutter(
            gp_Pln(toGpAx3(trimPlane)),
            cUV.x - halfSpan,
            cUV.x + halfSpan,
            cUV.y - halfSpan,
            cUV.y + halfSpan);

        ShapeList args;
        ShapeList tools;
        args.Append(sheetBody.shape());
        tools.Append(cutter.Face());

        BRepAlgoAPI_Splitter splitter;
        splitter.SetArguments(args);
        splitter.SetTools(tools);
        splitter.SetRunParallel(true);
        splitter.SetFuzzyValue(1e-5);
        splitter.Build();
        if (!splitter.IsDone() || splitter.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "TrimSheet splitter failed");
        }

        const Vec3 n = trimPlane.zAxis.normalized();
        BRepBuilderAPI_Sewing sewer(1e-4);
        int kept = 0;

        for (TopExp_Explorer fExp(splitter.Shape(), TopAbs_FACE); fExp.More(); fExp.Next()) {
            const TopoDS_Face& f = TopoDS::Face(fExp.Current());
            GProp_GProps sprops;
            BRepGProp::SurfaceProperties(f, sprops);
            const Vec3 fc = toVec3(sprops.CentreOfMass());
            const double signedDist = (fc - trimPlane.origin).dot(n);

            if ((keepPositiveNormalSide && signedDist >= -1e-5) ||
                (!keepPositiveNormalSide && signedDist <= 1e-5)) {
                sewer.Add(f);
                ++kept;
            }
        }

        if (kept == 0) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "TrimSheet discarded all sheet faces");
        }
        sewer.Perform();
        return Result<BrepBody>::success(BrepBody(sewer.SewedShape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT trimSheetByWireOrPlane failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::sewSheets(
    const std::vector<BrepBody>& sheets,
    double sewingToleranceMm,
    bool tryPromoteToWatertightSolid) {
    if (sheets.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "SewSheets requires at least one sheet");
    }

    try {
        BRepBuilderAPI_Sewing sewer(std::max(1e-6, sewingToleranceMm), true, true, true, false);
        int added = 0;
        for (const BrepBody& s : sheets) {
            if (!s.isNull() && s.faceCount() > 0) {
                sewer.Add(s.shape());
                ++added;
            }
        }
        if (added == 0) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "No valid sheet faces provided to SewSheets");
        }

        sewer.Perform();
        TopoDS_Shape sewed = sewer.SewedShape();
        if (sewed.IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Sewing produced a null shape");
        }

        if (tryPromoteToWatertightSolid && sewer.NbFreeEdges() == 0) {
            ShapeIndexedMap shells;
            TopExp::MapShapes(sewed, TopAbs_SHELL, shells);
            if (shells.Extent() == 1) {
                const TopoDS_Shell& closedShell = TopoDS::Shell(shells.FindKey(1));
                BRepBuilderAPI_MakeSolid mkSolid(closedShell);
                if (mkSolid.IsDone()) {
                    TopoDS_Solid solid = mkSolid.Solid();
                    ShapeFix_Solid solidFixer(solid);
                    solidFixer.Perform();
                    TopoDS_Shape fixedSolid = solidFixer.Solid();
                    if (fixedSolid.IsNull()) {
                        fixedSolid = solid;
                    }
                    if (computeSolidVolume(fixedSolid) < 0.0) {
                        fixedSolid.Reverse();
                    }
                    return Result<BrepBody>::success(BrepBody(fixedSolid));
                }
            }
        }

        return Result<BrepBody>::success(BrepBody(sewed));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT sewSheets failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> CurveSurfaceOps::thickenSheet(
    const BrepBody& sheetBody,
    double thickness1Mm,
    double thickness2Mm) {
    if (sheetBody.isNull() || sheetBody.faceCount() == 0) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "ThickenSheet requires a valid sheet body");
    }

    double baseShift = 0.0;
    double totalThick = thickness1Mm;
    if (std::abs(thickness2Mm) > 1e-6) {
        if (thickness1Mm * thickness2Mm > 0.0 && std::abs(thickness1Mm - thickness2Mm) < 1e-6) {
            baseShift = -thickness2Mm;
            totalThick = thickness1Mm + thickness2Mm;
        } else {
            baseShift = thickness2Mm;
            totalThick = thickness1Mm - thickness2Mm;
        }
    }

    if (std::abs(totalThick) <= 1e-5) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "ThickenSheet total thickness must be non-zero");
    }

    try {
        BrepBody startSheet = sheetBody;
        if (std::abs(baseShift) > 1e-6) {
            auto shifted = offsetSurface(sheetBody, baseShift);
            if (shifted.ok()) {
                startSheet = std::move(*shifted.value);
            }
        }

        // Primary: MakeThickSolidBySimple on open shell / face
        try {
            BRepOffsetAPI_MakeThickSolid thickener;
            thickener.MakeThickSolidBySimple(startSheet.shape(), totalThick);
            if (thickener.IsDone() && !thickener.Shape().IsNull()) {
                TopoDS_Shape res = thickener.Shape();
                if (computeSolidVolume(res) < 0.0) {
                    res.Reverse();
                }
                return Result<BrepBody>::success(BrepBody(res));
            }
        } catch (const Standard_Failure&) {
        }

        // Fallback for single planar face: exact BRepPrimAPI_MakePrism along face normal
        if (startSheet.faceCount() == 1) {
            const FaceInspectionInfo finfo = startSheet.inspectFace(1);
            if (finfo.kind == AnalyticSurfaceKind::Plane) {
                BRepPrimAPI_MakePrism prism(startSheet.faceAt(1), toGpVec(finfo.outwardNormal * totalThick), true);
                if (prism.IsDone()) {
                    return Result<BrepBody>::success(BrepBody(prism.Shape()));
                }
            }
        }

        return Result<BrepBody>::failure(ErrorCode::ShellFailed, "Failed to thicken sheet into watertight solid");
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::ShellFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT thickenSheet failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::ShellFailed, e.what());
    }
}

} // namespace ugnx

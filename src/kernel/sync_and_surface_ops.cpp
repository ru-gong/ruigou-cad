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
#include <BRepBuilderAPI_Copy.hxx>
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
#include <Geom_BezierSurface.hxx>
#include <Geom_BoundedSurface.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_Curve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_ElementarySurface.hxx>
#include <Geom_OffsetSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_Surface.hxx>
#include <Geom_SweptSurface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_Array1.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>
#include <ShapeFix_Edge.hxx>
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
#include <stdexcept>

namespace ugnx {

namespace {

using ShapeIndexedMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using ShapeList = NCollection_List<TopoDS_Shape>;

constexpr double kPi = std::numbers::pi;
constexpr double kCurveTol = 1e-6; // mm

bool prepareFacePCurves(TopoDS_Face& face) {
    if (!TopExp_Explorer(face, TopAbs_WIRE).More()) return false;
    double first, last;
    TopExp_Explorer edges(face, TopAbs_EDGE);
    if (!edges.More()) return false;
    for (; edges.More(); edges.Next()) {
        if (BRep_Tool::CurveOnSurface(TopoDS::Edge(edges.Current()), face, first, last).IsNull()) break;
    }
    if (!edges.More()) return true;

    // FixAddPCurve mutates its edge. Keep repairs local to this operation.
    try {
        face = TopoDS::Face(BRepBuilderAPI_Copy(face, false).Shape());
        for (edges.Init(face, TopAbs_EDGE); edges.More(); edges.Next()) {
            const auto edge = TopoDS::Edge(edges.Current());
            if (!BRep_Tool::CurveOnSurface(edge, face, first, last).IsNull()) continue;
            if (BRep_Tool::Degenerated(edge)) return false;
            ShapeFix_Edge().FixAddPCurve(edge, face, false, kCurveTol);
            if (BRep_Tool::CurveOnSurface(edge, face, first, last).IsNull()) return false;
        }
        return true;
    } catch (const Standard_Failure&) {
        return false;
    }
}

void safeFaceUVBounds(TopoDS_Face face, const occ::handle<Geom_Surface>& geometry,
                      double& u0, double& u1, double& v0, double& v1) {
    if (geometry.IsNull()) throw std::runtime_error("Face has no supporting surface");
    if (prepareFacePCurves(face)) {
        BRepTools::UVBounds(face, u0, u1, v0, v1);
    } else {
        geometry->Bounds(u0, u1, v0, v1);
    }
    auto boundInterval = [](double& first, double& last) {
        if (Precision::IsNegativeInfinite(first))
            first = Precision::IsPositiveInfinite(last) ? -1.0 : last - 2.0;
        if (Precision::IsPositiveInfinite(last)) last = first + 2.0;
        if (!std::isfinite(first) || !std::isfinite(last) || !(first < last))
            throw std::runtime_error("Invalid face parameter bounds");
    };
    boundInterval(u0, u1);
    boundInterval(v0, v1);
}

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
            occ::handle<Geom_Surface> surf = BRep_Tool::Surface(face);
            if (surf.IsNull()) {
                continue;
            }
            safeFaceUVBounds(face, surf, uMin, uMax, vMin, vMax);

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

// Dependencies specific to the extended CurveSurfaceOps implementations.
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepTools_ReShape.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_QuasiUniformAbscissa.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <IntTools_EdgeEdge.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <GeomConvert_ApproxSurface.hxx>
#include <GeomConvert_CompCurveToBSplineCurve.hxx>
#include <NCollection_Array2.hxx>
#include <NCollection_HSequence.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <TopoDS_Iterator.hxx>

#include <charconv>
#include <limits>

namespace ugnx {
namespace {

template<class T, class Operation>
Result<T> curveResult(Operation operation) {
    try {
        return Result<T>::success(operation());
    } catch (const std::invalid_argument& e) {
        return Result<T>::failure(ErrorCode::InvalidInput, e.what());
    } catch (const Standard_Failure& e) {
        return Result<T>::failure(ErrorCode::DegenerateGeometry,
                                  e.GetMessageString() ? e.GetMessageString() : "OCCT construction failed");
    } catch (const std::exception& e) {
        return Result<T>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

bool finitePoint(const Vec3& point) {
    return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
}

bool validFrame(const CoordinateSystem& frame) {
    return finitePoint(frame.origin) && std::abs(frame.xAxis.lengthSq() - 1) < kCurveTol &&
           std::abs(frame.yAxis.lengthSq() - 1) < kCurveTol &&
           (frame.xAxis.cross(frame.yAxis) - frame.zAxis).length() < kCurveTol &&
           std::abs(frame.xAxis.dot(frame.yAxis)) < kCurveTol;
}

const TopoDS_Face& selectedFace(const BrepBody& body, int index) {
    if (body.isNull() || index < 1 || index > body.faceCount())
        throw std::invalid_argument("Face index is outside the body");
    return body.faceAt(index);
}

TopoDS_Wire curveWire(const BrepBody& body) {
    if (body.isNull() || body.faceCount() != 0)
        throw std::invalid_argument("Expected a curve wire or edge");
    const TopoDS_Wire wire = extractWireFromBody(body);
    ShapeIndexedMap edges;
    if (!wire.IsNull()) TopExp::MapShapes(wire, TopAbs_EDGE, edges);
    if (edges.IsEmpty() || edges.Extent() != body.edgeCount())
        throw std::invalid_argument("Curve must form a single connected wire");
    return wire;
}

std::vector<TopoDS_Edge> orderedEdges(const TopoDS_Wire& wire) {
    std::vector<TopoDS_Edge> edges;
    int visited = 0;
    for (BRepTools_WireExplorer ex(wire); ex.More(); ex.Next()) {
        ++visited;
        if (!BRep_Tool::Degenerated(ex.Current())) edges.push_back(ex.Current());
    }
    if (edges.empty() || visited != wire.NbChildren())
        throw std::invalid_argument("Wire must be a traversable chain of edges");
    return edges;
}

double parameterAtLength(const BRepAdaptor_Curve& curve, double distance, double length) {
    if (distance <= Precision::Confusion()) return curve.FirstParameter();
    if (length - distance <= Precision::Confusion()) return curve.LastParameter();
    GCPnts_AbscissaPoint point(Precision::Confusion(), curve, distance, curve.FirstParameter());
    if (!point.IsDone()) throw std::runtime_error("Failed to invert curve arc length");
    return point.Parameter();
}

using EdgeSequence = NCollection_HSequence<TopoDS_Shape>;

TopoDS_Shape joinEdges(const occ::handle<EdgeSequence>& edges, bool requireSingleWire) {
    if (edges->IsEmpty()) throw std::runtime_error("No curve edges were produced");
    auto wires = ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, kCurveTol, false);
    if (wires->Length() == 1) return wires->First();
    if (requireSingleWire || wires->IsEmpty())
        throw std::invalid_argument("Input curves do not form one connected wire");
    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    for (int i = 1; i <= wires->Length(); ++i) builder.Add(compound, wires->Value(i));
    return compound;
}

occ::handle<Geom_BSplineCurve> joinedSpline(const TopoDS_Wire& wire) {
    GeomConvert_CompCurveToBSplineCurve join;
    for (const TopoDS_Edge& edge : orderedEdges(wire)) {
        double first, last;
        auto curve = BRep_Tool::Curve(edge, first, last); // located in world coordinates
        if (curve.IsNull()) throw std::invalid_argument("Edge has no 3D curve");
        occ::handle<Geom_TrimmedCurve> segment = new Geom_TrimmedCurve(curve, first, last);
        if (edge.Orientation() == TopAbs_REVERSED) segment->Reverse();
        if (!join.Add(segment, kCurveTol, true))
            throw std::invalid_argument("Composite edges do not meet within modeling tolerance");
    }
    return join.BSplineCurve();
}

// Insert short Bezier spans around a sharp join. Only their two tangent poles
// move. The join point, exterior spans and rational weights stay on the input.
void smoothCompositeJoins(occ::handle<Geom_BSplineCurve>& curve) {
    if (curve->IsPeriodic()) curve->Segment(curve->FirstParameter(), curve->LastParameter());
    curve->IncreaseDegree(std::max(3, curve->Degree()));
    const int degree = curve->Degree();
    std::vector<double> joins;
    for (int i = 2; i < curve->NbKnots(); ++i)
        if (curve->Multiplicity(i) == degree) joins.push_back(curve->Knot(i));
    if (curve->IsClosed()) joins.push_back(curve->LastParameter());

    for (const double t : joins) {
        int knot, upper;
        curve->LocateU(t, 0, knot, upper);
        const bool seam = knot == curve->NbKnots();
        const int next = seam ? 1 : knot;
        const double after = curve->Knot(next);
        gp_Pnt corner;
        gp_Vec incoming, outgoing;
        curve->LocalD1(t, knot - 1, knot, corner, incoming);
        curve->LocalD1(after, next, next + 1, corner, outgoing);
        if (incoming.Magnitude() <= gp::Resolution() || outgoing.Magnitude() <= gp::Resolution())
            throw std::invalid_argument("Composite join has a singular tangent");
        if (incoming.Angle(outgoing) <= 1e-7) continue;
        const gp_Vec bisector = incoming.Normalized() + outgoing.Normalized();
        if (bisector.Magnitude() < 1e-7) throw std::invalid_argument("Composite curve doubles back at a join");
        const double left = std::min((t - curve->Knot(knot - 1)) / 4, kCurveTol / incoming.Magnitude());
        const double right = std::min((curve->Knot(next + 1) - after) / 4, kCurveTol / outgoing.Magnitude());
        curve->InsertKnot(t - left, degree, 0, false);
        curve->InsertKnot(after + right, degree, 0, false);
        curve->LocateU(t, 0, knot, upper);
        int centerPole = -degree;
        for (int i = 1; i <= knot; ++i) centerPole += curve->Multiplicity(i);
        const int leftPole = seam ? curve->NbPoles() - 1 : centerPole - 1;
        const int rightPole = seam ? 2 : centerPole + 1;
        const gp_Vec tangent = bisector.Normalized();
        const auto a = curve->Pole(leftPole), b = curve->Pole(rightPole);
        const auto leftPoint = curve->Pole(leftPole + 1), rightPoint = curve->Pole(rightPole - 1);
        const auto changedA = leftPoint.Translated(-tangent * leftPoint.Distance(a));
        const auto changedB = rightPoint.Translated(tangent * rightPoint.Distance(b));
        if (a.Distance(changedA) > kCurveTol || b.Distance(changedB) > kCurveTol)
            throw std::runtime_error("Could not smooth composite join within modeling tolerance");
        curve->SetPole(leftPole, changedA);
        curve->SetPole(rightPole, changedB);
    }
}

double projectionSpan(const BrepBody& a, const BrepBody& b) {
    BoundingBox3D bounds = a.boundingBox();
    bounds.expand(b.boundingBox());
    return std::max(1.0, bounds.diagonal() + 10 * kCurveTol);
}

TopoDS_Shape projectionSheet(const BrepBody& curve, const Vec3& direction, double span) {
    if (!finitePoint(direction) || direction.lengthSq() < 1e-24)
        throw std::invalid_argument("Projection direction must be finite and nonzero");
    const gp_Vec offset = toGpVec(direction.normalized() * span);
    gp_Trsf translate;
    translate.SetTranslation(-offset);
    const TopoDS_Shape start = BRepBuilderAPI_Transform(curveWire(curve), translate).Shape();
    BRepPrimAPI_MakePrism prism(start, offset * 2, true);
    if (!prism.IsDone() || !TopExp_Explorer(prism.Shape(), TopAbs_FACE).More())
        throw std::runtime_error("Curve and projection direction do not define a sheet");
    return prism.Shape();
}

std::string expressionNumber(double value) {
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    return std::string(buffer, result.ptr);
}

} // namespace

Result<std::vector<Vec3>> CurveSurfaceOps::samplePointsAlongCurve(const BrepBody& curveOrEdge, int pointCount) {
    return curveResult<std::vector<Vec3>>([&] {
        if (pointCount < 1) throw std::invalid_argument("Point count must be positive");
        const auto wire = curveWire(curveOrEdge);
        const auto edges = orderedEdges(wire);
        std::vector<double> ends;
        double total = 0;
        for (const auto& edge : edges) {
            total += GCPnts_AbscissaPoint::Length(BRepAdaptor_Curve(edge), Precision::Confusion());
            ends.push_back(total);
        }
        if (total <= Precision::Confusion()) throw std::invalid_argument("Curve has zero length");
        const int intervals = BRep_Tool::IsClosed(wire) ? pointCount : std::max(1, pointCount - 1);
        std::vector<Vec3> points;
        points.reserve(pointCount);
        for (int i = 0; i < pointCount; ++i) {
            const double station = total * (double(i) / intervals);
            const auto it = std::lower_bound(ends.begin(), ends.end(), station);
            const auto index = static_cast<std::size_t>(it - ends.begin());
            const double start = index ? ends[index - 1] : 0.0;
            BRepAdaptor_Curve curve(edges[index]);
            const double distance = edges[index].Orientation() == TopAbs_REVERSED
                                  ? *it - station : station - start;
            points.push_back(toVec3(curve.Value(parameterAtLength(curve, distance, *it - start))));
        }
        return points;
    });
}

Result<BrepBody> CurveSurfaceOps::makeLawCurve(
    const std::string& xtFormula, const std::string& ytFormula, const std::string& ztFormula,
    double tStart, double tEnd, int sampleCount, const ExpressionTable* baseExpressions,
    const CoordinateSystem& csys) {
    if (!std::isfinite(tStart) || !std::isfinite(tEnd) || tStart == tEnd || !validFrame(csys) ||
        sampleCount < 1 || sampleCount == std::numeric_limits<int>::max())
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid law curve interval, frame or sample count");
    ExpressionTable expressions = baseExpressions ? *baseExpressions : ExpressionTable{};
    std::vector<Vec3> points;
    points.reserve(static_cast<std::size_t>(sampleCount) + 1);
    for (int i = 0; i <= sampleCount; ++i) {
        const double fraction = double(i) / sampleCount;
        for (const auto& [name, value] : {std::pair{"t", std::lerp(tStart, tEnd, fraction)},
                                         std::pair{"xt_norm", fraction}}) {
            const auto set = expressions.setExpression(name, expressionNumber(value), ExpressionUnit::Unitless);
            if (!set.ok()) return Result<BrepBody>::failure(set.code, set.message);
        }
        Vec3 local;
        for (const auto& [formula, coordinate] : {std::pair{&xtFormula, &local.x},
                                                  std::pair{&ytFormula, &local.y},
                                                  std::pair{&ztFormula, &local.z}}) {
            const auto result = expressions.evaluateFormula(*formula);
            if (!result.ok()) return Result<BrepBody>::failure(result.code, result.message);
            *coordinate = *result.value;
        }
        const auto world = csys.toWorld3(local);
        if (!finitePoint(world))
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Law curve evaluated to a non-finite point");
        points.push_back(world);
    }
    return makeStudioSplineThroughPoints(points, (points.front() - points.back()).length() <= kCurveTol);
}

Result<BrepBody> CurveSurfaceOps::makeCombinedProjectionCurve(
    const BrepBody& wireA, const Vec3& dirA, const BrepBody& wireB, const Vec3& dirB) {
    return curveResult<BrepBody>([&] {
        const double sine = dirA.normalized().cross(dirB.normalized()).length();
        const double span = projectionSpan(wireA, wireB) / (sine > Precision::Angular() ? sine : 1.0);
        const auto a = projectionSheet(wireA, dirA, span);
        const auto b = projectionSheet(wireB, dirB, span);
        BRepAlgoAPI_Section section(a, b, false);
        section.SetNonDestructive(true);
        section.Approximation(true);
        section.Build();
        if (!section.IsDone()) throw std::runtime_error("Projection sheets could not be intersected");
        occ::handle<EdgeSequence> edges = new EdgeSequence;
        for (TopExp_Explorer ex(section.Shape(), TopAbs_EDGE); ex.More(); ex.Next())
            edges->Append(ex.Current());
        return BrepBody(joinEdges(edges, false));
    });
}

namespace {

BrepBody mapCylinderCurve(const BrepBody& input, const CoordinateSystem& frame, double radius, bool wrap) {
    if (!validFrame(frame) || !std::isfinite(radius) || radius <= kCurveTol)
        throw std::invalid_argument("Invalid cylinder frame or radius");
    const auto edges = orderedEdges(curveWire(input));
    std::vector<std::vector<Vec3>> samples;
    bool tangentPlane = true, xyPlane = true;
    for (const auto& edge : edges) {
        BRepAdaptor_Curve curve(edge);
        int n = 96;
        if (!wrap) {
            // Less than half a revolution between consecutive samples, even on long helices.
            const double needed = std::ceil(GCPnts_AbscissaPoint::Length(curve) / (radius * kPi / 2)) + 1;
            if (needed >= std::numeric_limits<int>::max()) throw std::invalid_argument("Cylinder curve too long");
            n = std::max(n, static_cast<int>(needed));
        }
        GCPnts_QuasiUniformAbscissa stations(curve, n);
        if (!stations.IsDone()) throw std::runtime_error("Failed to sample cylinder curve");
        auto& points = samples.emplace_back();
        for (int i = 1; i <= n; ++i) {
            const int index = edge.Orientation() == TopAbs_REVERSED ? n + 1 - i : i;
            const Vec3 p = frame.toLocal3(toVec3(curve.Value(stations.Parameter(index))));
            tangentPlane = tangentPlane && std::abs(p.x - radius) <= kCurveTol;
            xyPlane = xyPlane && std::abs(p.z) <= kCurveTol;
            points.push_back(p);
        }
    }
    if (wrap && !tangentPlane && !xyPlane)
        throw std::invalid_argument("Wrap input must lie in local XY or the tangent plane x = R");

    BRepBuilderAPI_MakeWire wire;
    occ::handle<Geom_CylindricalSurface> cylinder = new Geom_CylindricalSurface(toGpAx3(frame), radius);
    std::optional<double> previousAngle;
    for (const auto& points : samples) {
        if (wrap) {
            const int n = static_cast<int>(points.size());
            occ::handle<NCollection_HArray1<gp_Pnt2d>> flat = new NCollection_HArray1<gp_Pnt2d>(1, n);
            for (int i = 1; i <= n; ++i) {
                const Vec3& p = points[i - 1];
                flat->SetValue(i, tangentPlane ? gp_Pnt2d(p.y, p.z) : gp_Pnt2d(p.x, p.y));
            }
            const bool closed = flat->First().Distance(flat->Last()) <= kCurveTol;
            if (closed) flat->Resize(1, n - 1, true);
            Geom2dAPI_Interpolate fit(flat, closed, Precision::Confusion());
            fit.Perform();
            if (!fit.IsDone()) throw std::runtime_error("Failed to interpolate the cylinder pcurve");
            auto uv = fit.Curve();
            for (int i = 1; i <= uv->NbPoles(); ++i) {
                auto pole = uv->Pole(i);
                pole.SetX(pole.X() / radius);
                uv->SetPole(i, pole);
            }
            const auto edge = BRepBuilderAPI_MakeEdge(uv, cylinder).Edge();
            if (!BRepLib::BuildCurve3d(edge, kCurveTol, GeomAbs_C2))
                throw std::runtime_error("Failed to lift spline onto cylinder");
            wire.Add(edge);
        } else {
            std::vector<Vec3> developed;
            for (const auto& p : points) {
                if (std::abs(std::hypot(p.x, p.y) - radius) > 10 * kCurveTol)
                    throw std::invalid_argument("Unwrap input leaves the cylinder");
                double angle = std::atan2(p.y, p.x);
                if (previousAngle) angle = *previousAngle + std::remainder(angle - *previousAngle, 2 * kPi);
                previousAngle = angle;
                developed.push_back(frame.toWorld3({radius, radius * angle, p.z}));
            }
            auto flat = CurveSurfaceOps::makeStudioSplineThroughPoints(
                developed, (developed.front() - developed.back()).length() <= kCurveTol);
            if (!flat.ok()) throw std::runtime_error(flat.message);
            wire.Add(flat.value->edgeAt(1));
        }
        if (!wire.IsDone()) throw std::runtime_error("Mapped edges do not form a connected wire");
    }
    return BrepBody(wire.Wire());
}

} // namespace

Result<BrepBody> CurveSurfaceOps::wrapCurveOntoCylinder(
    const BrepBody& planarWireOrEdge, const CoordinateSystem& cylinderAxisFrame, double cylinderRadiusMm) {
    return curveResult<BrepBody>([&] { return mapCylinderCurve(planarWireOrEdge, cylinderAxisFrame, cylinderRadiusMm, true); });
}

Result<BrepBody> CurveSurfaceOps::unwrapCurveFromCylinder(
    const BrepBody& cylindricalWireOrEdge, const CoordinateSystem& cylinderAxisFrame, double cylinderRadiusMm) {
    return curveResult<BrepBody>([&] { return mapCylinderCurve(cylindricalWireOrEdge, cylinderAxisFrame, cylinderRadiusMm, false); });
}

Result<BrepBody> CurveSurfaceOps::makeCompositeCurve(const std::vector<BrepBody>& curvesOrEdges) {
    return curveResult<BrepBody>([&] {
        if (curvesOrEdges.empty()) throw std::invalid_argument("Composite curve requires at least one edge");
        occ::handle<EdgeSequence> edges = new EdgeSequence;
        for (const auto& body : curvesOrEdges)
            for (const auto& edge : orderedEdges(curveWire(body))) edges->Append(edge);
        auto curve = joinedSpline(TopoDS::Wire(joinEdges(edges, true)));
        GeomConvert::C0BSplineToC1BSplineCurve(curve, kCurveTol);
        smoothCompositeJoins(curve);
        if (!curve->IsG1(curve->FirstParameter(), curve->LastParameter(), 1e-5))
            throw std::runtime_error("Composite joins could not attain tangent continuity");
        return BrepBody(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(curve).Edge()).Wire());
    });
}

Result<std::vector<BrepBody>> CurveSurfaceOps::extractIsoparametricCurves(
    const BrepBody& body, int faceIndex, bool uDirection, int count) {
    return curveResult<std::vector<BrepBody>>([&] {
        if (count < 1) throw std::invalid_argument("Isoparametric curve count must be positive");
        const auto& face = selectedFace(body, faceIndex);
        double u0, u1, v0, v1;
        auto surface = BRep_Tool::Surface(face);
        safeFaceUVBounds(face, surface, u0, u1, v0, v1);
        std::vector<BrepBody> curves;
        for (int i = 0; i < count; ++i) {
            const double fraction = (i + 1.0) / (count + 1.0);
            const auto iso = uDirection ? surface->UIso(std::lerp(u0, u1, fraction))
                                        : surface->VIso(std::lerp(v0, v1, fraction));
            const auto edge = BRepBuilderAPI_MakeEdge(iso, uDirection ? v0 : u0, uDirection ? v1 : u1).Edge();
            BRepAlgoAPI_Common clip;
            ShapeList args, tools;
            args.Append(edge);
            tools.Append(face);
            clip.SetArguments(args);
            clip.SetTools(tools);
            clip.SetNonDestructive(true);
            clip.Build();
            if (!clip.IsDone()) throw std::runtime_error("Failed to clip isoparametric curve to face trims");
            for (TopExp_Explorer ex(clip.Shape(), TopAbs_EDGE); ex.More(); ex.Next())
                curves.emplace_back(ex.Current());
        }
        return curves;
    });
}

namespace {

struct MeshRail {
    occ::handle<Geom_BSplineCurve> curve;
    TopoDS_Edge edge;
    std::vector<double> crossings; // In the order of the opposite family of rails.

    Vec3 point(int cell, double fraction) const {
        return toVec3(curve->Value(std::lerp(crossings[cell], crossings[cell + 1], fraction)));
    }

    TopoDS_Edge betweenCrossings(bool reverse) const {
        const double first = crossings.front(), last = crossings.back();
        auto bounded = BRepBuilderAPI_MakeEdge(curve, std::min(first, last), std::max(first, last)).Edge();
        if ((last < first) != reverse) bounded.Reverse();
        return bounded;
    }
};

std::vector<MeshRail> meshRails(const std::vector<BrepBody>& inputs) {
    if (inputs.size() < 2) throw std::invalid_argument("A mesh requires two or more curves in each direction");
    std::vector<MeshRail> rails;
    for (const auto& input : inputs) {
        auto curve = joinedSpline(curveWire(input));
        rails.push_back({curve, BRepBuilderAPI_MakeEdge(curve).Edge(), {}});
    }
    return rails;
}

void recordCrossing(MeshRail& u, MeshRail& v) {
    constexpr double tolerance = 10 * kCurveTol;
    IntTools_EdgeEdge intersector(u.edge, v.edge);
    intersector.SetFuzzyValue(tolerance);
    intersector.Perform();
    if (intersector.IsDone() && intersector.CommonParts().Length() == 1) {
        const auto& part = intersector.CommonParts().First();
        if (part.Type() == TopAbs_VERTEX) {
            const bool sameOrder = part.Edge1().IsSame(u.edge);
            const double a = sameOrder ? part.VertexParameter1() : part.VertexParameter2();
            const double b = sameOrder ? part.VertexParameter2() : part.VertexParameter1();
            if (u.curve->Value(a).Distance(v.curve->Value(b)) <= tolerance) {
                u.crossings.push_back(a);
                v.crossings.push_back(b);
                return;
            }
        }
    }
    if (intersector.IsDone() && intersector.CommonParts().Length() > 1)
        throw std::invalid_argument("A pair of mesh rails crosses more than once");

    // Toleranced endpoint contacts can be reported as vertex/edge distances instead.
    BRepExtrema_DistShapeShape distance(u.edge, v.edge);
    if (!distance.IsDone() || distance.NbSolution() != 1 || distance.Value() > tolerance)
        throw std::invalid_argument("Each U rail must cross each V rail once");
    auto endpoint = [](const MeshRail& rail, const gp_Pnt& p) {
        return p.SquareDistance(rail.curve->StartPoint()) < p.SquareDistance(rail.curve->EndPoint())
               ? rail.curve->FirstParameter() : rail.curve->LastParameter();
    };
    double a = endpoint(u, distance.PointOnShape1(1));
    double b = endpoint(v, distance.PointOnShape2(1));
    if (distance.SupportTypeShape1(1) == BRepExtrema_IsOnEdge) distance.ParOnEdgeS1(1, a);
    if (distance.SupportTypeShape2(1) == BRepExtrema_IsOnEdge) distance.ParOnEdgeS2(1, b);
    u.crossings.push_back(a);
    v.crossings.push_back(b);
}

bool checkMeshStations(const std::vector<MeshRail>& rails) {
    bool extends = false;
    for (const auto& rail : rails) {
        const auto& stations = rail.crossings;
        const bool increasing = stations.back() > stations.front();
        for (std::size_t i = 1; i < stations.size(); ++i) {
            if (increasing ? stations[i] <= stations[i - 1] : stations[i] >= stations[i - 1])
                throw std::invalid_argument("Mesh intersections must occur in grid order");
        }
        const double first = std::min(stations.front(), stations.back());
        const double last = std::max(stations.front(), stations.back());
        extends |= rail.curve->Value(first).Distance(rail.curve->StartPoint()) > kCurveTol ||
                   rail.curve->Value(last).Distance(rail.curve->EndPoint()) > kCurveTol;
    }
    return extends;
}

TopoDS_Face fillMesh(const std::vector<MeshRail>& u, const std::vector<MeshRail>& v,
                     const TopoDS_Face* start, const TopoDS_Face* end, const TopoDS_Face& initial = {}) {
    BRepOffsetAPI_MakeFilling plate(3, 20, 3, false, 1e-6, 1e-5, 0.001, 0.1, 8, 24);
    if (!initial.IsNull()) plate.LoadInitSurface(initial);
    auto boundary = [&](const MeshRail& rail, bool reverse, const TopoDS_Face* support) {
        TopoDS_Edge edge = rail.betweenCrossings(reverse);
        if (support) {
            ShapeFix_Edge fix;
            fix.FixAddPCurve(edge, *support, false, kCurveTol);
            double first, last;
            auto pc = BRep_Tool::CurveOnSurface(edge, *support, first, last);
            if (pc.IsNull()) throw std::invalid_argument("Mesh boundary has no pcurve on tangent support");
            auto supportSurface = BRep_Tool::Surface(*support);
            BRepAdaptor_Curve boundaryCurve(edge);
            for (int i = 0; i <= 16; ++i) {
                const double t = std::lerp(first, last, i / 16.0);
                const auto uv = pc->Value(t);
                if (boundaryCurve.Value(t).Distance(supportSurface->Value(uv.X(), uv.Y())) > 1e-4)
                    throw std::invalid_argument("Mesh boundary leaves its tangent support");
            }
            plate.Add(edge, *support, GeomAbs_G1, true);
        } else {
            plate.Add(edge, GeomAbs_C0, true);
        }
    };
    boundary(u.front(), false, start);
    boundary(v.back(), false, nullptr);
    boundary(u.back(), true, end);
    boundary(v.front(), true, nullptr);
    for (const auto* family : {&u, &v})
        for (std::size_t i = 1; i + 1 < family->size(); ++i)
            plate.Add((*family)[i].betweenCrossings(false), GeomAbs_C0, false);
    plate.Build();
    if (!plate.IsDone() || plate.G0Error() > 1e-4 || ((start || end) && plate.G1Error() > 0.01))
        return {};
    auto result = TopoDS::Face(plate.Shape());
    return BRepCheck_Analyzer(result).IsValid() ? result : TopoDS_Face{};
}

Vec3 blend(const Vec3& a, const Vec3& b, double t) { return a * (1.0 - t) + b * t; }

TopoDS_Face gordonMesh(const std::vector<MeshRail>& u, const std::vector<MeshRail>& v) {
    // Piecewise linear cardinal blending functions. The stations on each rail are its
    // actual intersections, so nonuniform grids and overhanging ends use the same patch.
    constexpr int subdivisions = 12;
    const int nu = static_cast<int>(v.size() - 1) * subdivisions;
    const int nv = static_cast<int>(u.size() - 1) * subdivisions;
    NCollection_Array2<gp_Pnt> grid(1, nu + 1, 1, nv + 1);
    for (int i = 0; i <= nu; ++i) {
        const int col = std::min(i, nu - 1) / subdivisions;
        const double s = double(i - col * subdivisions) / subdivisions;
        for (int j = 0; j <= nv; ++j) {
            const int row = std::min(j, nv - 1) / subdivisions;
            const double t = double(j - row * subdivisions) / subdivisions;
            const auto& bottom = u[row];
            const auto& top = u[row + 1];
            const Vec3 alongU = blend(bottom.point(col, s), top.point(col, s), t);
            const Vec3 alongV = blend(v[col].point(row, t), v[col + 1].point(row, t), s);
            const Vec3 bilinear = blend(blend(bottom.point(col, 0), bottom.point(col, 1), s),
                                        blend(top.point(col, 0), top.point(col, 1), s), t);
            grid.SetValue(i + 1, j + 1, toGpPnt(alongU + alongV - bilinear));
        }
    }
    GeomAPI_PointsToBSplineSurface fit;
    fit.Interpolate(grid, Approx_IsoParametric);
    if (!fit.IsDone()) throw std::runtime_error("Gordon mesh interpolation failed");
    return BRepBuilderAPI_MakeFace(fit.Surface(), kCurveTol).Face();
}

struct BridgeBoundary {
    TopoDS_Edge edge;
    occ::handle<Geom_Surface> surface;
    occ::handle<Geom2d_Curve> pcurve;
    double length;

    BridgeBoundary(const BrepBody& body, int faceIndex, int edgeIndex) {
        const auto& face = selectedFace(body, faceIndex);
        if (edgeIndex < 1 || edgeIndex > body.edgeCount())
            throw std::invalid_argument("Bridge edge index is outside the body");
        // Forward face orientation makes outward co-normal independent of shell orientation.
        const auto orientedFace = TopoDS::Face(face.Oriented(TopAbs_FORWARD));
        for (TopExp_Explorer ex(orientedFace, TopAbs_EDGE); ex.More(); ex.Next()) {
            if (ex.Current().IsSame(body.edgeAt(edgeIndex))) {
                edge = TopoDS::Edge(ex.Current());
                break;
            }
        }
        if (edge.IsNull() || BRep_Tool::Degenerated(edge))
            throw std::invalid_argument("Bridge edge must be a regular boundary of the selected face");
        double first, last;
        surface = BRep_Tool::Surface(orientedFace);
        pcurve = BRep_Tool::CurveOnSurface(edge, orientedFace, first, last);
        if (pcurve.IsNull()) throw std::invalid_argument("Bridge boundary has no pcurve on the selected face");
        length = GCPnts_AbscissaPoint::Length(BRepAdaptor_Curve(edge), Precision::Confusion());
        if (length <= kCurveTol) throw std::invalid_argument("Bridge boundary is too short");
    }

    std::pair<Vec3, Vec3> station(double fraction) const {
        BRepAdaptor_Curve curve(edge);
        const double t = parameterAtLength(curve, fraction * length, length);
        const auto uv = pcurve->Value(t);
        gp_Pnt p;
        gp_Vec du, dv, tangent;
        surface->D1(uv.X(), uv.Y(), p, du, dv);
        curve.D1(t, p, tangent);
        gp_Vec outward = tangent.Crossed(du.Crossed(dv));
        if (outward.SquareMagnitude() <= gp::Resolution())
            throw std::invalid_argument("Bridge boundary has a singular tangent plane");
        if (edge.Orientation() == TopAbs_REVERSED) outward.Reverse();
        return {toVec3(p), toVec3(outward.Normalized())};
    }
};

} // namespace

Result<BrepBody> CurveSurfaceOps::makeThroughCurveMesh(
    const std::vector<BrepBody>& primaryUCurves, const std::vector<BrepBody>& crossVCurves,
    const BrepBody* startTangentSupportFace, const BrepBody* endTangentSupportFace) {
    return curveResult<BrepBody>([&] {
        const auto* start = startTangentSupportFace ? &selectedFace(*startTangentSupportFace, 1) : nullptr;
        const auto* end = endTangentSupportFace ? &selectedFace(*endTangentSupportFace, 1) : nullptr;
        auto u = meshRails(primaryUCurves);
        auto v = meshRails(crossVCurves);
        for (auto& primary : u)
            for (auto& cross : v) recordCrossing(primary, cross);
        const bool uOverhangs = checkMeshStations(u);
        const bool vOverhangs = checkMeshStations(v);
        if (!uOverhangs && !vOverhangs) {
            try {
                auto face = fillMesh(u, v, start, end);
                if (!face.IsNull()) return BrepBody(face);
            } catch (const Standard_Failure&) {
                // A closed but highly twisted boundary may need a network-derived initial surface.
            }
        }
        auto face = gordonMesh(u, v);
        if (start || end) {
            face = fillMesh(u, v, start, end, face);
            if (face.IsNull()) throw std::runtime_error("Mesh could not meet the boundary tangency constraints");
        }
        return BrepBody(face);
    });
}

Result<BrepBody> CurveSurfaceOps::makeBridgeSurface(
    const BrepBody& bodyA, int faceIndexA, int edgeIndexA,
    const BrepBody& bodyB, int faceIndexB, int edgeIndexB, double tangentMagnitude) {
    return curveResult<BrepBody>([&] {
        if (!std::isfinite(tangentMagnitude) || tangentMagnitude <= 0)
            throw std::invalid_argument("Bridge tangent magnitude must be positive");
        const BridgeBoundary a(bodyA, faceIndexA, edgeIndexA), b(bodyB, faceIndexB, edgeIndexB);
        double forward = 0, reversed = 0;
        for (int i = 0; i <= 4; ++i) {
            const double f = i / 4.0;
            const auto p = a.station(f).first;
            forward += (p - b.station(f).first).lengthSq();
            reversed += (p - b.station(1 - f).first).lengthSq();
        }
        BRepOffsetAPI_ThruSections loft(false, false, kCurveTol);
        loft.CheckCompatibility(false); // Preserve the correspondence of the four Hermite poles.
        loft.SetParType(Approx_IsoParametric);
        loft.SetMutableInput(false);
        for (int i = 0; i < 25; ++i) {
            const double fraction = i / 24.0;
            auto [pa, da] = a.station(fraction);
            auto [pb, db] = b.station(reversed < forward ? 1 - fraction : fraction);
            const Vec3 chord = pb - pa;
            const double handle = chord.length() * tangentMagnitude / 3;
            if (chord.length() <= kCurveTol) {
                if (i != 0 && i != 24) throw std::invalid_argument("Bridge boundaries intersect inside the span");
                TopoDS_Vertex tip;
                BRep_Builder().MakeVertex(tip, toGpPnt(pa), kCurveTol);
                loft.AddVertex(tip);
                continue;
            }
            if (da.dot(chord) < 0) da = -da;
            if (db.dot(-chord) < 0) db = -db;
            NCollection_Array1<gp_Pnt> poles(1, 4);
            poles.SetValue(1, toGpPnt(pa));
            poles.SetValue(2, toGpPnt(pa + da * handle));
            poles.SetValue(3, toGpPnt(pb + db * handle));
            poles.SetValue(4, toGpPnt(pb));
            occ::handle<Geom_BezierCurve> section = new Geom_BezierCurve(poles);
            loft.AddWire(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(section).Edge()).Wire());
        }
        loft.Build();
        if (!loft.IsDone() || !BRepCheck_Analyzer(loft.Shape()).IsValid())
            throw std::runtime_error("Failed to loft bridge sections");
        return BrepBody(loft.Shape());
    });
}

namespace {

using ShapeAncestors = NCollection_IndexedDataMap<TopoDS_Shape, ShapeList, TopTools_ShapeMapHasher>;

TopoDS_Shape trimRegion(BRepAlgoAPI_Splitter& splitter, const TopoDS_Shape& tool, bool keepFirst) {
    // Flood across shared edges except the edges imprinted by the cutter. A region may
    // contain many original faces when a cutter traverses a sewn sheet.
    ShapeIndexedMap cuts;
    for (const auto& edge : splitter.SectionEdges()) cuts.Add(edge);
    for (TopExp_Explorer ex(tool, TopAbs_EDGE); ex.More(); ex.Next()) {
        cuts.Add(ex.Current());
        for (const auto& image : splitter.Modified(ex.Current()))
            if (image.ShapeType() == TopAbs_EDGE) cuts.Add(image);
    }
    ShapeIndexedMap faces, visited;
    TopExp::MapShapes(splitter.Shape(), TopAbs_FACE, faces);
    ShapeAncestors owners;
    TopExp::MapShapesAndUniqueAncestors(splitter.Shape(), TopAbs_EDGE, TopAbs_FACE, owners);
    std::vector<ShapeList> regions;
    for (const auto& seed : faces) {
        if (visited.Contains(seed)) continue;
        ShapeList region;
        region.Append(seed);
        visited.Add(seed);
        bool bordersCut = false;
        for (ShapeList::Iterator it(region); it.More(); it.Next()) {
            for (TopExp_Explorer ex(it.Value(), TopAbs_EDGE); ex.More(); ex.Next()) {
                const auto& neighbors = owners.FindFromKey(ex.Current());
                if (cuts.Contains(ex.Current())) {
                    bordersCut |= neighbors.Extent() > 1;
                    continue;
                }
                for (const auto& neighbor : neighbors) {
                    if (!visited.Contains(neighbor)) {
                        visited.Add(neighbor);
                        region.Append(neighbor);
                    }
                }
            }
        }
        if (bordersCut) regions.push_back(std::move(region));
    }
    if (regions.size() < 2) throw std::invalid_argument("Trimming tool does not divide the sheet into regions");
    const auto& selected = regions[keepFirst ? 0 : 1];
    if (selected.Extent() == 1) return selected.First();
    TopoDS_Shell shell;
    BRep_Builder builder;
    builder.MakeShell(shell);
    for (const auto& face : selected) builder.Add(shell, face);
    return shell;
}

} // namespace

Result<BrepBody> CurveSurfaceOps::trimSheetByTool(
    const BrepBody& targetSheet, const BrepBody& trimmingCurveOrSheet,
    const Vec3& projectionDir, bool keepFirstRegion) {
    return curveResult<BrepBody>([&] {
        if (targetSheet.isNull() || targetSheet.faceCount() == 0 || targetSheet.solidCount() ||
            trimmingCurveOrSheet.isNull())
            throw std::invalid_argument("Trim requires a target sheet and a trimming curve or sheet");
        const auto cutter = trimmingCurveOrSheet.faceCount() ? trimmingCurveOrSheet.shape()
                            : projectionSheet(trimmingCurveOrSheet, projectionDir,
                                              projectionSpan(targetSheet, trimmingCurveOrSheet));
        ShapeList args, tools;
        args.Append(targetSheet.shape());
        tools.Append(cutter);
        BRepAlgoAPI_Splitter split;
        split.SetArguments(args);
        split.SetTools(tools);
        split.SetNonDestructive(true);
        split.SetFuzzyValue(kCurveTol);
        split.Build();
        if (!split.IsDone()) throw std::runtime_error("Failed to split the target sheet");
        return BrepBody(trimRegion(split, cutter, keepFirstRegion));
    });
}

Result<BrepBody> CurveSurfaceOps::untrimSheet(const BrepBody& sheetOrBody, int faceIndex) {
    return curveResult<BrepBody>([&] {
        const auto& face = selectedFace(sheetOrBody, faceIndex);
        auto surface = BRep_Tool::Surface(face);
        while (auto trimmed = occ::handle<Geom_RectangularTrimmedSurface>::DownCast(surface))
            surface = trimmed->BasisSurface();
        TopoDS_Face restored;
        if (!occ::handle<Geom_BoundedSurface>::DownCast(surface).IsNull()) {
            restored = BRepBuilderAPI_MakeFace(surface, kCurveTol).Face();
        } else {
            double u0, u1, v0, v1, naturalU0, naturalU1, naturalV0, naturalV1;
            safeFaceUVBounds(face, BRep_Tool::Surface(face), u0, u1, v0, v1);
            surface->Bounds(naturalU0, naturalU1, naturalV0, naturalV1);
            auto expand = [](double& first, double& last, double low, double high) {
                if (!Precision::IsInfinite(low) && !Precision::IsInfinite(high)) {
                    first = low;
                    last = high;
                } else {
                    const double margin = 0.25 * (last - first);
                    first = std::max(first - margin, low);
                    last = std::min(last + margin, high);
                }
            };
            expand(u0, u1, naturalU0, naturalU1);
            expand(v0, v1, naturalV0, naturalV1);
            restored = BRepBuilderAPI_MakeFace(surface, u0, u1, v0, v1, kCurveTol).Face();
        }
        restored.Orientation(face.Orientation());
        return BrepBody(restored);
    });
}

Result<std::vector<BrepBody>> CurveSurfaceOps::unsewIntoSheets(
    const BrepBody& body, const std::vector<int>& selectedFaceIndices) {
    return curveResult<std::vector<BrepBody>>([&] {
        if (body.isNull() || !body.faceCount()) throw std::invalid_argument("Unsew requires at least one face");
        ShapeIndexedMap selected;
        if (selectedFaceIndices.empty()) {
            TopExp::MapShapes(body.shape(), TopAbs_FACE, selected);
        } else {
            for (int index : selectedFaceIndices) selected.Add(selectedFace(body, index));
        }
        std::vector<BrepBody> sheets;
        for (const auto& face : selected) sheets.emplace_back(BRepBuilderAPI_Copy(face).Shape());
        return sheets;
    });
}

namespace {

// A line or open profile need not bound a plane. Transport it in frames anchored
// to both rails, using their separation as the width at each arc-length station.
BrepBody sweepOpenSection(const TopoDS_Wire& profile, const TopoDS_Wire& spine, const TopoDS_Wire& auxiliary) {
    BRepAdaptor_Curve a(BRepBuilderAPI_MakeEdge(joinedSpline(spine)).Edge());
    BRepAdaptor_Curve b(BRepBuilderAPI_MakeEdge(joinedSpline(auxiliary)).Edge());
    const double lengthA = GCPnts_AbscissaPoint::Length(a), lengthB = GCPnts_AbscissaPoint::Length(b);
    if (std::min(lengthA, lengthB) <= kCurveTol) throw std::invalid_argument("Sweep guide has zero length");
    BRepExtrema_DistShapeShape placement(profile, a.Edge());
    if (!placement.IsDone() || placement.NbSolution() == 0)
        throw std::invalid_argument("Could not locate section on primary guide");
    double reference = 0;
    if (placement.SupportTypeShape2(1) == BRepExtrema_IsOnEdge) {
        double parameter;
        placement.ParOnEdgeS2(1, parameter);
        reference = GCPnts_AbscissaPoint::Length(a, a.FirstParameter(), parameter) / lengthA;
    } else if (placement.PointOnShape2(1).Distance(a.Value(a.FirstParameter())) > kCurveTol) {
        reference = 1;
    }
    auto frameAt = [&](double fraction) {
        gp_Pnt pa;
        gp_Vec da;
        a.D1(parameterAtLength(a, fraction * lengthA, lengthA), pa, da);
        const gp_Pnt pb = b.Value(parameterAtLength(b, fraction * lengthB, lengthB));
        const gp_Vec across(pa, pb);
        const gp_Vec normal = across.Crossed(da.Crossed(across));
        if (across.Magnitude() <= kCurveTol || normal.Magnitude() <= gp::Resolution())
            throw std::invalid_argument("Sweep rails do not define a section frame");
        return std::pair{gp_Ax3(pa, gp_Dir(normal), gp_Dir(across)), across.Magnitude()};
    };
    const auto [base, baseWidth] = frameAt(reference);
    BRepOffsetAPI_ThruSections loft(false, false, kCurveTol);
    loft.CheckCompatibility(false);
    loft.SetMutableInput(false);
    loft.SetParType(Approx_IsoParametric);
    constexpr int intervals = 64;
    for (int i = 0; i <= intervals; ++i) {
        const auto [frame, width] = frameAt(i / double(intervals));
        gp_Trsf scale, move;
        scale.SetScale(base.Location(), width / baseWidth);
        move.SetDisplacement(base, frame);
        auto station = BRepBuilderAPI_Transform(profile, move * scale, true).Shape();
        loft.AddWire(TopoDS::Wire(station));
    }
    loft.Build();
    if (!loft.IsDone() || !BRepCheck_Analyzer(loft.Shape()).IsValid())
        throw std::runtime_error("Open section sweep could not follow both guides");
    return BrepBody(loft.Shape());
}

} // namespace

Result<BrepBody> CurveSurfaceOps::makeMultiGuideSweep(
    const BrepBody& sectionWire, const BrepBody& guideWire1, const BrepBody* guideWire2, bool makeSolid) {
    return curveResult<BrepBody>([&] {
        const auto profile = curveWire(sectionWire);
        const auto spine = curveWire(guideWire1);
        if (makeSolid && !BRep_Tool::IsClosed(profile))
            throw std::invalid_argument("Solid sweep requires a closed section");
        BRepOffsetAPI_MakePipeShell sweep(spine);
        if (guideWire2) {
            auto auxiliary = curveWire(*guideWire2);
            TopoDS_Vertex a0, a1, b0, b1;
            TopExp::Vertices(spine, a0, a1);
            TopExp::Vertices(auxiliary, b0, b1);
            if (a0.IsNull() || a1.IsNull() || b0.IsNull() || b1.IsNull())
                throw std::invalid_argument("Sweep guides must be traversable wires");
            const auto p0 = BRep_Tool::Pnt(a0), p1 = BRep_Tool::Pnt(a1);
            const auto q0 = BRep_Tool::Pnt(b0), q1 = BRep_Tool::Pnt(b1);
            if (p0.Distance(q1) + p1.Distance(q0) < p0.Distance(q0) + p1.Distance(q1))
                auxiliary.Reverse();
            if (!BRep_Tool::IsClosed(profile)) return sweepOpenSection(profile, spine, auxiliary);
            sweep.SetMode(auxiliary, true, BRepFill_ContactOnBorder);
        } else {
            sweep.SetMode(false); // Corrected Frenet frame.
        }
        sweep.Add(profile);
        sweep.Build();
        if (!sweep.IsDone() || (makeSolid && !sweep.MakeSolid()))
            throw std::runtime_error("Failed to sweep the section along the guide rails");
        if (!BRepCheck_Analyzer(sweep.Shape()).IsValid())
            throw std::runtime_error("Guide sweep produced invalid topology");
        return BrepBody(sweep.Shape());
    });
}

namespace {

template<class BuildEdge>
TopoDS_Face mapTrimWires(const TopoDS_Face& original, const occ::handle<Geom_BSplineSurface>& surface,
                         BuildEdge buildEdge) {
    BRep_Builder builder;
    TopoDS_Face face;
    builder.MakeFace(face, surface, BRep_Tool::Tolerance(original));
    builder.NaturalRestriction(face, BRep_Tool::NaturalRestriction(original));
    NCollection_IndexedDataMap<TopoDS_Shape, TopoDS_Edge, TopTools_ShapeMapHasher> edges;
    for (TopoDS_Iterator w(original); w.More(); w.Next()) {
        if (w.Value().ShapeType() != TopAbs_WIRE) throw std::invalid_argument("Unsupported face trim topology");
        TopoDS_Wire wire;
        builder.MakeWire(wire);
        for (TopoDS_Iterator e(w.Value().Oriented(TopAbs_FORWARD)); e.More(); e.Next()) {
            const auto source = TopoDS::Edge(e.Value());
            if (!edges.Contains(source))
                edges.Add(source, buildEdge(TopoDS::Edge(source.Oriented(TopAbs_FORWARD)), face));
            builder.Add(wire, edges.FindFromKey(source).Oriented(source.Orientation()));
        }
        wire.Closed(w.Value().Closed());
        builder.Add(face, wire.Oriented(w.Value().Orientation()));
    }
    return face;
}

bool trimEndpointsMatch(const TopoDS_Face& trims, const occ::handle<Geom_BSplineSurface>& surface) {
    for (TopExp_Explorer it(trims, TopAbs_EDGE); it.More(); it.Next()) {
        const auto edge = TopoDS::Edge(it.Current());
        double first, last;
        auto pc = BRep_Tool::CurveOnSurface(edge, trims, first, last);
        if (pc.IsNull()) return false;
        auto matches = [&](double parameter, const TopoDS_Vertex& vertex) {
            if (vertex.IsNull()) return false;
            const auto uv = pc->Value(parameter);
            const double tol = std::max({kCurveTol, BRep_Tool::Tolerance(edge), BRep_Tool::Tolerance(vertex)});
            return surface->Value(uv.X(), uv.Y()).Distance(BRep_Tool::Pnt(vertex)) <= tol;
        };
        if (!matches(first, TopExp::FirstVertex(edge)) || !matches(last, TopExp::LastVertex(edge))) return false;
    }
    return true;
}

TopoDS_Face projectTrimWires(const TopoDS_Face& original, const occ::handle<Geom_BSplineSurface>& surface) {
    constexpr double tol = std::max(kCurveTol, 1e-3);
    BRep_Builder builder;
    NCollection_IndexedDataMap<TopoDS_Shape, TopoDS_Vertex, TopTools_ShapeMapHasher> vertices;
    return mapTrimWires(original, surface, [&](const TopoDS_Edge& source, const TopoDS_Face& face) {
        TopoDS_Edge edge;
        builder.MakeEdge(edge);
        for (TopoDS_Iterator v(source); v.More(); v.Next()) {
            const auto vertex = TopoDS::Vertex(v.Value());
            if (!vertices.Contains(vertex)) {
                TopoDS_Vertex copy;
                builder.MakeVertex(copy, BRep_Tool::Pnt(vertex), std::max(tol, BRep_Tool::Tolerance(vertex)));
                vertices.Add(vertex, copy);
            }
            builder.Add(edge, vertices.FindFromKey(vertex).Oriented(vertex.Orientation()));
        }
        double first, last;
        if (BRep_Tool::Degenerated(source)) {
            // A collapsed edge has only a pcurve. Its pole is checked on the new surface below.
            auto pc = BRep_Tool::CurveOnSurface(source, original, first, last);
            if (pc.IsNull()) throw std::runtime_error("Missing degenerate trimming pcurve");
            builder.UpdateEdge(edge, pc, face, tol);
            builder.Range(edge, face, first, last);
            builder.Degenerated(edge, true);
        } else {
            const auto curve = BRep_Tool::Curve(source, first, last);
            if (curve.IsNull()) throw std::runtime_error("Missing 3D trimming curve");
            builder.UpdateEdge(edge, curve, std::max(tol, BRep_Tool::Tolerance(source)));
            builder.Range(edge, first, last);
            ShapeFix_Edge().FixAddPCurve(edge, face, BRep_Tool::IsClosed(source, original), tol);
            if (BRep_Tool::CurveOnSurface(edge, face, first, last).IsNull())
                throw std::runtime_error("Cannot project trimming edge onto NURBS surface");
            builder.SameParameter(edge, false);
            BRepLib::SameParameter(edge, tol);
        }
        return edge;
    });
}

occ::handle<Geom_BSplineSurface> approximateSurface(const occ::handle<Adaptor3d_Surface>& bounded) {
    try {
        GeomConvert_ApproxSurface low(bounded, 1e-3, GeomAbs_C2, GeomAbs_C2, 5, 5, 4, 1);
        if (low.IsDone() && low.HasResult() && low.MaxError() <= 2e-3) return low.Surface();
    } catch (const Standard_Failure&) {
        // Retry surfaces that cannot supply C2 derivatives with the C1 fit.
    }
    GeomConvert_ApproxSurface high(bounded, 1e-3, GeomAbs_C1, GeomAbs_C1, 8, 8, 16, 1);
    return high.HasResult() ? high.Surface() : occ::handle<Geom_BSplineSurface>{};
}

bool supportsNurbsConvert(occ::handle<Geom_Surface> surf) {
    while (!surf.IsNull()) {
        if (auto trimmed = occ::handle<Geom_RectangularTrimmedSurface>::DownCast(surf)) {
            surf = trimmed->BasisSurface();
        } else if (auto offset = occ::handle<Geom_OffsetSurface>::DownCast(surf)) {
            surf = offset->BasisSurface();
        } else {
            return surf->IsKind(STANDARD_TYPE(Geom_ElementarySurface)) ||
                   surf->IsKind(STANDARD_TYPE(Geom_SweptSurface)) ||
                   surf->IsKind(STANDARD_TYPE(Geom_BezierSurface)) ||
                   surf->IsKind(STANDARD_TYPE(Geom_BSplineSurface));
        }
    }
    return false;
}

struct NurbsFace {
    TopoDS_Face trims;
    occ::handle<Geom_BSplineSurface> surface;

    explicit NurbsFace(const TopoDS_Face& original) {
        auto forward = TopoDS::Face(original.Oriented(TopAbs_FORWARD));
        const auto geometry = BRep_Tool::Surface(forward);
        if (geometry.IsNull()) throw std::runtime_error("Face has no supporting surface");
        trims = forward;
        surface = occ::handle<Geom_BSplineSurface>::DownCast(geometry);
        if (surface.IsNull() && supportsNurbsConvert(geometry) && prepareFacePCurves(forward)) {
            try {
                BRepBuilderAPI_NurbsConvert convert(forward, true);
                if (convert.IsDone() && !convert.Shape().IsNull() && convert.Shape().ShapeType() == TopAbs_FACE) {
                    trims = TopoDS::Face(convert.Shape());
                    surface = occ::handle<Geom_BSplineSurface>::DownCast(BRep_Tool::Surface(trims));
                }
            } catch (const Standard_Failure&) {
                // Some OCCT surfaces do not implement the continuity queries used by NurbsConvert.
            }
        }
        bool approximated = false;
        if (surface.IsNull()) {
            trims = forward;
            TopLoc_Location location;
            const auto& local = BRep_Tool::Surface(forward, location);
            double u0, u1, v0, v1;
            safeFaceUVBounds(forward, local, u0, u1, v0, v1);
            occ::handle<Geom_RectangularTrimmedSurface> trimmed;
            try {
                trimmed = new Geom_RectangularTrimmedSurface(geometry, u0, u1, v0, v1);
                surface = GeomConvert::SurfaceToBSplineSurface(trimmed);
            } catch (const Standard_Failure&) {
                // GeomPlate_Surface copies can lose their bounds during rectangular trimming.
            }
            if (surface.IsNull()) {
                occ::handle<Adaptor3d_Surface> bounded = trimmed.IsNull()
                    ? new GeomAdaptor_Surface(local, u0, u1, v0, v1)
                    : new GeomAdaptor_Surface(trimmed);
                surface = approximateSurface(bounded);
                if (!surface.IsNull() && trimmed.IsNull() && !location.IsIdentity())
                    surface->Transform(location.Transformation());
                approximated = true;
            }
        }
        if (surface.IsNull()) throw std::runtime_error("Cannot convert face geometry to NURBS surface");
        if (!TopExp_Explorer(forward, TopAbs_WIRE).More()) {
            trims = BRepBuilderAPI_MakeFace(surface, kCurveTol).Face();
        } else if (approximated || !trimEndpointsMatch(trims, surface)) {
            trims = projectTrimWires(forward, surface);
            if (!trimEndpointsMatch(trims, surface))
                throw std::runtime_error("Projected trim endpoints do not match the NURBS surface");
        }
    }
};

TopoDS_Face rebuildTrims(const TopoDS_Face& original, const occ::handle<Geom_BSplineSurface>& surface) {
    BRep_Builder builder;
    NCollection_IndexedDataMap<TopoDS_Shape, TopoDS_Vertex, TopTools_ShapeMapHasher> vertices;

    auto vertexAt = [&](const TopoDS_Vertex& originalVertex, const gp_Pnt2d& uv) {
        const gp_Pnt point = surface->Value(uv.X(), uv.Y());
        const double tolerance = std::max(kCurveTol, BRep_Tool::Tolerance(originalVertex));
        if (vertices.Contains(originalVertex)) {
            const auto vertex = vertices.FindFromKey(originalVertex);
            if (point.Distance(BRep_Tool::Pnt(vertex)) > tolerance)
                throw std::invalid_argument("Pole edit separates a shared trim vertex");
            return vertex;
        }
        TopoDS_Vertex vertex;
        builder.MakeVertex(vertex, point, tolerance);
        vertices.Add(originalVertex, vertex);
        return vertex;
    };

    auto edgeOnSurface = [&](const TopoDS_Edge& forward, const TopoDS_Face& face) {
        double first, last;
        auto pc = BRep_Tool::CurveOnSurface(forward, original, first, last);
        if (pc.IsNull()) throw std::runtime_error("Missing NURBS trimming pcurve");
        TopoDS_Edge edge;
        builder.MakeEdge(edge);
        const double tolerance = std::max(kCurveTol, BRep_Tool::Tolerance(forward));
        if (BRep_Tool::IsClosed(forward, original)) {
            double f, l;
            auto other = BRep_Tool::CurveOnSurface(TopoDS::Edge(forward.Reversed()), original, f, l);
            if (other.IsNull()) throw std::runtime_error("Missing second pcurve on NURBS seam");
            builder.UpdateEdge(edge, pc, other, face, tolerance);
        } else {
            builder.UpdateEdge(edge, pc, face, tolerance);
        }
        builder.Range(edge, face, first, last);
        const auto a = vertexAt(TopExp::FirstVertex(forward), pc->Value(first));
        const auto b = vertexAt(TopExp::LastVertex(forward), pc->Value(last));
        builder.Add(edge, a.Oriented(TopAbs_FORWARD));
        builder.Add(edge, b.Oriented(TopAbs_REVERSED));
        if (BRep_Tool::Degenerated(forward)) {
            builder.Degenerated(edge, true);
        } else {
            if (!BRepLib::BuildCurve3d(edge, tolerance, GeomAbs_C1))
                throw std::runtime_error("Failed to regenerate a deformed trimming edge");
            builder.SameParameter(edge, false);
            BRepLib::SameParameter(edge, tolerance);
        }
        return edge;
    };

    const auto face = mapTrimWires(original, surface, edgeOnSurface);
    if (!BRepCheck_Analyzer(face).IsValid()) throw std::runtime_error("Pole edit invalidates the trimming loops");
    return face;
}

int freeEdgeCount(const TopoDS_Shape& shell) {
    ShapeAncestors faces;
    TopExp::MapShapesAndUniqueAncestors(shell, TopAbs_EDGE, TopAbs_FACE, faces);
    int count = 0;
    for (int i = 1; i <= faces.Extent(); ++i) {
        const auto edge = TopoDS::Edge(faces.FindKey(i));
        const auto& owners = faces.FindFromIndex(i);
        if (owners.Extent() == 1 && !BRep_Tool::Degenerated(edge) &&
            !BRep_Tool::IsClosed(edge, TopoDS::Face(owners.First()))) ++count;
    }
    return count;
}

TopoDS_Shape replaceSheetFace(const TopoDS_Shape& body, const TopoDS_Face& original, const TopoDS_Face& updated) {
    BRepTools_ReShape reshape;
    reshape.Replace(original, updated.Oriented(original.Orientation()));
    // Replacing only a face in a shell would leave two independent copies of each seam.
    // Sew each affected shell, then substitute it in its original solid/compound.
    for (TopExp_Explorer ex(body, TopAbs_SHELL); ex.More(); ex.Next()) {
        const auto shell = ex.Current().Oriented(TopAbs_FORWARD);
        ShapeIndexedMap shellFaces;
        TopExp::MapShapes(shell, TopAbs_FACE, shellFaces);
        if (!shellFaces.Contains(original)) continue;
        BRepBuilderAPI_Sewing sew(10 * kCurveTol);
        for (const auto& face : shellFaces) {
            if (face.IsSame(original)) sew.Add(updated.Oriented(face.Orientation()));
            else sew.Add(BRepBuilderAPI_Copy(face).Shape());
        }
        sew.Perform();
        auto sewed = sew.SewedShape();
        if (!sewed.IsNull() && sewed.ShapeType() == TopAbs_FACE && shellFaces.Extent() == 1) {
            TopoDS_Shell single;
            BRep_Builder builder;
            builder.MakeShell(single);
            builder.Add(single, sewed);
            sewed = single;
        }
        if (sewed.IsNull() || sewed.ShapeType() != TopAbs_SHELL || freeEdgeCount(sewed) != freeEdgeCount(shell))
            throw std::invalid_argument("Pole edit would disconnect a shared boundary from its neighboring face");
        reshape.Replace(shell, sewed);
    }
    auto result = reshape.Apply(body);
    if (result.IsNull() || !BRepCheck_Analyzer(result).IsValid())
        throw std::runtime_error("Deformed face could not be incorporated into the body");
    return result;
}

} // namespace

Result<NurbsControlGrid> CurveSurfaceOps::extractFaceNurbsPoles(const BrepBody& body, int faceIndex) {
    return curveResult<NurbsControlGrid>([&] {
        const NurbsFace face(selectedFace(body, faceIndex));
        NurbsControlGrid grid;
        grid.uCount = face.surface->NbUPoles();
        grid.vCount = face.surface->NbVPoles();
        grid.poles.reserve(static_cast<std::size_t>(grid.uCount) * grid.vCount);
        for (int u = 1; u <= grid.uCount; ++u)
            for (int v = 1; v <= grid.vCount; ++v)
                grid.poles.push_back(toVec3(face.surface->Pole(u, v)));
        return grid;
    });
}

Result<BrepBody> CurveSurfaceOps::updateFaceFromNurbsPoles(
    const BrepBody& body, int faceIndex, const NurbsControlGrid& modifiedGrid) {
    return curveResult<BrepBody>([&] {
        const auto& original = selectedFace(body, faceIndex);
        const NurbsFace face(original);
        if (modifiedGrid.uCount != face.surface->NbUPoles() || modifiedGrid.vCount != face.surface->NbVPoles() ||
            modifiedGrid.poles.size() != static_cast<std::size_t>(modifiedGrid.uCount) * modifiedGrid.vCount)
            throw std::invalid_argument("Pole grid dimensions do not match the selected face");
        auto surface = occ::handle<Geom_BSplineSurface>::DownCast(face.surface->Copy());
        bool changed = false;
        for (int u = 1; u <= modifiedGrid.uCount; ++u) {
            for (int v = 1; v <= modifiedGrid.vCount; ++v) {
                const auto& p = modifiedGrid.poles[static_cast<std::size_t>(u - 1) * modifiedGrid.vCount + v - 1];
                if (!finitePoint(p)) throw std::invalid_argument("Control poles must be finite");
                changed |= surface->Pole(u, v).SquareDistance(toGpPnt(p)) > 0;
                surface->SetPole(u, v, toGpPnt(p)); // Preserve knots, degree, multiplicities and rational weights.
            }
        }
        if (!changed) return body;
        const auto updated = rebuildTrims(face.trims, surface);
        return BrepBody(replaceSheetFace(body.shape(), original, updated));
    });
}

} // namespace ugnx

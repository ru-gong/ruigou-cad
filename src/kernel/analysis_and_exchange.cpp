#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"

#include <BOPAlgo_ArgumentAnalyzer.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgo_FaceRestrictor.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepExtrema_SupportType.hxx>
#include <BRepGProp.hxx>
#include <BRepGProp_Domain.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepGProp_Sinert.hxx>
#include <BRepLProp_CLProps.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <DESTEP_Parameters.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Interface_Static.hxx>
#include <NCollection_CellFilter.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_Sequence.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Quantity_Color.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <Quantity_TypeOfColor.hxx>
#include <RWStl.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Controller.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <StlAPI_Writer.hxx>
#include <TCollection_AsciiString.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDF_Label.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <UnitsMethods_LengthUnit.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Mat.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

namespace ugnx {

namespace {

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kRadToDeg = 180.0 / kPi;

Vec3 fromGpPnt(const gp_Pnt& p) noexcept {
    return {p.X(), p.Y(), p.Z()};
}

bool isRigidIdentity(const RigidTransform& xf) noexcept {
    constexpr double kTol = 1e-11;
    return std::abs(xf.rot[0] - 1.0) < kTol && std::abs(xf.rot[1]) < kTol && std::abs(xf.rot[2]) < kTol &&
           std::abs(xf.rot[3]) < kTol && std::abs(xf.rot[4] - 1.0) < kTol && std::abs(xf.rot[5]) < kTol &&
           std::abs(xf.rot[6]) < kTol && std::abs(xf.rot[7]) < kTol && std::abs(xf.rot[8] - 1.0) < kTol &&
           std::abs(xf.trans.x) < kTol && std::abs(xf.trans.y) < kTol && std::abs(xf.trans.z) < kTol;
}

std::filesystem::path toFsPath(const std::string& utf8Path) {
    return std::filesystem::path(
        reinterpret_cast<const char8_t*>(utf8Path.data()),
        reinterpret_cast<const char8_t*>(utf8Path.data() + utf8Path.size()));
}

bool ensureParentDirectory(const std::string& filePath, std::string* errorOut) {
    try {
        const std::filesystem::path p = toFsPath(filePath);
        const std::filesystem::path parent = p.parent_path();
        if (!parent.empty() && !std::filesystem::exists(parent)) {
            std::filesystem::create_directories(parent);
        }
        return true;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return false;
    }
}

ScalarFieldStats finalizeScalarStats(const RenderMesh& mesh, const std::string& unitLabel) {
    ScalarFieldStats stats;
    stats.unitLabel = unitLabel;
    if (mesh.vertices.empty()) {
        return stats;
    }

    double minVal = std::numeric_limits<double>::max();
    double maxVal = std::numeric_limits<double>::lowest();
    double sumVal = 0.0;
    std::size_t validCount = 0;

    for (const MeshVertex& v : mesh.vertices) {
        const double val = static_cast<double>(v.scalarField);
        if (!std::isfinite(val)) continue;
        minVal = std::min(minVal, val);
        maxVal = std::max(maxVal, val);
        sumVal += val;
        ++validCount;
    }

    if (validCount > 0) {
        stats.minValue = minVal;
        stats.maxValue = maxVal;
        stats.meanValue = sumVal / static_cast<double>(validCount);
    }
    return stats;
}

Result<TopoDS_Shape> extractTargetSubshape(const BrepBody& body, SubshapeKind kind, int index) {
    if (body.isNull()) {
        return Result<TopoDS_Shape>::failure(ErrorCode::InvalidInput, "Input B-Rep body is null");
    }

    switch (kind) {
        case SubshapeKind::Solid: {
            if (index <= 0) {
                return Result<TopoDS_Shape>::success(body.shape());
            }
            NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> solids;
            TopExp::MapShapes(body.shape(), TopAbs_SOLID, solids);
            if (index >= 1 && index <= solids.Extent()) {
                return Result<TopoDS_Shape>::success(solids(index));
            }
            if (index == 1) {
                return Result<TopoDS_Shape>::success(body.shape());
            }
            return Result<TopoDS_Shape>::failure(ErrorCode::InvalidInput, "Solid index out of range");
        }
        case SubshapeKind::Shell: {
            if (index <= 0) {
                return Result<TopoDS_Shape>::success(body.shape());
            }
            NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> shells;
            TopExp::MapShapes(body.shape(), TopAbs_SHELL, shells);
            if (index >= 1 && index <= shells.Extent()) {
                return Result<TopoDS_Shape>::success(shells(index));
            }
            if (index == 1) {
                return Result<TopoDS_Shape>::success(body.shape());
            }
            return Result<TopoDS_Shape>::failure(ErrorCode::InvalidInput, "Shell index out of range");
        }
        case SubshapeKind::Face: {
            if (index < 1 || index > body.faceCount()) {
                return Result<TopoDS_Shape>::failure(ErrorCode::InvalidInput, "Face index out of range");
            }
            return Result<TopoDS_Shape>::success(body.faceAt(index));
        }
        case SubshapeKind::Edge: {
            if (index < 1 || index > body.edgeCount()) {
                return Result<TopoDS_Shape>::failure(ErrorCode::InvalidInput, "Edge index out of range");
            }
            return Result<TopoDS_Shape>::success(body.edgeAt(index));
        }
        case SubshapeKind::Vertex: {
            if (index < 1 || index > body.vertexCount()) {
                return Result<TopoDS_Shape>::failure(ErrorCode::InvalidInput, "Vertex index out of range");
            }
            return Result<TopoDS_Shape>::success(body.vertexAt(index));
        }
    }
    return Result<TopoDS_Shape>::failure(ErrorCode::InvalidInput, "Unsupported subshape kind");
}

std::optional<Vec3> extractDirectionForExtrema(
    const BrepBody& body,
    SubshapeKind kind,
    int index,
    const BRepExtrema_DistShapeShape& distSS,
    bool isFirstShape) {
    try {
        const BRepExtrema_SupportType supType =
            isFirstShape ? distSS.SupportTypeShape1(1) : distSS.SupportTypeShape2(1);
        const TopoDS_Shape supShape =
            isFirstShape ? distSS.SupportOnShape1(1) : distSS.SupportOnShape2(1);

        if (kind == SubshapeKind::Face && index >= 1 && index <= body.faceCount()) {
            const TopoDS_Face& face = body.faceAt(index);
            if (supType == BRepExtrema_IsInFace && !supShape.IsNull() && supShape.ShapeType() == TopAbs_FACE) {
                double u = 0.0, v = 0.0;
                if (isFirstShape) {
                    distSS.ParOnFaceS1(1, u, v);
                } else {
                    distSS.ParOnFaceS2(1, u, v);
                }
                BRepAdaptor_Surface surf(face, false);
                BRepLProp_SLProps props(surf, u, v, 1, 1e-6);
                if (props.IsNormalDefined()) {
                    gp_Dir n = props.Normal();
                    if (face.Orientation() == TopAbs_REVERSED) {
                        n.Reverse();
                    }
                    return Vec3{n.X(), n.Y(), n.Z()};
                }
            }
            const FaceInspectionInfo fi = body.inspectFace(index);
            return fi.outwardNormal;
        }

        if (kind == SubshapeKind::Edge && index >= 1 && index <= body.edgeCount()) {
            const TopoDS_Edge& edge = body.edgeAt(index);
            if (supType == BRepExtrema_IsOnEdge && !supShape.IsNull() && supShape.ShapeType() == TopAbs_EDGE) {
                double t = 0.0;
                if (isFirstShape) {
                    distSS.ParOnEdgeS1(1, t);
                } else {
                    distSS.ParOnEdgeS2(1, t);
                }
                BRepAdaptor_Curve crv(edge);
                BRepLProp_CLProps cprops(crv, t, 1, 1e-6);
                if (cprops.IsTangentDefined()) {
                    gp_Dir tang;
                    cprops.Tangent(tang);
                    if (edge.Orientation() == TopAbs_REVERSED) {
                        tang.Reverse();
                    }
                    return Vec3{tang.X(), tang.Y(), tang.Z()};
                }
            }
            return body.inspectEdge(index).midTangent;
        }

        if (supType == BRepExtrema_IsInFace && !supShape.IsNull() && supShape.ShapeType() == TopAbs_FACE) {
            double u = 0.0, v = 0.0;
            if (isFirstShape) {
                distSS.ParOnFaceS1(1, u, v);
            } else {
                distSS.ParOnFaceS2(1, u, v);
            }
            const TopoDS_Face face = TopoDS::Face(supShape);
            BRepAdaptor_Surface surf(face, false);
            BRepLProp_SLProps props(surf, u, v, 1, 1e-6);
            if (props.IsNormalDefined()) {
                gp_Dir n = props.Normal();
                if (face.Orientation() == TopAbs_REVERSED) {
                    n.Reverse();
                }
                return Vec3{n.X(), n.Y(), n.Z()};
            }
        } else if (supType == BRepExtrema_IsOnEdge && !supShape.IsNull() && supShape.ShapeType() == TopAbs_EDGE) {
            double t = 0.0;
            if (isFirstShape) {
                distSS.ParOnEdgeS1(1, t);
            } else {
                distSS.ParOnEdgeS2(1, t);
            }
            const TopoDS_Edge edge = TopoDS::Edge(supShape);
            BRepAdaptor_Curve crv(edge);
            BRepLProp_CLProps cprops(crv, t, 1, 1e-6);
            if (cprops.IsTangentDefined()) {
                gp_Dir tang;
                cprops.Tangent(tang);
                return Vec3{tang.X(), tang.Y(), tang.Z()};
            }
        }
    } catch (const Standard_Failure&) {
    }
    return std::nullopt;
}

// Möller-Trumbore ray-triangle intersection fallback for mesh wall thickness
bool intersectRayTriangle(
    const Vec3& orig,
    const Vec3& dir,
    const Vec3& v0,
    const Vec3& v1,
    const Vec3& v2,
    double minT,
    double maxT,
    double& tOut) noexcept {
    const Vec3 e1 = v1 - v0;
    const Vec3 e2 = v2 - v0;
    const Vec3 pvec = dir.cross(e2);
    const double det = e1.dot(pvec);
    if (std::abs(det) < 1e-12) {
        return false;
    }
    const double invDet = 1.0 / det;
    const Vec3 tvec = orig - v0;
    const double u = tvec.dot(pvec) * invDet;
    if (u < -1e-5 || u > 1.0 + 1e-5) {
        return false;
    }
    const Vec3 qvec = tvec.cross(e1);
    const double v = dir.dot(qvec) * invDet;
    if (v < -1e-5 || u + v > 1.0 + 1e-5) {
        return false;
    }
    const double t = e2.dot(qvec) * invDet;
    if (t >= minT && t <= maxT) {
        tOut = t;
        return true;
    }
    return false;
}

} // namespace

// ============================================================================
// AnalysisOps Implementation
// ============================================================================

MassProperties AnalysisOps::computeMassProperties(
    const BrepBody& body,
    const EngineeringMaterial& material) {
    MassProperties mp;
    if (body.isNull()) {
        return mp;
    }

    try {
        GProp_GProps sProps;
        BRepGProp::SurfaceProperties(body.shape(), sProps, true, false);
        mp.surfaceAreaMm2 = std::max(0.0, sProps.Mass());

        GProp_GProps vProps;
        BRepGProp::VolumeProperties(body.shape(), vProps, false, true, false);
        const double rawVol = vProps.Mass();

        if (body.solidCount() > 0 || std::abs(rawVol) > 1e-7) {
            const double sign = (rawVol < 0.0) ? -1.0 : 1.0;
            mp.volumeMm3 = std::abs(rawVol);

            // densityKgPerM3 [kg/m^3] * 1e-9 [m^3/mm^3] = [kg/mm^3]
            const double rhoKgPerMm3 = std::max(0.0, material.densityKgPerM3) * 1e-9;
            mp.massKg = mp.volumeMm3 * rhoKgPerMm3;
            mp.massGrams = mp.massKg * 1000.0;

            const gp_Pnt cog = vProps.CentreOfMass();
            mp.centerOfGravity = fromGpPnt(cog);

            const GProp_PrincipalProps pp = vProps.PrincipalProperties();
            double i1 = 0.0, i2 = 0.0, i3 = 0.0;
            pp.Moments(i1, i2, i3);
            mp.principalMomentsKgMm2 = {
                std::abs(i1) * rhoKgPerMm3,
                std::abs(i2) * rhoKgPerMm3,
                std::abs(i3) * rhoKgPerMm3,
            };

            const gp_Mat inertiaMat = vProps.MatrixOfInertia();
            for (int r = 1; r <= 3; ++r) {
                for (int c = 1; c <= 3; ++c) {
                    mp.inertiaTensorKgMm2[(r - 1) * 3 + (c - 1)] =
                        sign * inertiaMat.Value(r, c) * rhoKgPerMm3;
                }
            }
        } else if (mp.surfaceAreaMm2 > 1e-9) {
            mp.centerOfGravity = fromGpPnt(sProps.CentreOfMass());
        }
    } catch (const Standard_Failure&) {
    }

    return mp;
}

Result<DistanceMeasurement> AnalysisOps::measureDistance(
    const BrepBody& bodyA,
    SubshapeKind kindA,
    int indexA,
    const BrepBody& bodyB,
    SubshapeKind kindB,
    int indexB) {
    const auto shARes = extractTargetSubshape(bodyA, kindA, indexA);
    if (!shARes.ok()) {
        return Result<DistanceMeasurement>::failure(shARes.code, shARes.message);
    }
    const auto shBRes = extractTargetSubshape(bodyB, kindB, indexB);
    if (!shBRes.ok()) {
        return Result<DistanceMeasurement>::failure(shBRes.code, shBRes.message);
    }

    try {
        BRepExtrema_DistShapeShape distSS(*shARes.value, *shBRes.value);
        if (!distSS.IsDone() || distSS.NbSolution() < 1) {
            return Result<DistanceMeasurement>::failure(ErrorCode::InvalidOutput, "Extrema distance calculation failed");
        }

        DistanceMeasurement dm;
        dm.minDistanceMm = distSS.InnerSolution() ? 0.0 : std::max(0.0, distSS.Value());
        dm.pointOnA = fromGpPnt(distSS.PointOnShape1(1));
        dm.pointOnB = fromGpPnt(distSS.PointOnShape2(1));
        dm.deltaXYZ = dm.pointOnB - dm.pointOnA;

        const auto dirA = extractDirectionForExtrema(bodyA, kindA, indexA, distSS, true);
        const auto dirB = extractDirectionForExtrema(bodyB, kindB, indexB, distSS, false);
        if (dirA && dirB) {
            const double cosAng = std::clamp(dirA->normalized().dot(dirB->normalized()), -1.0, 1.0);
            dm.angleBetweenNormalsOrAxesDeg = std::acos(cosAng) * kRadToDeg;
        }

        return Result<DistanceMeasurement>::success(dm);
    } catch (const Standard_Failure& ex) {
        return Result<DistanceMeasurement>::failure(
            ErrorCode::InvalidOutput,
            std::string("OCCT distance measurement error: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    }
}

namespace {

std::string fmtDouble(double val, int decimals = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(decimals) << val;
    return oss.str();
}

int resolveSubshapeIndexForRef(const BrepBody& rawBody, const TopoRef& ref) {
    if (rawBody.isNull()) {
        return ref.transientIndex;
    }
    const bool hasSignature =
        (ref.adjacentCount > 0) ||
        (ref.characteristicSize > 1e-9) ||
        (ref.radius > 1e-9) ||
        (ref.centroid.lengthSq() > 1e-12);

    switch (ref.kind) {
        case SubshapeKind::Face: {
            const int n = rawBody.faceCount();
            if (n <= 0) return 0;
            if (!hasSignature && ref.transientIndex >= 1 && ref.transientIndex <= n) {
                return ref.transientIndex;
            }
            const int resolved = rawBody.resolveFaceRef(ref);
            return (resolved >= 1 && resolved <= n) ? resolved : std::clamp(ref.transientIndex, 1, n);
        }
        case SubshapeKind::Edge: {
            const int n = rawBody.edgeCount();
            if (n <= 0) return 0;
            if (!hasSignature && ref.transientIndex >= 1 && ref.transientIndex <= n) {
                return ref.transientIndex;
            }
            const int resolved = rawBody.resolveEdgeRef(ref);
            return (resolved >= 1 && resolved <= n) ? resolved : std::clamp(ref.transientIndex, 1, n);
        }
        case SubshapeKind::Vertex: {
            const int n = rawBody.vertexCount();
            if (n <= 0) return 0;
            if (!hasSignature && ref.transientIndex >= 1 && ref.transientIndex <= n) {
                return ref.transientIndex;
            }
            const int resolved = rawBody.resolveVertexRef(ref);
            return (resolved >= 1 && resolved <= n) ? resolved : std::clamp(ref.transientIndex, 1, n);
        }
        case SubshapeKind::Solid:
        case SubshapeKind::Shell:
            return ref.transientIndex;
    }
    return ref.transientIndex;
}

struct DualGeomDescriptor {
    bool hasDirection = false;
    Vec3 direction{0.0, 0.0, 1.0};
    bool isPlaneNormal = false;
    bool isAxisOrTangent = false;

    bool hasInfiniteAxis = false;
    bool hasCenterPoint = false;
    Vec3 centerOrAxisPt{0.0, 0.0, 0.0};
    Vec3 axisDir{0.0, 0.0, 1.0};
    double radius = 0.0;
};

DualGeomDescriptor describeEntityGeometry(
    const BrepBody& placedBody,
    SubshapeKind kind,
    int resolvedIdx,
    const BRepExtrema_DistShapeShape& distSS,
    bool isFirstShape) {
    DualGeomDescriptor desc;
    if (placedBody.isNull()) {
        return desc;
    }

    if (kind == SubshapeKind::Face && resolvedIdx >= 1 && resolvedIdx <= placedBody.faceCount()) {
        const FaceInspectionInfo fi = placedBody.inspectFace(resolvedIdx);
        switch (fi.kind) {
            case AnalyticSurfaceKind::Plane:
                desc.hasDirection = true;
                desc.direction = fi.outwardNormal.normalized();
                desc.isPlaneNormal = true;
                desc.centerOrAxisPt = fi.centroid;
                break;
            case AnalyticSurfaceKind::Cylinder:
            case AnalyticSurfaceKind::Cone:
                desc.hasDirection = true;
                desc.direction = fi.localFrame.zAxis.normalized();
                desc.isAxisOrTangent = true;
                desc.hasInfiniteAxis = true;
                desc.centerOrAxisPt = fi.localFrame.origin;
                desc.axisDir = fi.localFrame.zAxis.normalized();
                desc.radius = fi.radius;
                break;
            case AnalyticSurfaceKind::Sphere:
                desc.hasCenterPoint = true;
                desc.centerOrAxisPt = fi.localFrame.origin;
                desc.radius = fi.radius;
                break;
            case AnalyticSurfaceKind::Torus:
                desc.hasDirection = true;
                desc.direction = fi.localFrame.zAxis.normalized();
                desc.isAxisOrTangent = true;
                desc.hasInfiniteAxis = true;
                desc.hasCenterPoint = true;
                desc.centerOrAxisPt = fi.localFrame.origin;
                desc.axisDir = fi.localFrame.zAxis.normalized();
                desc.radius = fi.radius;
                break;
            default: {
                const auto extDir = extractDirectionForExtrema(placedBody, kind, resolvedIdx, distSS, isFirstShape);
                if (extDir) {
                    desc.hasDirection = true;
                    desc.direction = extDir->normalized();
                } else {
                    desc.hasDirection = true;
                    desc.direction = fi.outwardNormal.normalized();
                }
                desc.centerOrAxisPt = fi.centroid;
                break;
            }
        }
        return desc;
    }

    if (kind == SubshapeKind::Edge && resolvedIdx >= 1 && resolvedIdx <= placedBody.edgeCount()) {
        const EdgeInspectionInfo ei = placedBody.inspectEdge(resolvedIdx);
        if (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) {
            desc.hasDirection = true;
            desc.direction = ei.axisDir.normalized();
            desc.isAxisOrTangent = true;
            desc.hasInfiniteAxis = true;
            desc.hasCenterPoint = true;
            desc.centerOrAxisPt = ei.centerPt;
            desc.axisDir = ei.axisDir.normalized();
            desc.radius = ei.radius;
        } else if (ei.kind == AnalyticCurveKind::Line) {
            desc.hasDirection = true;
            desc.direction = ei.midTangent.normalized();
            desc.isAxisOrTangent = true;
            desc.centerOrAxisPt = ei.midPt;
        } else {
            const auto extDir = extractDirectionForExtrema(placedBody, kind, resolvedIdx, distSS, isFirstShape);
            desc.hasDirection = true;
            desc.direction = extDir ? extDir->normalized() : ei.midTangent.normalized();
            desc.isAxisOrTangent = true;
            desc.centerOrAxisPt = ei.midPt;
        }
        return desc;
    }

    if (kind == SubshapeKind::Vertex && resolvedIdx >= 1 && resolvedIdx <= placedBody.vertexCount()) {
        desc.hasCenterPoint = true;
        desc.centerOrAxisPt = placedBody.vertexPoint(resolvedIdx);
        return desc;
    }

    const auto extDir = extractDirectionForExtrema(placedBody, kind, resolvedIdx, distSS, isFirstShape);
    if (extDir) {
        desc.hasDirection = true;
        desc.direction = extDir->normalized();
    }
    return desc;
}

void closestPointsBetweenInfiniteLines(
    const Vec3& origA,
    const Vec3& unitDirA,
    const Vec3& origB,
    const Vec3& unitDirB,
    Vec3& outPtA,
    Vec3& outPtB,
    double& outDist) noexcept {
    const double b = unitDirA.dot(unitDirB);
    const double denom = 1.0 - b * b;
    if (denom < 1e-10) {
        // Parallel lines: place both points at the shared axial mid-elevation so (outPtB - outPtA) is perpendicular to axis!
        const Vec3 mid = (origA + origB) * 0.5;
        outPtA = origA + unitDirA * (mid - origA).dot(unitDirA);
        const Vec3 delta = origB - outPtA;
        const Vec3 perp = delta - unitDirA * delta.dot(unitDirA);
        outPtB = outPtA + perp;
        outDist = perp.length();
        return;
    }

    const Vec3 w0 = origA - origB;
    const double d = unitDirA.dot(w0);
    const double e = unitDirB.dot(w0);
    const double s = (b * e - d) / denom;
    const double t = (e - b * d) / denom;
    outPtA = origA + unitDirA * s;
    outPtB = origB + unitDirB * t;
    outDist = (outPtB - outPtA).length();
}

} // namespace

SingleEntityMeasurement AnalysisOps::inspectSingleEntity(
    const BrepBody& body,
    const TopoRef& ref,
    const EngineeringMaterial& material,
    const RigidTransform& worldXf) {
    SingleEntityMeasurement m;
    m.kind = ref.kind;

    if (body.isNull()) {
        if (ref.kind == SubshapeKind::Vertex && ref.hasExactPickPoint) {
            m.summaryTitleZh = "空间点";
            m.keyPoint = ref.exactPickPoint;
        }
        return m;
    }

    switch (ref.kind) {
        case SubshapeKind::Vertex: {
            const int vIdx = resolveSubshapeIndexForRef(body, ref);
            m.summaryTitleZh = "顶点 #" + std::to_string(std::max(1, vIdx));
            if (vIdx >= 1 && vIdx <= body.vertexCount()) {
                m.keyPoint = worldXf.applyPoint(body.vertexPoint(vIdx));
            } else if (ref.hasExactPickPoint) {
                m.keyPoint = ref.exactPickPoint;
            } else {
                m.keyPoint = worldXf.applyPoint(ref.centroid);
            }
            break;
        }

        case SubshapeKind::Edge: {
            const int eIdx = resolveSubshapeIndexForRef(body, ref);
            if (eIdx < 1 || eIdx > body.edgeCount()) {
                break;
            }
            const EdgeInspectionInfo ei = body.inspectEdge(eIdx);
            m.lengthOrPerimeterMm = ei.lengthMm;
            if (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) {
                m.radiusMm = ei.radius;
                m.diameterMm = 2.0 * ei.radius;
                m.hasDiameter = (ei.kind == AnalyticCurveKind::Circle && ei.radius > 1e-6);
                m.keyPoint = worldXf.applyPoint(ei.centerPt);
                m.directionOrNormal = worldXf.applyVector(ei.axisDir).normalized();
                if (ei.kind == AnalyticCurveKind::Circle) {
                    m.summaryTitleZh = (ei.closed ? "整圆边 #" : "圆弧边 #") + std::to_string(eIdx) +
                                       " (Φ" + fmtDouble(m.diameterMm, 2) + " mm)";
                } else {
                    m.summaryTitleZh = "椭圆边 #" + std::to_string(eIdx);
                }
            } else {
                m.keyPoint = worldXf.applyPoint(ei.midPt);
                m.directionOrNormal = worldXf.applyVector(ei.midTangent).normalized();
                m.summaryTitleZh = (ei.kind == AnalyticCurveKind::Line ? "直线边 #" : "空间曲线边 #") +
                                   std::to_string(eIdx);
            }
            break;
        }

        case SubshapeKind::Face: {
            const int fIdx = resolveSubshapeIndexForRef(body, ref);
            if (fIdx < 1 || fIdx > body.faceCount()) {
                break;
            }
            const FaceInspectionInfo fi = body.inspectFace(fIdx);
            m.areaMm2 = fi.areaMm2;

            double perim = 0.0;
            for (int bEdgeIdx : body.faceBoundaryEdges(fIdx)) {
                perim += body.inspectEdge(bEdgeIdx).lengthMm;
            }
            m.lengthOrPerimeterMm = perim;

            if (fi.kind == AnalyticSurfaceKind::Cylinder ||
                fi.kind == AnalyticSurfaceKind::Cone ||
                fi.kind == AnalyticSurfaceKind::Sphere ||
                fi.kind == AnalyticSurfaceKind::Torus) {
                m.radiusMm = fi.radius;
                m.diameterMm = 2.0 * fi.radius;
                m.hasDiameter = (fi.radius > 1e-6);
                m.keyPoint = worldXf.applyPoint(fi.localFrame.origin);
                m.directionOrNormal = worldXf.applyVector(fi.localFrame.zAxis).normalized();

                const char* kindLabel = "回转面 #";
                if (fi.kind == AnalyticSurfaceKind::Cylinder) kindLabel = "圆柱面 #";
                else if (fi.kind == AnalyticSurfaceKind::Cone) kindLabel = "圆锥面 #";
                else if (fi.kind == AnalyticSurfaceKind::Sphere) kindLabel = "球面 #";
                else if (fi.kind == AnalyticSurfaceKind::Torus) kindLabel = "圆环面 #";

                m.summaryTitleZh = std::string(kindLabel) + std::to_string(fIdx) +
                                   (m.hasDiameter ? (" (Φ" + fmtDouble(m.diameterMm, 2) + " mm)") : "");
            } else {
                m.keyPoint = worldXf.applyPoint(fi.centroid);
                m.directionOrNormal = worldXf.applyVector(fi.outwardNormal).normalized();
                m.summaryTitleZh = (fi.kind == AnalyticSurfaceKind::Plane ? "平面 #" : "自由曲面 #") +
                                   std::to_string(fIdx);
            }
            break;
        }

        case SubshapeKind::Solid:
        case SubshapeKind::Shell: {
            const BrepBody placed = isRigidIdentity(worldXf) ? body : body.transformed(worldXf);
            m.fullMassProps = computeMassProperties(placed, material);
            m.areaMm2 = m.fullMassProps.surfaceAreaMm2;
            m.volumeMm3 = m.fullMassProps.volumeMm3;
            m.massKg = m.fullMassProps.massKg;
            m.keyPoint = m.fullMassProps.centerOfGravity;
            m.directionOrNormal = {0.0, 0.0, 1.0};
            try {
                GProp_GProps lProps;
                BRepGProp::LinearProperties(placed.shape(), lProps);
                m.lengthOrPerimeterMm = std::max(0.0, lProps.Mass());
            } catch (const Standard_Failure&) {
            }
            m.summaryTitleZh = placed.isSheetBody()
                                   ? "片体几何测量"
                                   : ("实体质量属性 (" + material.nameZh + ")");
            break;
        }
    }

    return m;
}

Result<DistanceMeasurement> AnalysisOps::measureBetweenRefs(
    const BrepBody& bodyA,
    const TopoRef& refA,
    const BrepBody& bodyB,
    const TopoRef& refB,
    const RigidTransform& xfA,
    const RigidTransform& xfB) {
    const BrepBody placedA = (!bodyA.isNull() && !isRigidIdentity(xfA)) ? bodyA.transformed(xfA) : bodyA;
    const BrepBody placedB = (!bodyB.isNull() && !isRigidIdentity(xfB)) ? bodyB.transformed(xfB) : bodyB;

    const int idxA = resolveSubshapeIndexForRef(bodyA, refA);
    const int idxB = resolveSubshapeIndexForRef(bodyB, refB);

    auto buildTargetShape = [](const BrepBody& placed, const TopoRef& ref, int idx) -> Result<TopoDS_Shape> {
        if (ref.kind == SubshapeKind::Vertex && ref.hasExactPickPoint &&
            (placed.isNull() || idx < 1 || idx > placed.vertexCount())) {
            const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(
                gp_Pnt(ref.exactPickPoint.x, ref.exactPickPoint.y, ref.exactPickPoint.z));
            return Result<TopoDS_Shape>::success(v);
        }
        return extractTargetSubshape(placed, ref.kind, idx);
    };

    const auto shARes = buildTargetShape(placedA, refA, idxA);
    if (!shARes.ok()) {
        return Result<DistanceMeasurement>::failure(shARes.code, shARes.message);
    }
    const auto shBRes = buildTargetShape(placedB, refB, idxB);
    if (!shBRes.ok()) {
        return Result<DistanceMeasurement>::failure(shBRes.code, shBRes.message);
    }

    try {
        BRepExtrema_DistShapeShape distSS(*shARes.value, *shBRes.value);
        if (!distSS.IsDone() || distSS.NbSolution() < 1) {
            return Result<DistanceMeasurement>::failure(ErrorCode::InvalidOutput, "双对象极值距离计算失败");
        }

        DistanceMeasurement dm;
        dm.minDistanceMm = distSS.InnerSolution() ? 0.0 : std::max(0.0, distSS.Value());
        dm.pointOnA = fromGpPnt(distSS.PointOnShape1(1));
        dm.pointOnB = fromGpPnt(distSS.PointOnShape2(1));
        dm.deltaXYZ = dm.pointOnB - dm.pointOnA;

        DualGeomDescriptor descA = describeEntityGeometry(placedA, refA.kind, idxA, distSS, true);
        DualGeomDescriptor descB = describeEntityGeometry(placedB, refB.kind, idxB, distSS, false);
        if (refA.kind == SubshapeKind::Vertex && refA.hasExactPickPoint && !descA.hasCenterPoint) {
            descA.hasCenterPoint = true;
            descA.centerOrAxisPt = dm.pointOnA;
        }
        if (refB.kind == SubshapeKind::Vertex && refB.hasExactPickPoint && !descB.hasCenterPoint) {
            descB.hasCenterPoint = true;
            descB.centerOrAxisPt = dm.pointOnB;
        }

        // 1. Angle & Parallelism between face normals / cylinder axes / edge tangents
        if (descA.hasDirection && descB.hasDirection) {
            const Vec3 uA = descA.direction.normalized();
            const Vec3 uB = descB.direction.normalized();
            const double rawDot = std::clamp(uA.dot(uB), -1.0, 1.0);
            const double absDot = std::abs(rawDot);

            if (descA.isAxisOrTangent || descB.isAxisOrTangent) {
                dm.angleBetweenNormalsOrAxesDeg = std::acos(std::clamp(absDot, 0.0, 1.0)) * kRadToDeg;
            } else {
                dm.angleBetweenNormalsOrAxesDeg = std::acos(rawDot) * kRadToDeg;
            }

            if (descA.isPlaneNormal != descB.isPlaneNormal && (descA.isAxisOrTangent || descB.isAxisOrTangent)) {
                // Plane normal vs Axis/Line: axis is parallel to plane when perpendicular to plane normal!
                dm.isParallel = (absDot < 1e-4);
            } else {
                dm.isParallel = (std::abs(absDot - 1.0) < 1e-4);
            }
        }

        // 2. Dual Circular / Cylindrical / Conical / Spherical Center-to-Center & Axis-to-Axis Engineering Readout
        const bool aCircularOrAxial = descA.hasInfiniteAxis || (descA.hasCenterPoint && descA.radius > 1e-6);
        const bool bCircularOrAxial = descB.hasInfiniteAxis || (descB.hasCenterPoint && descB.radius > 1e-6);

        if (aCircularOrAxial && bCircularOrAxial) {
            dm.hasAxisOrCenterDistance = true;

            if (descA.hasInfiniteAxis && descB.hasInfiniteAxis) {
                closestPointsBetweenInfiniteLines(
                    descA.centerOrAxisPt,
                    descA.axisDir.normalized(),
                    descB.centerOrAxisPt,
                    descB.axisDir.normalized(),
                    dm.centerPointA,
                    dm.centerPointB,
                    dm.centerOrAxisDistanceMm);

                // For two non-coaxial circular edges that lie in different parallel planes, radial axis distance is
                // exact hole pitch; if both are coplanar circular edges, centerPointA/B already equal circle centers!
                if (dm.isParallel && dm.centerOrAxisDistanceMm < 1e-4) {
                    dm.isConcentricOrCoaxial = true;
                    dm.centerOrAxisDistanceMm = 0.0;
                }
            } else if (descA.hasInfiniteAxis && descB.hasCenterPoint) {
                // Cylinder/Cone/Circle + Sphere
                const Vec3 uA = descA.axisDir.normalized();
                dm.centerPointB = descB.centerOrAxisPt;
                dm.centerPointA = descA.centerOrAxisPt + uA * (dm.centerPointB - descA.centerOrAxisPt).dot(uA);
                dm.centerOrAxisDistanceMm = (dm.centerPointB - dm.centerPointA).length();
                dm.isConcentricOrCoaxial = (dm.centerOrAxisDistanceMm < 1e-4);
            } else if (descA.hasCenterPoint && descB.hasInfiniteAxis) {
                // Sphere + Cylinder/Cone/Circle
                const Vec3 uB = descB.axisDir.normalized();
                dm.centerPointA = descA.centerOrAxisPt;
                dm.centerPointB = descB.centerOrAxisPt + uB * (dm.centerPointA - descB.centerOrAxisPt).dot(uB);
                dm.centerOrAxisDistanceMm = (dm.centerPointB - dm.centerPointA).length();
                dm.isConcentricOrCoaxial = (dm.centerOrAxisDistanceMm < 1e-4);
            } else {
                // Sphere + Sphere
                dm.centerPointA = descA.centerOrAxisPt;
                dm.centerPointB = descB.centerOrAxisPt;
                dm.centerOrAxisDistanceMm = (dm.centerPointB - dm.centerPointA).length();
                dm.isConcentricOrCoaxial = (dm.centerOrAxisDistanceMm < 1e-4);
            }
        } else if (aCircularOrAxial && descB.isPlaneNormal && dm.isParallel) {
            // Hole/Boss axis parallel to planar datum wall -> report exact center-to-plane distance!
            dm.hasAxisOrCenterDistance = true;
            dm.centerPointA = descA.centerOrAxisPt;
            const double signedD = (descA.centerOrAxisPt - descB.centerOrAxisPt).dot(descB.direction);
            dm.centerPointB = descA.centerOrAxisPt - descB.direction * signedD;
            dm.centerOrAxisDistanceMm = std::abs(signedD);
        } else if (bCircularOrAxial && descA.isPlaneNormal && dm.isParallel) {
            dm.hasAxisOrCenterDistance = true;
            dm.centerPointB = descB.centerOrAxisPt;
            const double signedD = (descB.centerOrAxisPt - descA.centerOrAxisPt).dot(descA.direction);
            dm.centerPointA = descB.centerOrAxisPt - descA.direction * signedD;
            dm.centerOrAxisDistanceMm = std::abs(signedD);
        }

        // 3. Clear Chinese Engineering Geometric Relation Summary
        if (dm.isConcentricOrCoaxial) {
            dm.relationSummaryZh = "同轴 / 同心特征 (轴心距 0.000 mm)";
        } else if (aCircularOrAxial && bCircularOrAxial && dm.isParallel) {
            dm.relationSummaryZh = "平行孔/轴特征 — 中心距 L = " + fmtDouble(dm.centerOrAxisDistanceMm, 3) +
                                   " mm，最小壁间净距 = " + fmtDouble(dm.minDistanceMm, 3) + " mm";
        } else if (aCircularOrAxial && bCircularOrAxial) {
            if (dm.centerOrAxisDistanceMm < 1e-3) {
                dm.relationSummaryZh = "相交轴线 (夹角 " + fmtDouble(dm.angleBetweenNormalsOrAxesDeg, 2) + "°)";
            } else {
                dm.relationSummaryZh = "异面轴线 — 公垂线距 = " + fmtDouble(dm.centerOrAxisDistanceMm, 3) +
                                       " mm，夹角 = " + fmtDouble(dm.angleBetweenNormalsOrAxesDeg, 2) + "°";
            }
        } else if (dm.hasAxisOrCenterDistance && (descA.isPlaneNormal || descB.isPlaneNormal)) {
            dm.relationSummaryZh = "孔轴平行于基准平面 — 孔心距面 = " + fmtDouble(dm.centerOrAxisDistanceMm, 3) +
                                   " mm，最小边距 = " + fmtDouble(dm.minDistanceMm, 3) + " mm";
        } else if (descA.isPlaneNormal && descB.isPlaneNormal) {
            if (dm.isParallel) {
                dm.relationSummaryZh = "平行平面 (法向间距 " + fmtDouble(dm.minDistanceMm, 3) + " mm)";
            } else if (std::abs(dm.angleBetweenNormalsOrAxesDeg - 90.0) < 0.05) {
                dm.relationSummaryZh = "正交垂直平面 (90.00°)";
            } else {
                dm.relationSummaryZh = "相交平面 (法向夹角 " + fmtDouble(dm.angleBetweenNormalsOrAxesDeg, 2) + "°)";
            }
        } else if ((descA.isPlaneNormal != descB.isPlaneNormal) && (descA.isAxisOrTangent || descB.isAxisOrTangent)) {
            const double absDot = std::abs(descA.direction.normalized().dot(descB.direction.normalized()));
            if (absDot > 0.9999) {
                dm.relationSummaryZh = "轴线/边垂直于平面 (90.00°)";
            } else if (absDot < 1e-4) {
                dm.relationSummaryZh = "轴线/边平行于平面 (间距 " + fmtDouble(dm.minDistanceMm, 3) + " mm)";
            } else {
                const double linePlaneAng = std::asin(std::clamp(absDot, 0.0, 1.0)) * kRadToDeg;
                dm.relationSummaryZh = "线面斜交 (线面夹角 " + fmtDouble(linePlaneAng, 2) + "°)";
            }
        } else if (descA.hasDirection && descB.hasDirection) {
            if (dm.isParallel) {
                dm.relationSummaryZh = "相互平行 (间距 " + fmtDouble(dm.minDistanceMm, 3) + " mm)";
            } else if (std::abs(dm.angleBetweenNormalsOrAxesDeg - 90.0) < 0.05) {
                dm.relationSummaryZh = "相互垂直 (90.00°)";
            } else {
                dm.relationSummaryZh = "空间夹角 " + fmtDouble(dm.angleBetweenNormalsOrAxesDeg, 2) + "°";
            }
        } else {
            dm.relationSummaryZh = "空间两点/实体最小距离 " + fmtDouble(dm.minDistanceMm, 3) + " mm";
        }

        return Result<DistanceMeasurement>::success(std::move(dm));
    } catch (const Standard_Failure& ex) {
        return Result<DistanceMeasurement>::failure(
            ErrorCode::InvalidOutput,
            std::string("OCCT 双对象测量异常: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    }
}

InterferencePair AnalysisOps::checkInterference(
    SafeTag tagA, const std::string& nameA, const BrepBody& bodyA,
    SafeTag tagB, const std::string& nameB, const BrepBody& bodyB) {
    InterferencePair pair;
    pair.bodyATag = tagA;
    pair.bodyBTag = tagB;
    pair.bodyAName = nameA;
    pair.bodyBName = nameB;

    if (bodyA.isNull() || bodyB.isNull()) {
        return pair;
    }

    try {
        BRepExtrema_DistShapeShape distSS(bodyA.shape(), bodyB.shape());
        if (distSS.IsDone()) {
            pair.minClearanceMm = distSS.InnerSolution() ? 0.0 : std::max(0.0, distSS.Value());
        }

        if (pair.minClearanceMm <= 1e-3) {
            BRepAlgoAPI_Common commonOp(bodyA.shape(), bodyB.shape());
            if (commonOp.IsDone() && !commonOp.Shape().IsNull()) {
                GProp_GProps vProps;
                BRepGProp::VolumeProperties(commonOp.Shape(), vProps, false, true, false);
                const double vol = std::abs(vProps.Mass());
                if (vol > 1e-5) {
                    pair.interferes = true;
                    pair.interferenceVolumeMm3 = vol;
                    pair.minClearanceMm = 0.0;
                    pair.interferenceVolumeBody = BrepBody(commonOp.Shape());
                }
            }
        }
    } catch (const Standard_Failure&) {
    }

    return pair;
}

ScalarFieldStats AnalysisOps::computeDraftAngleMap(
    const BrepBody& body,
    RenderMesh& meshInOut,
    const Vec3& pullDirection) {
    if (meshInOut.vertices.empty() && !body.isNull()) {
        meshInOut = Tessellator::tessellate(body);
    }
    if (meshInOut.vertices.empty()) {
        return {0.0, 0.0, 0.0, "deg"};
    }

    const Vec3 pull = pullDirection.normalized();
    for (MeshVertex& v : meshInOut.vertices) {
        const Vec3 n = Vec3{v.nx, v.ny, v.nz}.normalized();
        const double sinVal = std::clamp(n.dot(pull), -1.0, 1.0);
        const double draftDeg = std::asin(sinVal) * kRadToDeg;
        v.scalarField = static_cast<float>(draftDeg);
    }

    return finalizeScalarStats(meshInOut, "deg");
}

ScalarFieldStats AnalysisOps::computeWallThicknessMap(
    const BrepBody& body,
    RenderMesh& meshInOut,
    double maxSearchThicknessMm) {
    if (meshInOut.vertices.empty() && !body.isNull()) {
        meshInOut = Tessellator::tessellate(body);
    }
    if (meshInOut.vertices.empty() || body.isNull()) {
        return {0.0, 0.0, 0.0, "mm"};
    }

    const double maxDist = std::max(0.1, maxSearchThicknessMm);
    constexpr double kRayEps = 1e-3;

    IntCurvesFace_ShapeIntersector intersector;
    bool bRepReady = false;
    try {
        intersector.Load(body.shape(), 1e-4);
        bRepReady = true;
    } catch (const Standard_Failure&) {
        bRepReady = false;
    }

    const std::size_t triCount = meshInOut.triangleCount();

    for (MeshVertex& v : meshInOut.vertices) {
        const Vec3 p{v.px, v.py, v.pz};
        const Vec3 inward = (-Vec3{v.nx, v.ny, v.nz}).normalized();
        double bestHitDist = maxDist;
        bool foundHit = false;

        if (bRepReady) {
            try {
                const gp_Lin ray(gp_Pnt(p.x, p.y, p.z), gp_Dir(inward.x, inward.y, inward.z));
                intersector.Perform(ray, kRayEps, maxDist);
                if (intersector.IsDone()) {
                    for (int i = 1; i <= intersector.NbPnt(); ++i) {
                        const double w = intersector.WParameter(i);
                        if (w > kRayEps && w < bestHitDist) {
                            bestHitDist = w;
                            foundHit = true;
                        }
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        // Mesh triangle raycast fallback when crease vertex normal misses analytic trim slightly
        if (!foundHit && triCount > 0) {
            for (std::size_t t = 0; t < triCount; ++t) {
                const MeshVertex& a = meshInOut.vertices[meshInOut.indices[t * 3 + 0]];
                const MeshVertex& b = meshInOut.vertices[meshInOut.indices[t * 3 + 1]];
                const MeshVertex& c = meshInOut.vertices[meshInOut.indices[t * 3 + 2]];
                if (v.faceIndex > 0 && a.faceIndex == v.faceIndex) {
                    continue;
                }
                double tHit = 0.0;
                if (intersectRayTriangle(
                        p, inward,
                        Vec3{a.px, a.py, a.pz},
                        Vec3{b.px, b.py, b.pz},
                        Vec3{c.px, c.py, c.pz},
                        kRayEps, bestHitDist, tHit)) {
                    bestHitDist = tHit;
                    foundHit = true;
                }
            }
        }

        v.scalarField = static_cast<float>(bestHitDist);
    }

    return finalizeScalarStats(meshInOut, "mm");
}

ScalarFieldStats AnalysisOps::computeSurfaceCurvatureMap(
    const BrepBody& body,
    RenderMesh& meshInOut,
    bool gaussianCurvature) {
    const std::string unit = gaussianCurvature ? "1/mm^2" : "1/mm";
    if (meshInOut.vertices.empty() && !body.isNull()) {
        meshInOut = Tessellator::tessellate(body);
    }
    if (meshInOut.vertices.empty() || body.isNull() || body.faceCount() == 0) {
        return {0.0, 0.0, 0.0, unit};
    }

    const int nFaces = body.faceCount();
    struct FaceCurvCache {
        TopoDS_Face face;
        std::unique_ptr<BRepAdaptor_Surface> adaptor;
        occ::handle<ShapeAnalysis_Surface> sas;
    };
    std::vector<FaceCurvCache> caches(static_cast<std::size_t>(nFaces));
    for (int f = 1; f <= nFaces; ++f) {
        auto& item = caches[static_cast<std::size_t>(f - 1)];
        item.face = body.faceAt(f);
        item.adaptor = std::make_unique<BRepAdaptor_Surface>(item.face, false);
        const occ::handle<Geom_Surface> surf = BRep_Tool::Surface(item.face);
        if (!surf.IsNull()) {
            item.sas = new ShapeAnalysis_Surface(surf);
        }
    }

    for (MeshVertex& v : meshInOut.vertices) {
        double curvVal = 0.0;
        const int fIdx = (v.faceIndex >= 1 && v.faceIndex <= nFaces) ? v.faceIndex : 1;
        auto& fc = caches[static_cast<std::size_t>(fIdx - 1)];

        try {
            double paramU = static_cast<double>(v.u);
            double paramV = static_cast<double>(v.v);
            const gp_Pnt worldPt(v.px, v.py, v.pz);

            // Verify whether MeshVertex (u, v) already holds surface UV coordinates
            if (fc.adaptor->Value(paramU, paramV).SquareDistance(worldPt) > 1e-2 && !fc.sas.IsNull()) {
                TopLoc_Location loc;
                BRep_Tool::Surface(fc.face, loc);
                const gp_Pnt localPt = loc.IsIdentity() ? worldPt : worldPt.Transformed(loc.Transformation().Inverted());
                const gp_Pnt2d uv = fc.sas->ValueOfUV(localPt, 1e-4);
                paramU = uv.X();
                paramV = uv.Y();
            }

            BRepLProp_SLProps props(*fc.adaptor, paramU, paramV, 2, 1e-6);
            if (props.IsCurvatureDefined()) {
                curvVal = gaussianCurvature ? props.GaussianCurvature() : props.MeanCurvature();
                if (!std::isfinite(curvVal)) {
                    curvVal = 0.0;
                }
            }
        } catch (const Standard_Failure&) {
            curvVal = 0.0;
        }

        v.scalarField = static_cast<float>(curvVal);
    }

    return finalizeScalarStats(meshInOut, unit);
}

ScalarFieldStats AnalysisOps::computeBodyDeviationMap(
    const BrepBody& referenceBody,
    const BrepBody& comparedBody,
    RenderMesh& comparedMeshInOut) {
    if (comparedMeshInOut.vertices.empty() && !comparedBody.isNull()) {
        comparedMeshInOut = Tessellator::tessellate(comparedBody);
    }
    if (comparedMeshInOut.vertices.empty() || referenceBody.isNull()) {
        return {0.0, 0.0, 0.0, "mm"};
    }

    try {
        BRepExtrema_DistShapeShape distTool;
        distTool.LoadS1(referenceBody.shape());

        for (MeshVertex& v : comparedMeshInOut.vertices) {
            double dev = 0.0;
            try {
                const TopoDS_Vertex vtx = BRepBuilderAPI_MakeVertex(gp_Pnt(v.px, v.py, v.pz));
                distTool.LoadS2(vtx);
                if (distTool.Perform() && distTool.IsDone() && distTool.NbSolution() >= 1) {
                    dev = std::max(0.0, distTool.Value());
                }
            } catch (const Standard_Failure&) {
            }
            v.scalarField = static_cast<float>(dev);
        }
    } catch (const Standard_Failure&) {
    }

    return finalizeScalarStats(comparedMeshInOut, "mm");
}

std::vector<CurvatureCombTooth> AnalysisOps::computeEdgeCurvatureComb(
    const BrepBody& body,
    int edgeIndex,
    int sampleCount,
    double combScaleFactor) {
    std::vector<CurvatureCombTooth> teeth;
    if (body.isNull() || edgeIndex < 1 || edgeIndex > body.edgeCount()) {
        return teeth;
    }

    const int nSamples = std::max(2, sampleCount);
    teeth.reserve(static_cast<std::size_t>(nSamples));

    try {
        const TopoDS_Edge& edge = body.edgeAt(edgeIndex);
        if (edge.IsNull()) {
            return teeth;
        }

        BRepAdaptor_Curve curve(edge);
        const double u0 = curve.FirstParameter();
        const double u1 = curve.LastParameter();
        if (!std::isfinite(u0) || !std::isfinite(u1)) {
            return teeth;
        }

        BRepLProp_CLProps props(curve, 2, 1e-6);
        for (int i = 0; i < nSamples; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(nSamples - 1);
            const double u = u0 + t * (u1 - u0);
            props.SetParameter(u);

            CurvatureCombTooth tooth;
            tooth.curvePoint = fromGpPnt(props.Value());
            tooth.combTipPoint = tooth.curvePoint;
            tooth.curvatureInvMm = 0.0;

            if (props.IsTangentDefined()) {
                const double k = props.Curvature();
                if (std::isfinite(k) && k > 1e-9) {
                    tooth.curvatureInvMm = k;
                    gp_Dir normDir;
                    props.Normal(normDir);
                    const Vec3 nVec{normDir.X(), normDir.Y(), normDir.Z()};
                    tooth.combTipPoint = tooth.curvePoint + nVec * (k * combScaleFactor);
                }
            }

            teeth.push_back(tooth);
        }
    } catch (const Standard_Failure&) {
    }

    return teeth;
}

namespace {

using DiagnosticShapeMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using EdgeFaceMap = NCollection_IndexedDataMap<TopoDS_Shape, NCollection_List<TopoDS_Shape>,
                                             TopTools_ShapeMapHasher>;

bool validSectionFrame(const CoordinateSystem& frame) {
    constexpr double tol = 1e-9;
    return std::isfinite(frame.origin.x) && std::isfinite(frame.origin.y) && std::isfinite(frame.origin.z) &&
           std::abs(frame.xAxis.lengthSq() - 1.0) <= tol && std::abs(frame.yAxis.lengthSq() - 1.0) <= tol &&
           std::abs(frame.zAxis.lengthSq() - 1.0) <= tol && std::abs(frame.xAxis.dot(frame.yAxis)) <= tol &&
           (frame.xAxis.cross(frame.yAxis) - frame.zAxis).length() <= tol;
}

gp_Ax3 sectionAxes(const CoordinateSystem& frame) {
    return gp_Ax3(gp_Pnt(frame.origin.x, frame.origin.y, frame.origin.z),
                  gp_Dir(frame.zAxis.x, frame.zAxis.y, frame.zAxis.z),
                  gp_Dir(frame.xAxis.x, frame.xAxis.y, frame.xAxis.z));
}

Result<TopoDS_Shape> slicePlanarFaces(const TopoDS_Shape& body, const gp_Pln& plane) {
    using Slice = Result<TopoDS_Shape>;
    const TopoDS_Face support = BRepBuilderAPI_MakeFace(plane).Face();
    BRepAlgoAPI_Section cut(body, support, false);
    cut.SetNonDestructive(true);
    cut.ComputePCurveOn2(true);
    cut.Approximation(true);
    cut.Build();
    if (!cut.IsDone() || cut.Shape().IsNull()) {
        return Slice::failure(ErrorCode::InvalidOutput, "OCCT could not intersect the section plane");
    }

    occ::handle<NCollection_HSequence<TopoDS_Shape>> edges = new NCollection_HSequence<TopoDS_Shape>();
    for (TopExp_Explorer it(cut.Shape(), TopAbs_EDGE); it.More(); it.Next()) {
        if (!BRep_Tool::Degenerated(TopoDS::Edge(it.Current()))) edges->Append(it.Current());
    }
    if (edges->IsEmpty()) {
        return Slice::failure(ErrorCode::InvalidOutput, "Section plane does not enclose any material");
    }
    const auto wires = ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, Precision::Confusion(), false);
    BRepAlgo_FaceRestrictor regions;
    regions.Init(support, true, true); // Classify nested wires into outside contours, holes and islands.
    for (int i = 1; i <= wires->Length(); ++i) {
        TopoDS_Wire wire = TopoDS::Wire(wires->Value(i));
        if (!BRep_Tool::IsClosed(wire)) {
            return Slice::failure(ErrorCode::InvalidOutput, "Section contains an open contour");
        }
        regions.Add(wire);
    }
    regions.Perform();
    if (!regions.IsDone() || !regions.More()) {
        return Slice::failure(ErrorCode::InvalidOutput, "Section contours could not be made into faces");
    }
    BRep_Builder builder;
    TopoDS_Compound faces;
    builder.MakeCompound(faces);
    for (; regions.More(); regions.Next()) builder.Add(faces, regions.Current());
    return Slice::success(faces);
}

struct PlanarMoments {
    double area = 0.0;
    Vec2 center;
    double xx = 0.0, yy = 0.0, xy = 0.0;

    // Combine centroidal moments without subtracting two large moments about the frame origin.
    void add(const PlanarMoments& part) {
        if (part.area <= 0.0) return;
        const Vec2 offset = part.center - center;
        const double fraction = part.area / (area + part.area);
        const double transfer = area * fraction;
        xx += part.xx + transfer * offset.y * offset.y;
        yy += part.yy + transfer * offset.x * offset.x;
        xy += part.xy + transfer * offset.x * offset.y;
        center = center + offset * fraction;
        area += part.area;
    }
};

PlanarMoments triangleMoments(const Vec2& a, const Vec2& b, const Vec2& c) {
    PlanarMoments triangle;
    triangle.area = 0.5 * std::abs((b - a).cross(c - a));
    triangle.center = a + ((b - a) + (c - a)) / 3.0;
    // Exact central second moments from degree-two barycentric integration.
    for (const Vec2& p : {a, b, c}) {
        const Vec2 d = p - triangle.center;
        triangle.xx += d.y * d.y;
        triangle.yy += d.x * d.x;
        triangle.xy += d.x * d.y;
    }
    const double weight = triangle.area / 12.0;
    triangle.xx *= weight;
    triangle.yy *= weight;
    triangle.xy *= weight;
    return triangle;
}

PlanarMoments sectionFaceMoments(const TopoDS_Face& localFace) {
    TopLoc_Location location;
    const auto mesh = BRep_Tool::Triangulation(localFace, location);
    PlanarMoments moments;
    if (!mesh.IsNull()) {
        auto uvNode = [&](int index) {
            const gp_Pnt point = mesh->Node(index).Transformed(location.Transformation());
            return Vec2{point.X(), point.Y()};
        };
        for (int i = 1; i <= mesh->NbTriangles(); ++i) {
            int a, b, c;
            mesh->Triangle(i).Get(a, b, c);
            moments.add(triangleMoments(uvNode(a), uvNode(b), uvNode(c)));
        }
    }

    // Chords omit circular segments and can greatly bias a thin annulus. Integrate the
    // original trimmed face adaptively for curved boundaries, in the same local axes.
    for (TopExp_Explorer it(localFace, TopAbs_EDGE); it.More(); it.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(it.Current());
        if (BRep_Tool::Degenerated(edge) || BRepAdaptor_Curve(edge).GetType() == GeomAbs_Line) continue;
        BRepGProp_Face surface(localFace, true);
        BRepGProp_Domain domain(localFace);
        BRepGProp_Sinert props(surface, domain, gp_Pnt(moments.center.x, moments.center.y, 0.0), 1e-10);
        if (!(props.GetEpsilon() < 1e-4)) return {};
        const gp_Pnt center = props.CentreOfMass();
        const gp_Mat inertia = props.MatrixOfInertia();
        return {props.Mass(), {center.X(), center.Y()}, inertia.Value(1, 1),
                inertia.Value(2, 2), -inertia.Value(1, 2)};
    }
    return moments;
}

} // namespace

Result<SectionInertiaReport> AnalysisOps::computeSectionInertia(
    const BrepBody& body, int planarFaceIndex, const std::optional<CoordinateSystem>& slicePlane) {
    using Report = Result<SectionInertiaReport>;
    if (body.isNull() || body.faceCount() == 0) {
        return Report::failure(ErrorCode::InvalidInput, "Section analysis requires a body with faces");
    }
    try {
        TopoDS_Shape sectionShape;
        CoordinateSystem frame = CoordinateSystem::worldXY();
        if (planarFaceIndex >= 1 && planarFaceIndex <= body.faceCount()) {
            const FaceInspectionInfo info = body.inspectFace(planarFaceIndex);
            if (info.kind == AnalyticSurfaceKind::Plane) {
                sectionShape = body.faceAt(planarFaceIndex);
                frame = info.localFrame;
            }
        }
        if (sectionShape.IsNull()) {
            if (slicePlane) {
                frame = *slicePlane;
            } else if (body.isSheetBody()) {
                sectionShape = body.shape();
                frame = body.inspectFace(1).localFrame;
            } else {
                const BoundingBox3D box = body.boundingBox();
                if (!box.valid()) return Report::failure(ErrorCode::InvalidInput, "Empty body bounds");
                frame.origin = box.center();
            }
        }
        if (!validSectionFrame(frame)) {
            return Report::failure(ErrorCode::InvalidInput, "Section frame must be finite, orthonormal and right-handed");
        }
        const gp_Pln plane(sectionAxes(frame));
        if (sectionShape.IsNull()) {
            auto slice = slicePlanarFaces(body.shape(), plane);
            if (!slice.ok()) return Report::failure(slice.code, slice.message);
            sectionShape = *slice.value;
        }
        for (TopExp_Explorer it(sectionShape, TopAbs_FACE); it.More(); it.Next()) {
            const TopoDS_Face& face = TopoDS::Face(it.Current());
            const double tol = std::max(Precision::Confusion(), BRep_Tool::Tolerance(face));
            const auto geometry = BRep_Tool::Surface(face);
            if (geometry.IsNull()) return Report::failure(ErrorCode::InvalidInput, "Section face has no surface geometry");
            GeomLib_IsPlanarSurface surface(geometry, tol);
            if (!surface.IsPlanar() ||
                !surface.Plan().Axis().Direction().IsParallel(plane.Axis().Direction(), Precision::Angular()) ||
                !plane.Contains(surface.Plan().Location(), tol)) {
                return Report::failure(ErrorCode::InvalidInput, "Section profile faces must lie in one plane");
            }
        }

        // Mesh an independent preview. Use a nearby origin for integration even when the
        // caller's plane origin is far from the components of the section.
        sectionShape = BRepBuilderAPI_Copy(sectionShape).Shape();
        BRepMesh_IncrementalMesh mesher(sectionShape, 0.02, false, 0.02);
        TopExp_Explorer firstVertex(sectionShape, TopAbs_VERTEX);
        if (!mesher.IsDone() || !firstVertex.More()) {
            return Report::failure(ErrorCode::InvalidOutput, "Section face meshing failed");
        }
        CoordinateSystem integrationFrame = frame;
        const Vec3 anchor = fromGpPnt(BRep_Tool::Pnt(TopoDS::Vertex(firstVertex.Current())));
        integrationFrame.origin = anchor - frame.zAxis * (anchor - frame.origin).dot(frame.zAxis);
        gp_Trsf toLocal;
        toLocal.SetTransformation(sectionAxes(integrationFrame));
        const TopoDS_Shape local = sectionShape.Moved(TopLoc_Location(toLocal));

        PlanarMoments total;
        DiagnosticShapeMap faces;
        TopExp::MapShapes(local, TopAbs_FACE, faces);
        for (const TopoDS_Shape& face : faces) {
            const PlanarMoments part = sectionFaceMoments(TopoDS::Face(face));
            if (!(part.area > 0.0) || !std::isfinite(part.area)) {
                return Report::failure(ErrorCode::InvalidOutput, "Section contains an unmeasurable face");
            }
            total.add(part);
        }
        if (!(total.area > 0.0 && total.xx > 0.0 && total.yy > 0.0) ||
            !std::isfinite(total.area) || !std::isfinite(total.xx + total.yy) || !std::isfinite(total.xy)) {
            return Report::failure(ErrorCode::InvalidOutput, "Section has no finite area or inertia");
        }

        // Only boundary edges contribute to perimeter. Shared edges inside a sheet do not.
        EdgeFaceMap owners;
        TopExp::MapShapesAndAncestors(local, TopAbs_EDGE, TopAbs_FACE, owners);
        double perimeter = 0.0;
        for (int i = 1; i <= owners.Extent(); ++i) {
            if (owners(i).Extent() != 1) continue;
            const TopoDS_Edge& edge = TopoDS::Edge(owners.FindKey(i));
            if (BRep_Tool::Degenerated(edge) || BRep_Tool::IsClosed(edge, TopoDS::Face(owners(i).First()))) continue;
            GProp_GProps length;
            BRepGProp::LinearProperties(edge, length);
            perimeter += length.Mass();
        }
        Bnd_Box bounds;
        BRepBndLib::AddOptimal(local, bounds, false, false);
        const double xMax = std::max(total.center.x - bounds.GetXMin(), bounds.GetXMax() - total.center.x);
        const double yMax = std::max(total.center.y - bounds.GetYMin(), bounds.GetYMax() - total.center.y);
        if (!(xMax > 0.0 && yMax > 0.0)) return Report::failure(ErrorCode::InvalidOutput, "Degenerate section bounds");

        SectionInertiaReport report;
        report.sectionFaceBody = BrepBody(sectionShape);
        report.areaMm2 = total.area;
        report.perimeterMm = perimeter;
        report.centroidWorld = integrationFrame.toWorld(total.center);
        report.centroidUV = frame.projectToUV(report.centroidWorld);
        report.IxxMm4 = total.xx;
        report.IyyMm4 = total.yy;
        report.IxyMm4 = total.xy;
        report.polarJzMm4 = total.xx + total.yy;
        const double halfDifference = 0.5 * (total.xx - total.yy);
        const double spread = std::hypot(halfDifference, total.xy);
        report.ImaxPrincipalMm4 = 0.5 * report.polarJzMm4 + spread;
        // det/Imax avoids cancellation for a long slender section.
        report.IminPrincipalMm4 = std::max(0.0, std::fma(total.xx, total.yy, -total.xy * total.xy) /
                                                   report.ImaxPrincipalMm4);
        report.principalAngleDeg = spread > 1e-14 * report.polarJzMm4
            ? 0.5 * std::atan2(-total.xy, halfDifference) * kRadToDeg : 0.0;
        report.sectionModulusWxMm3 = total.xx / yMax;
        report.sectionModulusWyMm3 = total.yy / xMax;
        report.radiusOfGyrationRxMm = std::sqrt(total.xx / total.area);
        report.radiusOfGyrationRyMm = std::sqrt(total.yy / total.area);
        report.valid = true;
        return Report::success(std::move(report));
    } catch (const Standard_Failure& ex) {
        return Report::failure(ErrorCode::InvalidOutput, ex.GetMessageString() ? ex.GetMessageString() : "OCCT section analysis failed");
    }
}

ExamineGeometryReport AnalysisOps::examineGeometry(const BrepBody& body, double tinyEdgeThresholdMm,
                                                   double tinyFaceAreaThresholdMm2) {
    using Kind = GeometryDefectItem::DefectKind;
    ExamineGeometryReport report;
    int selfIntersectCount = 0;
    auto invalid = [&](SubshapeKind kind, int index, const Vec3& point, const char* reason) {
        report.defects.push_back({Kind::InvalidTopology, kind, index, point, 0.0, reason});
        ++report.invalidShapeCount;
    };
    try {
        if (body.isNull()) {
            report.bRepCheckValid = false;
            invalid(SubshapeKind::Solid, 0, {}, "输入模型为空，无法检查拓扑。");
        } else {
            const BRepCheck_Analyzer analyzer(body.shape(), false);
            report.bRepCheckValid = analyzer.IsValid();

            // Topological validity alone does not detect crossings between otherwise valid faces.
            BOPAlgo_ArgumentAnalyzer intersections;
            intersections.SetShape1(body.shape());
            intersections.SelfInterMode() = true;
            intersections.Perform();
            DiagnosticShapeMap intersecting;
            bool complete = !intersections.HasErrors();
            for (const auto& fault : intersections.GetCheckResult()) {
                if (fault.GetCheckStatus() == BOPAlgo_SelfIntersect) {
                    for (const auto& shape : fault.GetFaultyShapes1()) intersecting.Add(shape);
                } else {
                    complete = false;
                }
            }
            auto recordChecks = [&](const TopoDS_Shape& shape, SubshapeKind kind, int index, const Vec3& location) {
                if (!report.bRepCheckValid && !analyzer.IsValid(shape)) {
                    invalid(kind, index, location, "该子形状未通过 B-Rep 拓扑检查。");
                }
                if (intersecting.Contains(shape)) {
                    report.defects.push_back({Kind::SelfIntersection, kind, index, location, 0.0,
                                              "该子形状参与几何自相交。"});
                    ++selfIntersectCount;
                }
            };

            EdgeFaceMap owners;
            TopExp::MapShapesAndAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, owners);
            for (int i = 1; i <= body.edgeCount(); ++i) {
                const TopoDS_Edge& edge = body.edgeAt(i);
                const EdgeInspectionInfo info = body.inspectEdge(i);
                const bool degenerate = BRep_Tool::Degenerated(edge);
                Vec3 point = info.midPt;
                if (degenerate) {
                    const TopoDS_Vertex pole = TopExp::FirstVertex(edge);
                    if (!pole.IsNull()) point = fromGpPnt(BRep_Tool::Pnt(pole));
                }
                recordChecks(edge, SubshapeKind::Edge, i, point);
                const auto& adjacent = owners.FindFromKey(edge);
                if (!degenerate && adjacent.Extent() == 1 && !BRep_Tool::IsClosed(edge, TopoDS::Face(adjacent.First()))) {
                    report.defects.push_back({Kind::OpenFreeEdge, SubshapeKind::Edge, i, point, info.lengthMm,
                                              "自由边仅连接一个面，构成开放边界。"});
                    ++report.openFreeEdgeCount;
                }
                if (info.lengthMm < tinyEdgeThresholdMm) {
                    report.defects.push_back({Kind::TinySliverEdge, SubshapeKind::Edge, i, point, info.lengthMm,
                                              degenerate ? "参数退化边，几何长度为零。" : "边长低于微小边阈值。"});
                    ++report.tinyEdgeCount;
                }
            }
            for (int i = 1; i <= body.faceCount(); ++i) {
                const FaceInspectionInfo info = body.inspectFace(i);
                recordChecks(body.faceAt(i), SubshapeKind::Face, i, info.centroid);
                if (info.areaMm2 < tinyFaceAreaThresholdMm2) {
                    report.defects.push_back({Kind::TinySliverFace, SubshapeKind::Face, i, info.centroid, info.areaMm2,
                                              "面面积低于微小面阈值。"});
                    ++report.tinyFaceCount;
                }
            }
            if (!intersecting.IsEmpty() || !report.bRepCheckValid) {
                for (int i = 1; i <= body.vertexCount(); ++i) {
                    recordChecks(body.vertexAt(i), SubshapeKind::Vertex, i, body.vertexPoint(i));
                }
                DiagnosticShapeMap solids;
                TopExp::MapShapes(body.shape(), TopAbs_SOLID, solids);
                for (int i = 1; i <= solids.Extent(); ++i) {
                    if (intersecting.Contains(solids(i))) {
                        recordChecks(solids(i), SubshapeKind::Solid, i, BrepBody(solids(i)).boundingBox().center());
                    }
                }
            }
            if (!report.bRepCheckValid && report.invalidShapeCount == 0) {
                invalid(SubshapeKind::Solid, 0, {}, "模型整体拓扑无效，请检查壳体闭合性与方向。");
            }
            if (!complete) invalid(SubshapeKind::Solid, 0, {}, "自相交检查未能完成，无法确认几何完整性。");
            report.isClosedWatertightSolid = report.bRepCheckValid && report.openFreeEdgeCount == 0 && body.isValidSolid();
        }
    } catch (const Standard_Failure&) {
        report.bRepCheckValid = false;
        invalid(SubshapeKind::Solid, 0, {}, "几何内核无法完成模型检查。");
    }
    report.passedClean = report.defects.empty() && report.bRepCheckValid;
    std::ostringstream summary;
    summary << "几何检查" << (report.passedClean ? "通过" : "未通过")
            << "。B-Rep 拓扑" << (report.bRepCheckValid ? "有效" : "无效")
            << "，" << (report.isClosedWatertightSolid ? "为闭合水密实体" : "未确认为闭合水密实体")
            << "。自由边 " << report.openFreeEdgeCount << " 条，微小边 " << report.tinyEdgeCount
            << " 条（边长 < " << tinyEdgeThresholdMm << " mm），微小面 " << report.tinyFaceCount
            << " 个（面积 < " << tinyFaceAreaThresholdMm2 << " mm²），拓扑异常 " << report.invalidShapeCount
            << " 项，自相交涉及 " << selfIntersectCount << " 个子形状。";
    report.summaryReportZh = summary.str();
    return report;
}

namespace {

bool sampleFaceRadii(const TopoDS_Face& face, const BRepAdaptor_Surface& surface, int faceIndex,
                     MinimumRadiusReport& report) {
    double uMin, uMax, vMin, vMax;
    BRepTools::UVBounds(face, uMin, uMax, vMin, vMax);
    if (!(uMin < uMax && vMin < vMax) || Precision::IsInfinite(uMin) || Precision::IsInfinite(uMax) ||
        Precision::IsInfinite(vMin) || Precision::IsInfinite(vMax)) return false;

    const double orientation = face.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0;
    bool evaluated = false;
    bool hasConcaveDirection = false;
    auto recordRadius = [&](double radius, bool concave, const gp_Pnt& point) {
        if (report.minOverallFaceIndex == 0 || radius < report.minOverallRadiusMm) {
            report.minOverallRadiusMm = radius;
            report.minOverallFaceIndex = faceIndex;
        }
        if (concave && (!report.foundConcave || radius < report.minConcaveRadiusMm)) {
            report.foundConcave = true;
            report.minConcaveRadiusMm = radius;
            report.minConcaveFaceIndex = faceIndex;
            report.minConcavePointWorld = fromGpPnt(point);
        }
        hasConcaveDirection |= concave;
    };
    auto sample = [&](const gp_Pnt2d& uv) {
        try {
            BRepLProp_SLProps props(surface, uv.X(), uv.Y(), 2, 1e-6);
            if (!props.IsNormalDefined() || !props.IsCurvatureDefined()) return;
            const double kMin = props.MinCurvature(), kMax = props.MaxCurvature();
            if (!std::isfinite(kMin) || !std::isfinite(kMax)) return;
            evaluated = true;
            const double flat = 64.0 * std::numeric_limits<double>::epsilon() *
                                std::max(std::abs(kMin), std::abs(kMax));
            for (double k : {kMin, kMax}) {
                if (std::abs(k) <= flat) continue;
                const double radius = 1.0 / std::abs(k);
                if (!std::isfinite(radius)) continue;
                // OCCT uses N dot D2. Positive oriented curvature bends toward the
                // outward normal (toward the cutter), e.g. a reversed cylindrical bore.
                recordRadius(radius, orientation * k > 0.0, props.Value());
            }
        } catch (const Standard_Failure&) {
            // Derivatives can be singular at poles or knots. Continue on the same trimmed face.
        }
    };

    // A UV bounding rectangle can contain holes or very little of a trimmed blend.
    // Sample its actual trimming curves as well as classified points in its interior.
    constexpr int intervals = 24;
    const bool constant = surface.GetType() == GeomAbs_Cylinder || surface.GetType() == GeomAbs_Sphere;
    BRepTopAdaptor_FClass2d classifier(TopoDS::Face(face.Oriented(TopAbs_FORWARD)), Precision::PConfusion());
    for (int i = 0; i <= intervals; ++i) {
        const double u = std::lerp(uMin, uMax, double(i) / intervals);
        for (int j = 0; j <= intervals; ++j) {
            const gp_Pnt2d uv(u, std::lerp(vMin, vMax, double(j) / intervals));
            const TopAbs_State state = classifier.Perform(uv, false);
            if (state == TopAbs_IN || state == TopAbs_ON) sample(uv);
            if (constant && evaluated) return true;
        }
    }
    for (TopExp_Explorer it(face, TopAbs_EDGE); it.More(); it.Next()) {
        double first, last;
        const auto trim = BRep_Tool::CurveOnSurface(TopoDS::Edge(it.Current()), face, first, last);
        if (trim.IsNull() || Precision::IsInfinite(first) || Precision::IsInfinite(last)) continue;
        for (int i = 0; i <= intervals; ++i) {
            sample(trim->Value(std::lerp(first, last, double(i) / intervals)));
            if (constant && evaluated) return true;
        }
    }
    // Curvature is singular at a cone apex. A face trimmed all the way to that vertex
    // has limiting radius zero, regardless of the spacing of the regular samples.
    if (evaluated && surface.GetType() == GeomAbs_Cone) {
        const gp_Pnt apex = surface.Cone().Apex();
        for (TopExp_Explorer it(face, TopAbs_VERTEX); it.More(); it.Next()) {
            if (BRep_Tool::Pnt(TopoDS::Vertex(it.Current())).Distance(apex) <= Precision::Confusion()) {
                recordRadius(0.0, hasConcaveDirection, apex);
                break;
            }
        }
    }
    return evaluated;
}

} // namespace

MinimumRadiusReport AnalysisOps::computeMinimumRadiusCheck(const BrepBody& body) {
    MinimumRadiusReport report;
    if (body.isNull()) {
        report.summaryZh = "输入模型为空，无法检查加工半径。";
        return report;
    }
    int unavailable = 0;
    for (int i = 1; i <= body.faceCount(); ++i) {
        try {
            const TopoDS_Face& face = body.faceAt(i);
            const BRepAdaptor_Surface surface(face);
            switch (surface.GetType()) {
                case GeomAbs_Cylinder:
                case GeomAbs_Torus:
                case GeomAbs_Sphere:
                case GeomAbs_Cone:
                case GeomAbs_BSplineSurface:
                case GeomAbs_BezierSurface:
                    if (!sampleFaceRadii(face, surface, i, report)) ++unavailable;
                    break;
                default: break;
            }
        } catch (const Standard_Failure&) {
            ++unavailable;
        }
    }
    std::ostringstream summary;
    if (report.foundConcave) {
        report.maxRecommendedEndmillDiaMm = 2.0 * report.minConcaveRadiusMm;
        summary << "采样最小凹半径为 " << report.minConcaveRadiusMm << " mm，位于面 " << report.minConcaveFaceIndex
                << "。按该半径推荐的立铣刀直径上限为 " << report.maxRecommendedEndmillDiaMm << " mm。";
    } else {
        summary << "采样范围内未发现凹曲率。";
    }
    if (report.minOverallFaceIndex > 0) {
        summary << "全部采样点的最小曲率半径为 " << report.minOverallRadiusMm << " mm，位于面 "
                << report.minOverallFaceIndex << "。";
    }
    if (report.minOverallFaceIndex > 0 && report.minOverallRadiusMm == 0.0) {
        summary << "圆锥尖点处按极限半径 0 mm 计。";
    }
    if (unavailable > 0) summary << "有 " << unavailable << " 个曲面未能完成曲率采样。";
    report.summaryZh = summary.str();
    return report;
}

// ============================================================================
// CadExchange Helpers & Implementation
// ============================================================================

namespace {

std::string readLabelName(const TDF_Label& label) {
    occ::handle<TDataStd_Name> nameAttr;
    if (label.FindAttribute(TDataStd_Name::GetID(), nameAttr) && !nameAttr.IsNull()) {
        const auto& name = nameAttr->Get();
        std::string utf8(static_cast<std::size_t>(name.LengthOfCString()) + 1, '\0');
        char* buffer = utf8.data();
        utf8.resize(static_cast<std::size_t>(name.ToUTF8CString(buffer)));
        return utf8;
    }
    return {};
}

constexpr XCAFDoc_ColorType kStepColorTypes[] = {XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv};

ColorRgba fromXcafColor(const Quantity_ColorRGBA& color) {
    double r, g, b;
    color.GetRGB().Values(r, g, b, Quantity_TOC_sRGB);
    return {static_cast<float>(r), static_cast<float>(g), static_cast<float>(b), color.Alpha()};
}

template<class LabelOrShape>
std::optional<ColorRgba> readXcafColor(const occ::handle<XCAFDoc_ColorTool>& tool, const LabelOrShape& target) {
    Quantity_ColorRGBA color;
    for (const auto type : kStepColorTypes) {
        if (tool->GetColor(target, type, color)) return fromXcafColor(color);
    }
    return std::nullopt;
}

std::optional<ColorRgba> readSubshapeColor(const occ::handle<XCAFDoc_ShapeTool>& shapes,
                                            const occ::handle<XCAFDoc_ColorTool>& colors,
                                            const TDF_Label& prototype, const TopoDS_Shape& subshape) {
    TDF_Label subLabel;
    if (shapes->FindSubShape(prototype, subshape, subLabel)) {
        if (auto color = readXcafColor(colors, subLabel)) return color;
    }
    return readXcafColor(colors, subshape);
}

void collectStepBody(const occ::handle<XCAFDoc_ShapeTool>& shapes,
                     const occ::handle<XCAFDoc_ColorTool>& colors, const TDF_Label& prototype,
                     const TopoDS_Shape& shape, const TopLoc_Location& location, const std::string& name,
                     std::optional<ColorRgba> color, const std::optional<ColorRgba>& inheritedColor,
                     bool instanceOverride, std::vector<ImportedStepItem>& items) {
    if (!color) color = readSubshapeColor(shapes, colors, prototype, shape);
    if (!instanceOverride && (shape.ShapeType() == TopAbs_COMPOUND || shape.ShapeType() == TopAbs_COMPSOLID)) {
        // A STEP product can contain independently styled bodies under one shape label.
        const auto firstIndex = items.size();
        for (TopoDS_Iterator child(shape); child.More(); child.Next()) {
            collectStepBody(shapes, colors, prototype, child.Value(), location, name, {},
                            color ? color : inheritedColor, false, items);
        }
        if (items.size() == firstIndex) return;
        const auto& first = items[firstIndex];
        const bool uniform = std::all_of(items.begin() + firstIndex, items.end(), [&](const ImportedStepItem& item) {
            return item.hasColor == first.hasColor && item.color.r == first.color.r &&
                   item.color.g == first.color.g && item.color.b == first.color.b && item.color.a == first.color.a;
        });
        if (!uniform) return;
        // Keep one product/body for a compound with uniform appearance.
        items.resize(firstIndex + 1);
        items.back().body = BrepBody(shape.Moved(location));
        return;
    }
    if (!color) {
        for (TopExp_Explorer face(shape, TopAbs_FACE); face.More() && !color; face.Next()) {
            color = readSubshapeColor(shapes, colors, prototype, face.Current());
        }
    }
    if (!color) color = inheritedColor;
    ImportedStepItem item;
    item.name = name.empty() ? ("Part_" + std::to_string(items.size() + 1)) : name;
    item.body = BrepBody(shape.Moved(location));
    if (color) {
        item.color = *color;
        item.hasColor = true;
    }
    items.push_back(std::move(item));
}

void collectXcafItemsRecursive(const occ::handle<XCAFDoc_ShapeTool>& shapes,
                               const occ::handle<XCAFDoc_ColorTool>& colors, const TDF_Label& label,
                               const TopLoc_Location& parentLocation, const std::string& inheritedName,
                               const std::optional<ColorRgba>& inheritedColor, std::vector<ImportedStepItem>& items) {
    TDF_Label prototype = label;
    TopLoc_Location location = parentLocation;
    auto color = readXcafColor(colors, label);
    bool instanceOverride = false;
    std::string name = readLabelName(label);
    if (XCAFDoc_ShapeTool::IsReference(label) && XCAFDoc_ShapeTool::GetReferredShape(label, prototype)) {
        location = parentLocation * XCAFDoc_ShapeTool::GetLocation(label);
        const TopoDS_Shape instance = XCAFDoc_ShapeTool::GetShape(label).Moved(parentLocation);
        Quantity_ColorRGBA instanceColor;
        for (const auto type : kStepColorTypes) {
            if (colors->GetInstanceColor(instance, type, instanceColor)) {
                color = fromXcafColor(instanceColor);
                break;
            }
        }
        instanceOverride = color.has_value();
        if (!color) color = readXcafColor(colors, prototype);
        if (name.empty() || name.starts_with("=>[")) name = readLabelName(prototype);
    }
    if (name.empty() || name.starts_with("=>[")) name = inheritedName;
    NCollection_Sequence<TDF_Label> children;
    if (XCAFDoc_ShapeTool::IsAssembly(prototype) && XCAFDoc_ShapeTool::GetComponents(prototype, children, false)
        && !children.IsEmpty()) {
        for (const auto& child : children) {
            collectXcafItemsRecursive(shapes, colors, child, location, name, color ? color : inheritedColor, items);
        }
        return;
    }
    const TopoDS_Shape shape = XCAFDoc_ShapeTool::GetShape(prototype);
    if (!shape.IsNull()) {
        collectStepBody(shapes, colors, prototype, shape, location, name, color, inheritedColor, instanceOverride, items);
    }
}

std::string sanitizeObjToken(const std::string& raw, std::size_t fallbackIdx) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char ch : raw) {
        if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
            (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') {
            out.push_back(static_cast<char>(ch));
        } else if (ch == ' ' || ch == '.' || ch == '/' || ch == '\\') {
            out.push_back('_');
        }
    }
    if (out.empty()) {
        out = "item_" + std::to_string(fallbackIdx + 1);
    }
    return out;
}

} // namespace

Result<std::vector<ImportedStepItem>> CadExchange::importStep(const std::string& filePath) {
    if (filePath.empty() || !std::filesystem::exists(toFsPath(filePath))) {
        return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::IoError, "STEP file does not exist: " + filePath);
    }

    try {
        STEPControl_Controller::Init();

        // 1. Primary path: XCAF STEP reader preserving part names, hierarchy, and colors
        occ::handle<XCAFApp_Application> app = XCAFApp_Application::GetApplication();
        occ::handle<TDocStd_Document> doc;
        app->NewDocument("MDTV-XCAF", doc);

        STEPCAFControl_Reader cafReader;
        cafReader.SetColorMode(true);
        cafReader.SetNameMode(true);
        cafReader.SetLayerMode(true);

        if (cafReader.ReadFile(filePath.c_str()) == IFSelect_RetDone && cafReader.Transfer(doc)) {
            occ::handle<XCAFDoc_ShapeTool> shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
            occ::handle<XCAFDoc_ColorTool> colorTool = XCAFDoc_DocumentTool::ColorTool(doc->Main());

            NCollection_Sequence<TDF_Label> freeLabels;
            shapeTool->GetFreeShapes(freeLabels);

            std::vector<ImportedStepItem> items;
            for (int i = 1; i <= freeLabels.Length(); ++i) {
                collectXcafItemsRecursive(
                    shapeTool,
                    colorTool,
                    freeLabels.Value(i),
                    TopLoc_Location(),
                    {},
                    std::nullopt,
                    items);
            }
            if (!doc.IsNull()) {
                app->Close(doc);
            }
            if (!items.empty()) {
                return Result<std::vector<ImportedStepItem>>::success(std::move(items));
            }
        } else if (!doc.IsNull()) {
            app->Close(doc);
        }

        // 2. Fallback path: plain STEPControl_Reader
        STEPControl_Reader plainReader;
        if (plainReader.ReadFile(filePath.c_str()) != IFSelect_RetDone) {
            return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::IoError, "Failed to parse STEP file");
        }
        plainReader.TransferRoots();
        const int nbShapes = plainReader.NbShapes();
        std::vector<ImportedStepItem> fallbackItems;
        for (int i = 1; i <= nbShapes; ++i) {
            const TopoDS_Shape sh = plainReader.Shape(i);
            if (sh.IsNull()) continue;
            ImportedStepItem item;
            item.name = "STEP_Body_" + std::to_string(i);
            item.body = BrepBody(sh);
            fallbackItems.push_back(std::move(item));
        }

        if (fallbackItems.empty()) {
            return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::InvalidOutput, "STEP file contained no valid B-Rep shapes");
        }
        return Result<std::vector<ImportedStepItem>>::success(std::move(fallbackItems));
    } catch (const Standard_Failure& ex) {
        return Result<std::vector<ImportedStepItem>>::failure(
            ErrorCode::IoError,
            std::string("OCCT STEP import exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    }
}

ErrorCode CadExchange::exportStep(
    const std::string& filePath,
    const std::vector<ImportedStepItem>& items,
    StepSchemaVersion schema,
    std::string* errorOut) {
    if (filePath.empty() || items.empty()) {
        if (errorOut) *errorOut = "Empty STEP output path or item list";
        return ErrorCode::InvalidInput;
    }
    if (!ensureParentDirectory(filePath, errorOut)) {
        return ErrorCode::IoError;
    }

    const char* schemaStr = "AP242DIS";
    DESTEP_Parameters::WriteMode_StepSchema schemaMode = DESTEP_Parameters::WriteMode_StepSchema_AP242DIS;
    switch (schema) {
        case StepSchemaVersion::AP203:
            schemaStr = "AP203";
            schemaMode = DESTEP_Parameters::WriteMode_StepSchema_AP203;
            break;
        case StepSchemaVersion::AP214:
            schemaStr = "AP214CD";
            schemaMode = DESTEP_Parameters::WriteMode_StepSchema_AP214CD;
            break;
        case StepSchemaVersion::AP242:
            schemaStr = "AP242DIS";
            schemaMode = DESTEP_Parameters::WriteMode_StepSchema_AP242DIS;
            break;
    }

    try {
        STEPControl_Controller::Init();
        Interface_Static::SetCVal("write.step.schema", schemaStr);
        Interface_Static::SetCVal("write.step.unit", "MM");

        std::vector<std::pair<const ImportedStepItem*, BrepBody>> placedBodies;
        for (const ImportedStepItem& item : items) {
            if (item.body.isNull()) continue;
            BrepBody placed = isRigidIdentity(item.placement) ? item.body : item.body.transformed(item.placement);
            if (!placed.isNull()) {
                placedBodies.emplace_back(&item, std::move(placed));
            }
        }
        if (placedBodies.empty()) {
            if (errorOut) *errorOut = "No non-null B-Rep bodies to export";
            return ErrorCode::InvalidInput;
        }

        // 1. Primary path: XCAF STEP writer preserving names and RGB colors
        occ::handle<XCAFApp_Application> app = XCAFApp_Application::GetApplication();
        occ::handle<TDocStd_Document> doc;
        app->NewDocument("MDTV-XCAF", doc);

        occ::handle<XCAFDoc_ShapeTool> shapeTool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        occ::handle<XCAFDoc_ColorTool> colorTool = XCAFDoc_DocumentTool::ColorTool(doc->Main());

        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> writtenShapes;
        for (std::size_t idx = 0; idx < placedBodies.size(); ++idx) {
            const ImportedStepItem& src = *placedBodies[idx].first;
            TopoDS_Shape sh = placedBodies[idx].second.shape();
            if (writtenShapes.Contains(sh)) sh = BRepBuilderAPI_Copy(sh).Shape();
            writtenShapes.Add(sh);

            const TDF_Label shapeLabel = shapeTool->AddShape(sh, false, false);
            const std::string partName = src.name.empty() ? ("Part_" + std::to_string(idx + 1)) : src.name;
            TDataStd_Name::Set(shapeLabel, TCollection_ExtendedString(partName.c_str(), true));

            if (src.hasColor) {
                const Quantity_Color qCol(
                    std::clamp(static_cast<double>(src.color.r), 0.0, 1.0),
                    std::clamp(static_cast<double>(src.color.g), 0.0, 1.0),
                    std::clamp(static_cast<double>(src.color.b), 0.0, 1.0),
                    Quantity_TOC_sRGB);
                const Quantity_ColorRGBA rgba(qCol, std::clamp(src.color.a, 0.0f, 1.0f));
                colorTool->SetColor(shapeLabel, rgba, XCAFDoc_ColorGen);
                colorTool->SetColor(shapeLabel, rgba, XCAFDoc_ColorSurf);
            }
        }
        shapeTool->UpdateAssemblies();

        DESTEP_Parameters stepParams;
        stepParams.InitFromStatic();
        stepParams.WriteSchema = schemaMode;
        stepParams.WriteUnit = UnitsMethods_LengthUnit_Millimeter;
        stepParams.WriteColor = true;
        stepParams.WriteName = true;

        STEPCAFControl_Writer cafWriter;
        cafWriter.SetColorMode(true);
        cafWriter.SetNameMode(true);

        const bool cafOk = cafWriter.Transfer(doc, stepParams, STEPControl_AsIs) &&
                           (cafWriter.Write(filePath.c_str()) == IFSelect_RetDone);
        if (!doc.IsNull()) {
            app->Close(doc);
        }
        if (cafOk) {
            return ErrorCode::Ok;
        }
        if (std::any_of(placedBodies.begin(), placedBodies.end(), [](const auto& entry) {
                return entry.first->hasColor;
            })) {
            if (errorOut) *errorOut = "XCAF could not write the colored STEP exchange";
            return ErrorCode::IoError;
        }

        // 2. Fallback path: STEPControl_Writer
        STEPControl_Writer plainWriter;
        Interface_Static::SetCVal("write.step.schema", schemaStr);
        for (const auto& entry : placedBodies) {
            if (plainWriter.Transfer(entry.second.shape(), STEPControl_AsIs, stepParams) != IFSelect_RetDone) {
                if (errorOut) *errorOut = "STEPControl_Writer shape transfer failed";
                return ErrorCode::IoError;
            }
        }
        if (plainWriter.Write(filePath.c_str()) != IFSelect_RetDone) {
            if (errorOut) *errorOut = "STEPControl_Writer failed writing output file";
            return ErrorCode::IoError;
        }
        return ErrorCode::Ok;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT STEP export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    }
}

Result<std::vector<ImportedStepItem>> CadExchange::importIges(const std::string& filePath) {
    if (filePath.empty() || !std::filesystem::exists(toFsPath(filePath))) {
        return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::IoError, "IGES file does not exist: " + filePath);
    }

    try {
        IGESControl_Controller::Init();
        IGESControl_Reader reader;
        if (reader.ReadFile(filePath.c_str()) != IFSelect_RetDone) {
            return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::IoError, "Failed to read IGES file");
        }
        reader.TransferRoots();
        const int nbShapes = reader.NbShapes();

        std::vector<ImportedStepItem> items;
        for (int i = 1; i <= nbShapes; ++i) {
            const TopoDS_Shape sh = reader.Shape(i);
            if (sh.IsNull()) continue;
            ImportedStepItem item;
            item.name = "IGES_Body_" + std::to_string(i);
            item.body = BrepBody(sh);
            items.push_back(std::move(item));
        }

        if (items.empty()) {
            const TopoDS_Shape one = reader.OneShape();
            if (!one.IsNull()) {
                ImportedStepItem item;
                item.name = "IGES_Body_1";
                item.body = BrepBody(one);
                items.push_back(std::move(item));
            }
        }

        if (items.empty()) {
            return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::InvalidOutput, "IGES file contained no shapes");
        }
        return Result<std::vector<ImportedStepItem>>::success(std::move(items));
    } catch (const Standard_Failure& ex) {
        return Result<std::vector<ImportedStepItem>>::failure(
            ErrorCode::IoError,
            std::string("OCCT IGES import exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    }
}

ErrorCode CadExchange::exportIges(
    const std::string& filePath,
    const std::vector<ImportedStepItem>& items,
    std::string* errorOut) {
    if (filePath.empty() || items.empty()) {
        if (errorOut) *errorOut = "Empty IGES output path or item list";
        return ErrorCode::InvalidInput;
    }
    if (!ensureParentDirectory(filePath, errorOut)) {
        return ErrorCode::IoError;
    }

    try {
        IGESControl_Controller::Init();
        // Mode 1 = IGES 5.3 Manifold Solid B-Rep entities
        IGESControl_Writer writer("MM", 1);
        int addedCount = 0;

        for (const ImportedStepItem& item : items) {
            if (item.body.isNull()) continue;
            const BrepBody placed = isRigidIdentity(item.placement) ? item.body : item.body.transformed(item.placement);
            if (!placed.isNull() && writer.AddShape(placed.shape())) {
                ++addedCount;
            }
        }

        if (addedCount == 0) {
            if (errorOut) *errorOut = "No valid B-Rep shapes added to IGES writer";
            return ErrorCode::InvalidInput;
        }

        writer.ComputeModel();
        if (!writer.Write(filePath.c_str())) {
            if (errorOut) *errorOut = "Failed writing IGES output file";
            return ErrorCode::IoError;
        }
        return ErrorCode::Ok;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT IGES export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    }
}

Result<BrepBody> CadExchange::importBrep(const std::string& filePath) {
    if (filePath.empty() || !std::filesystem::exists(toFsPath(filePath))) {
        return Result<BrepBody>::failure(ErrorCode::IoError, "BREP file does not exist: " + filePath);
    }

    try {
        TopoDS_Shape sh;
        BRep_Builder builder;
        std::ifstream ifs(toFsPath(filePath), std::ios::in | std::ios::binary);
        if (!ifs.is_open()) {
            return Result<BrepBody>::failure(ErrorCode::IoError, "Cannot open BREP file for reading");
        }
        BRepTools::Read(sh, ifs, builder);
        if (sh.IsNull()) {
            if (!BRepTools::Read(sh, filePath.c_str(), builder) || sh.IsNull()) {
                return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "BREP file contained null shape");
            }
        }
        return Result<BrepBody>::success(BrepBody(sh));
    } catch (const Standard_Failure& ex) {
        return Result<BrepBody>::failure(
            ErrorCode::IoError,
            std::string("OCCT BREP import exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    }
}

ErrorCode CadExchange::exportBrep(const std::string& filePath, const BrepBody& body, std::string* errorOut) {
    if (filePath.empty() || body.isNull()) {
        if (errorOut) *errorOut = "Empty file path or null B-Rep body";
        return ErrorCode::InvalidInput;
    }
    if (!ensureParentDirectory(filePath, errorOut)) {
        return ErrorCode::IoError;
    }

    try {
        std::ofstream ofs(toFsPath(filePath), std::ios::out | std::ios::binary | std::ios::trunc);
        if (!ofs.is_open()) {
            if (errorOut) *errorOut = "Cannot open BREP file for writing";
            return ErrorCode::IoError;
        }
        BRepTools::Write(body.shape(), ofs);
        ofs.flush();
        if (ofs.fail()) {
            if (errorOut) *errorOut = "Stream error while writing BREP file";
            return ErrorCode::IoError;
        }
        return ErrorCode::Ok;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT BREP export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    }
}

namespace {
constexpr double kMeshWeldTolerance = 1e-5;
constexpr int kMaxPlanarMeshTriangles = 2500;
using TriangleIndices = std::array<int, 3>;
using MeshImportResult = Result<std::vector<ImportedStepItem>>;

// A spatial index finds nearby points across cell boundaries. Distances and
// stored coordinates stay in double precision even for translated OBJ parts.
struct MeshNodeInspector {
    using Target = int;
    using Point = gp_XYZ;
    static constexpr int Dimension = 3;
    static double Coord(int axis, const Point& point) { return point.Coord(axis + 1); }

    std::vector<gp_Pnt> nodes;
    gp_Pnt query;
    int match = 0;
    NCollection_CellFilter_Action Inspect(int index) {
        if (query.SquareDistance(nodes[index - 1]) <= kMeshWeldTolerance * kMeshWeldTolerance) match = index;
        return CellFilter_Keep;
    }
};

occ::handle<Poly_Triangulation> weldMesh(const std::vector<gp_Pnt>& vertices,
                                        const std::vector<TriangleIndices>& triangles) {
    double maxCoord = 1.0;
    for (const auto& triangle : triangles) {
        for (const int index : triangle) {
            const auto& p = vertices[index];
            if (!std::isfinite(p.X()) || !std::isfinite(p.Y()) || !std::isfinite(p.Z())) {
                throw std::runtime_error("Non-finite mesh vertex");
            }
            maxCoord = std::max({maxCoord, std::abs(p.X()), std::abs(p.Y()), std::abs(p.Z())});
        }
    }
    // OCCT cell indices are signed ints. Keep the full search box in range.
    const double cellSize = std::max(2 * kMeshWeldTolerance, maxCoord / (std::numeric_limits<int>::max() / 2));
    NCollection_CellFilter<MeshNodeInspector> cells(cellSize);
    MeshNodeInspector inspector;
    std::unordered_map<int, int> localIndices;
    const gp_XYZ margin(kMeshWeldTolerance, kMeshWeldTolerance, kMeshWeldTolerance);
    auto nodeIndex = [&](int source) {
        auto [it, inserted] = localIndices.try_emplace(source, 0);
        if (!inserted) return it->second;
        const auto& p = vertices[source];
        inspector.query = p;
        inspector.match = 0;
        cells.Inspect(p.XYZ() - margin, p.XYZ() + margin, inspector);
        if (!inspector.match) {
            inspector.nodes.push_back(p);
            inspector.match = static_cast<int>(inspector.nodes.size());
            cells.Add(inspector.match, p.XYZ());
        }
        return it->second = inspector.match;
    };

    std::vector<Poly_Triangle> facets;
    facets.reserve(triangles.size());
    for (const auto& t : triangles) {
        const int a = nodeIndex(t[0]), b = nodeIndex(t[1]), c = nodeIndex(t[2]);
        if (a == b || b == c || c == a) continue;
        const auto ab = inspector.nodes[b - 1].XYZ() - inspector.nodes[a - 1].XYZ();
        const auto ac = inspector.nodes[c - 1].XYZ() - inspector.nodes[a - 1].XYZ();
        if (ab.Crossed(ac).SquareModulus() > 0.0) facets.emplace_back(a, b, c);
    }
    if (facets.empty()) throw std::runtime_error("Mesh contains no non-degenerate triangles");
    if (facets.size() != triangles.size()) {
        // Nodes belonging only to discarded facets must not enlarge the bounds.
        std::vector<int> remap(inspector.nodes.size(), 0);
        std::vector<gp_Pnt> used;
        for (auto& facet : facets) {
            for (int corner = 1; corner <= 3; ++corner) {
                const int source = facet.Value(corner) - 1;
                auto& target = remap[source];
                if (!target) {
                    used.push_back(inspector.nodes[source]);
                    target = static_cast<int>(used.size());
                }
                facet.Set(corner, target);
            }
        }
        inspector.nodes = std::move(used);
    }
    occ::handle<Poly_Triangulation> mesh = new Poly_Triangulation(
        static_cast<int>(inspector.nodes.size()), static_cast<int>(facets.size()), false);
    for (int i = 1; i <= mesh->NbNodes(); ++i) mesh->SetNode(i, inspector.nodes[i - 1]);
    for (int i = 1; i <= mesh->NbTriangles(); ++i) mesh->SetTriangle(i, facets[i - 1]);
    mesh->UpdateCachedMinMax();
    return mesh;
}

TopoDS_Shape promoteClosedShells(const TopoDS_Shape& shape) {
    if (shape.ShapeType() == TopAbs_SHELL && BRep_Tool::IsClosed(shape)) {
        TopoDS_Solid solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shape)).Solid();
        if (BRepLib::OrientClosedSolid(solid)) return solid;
    }
    if (shape.ShapeType() == TopAbs_COMPOUND) {
        BRep_Builder builder;
        TopoDS_Compound result;
        builder.MakeCompound(result);
        for (TopoDS_Iterator child(shape); child.More(); child.Next()) {
            builder.Add(result, promoteClosedShells(child.Value()));
        }
        return result;
    }
    return shape;
}

TopoDS_Shape sewMeshFaces(const Poly_Triangulation& mesh) {
    BRepBuilderAPI_Sewing sewing(kMeshWeldTolerance);
    for (int i = 1; i <= mesh.NbTriangles(); ++i) {
        int a, b, c;
        mesh.Triangle(i).Get(a, b, c);
        BRepBuilderAPI_MakePolygon wire(mesh.Node(a), mesh.Node(b), mesh.Node(c), true);
        if (!wire.IsDone()) return {};
        BRepBuilderAPI_MakeFace face(wire.Wire(), true);
        if (!face.IsDone()) return {};
        sewing.Add(face.Face());
    }
    sewing.Perform();
    TopoDS_Shape sewn = sewing.SewedShape();
    if (sewn.IsNull() || sewing.NbDeletedFaces() != 0) return {};
    try {
        ShapeUpgrade_UnifySameDomain unify(sewn, true, true, false);
        unify.SetLinearTolerance(kMeshWeldTolerance);
        unify.Build();
        if (!unify.Shape().IsNull()) sewn = unify.Shape();
    } catch (const Standard_Failure&) {
        // The sewn triangles still provide usable faces and closed shells.
    }
    return promoteClosedShells(sewn);
}

BrepBody meshBody(const std::vector<gp_Pnt>& vertices, const std::vector<TriangleIndices>& triangles) {
    auto mesh = weldMesh(vertices, triangles);
    if (mesh->NbTriangles() <= kMaxPlanarMeshTriangles) {
        try {
            const auto sewn = sewMeshFaces(*mesh);
            if (!sewn.IsNull()) return BrepBody(sewn);
        } catch (const Standard_Failure&) {
            // Preserve the input mesh when it cannot be represented by sewn faces.
        }
    }
    TopoDS_Face face;
    BRep_Builder().MakeFace(face, mesh);
    return BrepBody(face);
}

std::string trimText(const std::string& text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) return {};
    return text.substr(first, text.find_last_not_of(" \t\r\n") - first + 1);
}

template<class Number>
Number parseNumber(std::string_view text) {
    if (text.starts_with('+')) text.remove_prefix(1);
    Number value{};
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    if (result.ec != std::errc{} || result.ptr != text.data() + text.size() || !std::isfinite(value)) {
        throw std::runtime_error("Invalid number: " + std::string(text));
    }
    return value;
}

std::string pathStem(const std::filesystem::path& path) {
    const auto bytes = path.stem().u8string();
    return {reinterpret_cast<const char*>(bytes.data()), bytes.size()};
}

std::string restOfLine(std::istream& input) {
    std::string text;
    std::getline(input, text);
    return trimText(text);
}

void cleanObjLine(std::string& line) {
    if (line.starts_with("\xEF\xBB\xBF")) line.erase(0, 3);
    const auto pos = line.find('#');
    if (pos != std::string::npos) line.resize(pos);
}

void readMaterials(const std::filesystem::path& path, std::map<std::string, ColorRgba>& materials) {
    std::ifstream in(path);
    std::string line, current;
    while (std::getline(in, line)) {
        cleanObjLine(line);
        std::istringstream fields(line);
        fields.imbue(std::locale::classic());
        std::string key;
        fields >> key;
        if (key == "newmtl") current = restOfLine(fields);
        else if (key == "Kd" && !current.empty()) {
            float r, g, b;
            if (fields >> r >> g >> b) materials[current] = ColorRgba(r, g, b);
        }
    }
}

int objVertexIndex(const std::string& token, std::size_t count) {
    const auto index = parseNumber<int>(std::string_view(token).substr(0, token.find('/')));
    const auto resolved = index < 0 ? static_cast<std::int64_t>(count) + index : std::int64_t(index) - 1;
    if (resolved < 0 || resolved >= static_cast<std::int64_t>(count)) {
        throw std::runtime_error("OBJ face references an unavailable vertex: " + token);
    }
    return static_cast<int>(resolved);
}
} // namespace

MeshImportResult CadExchange::importStl(const std::string& filePath) {
    try {
        const auto path = toFsPath(filePath);
        std::ifstream input(path, std::ios::binary);
        if (!input) return MeshImportResult::failure(ErrorCode::IoError, "Cannot open STL: " + filePath);
        const auto mesh = RWStl::ReadStream(input);
        if (mesh.IsNull() || !mesh->HasGeometry()) {
            return MeshImportResult::failure(ErrorCode::InvalidInput, "STL contains no triangles");
        }
        std::vector<gp_Pnt> vertices;
        vertices.reserve(mesh->NbNodes());
        for (int i = 1; i <= mesh->NbNodes(); ++i) vertices.push_back(mesh->Node(i));
        std::vector<TriangleIndices> triangles;
        triangles.reserve(mesh->NbTriangles());
        for (int i = 1; i <= mesh->NbTriangles(); ++i) {
            int a, b, c;
            mesh->Triangle(i).Get(a, b, c);
            triangles.push_back({a - 1, b - 1, c - 1});
        }
        std::vector<ImportedStepItem> items;
        items.push_back({pathStem(path), meshBody(vertices, triangles)});
        return MeshImportResult::success(std::move(items));
    } catch (const std::exception& ex) {
        return MeshImportResult::failure(ErrorCode::InvalidInput, ex.what());
    }
}

MeshImportResult CadExchange::importObj(const std::string& filePath) {
    try {
        const auto path = toFsPath(filePath);
        std::ifstream input(path);
        if (!input) return MeshImportResult::failure(ErrorCode::IoError, "Cannot open OBJ: " + filePath);
        using GroupKey = std::array<std::string, 3>; // object, group, material
        struct Group { GroupKey key; std::vector<TriangleIndices> triangles; };
        GroupKey key{pathStem(path), {}, {}};
        std::map<GroupKey, std::size_t> groupIndices;
        std::vector<Group> groups;
        std::vector<gp_Pnt> vertices;
        std::map<std::string, ColorRgba> materials;
        std::string line;
        while (std::getline(input, line)) {
            cleanObjLine(line);
            line = trimText(line);
            while (line.ends_with('\\')) {
                std::string next;
                if (!std::getline(input, next)) throw std::runtime_error("Incomplete OBJ continuation");
                cleanObjLine(next);
                line.back() = ' ';
                line += trimText(next);
            }
            std::istringstream fields(line);
            fields.imbue(std::locale::classic());
            std::string command;
            fields >> command;
            if (command == "v") {
                double x, y, z;
                if (!(fields >> x >> y >> z)) throw std::runtime_error("Malformed OBJ vertex");
                vertices.emplace_back(x, y, z);
            } else if (command == "o") {
                key[0] = restOfLine(fields);
                key[1].clear();
            } else if (command == "g") {
                key[1] = restOfLine(fields);
            } else if (command == "usemtl") {
                key[2] = restOfLine(fields);
            } else if (command == "mtllib") {
                const auto names = restOfLine(fields);
                const auto library = path.parent_path() / toFsPath(names);
                if (std::filesystem::is_regular_file(library)) {
                    readMaterials(library, materials); // also handles a single filename with spaces
                } else {
                    std::istringstream list(names);
                    std::string name;
                    while (list >> name) readMaterials(path.parent_path() / toFsPath(name), materials);
                }
            } else if (command == "f") {
                std::string token;
                std::vector<int> face;
                while (fields >> token) face.push_back(objVertexIndex(token, vertices.size()));
                if (face.size() < 3) throw std::runtime_error("OBJ face has fewer than three vertices");
                auto [it, inserted] = groupIndices.try_emplace(key, groups.size());
                if (inserted) groups.push_back({key, {}});
                auto& triangles = groups[it->second].triangles;
                for (std::size_t i = 2; i < face.size(); ++i) {
                    triangles.push_back({face[0], face[i - 1], face[i]});
                }
            }
        }
        if (input.bad()) return MeshImportResult::failure(ErrorCode::IoError, "Error reading OBJ");
        if (groups.empty()) return MeshImportResult::failure(ErrorCode::InvalidInput, "OBJ contains no faces");
        std::vector<ImportedStepItem> items;
        for (const auto& group : groups) {
            auto& item = items.emplace_back();
            item.name = group.key[1].empty() ? group.key[0] : group.key[1];
            item.body = meshBody(vertices, group.triangles);
            auto material = materials.find(group.key[2]);
            if (material != materials.end()) {
                item.hasColor = true;
                item.color = material->second;
            }
        }
        return MeshImportResult::success(std::move(items));
    } catch (const std::exception& ex) {
        return MeshImportResult::failure(ErrorCode::InvalidInput, ex.what());
    }
}

namespace {
struct DxfField {
    int code;
    std::string value;
};

struct DxfRecord {
    std::string type;
    std::vector<DxfField> fields;

    std::string text(int code, const std::string& fallback) const {
        const auto it = std::find_if(fields.begin(), fields.end(),
            [code](const DxfField& f) { return f.code == code; });
        return it == fields.end() ? fallback : it->value;
    }
    double number(int code) const {
        return parseNumber<double>(text(code, ""));
    }
    Vec2 point(int xCode) const {
        return {number(xCode), number(xCode + 10)};
    }
};

struct DxfVertex {
    Vec2 point;
    double bulge = 0.0; // Signed tan(sweep / 4) for the segment starting here.
};

struct DxfPolyline {
    std::string layer;
    bool closed = false;
    std::vector<DxfVertex> vertices;
};

void appendPolyline(const DxfPolyline& poly, std::vector<ImportedCurve2D>& curves) {
    if (poly.vertices.size() < 2) throw std::runtime_error("DXF polyline has fewer than two vertices");
    const std::size_t segmentCount = poly.closed ? poly.vertices.size() : poly.vertices.size() - 1;
    if (std::none_of(poly.vertices.begin(), poly.vertices.begin() + segmentCount,
                     [](const DxfVertex& v) { return v.bulge != 0.0; })) {
        auto& curve = curves.emplace_back();
        curve.kind = ImportedCurve2D::Kind::Polyline;
        curve.layerName = poly.layer;
        curve.closed = poly.closed;
        for (const auto& vertex : poly.vertices) curve.points.push_back(vertex.point);
        curve.p1 = curve.points.front();
        curve.p2 = poly.closed ? curve.p1 : curve.points.back();
        return;
    }
    for (std::size_t i = 0; i < segmentCount; ++i) {
        const auto& vertex = poly.vertices[i];
        ImportedCurve2D curve;
        curve.layerName = poly.layer;
        curve.p1 = vertex.point;
        curve.p2 = poly.vertices[(i + 1) % poly.vertices.size()].point;
        const Vec2 chord = curve.p2 - curve.p1;
        const double length = std::hypot(chord.x, chord.y);
        if (length == 0.0) continue;
        if (const double b = vertex.bulge; b != 0.0) {
            curve.kind = ImportedCurve2D::Kind::Arc;
            const Vec2 leftNormal{-chord.y / length, chord.x / length};
            const double quarterChord = 0.25 * length;
            curve.center = curve.p1 + chord * 0.5 + leftNormal * (quarterChord / b - quarterChord * b);
            curve.radius = quarterChord / std::abs(b) + quarterChord * std::abs(b);
            // The sketch interface describes arcs counterclockwise. A negative
            // bulge follows the same locus from the opposite endpoint.
            if (b < 0) std::swap(curve.p1, curve.p2);
            curve.startAngleRad = std::atan2(curve.p1.y - curve.center.y, curve.p1.x - curve.center.x);
            curve.endAngleRad = curve.startAngleRad + 4.0 * std::atan(std::abs(b));
        }
        curves.push_back(std::move(curve));
    }
}

DxfPolyline readLightweightPolyline(const DxfRecord& record) {
    DxfPolyline poly{record.text(8, "0"), (parseNumber<int>(record.text(70, "0")) & 1) != 0};
    bool needsY = false;
    for (const auto& field : record.fields) {
        if (field.code == 10) {
            if (needsY) throw std::runtime_error("Incomplete DXF polyline vertex");
            poly.vertices.push_back({{parseNumber<double>(field.value), 0.0}});
            needsY = true;
        } else if (field.code == 20 || field.code == 42) {
            if (poly.vertices.empty()) throw std::runtime_error("Missing DXF polyline vertex");
            const auto value = parseNumber<double>(field.value);
            if (field.code == 20) {
                poly.vertices.back().point.y = value;
                needsY = false;
            } else {
                poly.vertices.back().bulge = value;
            }
        }
    }
    if (needsY) throw std::runtime_error("Incomplete DXF polyline vertex");
    return poly;
}

void appendDxfEntity(const DxfRecord& record, std::optional<DxfPolyline>& legacy,
                     std::vector<ImportedCurve2D>& curves) {
    if (record.type == "POLYLINE") {
        const int flags = parseNumber<int>(record.text(70, "0"));
        if (!(flags & (16 | 64))) legacy = DxfPolyline{record.text(8, "0"), (flags & 1) != 0};
    } else if (record.type == "VERTEX" && legacy) {
        legacy->vertices.push_back({record.point(10), parseNumber<double>(record.text(42, "0"))});
    } else if (record.type == "SEQEND" && legacy) {
        appendPolyline(*legacy, curves);
        legacy.reset();
    } else if (record.type == "LWPOLYLINE") {
        appendPolyline(readLightweightPolyline(record), curves);
    } else if (record.type == "LINE") {
        auto& curve = curves.emplace_back();
        curve.kind = ImportedCurve2D::Kind::Line;
        curve.layerName = record.text(8, "0");
        curve.p1 = record.point(10);
        curve.p2 = record.point(11);
    } else if (record.type == "ARC" || record.type == "CIRCLE") {
        auto& curve = curves.emplace_back();
        curve.layerName = record.text(8, "0");
        curve.center = record.point(10);
        curve.radius = record.number(40);
        if (curve.radius <= 0.0) throw std::runtime_error("DXF radius must be positive");
        if (record.type == "ARC") {
            curve.kind = ImportedCurve2D::Kind::Arc;
            curve.startAngleRad = record.number(50) * (kPi / 180.0);
            curve.endAngleRad = record.number(51) * (kPi / 180.0);
            if (curve.endAngleRad < curve.startAngleRad) curve.endAngleRad += 2.0 * kPi;
        } else {
            curve.kind = ImportedCurve2D::Kind::Circle;
            curve.closed = true;
            curve.endAngleRad = 2.0 * kPi;
        }
        auto pointAt = [&](double angle) {
            return curve.center + Vec2{std::cos(angle), std::sin(angle)} * curve.radius;
        };
        curve.p1 = pointAt(curve.startAngleRad);
        curve.p2 = curve.closed ? curve.p1 : pointAt(curve.endAngleRad);
    }
}
} // namespace

Result<std::vector<ImportedCurve2D>> CadExchange::importDxfCurves2D(const std::string& filePath) {
    using ImportResult = Result<std::vector<ImportedCurve2D>>;
    try {
        std::ifstream in(toFsPath(filePath));
        if (!in) return ImportResult::failure(ErrorCode::IoError, "Cannot open DXF: " + filePath);
        DxfRecord record;
        bool inEntities = false;
        std::optional<DxfPolyline> legacy;
        std::vector<ImportedCurve2D> curves;
        auto finishRecord = [&] {
            if (record.type == "SECTION") inEntities = record.text(2, "") == "ENTITIES";
            else if (record.type == "ENDSEC") {
                if (legacy) throw std::runtime_error("Missing DXF SEQEND");
                inEntities = false;
            } else if (inEntities) appendDxfEntity(record, legacy, curves);
        };
        std::string codeLine, valueLine;
        bool first = true;
        while (std::getline(in, codeLine)) {
            if (first && codeLine.starts_with("\xEF\xBB\xBF")) codeLine.erase(0, 3);
            first = false;
            codeLine = trimText(codeLine);
            if (codeLine.empty()) continue;
            const int code = parseNumber<int>(codeLine);
            if (!std::getline(in, valueLine)) throw std::runtime_error("Incomplete DXF group code pair");
            if (code == 0) {
                finishRecord();
                record.type = trimText(valueLine);
                record.fields.clear();
            } else if (inEntities || (record.type == "SECTION" && code == 2)) {
                record.fields.push_back({code, trimText(valueLine)});
            }
        }
        if (in.bad()) return ImportResult::failure(ErrorCode::IoError, "Error reading DXF");
        finishRecord();
        if (legacy) throw std::runtime_error("Missing DXF SEQEND");
        if (curves.empty()) return ImportResult::failure(ErrorCode::InvalidOutput, "DXF contains no supported curves");
        return ImportResult::success(std::move(curves));
    } catch (const std::exception& ex) {
        return ImportResult::failure(ErrorCode::InvalidInput, ex.what());
    }
}

ErrorCode CadExchange::exportStl(
    const std::string& filePath,
    const std::vector<BrepBody>& bodies,
    bool binaryMode,
    double linearDeflectionMm,
    std::string* errorOut) {
    if (filePath.empty() || bodies.empty()) {
        if (errorOut) *errorOut = "Empty STL output path or body list";
        return ErrorCode::InvalidInput;
    }
    if (!ensureParentDirectory(filePath, errorOut)) {
        return ErrorCode::IoError;
    }

    try {
        std::vector<TopoDS_Shape> validShapes;
        for (const BrepBody& b : bodies) {
            if (!b.isNull()) {
                validShapes.push_back(b.shape());
            }
        }
        if (validShapes.empty()) {
            if (errorOut) *errorOut = "No valid shapes provided for STL export";
            return ErrorCode::InvalidInput;
        }

        TopoDS_Shape targetShape;
        if (validShapes.size() == 1) {
            targetShape = validShapes.front();
        } else {
            TopoDS_Compound comp;
            BRep_Builder builder;
            builder.MakeCompound(comp);
            for (const TopoDS_Shape& s : validShapes) {
                builder.Add(comp, s);
            }
            targetShape = comp;
        }

        const double linDefl = std::max(1e-3, linearDeflectionMm);
        BRepMesh_IncrementalMesh mesher(targetShape, linDefl, false, 0.20, false);
        (void)mesher;

        StlAPI_Writer stlWriter;
        stlWriter.ASCIIMode() = !binaryMode;
        if (!stlWriter.Write(targetShape, filePath.c_str())) {
            if (errorOut) *errorOut = "StlAPI_Writer failed to write STL file";
            return ErrorCode::IoError;
        }
        return ErrorCode::Ok;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT STL export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    }
}

ErrorCode CadExchange::exportObj(
    const std::string& filePath,
    const std::vector<ImportedStepItem>& items,
    double linearDeflectionMm,
    std::string* errorOut) {
    if (filePath.empty() || items.empty()) {
        if (errorOut) *errorOut = "Empty OBJ output path or item list";
        return ErrorCode::InvalidInput;
    }
    if (!ensureParentDirectory(filePath, errorOut)) {
        return ErrorCode::IoError;
    }

    try {
        const std::filesystem::path objPath = toFsPath(filePath);
        std::filesystem::path mtlPath = objPath;
        mtlPath.replace_extension(".mtl");
        const auto mtlU8 = mtlPath.filename().u8string();
        const std::string mtlFileName(reinterpret_cast<const char*>(mtlU8.data()), mtlU8.size());

        std::ofstream objOut(objPath, std::ios::out | std::ios::trunc);
        std::ofstream mtlOut(mtlPath, std::ios::out | std::ios::trunc);
        if (!objOut.is_open() || !mtlOut.is_open()) {
            if (errorOut) *errorOut = "Failed to open OBJ or MTL file for writing";
            return ErrorCode::IoError;
        }

        objOut << std::fixed << std::setprecision(6);
        mtlOut << std::fixed << std::setprecision(4);

        objOut << "# UG NX Studio Wavefront OBJ Export\n";
        objOut << "mtllib " << mtlFileName << "\n\n";
        mtlOut << "# UG NX Studio Material Library\n\n";

        TessellationOptions tessOpts;
        tessOpts.linearDeflectionMm = std::max(1e-3, linearDeflectionMm);
        tessOpts.angularDeflectionRad = 0.20;
        tessOpts.relativeToSize = false;

        std::size_t globalVertexOffset = 0;
        std::size_t exportedMeshCount = 0;

        for (std::size_t idx = 0; idx < items.size(); ++idx) {
            const ImportedStepItem& item = items[idx];
            if (item.body.isNull()) continue;

            const BrepBody placed = isRigidIdentity(item.placement) ? item.body : item.body.transformed(item.placement);
            const RenderMesh mesh = Tessellator::tessellate(placed, tessOpts);
            if (mesh.vertices.empty() || mesh.indices.size() < 3) {
                continue;
            }

            const std::string objName = sanitizeObjToken(item.name, idx);
            const std::string matName = "mat_" + std::to_string(idx + 1) + "_" + objName;
            const ColorRgba col = item.hasColor ? item.color : ColorRgba::fromRgb8(176, 186, 198);

            mtlOut << "newmtl " << matName << "\n";
            mtlOut << "Ka " << (col.r * 0.2f) << " " << (col.g * 0.2f) << " " << (col.b * 0.2f) << "\n";
            mtlOut << "Kd " << col.r << " " << col.g << " " << col.b << "\n";
            mtlOut << "Ks 0.3500 0.3500 0.3500\n";
            mtlOut << "Ns 64.0000\n";
            mtlOut << "d " << col.a << "\n";
            mtlOut << "illum 2\n\n";

            objOut << "o " << objName << "\n";
            objOut << "usemtl " << matName << "\n";

            for (const MeshVertex& v : mesh.vertices) {
                objOut << "v " << v.px << " " << v.py << " " << v.pz << "\n";
            }
            for (const MeshVertex& v : mesh.vertices) {
                objOut << "vn " << v.nx << " " << v.ny << " " << v.nz << "\n";
            }

            const std::size_t triCount = mesh.triangleCount();
            for (std::size_t t = 0; t < triCount; ++t) {
                const std::size_t i1 = globalVertexOffset + static_cast<std::size_t>(mesh.indices[t * 3 + 0]) + 1;
                const std::size_t i2 = globalVertexOffset + static_cast<std::size_t>(mesh.indices[t * 3 + 1]) + 1;
                const std::size_t i3 = globalVertexOffset + static_cast<std::size_t>(mesh.indices[t * 3 + 2]) + 1;
                objOut << "f " << i1 << "//" << i1 << " "
                       << i2 << "//" << i2 << " "
                       << i3 << "//" << i3 << "\n";
            }
            objOut << "\n";

            globalVertexOffset += mesh.vertices.size();
            ++exportedMeshCount;
        }

        if (exportedMeshCount == 0) {
            if (errorOut) *errorOut = "No tessellated triangles available for OBJ export";
            return ErrorCode::InvalidOutput;
        }

        objOut.flush();
        mtlOut.flush();
        if (objOut.fail() || mtlOut.fail()) {
            if (errorOut) *errorOut = "Stream error while writing OBJ/MTL files";
            return ErrorCode::IoError;
        }
        return ErrorCode::Ok;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT OBJ export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return ErrorCode::IoError;
    }
}

} // namespace ugnx

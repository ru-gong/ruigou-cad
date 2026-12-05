#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepExtrema_SupportType.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_CLProps.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <DESTEP_Parameters.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <Interface_Static.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_Sequence.hxx>
#include <Precision.hxx>
#include <Quantity_Color.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <Quantity_TypeOfColor.hxx>
#include <STEPCAFControl_Reader.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Controller.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_StepModelType.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeAnalysis_Surface.hxx>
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
#include <TopoDS_Vertex.hxx>
#include <UnitsMethods_LengthUnit.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_Dir.hxx>
#include <gp_Lin.hxx>
#include <gp_Mat.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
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

// ============================================================================
// CadExchange Helpers & Implementation
// ============================================================================

namespace {

std::string readLabelName(const TDF_Label& label) {
    occ::handle<TDataStd_Name> nameAttr;
    if (label.FindAttribute(TDataStd_Name::GetID(), nameAttr) && !nameAttr.IsNull()) {
        const TCollection_AsciiString utf8(nameAttr->Get());
        return std::string(utf8.ToCString());
    }
    return {};
}

bool readLabelColor(
    const occ::handle<XCAFDoc_ColorTool>& colorTool,
    const TDF_Label& label,
    ColorRgba& colorOut) {
    if (colorTool.IsNull() || label.IsNull()) {
        return false;
    }

    Quantity_ColorRGBA qRgba;
    for (XCAFDoc_ColorType cType : {XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv}) {
        if (XCAFDoc_ColorTool::GetColor(label, cType, qRgba)) {
            double r = 0.0, g = 0.0, b = 0.0;
            qRgba.GetRGB().Values(r, g, b, Quantity_TOC_sRGB);
            colorOut = ColorRgba{
                static_cast<float>(r),
                static_cast<float>(g),
                static_cast<float>(b),
                qRgba.Alpha(),
            };
            return true;
        }
    }

    Quantity_Color qRgb;
    for (XCAFDoc_ColorType cType : {XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv}) {
        if (XCAFDoc_ColorTool::GetColor(label, cType, qRgb)) {
            double r = 0.0, g = 0.0, b = 0.0;
            qRgb.Values(r, g, b, Quantity_TOC_sRGB);
            colorOut = ColorRgba{
                static_cast<float>(r),
                static_cast<float>(g),
                static_cast<float>(b),
                1.0f,
            };
            return true;
        }
    }

    return false;
}

bool readShapeColor(
    occ::handle<XCAFDoc_ColorTool>& colorTool,
    const TopoDS_Shape& shape,
    ColorRgba& colorOut) {
    if (colorTool.IsNull() || shape.IsNull()) {
        return false;
    }

    Quantity_Color qRgb;
    for (XCAFDoc_ColorType cType : {XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv}) {
        if (colorTool->GetColor(shape, cType, qRgb)) {
            double r = 0.0, g = 0.0, b = 0.0;
            qRgb.Values(r, g, b, Quantity_TOC_sRGB);
            colorOut = ColorRgba{static_cast<float>(r), static_cast<float>(g), static_cast<float>(b), 1.0f};
            return true;
        }
    }

    // Fallback: inspect first face color if styled per-face
    TopExp_Explorer expF(shape, TopAbs_FACE);
    if (expF.More()) {
        for (XCAFDoc_ColorType cType : {XCAFDoc_ColorSurf, XCAFDoc_ColorGen}) {
            if (colorTool->GetColor(expF.Current(), cType, qRgb)) {
                double r = 0.0, g = 0.0, b = 0.0;
                qRgb.Values(r, g, b, Quantity_TOC_sRGB);
                colorOut = ColorRgba{static_cast<float>(r), static_cast<float>(g), static_cast<float>(b), 1.0f};
                return true;
            }
        }
    }
    return false;
}

void collectXcafItemsRecursive(
    const occ::handle<XCAFDoc_ShapeTool>& shapeTool,
    occ::handle<XCAFDoc_ColorTool>& colorTool,
    const TDF_Label& label,
    const TopLoc_Location& parentLoc,
    const std::string& inheritedName,
    const ColorRgba& inheritedColor,
    bool inheritedHasColor,
    std::vector<ImportedStepItem>& outItems) {
    std::string curName = readLabelName(label);
    if (curName.empty() || curName.rfind("=>[", 0) == 0) {
        curName = inheritedName;
    }

    ColorRgba curColor = inheritedColor;
    bool curHasColor = inheritedHasColor;
    ColorRgba localColor;
    if (readLabelColor(colorTool, label, localColor)) {
        curColor = localColor;
        curHasColor = true;
    }

    if (XCAFDoc_ShapeTool::IsReference(label)) {
        const TopLoc_Location worldLoc = parentLoc * XCAFDoc_ShapeTool::GetLocation(label);
        TDF_Label refLabel;
        if (XCAFDoc_ShapeTool::GetReferredShape(label, refLabel)) {
            collectXcafItemsRecursive(
                shapeTool, colorTool, refLabel, worldLoc, curName, curColor, curHasColor, outItems);
            return;
        }
    }

    if (XCAFDoc_ShapeTool::IsAssembly(label)) {
        NCollection_Sequence<TDF_Label> comps;
        if (XCAFDoc_ShapeTool::GetComponents(label, comps, false) && comps.Length() > 0) {
            for (int i = 1; i <= comps.Length(); ++i) {
                collectXcafItemsRecursive(
                    shapeTool, colorTool, comps.Value(i), parentLoc, curName, curColor, curHasColor, outItems);
            }
            return;
        }
    }

    TopoDS_Shape rawShape = XCAFDoc_ShapeTool::GetShape(label);
    if (rawShape.IsNull()) {
        return;
    }

    if (!curHasColor) {
        ColorRgba shColor;
        if (readShapeColor(colorTool, rawShape, shColor)) {
            curColor = shColor;
            curHasColor = true;
        }
    }

    TopoDS_Shape locatedShape = rawShape;
    if (!parentLoc.IsIdentity()) {
        BRepBuilderAPI_Transform xform(rawShape, parentLoc.Transformation(), true);
        if (xform.IsDone()) {
            locatedShape = xform.Shape();
        } else {
            locatedShape = rawShape.Moved(parentLoc);
        }
    }

    ImportedStepItem item;
    item.name = curName.empty() ? ("Part_" + std::to_string(outItems.size() + 1)) : curName;
    item.body = BrepBody(locatedShape);
    item.color = curColor;
    item.hasColor = curHasColor;
    item.placement = RigidTransform::identity();
    outItems.push_back(std::move(item));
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
                    ColorRgba::fromRgb8(176, 186, 198),
                    false,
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

        for (std::size_t idx = 0; idx < placedBodies.size(); ++idx) {
            const ImportedStepItem& src = *placedBodies[idx].first;
            const TopoDS_Shape& sh = placedBodies[idx].second.shape();

            const TDF_Label shapeLabel = shapeTool->AddShape(sh, false, false);
            const std::string partName = src.name.empty() ? ("Part_" + std::to_string(idx + 1)) : src.name;
            TDataStd_Name::Set(shapeLabel, TCollection_ExtendedString(partName.c_str(), true));

            if (src.hasColor) {
                const Quantity_Color qCol(
                    std::clamp(static_cast<double>(src.color.r), 0.0, 1.0),
                    std::clamp(static_cast<double>(src.color.g), 0.0, 1.0),
                    std::clamp(static_cast<double>(src.color.b), 0.0, 1.0),
                    Quantity_TOC_sRGB);
                colorTool->SetColor(shapeLabel, qCol, XCAFDoc_ColorGen);
                colorTool->SetColor(shapeLabel, qCol, XCAFDoc_ColorSurf);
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

#include "ugnx/core/brand_identity.h"
#include <APIHeaderSection_MakeHeader.hxx>
#include <IGESData_IGESModel.hxx>
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/assembly/assembly_doc.h"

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
#include <BRepClass3d_SolidClassifier.hxx>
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
#include <Extrema_ExtPC.hxx>
#include <Extrema_GenLocateExtPS.hxx>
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
#include <StepData_StepModel.hxx>
#include <StepBasic_Product.hxx>
#include <StepRepr_AssemblyComponentUsage.hxx>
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
#include <TDF_ChildIterator.hxx>
#include <TDF_Tool.hxx>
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
#include <mutex>
#include <numeric>
#include <queue>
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

ScalarFieldStats finalizeScalarStats(RenderMesh& mesh, const std::string& unitLabel) {
    mesh.bumpRevision();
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
            return body.inspectFaceFast(index).outwardNormal;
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

namespace {
std::mutex massCacheMutex;
std::unordered_map<std::uint64_t, MassProperties> massCache;
// Mesh integrals depend on tessellation as well as shape, but not on material density.
std::map<std::pair<std::uint64_t, std::uint64_t>, MassProperties> meshMassCache;

MassProperties applyDensity(MassProperties geometry, double density) {
    const double scale = std::max(0.0, density) * 1e-9;
    geometry.massKg = geometry.volumeMm3 * scale;
    geometry.massGrams = geometry.massKg * 1000;
    geometry.principalMomentsKgMm2 = geometry.principalMomentsKgMm2 * scale;
    for (double& entry : geometry.inertiaTensorKgMm2) entry *= scale;
    return geometry;
}

Vec3 principalMoments(const std::array<double, 9>& t) {
    // Eigenvalues of a real symmetric 3x3 tensor, centered and scaled.
    const double q = (t[0] + t[4] + t[8]) / 3;
    const double a = t[0]-q, b = t[4]-q, c = t[8]-q;
    const double p = std::sqrt((a*a + b*b + c*c + 2*(t[1]*t[1]+t[2]*t[2]+t[5]*t[5])) / 6);
    if (p == 0) return {q, q, q};
    const double det = a*(b*c-t[5]*t[5]) - t[1]*(t[1]*c-t[5]*t[2]) + t[2]*(t[1]*t[5]-b*t[2]);
    const double phi = std::acos(std::clamp(det/(2*p*p*p), -1.0, 1.0))/3;
    const double largest = q + 2*p*std::cos(phi);
    const double smallest = q + 2*p*std::cos(phi + 2*kPi/3);
    return {smallest, 3*q-smallest-largest, largest};
}

Vec3 meshPoint(const MeshVertex& vertex) { return {vertex.px, vertex.py, vertex.pz}; }
} // namespace

bool AnalysisOps::hasCachedMassProperties(const BrepBody& body) noexcept {
    std::lock_guard lock(massCacheMutex);
    return massCache.contains(body.shapeRevisionId());
}

MassProperties AnalysisOps::computeMassProperties(
    const BrepBody& body,
    const EngineeringMaterial& material) {
    MassProperties mp;
    if (body.isNull()) {
        return mp;
    }

    const auto revision = body.shapeRevisionId();
    {
        std::lock_guard lock(massCacheMutex);
        if (auto it = massCache.find(revision); it != massCache.end())
            return applyDensity(it->second, material.densityKgPerM3);
    }

    try {
        GProp_GProps sProps;
        BRepGProp::SurfaceProperties(body.shape(), sProps, true, false);
        mp.surfaceAreaMm2 = std::max(0.0, sProps.Mass());

        GProp_GProps vProps;
        if (!body.isSheetBody()) BRepGProp::VolumeProperties(body.shape(), vProps, false, true);
        const double rawVol = vProps.Mass();

        if (std::abs(rawVol) > 0.0) {
            const double sign = (rawVol < 0.0) ? -1.0 : 1.0;
            mp.volumeMm3 = std::abs(rawVol);

            const gp_Pnt cog = vProps.CentreOfMass();
            mp.centerOfGravity = fromGpPnt(cog);

            const GProp_PrincipalProps pp = vProps.PrincipalProperties();
            double i1 = 0.0, i2 = 0.0, i3 = 0.0;
            pp.Moments(i1, i2, i3);
            mp.principalMomentsKgMm2 = {
                std::abs(i1),
                std::abs(i2),
                std::abs(i3),
            };

            const gp_Mat inertiaMat = vProps.MatrixOfInertia();
            for (int r = 1; r <= 3; ++r) {
                for (int c = 1; c <= 3; ++c) {
                    mp.inertiaTensorKgMm2[(r - 1) * 3 + (c - 1)] =
                        sign * inertiaMat.Value(r, c);
                }
            }
        } else if (mp.surfaceAreaMm2 > 1e-9) {
            mp.centerOfGravity = fromGpPnt(sProps.CentreOfMass());
        }
        if (revision) {
            std::lock_guard lock(massCacheMutex);
            if (massCache.size() >= 256 && !massCache.contains(revision)) massCache.erase(massCache.begin());
            massCache.try_emplace(revision, mp);
        }
    } catch (const Standard_Failure&) {
    }
    return applyDensity(mp, material.densityKgPerM3);
}

MassProperties AnalysisOps::computeFastMassProperties(const BrepBody& body, const RenderMesh& mesh,
        const EngineeringMaterial& material, bool* isApproximateOut) {
    if (isApproximateOut) *isApproximateOut = false;
    if (hasCachedMassProperties(body) || body.faceCount() <= 128 || mesh.indices.empty())
        return computeMassProperties(body, material);

    const auto key = std::pair{body.shapeRevisionId(), mesh.meshRevisionId};
    if (mesh.meshRevisionId) {
        std::lock_guard lock(massCacheMutex);
        if (auto it = meshMassCache.find(key); it != meshMassCache.end()) {
            if (isApproximateOut) *isApproximateOut = true;
            return applyDensity(it->second, material.densityKgPerM3);
        }
    }
    MassProperties geometry;
    const Vec3 origin = mesh.bounds.center();
    const bool sheet = body.isSheetBody();
    Vec3 areaMoment{}, volumeMoment{};
    size_t coveredIndices = 0;
    for (const auto& face : mesh.faceRanges) {
        coveredIndices += face.indexCount;
        geometry.surfaceAreaMm2 += face.meshAreaMm2;
        areaMoment = areaMoment + (face.meshCentroid-origin)*face.meshAreaMm2;
    }
    const bool hasMeshAreas = coveredIndices == mesh.indices.size() && geometry.surfaceAreaMm2 > 0;
    if (!hasMeshAreas) {
        geometry.surfaceAreaMm2 = 0;
        areaMoment = {};
    } else if (sheet) {
        geometry.centerOfGravity = origin + areaMoment/geometry.surfaceAreaMm2;
        if (isApproximateOut) *isApproximateOut = true;
        return geometry;
    }
    double volume = 0;
    double xx = 0, yy = 0, zz = 0, xy = 0, yz = 0, zx = 0;
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const auto ia = mesh.indices[i], ib = mesh.indices[i+1], ic = mesh.indices[i+2];
        if (std::max({ia,ib,ic}) >= mesh.vertices.size()) continue;
        const Vec3 a = meshPoint(mesh.vertices[ia])-origin, b = meshPoint(mesh.vertices[ib])-origin,
                   c = meshPoint(mesh.vertices[ic])-origin;
        const Vec3 cross = (b-a).cross(c-a), sum = a+b+c;
        if (!hasMeshAreas) {
            const double area = cross.length()*0.5;
            geometry.surfaceAreaMm2 += area;
            areaMoment = areaMoment + sum*(area/3);
        }
        if (sheet) continue;
        const double v = a.dot(cross)/6;
        volume += v;
        volumeMoment = volumeMoment + sum*(v/4);
        // Integrals of x_i x_j over the oriented tetrahedron (0,a,b,c).
        const double w = v/20;
        xx += w*(sum.x*sum.x+a.x*a.x+b.x*b.x+c.x*c.x);
        yy += w*(sum.y*sum.y+a.y*a.y+b.y*b.y+c.y*c.y);
        zz += w*(sum.z*sum.z+a.z*a.z+b.z*b.z+c.z*c.z);
        xy += w*(sum.x*sum.y+a.x*a.y+b.x*b.y+c.x*c.y);
        yz += w*(sum.y*sum.z+a.y*a.z+b.y*b.z+c.y*c.z);
        zx += w*(sum.z*sum.x+a.z*a.x+b.z*b.x+c.z*c.x);
    }
    if (std::abs(volume) > 1e-15) {
        const Vec3 g = volumeMoment/volume;
        geometry.centerOfGravity = origin+g;
        geometry.volumeMm3 = std::abs(volume);
        xx -= volume*g.x*g.x; yy -= volume*g.y*g.y; zz -= volume*g.z*g.z;
        xy -= volume*g.x*g.y; yz -= volume*g.y*g.z; zx -= volume*g.z*g.x;
        auto& t = geometry.inertiaTensorKgMm2;
        t = {yy+zz,-xy,-zx, -xy,xx+zz,-yz, -zx,-yz,xx+yy};
        if (volume < 0) for (double& entry : t) entry = -entry;
        geometry.principalMomentsKgMm2 = principalMoments(t);
    } else if (geometry.surfaceAreaMm2 > 0) {
        geometry.centerOfGravity = origin + areaMoment/geometry.surfaceAreaMm2;
    }
    if (mesh.meshRevisionId) {
        std::lock_guard lock(massCacheMutex);
        if (meshMassCache.size() >= 256 && !meshMassCache.contains(key)) meshMassCache.erase(meshMassCache.begin());
        meshMassCache.try_emplace(key, geometry);
    }
    if (isApproximateOut) *isApproximateOut = true;
    return applyDensity(geometry, material.densityKgPerM3);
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

bool hasTopoSignature(const TopoRef& ref) {
    return ref.adjacentCount > 0 || ref.characteristicSize > 1e-9 || ref.radius > 1e-9 || ref.centroid.lengthSq() > 1e-12;
}

int resolveSubshapeIndexForRef(const BrepBody& rawBody, const TopoRef& ref) {
    if (rawBody.isNull()) {
        return ref.transientIndex;
    }
    const bool direct = !hasTopoSignature(ref) || (ref.sourceShapeRevision != 0 &&
                                           ref.sourceShapeRevision == rawBody.shapeRevisionId());
    switch (ref.kind) {
        case SubshapeKind::Face: {
            const int n = rawBody.faceCount();
            if (n <= 0) return 0;
            if (direct && ref.transientIndex >= 1 && ref.transientIndex <= n) {
                return ref.transientIndex;
            }
            const int resolved = rawBody.resolveFaceRef(ref);
            return (resolved >= 1 && resolved <= n) ? resolved : std::clamp(ref.transientIndex, 1, n);
        }
        case SubshapeKind::Edge: {
            const int n = rawBody.edgeCount();
            if (n <= 0) return 0;
            if (direct && ref.transientIndex >= 1 && ref.transientIndex <= n) {
                return ref.transientIndex;
            }
            const int resolved = rawBody.resolveEdgeRef(ref);
            return (resolved >= 1 && resolved <= n) ? resolved : std::clamp(ref.transientIndex, 1, n);
        }
        case SubshapeKind::Vertex: {
            const int n = rawBody.vertexCount();
            if (n <= 0) return 0;
            if (direct && ref.transientIndex >= 1 && ref.transientIndex <= n) {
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
    const TopoRef& ref,
    int resolvedIdx,
    const BRepExtrema_DistShapeShape& distSS,
    bool isFirstShape) {
    const auto kind = ref.kind;
    DualGeomDescriptor desc;
    if (placedBody.isNull()) {
        return desc;
    }

    if (kind == SubshapeKind::Face && resolvedIdx >= 1 && resolvedIdx <= placedBody.faceCount()) {
        const auto fi = placedBody.inspectFaceFast(resolvedIdx);
        switch (fi.kind) {
            case AnalyticSurfaceKind::Plane:
                desc.hasDirection = true;
                desc.direction = fi.outwardNormal.normalized();
                desc.isPlaneNormal = true;
                desc.centerOrAxisPt = fi.samplePoint;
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
                if (ref.hasExactPickPoint) {
                    const auto sample = placedBody.sampleFaceAtPoint(resolvedIdx, ref.exactPickPoint,
                        ref.hasPickUV ? std::optional(ref.pickUV) : std::nullopt);
                    if (sample.valid) {
                        desc.hasDirection = true;
                        desc.direction = sample.outwardNormal;
                        desc.centerOrAxisPt = sample.pointOnFace;
                        break;
                    }
                }
                const auto extDir = extractDirectionForExtrema(placedBody, kind, resolvedIdx, distSS, isFirstShape);
                if (extDir) {
                    desc.hasDirection = true;
                    desc.direction = extDir->normalized();
                } else {
                    desc.hasDirection = true;
                    desc.direction = fi.outwardNormal.normalized();
                }
                desc.centerOrAxisPt = fi.samplePoint;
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

        DualGeomDescriptor descA = describeEntityGeometry(placedA, refA, idxA, distSS, true);
        DualGeomDescriptor descB = describeEntityGeometry(placedB, refB, idxB, distSS, false);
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

namespace {

bool usableDirection(const Vec3& v) {
    const double norm2 = v.lengthSq();
    return std::isfinite(norm2) && norm2 > 1e-16;
}

bool wholeBody(SubshapeKind kind) { return kind == SubshapeKind::Solid || kind == SubshapeKind::Shell; }

int entityIndex(const ResolvedEntityInput& e) {
    if (!e.body || e.body->isNull()) return 0;
    if (!wholeBody(e.ref.kind) && !hasTopoSignature(e.ref)) {
        int count = e.ref.kind == SubshapeKind::Face ? e.body->faceCount() :
                    e.ref.kind == SubshapeKind::Edge ? e.body->edgeCount() : e.body->vertexCount();
        return e.ref.transientIndex >= 1 && e.ref.transientIndex <= count ? e.ref.transientIndex : 0;
    }
    return resolveSubshapeIndexForRef(*e.body, e.ref);
}

const FaceTriRange* faceRange(const ResolvedEntityInput& e, int i) {
    return e.mesh && i > 0 && size_t(i) < e.mesh->faceRanges.size() ? &e.mesh->faceRanges[i] : nullptr;
}

FaceLocalSample localSample(const ResolvedEntityInput& e, int index, const FaceQuickInfo& info,
                            const std::optional<Vec3>& worldPoint = {}) {
    auto uv = e.ref.hasPickUV ? std::optional(e.ref.pickUV) : std::nullopt;
    Vec3 local = info.samplePoint;
    if (worldPoint) local = e.worldXf.inverse().applyPoint(*worldPoint);
    else if (e.ref.hasExactPickPoint) local = e.worldXf.inverse().applyPoint(e.ref.exactPickPoint);
    else if (uv) local = fromGpPnt(BRepAdaptor_Surface(e.body->faceAt(index)).Value(uv->x, uv->y));
    else uv = Vec2{info.uMid, info.vMid};
    return e.body->sampleFaceAtPoint(index, local, uv);
}

std::optional<Vec3> keyPoint(const ResolvedEntityInput& e) {
    if (e.ref.hasExactPickPoint) return e.ref.exactPickPoint;
    if (e.isDatumPlane) return e.datumFrame.origin;
    if (!e.body || e.body->isNull()) return {};
    int i = entityIndex(e);
    Vec3 local;
    switch (e.ref.kind) {
        case SubshapeKind::Vertex:
            if (i < 1) return {};
            local = e.body->vertexPoint(i);
            break;
        case SubshapeKind::Edge: {
            if (i < 1) return {};
            auto edge = e.body->inspectEdge(i);
            local = edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse
                    ? edge.centerPt : edge.midPt;
            break;
        }
        case SubshapeKind::Face: {
            if (i < 1) return {};
            if (e.ref.hasPickUV) {
                auto sample = localSample(e, i, e.body->inspectFaceFast(i));
                if (!sample.valid) return {};
                local = sample.pointOnFace;
            } else if (auto range = faceRange(e, i); range && range->meshAreaMm2 > 0) {
                local = range->meshCentroid;
            } else local = e.body->inspectFaceExact(i).centroid;
            break;
        }
        default: local = e.body->boundingBox().center(); break;
    }
    return e.worldXf.applyPoint(local);
}

Vec3 revolutionAxis(const ResolvedEntityInput& e, int i, const FaceQuickInfo& f) {
    if (f.kind == AnalyticSurfaceKind::Revolution) {
        const auto dir = BRepAdaptor_Surface(e.body->faceAt(i)).AxeOfRevolution().Direction();
        return {dir.X(), dir.Y(), dir.Z()};
    }
    return f.localFrame.zAxis;
}

bool hasSurfaceAxis(AnalyticSurfaceKind kind) {
    return kind == AnalyticSurfaceKind::Cone || kind == AnalyticSurfaceKind::Cylinder ||
           kind == AnalyticSurfaceKind::Torus || kind == AnalyticSurfaceKind::Revolution;
}

ResolvedVector3D entityVector(const ResolvedEntityInput& e, UgVectorMethod method) {
    ResolvedVector3D r;
    if (e.isDatumPlane) {
        if (method == UgVectorMethod::CurveOrAxis) return {};
        r.unitDir = e.datumFrame.zAxis;
        r.anchorWorld = e.datumFrame.origin;
        if (e.ref.hasExactPickPoint && usableDirection(r.unitDir)) {
            const auto normal = r.unitDir.normalized();
            r.anchorWorld = e.ref.exactPickPoint-normal*(e.ref.exactPickPoint-e.datumFrame.origin).dot(normal);
        }
        r.summaryZh = "基准面法向";
    } else {
        const int i = entityIndex(e);
        if (i <= 0) return {};
        if (e.ref.kind == SubshapeKind::Face) {
            const auto f = e.body->inspectFaceFast(i);
            const bool axis = method == UgVectorMethod::CurveOrAxis ||
                (method == UgVectorMethod::Inferred &&
                 (f.kind == AnalyticSurfaceKind::Cylinder || f.kind == AnalyticSurfaceKind::Cone));
            if (axis) {
                if (!hasSurfaceAxis(f.kind)) return {};
                r.unitDir = e.worldXf.applyVector(revolutionAxis(e, i, f));
                Vec3 origin = f.localFrame.origin;
                if (f.kind == AnalyticSurfaceKind::Revolution)
                    origin = fromGpPnt(BRepAdaptor_Surface(e.body->faceAt(i)).AxeOfRevolution().Location());
                r.anchorWorld = e.worldXf.applyPoint(origin);
                r.summaryZh = "回转轴向";
            } else {
                auto sample = localSample(e, i, f);
                r.unitDir = e.worldXf.applyVector(sample.valid ? sample.outwardNormal : f.outwardNormal);
                r.anchorWorld = e.worldXf.applyPoint(sample.valid ? sample.pointOnFace : f.samplePoint);
                r.summaryZh = "曲面局部法向";
            }
        } else if (e.ref.kind == SubshapeKind::Edge && method != UgVectorMethod::FaceNormal) {
            auto edge = e.body->inspectEdge(i);
            Vec3 local = e.ref.hasExactPickPoint ? e.worldXf.inverse().applyPoint(e.ref.exactPickPoint) : edge.midPt;
            if (method == UgVectorMethod::Inferred && edge.kind == AnalyticCurveKind::Circle) {
                r.unitDir = e.worldXf.applyVector(edge.axisDir);
                local = edge.centerPt;
                r.summaryZh = "圆弧法向";
            } else {
                r.unitDir = e.worldXf.applyVector(e.body->curveTangentAtPoint(i, local));
                r.summaryZh = "曲线切向";
            }
            r.anchorWorld = e.worldXf.applyPoint(local);
        } else return {};
    }
    r.valid = usableDirection(r.unitDir);
    if (r.valid) r.unitDir = r.unitDir.normalized();
    return r;
}

std::string vectorText(const Vec3& v) {
    return " (" + fmtDouble(v.x,3) + ", " + fmtDouble(v.y,3) + ", " + fmtDouble(v.z,3) + ")";
}

bool isPlane(const ResolvedEntityInput& e) {
    return e.isDatumPlane || (e.body && e.ref.kind == SubshapeKind::Face && entityIndex(e) > 0 &&
        e.body->inspectFaceFast(entityIndex(e)).kind == AnalyticSurfaceKind::Plane);
}

bool isLineOrAxis(const ResolvedEntityInput& e) {
    const int i = entityIndex(e);
    if (i < 1 || e.isDatumPlane) return false;
    if (e.ref.kind == SubshapeKind::Edge) return e.body->inspectEdge(i).kind == AnalyticCurveKind::Line;
    return e.ref.kind == SubshapeKind::Face && hasSurfaceAxis(e.body->inspectFaceFast(i).kind);
}

double angleDegrees(Vec3 a, Vec3 b) {
    return std::atan2(a.cross(b).length(), a.dot(b)) * kRadToDeg;
}

TopoDS_Shape placedShape(const TopoDS_Shape& shape, const RigidTransform& xf) {
    if (isRigidIdentity(xf) || shape.IsNull()) return shape;
    const auto& m = xf.rot;
    gp_Trsf t;
    t.SetValues(m[0],m[1],m[2],xf.trans.x, m[3],m[4],m[5],xf.trans.y, m[6],m[7],m[8],xf.trans.z);
    return shape.Moved(TopLoc_Location(t));
}

BoundingBox3D shapeBounds(const TopoDS_Shape& shape, bool precise = false) {
    Bnd_Box b;
    if (shape.IsNull()) return {};
    if (precise) BRepBndLib::AddOptimal(shape,b,false,false);
    else BRepBndLib::Add(shape,b);
    if (b.IsVoid()) return {};
    double x0,y0,z0,x1,y1,z1;
    b.Get(x0,y0,z0,x1,y1,z1);
    return {{x0,y0,z0},{x1,y1,z1}};
}

BoundingBox3D worldBox(const BoundingBox3D& box, const RigidTransform& xf) {
    BoundingBox3D result;
    if (!box.valid()) return result;
    const Vec3 c = xf.applyPoint(box.center()), h = box.size()*0.5;
    const auto& m = xf.rot;
    const Vec3 extent{std::abs(m[0])*h.x+std::abs(m[1])*h.y+std::abs(m[2])*h.z,
                      std::abs(m[3])*h.x+std::abs(m[4])*h.y+std::abs(m[5])*h.z,
                      std::abs(m[6])*h.x+std::abs(m[7])*h.y+std::abs(m[8])*h.z};
    return {c-extent,c+extent};
}

} // namespace

ResolvedVector3D AnalysisOps::resolveVector(const UgVectorSpec& spec, const CoordinateSystem& wcs) {
    ResolvedVector3D r;
    try {
        switch (spec.method) {
            case UgVectorMethod::ByCoefficients:
                r.unitDir = spec.customIJK;
                r.summaryZh = "分量矢量";
                break;
            case UgVectorMethod::PrincipalAxis: {
                if (spec.principalAxisIndex < 0 || spec.principalAxisIndex >= 6) return {};
                const auto frame = spec.useWcsAxes ? wcs : CoordinateSystem::worldXY();
                const Vec3 axes[]{frame.xAxis,frame.yAxis,frame.zAxis};
                r.unitDir = axes[spec.principalAxisIndex/2] * (spec.principalAxisIndex%2 ? -1 : 1);
                r.anchorWorld = frame.origin;
                r.summaryZh = spec.useWcsAxes ? "工作坐标轴" : "绝对坐标轴";
                break;
            }
            case UgVectorMethod::TwoPoints:
            case UgVectorMethod::PointAndSurface: {
                if (!spec.primaryRef || !spec.secondaryRef) return {};
                auto point = keyPoint(*spec.primaryRef);
                if (!point) return {};
                r.anchorWorld = *point;
                const auto& second = *spec.secondaryRef;
                if (spec.method == UgVectorMethod::TwoPoints) {
                    auto end = keyPoint(second);
                    if (!end) return {};
                    r.unitDir = *end - *point;
                    r.summaryZh = "两点矢量";
                } else {
                    r.summaryZh = "点和面矢量";
                    if (second.isDatumPlane) r.unitDir = second.datumFrame.zAxis;
                    else {
                        int i = entityIndex(second);
                        if (i < 1 || second.ref.kind != SubshapeKind::Face) return {};
                        auto sample = localSample(second, i, second.body->inspectFaceFast(i), point);
                        if (!sample.valid) return {};
                        Vec3 delta = second.worldXf.applyPoint(sample.pointOnFace) - *point;
                        r.unitDir = delta.lengthSq() > 1e-6 ? delta : second.worldXf.applyVector(sample.outwardNormal);
                    }
                }
                break;
            }
            case UgVectorMethod::Inferred:
            case UgVectorMethod::FaceNormal:
            case UgVectorMethod::CurveOrAxis:
                if (!spec.primaryRef) return {};
                r = entityVector(*spec.primaryRef, spec.method);
                if (!r.valid) return {};
                break;
            default: return {};
        }
        if (!usableDirection(r.unitDir)) return {};
        r.unitDir = r.unitDir.normalized();
        if (spec.reversed) r.unitDir = -r.unitDir;
        r.valid = true;
        r.summaryZh += vectorText(r.unitDir);
    } catch (const Standard_Failure&) { return {}; }
    return r;
}

Result<AngleMeasureResult> AnalysisOps::measureAngleExtended(AngleMeasureMethod method,
        const std::optional<ResolvedVector3D>& vec1, const std::optional<ResolvedVector3D>& vec2,
        const std::vector<ResolvedEntityInput>& picked, int quadrant, const std::optional<Vec3>& planeNormal) {
    using Report = Result<AngleMeasureResult>;
    AngleMeasureResult r;
    bool linePlane = false;
    try {
        if (method == AngleMeasureMethod::ThreePoints) {
            if (picked.size() != 3) return Report::failure(ErrorCode::InvalidInput, "请选择顶点和两个端点");
            auto p0 = keyPoint(picked[0]), p1 = keyPoint(picked[1]), p2 = keyPoint(picked[2]);
            if (!p0 || !p1 || !p2) return Report::failure(ErrorCode::InvalidInput, "无法解析测量点");
            r.vertexWorld = *p0;
            r.anchor1World = *p1; r.anchor2World = *p2;
            r.dir1Unit = *p1-*p0; r.dir2Unit = *p2-*p0;
        } else {
            auto a = vec1, b = vec2;
            if (method == AngleMeasureMethod::TwoObjects) {
                if (picked.size() != 2) return Report::failure(ErrorCode::InvalidInput, "请选择两个对象");
                bool axisA = isLineOrAxis(picked[0]), axisB = isLineOrAxis(picked[1]);
                a = entityVector(picked[0], axisA ? UgVectorMethod::CurveOrAxis : UgVectorMethod::Inferred);
                b = entityVector(picked[1], axisB ? UgVectorMethod::CurveOrAxis : UgVectorMethod::Inferred);
                linePlane = (axisA && isPlane(picked[1])) || (axisB && isPlane(picked[0]));
            }
            if (!a || !b || !a->valid || !b->valid) return Report::failure(ErrorCode::InvalidInput, "需要两个有效矢量");
            r.vertexWorld = r.anchor1World = a->anchorWorld; r.anchor2World = b->anchorWorld;
            r.dir1Unit = a->unitDir; r.dir2Unit = b->unitDir;
        }
        if (!usableDirection(r.dir1Unit) || !usableDirection(r.dir2Unit))
            return Report::failure(ErrorCode::DegenerateGeometry, "零长度矢量没有夹角");
        r.dir1Unit = r.dir1Unit.normalized(); r.dir2Unit = r.dir2Unit.normalized();
        r.innerAngleDeg = linePlane ? std::asin(std::clamp(std::abs(r.dir1Unit.dot(r.dir2Unit)),0.0,1.0))*kRadToDeg :
                                      angleDegrees(r.dir1Unit,r.dir2Unit);
        r.supplementaryAngleDeg = 180-r.innerAngleDeg;
        r.reflexAngleDeg = 360-r.innerAngleDeg;
        if (quadrant < 0 || quadrant > 2) return Report::failure(ErrorCode::InvalidInput, "无效的角度象限");
        r.primaryAngleDeg = quadrant == 1 ? r.supplementaryAngleDeg : quadrant == 2 ? r.reflexAngleDeg : r.innerAngleDeg;
        if (planeNormal && usableDirection(*planeNormal)) {
            Vec3 n = planeNormal->normalized();
            Vec3 a = r.dir1Unit-n*r.dir1Unit.dot(n), b = r.dir2Unit-n*r.dir2Unit.dot(n);
            r.hasProjectedAngle = usableDirection(a) && usableDirection(b);
            if (r.hasProjectedAngle) r.projectedAngleDeg = angleDegrees(a,b);
        }
        r.summaryZh = std::string(linePlane ? "直线与平面夹角 " : "夹角 ") + fmtDouble(r.primaryAngleDeg) + "°";
        return Report::success(r);
    } catch (const Standard_Failure&) { return Report::failure(ErrorCode::InvalidOutput, "角度测量失败"); }
}

Result<MultiBodyMeasureResult> AnalysisOps::measureBodies(const std::vector<ResolvedEntityInput>& bodies,
        double density, bool allowApproximation) {
    using Report = Result<MultiBodyMeasureResult>;
    if (bodies.empty() || !std::isfinite(density) || density < 0)
        return Report::failure(ErrorCode::InvalidInput, "需要几何体和有效密度");
    MultiBodyMeasureResult r;
    r.densityKgPerM3 = density;
    EngineeringMaterial material;
    material.densityKgPerM3 = density;
    struct PlacedMass { MassProperties properties; Vec3 center; const RigidTransform& xf; };
    std::vector<PlacedMass> placed;
    Vec3 volumeCenter{}, areaCenter{};
    try {
        for (const auto& e : bodies) {
            if (!e.body || e.body->isNull() || !e.body->faceCount())
                return Report::failure(ErrorCode::InvalidInput, "无法测量空几何体");
            bool approximate = false;
            auto mp = allowApproximation && e.mesh ? computeFastMassProperties(*e.body, *e.mesh, material, &approximate)
                                                   : computeMassProperties(*e.body, material);
            r.isApproximateMesh |= approximate;
            if (e.body->isSheetBody()) ++r.sheetCount;
            else ++r.solidCount;
            const Vec3 g = e.worldXf.applyPoint(mp.centerOfGravity);
            placed.push_back({mp,g,e.worldXf});
            r.surfaceAreaMm2 += mp.surfaceAreaMm2;
            r.volumeMm3 += mp.volumeMm3;
            if (mp.volumeMm3 > 0) volumeCenter = volumeCenter + (g-volumeCenter)*(mp.volumeMm3/r.volumeMm3);
            if (mp.surfaceAreaMm2 > 0) areaCenter = areaCenter + (g-areaCenter)*(mp.surfaceAreaMm2/r.surfaceAreaMm2);
            const auto localBounds = e.mesh && approximate && e.mesh->bounds.valid() ? e.mesh->bounds : e.body->boundingBox();
            if (e.worldXf.rot == RigidTransform::identity().rot) {
                r.worldBounds.expand(worldBox(localBounds,e.worldXf));
            } else if (approximate && e.mesh) {
                for (const auto& v : e.mesh->vertices) r.worldBounds.expand(e.worldXf.applyPoint(meshPoint(v)));
            } else {
                r.worldBounds.expand(shapeBounds(placedShape(e.body->shape(),e.worldXf),e.body->faceCount() <= 128));
            }
            r.massKg += mp.massKg;
        }
        r.massGrams = 1000*r.massKg;
        r.centerOfGravityWorld = r.volumeMm3 > 0 ? volumeCenter : areaCenter;
        for (const auto& body : placed) {
            const auto& rot = body.xf.rot;
            const auto& t = body.properties.inertiaTensorKgMm2;
            const Vec3 offset = body.center-r.centerOfGravityWorld;
            const double d[]{offset.x,offset.y,offset.z};
            for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
                double value = body.properties.massKg*((i == j ? offset.lengthSq() : 0)-d[i]*d[j]);
                for (int k = 0; k < 3; ++k) for (int l = 0; l < 3; ++l)
                    value += rot[3*i+k]*t[3*k+l]*rot[3*j+l];
                r.inertiaTensorKgMm2[3*i+j] += value;
            }
        }
        const Vec3 moments = principalMoments(r.inertiaTensorKgMm2);
        r.principalMomentsKgMm2 = {moments.x,moments.y,moments.z};
        r.summaryZh = std::string(r.isApproximateMesh ? "网格估算质量 " : "质量 ") + fmtDouble(r.massGrams) + " g";
        return Report::success(r);
    } catch (const Standard_Failure&) { return Report::failure(ErrorCode::InvalidOutput, "体测量失败"); }
}

namespace {
const EdgePolyline* edgePolyline(const RenderMesh* mesh, int i) {
    if (!mesh) return nullptr;
    auto it = std::lower_bound(mesh->edges.begin(), mesh->edges.end(), i,
                               [](const EdgePolyline& edge, int idx) { return edge.edgeIndex < idx; });
    return it != mesh->edges.end() && it->edgeIndex == i ? &*it : nullptr;
}

double facePerimeter(const ResolvedEntityInput& e, int i) {
    auto edges = e.body->faceBoundaryEdges(i);
    double length = 0;
    for (int edge : edges) {
        const auto* poly = edges.size() > 32 ? edgePolyline(e.mesh, edge) : nullptr;
        if (poly && poly->points.size() >= 2) {
            for (size_t j = 1; j < poly->points.size(); ++j) length += (poly->points[j]-poly->points[j-1]).length();
        } else length += e.body->inspectEdge(edge).lengthMm;
    }
    return length;
}
} // namespace

Result<MultiFaceMeasureResult> AnalysisOps::measureFaces(const std::vector<ResolvedEntityInput>& faces,
        const Vec3& pull) {
    using Report = Result<MultiFaceMeasureResult>;
    if (faces.empty() || !usableDirection(pull)) return Report::failure(ErrorCode::InvalidInput, "需要面和拔模方向");
    MultiFaceMeasureResult r;
    try {
        for (const auto& e : faces) {
            const int i = entityIndex(e);
            if (e.isDatumPlane || e.ref.kind != SubshapeKind::Face || i < 1)
                return Report::failure(ErrorCode::InvalidInput, "请选择实体上的面");
            const auto* range = faceRange(e, i);
            r.totalAreaMm2 += faces.size() > 4 && e.body->faceCount() > 128 && range && range->meshAreaMm2 > 0
                ? range->meshAreaMm2 : e.body->inspectFaceExact(i).areaMm2;
            r.totalPerimeterMm += facePerimeter(e,i);
            if (++r.faceCount != 1) continue;
            const auto f = e.body->inspectFaceFast(i);
            const char* names[]{"平面","圆柱面","圆锥面","球面","圆环面","样条曲面","回转面","拉伸面","一般曲面"};
            r.primaryKind = f.kind; r.surfaceTypeZh = names[static_cast<int>(f.kind)];
            r.analyticRadiusMm = f.radius; r.semiAngleDeg = f.semiAngleRad*kRadToDeg;
            auto sample = localSample(e, i, f);
            r.samplePointWorld = e.worldXf.applyPoint(sample.valid ? sample.pointOnFace : f.samplePoint);
            r.normalWorld = e.worldXf.applyVector(sample.valid ? sample.outwardNormal : f.outwardNormal).normalized();
            r.draftAngleDeg = std::asin(std::clamp(r.normalWorld.dot(pull.normalized()),-1.0,1.0))*kRadToDeg;
            r.hasLocalCurvature = sample.valid && sample.hasCurvature;
            r.minCurvatureRadiusMm = sample.minCurvatureRadiusMm;
            r.maxCurvatureRadiusMm = sample.maxCurvatureRadiusMm;
            r.gaussianCurvature = sample.gaussianCurvatureInvMm2;
            r.meanCurvature = sample.meanCurvatureInvMm;
        }
        return Report::success(r);
    } catch (const Standard_Failure&) { return Report::failure(ErrorCode::InvalidOutput, "面测量失败"); }
}

Result<MultiCurveMeasureResult> AnalysisOps::measureCurves(const std::vector<ResolvedEntityInput>& edges) {
    using Report = Result<MultiCurveMeasureResult>;
    if (edges.empty()) return Report::failure(ErrorCode::InvalidInput, "请选择曲线");
    MultiCurveMeasureResult r;
    try {
        for (const auto& e : edges) {
            const int i = entityIndex(e);
            if (e.ref.kind != SubshapeKind::Edge || i < 1) return Report::failure(ErrorCode::InvalidInput, "需要有效边");
            const auto edge = e.body->inspectEdge(i);
            if (edge.lengthMm <= 0) return Report::failure(ErrorCode::DegenerateGeometry, "边的长度为零");
            r.totalLengthMm += edge.lengthMm;
            const Vec3 a = e.worldXf.applyPoint(edge.startPt), b = e.worldXf.applyPoint(edge.endPt);
            if (++r.edgeCount == 1) {
                r.startWorld = a; r.endWorld = b;
                r.primaryKind = edge.kind;
                const char* names[]{"直线","圆弧","椭圆","样条曲线","贝塞尔曲线","一般曲线"};
                r.curveTypeZh = names[static_cast<int>(edge.kind)];
                r.hasRadius = edge.kind == AnalyticCurveKind::Circle;
                if (r.hasRadius) { r.radiusMm = edge.radius; r.diameterMm = 2*edge.radius; }
                if (r.hasRadius || edge.kind == AnalyticCurveKind::Ellipse) r.centerWorld = e.worldXf.applyPoint(edge.centerPt);
            } else if ((a-r.endWorld).lengthSq() < 1e-12) r.endWorld = b;
            else if ((b-r.endWorld).lengthSq() < 1e-12) r.endWorld = a;
            else if ((a-r.startWorld).lengthSq() < 1e-12) r.startWorld = b;
            else if ((b-r.startWorld).lengthSq() < 1e-12) r.startWorld = a;
            else r.endWorld = b;

            double radius = 0;
            if (edge.kind == AnalyticCurveKind::Circle) radius = edge.radius;
            else if (edge.kind != AnalyticCurveKind::Line && edge.lengthMm > 0) {
                BRepAdaptor_Curve curve(e.body->edgeAt(i));
                BRepLProp_CLProps local(curve, 2, 1e-8);
                for (int k = 0; k <= 32; ++k) {
                    local.SetParameter(std::lerp(curve.FirstParameter(), curve.LastParameter(), k/32.0));
                    if (!local.IsTangentDefined()) continue;
                    double curvature = std::abs(local.Curvature());
                    if (curvature > 1e-12 && (radius == 0 || 1/curvature < radius)) radius = 1/curvature;
                }
            }
            if (radius > 0 && (r.minCurvatureRadiusMm == 0 || radius < r.minCurvatureRadiusMm)) r.minCurvatureRadiusMm = radius;
        }
        r.chordLengthMm = (r.endWorld-r.startWorld).length();
        return Report::success(r);
    } catch (const Standard_Failure&) { return Report::failure(ErrorCode::InvalidOutput, "曲线测量失败"); }
}

namespace {

gp_Pnt gpPoint(Vec3 p) { return {p.x,p.y,p.z}; }

TopoDS_Shape selectedShape(const ResolvedEntityInput& e) {
    if (e.ref.hasExactPickPoint && (e.ref.kind == SubshapeKind::Vertex || !e.body || e.body->isNull()))
        return BRepBuilderAPI_MakeVertex(gpPoint(e.ref.exactPickPoint)).Shape();
    if (!e.body || e.body->isNull()) return {};
    auto shape = extractTargetSubshape(*e.body, e.ref.kind, entityIndex(e));
    return shape.ok() ? placedShape(*shape.value, e.worldXf) : TopoDS_Shape{};
}

using ShapeMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;

ShapeMap selectedFaces(const ResolvedEntityInput& e) {
    ShapeMap faces;
    if (!e.body || !wholeBody(e.ref.kind) || e.ref.transientIndex <= 0) return faces;
    auto shape = extractTargetSubshape(*e.body, e.ref.kind, e.ref.transientIndex);
    if (!shape.ok()) throw std::invalid_argument(shape.message);
    if (!shape.value->IsSame(e.body->shape())) TopExp::MapShapes(*shape.value, TopAbs_FACE, faces);
    return faces;
}

struct SurfacePoint {
    Vec3 world;
    int face = 0;
    Vec2 uv{};
};

template<class Visitor>
bool visitPoints(const ResolvedEntityInput& e, Visitor visit) {
    if (e.isDatumPlane) return false; // Directional extent of an infinite datum is unbounded.
    if (e.ref.kind == SubshapeKind::Vertex || !e.body || e.body->isNull()) {
        if (auto p = keyPoint(e)) { visit(SurfacePoint{*p}); return true; }
        return false;
    }
    if (!e.body || e.body->isNull()) return false;
    const int idx = entityIndex(e);
    if (e.ref.kind == SubshapeKind::Edge) {
        if (idx < 1) return false;
        auto poly = edgePolyline(e.mesh,idx);
        if (poly && !poly->points.empty()) {
            for (auto p : poly->points) visit(SurfacePoint{e.worldXf.applyPoint(p)});
        } else {
            BRepAdaptor_Curve curve(e.body->edgeAt(idx));
            const int steps = curve.GetType() == GeomAbs_Line ? 1 : 32;
            for (int k = 0; k <= steps; ++k) {
                const double u = std::lerp(curve.FirstParameter(),curve.LastParameter(),double(k)/steps);
                visit(SurfacePoint{e.worldXf.applyPoint(fromGpPnt(curve.Value(u)))});
            }
        }
        return true;
    }
    RenderMesh fallback;
    const RenderMesh* mesh = e.mesh;
    if (!mesh || mesh->vertices.empty()) {
        fallback = Tessellator::tessellate(*e.body);
        mesh = &fallback;
    }
    const auto filter = selectedFaces(e);
    auto emit = [&](const MeshVertex& v) {
        visit(SurfacePoint{e.worldXf.applyPoint(meshPoint(v)), v.faceIndex, {v.u,v.v}});
    };
    if (e.ref.kind == SubshapeKind::Face && idx > 0 && size_t(idx) < mesh->faceRanges.size()) {
        const auto& range = mesh->faceRanges[idx];
        size_t end = size_t(range.firstIndex) + range.indexCount;
        if (end > mesh->indices.size()) return false;
        for (size_t i = range.firstIndex; i < end; ++i) {
            auto v = mesh->indices[i];
            if (v >= mesh->vertices.size()) return false;
            emit(mesh->vertices[v]);
        }
        return range.indexCount > 0;
    }
    bool any = false;
    for (const auto& v : mesh->vertices) {
        if (e.ref.kind == SubshapeKind::Face && v.faceIndex != idx) continue;
        if (!filter.IsEmpty() && !filter.Contains(e.body->faceAt(v.faceIndex))) continue;
        emit(v);
        any = true;
    }
    return any;
}

// Improve the winning mesh witness on its trimmed B-Rep face and boundary curves.
// Each parameter search has a fixed iteration count, including on periodic surfaces.
template<class Score>
void refinePoint(const ResolvedEntityInput& e, SurfacePoint& witness, Score score,
                 const std::optional<Vec3>& oppositeWorld = {}) {
    if (!e.body || e.ref.kind == SubshapeKind::Vertex) return;
    const auto improveEdge = [&](int edge) {
        if (BRep_Tool::Degenerated(e.body->edgeAt(edge))) return;
        BRepAdaptor_Curve curve(e.body->edgeAt(edge));
        const double first = curve.FirstParameter(), last = curve.LastParameter();
        if (!std::isfinite(first) || !std::isfinite(last) || first >= last) return;
        auto point = [&](double u) { return e.worldXf.applyPoint(fromGpPnt(curve.Value(u))); };
        int best = 0;
        const int steps = curve.GetType() == GeomAbs_Line ? 1 : 16;
        double bestScore = -std::numeric_limits<double>::infinity();
        for (int k = 0; k <= steps; ++k) {
            Vec3 p = point(std::lerp(first,last,double(k)/steps));
            double v = score(p);
            if (v > bestScore) { bestScore = v; best = k; }
            if (v > score(witness.world)) witness.world = p;
        }
        if (steps == 1) return;
        if (oppositeWorld) {
            const gp_Pnt opposite = gpPoint(e.worldXf.inverse().applyPoint(*oppositeWorld));
            Extrema_ExtPC extrema(opposite,curve,first,last);
            if (extrema.IsDone()) {
                for (int k = 1; k <= extrema.NbExt(); ++k) {
                    auto p = e.worldXf.applyPoint(fromGpPnt(extrema.Point(k).Value()));
                    if (score(p) > score(witness.world)) witness.world = p;
                }
                return;
            }
        }
        double lo = std::lerp(first,last,double(std::max(0,best-1))/steps);
        double hi = std::lerp(first,last,double(std::min(steps,best+1))/steps);
        for (int k = 0; k < 30; ++k) {
            double l = std::lerp(lo,hi,1.0/3), h = std::lerp(lo,hi,2.0/3);
            if (score(point(l)) < score(point(h))) lo = l;
            else hi = h;
        }
        auto p = point(std::midpoint(lo,hi));
        if (score(p) > score(witness.world)) witness.world = p;
    };
    if (e.ref.kind == SubshapeKind::Edge) { improveEdge(entityIndex(e)); return; }
    if (witness.face < 1 || witness.face > e.body->faceCount()) return;
    auto face = e.body->faceAt(witness.face);
    BRepAdaptor_Surface surface(face);
    if (surface.GetType() != GeomAbs_Plane) {
        double u0,u1,v0,v1;
        BRepTools::UVBounds(face,u0,u1,v0,v1);
        double du = (u1-u0)/16, dv = (v1-v0)/16;
        BRepTopAdaptor_FClass2d trim(face,1e-8);
        bool stationary = false;
        if (oppositeWorld) {
            Extrema_GenLocateExtPS solver(surface);
            solver.Perform(gpPoint(e.worldXf.inverse().applyPoint(*oppositeWorld)),witness.uv.x,witness.uv.y);
            if (solver.IsDone()) {
                double u,v;
                solver.Point().Parameter(u,v);
                auto p = e.worldXf.applyPoint(fromGpPnt(solver.Point().Value()));
                if (score(p) >= score(witness.world) && trim.Perform({u,v}) != TopAbs_OUT) {
                    witness = {p,witness.face,{u,v}};
                    stationary = true;
                }
            }
        }
        for (int k = 0; !stationary && k < 32; ++k) {
            const Vec2 seed = witness.uv;
            for (int x = -1; x <= 1; ++x) for (int y = -1; y <= 1; ++y) {
                Vec2 uv{std::clamp(seed.x+x*du,u0,u1), std::clamp(seed.y+y*dv,v0,v1)};
                auto p = e.worldXf.applyPoint(fromGpPnt(surface.Value(uv.x,uv.y)));
                if (score(p) > score(witness.world) && trim.Perform({uv.x,uv.y}) != TopAbs_OUT)
                    witness = {p,witness.face,uv};
            }
            if (witness.uv.x == seed.x && witness.uv.y == seed.y) { du *= 0.5; dv *= 0.5; }
        }
    }
    for (int edge : e.body->faceBoundaryEdges(witness.face)) improveEdge(edge);
}

// Hierarchical box-pair search. Leaves carry face indices for minimum distance
// or witness indices for maximum distance. Both queries prune entire Cartesian products.
struct BoxItem { BoundingBox3D box; int index; };
struct BoxNode { BoundingBox3D box; int first, end, left = -1, right = -1; };
struct BoxTree {
    std::vector<BoxItem> items;
    std::vector<BoxNode> nodes;
    explicit BoxTree(std::vector<BoxItem> input) : items(std::move(input)) {
        nodes.reserve(items.size()/3+1);
        if (!items.empty()) build(0,static_cast<int>(items.size()));
    }

    int build(int first, int end) {
        BoxNode node{{},first,end};
        for (int i = first; i < end; ++i) node.box.expand(items[i].box);
        int id = static_cast<int>(nodes.size());
        nodes.push_back(node);
        if (end-first <= 12) return id;
        const Vec3 size = node.box.size();
        const int axis = size.x >= size.y && size.x >= size.z ? 0 : size.y >= size.z ? 1 : 2;
        const auto center = [axis](const BoundingBox3D& box) {
            if (axis == 0) return box.minPt.x+box.maxPt.x;
            if (axis == 1) return box.minPt.y+box.maxPt.y;
            return box.minPt.z+box.maxPt.z;
        };
        int mid = std::midpoint(first,end);
        std::nth_element(items.begin()+first,items.begin()+mid,items.begin()+end,
            [&](const BoxItem& a, const BoxItem& b) { return center(a.box) < center(b.box); });
        nodes[id].left = build(first,mid);
        nodes[id].right = build(mid,end);
        return id;
    }
};

double boxDistance2(const BoundingBox3D& a, const BoundingBox3D& b, bool farthest) {
    auto gap = [farthest](double a0,double a1,double b0,double b1) {
        return farthest ? std::max(a1-b0,b1-a0) : std::max({a0-b1,b0-a1,0.0});
    };
    return Vec3{gap(a.minPt.x,a.maxPt.x,b.minPt.x,b.maxPt.x),gap(a.minPt.y,a.maxPt.y,b.minPt.y,b.maxPt.y),
                gap(a.minPt.z,a.maxPt.z,b.minPt.z,b.maxPt.z)}.lengthSq();
}

struct BoxPair { double priority; int a,b; std::size_t remaining = 1; };
std::vector<BoxPair> bestBoxPairs(const BoxTree& a, const BoxTree& b, bool farthest, size_t count) {
    std::vector<BoxPair> best;
    if (a.nodes.empty() || b.nodes.empty()) return best;
    auto priority = [farthest](const BoundingBox3D& lhs,const BoundingBox3D& rhs) {
        double d = boxDistance2(lhs,rhs,farthest);
        return farthest ? -d : d;
    };
    best.reserve(count+1);
    auto cmp = [](const BoxPair& x,const BoxPair& y) {
        return x.priority == y.priority ? x.remaining > y.remaining : x.priority > y.priority;
    };
    std::priority_queue<BoxPair,std::vector<BoxPair>,decltype(cmp)> queue(cmp);
    auto enqueue = [&](int i,int j) {
        double p = priority(a.nodes[i].box,b.nodes[j].box);
        if (best.size() < count || p < best.back().priority) {
            const auto remaining = size_t(a.nodes[i].end-a.nodes[i].first) * size_t(b.nodes[j].end-b.nodes[j].first);
            queue.push({p,i,j,remaining});
        }
    };
    enqueue(0,0);
    while (!queue.empty()) {
        auto pair = queue.top(); queue.pop();
        if (best.size() == count && pair.priority >= best.back().priority) break;
        const auto& x = a.nodes[pair.a];
        const auto& y = b.nodes[pair.b];
        if (x.left >= 0 && (y.left < 0 || x.end-x.first >= y.end-y.first)) {
            enqueue(x.left,pair.b); enqueue(x.right,pair.b);
        } else if (y.left >= 0) {
            enqueue(pair.a,y.left); enqueue(pair.a,y.right);
        } else {
            for (int i = x.first; i < x.end; ++i) for (int j = y.first; j < y.end; ++j) {
                const auto& lhs = a.items[i]; const auto& rhs = b.items[j];
                const double p = priority(lhs.box,rhs.box);
                if (best.size() == count && p >= best.back().priority) continue;
                auto pos = std::upper_bound(best.begin(),best.end(),p,
                    [](double v,const BoxPair& candidate) { return v < candidate.priority; });
                best.insert(pos,{p,lhs.index,rhs.index});
                if (best.size() > count) best.pop_back();
            }
        }
    }
    return best;
}

bool maximumWitness(const ResolvedEntityInput& a,const ResolvedEntityInput& b, ExtendedDistanceResult& r) {
    struct Cloud {
        std::vector<SurfacePoint> points;
        BoundingBox3D bounds;
        void add(const SurfacePoint& p) {
            points.push_back(p);
            bounds.expand(p.world);
        }
        int farthest(Vec3 from) const {
            double best = -1;
            int idx = 0;
            for (size_t i = 0; i < points.size(); ++i) {
                double d = (points[i].world-from).lengthSq();
                if (d > best) { idx = int(i); best = d; }
            }
            return idx;
        }
        std::vector<BoxItem> candidates(const BoundingBox3D& other, double best) const {
            std::vector<BoxItem> items;
            for (size_t i = 0; i < points.size(); ++i) {
                BoundingBox3D box{points[i].world,points[i].world};
                if (boxDistance2(box,other,true) > best) items.push_back({box,int(i)});
            }
            return items;
        }
    };
    Cloud ca,cb;
    auto meshBody = [](const ResolvedEntityInput& e) {
        return !e.isDatumPlane && wholeBody(e.ref.kind) && e.body && e.mesh &&
               e.mesh->faceRanges.size() == size_t(e.body->faceCount())+1 && e.mesh->vertices.size() > 4096;
    };
    if (meshBody(a) && meshBody(b)) {
        // Bound whole faces before touching their vertices. A large STEP body often has
        // only a handful of end faces capable of improving a known pair of witnesses.
        auto faceBoxes = [](const ResolvedEntityInput& e) {
            std::vector<BoxItem> boxes;
            const auto filter = selectedFaces(e);
            for (int i = 1; i < int(e.mesh->faceRanges.size()); ++i) {
                const auto& range = e.mesh->faceRanges[i];
                if (!range.indexCount || !range.bounds.valid() ||
                    (!filter.IsEmpty() && !filter.Contains(e.body->faceAt(i)))) continue;
                // Face bounds use double OCCT nodes. Include rounding to float mesh positions.
                auto local = range.bounds;
                Vec3 margin{
                    std::max(std::abs(local.minPt.x),std::abs(local.maxPt.x)),
                    std::max(std::abs(local.minPt.y),std::abs(local.maxPt.y)),
                    std::max(std::abs(local.minPt.z),std::abs(local.maxPt.z))};
                margin = margin*std::numeric_limits<float>::epsilon();
                local.minPt = local.minPt-margin; local.maxPt = local.maxPt+margin;
                boxes.push_back({worldBox(local,e.worldXf),i});
            }
            return boxes;
        };
        auto lhs = faceBoxes(a), rhs = faceBoxes(b);
        if (lhs.empty() || rhs.empty()) return false;
        auto bounds = [](const std::vector<BoxItem>& faces) {
            BoundingBox3D box;
            for (const auto& f : faces) box.expand(f.box);
            return box;
        };
        const auto boxA = bounds(lhs), boxB = bounds(rhs);
        auto seed = [](const ResolvedEntityInput& e, const std::vector<BoxItem>& faces, Vec3 from) {
            const BoundingBox3D target{from,from};
            auto bestFace = std::max_element(faces.begin(),faces.end(),[&](const BoxItem& x,const BoxItem& y) {
                return boxDistance2(x.box,target,true) < boxDistance2(y.box,target,true);
            });
            const auto& range = e.mesh->faceRanges[bestFace->index];
            SurfacePoint winner;
            double best = -1;
            const auto end = size_t(range.firstIndex)+range.indexCount;
            if (end > e.mesh->indices.size()) throw std::invalid_argument("Invalid mesh face range");
            for (size_t i = range.firstIndex; i < end; ++i) {
                const auto& v = e.mesh->vertices.at(e.mesh->indices[i]);
                Vec3 p = e.worldXf.applyPoint(meshPoint(v));
                double d = (p-from).lengthSq();
                if (d > best) { best = d; winner = {p,bestFace->index,{v.u,v.v}}; }
            }
            return winner;
        };
        auto p = seed(a,lhs,boxB.center());
        auto q = seed(b,rhs,p.world);
        p = seed(a,lhs,q.world);
        const double lower = (p.world-q.world).lengthSq();
        ca.add(p); cb.add(q);
        auto collect = [&](const ResolvedEntityInput& e,const std::vector<BoxItem>& faces,
                           const BoundingBox3D& other,Cloud& cloud) {
            std::vector<bool> eligible(e.mesh->faceRanges.size());
            for (const auto& f : faces) eligible[f.index] = boxDistance2(f.box,other,true) > lower;
            for (const auto& v : e.mesh->vertices) {
                if (v.faceIndex < 1 || size_t(v.faceIndex) >= eligible.size() || !eligible[v.faceIndex]) continue;
                Vec3 w = e.worldXf.applyPoint(meshPoint(v));
                if (boxDistance2({w,w},other,true) > lower) cloud.add({w,v.faceIndex,{v.u,v.v}});
            }
        };
        collect(a,lhs,boxB,ca);
        collect(b,rhs,boxA,cb);
    } else {
        if (a.mesh && wholeBody(a.ref.kind)) ca.points.reserve(a.mesh->vertices.size());
        if (b.mesh && wholeBody(b.ref.kind)) cb.points.reserve(b.mesh->vertices.size());
        if (!visitPoints(a,[&](SurfacePoint p){ ca.add(p); }) ||
            !visitPoints(b,[&](SurfacePoint p){ cb.add(p); })) return false;
    }
    // A pair of actual mesh vertices supplies a lower bound. Exclude every vertex
    // whose opposite box cannot beat it before allocating either search tree.
    int ia = ca.farthest(cb.bounds.center());
    int ib = cb.farthest(ca.points[ia].world);
    ia = ca.farthest(cb.points[ib].world);
    double best = (ca.points[ia].world-cb.points[ib].world).lengthSq();
    if (boxDistance2(ca.bounds,cb.bounds,true) > best) {
        auto lhs = ca.candidates(cb.bounds,best), rhs = cb.candidates(ca.bounds,best);
        if (!lhs.empty() && !rhs.empty()) {
            if (lhs.size() <= 1024/rhs.size()) {
                for (const auto& x : lhs) for (const auto& y : rhs) {
                    double d = (x.box.minPt-y.box.minPt).lengthSq();
                    if (d > best) { best = d; ia = x.index; ib = y.index; }
                }
            } else {
                auto pairs = bestBoxPairs(BoxTree(std::move(lhs)),BoxTree(std::move(rhs)),true,1);
                if (!pairs.empty() && -pairs.front().priority > best) {
                    ia = pairs.front().a;
                    ib = pairs.front().b;
                }
            }
        }
    }
    auto p = ca.points[ia], q = cb.points[ib];
    for (int i = 0; i < 4; ++i) {
        const double before = (q.world-p.world).lengthSq();
        refinePoint(a,p,[&](Vec3 v){ return (v-q.world).lengthSq(); },q.world);
        refinePoint(b,q,[&](Vec3 v){ return (v-p.world).lengthSq(); },p.world);
        if ((q.world-p.world).lengthSq()-before < 1e-12) break;
    }
    r.pointA = p.world;
    r.pointB = q.world;
    r.primaryValueMm = r.maxDistanceMm = (r.pointB-r.pointA).length();
    return true;
}
} // namespace

Result<PointExtremeMeasureResult> AnalysisOps::measurePointOrExtremes(bool extremeMode,
        const std::vector<ResolvedEntityInput>& targets,const ResolvedVector3D& direction,const CoordinateSystem& wcs) {
    using Report = Result<PointExtremeMeasureResult>;
    if (targets.empty()) return Report::failure(ErrorCode::InvalidInput, "请选择测量对象");
    try {
        PointExtremeMeasureResult r;
        r.isExtremeMode = extremeMode;
        if (extremeMode) {
            if (!direction.valid || !usableDirection(direction.unitDir)) return Report::failure(ErrorCode::InvalidInput,"请指定有效方向");
            r.directionWorld = direction.unitDir.normalized();
            r.minProjMm = std::numeric_limits<double>::infinity();
            r.maxProjMm = -r.minProjMm;
            auto projection = [&](Vec3 p) { return p.dot(r.directionWorld); };
            for (const auto& e : targets) {
                SurfacePoint low,high;
                double min = std::numeric_limits<double>::infinity(), max = -min;
                if (!visitPoints(e,[&](SurfacePoint p) {
                    const double s = projection(p.world);
                    if (s < min) { min = s; low = p; }
                    if (s > max) { max = s; high = p; }
                })) return Report::failure(ErrorCode::InvalidInput,"对象没有有限方向极值");
                refinePoint(e,low,[&](Vec3 p){ return -projection(p); });
                refinePoint(e,high,projection);
                if (projection(low.world) < r.minProjMm) { r.minProjMm = projection(low.world); r.minExtremeWorld = low.world; }
                if (projection(high.world) > r.maxProjMm) { r.maxProjMm = projection(high.world); r.maxExtremeWorld = high.world; }
            }
            r.spanAlongDirMm = r.maxProjMm-r.minProjMm;
            r.pointAbs = r.maxExtremeWorld;
            r.summaryZh = "方向跨度 " + fmtDouble(r.spanAlongDirMm) + " mm";
        } else {
            auto p = keyPoint(targets.front());
            if (!p) return Report::failure(ErrorCode::InvalidInput,"无法解析测量点");
            r.pointAbs = *p;
            r.summaryZh = "绝对坐标" + vectorText(*p);
        }
        r.pointWcs = wcs.toLocal3(r.pointAbs);
        return Report::success(r);
    } catch (const Standard_Failure&) { return Report::failure(ErrorCode::InvalidOutput,"方向极值求解失败"); }
      catch (const std::exception& ex) { return Report::failure(ErrorCode::InvalidInput,ex.what()); }
}

namespace {

bool exactWitness(const TopoDS_Shape& a, const TopoDS_Shape& b, ExtendedDistanceResult& r) {
    if (a.IsNull() || b.IsNull()) return false;
    BRepExtrema_DistShapeShape dist(a,b);
    if (!dist.IsDone() || dist.NbSolution() < 1) return false;
    r.pointA = fromGpPnt(dist.PointOnShape1(1));
    r.pointB = fromGpPnt(dist.PointOnShape2(1));
    r.minDistanceMm = dist.InnerSolution() ? 0 : dist.Value();
    return true;
}

Vec3 planeFoot(Vec3 p, Vec3 origin, Vec3 unitNormal) {
    return p-unitNormal*(p-origin).dot(unitNormal);
}

bool minimumWitness(const ResolvedEntityInput& a, const ResolvedEntityInput& b, ExtendedDistanceResult& r) {
    if (a.isDatumPlane && b.isDatumPlane) {
        Vec3 n = a.datumFrame.zAxis, m = b.datumFrame.zAxis;
        if (!usableDirection(n) || !usableDirection(m)) return false;
        n = n.normalized(); m = m.normalized();
        const Vec3 d = n.cross(m);
        if (d.lengthSq() < 1e-20) {
            r.pointA = a.datumFrame.origin; r.pointB = planeFoot(r.pointA,b.datumFrame.origin,m);
        } else {
            r.pointA = r.pointB = a.datumFrame.origin + d.cross(n)*((b.datumFrame.origin-a.datumFrame.origin).dot(m)/d.lengthSq());
        }
        r.minDistanceMm = (r.pointB-r.pointA).length();
        return true;
    }
    auto shapeA = selectedShape(a), shapeB = selectedShape(b);
    if (a.isDatumPlane || b.isDatumPlane) {
        const auto& datum = a.isDatumPlane ? a : b;
        const TopoDS_Shape& other = a.isDatumPlane ? shapeB : shapeA;
        if (!usableDirection(datum.datumFrame.zAxis) || other.IsNull()) return false;
        auto box = shapeBounds(other);
        if (!box.valid()) return false;
        const Vec3 n = datum.datumFrame.zAxis.normalized();
        Vec3 center = planeFoot(box.center(),datum.datumFrame.origin,n);
        gp_Pln plane(gpPoint(center),gp_Dir(n.x,n.y,n.z));
        const double h = box.diagonal()+1;
        (a.isDatumPlane ? shapeA : shapeB) = BRepBuilderAPI_MakeFace(plane,-h,h,-h,h).Shape();
    }
    if (shapeA.IsNull() || shapeB.IsNull()) return false;
    auto large = [](const ResolvedEntityInput& e) {
        return !e.isDatumPlane && wholeBody(e.ref.kind) && e.body && e.body->faceCount() > 150 &&
               e.mesh && e.mesh->faceRanges.size() > 1;
    };
    if (!large(a) && !large(b)) return exactWitness(shapeA,shapeB,r);

    auto boxes = [&](const ResolvedEntityInput& e,const TopoDS_Shape& target) {
        std::vector<BoxItem> items;
        if (large(e)) {
            auto filter = selectedFaces(e);
            const int end = std::min(e.body->faceCount()+1,int(e.mesh->faceRanges.size()));
            for (int i = 1; i < end; ++i) {
                const auto& box = e.mesh->faceRanges[i].bounds;
                if (!box.valid() || (!filter.IsEmpty() && !filter.Contains(e.body->faceAt(i)))) continue;
                items.push_back({worldBox(box,e.worldXf),i});
            }
        }
        if (items.empty()) items.push_back({shapeBounds(target),0});
        return BoxTree(std::move(items));
    };
    auto treeA = boxes(a,shapeA), treeB = boxes(b,shapeB);
    auto candidates = bestBoxPairs(treeA,treeB,false,8);
    r.minDistanceMm = std::numeric_limits<double>::infinity();
    for (const auto& pair : candidates) {
        const auto sa = pair.a ? placedShape(a.body->faceAt(pair.a),a.worldXf) : shapeA;
        const auto sb = pair.b ? placedShape(b.body->faceAt(pair.b),b.worldXf) : shapeB;
        ExtendedDistanceResult candidate;
        if (exactWitness(sa,sb,candidate) && candidate.minDistanceMm < r.minDistanceMm) {
            r.minDistanceMm = candidate.minDistanceMm;
            r.pointA = candidate.pointA; r.pointB = candidate.pointB;
            if (r.minDistanceMm == 0) return true;
        }
    }
    if (!std::isfinite(r.minDistanceMm)) return false;
    // The closest boundary faces of a contained body need not touch its enclosing solid.
    auto inside = [&](const TopoDS_Shape& solid, const BoxTree& tree, Vec3 p) {
        if (solid.ShapeType() != TopAbs_SOLID || boxDistance2(tree.nodes.front().box,{p,p},false) > 1e-14) return false;
        return BRepClass3d_SolidClassifier(solid,gpPoint(p),Precision::Confusion()).State() == TopAbs_IN;
    };
    if (inside(shapeA,treeA,r.pointB)) { r.pointA = r.pointB; r.minDistanceMm = 0; }
    else if (inside(shapeB,treeB,r.pointA)) { r.pointB = r.pointA; r.minDistanceMm = 0; }
    return true;
}

struct CenterGeometry {
    Vec3 center{}, axis{};
    bool isAxis = false;
};

std::optional<CenterGeometry> centerGeometry(const ResolvedEntityInput& e) {
    if (e.isDatumPlane) return {};
    if (e.ref.kind == SubshapeKind::Vertex) {
        if (auto p = keyPoint(e)) return CenterGeometry{*p};
        return {};
    }
    const int i = entityIndex(e);
    if (i < 1) return {};
    if (e.ref.kind == SubshapeKind::Face) {
        auto f = e.body->inspectFaceFast(i);
        if (f.kind == AnalyticSurfaceKind::Sphere) return CenterGeometry{e.worldXf.applyPoint(f.localFrame.origin)};
        if (hasSurfaceAxis(f.kind)) {
            auto v = entityVector(e,UgVectorMethod::CurveOrAxis);
            if (v.valid) return CenterGeometry{v.anchorWorld,v.unitDir,true};
        }
    } else if (e.ref.kind == SubshapeKind::Edge) {
        auto edge = e.body->inspectEdge(i);
        if (edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse)
            return CenterGeometry{e.worldXf.applyPoint(edge.centerPt)};
        if (edge.kind == AnalyticCurveKind::Line)
            return CenterGeometry{e.worldXf.applyPoint(edge.midPt),e.worldXf.applyVector(edge.midTangent).normalized(),true};
    }
    return {};
}

bool perpendicularFoot(const ResolvedEntityInput& e, Vec3 p, Vec3& foot) {
    if (isPlane(e)) {
        auto v = entityVector(e,UgVectorMethod::FaceNormal);
        if (!v.valid) return false;
        foot = planeFoot(p,v.anchorWorld,v.unitDir);
        return true;
    }
    if (auto g = centerGeometry(e); g && g->isAxis) {
        foot = g->center+g->axis*(p-g->center).dot(g->axis);
        return true;
    }
    return false;
}

void centerDistance(const ResolvedEntityInput& a,const ResolvedEntityInput& b,ExtendedDistanceResult& r) {
    auto ca = centerGeometry(a), cb = centerGeometry(b);
    if (!ca || !cb) return;
    r.hasAxisOrCenterDistance = true;
    r.centerA = ca->center; r.centerB = cb->center;
    if (ca->isAxis && cb->isAxis) {
        closestPointsBetweenInfiniteLines(ca->center,ca->axis,cb->center,cb->axis,
                                          r.centerA,r.centerB,r.centerOrAxisDistanceMm);
        r.angleDeg = std::acos(std::clamp(std::abs(ca->axis.dot(cb->axis)),0.0,1.0))*kRadToDeg;
        r.relationSummaryZh = r.angleDeg < 1e-5 ? (r.centerOrAxisDistanceMm < 1e-6 ? "同轴" : "平行轴") : "轴线夹角";
    } else {
        if (ca->isAxis) r.centerA = ca->center+ca->axis*(cb->center-ca->center).dot(ca->axis);
        if (cb->isAxis) r.centerB = cb->center+cb->axis*(ca->center-cb->center).dot(cb->axis);
        r.centerOrAxisDistanceMm = (r.centerB-r.centerA).length();
        r.relationSummaryZh = "中心距";
    }
}
} // namespace

Result<ExtendedDistanceResult> AnalysisOps::measureDistanceExtended(const ResolvedEntityInput& a,
        const std::optional<ResolvedEntityInput>& b, DistanceMeasureSubtype subtype,
        const std::optional<ResolvedVector3D>& vector,const CoordinateSystem& wcs) {
    using Report = Result<ExtendedDistanceResult>;
    ExtendedDistanceResult r;
    r.subtype = subtype;
    try {
        if (subtype == DistanceMeasureSubtype::RadialLength) {
            int i = entityIndex(a);
            if (a.isDatumPlane || i < 1) return Report::failure(ErrorCode::InvalidInput,"需要边或面");
            if (a.ref.kind == SubshapeKind::Edge) {
                auto edge = a.body->inspectEdge(i);
                r.radiusMm = edge.radius; r.curveOrPerimeterMm = edge.lengthMm;
                r.pointA = a.worldXf.applyPoint(edge.radius > 0 ? edge.centerPt : edge.startPt);
                r.pointB = a.worldXf.applyPoint(edge.radius > 0 ? edge.midPt : edge.endPt);
            } else if (a.ref.kind == SubshapeKind::Face) {
                auto f = a.body->inspectFaceFast(i);
                r.radiusMm = f.radius; r.curveOrPerimeterMm = facePerimeter(a,i);
                r.pointA = a.worldXf.applyPoint(f.localFrame.origin); r.pointB = a.worldXf.applyPoint(f.samplePoint);
            } else return Report::failure(ErrorCode::InvalidInput,"需要边或面");
            r.diameterMm = 2*r.radiusMm;
            r.hasRadiusOrLength = true;
            r.primaryValueMm = r.radiusMm > 0 ? r.radiusMm : r.curveOrPerimeterMm;
            r.primaryLabelZh = r.radiusMm > 0 ? "半径" : "长度";
        } else {
            if (!b) return Report::failure(ErrorCode::InvalidInput,"请选择第二个测量对象");
            centerDistance(a,*b,r);
            switch (subtype) {
                case DistanceMeasureSubtype::CenterAxis:
                    if (!r.hasAxisOrCenterDistance) return Report::failure(ErrorCode::InvalidInput,"对象没有圆心或轴线");
                    r.pointA = r.centerA; r.pointB = r.centerB;
                    r.primaryValueMm = r.centerOrAxisDistanceMm; r.primaryLabelZh = "中心或轴距";
                    break;
                case DistanceMeasureSubtype::Perpendicular: {
                    auto p = keyPoint(a);
                    if (p && perpendicularFoot(*b,*p,r.pointB)) r.pointA = *p;
                    else {
                        p = keyPoint(*b);
                        if (!p || !perpendicularFoot(a,*p,r.pointB)) return Report::failure(ErrorCode::InvalidInput,"请指定平面或直线");
                        r.pointA = *p;
                    }
                    r.primaryValueMm = (r.pointB-r.pointA).length(); r.primaryLabelZh = "正交垂距";
                    break;
                }
                case DistanceMeasureSubtype::Maximum:
                    if (!maximumWitness(a,*b,r)) return Report::failure(ErrorCode::InvalidInput,"无法确定有限最大距离");
                    r.primaryLabelZh = "最大距离";
                    break;
                case DistanceMeasureSubtype::Projected: {
                    if (!vector || !vector->valid || !usableDirection(vector->unitDir))
                        return Report::failure(ErrorCode::InvalidInput,"投影距离需要有效方向");
                    auto snap = [](ResolvedEntityInput e) {
                        if (e.ref.hasExactPickPoint) { e.isDatumPlane = false; e.ref.kind = SubshapeKind::Vertex; }
                        return e;
                    };
                    if (!minimumWitness(snap(a),snap(*b),r)) return Report::failure(ErrorCode::InvalidOutput,"无法确定投影端点");
                    r.hasProjection = true; r.projectionDir = vector->unitDir.normalized();
                    r.signedProjectedMm = (r.pointB-r.pointA).dot(r.projectionDir);
                    r.primaryValueMm = r.projectedDistanceMm = std::abs(r.signedProjectedMm);
                    r.projectedFootB = r.pointA+r.projectionDir*r.signedProjectedMm;
                    r.primaryLabelZh = "投影距离";
                    break;
                }
                case DistanceMeasureSubtype::Minimum:
                    if (!minimumWitness(a,*b,r)) return Report::failure(ErrorCode::InvalidOutput,"最小距离求解失败");
                    r.primaryValueMm = r.minDistanceMm; r.primaryLabelZh = "最小距离";
                    break;
                default: return Report::failure(ErrorCode::InvalidInput,"未知距离测量方式");
            }
        }
        r.deltaAbs = r.pointB-r.pointA;
        r.deltaWcs = {r.deltaAbs.dot(wcs.xAxis),r.deltaAbs.dot(wcs.yAxis),r.deltaAbs.dot(wcs.zAxis)};
        return Report::success(r);
    } catch (const Standard_Failure&) { return Report::failure(ErrorCode::InvalidOutput,"距离测量失败"); }
      catch (const std::exception& ex) { return Report::failure(ErrorCode::InvalidInput,ex.what()); }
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

bool sameColor(const ColorRgba& a, const ColorRgba& b) {
    return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a;
}

struct StepStyles {
    ShapeMap faces;
    std::map<int, ColorRgba> faceColors;
    NCollection_IndexedDataMap<TopoDS_Shape, ColorRgba, TopTools_ShapeMapHasher> bodyColors;
};

StepStyles prototypeStyles(const occ::handle<XCAFDoc_ColorTool>& colors,
                           const TDF_Label& prototype, const TopoDS_Shape& shape) {
    StepStyles styles;
    if (!prototype.HasChild()) return styles;
    for (TDF_ChildIterator labels(prototype, true); labels.More(); labels.Next()) {
        const auto color = readXcafColor(colors, labels.Value());
        if (!color) continue;
        const auto sub = XCAFDoc_ShapeTool::GetShape(labels.Value());
        if (sub.IsNull()) continue;
        styles.bodyColors.Add(sub,*color);
        if (styles.faces.IsEmpty()) TopExp::MapShapes(shape,TopAbs_FACE,styles.faces);
        for (TopExp_Explorer f(sub,TopAbs_FACE); f.More(); f.Next()) {
            const int idx = styles.faces.FindIndex(f.Current());
            if (idx >= 1) styles.faceColors[idx] = *color;
        }
    }
    return styles;
}

void applyFaceStyles(const StepStyles& styles, const TopoDS_Shape& shape,
                     const TopoDS_Shape& prototype, ImportedStepItem& item) {
    if (styles.faceColors.empty()) return;
    int count = styles.faces.Extent();
    if (shape.IsSame(prototype)) {
        item.faceColors = styles.faceColors;
    } else {
        ShapeMap localFaces;
        TopExp::MapShapes(shape,TopAbs_FACE,localFaces);
        count = localFaces.Extent();
        for (int i = 1; i <= count; ++i) {
            auto it = styles.faceColors.find(styles.faces.FindIndex(localFaces(i)));
            if (it != styles.faceColors.end()) item.faceColors.emplace(i,it->second);
        }
    }
    if (!item.hasColor && !item.faceColors.empty() && item.faceColors.size() == count) {
        const auto& first = item.faceColors.begin()->second;
        if (std::all_of(item.faceColors.begin(),item.faceColors.end(),
                [&](const auto& entry) { return sameColor(first,entry.second); })) {
            item.color = first;
            item.hasColor = true;
        }
    }
}

void collectStyledBodies(const StepStyles& styles, const TopoDS_Shape& prototype,
                         const TopoDS_Shape& shape, const TopLoc_Location& location, const std::string& name,
                         std::optional<ColorRgba> color, bool instanceOverride, std::vector<ImportedStepItem>& items) {
    if (!instanceOverride) {
        const int idx = styles.bodyColors.FindIndex(shape);
        if (idx) color = styles.bodyColors.FindFromIndex(idx);
    }
    if (!instanceOverride && (shape.ShapeType() == TopAbs_COMPOUND || shape.ShapeType() == TopAbs_COMPSOLID)) {
        const auto first = items.size();
        for (TopoDS_Iterator child(shape); child.More(); child.Next())
            collectStyledBodies(styles,prototype,child.Value(),location,name,color,false,items);
        if (items.size() == first) return;
        const auto& base = items[first];
        const bool homogeneous = std::all_of(items.begin()+first, items.end(), [&](const ImportedStepItem& child) {
            return child.body.shape().ShapeType() == base.body.shape().ShapeType() &&
                   child.body.isSheetBody() == base.body.isSheetBody() &&
                   child.hasColor == base.hasColor && sameColor(child.color, base.color);
        });
        if (homogeneous) {
            items.resize(first+1);
            auto& item = items.back();
            item.body = BrepBody(shape.Moved(location));
            item.faceColors.clear();
            applyFaceStyles(styles,shape,prototype,item);
        }
        return;
    }
    ImportedStepItem item;
    item.name = name.empty() ? ("Part_" + std::to_string(items.size() + 1)) : name;
    item.body = BrepBody(shape.Moved(location));
    if (color) {
        item.color = *color;
        item.hasColor = true;
    }
    applyFaceStyles(styles,shape,prototype,item);
    items.push_back(std::move(item));
}

void collectStepBody(const occ::handle<XCAFDoc_ColorTool>& colors, const TDF_Label& prototype,
                     const TopoDS_Shape& shape, const TopLoc_Location& location, const std::string& name,
                     std::optional<ColorRgba> color, const std::optional<ColorRgba>& inheritedColor,
                     bool instanceOverride, std::vector<ImportedStepItem>& items) {
    if (shape.IsNull()) return;
    const auto styles = prototypeStyles(colors,prototype,shape);
    collectStyledBodies(styles,shape,shape,location,name,color ? color : inheritedColor,instanceOverride,items);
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
        collectStepBody(colors, prototype, shape, location, name, color, inheritedColor, instanceOverride, items);
    }
}

RigidTransform rigidPlacement(const TopLoc_Location& location) {
    const gp_Trsf& trsf = location.Transformation();
    RigidTransform xf;
    for (int row = 0; row < 3; ++row)
        for (int col = 0; col < 3; ++col) xf.rot[3*row+col] = trsf.Value(row+1,col+1);
    xf.trans = {trsf.Value(1,4), trsf.Value(2,4), trsf.Value(3,4)};
    return xf;
}

struct HierarchyReader {
    StepHierarchyImportResult& result;
    occ::handle<XCAFDoc_ShapeTool> shapes;
    occ::handle<XCAFDoc_ColorTool> colors;
    std::map<std::string, std::shared_ptr<PartDocument>> prototypes;
    std::set<std::string> emptyPrototypes;

    void visit(const TDF_Label& label, SafeTag parent, const TopLoc_Location& parentLocation,
               bool omitRoot, std::optional<ColorRgba> inherited) {
        TDF_Label prototype = label;
        TopLoc_Location local;
        std::optional<ColorRgba> overrideColor;
        if (XCAFDoc_ShapeTool::IsReference(label)) {
            if (!XCAFDoc_ShapeTool::GetReferredShape(label, prototype))
                return;
            local = XCAFDoc_ShapeTool::GetLocation(label);
            overrideColor = readXcafColor(colors, label);
            const auto instance = XCAFDoc_ShapeTool::GetShape(label).Moved(parentLocation);
            Quantity_ColorRGBA rgba;
            for (auto type : kStepColorTypes) {
                if (colors->GetInstanceColor(instance, type, rgba)) {
                    overrideColor = fromXcafColor(rgba);
                    break;
                }
            }
        }
        const auto world = parentLocation * local;
        auto prototypeName = readLabelName(prototype);
        std::string name = readLabelName(label);
        if (name.empty() || name.starts_with("=>[")) name = prototypeName;
        if (name.empty()) name = "Component_" + std::to_string(result.assembly->components().size()+1);
        if (!overrideColor) overrideColor = inherited;
        if (XCAFDoc_ShapeTool::IsAssembly(prototype)) {
            if (!overrideColor) overrideColor = readXcafColor(colors, prototype);
            const bool createdSubAssy = (!omitRoot || !local.IsIdentity());
            if (createdSubAssy) {
                parent = result.assembly->createSubAssemblyNode(name, parent);
                if (!parent) return;
                result.assembly->componentsMut().back().transform = rigidPlacement(local);
            }
            const std::size_t beforeChildren = result.assembly->components().size();
            NCollection_Sequence<TDF_Label> children;
            XCAFDoc_ShapeTool::GetComponents(prototype, children, false);
            for (const auto& child : children) visit(child, parent, world, false, overrideColor);
            if (createdSubAssy && result.assembly->components().size() == beforeChildren) {
                result.assembly->removeComponent(parent);
            }
            return;
        }

        TCollection_AsciiString entry;
        TDF_Tool::Entry(prototype, entry);
        const std::string protoKey(entry.ToCString());
        if (emptyPrototypes.contains(protoKey)) return;

        auto& part = prototypes[protoKey];
        if (!part) {
            const TopoDS_Shape protoShape = XCAFDoc_ShapeTool::GetShape(prototype);
            std::vector<ImportedStepItem> items;
            if (!protoShape.IsNull()) {
                collectStepBody(colors, prototype, protoShape,
                                {}, prototypeName.empty() ? name : prototypeName,
                                readXcafColor(colors, prototype), {}, false, items);
            }
            std::erase_if(items, [](const ImportedStepItem& it) {
                return it.body.isNull() ||
                       (it.body.faceCount() == 0 && it.body.edgeCount() == 0 && it.body.vertexCount() == 0);
            });
            if (items.empty()) {
                prototypes.erase(protoKey);
                emptyPrototypes.insert(protoKey);
                return;
            }
            auto candidate = std::make_shared<PartDocument>(prototypeName.empty() ? name : prototypeName);
            for (auto& item : items) {
                FeatureRecord feature;
                feature.kind = FeatureKind::ImportedBody;
                feature.name = item.name;
                feature.importedSourceBody = std::move(item.body);
                auto tag = candidate->addFeature(std::move(feature), false);
                auto props = candidate->layers().objectProps(tag);
                props.hasCustomColor = item.hasColor;
                props.color = item.color;
                props.faceColors = std::move(item.faceColors);
                candidate->layers().setObjectProps(tag, props);
            }
            if (candidate->regenerateAll(nullptr) != ErrorCode::Ok || candidate->activeBodies().empty()) {
                prototypes.erase(protoKey);
                emptyPrototypes.insert(protoKey);
                return;
            }
            candidate->recenterDefaultDatumCsysToGeometry(false);
            part = std::move(candidate);
            result.uniqueParts.push_back(part);
        }
        if (!result.assembly->addComponentUnder(parent,part,name,rigidPlacement(local)))
            return;
        if (overrideColor) {
            auto& occurrence = result.assembly->componentsMut().back();
            occurrence.overrideColor = *overrideColor;
            occurrence.useOverrideColor = true;
        }
    }
};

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
        cafReader.SetLayerMode(false);
        cafReader.SetSHUOMode(false);
        cafReader.SetPropsMode(false);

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

Result<StepHierarchyImportResult> CadExchange::importStepHierarchy(const std::string& filePath) {
    using Import = Result<StepHierarchyImportResult>;
    try {
        const auto path = toFsPath(filePath);
        if (!std::filesystem::exists(path)) return Import::failure(ErrorCode::IoError, "STEP file does not exist");
        STEPControl_Controller::Init();
        STEPCAFControl_Reader reader;
        reader.SetColorMode(true);
        reader.SetNameMode(true);
        reader.SetLayerMode(false);
        reader.SetSHUOMode(false);
        reader.SetPropsMode(false);
        if (reader.ReadFile(filePath.c_str()) != IFSelect_RetDone)
            return Import::failure(ErrorCode::IoError, "Failed to parse STEP file");
        auto app = XCAFApp_Application::GetApplication();
        occ::handle<TDocStd_Document> doc;
        app->NewDocument("MDTV-XCAF", doc);
        struct CloseDocument {
            occ::handle<XCAFApp_Application> app;
            occ::handle<TDocStd_Document> doc;
            ~CloseDocument() { app->Close(doc); }
        } close{app, doc};
        if (!reader.Transfer(doc)) return Import::failure(ErrorCode::InvalidOutput, "STEP transfer failed");
        auto shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        auto colors = XCAFDoc_DocumentTool::ColorTool(doc->Main());
        NCollection_Sequence<TDF_Label> roots;
        shapes->GetFreeShapes(roots);
        if (roots.IsEmpty()) return Import::failure(ErrorCode::InvalidOutput, "STEP contains no root product");

        StepHierarchyImportResult result;
        result.isAssemblyStructure = std::any_of(roots.begin(), roots.end(), [](const TDF_Label& root) {
            return XCAFDoc_ShapeTool::IsAssembly(root) || XCAFDoc_ShapeTool::IsReference(root) ||
                   XCAFDoc_ShapeTool::NbComponents(root) > 0;
        });
        // STEPCAF can synthesize component labels for a compound made from several
        // representations of one product (e.g. a solid and a shell-based surface model).
        if (result.isAssemblyStructure) {
            const auto model = reader.Reader().StepModel();
            int products = 0;
            bool hasOccurrence = false;
            for (int i = 1; i <= model->NbEntities() && products <= 1 && !hasOccurrence; ++i) {
                const auto& entity = model->Value(i);
                if (entity->IsKind(STANDARD_TYPE(StepBasic_Product))) ++products;
                else if (entity->IsKind(STANDARD_TYPE(StepRepr_AssemblyComponentUsage))) hasOccurrence = true;
            }
            if (products == 1 && !hasOccurrence) result.isAssemblyStructure = false;
        }
        if (result.isAssemblyStructure) {
            const auto stem = path.stem().u8string();
            result.assembly = std::make_shared<AssemblyDocument>(std::string(stem.begin(), stem.end()));
            HierarchyReader hierarchy{result, shapes, colors, {}, {}};
            for (const auto& root : roots) hierarchy.visit(root, kNullTag, {}, roots.Length() == 1, {});
            if (result.uniqueParts.empty()) {
                result.assembly.reset();
                result.isAssemblyStructure = false;
                for (const auto& root : roots)
                    collectXcafItemsRecursive(shapes, colors, root, {}, {}, {}, result.flatItems);
                if (result.flatItems.empty()) {
                    auto flatFallback = CadExchange::importStep(filePath);
                    if (!flatFallback.ok()) return Import::failure(flatFallback.code, flatFallback.message);
                    result.flatItems = std::move(*flatFallback.value);
                }
            } else {
                result.assembly->recenterReferenceCsysToGeometry();
            }
        } else {
            for (const auto& root : roots)
                collectXcafItemsRecursive(shapes, colors, root, {}, {}, {}, result.flatItems);
            if (result.flatItems.empty()) {
                auto flatFallback = CadExchange::importStep(filePath);
                if (!flatFallback.ok()) return Import::failure(flatFallback.code, flatFallback.message);
                result.flatItems = std::move(*flatFallback.value);
            }
        }
        return Import::success(std::move(result));
    } catch (const Standard_Failure& ex) {
        return Import::failure(ErrorCode::IoError, ex.GetMessageString() ? ex.GetMessageString() : "STEP error");
    } catch (const std::exception& ex) {
        return Import::failure(ErrorCode::InvalidOutput, ex.what());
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

            auto xcafColor = [](ColorRgba color) {
                const Quantity_Color qCol(
                    std::clamp(static_cast<double>(color.r), 0.0, 1.0),
                    std::clamp(static_cast<double>(color.g), 0.0, 1.0),
                    std::clamp(static_cast<double>(color.b), 0.0, 1.0),
                    Quantity_TOC_sRGB);
                return Quantity_ColorRGBA(qCol, std::clamp(color.a, 0.0f, 1.0f));
            };
            if (src.hasColor) {
                const auto rgba = xcafColor(src.color);
                colorTool->SetColor(shapeLabel, rgba, XCAFDoc_ColorGen);
                colorTool->SetColor(shapeLabel, rgba, XCAFDoc_ColorSurf);
            }
            if (!src.faceColors.empty()) {
                ShapeMap faces;
                TopExp::MapShapes(sh,TopAbs_FACE,faces);
                for (const auto& [index,color] : src.faceColors) {
                    if (index < 1 || index > faces.Extent()) continue;
                    auto label = shapeTool->AddSubShape(shapeLabel,faces(index));
                    if (!label.IsNull()) colorTool->SetColor(label,xcafColor(color),XCAFDoc_ColorSurf);
                }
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

        auto setStepHeader = [](STEPControl_Writer& writer) {
            const auto model = writer.Model();
            APIHeaderSection_MakeHeader header(model);
            header.SetAuthorValue(1, new TCollection_HAsciiString("RuGong"));
            header.SetOrganizationValue(1, new TCollection_HAsciiString(brand::kStudioEn));
            const auto product = std::string(brand::kProductEn) + " " + brand::version();
            header.SetOriginatingSystem(new TCollection_HAsciiString(product.c_str()));
            header.SetAuthorisation(new TCollection_HAsciiString("Copyright (C) 2026 RuGong Studio. All rights reserved."));
            header.Apply(model);
        };
        bool cafOk = cafWriter.Transfer(doc, stepParams, STEPControl_AsIs);
        if (cafOk) {
            setStepHeader(cafWriter.ChangeWriter());
            cafOk = cafWriter.Write(filePath.c_str()) == IFSelect_RetDone;
        }
        if (!doc.IsNull()) {
            app->Close(doc);
        }
        if (cafOk) {
            return ErrorCode::Ok;
        }
        if (std::any_of(placedBodies.begin(), placedBodies.end(), [](const auto& entry) {
                return entry.first->hasColor || !entry.first->faceColors.empty();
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
        setStepHeader(plainWriter);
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
        auto& header = writer.Model()->ChangeGlobalSection();
        header.SetAuthorName(new TCollection_HAsciiString("RuGong"));
        header.SetCompanyName(new TCollection_HAsciiString(brand::kStudioEn));
        const auto product = std::string(brand::kProductEn) + " " + brand::version();
        const occ::handle<TCollection_HAsciiString> system = new TCollection_HAsciiString(product.c_str());
        header.SetSendName(system);
        header.SetSystemId(system);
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

        const std::string copyright = std::string("# ") + brand::kCopyrightLine + "\n";
        objOut << "# " << brand::kProductZh << " " << brand::version() << " (" << brand::kProductEn
               << ") · " << brand::kStudioEn << " · Wavefront OBJ Export\n"
               << copyright << "# Build " << brand::buildId() << '\n';
        objOut << "mtllib " << mtlFileName << "\n\n";
        mtlOut << "# " << brand::kProductZh << " " << brand::version() << " · Material Library\n" << copyright;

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

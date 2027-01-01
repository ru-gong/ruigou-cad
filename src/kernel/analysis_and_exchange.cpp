#include "ugnx/core/brand_identity.h"
#include <APIHeaderSection_MakeHeader.hxx>
#include <IGESData_IGESModel.hxx>
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/creo_bridge.h"
#include "ugnx/assembly/assembly_doc.h"

#include <BOPAlgo_ArgumentAnalyzer.hxx>
#include <BOPTools_AlgoTools3D.hxx>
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
#include <ElSLib.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PGProps.hxx>
#include <Extrema_ExtPC.hxx>
#include <Extrema_GenLocateExtPS.hxx>
#include <GProp_PrincipalProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESCAFControl_Reader.hxx>
#include <IGESCAFControl_Writer.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <IGESData_IGESEntity.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <IntTools_Context.hxx>
#include <Interface_CheckIterator.hxx>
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
#include <TopLoc_Datum3D.hxx>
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
#include <TransferBRep.hxx>
#include <TransferBRep_ShapeMapper.hxx>
#include <Transfer_FinderProcess.hxx>
#include <UnitsMethods_LengthUnit.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_ColorType.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <gp_Circ.hxx>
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
#include <cctype>
#include <cerrno>
#include <cstdlib>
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
#include <system_error>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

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

// The format-specific readers accept the original path (including a Creo
// revision). Only the default CAD display name needs the extra suffix removed.
std::string exchangeStem(const std::string& filePath) {
    const auto parsed = parseCreoFilename(filePath);
    if (parsed.hasVersionSuffix) return parsed.displayStem;
    const auto stem = toFsPath(filePath).stem().u8string();
    return {stem.begin(), stem.end()};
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

// No surface-based OCCT algorithm is safe on a compound containing even
// one polygon-only face. Also catch malformed faces with neither representation.
bool hasMissingSurface(const BrepBody& body) {
    if (body.isTriangulationOnlyMesh()) return true;
    TopLoc_Location loc;
    for (int f = 1, n = body.faceCount(); f <= n; ++f) {
        if (BRep_Tool::Surface(body.faceAt(f), loc).IsNull()) return true;
    }
    return false;
}

ExamineGeometryReport examineTriangulation(const BrepBody& body, double* signedVolume = nullptr);

Vec3 meshPoint(const MeshVertex& vertex) { return {vertex.px, vertex.py, vertex.pz}; }

void prepareScalarField(const BrepBody& body, RenderMesh& mesh) {
    if (mesh.vertices.empty() && !body.isNull()) mesh = Tessellator::tessellate(body);
    mesh.scalarValidMask.assign(mesh.vertices.size(), 0);
    for (auto& vertex : mesh.vertices) vertex.scalarField = -1.0f;
}

void storeScalar(RenderMesh& mesh, std::size_t index, double value) {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max()) return;
    mesh.vertices[index].scalarField = static_cast<float>(value);
    mesh.scalarValidMask[index] = 1;
}

ScalarFieldStats finalizeScalarStats(RenderMesh& mesh, const std::string& unitLabel,
                                    std::optional<double> threshold = std::nullopt) {
    mesh.bumpScalarRevision();
    ScalarFieldStats stats;
    stats.unitLabel = unitLabel;
    std::vector<double> areas(mesh.vertices.size(), 0.0);
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const auto a = mesh.indices[i], b = mesh.indices[i+1], c = mesh.indices[i+2];
        if (a >= areas.size() || b >= areas.size() || c >= areas.size()) continue;
        const Vec3 p = meshPoint(mesh.vertices[a]);
        const double share = (meshPoint(mesh.vertices[b]) - p).cross(meshPoint(mesh.vertices[c]) - p).length() / 6.0;
        if (!std::isfinite(share)) continue;
        areas[a] += share;
        areas[b] += share;
        areas[c] += share;
    }

    std::vector<std::pair<double, double>> samples;
    samples.reserve(areas.size());
    double sum = 0.0, m2 = 0.0, sumSquares = 0.0;
    for (std::size_t i = 0; i < areas.size(); ++i) {
        const auto& v = mesh.vertices[i];
        const double value = v.scalarField, area = areas[i];
        if (!std::isfinite(value) || (!mesh.scalarValidMask.empty() &&
            (i >= mesh.scalarValidMask.size() || !mesh.scalarValidMask[i]))) {
            ++stats.unknownSampleCount;
            stats.unknownAreaMm2 += area;
            continue;
        }
        if (!stats.validSampleCount || value < stats.minValue) {
            stats.minValue = value;
            stats.minSamplePoint = meshPoint(v);
        }
        if (!stats.validSampleCount || value > stats.maxValue) {
            stats.maxValue = value;
            stats.maxSamplePoint = meshPoint(v);
        }
        ++stats.validSampleCount;
        sum += value;
        samples.emplace_back(value, area);
        if (area <= 0.0) continue;
        stats.validAreaMm2 += area;
        const double delta = value - stats.areaWeightedMean;
        stats.areaWeightedMean += delta * (area / stats.validAreaMm2);
        m2 += area * delta * (value - stats.areaWeightedMean);
        sumSquares += area * value * value;
        if (threshold) {
            // Compare at field precision so a nominal 0.10 mm is in tolerance.
            if (value > static_cast<float>(*threshold)) stats.aboveThresholdAreaMm2 += area;
            else stats.belowThresholdAreaMm2 += area;
        }
    }
    stats.totalAreaMm2 = stats.validAreaMm2 + stats.unknownAreaMm2;
    if (samples.empty()) return stats;
    if (stats.validAreaMm2 > 0.0) {
        stats.coverageRatio = stats.validAreaMm2 / stats.totalAreaMm2;
        stats.meanValue = stats.areaWeightedMean;
        stats.areaWeightedStdDev = std::sqrt(std::max(0.0, m2 / stats.validAreaMm2));
        stats.rmsValue = std::sqrt(sumSquares / stats.validAreaMm2);
    } else {
        // Point-only samples have no represented area.
        stats.meanValue = sum / stats.validSampleCount;
        for (const auto& sample : samples) sumSquares += sample.first * sample.first;
        stats.rmsValue = std::sqrt(sumSquares / stats.validSampleCount);
    }
    std::sort(samples.begin(), samples.end());
    const bool weighted = stats.validAreaMm2 > 0.0;
    const double target = 0.95 * (weighted ? stats.validAreaMm2 : stats.validSampleCount);
    double cumulative = 0.0;
    for (const auto& [value, area] : samples) {
        cumulative += weighted ? area : 1.0;
        if (cumulative >= target) {
            stats.p95Value = value;
            break;
        }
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

MassProperties integrateMeshMass(const RenderMesh& mesh, bool sheet) {
    MassProperties geometry;
    const Vec3 origin = mesh.bounds.center();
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
    return geometry;
}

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
        if (body.isTriangulationOnlyMesh()) {
            // Mesh-only faces have no differentiable surface for BRepGProp.
            const auto mesh = Tessellator::tessellate(body);
            const bool closed = examineTriangulation(body).isClosedWatertightSolid;
            mp = integrateMeshMass(mesh, !closed);
        } else {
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
    const bool polygonal = body.isTriangulationOnlyMesh();
    if (isApproximateOut) *isApproximateOut = polygonal;
    if (polygonal || hasCachedMassProperties(body) || body.faceCount() <= 128 || mesh.indices.empty())
        return computeMassProperties(body, material);

    const auto key = std::pair{body.shapeRevisionId(), mesh.meshRevisionId};
    if (mesh.meshRevisionId) {
        std::lock_guard lock(massCacheMutex);
        if (auto it = meshMassCache.find(key); it != meshMassCache.end()) {
            if (isApproximateOut) *isApproximateOut = true;
            return applyDensity(it->second, material.densityKgPerM3);
        }
    }
    const auto geometry = integrateMeshMass(mesh, body.isSheetBody());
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

// Unlike an incidental pick position, a vertex or an explicit edge snap follows
// the referenced shape after regeneration. Exact positions are already in world space.
std::optional<Vec3> directionPoint(const ResolvedEntityInput& e) {
    const auto& snap = e.ref.pointSnap;
    if (snap == "exact") return e.ref.hasExactPickPoint ? std::optional(e.ref.exactPickPoint) : std::nullopt;
    if (e.ref.kind == SubshapeKind::Vertex && e.body && e.ref.transientIndex > 0) {
        const int i = entityIndex(e);
        if (i > 0) return e.worldXf.applyPoint(e.body->vertexPoint(i));
    }
    if (e.ref.kind == SubshapeKind::Edge && !snap.empty()) {
        const int i = entityIndex(e);
        if (i <= 0) return {};
        const auto edge = e.body->inspectEdge(i);
        if (snap == "start") return e.worldXf.applyPoint(edge.startPt);
        if (snap == "end") return e.worldXf.applyPoint(edge.endPt);
        if (snap == "mid") return e.worldXf.applyPoint(edge.midPt);
        if (snap == "center" && (edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse))
            return e.worldXf.applyPoint(edge.centerPt);
        return {};
    }
    return keyPoint(e);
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
    if (e.isDatumAxis) {
        if (method == UgVectorMethod::FaceNormal) return {};
        r.unitDir = e.datumFrame.zAxis;
        r.anchorWorld = e.datumFrame.origin;
        r.summaryZh = "基准轴向";
    } else if (e.isDatumPlane) {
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
                (method == UgVectorMethod::Inferred && hasSurfaceAxis(f.kind));
            if (axis) {
                if (!hasSurfaceAxis(f.kind)) return {};
                r.unitDir = e.worldXf.applyVector(revolutionAxis(e, i, f));
                Vec3 origin = f.localFrame.origin;
                if (f.kind == AnalyticSurfaceKind::Revolution)
                    origin = fromGpPnt(BRepAdaptor_Surface(e.body->faceAt(i)).AxeOfRevolution().Location());
                r.anchorWorld = e.worldXf.applyPoint(origin);
                r.summaryZh = "回转轴向";
            } else if (f.kind == AnalyticSurfaceKind::Plane) {
                r.unitDir = e.worldXf.applyVector(f.outwardNormal);
                if (e.ref.hasExactPickPoint || e.ref.hasPickUV) {
                    const auto sample = localSample(e, i, f);
                    r.anchorWorld = e.worldXf.applyPoint(sample.valid ? sample.pointOnFace : f.samplePoint);
                } else {
                    r.anchorWorld = e.worldXf.applyPoint(e.body->inspectFaceExact(i).centroid);
                }
                r.summaryZh = "平面法向";
            } else {
                auto sample = localSample(e, i, f);
                r.unitDir = e.worldXf.applyVector(sample.valid ? sample.outwardNormal : f.outwardNormal);
                r.anchorWorld = e.worldXf.applyPoint(sample.valid ? sample.pointOnFace : f.samplePoint);
                r.summaryZh = "曲面局部法向";
            }
        } else if (e.ref.kind == SubshapeKind::Edge && method != UgVectorMethod::FaceNormal) {
            auto edge = e.body->inspectEdge(i);
            Vec3 local = e.ref.hasExactPickPoint ? e.worldXf.inverse().applyPoint(e.ref.exactPickPoint) : edge.midPt;
            if (!(edge.lengthMm > 1e-9)) return {};
            if (method == UgVectorMethod::Inferred &&
                (edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse)) {
                r.unitDir = e.worldXf.applyVector(edge.axisDir);
                local = edge.centerPt;
                r.summaryZh = edge.kind == AnalyticCurveKind::Circle ? "圆弧法向" : "椭圆平面法向";
            } else if (edge.kind == AnalyticCurveKind::Line) {
                r.unitDir = e.worldXf.applyVector(edge.endPt - edge.startPt);
                r.summaryZh = "直线方向";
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
    if (e.isDatumAxis) return true;
    const int i = entityIndex(e);
    if (i < 1 || e.isDatumPlane) return false;
    if (e.ref.kind == SubshapeKind::Edge) return e.body->inspectEdge(i).kind == AnalyticCurveKind::Line;
    return e.ref.kind == SubshapeKind::Face && hasSurfaceAxis(e.body->inspectFaceFast(i).kind);
}

double angleDegrees(Vec3 a, Vec3 b) {
    return std::atan2(a.cross(b).length(), a.dot(b)) * kRadToDeg;
}

TopLoc_Location rigidLocation(const RigidTransform& xf) {
    if (isRigidIdentity(xf)) return {};
    const auto& m = xf.rot;
    gp_Trsf t;
    t.SetValues(m[0],m[1],m[2],xf.trans.x, m[3],m[4],m[5],xf.trans.y, m[6],m[7],m[8],xf.trans.z);
    if (std::abs(t.ScaleFactor() - 1.0) <= 1e-9) t.SetScaleFactor(1.0);
    return TopLoc_Location(t);
}

TopoDS_Shape placedShape(const TopoDS_Shape& shape, const RigidTransform& xf) {
    return shape.IsNull() ? shape : shape.Moved(rigidLocation(xf));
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
        auto method = spec.method;
        if (method == UgVectorMethod::Inferred && spec.primaryRef &&
            (spec.primaryRef->ref.isDirectionPoint() || spec.secondaryRef)) {
            if (!spec.primaryRef->ref.isDirectionPoint() || !spec.secondaryRef ||
                !spec.secondaryRef->ref.isDirectionPoint()) return {};
            method = UgVectorMethod::TwoPoints;
        }
        switch (method) {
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
                auto point = directionPoint(*spec.primaryRef);
                if (!point) return {};
                r.anchorWorld = *point;
                const auto& second = *spec.secondaryRef;
                if (method == UgVectorMethod::TwoPoints) {
                    auto end = directionPoint(second);
                    if (!end) return {};
                    r.unitDir = *end - *point;
                    if (r.unitDir.lengthSq() <= 1e-12) return {};
                    r.summaryZh = "两点向量";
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
                r = entityVector(*spec.primaryRef, method);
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

namespace {
struct PlacedMass {
    MassProperties properties;
    const RigidTransform& xf;
};

MassProperties combineMassProperties(const std::vector<PlacedMass>& placed) {
    MassProperties sum;
    Vec3 volumeCenter{}, areaCenter{};
    for (const auto& [mp, xf] : placed) {
        const Vec3 center = xf.applyPoint(mp.centerOfGravity);
        sum.massKg += mp.massKg;
        sum.surfaceAreaMm2 += mp.surfaceAreaMm2;
        sum.volumeMm3 += mp.volumeMm3;
        // Incremental moments keep small separations accurate far from the world origin.
        if (mp.massKg > 0)
            sum.centerOfGravity = sum.centerOfGravity + (center-sum.centerOfGravity)*(mp.massKg/sum.massKg);
        if (mp.volumeMm3 > 0)
            volumeCenter = volumeCenter + (center-volumeCenter)*(mp.volumeMm3/sum.volumeMm3);
        if (mp.surfaceAreaMm2 > 0)
            areaCenter = areaCenter + (center-areaCenter)*(mp.surfaceAreaMm2/sum.surfaceAreaMm2);
    }
    sum.massGrams = 1000*sum.massKg;
    if (sum.massKg == 0) {
        sum.centerOfGravity = sum.volumeMm3 > 0 ? volumeCenter : areaCenter;
        return sum;
    }
    for (const auto& [mp, xf] : placed) {
        if (mp.massKg == 0) continue;
        const auto& rot = xf.rot;
        const auto& t = mp.inertiaTensorKgMm2;
        const Vec3 offset = xf.applyPoint(mp.centerOfGravity)-sum.centerOfGravity;
        const double d[]{offset.x,offset.y,offset.z};
        // Rotate each centroidal tensor into world axes, then shift to the shared mass center.
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) {
            double value = mp.massKg * (i == j ? d[(i+1)%3]*d[(i+1)%3] + d[(i+2)%3]*d[(i+2)%3]
                                               : -d[i]*d[j]);
            for (int k = 0; k < 3; ++k) for (int l = 0; l < 3; ++l)
                value += rot[3*i+k]*t[3*k+l]*rot[3*j+l];
            sum.inertiaTensorKgMm2[3*i+j] += value;
        }
    }
    sum.principalMomentsKgMm2 = principalMoments(sum.inertiaTensorKgMm2);
    return sum;
}
} // namespace

MassProperties AnalysisOps::computeHeterogeneousMassProperties(const std::vector<WeightedBodyMassInput>& items) {
    std::vector<PlacedMass> placed;
    placed.reserve(items.size());
    for (const auto& item : items) {
        if (item.body.isNull()) continue;
        placed.push_back({computeMassProperties(item.body, item.material), item.worldTransform});
    }
    return combineMassProperties(placed);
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
    std::vector<PlacedMass> placed;
    placed.reserve(bodies.size());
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
            placed.push_back({mp,e.worldXf});
            const auto localBounds = e.mesh && approximate && e.mesh->bounds.valid() ? e.mesh->bounds : e.body->boundingBox();
            if (e.worldXf.rot == RigidTransform::identity().rot) {
                r.worldBounds.expand(worldBox(localBounds,e.worldXf));
            } else if (approximate && e.mesh) {
                for (const auto& v : e.mesh->vertices) r.worldBounds.expand(e.worldXf.applyPoint(meshPoint(v)));
            } else {
                r.worldBounds.expand(shapeBounds(placedShape(e.body->shape(),e.worldXf),e.body->faceCount() <= 128));
            }
        }
        const MassProperties sum = combineMassProperties(placed);
        r.volumeMm3 = sum.volumeMm3;
        r.surfaceAreaMm2 = sum.surfaceAreaMm2;
        r.massKg = sum.massKg;
        r.massGrams = sum.massGrams;
        r.centerOfGravityWorld = sum.centerOfGravity;
        r.inertiaTensorKgMm2 = sum.inertiaTensorKgMm2;
        const Vec3 moments = sum.principalMomentsKgMm2;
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
    if (faces.empty() || !std::isfinite(pull.lengthSq()) || pull.length() < 1e-9)
        return Report::failure(ErrorCode::InvalidInput, "需要面和拔模方向");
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
    explicit BoxTree(std::vector<BoxItem> input, int leafSize = 12) : items(std::move(input)) {
        nodes.reserve(leafSize == 1 ? 2*items.size() : items.size()/3+1);
        if (!items.empty()) build(0,static_cast<int>(items.size()),leafSize);
    }

    int build(int first, int end, int leafSize) {
        BoxNode node{{},first,end};
        for (int i = first; i < end; ++i) node.box.expand(items[i].box);
        int id = static_cast<int>(nodes.size());
        nodes.push_back(node);
        if (end-first <= leafSize) return id;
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
        nodes[id].left = build(first,mid,leafSize);
        nodes[id].right = build(mid,end,leafSize);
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

// Ignore display triangulations here. Bnd_Box::Get includes the gap added by
// BRepBndLib for shape tolerances, so box separation is a lower bound.
BoundingBox3D conservativeBounds(const TopoDS_Shape& shape) {
    Bnd_Box box;
    BRepBndLib::Add(shape,box,false);
    if (box.IsVoid()) box.SetWhole(); // Unknown bounds must never discard geometry.
    BoundingBox3D bounds;
    box.Get(bounds.minPt.x,bounds.minPt.y,bounds.minPt.z,bounds.maxPt.x,bounds.maxPt.y,bounds.maxPt.z);
    return bounds;
}

BoxTree conservativeFaceTree(const BrepBody& body) {
    std::vector<BoxItem> items;
    const int count = body.faceCount();
    items.reserve(count);
    for (int i = 1; i <= count; ++i) {
        const auto& face = body.faceAt(i);
        TopLoc_Location loc;
        if (!BRep_Tool::Surface(face, loc).IsNull())
            items.push_back({conservativeBounds(face), i});
    }
    return BoxTree(std::move(items), 1);
}

// A projection may tighten the upper bound after every visited face. Traverse
// the nearer child first without allocating a priority queue per mesh vertex.
template<class Visitor>
void visitNearestFaces(const BoxTree& tree, Vec3 point, const double& bestDistance, Visitor visit) {
    if (tree.nodes.empty()) return;
    auto lower2 = [&](int id) { return boxDistance2(tree.nodes[id].box, {point,point}, false); };
    auto search = [&](auto&& self, int id, double lower) -> void {
        if (lower > bestDistance*bestDistance) return;
        const auto& node = tree.nodes[id];
        if (node.left < 0) {
            for (int i = node.first; i < node.end; ++i) visit(tree.items[i].index);
            return;
        }
        const double l = lower2(node.left), r = lower2(node.right);
        if (l <= r) {
            self(self,node.left,l); self(self,node.right,r);
        } else {
            self(self,node.right,r); self(self,node.left,l);
        }
    };
    search(search,0,lower2(0));
}

// The visitor tightens the cutoff only after evaluating a real witness.
// Maximum-distance searches minimize the negative squared distance.
template<class LowerBound, class Cutoff, class Visitor>
bool visitBoxPairs(const BoxTree& a, const BoxTree& b, LowerBound bound, Cutoff cutoff, Visitor visit) {
    if (a.nodes.empty() || b.nodes.empty()) return false;
    struct BoxPair { double lowerBound; int a,b; std::size_t remaining; };
    auto cmp = [](const BoxPair& x,const BoxPair& y) {
        return x.lowerBound == y.lowerBound ? x.remaining > y.remaining : x.lowerBound > y.lowerBound;
    };
    std::priority_queue<BoxPair,std::vector<BoxPair>,decltype(cmp)> queue(cmp);
    auto enqueue = [&](int i,int j) {
        const double p = bound(a.nodes[i].box,b.nodes[j].box);
        if (p < cutoff()) {
            const auto remaining = size_t(a.nodes[i].end-a.nodes[i].first) * size_t(b.nodes[j].end-b.nodes[j].first);
            queue.push({p,i,j,remaining});
        }
    };
    enqueue(0,0);
    while (!queue.empty()) {
        auto pair = queue.top(); queue.pop();
        if (pair.lowerBound >= cutoff()) break;
        const auto& x = a.nodes[pair.a];
        const auto& y = b.nodes[pair.b];
        if (x.left >= 0 && (y.left < 0 || x.end-x.first >= y.end-y.first)) {
            enqueue(x.left,pair.b); enqueue(x.right,pair.b);
        } else if (y.left >= 0) {
            enqueue(pair.a,y.left); enqueue(pair.a,y.right);
        } else {
            for (int i = x.first; i < x.end; ++i) for (int j = y.first; j < y.end; ++j) {
                const auto& lhs = a.items[i]; const auto& rhs = b.items[j];
                const double p = bound(lhs.box,rhs.box);
                if (p < cutoff() && !visit(lhs.index,rhs.index,p)) return false;
            }
        }
    }
    return true;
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
                visitBoxPairs(BoxTree(std::move(lhs)),BoxTree(std::move(rhs)),
                    [](const auto& x,const auto& y) { return -boxDistance2(x,y,true); },
                    [&] { return -best; },
                    [&](int i,int j,double bound) { best = -bound; ia = i; ib = j; return true; });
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
    if (!dist.IsDone() || dist.NbSolution() < 1 || !std::isfinite(dist.Value())) return false;
    r.pointA = fromGpPnt(dist.PointOnShape1(1));
    r.pointB = fromGpPnt(dist.PointOnShape2(1));
    r.minDistanceMm = dist.InnerSolution() ? 0 : dist.Value();
    return true;
}

Vec3 planeFoot(Vec3 p, Vec3 origin, Vec3 unitNormal) {
    return p-unitNormal*(p-origin).dot(unitNormal);
}

// Disjoint boundaries do not rule out containment. For compounds, the closest
// boundary witness may belong to a different connected component.
std::optional<Vec3> containedPoint(const TopoDS_Shape& container, const BoundingBox3D& bounds,
                                   const TopoDS_Shape& other, Vec3 witness) {
    TopExp_Explorer solids(container, TopAbs_SOLID);
    if (!solids.More()) return {};
    std::vector<Vec3> samples{witness};
    if (other.ShapeType() <= TopAbs_SOLID) {
        auto avoid = TopAbs_SHAPE;
        for (TopAbs_ShapeEnum kind : {TopAbs_SHELL, TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
            for (TopExp_Explorer parts(other,kind,avoid); parts.More(); parts.Next()) {
                TopExp_Explorer vertex(parts.Current(), TopAbs_VERTEX);
                if (!vertex.More()) continue;
                samples.push_back(fromGpPnt(BRep_Tool::Pnt(TopoDS::Vertex(vertex.Current()))));
            }
            avoid = kind;
        }
    }
    for (; solids.More(); solids.Next()) {
        const auto box = container.ShapeType() == TopAbs_SOLID ? bounds : conservativeBounds(solids.Current());
        std::optional<BRepClass3d_SolidClassifier> classifier;
        for (auto p : samples) {
            if (boxDistance2(box,{p,p},false) > 0) continue;
            if (!classifier) classifier.emplace(solids.Current());
            classifier->Perform(gpPoint(p), Precision::Confusion());
            if (classifier->State() == TopAbs_IN) return p;
        }
    }
    return {};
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
    // Index the *selected, already placed* shapes, including indexed solids
    // and shells, independently of display mesh resolution or availability.
    const BrepBody lhs(shapeA), rhs(shapeB);
    auto boxes = [](const BrepBody& body) {
        if (body.faceCount() > 0) return conservativeFaceTree(body);
        return BoxTree({{conservativeBounds(body.shape()),0}});
    };
    const auto treeA = boxes(lhs), treeB = boxes(rhs);
    if (treeA.items.size() < static_cast<std::size_t>(lhs.faceCount()) ||
        treeB.items.size() < static_cast<std::size_t>(rhs.faceCount()))
        return false; // Missing parametric surfaces cannot establish an exact minimum.
    auto hasLooseGeometry = [](const BrepBody& body) {
        return body.faceCount() && (TopExp_Explorer(body.shape(),TopAbs_EDGE,TopAbs_FACE).More() ||
                                    TopExp_Explorer(body.shape(),TopAbs_VERTEX,TopAbs_EDGE).More());
    };
    if (hasLooseGeometry(lhs) || hasLooseGeometry(rhs)) return exactWitness(shapeA, shapeB, r);

    r.minDistanceMm = std::numeric_limits<double>::infinity();
    const bool solved = visitBoxPairs(treeA,treeB,
        [](const auto& x, const auto& y) { return std::sqrt(boxDistance2(x,y,false)); },
        [&] { return r.minDistanceMm - 1e-7; },
        [&](int i, int j, double) {
            ExtendedDistanceResult candidate;
            if (!exactWitness(i ? lhs.faceAt(i) : lhs.shape(), j ? rhs.faceAt(j) : rhs.shape(), candidate))
                return false;
            if (candidate.minDistanceMm < r.minDistanceMm) {
                r.minDistanceMm = candidate.minDistanceMm;
                r.pointA = candidate.pointA;
                r.pointB = candidate.pointB;
            }
            return true;
        });
    // An unsolved candidate invalidates a partial result, so retry the entire shapes.
    if (!solved || !std::isfinite(r.minDistanceMm)) return exactWitness(shapeA,shapeB,r);
    if (r.minDistanceMm > 0 && boxDistance2(treeA.nodes.front().box,treeB.nodes.front().box,false) == 0) {
        auto inside = containedPoint(shapeA,treeA.nodes.front().box,shapeB,r.pointB);
        if (!inside) inside = containedPoint(shapeB,treeB.nodes.front().box,shapeA,r.pointA);
        if (inside) {
            r.pointA = r.pointB = *inside;
            r.minDistanceMm = 0;
        }
    }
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
    SafeTag tagB, const std::string& nameB, const BrepBody& bodyB,
    double requiredClearanceMm) {
    InterferencePair pair;
    pair.bodyATag = tagA;
    pair.bodyBTag = tagB;
    pair.bodyAName = nameA;
    pair.bodyBName = nameB;

    auto failed = [&](std::string message) {
        pair.checkFailed = true;
        pair.diagnostic = std::move(message);
        return pair;
    };
    if (bodyA.isNull() || bodyB.isNull()) return failed("干涉检查需要两个非空几何体");
    if (!std::isfinite(requiredClearanceMm) || requiredClearanceMm < 0)
        return failed("要求间隙必须为非负有限值");

    try {
        if (hasMissingSurface(bodyA) || hasMissingSurface(bodyB))
            return failed("几何体含无参数曲面，无法进行精确干涉检查");
        BRepExtrema_DistShapeShape distSS(bodyA.shape(), bodyB.shape());
        if (!distSS.IsDone() || distSS.NbSolution() < 1 || !std::isfinite(distSS.Value()))
            return failed("最小间隙求解失败");
        pair.minClearanceMm = distSS.InnerSolution() ? 0.0 : std::max(0.0, distSS.Value());

        if (pair.minClearanceMm <= 1e-5) {
            BRepAlgoAPI_Common commonOp(bodyA.shape(), bodyB.shape());
            if (!commonOp.IsDone() || commonOp.HasErrors() || commonOp.Shape().IsNull())
                return failed("干涉布尔求交失败");
            GProp_GProps vProps;
            BRepGProp::VolumeProperties(commonOp.Shape(), vProps, true, true, false);
            const double vol = std::abs(vProps.Mass());
            if (!std::isfinite(vol)) return failed("干涉体积求解失败");
            if (vol > 0.0) {
                pair.interferes = true;
                pair.interferenceVolumeMm3 = vol;
                pair.minClearanceMm = 0.0;
                pair.interferenceVolumeBody = BrepBody(commonOp.Shape());
            } else {
                pair.isContact = true;
            }
        }
        pair.belowRequiredClearance = pair.minClearanceMm > 0.0 && pair.minClearanceMm < requiredClearanceMm;
    } catch (const Standard_Failure& ex) {
        return failed(std::string("干涉检查失败 ") + ex.ExceptionType() + " " + ex.what());
    } catch (const std::exception& ex) {
        return failed(std::string("干涉检查失败 ") + ex.what());
    }

    return pair;
}

ScalarFieldStats AnalysisOps::computeDraftAngleMap(
    const BrepBody& body, RenderMesh& mesh, const Vec3& pullDirection, const RigidTransform& bodyWorldXf) {
    prepareScalarField(body, mesh);
    const double length = pullDirection.length();
    if (!std::isfinite(length) || length < 1e-9) return finalizeScalarStats(mesh, "deg");

    const Vec3 pull = pullDirection / length;
    for (std::size_t i = 0; i < mesh.vertices.size(); ++i) {
        const auto& v = mesh.vertices[i];
        const Vec3 n = bodyWorldXf.applyVector({v.nx, v.ny, v.nz});
        if (!std::isfinite(n.lengthSq()) || n.lengthSq() < 1e-18) continue;
        storeScalar(mesh, i, std::asin(std::clamp(n.normalized().dot(pull), -1.0, 1.0)) * kRadToDeg);
    }
    auto stats = finalizeScalarStats(mesh, "deg");
    if (stats.validSampleCount) {
        stats.minSamplePoint = bodyWorldXf.applyPoint(stats.minSamplePoint);
        stats.maxSamplePoint = bodyWorldXf.applyPoint(stats.maxSamplePoint);
    }
    return stats;
}

namespace {
// Project on the trimmed face, never the containing solid. A point inside a
// solid can still be far from its surface. Cache trim classifiers per map.
struct FaceProjector {
    BRepAdaptor_Surface surface;
    BRepTopAdaptor_FClass2d trim;

    explicit FaceProjector(const TopoDS_Face& face)
        : surface(face, false), trim(TopoDS::Face(face.Oriented(TopAbs_FORWARD)), Precision::PConfusion()) {}

    std::optional<double> distance(const gp_Pnt& p, gp_Pnt* witness = nullptr) const {
        double u = 0, v = 0;
        bool analytic = true;
        switch (surface.GetType()) {
            case GeomAbs_Plane: ElSLib::Parameters(surface.Plane(), p, u, v); break;
            case GeomAbs_Cylinder: ElSLib::Parameters(surface.Cylinder(), p, u, v); break;
            case GeomAbs_Sphere: ElSLib::Parameters(surface.Sphere(), p, u, v); break;
            default: analytic = false; break;
        }
        if (analytic) {
            const auto state = trim.Perform({u, v});
            if (state == TopAbs_IN || state == TopAbs_ON) {
                const auto point = surface.Value(u, v);
                if (witness) *witness = point;
                return point.Distance(p);
            }
        }
        // Holes, trim boundaries and spline extrema need a constrained solution.
        const TopoDS_Vertex vertex = BRepBuilderAPI_MakeVertex(p);
        BRepExtrema_DistShapeShape query(vertex, surface.Face());
        if (query.IsDone() && query.NbSolution() > 0) {
            if (witness) *witness = query.PointOnShape2(1);
            return query.Value();
        }
        return std::nullopt;
    }
};

// One interior sample for each oriented facet. The triangle area is the
// integration weight, independent of duplicated vertices along a sharp seam.
template<class Visit>
void visitMeshFacets(const RenderMesh& mesh, Visit visit) {
    for (std::size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
        const auto a = mesh.indices[i], b = mesh.indices[i+1], c = mesh.indices[i+2];
        if (std::max({a,b,c}) >= mesh.vertices.size()) continue;
        const Vec3 p = meshPoint(mesh.vertices[a]), q = meshPoint(mesh.vertices[b]), s = meshPoint(mesh.vertices[c]);
        const Vec3 cross = (q - p).cross(s - p);
        const double length = cross.length();
        if (!(length > 0) || !std::isfinite(length)) continue;
        visit(a, b, c, (p + q + s) / 3.0, cross / length, length * 0.5);
    }
}

struct RollingClearance {
    const BrepBody& body;
    const RenderMesh& mesh;
    std::optional<BoxTree> faces;
    std::vector<std::unique_ptr<FaceProjector>> projectors;

    RollingClearance(const BrepBody& source, const RenderMesh& samples, bool polygonal)
        : body(source), mesh(samples) {
        if (!polygonal) {
            faces.emplace(conservativeFaceTree(body));
            projectors.resize(body.faceCount()+1);
        }
    }

    // A mesh chord on a smooth convex face can cut into every tangent ball.
    // Use the exact trimmed surface BVH for B-Reps, the triangle BVH for meshes.
    std::optional<Vec3> obstacle(Vec3 center, double cutoff) {
        if (!faces) {
            if (auto hit = Tessellator::nearestMeshPoint(mesh, center, cutoff)) return hit->hitPoint;
            return {};
        }
        std::optional<Vec3> closest;
        visitNearestFaces(*faces, center, cutoff, [&](int f) {
            auto& projector = projectors[f];
            if (!projector) projector = std::make_unique<FaceProjector>(body.faceAt(f));
            gp_Pnt witness;
            const auto d = projector->distance(gpPoint(center), &witness);
            if (!d || !std::isfinite(*d)) throw Standard_Failure("Cannot verify sphere clearance");
            if (*d < cutoff) {
                cutoff = *d;
                closest = fromGpPnt(witness);
            }
        });
        return closest;
    }

    std::optional<double> diameter(Vec3 p, Vec3 inward, double rayDistance, double limit, double tol) {
        double lo = 0.0, hi = 0.5 * std::min(rayDistance, limit);
        // Balls tangent at P are nested. A violating surface point Q implies
        // r <= |Q-P|^2 / (2 (Q-P).inward), often solving a planar wall in one step.
        double r = hi;
        for (int iteration = 0; iteration < 48 && hi - lo > tol; ++iteration) {
            const auto q = obstacle(p + inward * r, r - tol);
            if (!q) {
                if (iteration == 0 && rayDistance > limit) return {}; // search cap isn't a measured wall
                lo = r;
            } else {
                const Vec3 delta = *q - p;
                const double along = delta.dot(inward);
                if (!(along > 0)) return {};
                hi = std::min(r, delta.lengthSq() / (2.0 * along));
                if (hi < lo) return {};
                if (iteration < 6) {
                    r = hi;
                    continue;
                }
            }
            r = std::midpoint(lo, hi);
        }
        if (lo <= 2 * tol || hi - lo > tol) return {};
        return 2.0 * lo;
    }
};

bool opposingFace(const IntCurvesFace_ShapeIntersector& hits, int i, const Vec3& inward) {
    const auto& face = hits.Face(i);
    const BRepAdaptor_Surface surface(face, false);
    BRepLProp_SLProps props(surface, hits.UParameter(i), hits.VParameter(i), 1, Precision::Confusion());
    if (!props.IsNormalDefined()) return false;
    const auto& n = props.Normal();
    const double orientation = face.Orientation() == TopAbs_REVERSED ? -1.0 : 1.0;
    return orientation * inward.dot({n.X(), n.Y(), n.Z()}) > 0.0;
}
} // namespace

ScalarFieldStats AnalysisOps::computeWallThicknessMap(
    const BrepBody& body, RenderMesh& mesh, double maxDist) {
    return computeWallThicknessMap(body, mesh, maxDist, WallThicknessMethod::NormalRay);
}

ScalarFieldStats AnalysisOps::computeWallThicknessMap(
    const BrepBody& body, RenderMesh& mesh, double maxDist, WallThicknessMethod method, const Vec3& customDirection) {
    prepareScalarField(body, mesh);
    const bool directional = method == WallThicknessMethod::DirectionalRay;
    const bool rolling = method == WallThicknessMethod::InscribedRollingBall;
    if (body.isNull() || mesh.vertices.empty() || !std::isfinite(maxDist) || maxDist <= 0.0 ||
        (directional && !usableDirection(customDirection)))
        return finalizeScalarStats(mesh, "mm");

    const Vec3 axis = directional ? customDirection.normalized() : Vec3{};
    const bool polygonal = hasMissingSurface(body);
    double signedVolume = 0.0;
    IntCurvesFace_ShapeIntersector hits;
    BRepClass3d_SolidClassifier classifier;
    std::optional<RollingClearance> clearance;
    bool exact = false, classify = false;
    double rayLimit = maxDist;
    try {
        if (polygonal) {
            if (!examineTriangulation(body, &signedVolume).isClosedWatertightSolid)
                return finalizeScalarStats(mesh, "mm");
        } else if (!body.isValidSolid()) {
            return finalizeScalarStats(mesh, "mm");
        }
        if (rolling) {
            clearance.emplace(body, mesh, polygonal);
            // A ray through a rib can exceed the search limit even though the
            // tangent sphere hits its side wall well within that limit.
            rayLimit = std::max(maxDist, body.boundingBox().diagonal() + Precision::Confusion());
        }
    } catch (const Standard_Failure&) {
        return finalizeScalarStats(mesh, "mm");
    }
    if (!polygonal) {
        try {
            classifier.Load(body.shape());
            classify = true;
            hits.Load(body.shape(), Precision::Confusion());
            exact = true;
        } catch (const Standard_Failure&) {
            // A valid solid with no analytic intersector can still use its facets.
        }
    }
    const bool invert = signedVolume < 0.0;
    auto rayThickness = [&](Vec3 p, Vec3 inward, double eps) -> std::optional<double> {
        auto materialSegment = [&](double distance, bool opposing) {
            if (!classify) return opposing;
            classifier.Perform(gpPoint(p + inward * (0.5 * distance)), eps);
            const auto state = classifier.State();
            // A ray along a box edge lies ON. An OUT midpoint is exterior air.
            return state == TopAbs_IN || (state == TopAbs_ON && opposing);
        };
        if (exact) {
            try {
                hits.Perform(gp_Lin(gpPoint(p), gp_Dir(inward.x, inward.y, inward.z)), eps, rayLimit);
                if (hits.IsDone()) {
                    double first = std::numeric_limits<double>::infinity();
                    for (int h = 1; h <= hits.NbPnt(); ++h) {
                        const double w = hits.WParameter(h);
                        if (w > eps && w <= rayLimit) first = std::min(first, w);
                    }
                    if (!std::isfinite(first)) return {};
                    bool opposing = false;
                    for (int h = 1; h <= hits.NbPnt(); ++h) {
                        const double w = hits.WParameter(h);
                        if (w >= first && w - first <= 1e-5 && opposingFace(hits, h, inward)) {
                            opposing = true;
                            break;
                        }
                    }
                    // Only the first distinct crossing can close this wall.
                    if (materialSegment(first, opposing)) return first;
                    return {};
                }
            } catch (const Standard_Failure&) {
                // The BVH can recover singular normals and failed trim intersections.
            }
        }
        if (directional) {
            // The normal-ray helper has an angular cutoff. Oblique directional
            // exits must also stop at the first wall, even at grazing angles.
            const auto crossings = Tessellator::pickBody(kNullTag, {}, body, mesh, {p, inward},
                                                         0.0, true, false, false, {}, eps);
            if (crossings.empty()) return {};
            const auto& first = crossings.front();
            if (first.distanceAlongRay <= rayLimit &&
                materialSegment(first.distanceAlongRay, (invert ? -first.hitNormal : first.hitNormal).dot(inward) > 0))
                return first.distanceAlongRay;
            return {};
        }
        if (const auto hit = Tessellator::firstOpposingMeshHit(mesh, {p, inward}, eps, rayLimit, invert))
            if (materialSegment(hit->distanceAlongRay, true)) return hit->distanceAlongRay;
        return {};
    };

    auto measure = [&](Vec3 p, Vec3 normal, std::uint8_t* atCorner = nullptr) -> std::optional<double> {
        if (!std::isfinite(p.lengthSq()) || !usableDirection(normal)) return {};
        Vec3 inward = (invert ? normal : -normal).normalized();
        if (directional) {
            const double alignment = inward.dot(axis);
            if (std::abs(alignment) <= 1e-9) return {};
            inward = alignment > 0 ? axis : -axis;
        }
        const double eps = std::max(10 * Precision::Confusion(),
            2 * std::numeric_limits<float>::epsilon() * std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}));
        if (eps >= maxDist) return {};
        try {
            // Detect an adjacent wall at the very start of a tangent ball.
            // Only these singular samples may borrow values from facet interiors.
            if (atCorner && 16*eps < maxDist && clearance->obstacle(p + inward * (8*eps), 6*eps)) {
                *atCorner = 1;
                return {};
            }
            const auto distance = rayThickness(p, inward, eps);
            if (!distance || !rolling) return distance;
            return clearance->diameter(p, inward, *distance, maxDist, eps);
        } catch (const Standard_Failure&) {
            return {};
        }
    };

    std::vector<std::uint8_t> corner(rolling && !mesh.indices.empty() ? mesh.vertices.size() : 0);
    for (std::size_t i = 0; i < mesh.vertices.size(); ++i) {
        const auto& v = mesh.vertices[i];
        if (auto value = measure(meshPoint(v), {v.nx, v.ny, v.nz}, corner.empty() ? nullptr : &corner[i]))
            storeScalar(mesh, i, *value);
    }
    if (std::find(corner.begin(), corner.end(), 1) != corner.end()) {
        // A sharp convex edge admits no positive ball tangent to just one side.
        // A coarse plate may contain only such vertices. Use the area-weighted
        // interior samples of its incident facets for the missing display values.
        std::vector<double> sum(mesh.vertices.size()), weight(mesh.vertices.size());
        visitMeshFacets(mesh, [&](auto a, auto b, auto c, Vec3 p, Vec3 n, double area) {
            if (!corner[a] && !corner[b] && !corner[c]) return;
            const int face = mesh.vertices[a].faceIndex;
            if (!polygonal && face > 0 && face <= body.faceCount()) {
                const auto sample = body.sampleFaceAtPoint(face, p);
                if (!sample.valid) return;
                p = sample.pointOnFace;
                n = sample.outwardNormal;
            }
            if (auto value = measure(p, n)) {
                for (auto i : {a,b,c}) {
                    sum[i] += area * *value;
                    weight[i] += area;
                }
            }
        });
        for (std::size_t i = 0; i < weight.size(); ++i)
            if (corner[i] && weight[i] > 0) storeScalar(mesh, i, sum[i] / weight[i]);
    }
    return finalizeScalarStats(mesh, "mm");
}

MoldUndercutReport AnalysisOps::analyzeMoldUndercuts(
    const BrepBody& body, RenderMesh& mesh, const Vec3& pullDirectionWorld, const RigidTransform& bodyWorldXf) {
    MoldUndercutReport report;
    double signedVolume = 0;
    const bool invert = body.isTriangulationOnlyMesh() &&
        examineTriangulation(body, &signedVolume).isClosedWatertightSolid && signedVolume < 0;
    report.draftStats = computeDraftAngleMap(body, mesh, invert ? -pullDirectionWorld : pullDirectionWorld, bodyWorldXf);
    const Vec3 local = bodyWorldXf.inverse().applyVector(pullDirectionWorld);
    if (body.isNull() || !report.draftStats.validSampleCount || !usableDirection(local)) return report;
    const auto pull = local.normalized();
    const int count = body.faceCount();
    std::vector<bool> blocked(count + 1);
    visitMeshFacets(mesh, [&](auto a, auto b, auto c, Vec3 center, Vec3 normal, double area) {
        const auto& vertex = mesh.vertices[a];
        const int face = vertex.faceIndex > 0 ? vertex.faceIndex : (count == 1 ? 1 : 0);
        if (face < 1 || face > count) return;
        if (invert) normal = -normal;
        const Vec3 direction = normal.dot(pull) < -1e-9 ? -pull : pull;
        // Offset out of the source facet, especially on zero-draft walls.
        // Use doubles here: both ray and blocker use the same mesh coordinates.
        const double eps = std::max(10 * Precision::Confusion(),
            64 * std::numeric_limits<double>::epsilon() * center.length());
        // Four equal-area subtriangles capture partial shadowing of broad flats.
        auto evaluate = [&](Vec3 p) {
            const Ray3D ray{p + normal * eps, direction};
            const auto hits = Tessellator::pickBody(kNullTag, {}, body, mesh, ray, 0.0,
                                                     true, false, false, {}, eps);
            report.totalEvaluatedAreaMm2 += area * 0.25;
            // A blocker is entered from air. Do not discard the source face:
            // a folded surface can shadow itself at another parameter.
            if (std::any_of(hits.begin(), hits.end(), [&](const PickHit& hit) {
                    return (invert ? -hit.hitNormal : hit.hitNormal).dot(direction) < -1e-9;
                })) {
                ++report.occludedSampleCount;
                report.occludedAreaMm2 += area * 0.25;
                blocked[face] = true;
            }
        };
        evaluate(center);
        for (auto i : {a,b,c}) evaluate((center + meshPoint(mesh.vertices[i])) * 0.5);
    });
    for (int f = 1; f <= count; ++f)
        if (blocked[f]) report.undercutFaceIndices.push_back(f);
    return report;
}

ScalarFieldStats AnalysisOps::computeSurfaceCurvatureMap(
    const BrepBody& body, RenderMesh& mesh, bool gaussianCurvature) {
    prepareScalarField(body, mesh);
    const int count = body.faceCount();
    for (std::size_t i = 0; i < mesh.vertices.size(); ++i) {
        const auto& v = mesh.vertices[i];
        const int f = v.faceIndex > 0 ? v.faceIndex : (count == 1 ? 1 : 0);
        if (f < 1 || f > count) continue;
        const auto sample = body.sampleFaceAtPoint(f, meshPoint(v), Vec2{v.u, v.v});
        if (sample.valid && sample.hasCurvature) {
            storeScalar(mesh, i, gaussianCurvature ? sample.gaussianCurvatureInvMm2 : sample.meanCurvatureInvMm);
        }
    }
    return finalizeScalarStats(mesh, gaussianCurvature ? "1/mm^2" : "1/mm");
}

namespace {
ScalarFieldStats deviationToSurface(const BrepBody& reference, const RenderMesh& referenceMesh,
                                    RenderMesh& samples, double limit, double threshold) {
    if (reference.isNull() || samples.vertices.empty() || !std::isfinite(limit) || limit < 0.0 ||
        !std::isfinite(threshold) || threshold < 0.0)
        return finalizeScalarStats(samples, "mm");
    try {
        const BoxTree faces = conservativeFaceTree(reference);
        const int n = reference.faceCount();
        std::vector<std::unique_ptr<FaceProjector>> projectors(n + 1);
        std::vector<bool> analytic(n + 1, false);
        for (const auto& item : faces.items) analytic[item.index] = true;

        // In mixed compounds the closest display triangle can be analytic.
        // Keep polygon-only candidates eligible even after exact refinement.
        RenderMesh polygons;
        if (!faces.items.empty() && faces.items.size() < static_cast<std::size_t>(n)) {
            polygons.vertices = referenceMesh.vertices;
            const auto& indices = referenceMesh.indices;
            for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
                const int f = polygons.vertices[indices[i]].faceIndex;
                if (f > 0 && f <= n && !analytic[f])
                    polygons.indices.insert(polygons.indices.end(), indices.begin()+i, indices.begin()+i+3);
            }
        }
        for (std::size_t i = 0; i < samples.vertices.size(); ++i) {
            const Vec3 p = meshPoint(samples.vertices[i]);
            if (!std::isfinite(p.lengthSq())) continue;
            double best = limit;
            bool valid = false, failed = false;
            auto accept = [&](double distance) {
                if (std::isfinite(distance) && distance >= 0.0 && distance <= best) {
                    best = distance;
                    valid = true;
                }
            };
            auto project = [&](int f) {
                if (valid && best == 0.0) return;
                try {
                    auto& projector = projectors[f];
                    if (!projector) projector = std::make_unique<FaceProjector>(reference.faceAt(f));
                    const auto d = projector->distance(gpPoint(p));
                    if (!d || !std::isfinite(*d)) failed = true;
                    else accept(*d);
                } catch (const Standard_Failure&) {
                    failed = true;
                }
            };

            // Only an actual surface point gives an upper bound. A display
            // facet on a curved face may be either closer or farther away.
            int seed = 0;
            if (const auto hit = Tessellator::nearestMeshPoint(referenceMesh, p, best)) {
                seed = hit->subshapeIndex;
                if (seed > 0 && seed <= n && analytic[seed]) {
                    project(seed);
                    if (!polygons.indices.empty()) {
                        if (const auto other = Tessellator::nearestMeshPoint(polygons, p, best))
                            accept(other->distanceAlongRay);
                    }
                } else if (seed > 0 && seed <= n) {
                    accept(hit->distanceAlongRay);
                }
            }
            visitNearestFaces(faces, p, best, [&](int f) { if (f != seed) project(f); });
            if (valid && (!failed || best == 0.0)) storeScalar(samples, i, best);
        }
    } catch (const Standard_Failure&) {
        // Unprocessed vertices retain their unknown mask.
    }
    return finalizeScalarStats(samples, "mm", threshold);
}
} // namespace

ScalarFieldStats AnalysisOps::computeBodyDeviationMap(
    const BrepBody& referenceBody, const BrepBody& comparedBody, RenderMesh& comparedMeshInOut,
    double maxSearchDistMm, double toleranceThresholdMm) {
    prepareScalarField(comparedBody, comparedMeshInOut);
    if (referenceBody.isNull() || comparedMeshInOut.vertices.empty())
        return finalizeScalarStats(comparedMeshInOut, "mm");
    const auto referenceMesh = Tessellator::tessellate(referenceBody);
    return deviationToSurface(referenceBody, referenceMesh, comparedMeshInOut, maxSearchDistMm, toleranceThresholdMm);
}

BidirectionalDeviationReport AnalysisOps::computeBidirectionalDeviation(
    const BrepBody& referenceA, const BrepBody& targetB, RenderMesh* targetBMeshOut,
    double maxSearchDistMm, double toleranceThresholdMm) {
    BidirectionalDeviationReport report;
    RenderMesh meshA, meshB;
    prepareScalarField(referenceA, meshA);
    prepareScalarField(targetB, meshB);
    report.aToB = deviationToSurface(targetB, meshB, meshA, maxSearchDistMm, toleranceThresholdMm);
    report.bToA = deviationToSurface(referenceA, meshA, meshB, maxSearchDistMm, toleranceThresholdMm);
    if (targetBMeshOut) *targetBMeshOut = std::move(meshB);
    const auto& a = report.aToB;
    const auto& b = report.bToA;
    const double area = a.validAreaMm2 + b.validAreaMm2;
    if (area > 0.0) {
        report.symmetricRmsMm = std::sqrt((a.rmsValue*a.rmsValue*a.validAreaMm2 +
                                           b.rmsValue*b.rmsValue*b.validAreaMm2) / area);
        report.maxAbsDeviationMm = std::max(a.maxValue, b.maxValue);
    }
    report.valid = a.validAreaMm2 > 0.0 && b.validAreaMm2 > 0.0;
    if (!report.valid) report.message = "至少一个方向没有有效的表面偏差采样。";
    else if (a.unknownSampleCount || b.unknownSampleCount)
        report.message = "部分采样超出搜索范围或投影失败，统计仅包含有效面积。";
    else report.message = "双向表面偏差计算完成。";
    return report;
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

bool validRigidPose(const RigidTransform& xf) {
    return validSectionFrame({xf.trans, xf.applyVector({1,0,0}), xf.applyVector({0,1,0}), xf.applyVector({0,0,1})});
}

Result<TopoDS_Shape> slicePlanarFaces(const BrepBody& body, const gp_Pln& plane) {
    using Slice = Result<TopoDS_Shape>;
    const TopoDS_Face support = BRepBuilderAPI_MakeFace(plane).Face();
    BRep_Builder builder;
    TopoDS_Compound faces, contours;
    builder.MakeCompound(faces);
    builder.MakeCompound(contours);
    const occ::handle<IntTools_Context> context = new IntTools_Context();

    // Keep separate solids independent. A nested component is not a hole in its
    // neighbour, and an auxiliary shell or wire must not close a material loop.
    auto intersect = [&](const TopoDS_Shape& shape, bool solid) {
        BRepAlgoAPI_Section cut(shape, support, false);
        cut.SetNonDestructive(true);
        cut.ComputePCurveOn2(true);
        cut.Approximation(true);
        cut.Build();
        if (!cut.IsDone() || cut.HasErrors() || cut.Shape().IsNull()) return false;
        builder.Add(contours, cut.Shape());
        if (!solid) return true;

        occ::handle<NCollection_HSequence<TopoDS_Shape>> edges = new NCollection_HSequence<TopoDS_Shape>();
        for (TopExp_Explorer it(cut.Shape(), TopAbs_EDGE); it.More(); it.Next()) {
            if (!BRep_Tool::Degenerated(TopoDS::Edge(it.Current()))) edges->Append(it.Current());
        }
        if (edges->IsEmpty()) return true;
        const auto wires = ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, Precision::Confusion(), false);
        BRepAlgo_FaceRestrictor regions;
        regions.Init(support, true, true); // Nested loops become trimmed holes and islands.
        bool closed = false;
        for (int i = 1; i <= wires->Length(); ++i) {
            TopoDS_Wire wire = TopoDS::Wire(wires->Value(i));
            if (!BRep_Tool::IsClosed(wire)) continue;
            regions.Add(wire);
            closed = true;
        }
        if (!closed) return true;
        regions.Perform();
        if (!regions.IsDone() || !regions.More()) return false;
        BRepClass3d_SolidClassifier classifier(shape);
        for (; regions.More(); regions.Next()) {
            const TopoDS_Face face = regions.Current();
            // A centroid may lie in a bore. Sample the actual trimmed domain.
            gp_Pnt p;
            gp_Pnt2d uv;
            if (BOPTools_AlgoTools3D::PointInFace(face, p, uv, context) != 0) return false;
            classifier.Perform(p, Precision::Confusion());
            if (classifier.State() == TopAbs_UNKNOWN) return false;
            if (classifier.State() == TopAbs_IN) builder.Add(faces, face);
        }
        return true;
    };

    if (body.solidCount() == 0) {
        if (!hasMissingSurface(body) && !intersect(body.shape(), false))
            return Slice::failure(ErrorCode::InvalidOutput, "Could not section sheet contours");
    } else {
        for (TopExp_Explorer it(body.shape(), TopAbs_SOLID); it.More(); it.Next()) {
            TopLoc_Location location;
            for (TopExp_Explorer f(it.Current(), TopAbs_FACE); f.More(); f.Next()) {
                if (BRep_Tool::Surface(TopoDS::Face(f.Current()), location).IsNull())
                    return Slice::failure(ErrorCode::InvalidInput, "Solid section requires surface geometry");
            }
            // Avoid invoking the section solver for distant assembly components.
            Bnd_Box box;
            BRepBndLib::Add(it.Current(), box, false);
            if (!box.IsVoid() && box.IsOut(plane)) continue;
            if (!intersect(it.Current(), true))
                return Slice::failure(ErrorCode::InvalidOutput, "Could not verify section material");
        }
    }
    return Slice::success(faces.NbChildren() ? faces : contours);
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

// Exact circular sections, including bores. Use differences of squares so
// thin walls retain precision even when both radii are large.
PlanarMoments annularMoments(Vec2 center, double outer, double inner) {
    const double area = kPi * (outer - inner) * (outer + inner);
    const double inertia = area * (outer * outer + inner * inner) / 4.0;
    return {area, center, inertia, inertia, 0.0};
}

std::optional<PlanarMoments> circularSection(const TopoDS_Face& face) {
    if (face.NbChildren() < 1 || face.NbChildren() > 2) return {};
    Vec2 center;
    double outer = 0.0, inner = 0.0;
    for (TopExp_Explorer wires(face, TopAbs_WIRE); wires.More(); wires.Next()) {
        const auto& wire = wires.Current();
        if (wire.NbChildren() != 1) return {};
        const TopoDS_Edge edge = TopoDS::Edge(TopoDS_Iterator(wire).Value());
        if (BRep_Tool::Degenerated(edge)) return {};
        const BRepAdaptor_Curve curve(edge);
        if (curve.GetType() != GeomAbs_Circle ||
            std::abs(curve.LastParameter() - curve.FirstParameter() - 2*kPi) > Precision::Angular()) return {};
        const auto circle = curve.Circle();
        const Vec2 c{circle.Location().X(), circle.Location().Y()};
        if (outer == 0.0) center = c;
        else if ((center - c).length() > Precision::Confusion()) return {};
        inner = std::min(outer, circle.Radius());
        outer = std::max(outer, circle.Radius());
    }
    if (!(outer > inner)) return {};
    return annularMoments(center, outer, inner);
}

PlanarMoments sectionFaceMoments(const TopoDS_Face& localFace) {
    if (const auto exact = circularSection(localFace)) return *exact;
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
            auto slice = slicePlanarFaces(body, plane);
            if (!slice.ok()) return Report::failure(slice.code, slice.message);
            sectionShape = *slice.value;
            if (!TopExp_Explorer(sectionShape, TopAbs_FACE).More()) {
                SectionInertiaReport empty;
                if (TopExp_Explorer(sectionShape, TopAbs_EDGE).More())
                    empty.sectionFaceBody = BrepBody(sectionShape);
                return Report::success(std::move(empty), "Section contains no solid interior");
            }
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

SectionInertiaReport AnalysisOps::computeMultiBodySectionInertia(
    const std::vector<std::pair<BrepBody, RigidTransform>>& solidBodiesWorld,
    const CoordinateSystem& sectionPlaneWorld) {
    if (!validSectionFrame(sectionPlaneWorld)) return {};
    try {
        BRep_Builder builder;
        TopoDS_Compound assembly;
        builder.MakeCompound(assembly);
        for (const auto& [body, pose] : solidBodiesWorld) {
            if (body.isNull() || !body.solidCount()) continue;
            if (!validRigidPose(pose)) return {};
            builder.Add(assembly, placedShape(body.shape(), pose));
        }
        if (!assembly.NbChildren()) return {};
        // Integrate once in common UV axes. PlanarMoments::add includes the
        // parallel-axis terms, and the preview and extreme fibres stay in world space.
        auto result = computeSectionInertia(BrepBody(assembly), 0, sectionPlaneWorld);
        return result.ok() ? std::move(*result.value) : SectionInertiaReport{};
    } catch (const Standard_Failure&) {
        return {};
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
        } else if (hasMissingSurface(body)) {
            return examineTriangulation(body);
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
    struct Peak { double curvature = 0.0; gp_Pnt2d uv; };
    Peak overall, concavePeak;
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
                if (std::abs(k) > overall.curvature) overall = {std::abs(k), uv};
                if (orientation * k > concavePeak.curvature) concavePeak = {orientation * k, uv};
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
    // Follow each extremum independently. A small convex feature can otherwise
    // hide the concave peak on the same trimmed spline. Shrink the search cell
    // only when the current center wins, with a bounded cost per face.
    auto refine = [&](const Peak& peak) {
        if (peak.curvature <= 0.0) return;
        double du = (uMax-uMin) / intervals, dv = (vMax-vMin) / intervals;
        for (int step = 0; step < 20; ++step) {
            const Peak center = peak;
            for (int i = -1; i <= 1; ++i) for (int j = -1; j <= 1; ++j) {
                if (!i && !j) continue;
                const gp_Pnt2d uv(std::clamp(center.uv.X() + i*du, uMin, uMax),
                                  std::clamp(center.uv.Y() + j*dv, vMin, vMax));
                const auto state = classifier.Perform(uv, false);
                if (state == TopAbs_IN || state == TopAbs_ON) sample(uv);
            }
            if (peak.curvature <= center.curvature * (1.0 + 1e-10)) {
                du *= 0.5;
                dv *= 0.5;
            }
        }
    };
    refine(overall);
    if (concavePeak.uv.SquareDistance(overall.uv) > 0.0) refine(concavePeak);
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

// For the boundary direction of the first oriented face, N1 x N2 points
// along a convex edge and against a re-entrant edge. Skip seams and tangencies.
bool findSharpConcaveEdge(const BrepBody& body, MinimumRadiusReport& report) {
    EdgeFaceMap owners;
    DiagnosticShapeMap faces;
    TopExp::MapShapes(body.shape(), TopAbs_FACE, faces);
    TopExp::MapShapesAndUniqueAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, owners);
    for (int i = 1; i <= owners.Extent(); ++i) {
        const auto& pair = owners.FindFromIndex(i);
        if (pair.Extent() != 2) continue;
        const auto& first = TopoDS::Face(pair.First());
        const auto& second = TopoDS::Face(pair.Last());
        const auto& edge = TopoDS::Edge(owners.FindKey(i));
        if (BRep_Tool::Degenerated(edge) || !BRep_Tool::IsGeometric(edge) ||
            (BRep_Tool::HasContinuity(edge, first, second) &&
             BRep_Tool::Continuity(edge, first, second) >= GeomAbs_G1)) continue;
        TopLoc_Location loc;
        if (BRep_Tool::Surface(first, loc).IsNull() || BRep_Tool::Surface(second, loc).IsNull()) continue;
        TopExp_Explorer occurrence(first, TopAbs_EDGE);
        while (occurrence.More() && !occurrence.Current().IsSame(edge)) occurrence.Next();
        if (!occurrence.More()) continue;
        const auto orientation = occurrence.Current().Orientation();
        if (orientation != TopAbs_FORWARD && orientation != TopAbs_REVERSED) continue;
        try {
            const BRepAdaptor_Curve curve(edge);
            const BRepAdaptor_Surface a(first, false), b(second, false);
            auto normalAt = [&](const BRepAdaptor_Surface& surface, double t) -> std::optional<Vec3> {
                const auto& face = surface.Face();
                double start, end;
                const auto pc = BRep_Tool::CurveOnSurface(edge, face, start, end);
                if (pc.IsNull()) return {};
                const auto uv = pc->Value(std::lerp(start, end, t));
                BRepLProp_SLProps props(surface, uv.X(), uv.Y(), 1, Precision::Confusion());
                if (!props.IsNormalDefined()) return {};
                const auto& normal = props.Normal();
                const Vec3 n{normal.X(), normal.Y(), normal.Z()};
                return face.Orientation() == TopAbs_REVERSED ? -n : n;
            };
            for (double t : {0.5, 0.25, 0.75}) {
                gp_Pnt p;
                gp_Vec tangent;
                curve.D1(std::lerp(curve.FirstParameter(), curve.LastParameter(), t), p, tangent);
                if (tangent.SquareMagnitude() < 1e-18) continue;
                if (orientation == TopAbs_REVERSED) tangent.Reverse();
                const auto n1 = normalAt(a, t), n2 = normalAt(b, t);
                if (!n1 || !n2) continue;
                const Vec3 direction = Vec3{tangent.X(), tangent.Y(), tangent.Z()}.normalized();
                if (n1->cross(*n2).dot(direction) >= -1e-5) continue;
                report.foundConcave = true;
                report.minConcaveRadiusMm = report.minOverallRadiusMm = 0.0;
                report.minConcaveFaceIndex = report.minOverallFaceIndex = faces.FindIndex(first);
                report.minConcavePointWorld = fromGpPnt(p);
                return true;
            }
        } catch (const Standard_Failure&) {
            // Other edges can still have a regular interior sample.
        }
    }
    return false;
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
            TopLoc_Location loc;
            if (BRep_Tool::Surface(face, loc).IsNull()) { ++unavailable; continue; }
            const BRepAdaptor_Surface surface(face);
            switch (surface.GetType()) {
                case GeomAbs_Plane: break;
                default:
                    if (!sampleFaceRadii(face, surface, i, report)) ++unavailable;
                    break;
            }
        } catch (const Standard_Failure&) {
            ++unavailable;
        }
    }
    const bool sharp = findSharpConcaveEdge(body, report);
    std::ostringstream summary;
    if (sharp) {
        summary << "面 " << report.minConcaveFaceIndex << " 存在内凹锐边，局部半径为 0 mm。";
    } else if (report.foundConcave) {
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
    if (!sharp && report.minOverallFaceIndex > 0 && report.minOverallRadiusMm == 0.0) {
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

// Reserve a unique sibling exclusively so the final rename stays on the same volume.
class ExchangeOutput {
public:
    explicit ExchangeOutput(const std::filesystem::path& destination) : target(destination) {
        const auto status = std::filesystem::symlink_status(target);
        if (std::filesystem::exists(status) && !std::filesystem::is_regular_file(status))
            throw std::runtime_error("Exchange destination is not a regular file");
#ifdef _WIN32
        const auto parent = target.has_parent_path() ? target.parent_path() : std::filesystem::path(L".");
        wchar_t buffer[MAX_PATH + 1]{};
        if (!GetTempFileNameW(parent.c_str(), L"rg", 0, buffer))
            throw std::system_error(static_cast<int>(GetLastError()), std::system_category(), "Create exchange file");
        temporary = buffer;
#else
        auto pattern = (target.parent_path() / ".rg-export-XXXXXX").native();
        const int fd = ::mkstemp(pattern.data());
        if (fd < 0) throw std::system_error(errno, std::generic_category(), "Create exchange file");
        ::close(fd);
        temporary = std::move(pattern);
#endif
    }

    ExchangeOutput(const ExchangeOutput&) = delete;
    ExchangeOutput& operator=(const ExchangeOutput&) = delete;
    ~ExchangeOutput() {
        std::error_code ignored;
        if (!temporary.empty()) std::filesystem::remove(temporary, ignored);
    }

    [[nodiscard]] std::ofstream open() const {
        std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
        if (!out) throw std::runtime_error("Cannot open temporary exchange file");
        out.imbue(std::locale::classic());
        return out;
    }

    void finish(std::ofstream& out) const {
        out.flush();
        out.close();
        if (!out.good() || !std::filesystem::file_size(temporary))
            throw std::runtime_error("Empty or incomplete exchange output");
    }

    void publish() {
        // Never remove the destination first, even when replacing an existing file.
#ifdef _WIN32
        if (!MoveFileExW(temporary.c_str(), target.c_str(), MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
            throw std::system_error(static_cast<int>(GetLastError()), std::system_category(), "Replace exchange file");
#else
        std::filesystem::rename(temporary, target);
#endif
        temporary.clear();
    }

    void publishWithMaterials(ExchangeOutput& materials) {
        // There is no single two-path rename. Keep a rollback copy until the OBJ commits.
        static std::mutex commitMutex;
        std::lock_guard lock(commitMutex);
        std::optional<ExchangeOutput> backup;
        if (std::filesystem::exists(materials.target)) {
            backup.emplace(materials.target);
            std::filesystem::copy_file(materials.target, backup->temporary,
                                       std::filesystem::copy_options::overwrite_existing);
        }
        materials.publish();
        try {
            publish();
        } catch (...) {
            if (backup) {
                try {
                    backup->publish();
                } catch (...) {
                    const auto saved = std::move(backup->temporary);
                    backup->temporary.clear();
                    throw std::runtime_error("Material rollback failed. Original preserved at " + saved.string());
                }
            } else {
                std::filesystem::remove(materials.target);
            }
            throw;
        }
    }

private:
    std::filesystem::path target;
    std::filesystem::path temporary;
};

// The local Creo decoder also reads and exports STEP on worker threads.
// Serialize XCAF's shared application and exchange settings at the API
// boundary so no caller holds this lock during a subprocess or HTTP request.
std::mutex exchangeMutex;

struct XcafExchangeDocument {
    occ::handle<XCAFApp_Application> app = XCAFApp_Application::GetApplication();
    occ::handle<TDocStd_Document> doc;
    XcafExchangeDocument() { app->NewDocument("MDTV-XCAF", doc); }
    ~XcafExchangeDocument() {
        try {
            if (!doc.IsNull()) app->Close(doc);
        } catch (const Standard_Failure&) {
            // Cleanup must not mask a transfer failure or unwind a committed export.
        }
    }
};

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
    NCollection_IndexedDataMap<TopoDS_Shape, std::string, TopTools_ShapeMapHasher> bodyNames;
};

StepStyles prototypeStyles(const occ::handle<XCAFDoc_ColorTool>& colors,
                           const TDF_Label& prototype, const TopoDS_Shape& shape, bool readBodyNames) {
    StepStyles styles;
    if (!prototype.HasChild()) return styles;
    for (TDF_ChildIterator labels(prototype, true); labels.More(); labels.Next()) {
        const auto color = readXcafColor(colors, labels.Value());
        if (!color && !readBodyNames) continue;
        const auto sub = XCAFDoc_ShapeTool::GetShape(labels.Value());
        if (sub.IsNull()) continue;
        if (readBodyNames) {
            const auto name = readLabelName(labels.Value());
            if (!name.empty() && !name.starts_with("=>[")) styles.bodyNames.Add(sub, name);
        }
        if (!color) continue;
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
    if (!item.hasColor && !item.faceColors.empty() && item.faceColors.size() == static_cast<std::size_t>(count)) {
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
        for (TopoDS_Iterator child(shape); child.More(); child.Next()) {
            const int idx = styles.bodyNames.FindIndex(child.Value());
            const auto& childName = idx ? styles.bodyNames.FindFromIndex(idx) : name;
            collectStyledBodies(styles,prototype,child.Value(),location,childName,color,false,items);
        }
        if (items.size() == first) return;
        const auto& base = items[first];
        const bool homogeneous = std::all_of(items.begin()+first, items.end(), [&](const ImportedStepItem& child) {
            return (styles.bodyNames.IsEmpty() || child.name == base.name) &&
                   child.body.shape().ShapeType() == base.body.shape().ShapeType() &&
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

void stepWarning(StepImportReport& report, std::string message) {
    if (report.status == StepImportStatus::Complete) report.status = StepImportStatus::PartialWithWarnings;
    report.warnings.push_back(std::move(message));
}

using StepResult = Result<StepHierarchyImportResult>;

StepResult stepFailure(StepImportReport& report, ErrorCode code, std::string message,
                       StepImportStatus status = StepImportStatus::Failed) {
    report.status = status;
    report.warnings.push_back(message);
    return StepResult::failure(code, std::move(message));
}

void readStepUnits(STEPControl_Reader& reader, StepImportReport& report) {
    // FileUnits reports representation units. SystemLengthUnit describes the target,
    // so let OCCT perform the conversion exactly once during transfer.
    reader.SetSystemLengthUnit(1.0);
    NCollection_Sequence<TCollection_AsciiString> lengths, angles, solidAngles;
    try {
        reader.FileUnits(lengths, angles, solidAngles);
    } catch (const Standard_Failure&) {
        // Missing or malformed unit metadata should not abort an otherwise usable transfer.
        lengths.Clear();
    }
    static const std::map<std::string, std::pair<std::string, double>> units{
        {"mm", {"mm", 1.0}}, {"millimeter", {"mm", 1.0}},
        {"cm", {"cm", 10.0}}, {"centimeter", {"cm", 10.0}},
        {"dm", {"dm", 100.0}}, {"decimeter", {"dm", 100.0}},
        {"m", {"m", 1000.0}}, {"meter", {"m", 1000.0}},
        {"km", {"km", 1e6}}, {"kilometer", {"km", 1e6}},
        {"um", {"um", 0.001}}, {"micrometer", {"um", 0.001}}, {"micron", {"um", 0.001}},
        {"nm", {"nm", 1e-6}}, {"nanometer", {"nm", 1e-6}},
        {"in", {"in", 25.4}}, {"inch", {"in", 25.4}}, {"inches", {"in", 25.4}},
        {"ft", {"ft", 304.8}}, {"foot", {"ft", 304.8}}, {"feet", {"ft", 304.8}},
        {"mil", {"mil", 0.0254}}, {"microinch", {"microinch", 0.0000254}},
        {"yd", {"yd", 914.4}}, {"yard", {"yd", 914.4}}, {"mile", {"mi", 1609344.0}}
    };
    report.detectedLengthUnit.clear();
    for (int i = 1; i <= lengths.Length(); ++i) {
        const auto& length = lengths.Value(i);
        std::string key;
        for (unsigned char ch : std::string_view(length.ToCString())) {
            if (!std::isspace(ch)) key.push_back(static_cast<char>(std::tolower(ch)));
        }
        if (key.ends_with("metre")) key.replace(key.size() - 5, 5, "meter");
        const auto found = units.find(key);
        if (found == units.end()) {
            report.detectedLengthUnit = length.ToCString();
            break;
        }
        const auto& [symbol, scale] = found->second;
        if (!report.detectedLengthUnit.empty() && scale != report.unitScaleToMm) {
            report.detectedLengthUnit = "mixed";
            break;
        }
        report.detectedLengthUnit = symbol;
        report.unitScaleToMm = scale;
        if (i == lengths.Length()) return;
    }
    if (report.detectedLengthUnit.empty()) report.detectedLengthUnit = "unknown";
    report.unitScaleToMm = 0.0;
    report.status = StepImportStatus::UnknownUnits;
    stepWarning(report, "No unique recognized STEP length unit (" + report.detectedLengthUnit + "). Verify dimensions.");
}

std::string stepEntry(const TDF_Label& label) {
    TCollection_AsciiString entry;
    TDF_Tool::Entry(label, entry);
    return entry.ToCString();
}

bool hasStepGeometry(const TopoDS_Shape& shape) {
    return !shape.IsNull() && (TopExp_Explorer(shape, TopAbs_FACE).More() ||
                               TopExp_Explorer(shape, TopAbs_EDGE).More() ||
                               TopExp_Explorer(shape, TopAbs_VERTEX).More());
}

// Only an empty source qualifies as a geometryless prototype. Once topology
// exists, any failed conversion or regeneration is a failed definition.
template<class Convert>
bool convertStepPrototype(const TDF_Label& prototype, const std::string& name,
                          StepImportReport& report, bool first, Convert convert) {
    if (first) ++report.sourceDefinitions;
    std::string failure;
    try {
        const auto shape = XCAFDoc_ShapeTool::GetShape(prototype);
        if (!hasStepGeometry(shape)) {
            if (first) {
                ++report.skippedEmptyPrototypes;
                stepWarning(report, "Skipped geometryless STEP prototype " + name);
            }
            return false;
        }
        convert(shape);
        if (first) ++report.importedDefinitions;
        return true;
    } catch (const Standard_Failure& ex) {
        failure = ex.GetMessageString() ? ex.GetMessageString() : "OCCT conversion exception";
    } catch (const std::exception& ex) {
        failure = ex.what();
    }
    if (first) ++report.failedDefinitions;
    stepWarning(report, "Could not import STEP " + std::string(first ? "definition " : "occurrence ") +
                name + " (" + stepEntry(prototype) + "): " + failure);
    return false;
}

void collectStepBody(const occ::handle<XCAFDoc_ColorTool>& colors, const TDF_Label& prototype,
                     const TopoDS_Shape& shape, const TopLoc_Location& location, const std::string& name,
                     std::optional<ColorRgba> color, const std::optional<ColorRgba>& inheritedColor,
                     bool instanceOverride, std::vector<ImportedStepItem>& items, bool readBodyNames = false) {
    const auto before = items.size();
    const auto styles = prototypeStyles(colors, prototype, shape, readBodyNames);
    collectStyledBodies(styles,shape,shape,location,name,color ? color : inheritedColor,instanceOverride,items);
    items.erase(std::remove_if(items.begin() + before, items.end(), [](const ImportedStepItem& item) {
        return item.body.isNull() || !hasStepGeometry(item.body.shape());
    }), items.end());
    if (items.size() == before) throw std::runtime_error("Non-empty shape conversion produced no bodies");
}

void collectXcafItemsRecursive(std::map<std::string, bool>& definitions, StepImportReport& report,
                               const occ::handle<XCAFDoc_ColorTool>& colors, const TDF_Label& label,
                               const TopLoc_Location& parentLocation, const std::string& inheritedName,
                               const std::optional<ColorRgba>& inheritedColor, std::vector<ImportedStepItem>& items,
                               bool readBodyNames = false) {
    TDF_Label prototype = label;
    TopLoc_Location location = parentLocation;
    auto color = readXcafColor(colors, label);
    bool instanceOverride = false;
    std::string name = readLabelName(label);
    if (XCAFDoc_ShapeTool::IsReference(label)) {
        if (!XCAFDoc_ShapeTool::GetReferredShape(label, prototype)) {
            ++report.sourceOccurrences;
            stepWarning(report, "Unresolved STEP occurrence " + stepEntry(label));
            return;
        }
        location = parentLocation * XCAFDoc_ShapeTool::GetLocation(label);
        const auto instance = XCAFDoc_ShapeTool::GetShape(label);
        Quantity_ColorRGBA instanceColor;
        for (const auto type : kStepColorTypes) {
            if (!instance.IsNull() && colors->GetInstanceColor(instance.Moved(parentLocation), type, instanceColor)) {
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
            collectXcafItemsRecursive(definitions, report, colors, child, location, name,
                                      color ? color : inheritedColor, items, readBodyNames);
        }
        return;
    }
    ++report.sourceOccurrences;
    const auto [it, first] = definitions.try_emplace(stepEntry(prototype), false);
    if (!first && !it->second) return;
    const auto before = items.size();
    if (convertStepPrototype(prototype, name, report, first, [&](const TopoDS_Shape& shape) {
            collectStepBody(colors, prototype, shape, location, name, color, inheritedColor, instanceOverride,
                            items, readBodyNames);
        })) {
        it->second = true;
        ++report.importedOccurrences;
    } else {
        items.resize(before);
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
    StepImportReport& report;
    occ::handle<XCAFDoc_ColorTool> colors;
    std::map<std::string, std::shared_ptr<PartDocument>> prototypes;

    void visit(const TDF_Label& label, SafeTag parent, const TopLoc_Location& parentLocation,
               bool omitRoot, std::optional<ColorRgba> inherited) {
        TDF_Label prototype = label;
        TopLoc_Location local;
        std::optional<ColorRgba> overrideColor;
        if (XCAFDoc_ShapeTool::IsReference(label)) {
            if (!XCAFDoc_ShapeTool::GetReferredShape(label, prototype)) {
                ++report.sourceOccurrences;
                stepWarning(report, "Unresolved STEP occurrence " + stepEntry(label));
                return;
            }
            local = XCAFDoc_ShapeTool::GetLocation(label);
            overrideColor = readXcafColor(colors, label);
            const auto instance = XCAFDoc_ShapeTool::GetShape(label);
            Quantity_ColorRGBA rgba;
            for (auto type : kStepColorTypes) {
                if (!instance.IsNull() && colors->GetInstanceColor(instance.Moved(parentLocation), type, rgba)) {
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
                if (!parent) {
                    stepWarning(report, "Failed to create STEP subassembly " + name);
                    return;
                }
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

        ++report.sourceOccurrences;
        const auto [it, first] = prototypes.try_emplace(stepEntry(prototype));
        auto& part = it->second;
        if (prototypeName.empty()) prototypeName = name;
        if (first) convertStepPrototype(prototype, prototypeName, report, true, [&](const TopoDS_Shape& protoShape) {
            std::vector<ImportedStepItem> items;
            collectStepBody(colors, prototype, protoShape, {}, prototypeName, readXcafColor(colors, prototype),
                            {}, false, items);
            auto candidate = std::make_shared<PartDocument>(prototypeName);
            for (auto& item : items) {
                FeatureRecord feature;
                feature.kind = FeatureKind::ImportedBody;
                feature.name = item.name;
                feature.importedSourceBody = std::move(item.body);
                auto tag = candidate->addFeature(std::move(feature), false);
                if (!tag) throw std::runtime_error("Cannot create imported body feature");
                auto props = candidate->layers().objectProps(tag);
                props.hasCustomColor = item.hasColor;
                props.color = item.color;
                props.faceColors = std::move(item.faceColors);
                candidate->layers().setObjectProps(tag, props);
            }
            std::string error;
            if (const auto status = candidate->regenerateAll(&error); status != ErrorCode::Ok) {
                if (error.empty()) error = "error code " + std::to_string(static_cast<std::uint32_t>(status));
                throw std::runtime_error("Geometry rebuild failed: " + error);
            }
            if (candidate->activeBodies().empty())
                throw std::runtime_error("Geometry rebuild produced no active bodies");
            candidate->recenterDefaultDatumCsysToGeometry(false);
            result.uniqueParts.push_back(candidate);
            part = std::move(candidate);
        });
        // An absent cached part has already been diagnosed on its first occurrence.
        if (!part) return;
        if (!result.assembly->addComponentUnder(parent,part,name,rigidPlacement(local))) {
            stepWarning(report, "Failed to place STEP occurrence " + name);
            return;
        }
        ++report.importedOccurrences;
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

StepResult readPlainStep(const std::string& filePath, StepImportReport& report) {
    STEPControl_Reader reader;
    const auto status = reader.ReadFile(filePath.c_str());
    if (status == IFSelect_RetStop)
        return stepFailure(report, ErrorCode::IoError, "STEP import cancelled", StepImportStatus::Cancelled);
    if (status != IFSelect_RetDone)
        return stepFailure(report, ErrorCode::IoError, "Failed to parse STEP file");

    if (report.detectedLengthUnit.empty()) readStepUnits(reader, report);
    else reader.SetSystemLengthUnit(1.0);
    const int roots = reader.NbRootsForTransfer();
    reader.TransferRoots();
    StepHierarchyImportResult result;
    for (int i = 1; i <= reader.NbShapes(); ++i) {
        const auto& shape = reader.Shape(i);
        if (shape.IsNull()) continue;
        if (!hasStepGeometry(shape)) {
            ++report.skippedEmptyPrototypes;
            stepWarning(report, "Skipped geometryless STEP root " + std::to_string(i));
            continue;
        }
        ImportedStepItem item;
        item.name = "STEP_Body_" + std::to_string(i);
        item.body = BrepBody(shape);
        result.flatItems.push_back(std::move(item));
    }
    // Only root-level information is available on the plain reader path.
    report.importedDefinitions = report.importedOccurrences = static_cast<int>(result.flatItems.size());
    report.sourceDefinitions = report.sourceOccurrences = std::max(roots, reader.NbShapes());
    report.failedDefinitions = report.sourceDefinitions - report.importedDefinitions - report.skippedEmptyPrototypes;
    if (result.flatItems.empty())
        return stepFailure(report, ErrorCode::InvalidOutput, "STEP file contained no valid B-Rep shapes");
    stepWarning(report, "Used plain STEP roots. Names, colors, and occurrences may be incomplete.");
    if (report.failedDefinitions)
        stepWarning(report, "Failed to transfer " + std::to_string(report.failedDefinitions) + " STEP roots");
    return StepResult::success(std::move(result));
}

StepResult readStepFile(const std::string& filePath, bool preserveHierarchy, StepImportReport& report) {
    std::lock_guard lock(exchangeMutex);
    report = {};
    report.detectedLengthUnit.clear();
    report.unitScaleToMm = 0.0;
    try {
        const auto path = toFsPath(filePath);
        if (filePath.empty() || !std::filesystem::exists(path))
            return stepFailure(report, ErrorCode::IoError, "STEP file does not exist: " + filePath);
        STEPControl_Controller::Init();
        STEPCAFControl_Reader reader;
        reader.SetColorMode(true);
        reader.SetNameMode(true);
        reader.SetLayerMode(false);
        reader.SetSHUOMode(true);
        reader.SetPropsMode(false);
        const auto status = reader.ReadFile(filePath.c_str());
        if (status == IFSelect_RetStop)
            return stepFailure(report, ErrorCode::IoError, "STEP import cancelled", StepImportStatus::Cancelled);
        if (status != IFSelect_RetDone) {
            if (!preserveHierarchy) return readPlainStep(filePath, report);
            return stepFailure(report, ErrorCode::IoError, "Failed to parse STEP file");
        }
        readStepUnits(reader.ChangeReader(), report);
        XcafExchangeDocument document;
        if (!reader.Transfer(document.doc)) {
            if (!preserveHierarchy) return readPlainStep(filePath, report);
            return stepFailure(report, ErrorCode::InvalidOutput, "STEP transfer failed");
        }
        const auto shapes = XCAFDoc_DocumentTool::ShapeTool(document.doc->Main());
        const auto colors = XCAFDoc_DocumentTool::ColorTool(document.doc->Main());
        NCollection_Sequence<TDF_Label> roots;
        shapes->GetFreeShapes(roots);
        if (roots.IsEmpty()) return readPlainStep(filePath, report);

        StepHierarchyImportResult result;
        result.isAssemblyStructure = preserveHierarchy && std::any_of(roots.begin(), roots.end(), [](const TDF_Label& root) {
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
                if (entity.IsNull()) continue;
                if (entity->IsKind(STANDARD_TYPE(StepBasic_Product))) ++products;
                else if (entity->IsKind(STANDARD_TYPE(StepRepr_AssemblyComponentUsage))) hasOccurrence = true;
            }
            if (products == 1 && !hasOccurrence) result.isAssemblyStructure = false;
        }
        if (result.isAssemblyStructure) {
            result.assembly = std::make_shared<AssemblyDocument>(exchangeStem(filePath));
            HierarchyReader hierarchy{result, report, colors, {}};
            for (const auto& root : roots) hierarchy.visit(root, kNullTag, {}, roots.Length() == 1, {});
            if (report.importedOccurrences > 0) result.assembly->recenterReferenceCsysToGeometry();
        } else {
            std::map<std::string, bool> definitions;
            for (const auto& root : roots)
                collectXcafItemsRecursive(definitions, report, colors, root, {}, {}, {}, result.flatItems);
        }
        if (report.importedOccurrences == 0) {
            // A flat retry must never hide a failed regeneration of a non-empty prototype.
            if (!report.sourceDefinitions && !report.sourceOccurrences) return readPlainStep(filePath, report);
            return stepFailure(report, ErrorCode::InvalidOutput, "No STEP occurrence could be imported");
        }
        return StepResult::success(std::move(result));
    } catch (const Standard_Failure& ex) {
        return stepFailure(report, ErrorCode::IoError,
                                       ex.GetMessageString() ? ex.GetMessageString() : "STEP error");
    } catch (const std::exception& ex) {
        return stepFailure(report, ErrorCode::InvalidOutput, ex.what());
    }
}

} // namespace

Result<std::vector<ImportedStepItem>> CadExchange::importStep(const std::string& filePath, StepImportReport* reportOut) {
    using Import = Result<std::vector<ImportedStepItem>>;
    StepImportReport local;
    auto result = readStepFile(filePath, false, reportOut ? *reportOut : local);
    if (!result.ok()) return Import::failure(result.code, std::move(result.message));
    return Import::success(std::move(result.value->flatItems));
}

Result<StepHierarchyImportResult> CadExchange::importStepToAssembly(const std::string& filePath,
                                                                   StepImportReport* reportOut) {
    StepImportReport local;
    return readStepFile(filePath, true, reportOut ? *reportOut : local);
}

Result<StepHierarchyImportResult> CadExchange::importStepHierarchy(const std::string& filePath,
                                                                  StepImportReport* reportOut) {
    return importStepToAssembly(filePath, reportOut);
}

namespace {

DESTEP_Parameters stepWriteParameters(StepSchemaVersion schema) {
    STEPControl_Controller::Init();
    DESTEP_Parameters params;
    params.InitFromStatic();
    // Keep schema and units local to the transfer, including simultaneous exports.
    params.WriteSchema = schema == StepSchemaVersion::AP203 ? DESTEP_Parameters::WriteMode_StepSchema_AP203
        : schema == StepSchemaVersion::AP214 ? DESTEP_Parameters::WriteMode_StepSchema_AP214CD
        : DESTEP_Parameters::WriteMode_StepSchema_AP242DIS;
    params.WriteAssembly = DESTEP_Parameters::WriteMode_Assembly_Auto;
    params.WriteUnit = UnitsMethods_LengthUnit_Millimeter;
    params.WriteColor = true;
    params.WriteName = true;
    return params;
}

void setStepHeader(STEPControl_Writer& writer) {
    const auto model = writer.Model();
    APIHeaderSection_MakeHeader header(model);
    header.SetAuthorValue(1, new TCollection_HAsciiString("RuGong"));
    header.SetOrganizationValue(1, new TCollection_HAsciiString(brand::kStudioEn));
    const auto product = std::string(brand::kProductEn) + " " + brand::version();
    header.SetOriginatingSystem(new TCollection_HAsciiString(product.c_str()));
    header.SetAuthorisation(new TCollection_HAsciiString("Copyright (C) 2026 RuGong Studio. All rights reserved."));
    header.Apply(model);
}

Quantity_ColorRGBA xcafColor(ColorRgba color) {
    const Quantity_Color rgb(std::clamp(color.r, 0.0f, 1.0f), std::clamp(color.g, 0.0f, 1.0f),
                             std::clamp(color.b, 0.0f, 1.0f), Quantity_TOC_sRGB);
    return Quantity_ColorRGBA(rgb, std::clamp(color.a, 0.0f, 1.0f));
}

void setXcafName(const TDF_Label& label, const std::string& name) {
    if (label.IsNull()) throw std::runtime_error("Could not create XCAF label for " + name);
    TDataStd_Name::Set(label, TCollection_ExtendedString(name.c_str(), true));
}

struct XcafExportDocument : XcafExchangeDocument {
    occ::handle<XCAFDoc_ShapeTool> shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    occ::handle<XCAFDoc_ColorTool> colors = XCAFDoc_DocumentTool::ColorTool(doc->Main());
    ShapeMap writtenBodies;

    TopoDS_Shape distinctBody(TopoDS_Shape body) {
        // Only distinct definitions sharing the same shape need separate style
        // identities. Occurrences never pass through this path.
        if (writtenBodies.Contains(body)) body = BRepBuilderAPI_Copy(body).Shape();
        writtenBodies.Add(body);
        return body;
    }

    TDF_Label definition(const TopoDS_Shape& shape, const std::string& name) {
        // AddShape can turn a located body into a reference. Keep an explicit
        // simple definition so subshape labels attach to the intended product.
        const auto label = shapes->NewShape();
        shapes->SetShape(label, shape);
        setXcafName(label, name);
        return label;
    }

    void setColor(const TDF_Label& label, ColorRgba color) {
        const auto rgba = xcafColor(color);
        colors->SetColor(label, rgba, XCAFDoc_ColorGen);
        colors->SetColor(label, rgba, XCAFDoc_ColorSurf);
    }

    template<class FaceColors>
    void setFaces(const TDF_Label& label, const TopoDS_Shape& body, const FaceColors& faceColors) {
        if (faceColors.empty()) return;
        const auto product = XCAFDoc_ShapeTool::GetShape(label);
        ShapeMap faces;
        TopExp::MapShapes(body, TopAbs_FACE, faces);
        for (const auto& [index, color] : faceColors) {
            if (index < 1 || index > faces.Extent())
                throw std::invalid_argument("XCAF face color index out of range: " + std::to_string(index));
            const auto face = faces(index).IsSame(product) ? label : shapes->AddSubShape(label, faces(index));
            if (face.IsNull()) throw std::runtime_error("Cannot attach XCAF face color");
            colors->SetColor(face, xcafColor(color), XCAFDoc_ColorSurf);
        }
    }
};

struct StepExportDocument : XcafExportDocument {
    TDF_Label addPrototype(const StepExportPrototype& part) {
        if (part.bodies.empty() || part.bodyFaceColors.size() > part.bodies.size())
            throw std::invalid_argument("Invalid STEP body list for " + part.prototypeId);
        std::vector<TopoDS_Shape> bodies;
        bodies.reserve(part.bodies.size());
        for (const auto& body : part.bodies) {
            if (body.isNull() || !hasStepGeometry(body.shape()) || hasMissingSurface(body))
                throw std::invalid_argument("Missing STEP prototype geometry for " + part.prototypeId);
            bodies.push_back(distinctBody(body.shape()));
        }
        TopoDS_Shape product = bodies.front();
        if (bodies.size() > 1 || !product.Location().IsIdentity()) {
            BRep_Builder builder;
            TopoDS_Compound compound;
            builder.MakeCompound(compound);
            for (const auto& body : bodies) builder.Add(compound, body);
            product = compound;
        }
        const auto label = definition(product, part.partName.empty() ? part.prototypeId : part.partName);
        if (part.hasBaseColor) setColor(label, part.baseColor);
        for (std::size_t i = 0; i < part.bodyFaceColors.size(); ++i)
            setFaces(label, bodies[i], part.bodyFaceColors[i]);
        return label;
    }

    bool write(ExchangeOutput& output, const DESTEP_Parameters& params, const TDF_Label& root = {}) {
        shapes->UpdateAssemblies();
        STEPCAFControl_Writer writer;
        writer.SetColorMode(true);
        writer.SetNameMode(true);
        writer.SetSHUOMode(true);
        // Transferring the assembly root excludes unused catalogue definitions.
        const bool transferred = root.IsNull() ? writer.Transfer(doc, params, STEPControl_AsIs)
                                               : writer.Transfer(root, params, STEPControl_AsIs);
        if (!transferred) return false;
        setStepHeader(writer.ChangeWriter());
        auto out = output.open();
        if (writer.WriteStream(out) != IFSelect_RetDone) return false;
        output.finish(out);
        output.publish();
        return true;
    }
};

} // namespace

ErrorCode CadExchange::exportStep(
    const std::string& filePath,
    const std::vector<ImportedStepItem>& items,
    StepSchemaVersion schema,
    std::string* errorOut) {
    std::lock_guard lock(exchangeMutex);
    if (filePath.empty() || items.empty()) {
        if (errorOut) *errorOut = "Empty STEP output path or item list";
        return ErrorCode::InvalidInput;
    }
    if (!ensureParentDirectory(filePath, errorOut)) {
        return ErrorCode::IoError;
    }

    try {
        const auto stepParams = stepWriteParameters(schema);
        std::vector<std::pair<const ImportedStepItem*, BrepBody>> placedBodies;
        for (const ImportedStepItem& item : items) {
            if (item.body.isNull()) continue;
            BrepBody placed = isRigidIdentity(item.placement) ? item.body : item.body.transformed(item.placement);
            if (placed.isNull()) throw std::runtime_error("Cannot place STEP body for export");
            placedBodies.emplace_back(&item, std::move(placed));
        }
        if (placedBodies.empty()) {
            if (errorOut) *errorOut = "No non-null B-Rep bodies to export";
            return ErrorCode::InvalidInput;
        }

        StepExportDocument document;
        for (std::size_t idx = 0; idx < placedBodies.size(); ++idx) {
            const auto& src = *placedBodies[idx].first;
            const auto shape = document.distinctBody(placedBodies[idx].second.shape());
            const auto label = document.definition(shape, src.name.empty() ? "Part_" + std::to_string(idx+1) : src.name);
            if (src.hasColor) document.setColor(label, src.color);
            document.setFaces(label, shape, src.faceColors);
        }
        ExchangeOutput output(toFsPath(filePath));
        if (document.write(output, stepParams)) return ErrorCode::Ok;
        if (std::any_of(placedBodies.begin(), placedBodies.end(), [](const auto& entry) {
                return entry.first->hasColor || !entry.first->faceColors.empty();
            })) {
            if (errorOut) *errorOut = "XCAF could not write the colored STEP exchange";
            return ErrorCode::IoError;
        }

        // 2. Fallback path: STEPControl_Writer
        STEPControl_Writer plainWriter;
        for (const auto& entry : placedBodies) {
            if (plainWriter.Transfer(entry.second.shape(), STEPControl_AsIs, stepParams) != IFSelect_RetDone) {
                if (errorOut) *errorOut = "STEPControl_Writer shape transfer failed";
                return ErrorCode::IoError;
            }
        }
        setStepHeader(plainWriter);
        auto out = output.open();
        if (plainWriter.WriteStream(out) != IFSelect_RetDone) {
            if (errorOut) *errorOut = "STEPControl_Writer failed writing output file";
            return ErrorCode::IoError;
        }
        output.finish(out);
        output.publish();
        return ErrorCode::Ok;
    } catch (const std::invalid_argument& ex) {
        if (errorOut) *errorOut = ex.what();
        return ErrorCode::InvalidInput;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT STEP export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return ErrorCode::IoError;
    }
}

ErrorCode CadExchange::exportStepHierarchy(
    const std::string& filePath, const std::string& rootAssemblyName,
    const std::vector<StepExportPrototype>& prototypes,
    const std::vector<StepExportOccurrence>& occurrences,
    StepSchemaVersion schema, std::string* errorOut) {
    std::lock_guard lock(exchangeMutex);
    auto fail = [&](ErrorCode code, const std::string& message) {
        if (errorOut) *errorOut = message;
        return code;
    };
    if (filePath.empty() || prototypes.empty() || occurrences.empty())
        return fail(ErrorCode::InvalidInput, "STEP assembly requires a path, prototypes and occurrences");
    try {
        std::unordered_map<std::string, TDF_Label> definitions;
        for (const auto& part : prototypes) {
            if (part.prototypeId.empty() || !definitions.try_emplace(part.prototypeId).second)
                return fail(ErrorCode::InvalidInput, "Missing or duplicate STEP prototype ID: " + part.prototypeId);
        }

        // Parents may follow their children in the input. Walk from the synthetic
        // root first, before handing any references (especially cycles) to XCAF.
        const std::size_t root = occurrences.size();
        std::vector<std::vector<std::size_t>> children(root + 1);
        for (std::size_t i = 0; i < root; ++i) {
            const auto& occ = occurrences[i];
            const int parent = occ.parentOccurrenceIndex;
            if (parent < -1 || (parent >= 0 && (std::size_t(parent) >= root || !occurrences[parent].isSubAssembly)))
                return fail(ErrorCode::InvalidInput, "Invalid STEP parent at occurrence " + std::to_string(i));
            if (!validRigidPose(occ.localTransform))
                return fail(ErrorCode::InvalidInput, "Non-rigid STEP placement at occurrence " + std::to_string(i));
            if (!occ.isSubAssembly && !definitions.contains(occ.prototypeId))
                return fail(ErrorCode::InvalidInput, "Unknown STEP prototype: " + occ.prototypeId);
            children[parent == -1 ? root : std::size_t(parent)].push_back(i);
        }
        std::vector<std::size_t> order{root};
        order.reserve(root + 1);
        for (std::size_t k = 0; k < order.size(); ++k) {
            const auto i = order[k];
            if (i != root && occurrences[i].isSubAssembly && children[i].empty())
                return fail(ErrorCode::InvalidInput, "Empty STEP subassembly at occurrence " + std::to_string(i));
            order.insert(order.end(), children[i].begin(), children[i].end());
        }
        if (order.size() != root + 1)
            return fail(ErrorCode::InvalidInput, "Cyclic STEP occurrence hierarchy");

        const auto params = stepWriteParameters(schema);
        StepExportDocument document;
        for (const auto& part : prototypes) definitions.at(part.prototypeId) = document.addPrototype(part);
        std::vector<TDF_Label> assemblies(root + 1);
        assemblies[root] = document.shapes->NewShape();
        setXcafName(assemblies[root], rootAssemblyName.empty() ? "Assembly" : rootAssemblyName);
        for (const auto parent : order) {
            for (const auto i : children[parent]) {
                const auto& occ = occurrences[i];
                const auto name = !occ.instanceName.empty() ? occ.instanceName
                    : (occ.isSubAssembly ? "Assembly_" + std::to_string(i+1) : occ.prototypeId);
                TDF_Label target;
                if (occ.isSubAssembly) {
                    target = assemblies[i] = document.shapes->NewShape();
                    setXcafName(target, name);
                } else {
                    target = definitions.at(occ.prototypeId);
                }
                auto location = rigidLocation(occ.localTransform);
                // Preserve a distinct location key even at the origin. Otherwise
                // shape-based style lookup can conflate the reference and prototype.
                if (location.IsIdentity()) location = TopLoc_Location(new TopLoc_Datum3D());
                const auto component = document.shapes->AddComponent(assemblies[parent], target, location);
                setXcafName(component, name);
                if (occ.hasOverrideColor) document.setColor(component, occ.overrideColor);
            }
        }
        if (!ensureParentDirectory(filePath, errorOut)) return ErrorCode::IoError;
        ExchangeOutput output(toFsPath(filePath));
        if (!document.write(output, params, assemblies[root]))
            return fail(ErrorCode::IoError, "XCAF failed to write STEP hierarchy");
        return ErrorCode::Ok;
    } catch (const std::invalid_argument& ex) {
        return fail(ErrorCode::InvalidInput, ex.what());
    } catch (const Standard_Failure& ex) {
        return fail(ErrorCode::IoError, ex.GetMessageString() ? ex.GetMessageString() : "OCCT assembly export failed");
    } catch (const std::exception& ex) {
        return fail(ErrorCode::IoError, ex.what());
    }
}

Result<std::vector<ImportedStepItem>> CadExchange::importIges(const std::string& filePath) {
    std::lock_guard lock(exchangeMutex);
    try {
        if (filePath.empty() || !std::filesystem::exists(toFsPath(filePath)))
            return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::IoError, "IGES file does not exist: " + filePath);
        IGESControl_Controller::Init();
        try {
            IGESCAFControl_Reader caf;
            caf.SetColorMode(true);
            caf.SetNameMode(true);
            caf.SetLayerMode(false);
            XcafExchangeDocument document;
            if (caf.ReadFile(filePath.c_str()) == IFSelect_RetDone && caf.Transfer(document.doc)) {
                const auto shapes = XCAFDoc_DocumentTool::ShapeTool(document.doc->Main());
                const auto colors = XCAFDoc_DocumentTool::ColorTool(document.doc->Main());
                NCollection_Sequence<TDF_Label> roots;
                shapes->GetFreeShapes(roots);
                std::vector<ImportedStepItem> styled;
                std::map<std::string, bool> definitions;
                StepImportReport report;
                for (const auto& root : roots)
                    collectXcafItemsRecursive(definitions, report, colors, root, {}, {}, {}, styled, true);
                if (!styled.empty() && !report.failedDefinitions &&
                    report.importedOccurrences + report.skippedEmptyPrototypes == report.sourceOccurrences)
                    return Result<std::vector<ImportedStepItem>>::success(std::move(styled));
            }
        } catch (const Standard_Failure&) {
            // Some suppliers' presentation entities fail XCAF transfer. Retry
            // geometry in an independent reader so failed labels cannot leak in.
        }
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
        return Result<std::vector<ImportedStepItem>>::success(
            std::move(items), "IGES geometry imported using fallback reader without names or colors");
    } catch (const Standard_Failure& ex) {
        return Result<std::vector<ImportedStepItem>>::failure(
            ErrorCode::IoError,
            std::string("OCCT IGES import exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    } catch (const std::exception& ex) {
        return Result<std::vector<ImportedStepItem>>::failure(ErrorCode::IoError, ex.what());
    }
}

ErrorCode CadExchange::exportIges(
    const std::string& filePath,
    const std::vector<ImportedStepItem>& items,
    std::string* errorOut) {
    std::lock_guard lock(exchangeMutex);
    if (filePath.empty() || items.empty()) {
        if (errorOut) *errorOut = "Empty IGES output path or item list";
        return ErrorCode::InvalidInput;
    }
    if (!ensureParentDirectory(filePath, errorOut)) {
        return ErrorCode::IoError;
    }

    try {
        IGESControl_Controller::Init();
        XcafExportDocument document;
        XCAFDoc_DocumentTool::SetLengthUnit(document.doc, 1.0, UnitsMethods_LengthUnit_Millimeter);
        NCollection_Sequence<TDF_Label> labels;
        for (std::size_t i = 0; i < items.size(); ++i) {
            const auto& item = items[i];
            if (item.body.isNull() || !hasStepGeometry(item.body.shape()) || hasMissingSurface(item.body)) {
                if (errorOut) *errorOut = "Invalid IGES B-Rep at item " + std::to_string(i + 1);
                return ErrorCode::InvalidInput;
            }
            const BrepBody placed = isRigidIdentity(item.placement) ? item.body : item.body.transformed(item.placement);
            if (placed.isNull()) throw std::runtime_error("Cannot place IGES item " + std::to_string(i + 1));
            const auto shape = document.distinctBody(placed.shape());
            const auto label = document.definition(shape, item.name.empty() ? "IGES_Body_" + std::to_string(i+1) : item.name);
            if (item.hasColor) document.setColor(label, item.color);
            document.setFaces(label, shape, item.faceColors);
            labels.Append(label);
        }

        IGESCAFControl_Writer writer;
        // OCCT 8 exposes the explicit B-Rep mode constructor only on the base.
        // Configure this fresh writer locally instead of changing process-wide
        // write.iges.brep.mode. Face mode would discard the solid topology.
        static_cast<IGESControl_Writer&>(writer) = IGESControl_Writer("MM", 1);
        writer.SetColorMode(true);
        writer.SetNameMode(true);
        writer.SetLayerMode(false);
        auto& header = writer.Model()->ChangeGlobalSection();
        header.SetAuthorName(new TCollection_HAsciiString("RuGong"));
        header.SetCompanyName(new TCollection_HAsciiString(brand::kStudioEn));
        const auto product = std::string(brand::kProductEn) + " " + brand::version();
        const occ::handle<TCollection_HAsciiString> system = new TCollection_HAsciiString(product.c_str());
        header.SetSendName(system);
        header.SetSystemId(system);

        // NameMode writes both the eight-character directory label and the
        // full 406/15 Name property read by IGESCAFControl_Reader.
        if (!writer.Transfer(labels)) throw std::runtime_error("IGES XCAF transfer failed");
        const auto& process = writer.TransferProcess();
        if (writer.Model()->NbEntities() == 0 || process.IsNull() || !process->CheckList(true).IsEmpty(true))
            throw std::runtime_error("Incomplete IGES geometry transfer");
        // CAF transfer can succeed even when an individual AddShape failed.
        for (int i = 1; i <= labels.Length(); ++i) {
            const auto shape = XCAFDoc_ShapeTool::GetShape(labels.Value(i));
            const auto mapper = TransferBRep::ShapeMapper(process, shape);
            occ::handle<IGESData_IGESEntity> entity;
            if (!process->FindTypedTransient(mapper, STANDARD_TYPE(IGESData_IGESEntity), entity) ||
                entity.IsNull() || !writer.Model()->Number(entity))
                throw std::runtime_error("Cannot transfer IGES item " + std::to_string(i));
            if (!items[i-1].name.empty() && !entity->HasName())
                throw std::runtime_error("Missing IGES name for item " + std::to_string(i));
            if (items[i-1].hasColor && shape.ShapeType() == TopAbs_SOLID &&
                entity->DefColor() != IGESData_DefValue && entity->DefColor() != IGESData_DefReference)
                throw std::runtime_error("Missing IGES solid color for item " + std::to_string(i));
        }
        ExchangeOutput output(toFsPath(filePath));
        auto out = output.open();
        if (!writer.Write(out)) {
            if (errorOut) *errorOut = "Failed writing IGES output file";
            return ErrorCode::IoError;
        }
        output.finish(out);
        output.publish();
        return ErrorCode::Ok;
    } catch (const std::invalid_argument& ex) {
        if (errorOut) *errorOut = ex.what();
        return ErrorCode::InvalidInput;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT IGES export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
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
        ExchangeOutput output(toFsPath(filePath));
        auto ofs = output.open();
        BRepTools::Write(body.shape(), ofs);
        output.finish(ofs);
        output.publish();
        return ErrorCode::Ok;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT BREP export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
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
                                        const std::vector<TriangleIndices>& triangles,
                                        std::vector<std::size_t>* degenerate = nullptr) {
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
    for (std::size_t i = 0; i < triangles.size(); ++i) {
        const auto& t = triangles[i];
        const int a = nodeIndex(t[0]), b = nodeIndex(t[1]), c = nodeIndex(t[2]);
        const auto ab = inspector.nodes[b - 1].XYZ() - inspector.nodes[a - 1].XYZ();
        const auto ac = inspector.nodes[c - 1].XYZ() - inspector.nodes[a - 1].XYZ();
        if (ab.Crossed(ac).SquareModulus() > 0.0) facets.emplace_back(a, b, c);
        else if (degenerate) degenerate->push_back(i);
    }
    if (facets.empty() && degenerate) return {};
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

ExamineGeometryReport examineTriangulation(const BrepBody& body, double* signedVolume) {
    using Kind = GeometryDefectItem::DefectKind;
    ExamineGeometryReport report;
    std::vector<gp_Pnt> nodes;
    std::vector<TriangleIndices> facets;
    std::vector<int> owners;
    auto invalid = [&](int face, Vec3 where, const char* reason) {
        report.defects.push_back({Kind::InvalidTopology, SubshapeKind::Face, face, where, 0.0, reason});
        ++report.invalidShapeCount;
    };
    for (int f = 1, n = body.faceCount(); f <= n; ++f) {
        const auto& face = body.faceAt(f);
        TopLoc_Location location;
        const auto& tri = BRep_Tool::Triangulation(face, location);
        if (tri.IsNull() || !tri->HasGeometry() || tri->NbTriangles() == 0) {
            invalid(f, {}, "面缺少可检查的三角网格。");
            continue;
        }
        const int base = static_cast<int>(nodes.size());
        const auto transform = location.Transformation();
        for (int i = 1; i <= tri->NbNodes(); ++i)
            nodes.push_back(tri->Node(i).Transformed(transform));
        for (int i = 1; i <= tri->NbTriangles(); ++i) {
            int a, b, c;
            tri->Triangle(i).Get(a, b, c);
            if (std::min({a,b,c}) < 1 || std::max({a,b,c}) > tri->NbNodes()) {
                invalid(f, {}, "三角形顶点索引越界。");
                continue;
            }
            if (face.Orientation() == TopAbs_REVERSED) std::swap(b, c);
            facets.push_back({base+a-1, base+b-1, base+c-1});
            owners.push_back(f);
        }
    }

    std::vector<std::size_t> degenerate;
    occ::handle<Poly_Triangulation> mesh;
    try {
        mesh = weldMesh(nodes, facets, &degenerate);
    } catch (const std::runtime_error&) {
        invalid(0, {}, "网格顶点坐标无效，无法合并重合点。");
    }
    for (auto index : degenerate) {
        report.defects.push_back({Kind::TinySliverFace, SubshapeKind::Face, owners[index],
                                  fromGpPnt(nodes[facets[index][0]]), 0.0, "合并重合点后，三角形面积为零。"});
        ++report.tinyFaceCount;
    }

    struct EdgeUse { int count = 0, balance = 0, face = 0; };
    std::unordered_map<std::uint64_t, EdgeUse> edges;
    const int triCount = mesh.IsNull() ? 0 : mesh->NbTriangles();
    edges.reserve(2ULL * triCount);
    double volume = 0.0;
    // Subtract a common origin before accumulating triple products, especially
    // for mesh parts far from the assembly origin.
    const Vec3 origin = triCount ? fromGpPnt(mesh->Node(1)) : Vec3{};
    std::size_t skipped = 0;
    for (int i = 1; i <= triCount; ++i) {
        const auto& t = mesh->Triangle(i);
        while (skipped < degenerate.size() && degenerate[skipped] == i - 1 + skipped) ++skipped;
        const int owner = owners[i - 1 + skipped];
        const Vec3 a = fromGpPnt(mesh->Node(t.Value(1))) - origin;
        const Vec3 b = fromGpPnt(mesh->Node(t.Value(2))) - origin;
        const Vec3 c = fromGpPnt(mesh->Node(t.Value(3))) - origin;
        volume += a.dot(b.cross(c)) / 6.0;
        for (int k = 1; k <= 3; ++k) {
            const int u = t.Value(k), v = t.Value(k % 3 + 1);
            auto& use = edges[(std::uint64_t(std::min(u, v)) << 32) | std::uint32_t(std::max(u, v))];
            ++use.count;
            use.balance += u < v ? 1 : -1;
            use.face = owner;
        }
    }
    int nonManifold = 0, inconsistent = 0;
    for (const auto& [key, use] : edges) {
        if (use.count == 2 && use.balance == 0) continue;
        const Vec3 a = fromGpPnt(mesh->Node(static_cast<int>(key >> 32)));
        const Vec3 b = fromGpPnt(mesh->Node(static_cast<int>(key & 0xffffffffU)));
        const Vec3 mid = (a + b) * 0.5;
        // Polygon edges have no TopoDS_Edge index. Link to their owning face.
        if (use.count == 1) {
            ++report.openFreeEdgeCount;
            report.defects.push_back({Kind::OpenFreeEdge, SubshapeKind::Face, use.face, mid,
                                      (a-b).length(), "网格自由边仅连接一个三角形。"});
        } else if (use.count > 2) {
            ++nonManifold;
            invalid(use.face, mid, "网格非流形边连接了两个以上的三角形。");
        } else {
            ++inconsistent;
            invalid(use.face, mid, "相邻三角形的绕序不一致。");
        }
    }
    if (signedVolume) *signedVolume = volume;
    if (!triCount || !std::isfinite(volume)) invalid(0, {}, "网格无有效三角形或体积计算失败。");
    report.bRepCheckValid = report.invalidShapeCount == 0;
    report.isClosedWatertightSolid = triCount >= 4 && report.openFreeEdgeCount == 0 &&
        nonManifold == 0 && report.bRepCheckValid && std::abs(volume) > 1e-9;
    report.passedClean = report.isClosedWatertightSolid && report.defects.empty();
    std::ostringstream summary;
    summary << "网格检查" << (report.passedClean ? "通过" : "未通过")
            << "。有效三角形 " << triCount << " 个，退化三角形 " << report.tinyFaceCount
            << " 个，自由边 " << report.openFreeEdgeCount << " 条，非流形边 " << nonManifold
            << " 条，绕序异常 " << inconsistent << " 条。"
            << (report.isClosedWatertightSolid ? "闭合水密，有向体积 " : "未确认为闭合水密实体。");
    if (report.isClosedWatertightSolid) summary << volume << " mm³。";
    report.summaryReportZh = summary.str();
    return report;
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

BrepBody meshBody(const std::vector<gp_Pnt>& vertices, const std::vector<TriangleIndices>& triangles,
                  int maxPlanarTriangles = kMaxPlanarMeshTriangles) {
    auto mesh = weldMesh(vertices, triangles);
    if (mesh->NbTriangles() <= maxPlanarTriangles) {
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

void triangulateObjFace(const std::vector<gp_Pnt>& vertices, std::vector<int>& face,
                        std::vector<TriangleIndices>& triangles) {
    if (face.size() == 3) {
        triangles.push_back({face[0], face[1], face[2]});
        return;
    }
    auto same = [&](int a, int b) { return vertices[a].IsEqual(vertices[b], kMeshWeldTolerance); };
    face.erase(std::unique(face.begin(), face.end(), same), face.end());
    if (face.size() > 1 && same(face.front(), face.back())) face.pop_back();
    const auto n = face.size();
    if (n < 3) throw std::runtime_error("Degenerate OBJ polygon");

    // The largest principal moment of a point cloud is normal to its
    // least-squares plane. Recenter and scale before fitting translated parts.
    const auto origin = fromGpPnt(vertices[face.front()]);
    double scale = 0;
    for (int i : face) scale = std::max(scale, (fromGpPnt(vertices[i]) - origin).length());
    if (!std::isfinite(scale) || scale <= 0) throw std::runtime_error("Invalid OBJ polygon extent");
    auto local = [&](int i) { return gpPoint((fromGpPnt(vertices[i]) - origin) / scale); };
    GProp_PGProps cloud;
    for (int i : face) cloud.AddPoint(local(i));
    const auto principal = cloud.PrincipalProperties();
    double x, y, z;
    principal.Moments(x, y, z);
    const auto& normal = x >= y && x >= z ? principal.FirstAxisOfInertia()
                       : y >= z ? principal.SecondAxisOfInertia() : principal.ThirdAxisOfInertia();
    const gp_Pln plane(cloud.CentreOfMass(), gp_Dir(normal));
    std::vector<Vec2> uv(n);
    for (std::size_t i = 0; i < n; ++i)
        ElSLib::Parameters(plane, local(face[i]), uv[i].x, uv[i].y);

    constexpr double tol = 64 * std::numeric_limits<double>::epsilon();
    double twiceArea = 0.0;
    for (std::size_t i = 0; i < n; ++i) twiceArea += uv[i].cross(uv[(i+1)%n]);
    if (!std::isfinite(twiceArea) || std::abs(twiceArea) <= tol)
        throw std::runtime_error("OBJ polygon has no projected area");
    const double winding = std::copysign(1.0, twiceArea);
    auto turn = [&](std::size_t a, std::size_t b, std::size_t c) {
        return winding * (uv[b] - uv[a]).cross(uv[c] - uv[a]);
    };

    // Reject crossings before clipping. A self-intersecting path has no unique
    // interior and can admit apparently convex ears on overlapping lobes.
    auto straddles = [&](std::size_t a, std::size_t b, std::size_t c, std::size_t d) {
        const double s = turn(a,b,c), t = turn(a,b,d);
        if ((s > tol && t < -tol) || (s < -tol && t > tol)) return true;
        return (std::abs(s) <= tol && (uv[c]-uv[a]).dot(uv[c]-uv[b]) <= tol) ||
               (std::abs(t) <= tol && (uv[d]-uv[a]).dot(uv[d]-uv[b]) <= tol);
    };
    for (std::size_t a = 0; a < n; ++a) {
        const auto b = (a+1)%n;
        for (std::size_t c = a+2; c < n; ++c) {
            const auto d = (c+1)%n;
            if (d != a && straddles(a,b,c,d) && straddles(c,d,a,b))
                throw std::runtime_error("Self-intersecting OBJ polygon");
        }
    }

    std::vector<std::size_t> next(n);
    std::iota(next.begin(), next.end(), std::size_t{1});
    next.back() = 0;
    std::size_t a = 0, remaining = n, rejected = 0;
    while (remaining >= 3) {
        const auto b = next[a], c = next[b];
        bool ear = turn(a,b,c) > tol;
        // Include points ON the diagonal to retain collinear boundary vertices.
        for (auto p = next[c]; ear && p != a; p = next[p])
            if (turn(a,b,p) >= -tol && turn(b,c,p) >= -tol && turn(c,a,p) >= -tol) ear = false;
        if (!ear) {
            if (++rejected >= remaining) throw std::runtime_error("Cannot triangulate OBJ polygon without overlap");
            a = b;
            continue;
        }
        triangles.push_back({face[a], face[b], face[c]});
        next[a] = c;
        rejected = 0;
        --remaining;
    }
}
} // namespace

MeshImportResult CadExchange::importStl(const std::string& filePath) {
    return importStl(filePath, kMaxPlanarMeshTriangles);
}

MeshImportResult CadExchange::importStl(const std::string& filePath, int maxPlanarTriangles) {
    std::lock_guard lock(exchangeMutex);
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
        items.push_back({exchangeStem(filePath), meshBody(vertices, triangles, maxPlanarTriangles)});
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
        GroupKey key{exchangeStem(filePath), {}, {}};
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
                triangulateObjFace(vertices, face, groups[it->second].triangles);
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
        TopoDS_Compound targetShape, toMesh;
        BRep_Builder builder;
        builder.MakeCompound(targetShape);
        builder.MakeCompound(toMesh);
        for (const auto& body : bodies) {
            if (body.isNull()) continue;
            builder.Add(targetShape, body.shape());
            if (!body.isTriangulationOnlyMesh()) {
                builder.Add(toMesh, body.shape());
                continue;
            }
            // Meshing a surface-less face can discard its only representation.
            for (TopExp_Explorer f(body.shape(), TopAbs_FACE); f.More(); f.Next()) {
                TopLoc_Location location;
                if (!BRep_Tool::Surface(TopoDS::Face(f.Current()), location).IsNull())
                    builder.Add(toMesh, f.Current());
            }
        }
        if (!TopExp_Explorer(targetShape, TopAbs_FACE).More()) {
            if (errorOut) *errorOut = "No valid shapes provided for STL export";
            return ErrorCode::InvalidInput;
        }
        if (toMesh.NbChildren()) {
            BRepMesh_IncrementalMesh mesher(toMesh, std::max(1e-3, linearDeflectionMm), false, 0.20, false);
            if (!mesher.IsDone()) throw std::runtime_error("STL triangulation failed");
        }
        for (TopExp_Explorer f(targetShape, TopAbs_FACE); f.More(); f.Next()) {
            TopLoc_Location location;
            const auto& triangles = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), location);
            if (triangles.IsNull() || triangles->NbTriangles() == 0)
                throw std::runtime_error("STL face has no triangles");
        }

        StlAPI_Writer stlWriter;
        stlWriter.ASCIIMode() = !binaryMode;
        ExchangeOutput output(toFsPath(filePath));
        auto out = output.open();
        if (!stlWriter.Write(targetShape, out)) {
            if (errorOut) *errorOut = "StlAPI_Writer failed to write STL file";
            return ErrorCode::IoError;
        }
        output.finish(out);
        output.publish();
        return ErrorCode::Ok;
    } catch (const Standard_Failure& ex) {
        if (errorOut) {
            *errorOut = std::string("OCCT STL export exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : "");
        }
        return ErrorCode::IoError;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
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

        auto extension = objPath.extension().u8string();
        for (auto& c : extension) c = static_cast<char8_t>(std::tolower(static_cast<unsigned char>(c)));
        if (extension == u8".mtl") {
            if (errorOut) *errorOut = "OBJ and material paths must be distinct";
            return ErrorCode::InvalidInput;
        }
        ExchangeOutput obj(objPath), mtl(mtlPath);
        auto objOut = obj.open();
        auto mtlOut = mtl.open();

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
            if (placed.isNull()) throw std::runtime_error("Cannot place OBJ body for export");
            const RenderMesh mesh = Tessellator::tessellate(placed, tessOpts);
            if (mesh.vertices.empty() || mesh.indices.size() < 3) {
                if (placed.faceCount()) throw std::runtime_error("OBJ triangulation failed");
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

        obj.finish(objOut);
        mtl.finish(mtlOut);
        obj.publishWithMaterials(mtl);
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

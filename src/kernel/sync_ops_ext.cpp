#include "ugnx/kernel/sync_ops.h"
#include "ugnx/kernel/modeling_ops.h"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
#include <stdexcept>

namespace ugnx {
namespace {

using BodyResult = Result<BrepBody>;
using Kind = AnalyticSurfaceKind;
using Face = FaceInspectionInfo;
using ShapeList = NCollection_List<TopoDS_Shape>;
using ShapeMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using Neighbors = NCollection_IndexedDataMap<TopoDS_Shape, ShapeList, TopTools_ShapeMapHasher>;
constexpr double pi = std::numbers::pi;
constexpr double linearTol = 1e-6;
constexpr double angleTol = 1e-8;

// Keep OCCT failures inside the public Result API, including failures from adaptors.
struct EditFailure : std::runtime_error {
    ErrorCode code;
    EditFailure(ErrorCode c, const std::string& message) : std::runtime_error(message), code(c) {}
};

void require(bool condition, const char* message, ErrorCode code = ErrorCode::InvalidInput) {
    if (!condition) throw EditFailure(code, message);
}

template<class Edit>
BodyResult edit(Edit&& operation) {
    try {
        return BodyResult::success(operation());
    } catch (const EditFailure& e) {
        return BodyResult::failure(e.code, e.what());
    } catch (const Standard_Failure& e) {
        return BodyResult::failure(ErrorCode::DegenerateGeometry,
                                   e.GetMessageString() ? e.GetMessageString() : "OCCT edit failed");
    } catch (const std::exception& e) {
        return BodyResult::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

BrepBody take(BodyResult result) {
    if (!result.ok()) throw EditFailure(result.code, result.message);
    return std::move(*result.value);
}

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

Vec3 unit(const Vec3& v) {
    const double length = v.length();
    require(std::isfinite(length) && length > Precision::Angular(), "Direction must be finite and nonzero");
    return v / length;
}

gp_Pnt point(const Vec3& p) { return {p.x, p.y, p.z}; }
gp_Vec vector(const Vec3& v) { return {v.x, v.y, v.z}; }
Vec3 radial(const Vec3& v, const Vec3& axis) { return v - axis * axis.dot(v); }

double volume(const TopoDS_Shape& shape) {
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props, true);
    return props.Mass();
}

BrepBody unify(const TopoDS_Shape& shape, double tolerance = Precision::Confusion(),
               bool concat = false) {
    ShapeUpgrade_UnifySameDomain merge(shape, true, true, concat);
    merge.SetLinearTolerance(tolerance);
    merge.Build();
    BrepBody result(merge.Shape());
    require(result.isValidSolid(), "Edit did not produce a valid solid", ErrorCode::InvalidOutput);
    return result;
}

std::vector<int> selection(const BrepBody& body, const std::vector<int>& indices) {
    require(body.solidCount() > 0 && !indices.empty(), "Select one or more faces on a solid");
    std::vector<int> unique;
    const int count = body.faceCount();
    for (int index : indices) {
        require(index > 0 && index <= count, "Face index is outside the input body");
        if (std::find(unique.begin(), unique.end(), index) == unique.end()) unique.push_back(index);
    }
    return unique;
}

bool coaxial(const CoordinateSystem& a, const CoordinateSystem& b, double tol = linearTol) {
    return a.zAxis.cross(b.zAxis).length() <= angleTol &&
           radial(a.origin - b.origin, b.zAxis).length() <= tol;
}

bool axial(Kind kind) {
    return kind == Kind::Cylinder || kind == Kind::Cone || kind == Kind::Torus;
}

Vec3 direction(const Face& f) { return axial(f.kind) ? f.localFrame.zAxis : f.outwardNormal; }

bool externalRoundFace(const TopoDS_Face& face) {
    BRepAdaptor_Surface surface(face);
    bool direct = true;
    switch (surface.GetType()) {
    case GeomAbs_Cylinder: {
        // A full cylinder's centroid is on its axis. Evaluate point and normal
        // at the same interior UV, trying off-center samples for trimmed faces.
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        const auto axis = surface.Cylinder().Axis();
        const gp_Vec z(axis.Direction());
        for (double fv : {0.5, 0.25, 0.75, 0.125, 0.875}) {
            for (double fu : {0.5, 0.25, 0.75, 0.125, 0.875}) {
                const double u = std::lerp(u0, u1, fu), v = std::lerp(v0, v1, fv);
                if (BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), Precision::PConfusion()).State() != TopAbs_IN)
                    continue;
                gp_Pnt p;
                gp_Vec du, dv;
                surface.D1(u, v, p, du, dv);
                gp_Vec n = du.Crossed(dv).Normalized();
                if (face.Orientation() == TopAbs_REVERSED) n.Reverse();
                const gp_Vec delta(axis.Location(), p);
                const double side = (delta - z * delta.Dot(z)).Dot(n);
                if (std::abs(side) > Precision::Confusion()) return side > 0;
            }
        }
        throw EditFailure(ErrorCode::DegenerateGeometry, "无法在圆柱面的有效区域内确定内外方向");
    }
    case GeomAbs_Cone: direct = surface.Cone().Direct(); break;
    case GeomAbs_Sphere: direct = surface.Sphere().Direct(); break;
    case GeomAbs_Torus: direct = surface.Torus().Direct(); break;
    default: throw EditFailure(ErrorCode::InvalidInput, "Face has no analytic radial direction");
    }
    return direct != (face.Orientation() == TopAbs_REVERSED);
}

gp_Trsf transform(const RigidTransform& xf) {
    require(finite(xf.trans), "Transform translation must be finite");
    const Vec3 x = xf.applyVector({1, 0, 0}), y = xf.applyVector({0, 1, 0});
    const Vec3 z = xf.applyVector({0, 0, 1});
    require(std::abs(x.lengthSq() - 1) <= angleTol && std::abs(y.lengthSq() - 1) <= angleTol &&
            std::abs(x.dot(y)) <= angleTol && (x.cross(y) - z).length() <= angleTol,
            "Paste transform must be a rigid rotation and translation");
    gp_Trsf t;
    t.SetValues(x.x, y.x, z.x, xf.trans.x, x.y, y.y, z.y, xf.trans.y, x.z, y.z, z.z, xf.trans.z);
    return t;
}

RigidTransform align(const Vec3& from, Vec3 to, const Vec3& pivot, bool unoriented = true) {
    double dot = std::clamp(from.dot(to), -1.0, 1.0);
    if (unoriented && dot < 0) { to = -to; dot = -dot; }
    Vec3 axis = from.cross(to);
    double angle = std::atan2(axis.length(), dot);
    if (angle <= angleTol) return {};
    if (axis.length() <= angleTol) axis = from.cross(std::abs(from.x) < 0.8 ? Vec3{1,0,0} : Vec3{0,1,0});
    return RigidTransform::axisAngle(pivot, unit(axis), angle);
}

std::vector<int> featureFaces(const BrepBody& body, const std::vector<int>& raw) {
    auto selected = selection(body, raw);
    const Face seed = body.inspectFace(selected.front());
    if (selected.size() != 1 || seed.kind != Kind::Cylinder) return selected;
    const bool external = externalRoundFace(body.faceAt(selected.front()));

    ShapeMap faces;
    Neighbors incident;
    TopExp::MapShapes(body.shape(), TopAbs_FACE, faces);
    TopExp::MapShapesAndUniqueAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, incident);
    for (size_t next = 0; next < selected.size(); ++next) {
        for (int edgeIndex : body.faceBoundaryEdges(selected[next])) {
            const auto& edge = body.edgeAt(edgeIndex);
            for (const auto& neighbor : incident.FindFromKey(edge)) {
                const int id = faces.FindIndex(neighbor);
                if (std::find(selected.begin(), selected.end(), id) != selected.end()) continue;
                const Face f = body.inspectFace(id);
                if (axial(f.kind) && coaxial(seed.localFrame, f.localFrame) &&
                    externalRoundFace(TopoDS::Face(neighbor)) == external) {
                    selected.push_back(id); // Split walls, countersinks and counterbores.
                    continue;
                }
                if (f.kind != Kind::Plane || f.outwardNormal.cross(seed.localFrame.zAxis).length() > angleTol) continue;
                // A cap or annular shoulder has a circular *outer* rim on this axis.
                // A plate with a circular inner wire is the host and must stay fixed.
                const auto rim = BRepTools::OuterWire(body.faceAt(id));
                if (rim.IsNull()) continue;
                ShapeMap outerEdges;
                TopExp::MapShapes(rim, TopAbs_EDGE, outerEdges);
                double outerRadius = 0;
                bool circular = true;
                for (int e : body.faceBoundaryEdges(id)) {
                    const auto c = body.inspectEdge(e);
                    if (c.kind != AnalyticCurveKind::Circle ||
                        c.axisDir.cross(seed.localFrame.zAxis).length() > angleTol ||
                        radial(c.centerPt - seed.localFrame.origin, seed.localFrame.zAxis).length() > linearTol) {
                        circular = false;
                        break;
                    }
                    if (outerEdges.Contains(body.edgeAt(e))) outerRadius = c.radius;
                }
                if (!circular || f.areaMm2 >= 4 * pi * outerRadius * outerRadius) continue;
                if (!outerEdges.Contains(edge)) {
                    if (external) continue; // Annular base of a boss on a round plate.
                    // Enter an annular counterbore seat only if its outer rim
                    // actually leads to another coaxial wall of the same cavity.
                    bool continues = false;
                    for (const auto& outer : outerEdges) {
                        for (const auto& wall : incident.FindFromKey(outer)) {
                            const Face other = body.inspectFace(faces.FindIndex(wall));
                            if (axial(other.kind) && coaxial(other.localFrame, seed.localFrame) &&
                                !externalRoundFace(TopoDS::Face(wall))) continues = true;
                        }
                    }
                    if (!continues) continue;
                }
                selected.push_back(id);
            }
        }
    }
    return selected;
}

struct FeatureDelta {
    BrepBody tool;
    BrepBody healedBase;
    BooleanMode mode;
};

FeatureDelta extractFeatureDeltaFromFaces(const BrepBody& body, const std::vector<int>& rawFaceIndices) {
    const auto faces = featureFaces(body, rawFaceIndices);
    auto base = take(SyncModelingOps::deleteFacesAndHeal(body, faces));
    const double initial = volume(body.shape());
    const double change = volume(base.shape()) - initial;
    const double noise = std::max(1e-12, 64 * std::numeric_limits<double>::epsilon() * std::abs(initial));
    require(std::abs(change) > noise, "Defeaturing did not isolate a material volume", ErrorCode::BooleanFailed);
    const bool hole = change > 0;
    auto tool = take(ModelingOps::booleanOp(hole ? base : body, hole ? body : base, BooleanMode::Subtract));
    require(tool.isValidSolid() && std::abs(volume(tool.shape()) - std::abs(change)) <=
            std::max(noise * 16, std::abs(change) * 1e-5),
            "Selection must isolate a depression or a protrusion", ErrorCode::BooleanFailed);
    // Defeaturing may complete with a warning after removing only part of
    // a selection. Every requested patch must bound the extracted material.
    ShapeMap boundary;
    TopExp::MapShapes(tool.shape(), TopAbs_FACE, boundary);
    for (int id : faces) {
        const auto& face = body.faceAt(id);
        if (boundary.Contains(face)) continue;
        auto overlap = take(ModelingOps::booleanOp(BrepBody(face), tool, BooleanMode::Intersect));
        GProp_GProps props;
        BRepGProp::SurfaceProperties(overlap.shape(), props);
        const double area = body.inspectFace(id).areaMm2;
        require(area > 0 && std::abs(props.Mass() - area) <= linearTol * std::max(1.0, area),
                "A selected face was only partially defeatured", ErrorCode::BooleanFailed);
    }
    return {std::move(tool), std::move(base), hole ? BooleanMode::Subtract : BooleanMode::Unite};
}

BrepBody place(const BrepBody& host, const FeatureDelta& feature, const gp_Trsf& xf) {
    BRepBuilderAPI_Transform copy(feature.tool.shape(), xf, true);
    require(copy.IsDone(), "Could not transform feature", ErrorCode::BooleanFailed);
    auto next = take(ModelingOps::booleanOp(host, BrepBody(copy.Shape()), feature.mode));
    require(next.isValidSolid() && next.solidCount() == host.solidCount(),
            "Placement does not preserve the host solid", ErrorCode::BooleanFailed);
    if (feature.mode == BooleanMode::Subtract && std::abs(volume(next.shape()) - volume(host.shape())) <= 1e-9) {
        BRepExtrema_DistShapeShape contact(host.shape(), copy.Shape());
        require(contact.IsDone() && contact.Value() <= linearTol, "Placed depression misses the host",
                ErrorCode::BooleanFailed);
    }
    return next;
}

BrepBody pattern(const BrepBody& body, const std::vector<int>& faces, const PatternParams& params) {
    const auto placements = ModelingOps::computePatternTransforms(params);
    if (placements.size() == 1) { selection(body, faces); return body; }
    auto feature = extractFeatureDeltaFromFaces(body, faces);
    BrepBody current = body;
    for (size_t i = 1; i < placements.size(); ++i) current = place(current, feature, transform(placements[i]));
    return unify(current.shape());
}

} // namespace

BodyResult SyncModelingOps::copyPasteFaces(const BrepBody& body, const std::vector<int>& faces,
                                          const RigidTransform& pasteTransform) {
    return edit([&] {
        auto xf = transform(pasteTransform);
        return unify(place(body, extractFeatureDeltaFromFaces(body, faces), xf).shape());
    });
}

BodyResult SyncModelingOps::mirrorFaces(const BrepBody& body, const std::vector<int>& faces,
                                       const CoordinateSystem& mirrorPlane) {
    return edit([&] {
        require(finite(mirrorPlane.origin), "Mirror plane origin must be finite");
        gp_Trsf mirror;
        mirror.SetMirror(gp_Ax2(point(mirrorPlane.origin), gp_Dir(vector(unit(mirrorPlane.zAxis)))));
        return unify(place(body, extractFeatureDeltaFromFaces(body, faces), mirror).shape());
    });
}

BodyResult SyncModelingOps::patternFacesLinear(const BrepBody& body, const std::vector<int>& faces,
                                             const Vec3& dir1, int count1, double pitch1Mm,
                                             const Vec3& dir2, int count2, double pitch2Mm) {
    return edit([&] {
        require(count1 >= 1 && count2 >= 1 && std::isfinite(pitch1Mm) && std::isfinite(pitch2Mm),
                "Pattern counts must be positive and pitches finite");
        require((count1 == 1 || std::abs(pitch1Mm) > linearTol) &&
                (count2 == 1 || std::abs(pitch2Mm) > linearTol), "Repeated placements need a nonzero pitch");
        PatternParams p;
        p.dir1 = count1 == 1 ? Vec3{1,0,0} : unit(dir1);
        p.dir2 = count2 == 1 ? Vec3{0,1,0} : unit(dir2);
        p.count1 = count1; p.pitch1Mm = pitch1Mm;
        p.count2 = count2; p.pitch2Mm = pitch2Mm;
        return pattern(body, faces, p);
    });
}

BodyResult SyncModelingOps::patternFacesCircular(const BrepBody& body, const std::vector<int>& faces,
                                               const Vec3& origin, const Vec3& axis, int count, double span) {
    return edit([&] {
        require(count >= 1 && finite(origin) && std::isfinite(span) && std::abs(span) <= 360 &&
                (count == 1 || span != 0), "Invalid circular pattern count, origin or span");
        PatternParams p;
        p.type = PatternParams::Type::Circular;
        p.axisOrigin = origin; p.axisDir = unit(axis);
        p.circularCount = count; p.spanAngleDeg = span;
        return pattern(body, faces, p);
    });
}

namespace {

// Map an original face by identity first. For a trimmed descendant, compare
// its supporting geometry in world coordinates before using proximity to rank it.
int matchingFace(const BrepBody& body, const Face& original, const RigidTransform& xf = {}) {
    const Vec3 center = xf.applyPoint(original.centroid);
    auto frame = original.localFrame;
    frame.origin = xf.applyPoint(frame.origin);
    frame.zAxis = xf.applyVector(frame.zAxis);
    int best = 0;
    double distance = std::numeric_limits<double>::infinity();
    for (int i = 1; i <= body.faceCount(); ++i) {
        const Face f = body.inspectFace(i);
        if (f.kind != original.kind) continue;
        if (f.kind == Kind::Plane) {
            if (f.outwardNormal.dot(frame.zAxis) < 0 || f.outwardNormal.cross(frame.zAxis).length() > angleTol ||
                std::abs((f.centroid - center).dot(frame.zAxis)) > linearTol) continue;
        } else if (axial(f.kind)) {
            if (!coaxial(frame, f.localFrame) || std::abs(original.radius - f.radius) > linearTol ||
                std::abs(original.semiAngleRad - f.semiAngleRad) > angleTol) continue;
            if (f.kind == Kind::Torus && (frame.origin - f.localFrame.origin).length() > linearTol) continue;
        } else if (f.kind == Kind::Sphere) {
            if ((frame.origin - f.localFrame.origin).length() > linearTol ||
                std::abs(f.radius - original.radius) > linearTol) continue;
        } else if ((f.centroid - center).length() > linearTol ||
                   std::abs(f.areaMm2 - original.areaMm2) > linearTol * std::max(1.0, std::sqrt(original.areaMm2))) {
            continue;
        }
        double d = (center - f.centroid).length();
        if (d < distance) { best = i; distance = d; }
    }
    return best;
}

int rebind(const BrepBody& original, int index, const BrepBody& current) {
    for (int i = 1; i <= current.faceCount(); ++i)
        if (original.faceAt(index).IsSame(current.faceAt(i))) return i;
    int id = matchingFace(current, original.inspectFace(index));
    require(id > 0, "A selected face no longer exists after a preceding edit", ErrorCode::InvalidOutput);
    // Avoid rebinding a deleted face to a remote patch on the same support.
    BRepExtrema_DistShapeShape distance(original.faceAt(index), current.faceAt(id));
    require(distance.IsDone() && distance.Value() <= linearTol, "Selected face lost its trimmed domain",
            ErrorCode::InvalidOutput);
    return id;
}

void appendDescendants(BRepAlgoAPI_BuilderAlgo& op, const TopoDS_Shape& source, ShapeMap& descendants) {
    if (!op.IsDeleted(source)) descendants.Add(source);
    for (const auto& shape : op.Modified(source)) descendants.Add(shape);
}

bool touches(const TopoDS_Shape& solid, const ShapeMap& faces) {
    for (TopExp_Explorer e(solid, TopAbs_FACE); e.More(); e.Next())
        if (faces.Contains(e.Current())) return true;
    return false;
}

// Split just the band swept by the selected wall. The two end caps label
// material and air even when the body centroid lies in a hole or outside a flange.
TopoDS_Shape splitBand(const TopoDS_Shape& band, const ShapeMap& inner, const ShapeMap& outer,
                       const TopoDS_Shape& tool) {
    ShapeList args, tools;
    args.Append(band);
    tools.Append(tool);
    BRepAlgoAPI_Splitter split;
    split.SetArguments(args);
    split.SetTools(tools);
    split.SetNonDestructive(true);
    split.Build();
    require(split.IsDone(), "Replacement surface could not split the wall extension", ErrorCode::BooleanFailed);
    ShapeMap inside, outside;
    for (const auto& f : inner) appendDescendants(split, f, inside);
    for (const auto& f : outer) appendDescendants(split, f, outside);
    BRep_Builder builder;
    TopoDS_Compound retained;
    builder.MakeCompound(retained);
    int kept = 0, discarded = 0;
    for (TopExp_Explorer s(split.Shape(), TopAbs_SOLID); s.More(); s.Next()) {
        const bool low = touches(s.Current(), inside), high = touches(s.Current(), outside);
        require(low != high, "Replacement must cut across the selected wall once and span its boundary",
                ErrorCode::DegenerateGeometry);
        if (low) { builder.Add(retained, s.Current()); ++kept; }
        else ++discarded;
    }
    require(kept && discarded, "Replacement surface missed the selected wall", ErrorCode::BooleanFailed);
    return retained;
}

struct OffsetWall {
    BrepBody body;
    ShapeMap caps;
};

OffsetWall offsetWalls(const BrepBody& body, const std::vector<int>& ids, const std::vector<double>& distances,
                       GeomAbs_JoinType join = GeomAbs_Intersection) {
    BRepOffset_MakeOffset offset;
    offset.Initialize(body.shape(), 0, Precision::Confusion(), BRepOffset_Skin, false, false,
                      join, false, true);
    for (size_t k = 0; k < ids.size(); ++k) offset.SetOffsetOnFace(body.faceAt(ids[k]), distances[k]);
    offset.MakeOffsetShape();
    require(offset.IsDone(), "Could not intersect the extended adjacent walls", ErrorCode::BooleanFailed);
    OffsetWall wall{BrepBody(offset.Shape()), {}};
    require(wall.body.isValidSolid() && wall.body.solidCount() == body.solidCount(),
            "Wall offset did not preserve the solid", ErrorCode::BooleanFailed);
    ShapeMap live;
    TopExp::MapShapes(wall.body.shape(), TopAbs_FACE, live);
    for (size_t k = 0; k < ids.size(); ++k) {
        const auto& face = body.faceAt(ids[k]);
        ShapeList images;
        offset.OffsetFacesFromShapes().LastImage(face, images);
        bool found = false;
        auto record = [&](const TopoDS_Shape& image) {
            if (!image.IsSame(face) && live.Contains(image)) {
                wall.caps.Add(image);
                found = true;
            }
        };
        for (const auto& image : images) record(image);
        for (const auto& image : offset.Generated(face)) record(image);
        for (const auto& image : offset.Modified(face)) record(image);
        // Some offset builders return the pre-trim surface in their history.
        Face f = body.inspectFace(ids[k]);
        if (f.kind == Kind::Plane) {
            int cap = matchingFace(wall.body, f, RigidTransform::translation(f.outwardNormal * distances[k]));
            require(cap && !live.Contains(face), "平面偏置未达到请求的距离", ErrorCode::InvalidOutput);
            record(wall.body.faceAt(cap));
        } else if (f.kind == Kind::Cylinder || f.kind == Kind::Sphere || f.kind == Kind::Torus) {
            f.radius += externalRoundFace(face) ? distances[k] : -distances[k];
            const int cap = matchingFace(wall.body, f);
            require(cap && !live.Contains(face), "曲面偏置未达到请求的半径", ErrorCode::InvalidOutput);
            record(wall.body.faceAt(cap));
        }
        require(found, "部分选定面未完成偏置，已取消本次操作", ErrorCode::InvalidOutput);
    }
    return wall;
}

TopoDS_Shape difference(const TopoDS_Shape& a, const TopoDS_Shape& b,
                        ShapeMap* low = nullptr, ShapeMap* high = nullptr) {
    BRepAlgoAPI_Cut cut;
    ShapeList args, tools;
    args.Append(a); tools.Append(b);
    cut.SetArguments(args); cut.SetTools(tools); cut.SetNonDestructive(true);
    cut.Build();
    require(cut.IsDone(), "Could not isolate the swept material", ErrorCode::BooleanFailed);
    for (auto* caps : {low, high}) {
        if (!caps) continue;
        ShapeMap mapped;
        for (const auto& f : *caps) appendDescendants(cut, f, mapped);
        *caps = std::move(mapped);
    }
    return cut.Shape();
}

struct WallLimit {
    TopoDS_Shape cutter;
    double below;
    double above;
};

WallLimit wallLimit(const BrepBody& body, int id, const BrepBody& replacement) {
    const Face wall = body.inspectFace(id);
    const Vec3 n = wall.outwardNormal;
    BoundingBox3D box = replacement.boundingBox();
    TopoDS_Shape cutter = replacement.shape();
    bool plane = replacement.faceCount() == 1 && replacement.inspectFace(1).kind == Kind::Plane;
    Vec3 ref{}, normal{};
    double cosine = 1;
    if (plane) {
        const Face f = replacement.inspectFace(1);
        normal = f.outwardNormal;
        cosine = normal.dot(n);
        require(std::abs(cosine) > angleTol || wall.kind != Kind::Plane,
                "Replacement plane is edge-on to the selected wall");
        ref = f.centroid;
        const Vec3 projection = wall.centroid - normal * (wall.centroid - ref).dot(normal);
        box = BrepBody(body.faceAt(id)).boundingBox();
        const double span = std::max(1.0, 2 * box.diagonal() /
                                     (std::abs(cosine) > angleTol ? std::abs(cosine) : 1.0));
        cutter = BRepBuilderAPI_MakeFace(gp_Pln(point(projection), gp_Dir(vector(normal))),
                                         -span, span, -span, span).Face();
    }
    require(box.valid(), "Replacement has no finite bounds");
    double lo = 0, hi = 0;
    for (int k = 0; k < 8; ++k) {
        Vec3 p{k & 1 ? box.maxPt.x : box.minPt.x, k & 2 ? box.maxPt.y : box.minPt.y,
               k & 4 ? box.maxPt.z : box.minPt.z};
        double d = plane && std::abs(cosine) > angleTol ? (ref - p).dot(normal) / cosine :
                                                         (p - wall.centroid).dot(n);
        lo = std::min(lo, d);
        hi = std::max(hi, d);
    }
    const double pad = std::max(16 * linearTol, std::max(-lo, hi) * 0.02);
    return {cutter, -lo + pad, hi + pad};
}

BrepBody splitExtendedWalls(const BrepBody& body, const std::vector<int>& ids,
                            const std::vector<double>& below, const std::vector<double>& above,
                            const TopoDS_Shape& cutter) {
    auto inner = offsetWalls(body, ids, below);
    auto outer = offsetWalls(body, ids, above);
    auto band = difference(outer.body.shape(), inner.body.shape(), &inner.caps, &outer.caps);
    auto material = splitBand(band, inner.caps, outer.caps, cutter);
    auto result = take(ModelingOps::booleanOp(inner.body, BrepBody(material), BooleanMode::Unite));
    require(result.solidCount() == body.solidCount(), "Replacement disconnected or consumed the host",
            ErrorCode::InvalidOutput);
    return unify(result.shape());
}

BrepBody replaceWall(const BrepBody& body, int id, const BrepBody& replacement) {
    const Face f = body.inspectFace(id);
    if (replacement.faceCount() == 1) {
        const Face ref = replacement.inspectFace(1);
        if (ref.kind == Kind::Plane && f.kind == Kind::Plane && ref.outwardNormal.cross(f.outwardNormal).length() <= angleTol &&
            std::abs((ref.centroid - f.centroid).dot(f.outwardNormal)) <= linearTol) return body;
        if ((ref.kind == Kind::Sphere && f.kind == Kind::Sphere &&
             (ref.localFrame.origin - f.localFrame.origin).length() <= linearTol) ||
            (ref.kind == Kind::Cylinder && f.kind == Kind::Cylinder && coaxial(ref.localFrame, f.localFrame))) {
            auto resized = SyncModelingOps::driveRadialDimension(body, id, ref.radius, false);
            // A rolling blend can translate the cylinder axis. Accept only the
            // supplied geometric support when using a radial edit for replacement.
            Face desired = f;
            desired.radius = ref.radius;
            if (resized.ok() && matchingFace(*resized.value, desired)) return std::move(*resized.value);
        }
    }
    auto limit = wallLimit(body, id, replacement);
    auto extended = edit([&] {
        return splitExtendedWalls(body, {id}, {-limit.below}, {limit.above}, limit.cutter);
    });
    if (extended.ok() || f.kind != Kind::Plane) return take(std::move(extended));

    // An intersecting offset can collapse a short adjacent face. For a planar
    // footprint, split its exact two-sided prism and apply only the difference.
    const gp_Vec inward = vector(-f.outwardNormal * limit.below);
    BRepPrimAPI_MakePrism old(body.faceAt(id), inward, true);
    BRepPrimAPI_MakePrism column(old.LastShape(), vector(f.outwardNormal * (limit.below + limit.above)), true);
    ShapeMap low, high;
    low.Add(column.FirstShape());
    high.Add(column.LastShape());
    auto material = splitBand(column.Shape(), low, high, limit.cutter);
    auto removed = BrepBody(difference(old.Shape(), material));
    auto added = BrepBody(difference(material, old.Shape()));
    BrepBody result = body;
    if (removed.solidCount()) result = take(ModelingOps::booleanOp(result, removed, BooleanMode::Subtract));
    if (added.solidCount()) result = take(ModelingOps::booleanOp(result, added, BooleanMode::Unite));
    require(result.solidCount() == body.solidCount(), "Replacement disconnected or consumed the host",
            ErrorCode::InvalidOutput);
    return unify(result.shape());
}

BrepBody planeFace(const Vec3& origin, const Vec3& normal, double span) {
    return BrepBody(BRepBuilderAPI_MakeFace(gp_Pln(point(origin), gp_Dir(vector(normal))),
                                            -span, span, -span, span).Face());
}

bool hasPose(const BrepBody& before, const BrepBody& after, const std::vector<int>& ids,
             const RigidTransform& xf, bool exactCenters) {
    if (!after.isValidSolid() || before.solidCount() != after.solidCount()) return false;
    ShapeMap surviving;
    TopExp::MapShapes(after.shape(), TopAbs_FACE, surviving);
    for (int id : ids) {
        const Face f = before.inspectFace(id);
        int match = matchingFace(after, f, xf);
        if (!match || (exactCenters &&
            (after.inspectFace(match).centroid - xf.applyPoint(f.centroid)).length() > linearTol)) return false;
        // An existing face at the destination (e.g. the stationary bore for
        // a coaxial edit) is insufficient if the original feature survived unmoved.
        if (surviving.Contains(before.faceAt(id)) &&
            (direction(f).cross(xf.applyVector(direction(f))).length() > angleTol ||
             (f.kind == Kind::Plane
                  ? std::abs((xf.applyPoint(f.centroid) - f.centroid).dot(f.outwardNormal))
                  : (xf.applyPoint(f.localFrame.origin) - f.localFrame.origin).length()) > linearTol))
            return false;
    }
    return true;
}

BrepBody moveSelection(const BrepBody& body, const std::vector<int>& raw, const RigidTransform& xf,
                       bool exactCenters = false) {
    auto ids = featureFaces(body, raw);
    const auto rigid = transform(xf);
    const bool translation = xf.rot == RigidTransform::identity().rot;
    if (translation && xf.trans.length() <= linearTol) return body;
    const bool planar = std::all_of(ids.begin(), ids.end(), [&](int id) {
        return body.inspectFace(id).kind == Kind::Plane;
    });
    std::optional<FeatureDelta> feature;
    try {
        feature = extractFeatureDeltaFromFaces(body, ids);
    } catch (const EditFailure&) {
        // Outer planar walls do not necessarily bound a removable feature.
        if (!planar) throw EditFailure(ErrorCode::BooleanFailed, "无法完整提取选定孔或凸台，已取消移动");
    }
    if (feature) {
        // Once a feature is isolated, a failed placement is final. A normal
        // offset fallback here could resize the feature or silently erase it.
        const bool hole = feature->mode == BooleanMode::Subtract;
        const char* message = hole ? "移动后的孔超出材料范围或与其他孔重叠，已取消移动"
                                   : "移动后的凸台脱离主体或与其他实体重叠，已取消移动";
        auto placed = edit([&] { return unify(place(feature->healedBase, *feature, rigid).shape()); });
        require(placed.ok() && placed.value->solidCount() == body.solidCount(), message, ErrorCode::InvalidOutput);
        const double before = volume(body.shape());
        const double tool = volume(feature->tool.shape());
        const double tolerance = std::max(128 * std::numeric_limits<double>::epsilon() * std::abs(before),
                                          1e-5 * tool);
        require(tolerance < 0.5 * tool && std::abs(volume(placed.value->shape()) - before) <= tolerance &&
                hasPose(body, *placed.value, raw, xf, exactCenters), message, ErrorCode::InvalidOutput);
        return std::move(*placed.value);
    }
    if (translation)
        require(std::any_of(ids.begin(), ids.end(), [&](int id) {
                    return std::abs(xf.trans.dot(body.inspectFace(id).outwardNormal)) > linearTol;
                }), "平移方向与所有选定面平行，无法移动完整特征", ErrorCode::UnsupportedOperation);
    BrepBody current = body;
    for (int id : ids) {
        const Face f = body.inspectFace(id);
        const int live = rebind(body, id, current);
        auto target = planeFace(xf.applyPoint(f.centroid), xf.applyVector(f.outwardNormal),
                                std::max(1.0, body.boundingBox().diagonal()));
        if (translation) {
            auto pulled = SyncModelingOps::pullOrOffsetFaces(current, {live}, xf.trans.dot(f.outwardNormal));
            if (pulled.ok() && hasPose(current, *pulled.value, {live}, xf, exactCenters)) {
                current = std::move(*pulled.value);
                continue;
            }
        }
        current = replaceWall(current, live, target);
    }
    require(hasPose(body, current, ids, xf, exactCenters), "Edit could not achieve the requested face pose",
            ErrorCode::DegenerateGeometry);
    return current;
}

BrepBody sweepPlanarFaces(const BrepBody& body, const std::vector<int>& ids, double distance) {
    // Each trimmed planar face sweeps exactly its own material, including
    // inner wires. Never extrude a curved wall using a single sample normal.
    BrepBody result = body;
    for (int id : ids) {
        const Face f = body.inspectFace(id);
        require(f.kind == Kind::Plane, "无法完整偏置选定曲面", ErrorCode::BooleanFailed);
        const Vec3 shift = f.outwardNormal * distance;
        BRepPrimAPI_MakePrism tool(body.faceAt(id), vector(shift), true);
        require(tool.IsDone(), "无法构造局部偏置体", ErrorCode::BooleanFailed);
        auto next = take(ModelingOps::booleanOp(result, BrepBody(tool.Shape()),
                                                distance > 0 ? BooleanMode::Unite : BooleanMode::Subtract));
        require(next.isValidSolid() && next.solidCount() == body.solidCount() &&
                (volume(next.shape()) - volume(result.shape())) * distance > 0,
                "偏置会丢失选定面或破坏实体，已取消操作", ErrorCode::InvalidOutput);
        result = std::move(next);
    }
    result = unify(result.shape());
    for (int id : ids) {
        const Vec3 shift = body.inspectFace(id).outwardNormal * distance;
        require(hasPose(body, result, {id}, RigidTransform::translation(shift), false),
                "部分选定面未达到目标位置，已取消操作", ErrorCode::InvalidOutput);
    }
    return result;
}

} // namespace

BodyResult SyncModelingOps::moveFaces(const BrepBody& body, const std::vector<int>& ids,
                                      const RigidTransform& xf) {
    return edit([&] { return moveSelection(body, ids, xf); });
}

BodyResult SyncModelingOps::pullOrOffsetFaces(const BrepBody& body, const std::vector<int>& indices,
                                              double distance) {
    return edit([&] {
        const auto ids = selection(body, indices);
        require(std::isfinite(distance), "偏置距离必须为有限数值");
        if (std::abs(distance) <= linearTol) return body;
        const std::vector<double> distances(ids.size(), distance);
        for (const auto join : {GeomAbs_Intersection, GeomAbs_Arc}) {
            auto result = edit([&] { return unify(offsetWalls(body, ids, distances, join).body.shape()); });
            if (result.ok()) return std::move(*result.value);
        }

        return sweepPlanarFaces(body, ids, distance);
    });
}

BodyResult SyncModelingOps::replaceFacesWithSurface(const BrepBody& body, const std::vector<int>& indices,
                                                  const BrepBody& replacement) {
    return edit([&] {
        auto ids = selection(body, indices);
        require(replacement.faceCount() > 0 && replacement.solidCount() == 0, "Select a replacement face or sheet");
        if (ids.size() > 1) {
            // Intersect the whole selection before unification can renumber or
            // merge adjacent STEP patches.
            auto batch = edit([&] {
                std::vector<double> below, above;
                TopoDS_Shape cutter;
                for (int id : ids) {
                    const auto limit = wallLimit(body, id, replacement);
                    below.push_back(-limit.below);
                    above.push_back(limit.above);
                    if (cutter.IsNull()) cutter = limit.cutter;
                }
                return splitExtendedWalls(body, ids, below, above, cutter);
            });
            if (batch.ok()) return std::move(*batch.value);
        }
        BrepBody result = body;
        for (int id : ids) result = replaceWall(result, rebind(body, id, result), replacement);
        return result;
    });
}

namespace {

struct FacePair {
    std::vector<int> ids;
    Face motion;
    Face stationary;
};

FacePair facePair(const BrepBody& body, const std::vector<int>& motion, int stationary) {
    auto ids = selection(body, motion);
    require(stationary >= 1 && stationary <= body.faceCount() &&
            std::find(ids.begin(), ids.end(), stationary) == ids.end(), "Select a separate stationary face");
    return {ids, body.inspectFace(ids.front()), body.inspectFace(stationary)};
}

BrepBody constrain(const BrepBody& body, const FacePair& pair, const RigidTransform& xf,
                   bool exactCenters = false) {
    if (xf.rot == RigidTransform::identity().rot && xf.trans.length() <= linearTol) return body;
    const auto faces = featureFaces(body, pair.ids);
    require(std::find(faces.begin(), faces.end(), pair.stationary.faceIndex) == faces.end(),
            "The stationary face belongs to the feature being moved");
    auto result = moveSelection(body, pair.ids, xf, exactCenters);
    require(matchingFace(result, pair.stationary) != 0, "Edit removed the stationary support",
            ErrorCode::DegenerateGeometry);
    return result;
}

Vec3 hingePoint(const BrepBody& body, const FacePair& pair) {
    const auto fixedEdges = body.faceBoundaryEdges(pair.stationary.faceIndex);
    for (int e : body.faceBoundaryEdges(pair.motion.faceIndex)) {
        if (std::find(fixedEdges.begin(), fixedEdges.end(), e) == fixedEdges.end()) continue;
        const auto edge = body.inspectEdge(e);
        if (edge.kind == AnalyticCurveKind::Line) return edge.midPt;
    }
    return pair.motion.centroid;
}

RigidTransform angularPose(const BrepBody& body, const FacePair& p, double radians, bool useIntersection) {
    const Vec3 s = direction(p.stationary), m = direction(p.motion);
    const double cosine = std::clamp(s.dot(m), -1.0, 1.0);
    Vec3 axis = s.cross(m);
    const double sine = axis.length();
    const double delta = radians - std::atan2(sine, cosine);
    if (std::abs(delta) <= angleTol) return {};
    Vec3 pivot = hingePoint(body, p);
    if (useIntersection && sine > angleTol && p.motion.kind == Kind::Plane && p.stationary.kind == Kind::Plane) {
        // Closest point to the moving centroid on the exact plane intersection.
        Vec3 across = radial(s, m);
        pivot = p.motion.centroid + across * ((p.stationary.centroid - p.motion.centroid).dot(s) / (sine * sine));
    }
    if (sine <= angleTol) {
        // Parallel supports have no unique intersection. Preserve a shared
        // straight edge if present, otherwise rotate on the motion frame's X axis.
        axis = radial(p.motion.localFrame.xAxis, m);
        const auto fixedEdges = body.faceBoundaryEdges(p.stationary.faceIndex);
        for (int e : body.faceBoundaryEdges(p.motion.faceIndex)) {
            if (std::find(fixedEdges.begin(), fixedEdges.end(), e) != fixedEdges.end()) {
                const auto edge = body.inspectEdge(e);
                if (edge.kind == AnalyticCurveKind::Line) { axis = edge.midTangent; break; }
            }
        }
    }
    return RigidTransform::axisAngle(pivot, unit(axis), delta);
}

Vec3 transverseDirection(const Vec3& separation, const Face& stationary) {
    return separation.length() > linearTol ? unit(separation) : stationary.localFrame.xAxis;
}

RigidTransform tangentPose(const FacePair& p) {
    const Face& m = p.motion;
    const Face& s = p.stationary;
    if (m.kind == Kind::Cylinder && s.kind == Kind::Cylinder) {
        auto xf = align(m.localFrame.zAxis, s.localFrame.zAxis, m.localFrame.origin);
        Vec3 sep = radial(m.localFrame.origin - s.localFrame.origin, s.localFrame.zAxis);
        double external = m.radius + s.radius, internal = std::abs(m.radius - s.radius);
        double gap = sep.length();
        double distance = internal > linearTol && std::abs(gap - internal) < std::abs(gap - external)
                        ? internal : external;
        xf.trans = xf.trans + transverseDirection(sep, s) * (distance - gap);
        return xf;
    }
    const bool movingCylinder = m.kind == Kind::Cylinder && s.kind == Kind::Plane;
    require(movingCylinder || (m.kind == Kind::Plane && s.kind == Kind::Cylinder),
            "Tangency requires a cylinder and a plane, or two cylinders");
    const Face& cyl = movingCylinder ? m : s;
    const Face& plane = movingCylinder ? s : m;
    Vec3 axis = cyl.localFrame.zAxis, n = plane.outwardNormal;
    RigidTransform xf;
    if (std::abs(axis.dot(n)) > angleTol) {
        Vec3 target = movingCylinder ? radial(axis, n) : radial(n, axis);
        if (target.length() < angleTol)
            target = movingCylinder ? plane.localFrame.xAxis : cyl.localFrame.xAxis;
        xf = align(direction(m), unit(target), movingCylinder ? cyl.localFrame.origin : plane.centroid);
        if (!movingCylinder) n = xf.applyVector(n);
    }
    const double gap = (cyl.localFrame.origin - plane.centroid).dot(n);
    const double shift = std::copysign(cyl.radius, gap) - gap;
    xf.trans = xf.trans + n * (movingCylinder ? shift : -shift);
    return xf;
}

RigidTransform relationPose(const BrepBody& body, const FacePair& p, SyncRelationKind relation,
                            const CoordinateSystem& symmetryPlane) {
    const Face& m = p.motion;
    const Face& s = p.stationary;
    switch (relation) {
    case SyncRelationKind::Coplanar: {
        require(m.kind == Kind::Plane && s.kind == Kind::Plane, "Coplanarity requires two planar faces");
        auto xf = align(m.outwardNormal, s.outwardNormal, m.centroid);
        xf.trans = xf.trans + s.outwardNormal * (s.centroid - xf.applyPoint(m.centroid)).dot(s.outwardNormal);
        return xf;
    }
    case SyncRelationKind::Coaxial: {
        require(axial(m.kind) && axial(s.kind), "Coaxiality requires cylindrical, conical or toroidal faces");
        auto xf = align(m.localFrame.zAxis, s.localFrame.zAxis, m.localFrame.origin);
        xf.trans = xf.trans + radial(s.localFrame.origin - m.localFrame.origin, s.localFrame.zAxis);
        return xf;
    }
    case SyncRelationKind::Parallel:
    case SyncRelationKind::Perpendicular: {
        require((m.kind == Kind::Plane || axial(m.kind)) && (s.kind == Kind::Plane || axial(s.kind)),
                "Relation requires planar normals or analytic axes");
        double parallelAngle = direction(m).dot(direction(s)) >= 0 ? 0.0 : pi;
        return angularPose(body, p, relation == SyncRelationKind::Parallel ? parallelAngle : pi / 2, false);
    }
    case SyncRelationKind::Tangent:
        return tangentPose(p);
    case SyncRelationKind::Symmetric: {
        require(finite(symmetryPlane.origin) && m.kind == s.kind, "Symmetry needs compatible faces and a finite plane");
        Vec3 n = unit(symmetryPlane.zAxis);
        auto reflect = [&](Vec3 v) { return v - n * (2 * n.dot(v)); };
        Vec3 target = symmetryPlane.origin + reflect(s.centroid - symmetryPlane.origin);
        auto xf = align(direction(m), reflect(direction(s)), m.centroid, axial(m.kind));
        xf.trans = xf.trans + (target - xf.applyPoint(m.centroid));
        return xf;
    }
    }
    throw EditFailure(ErrorCode::InvalidInput, "Unknown synchronous relation");
}

} // namespace

BodyResult SyncModelingOps::applyFaceRelation(const BrepBody& body, SyncRelationKind relation,
                                            const std::vector<int>& motion, int stationary,
                                            const CoordinateSystem& symmetryPlane) {
    return edit([&] {
        auto p = facePair(body, motion, stationary);
        return constrain(body, p, relationPose(body, p, relation, symmetryPlane),
                         relation == SyncRelationKind::Symmetric);
    });
}

BodyResult SyncModelingOps::driveLinearDimension(const BrepBody& body, int stationary,
                                               const std::vector<int>& motion, double targetDistanceMm) {
    return edit([&] {
        require(std::isfinite(targetDistanceMm), "Driving distance must be finite");
        auto p = facePair(body, motion, stationary);
        Vec3 dir;
        double current;
        if (p.stationary.kind == Kind::Cylinder && p.motion.kind == Kind::Cylinder) {
            require(p.stationary.localFrame.zAxis.cross(p.motion.localFrame.zAxis).length() <= angleTol &&
                    targetDistanceMm >= 0, "Axis spacing requires parallel cylinders and a nonnegative distance");
            Vec3 sep = radial(p.motion.localFrame.origin - p.stationary.localFrame.origin, p.stationary.localFrame.zAxis);
            dir = transverseDirection(sep, p.stationary);
            current = sep.length();
        } else {
            require(p.stationary.kind == Kind::Plane, "Linear dimension needs a stationary plane or parallel cylinders");
            dir = p.stationary.outwardNormal;
            current = (p.motion.centroid - p.stationary.centroid).dot(dir);
            // Positive dimensions preserve the measured side (including block
            // thickness measured from an outward-facing opposite wall).
            if (targetDistanceMm >= 0 && current < 0) { dir = -dir; current = -current; }
        }
        auto result = constrain(body, p, RigidTransform::translation(dir * (targetDistanceMm - current)));
        if (p.stationary.kind == Kind::Plane) {
            auto xf = RigidTransform::translation(dir * (targetDistanceMm - current));
            const Face actual = result.inspectFace(matchingFace(result, p.motion, xf));
            require(std::abs((actual.centroid - p.stationary.centroid).dot(dir) - targetDistanceMm) <= linearTol,
                    "Result does not satisfy the driving distance", ErrorCode::InvalidOutput);
        }
        return result;
    });
}

BodyResult SyncModelingOps::driveAngularDimension(const BrepBody& body, int stationary,
                                                const std::vector<int>& motion, double targetAngleDeg) {
    return edit([&] {
        require(targetAngleDeg >= 0 && targetAngleDeg <= 180, "Driving angle must be in [0, 180] degrees");
        auto p = facePair(body, motion, stationary);
        require(p.motion.kind == Kind::Plane && p.stationary.kind == Kind::Plane,
                "Angular dimension requires two planar faces");
        return constrain(body, p, angularPose(body, p, targetAngleDeg * pi / 180, true));
    });
}

namespace {

std::vector<int> adjacentFaces(const BrepBody& body, int id) {
    ShapeMap faces, neighbors;
    Neighbors incident;
    TopExp::MapShapes(body.shape(), TopAbs_FACE, faces);
    TopExp::MapShapesAndUniqueAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, incident);
    for (int e : body.faceBoundaryEdges(id))
        for (const auto& f : incident.FindFromKey(body.edgeAt(e)))
            if (!f.IsSame(body.faceAt(id))) neighbors.Add(f);
    std::vector<int> result;
    for (const auto& f : neighbors) result.push_back(faces.FindIndex(f));
    return result;
}

// OCCT may rebuild unchanged support faces. Check their trimmed domains,
// not just whether a face somewhere is still on the same infinite plane.
void verifyLocalEdit(const BrepBody& body, const BrepBody& result, const std::vector<int>& ids) {
    ShapeMap local, live;
    TopExp::MapShapes(result.shape(), TopAbs_FACE, live);
    for (int id : ids) {
        local.Add(body.faceAt(id));
        for (int neighbor : adjacentFaces(body, id)) local.Add(body.faceAt(neighbor));
    }
    const char* message = "操作会改变选定面及其相邻面以外的几何，已取消";
    for (int i = 1; i <= body.faceCount(); ++i) {
        const auto& original = body.faceAt(i);
        if (local.Contains(original) || live.Contains(original)) continue;
        const auto f = body.inspectFaceExact(i);
        const int match = matchingFace(result, f);
        require(match != 0, message, ErrorCode::InvalidOutput);
        const auto g = result.inspectFaceExact(match);
        const double areaTol = linearTol * std::max(1.0, std::sqrt(f.areaMm2));
        require((g.centroid - f.centroid).length() <= linearTol && std::abs(g.areaMm2 - f.areaMm2) <= areaTol,
                message, ErrorCode::InvalidOutput);
        auto common = take(ModelingOps::booleanOp(BrepBody(original), BrepBody(result.faceAt(match)),
                                                 BooleanMode::Intersect));
        GProp_GProps overlap;
        BRepGProp::SurfaceProperties(common.shape(), overlap, 1e-4);
        require(std::abs(overlap.Mass() - f.areaMm2) <= areaTol, message, ErrorCode::InvalidOutput);
    }
}

bool cylinderBlend(const BrepBody& body, const std::vector<int>& patches) {
    Neighbors incident;
    TopExp::MapShapesAndUniqueAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, incident);
    ShapeMap supports;
    ShapeMap selected;
    for (int id : patches) selected.Add(body.faceAt(id));
    for (int id : patches) {
        const auto& face = body.faceAt(id);
        for (int e : body.faceBoundaryEdges(id)) {
            const auto& edge = body.edgeAt(e);
            for (const auto& other : incident.FindFromKey(edge)) {
                if (selected.Contains(other)) continue;
                if (BRepLib::ContinuityOfFaces(edge, face, TopoDS::Face(other), 1e-6) >= GeomAbs_G1)
                    supports.Add(other);
            }
        }
    }
    return supports.Extent() >= 2;
}

Vec3 location(const gp_Pnt& p) { return {p.X(), p.Y(), p.Z()}; }

double coneRadiusAt(const gp_Cone& cone, const Vec3& p) {
    auto dir = cone.Axis().Direction();
    return cone.RefRadius() + (p - location(cone.Location())).dot({dir.X(),dir.Y(),dir.Z()}) * std::tan(cone.SemiAngle());
}

bool radiusAchieved(const BrepBody& body, const BrepBody& result, const Face& original, const Vec3& section,
                    double radius, bool blend) {
    if (!result.isValidSolid()) return false;
    const auto& selected = body.faceAt(original.faceIndex);
    ShapeMap surviving;
    TopExp::MapShapes(result.shape(), TopAbs_FACE, surviving);
    if (surviving.Contains(selected)) return false;
    double oldRadius = original.kind == Kind::Cone ? coneRadiusAt(BRepAdaptor_Surface(selected).Cone(), section)
                                                   : original.radius;
    for (int i = 1; i <= result.faceCount(); ++i) {
        const auto f = result.inspectFace(i);
        if (f.kind != original.kind) continue;
        double actual = f.kind == Kind::Cone ? coneRadiusAt(BRepAdaptor_Surface(result.faceAt(i)).Cone(), section) : f.radius;
        if (std::abs(actual - radius) > linearTol) continue;
        if (blend) {
            // A regenerated blend changes its center as it rolls along both supports.
            if ((f.centroid - original.centroid).length() > 3 * std::abs(oldRadius - radius) + linearTol) continue;
        } else if (f.kind == Kind::Sphere ? (f.localFrame.origin - original.localFrame.origin).length() > linearTol
                                         : !coaxial(f.localFrame, original.localFrame)) continue;
        // Reject an unrelated equal-radius patch elsewhere along the same axis.
        BRepExtrema_DistShapeShape distance(selected, result.faceAt(i));
        if (distance.IsDone() && distance.Value() <= std::abs(oldRadius - radius) + linearTol) return true;
    }
    return false;
}

std::vector<int> radialPatches(const BrepBody& body, int index, const Face& f) {
    std::vector<int> ids{index};
    const bool external = externalRoundFace(body.faceAt(index));
    for (size_t k = 0; k < ids.size(); ++k) {
        for (int next : adjacentFaces(body, ids[k])) {
            if (std::find(ids.begin(), ids.end(), next) != ids.end()) continue;
            Face n = body.inspectFace(next);
            if (n.kind != f.kind || std::abs(n.radius - f.radius) > linearTol ||
                std::abs(n.semiAngleRad - f.semiAngleRad) > angleTol) continue;
            if (externalRoundFace(body.faceAt(next)) != external) continue;
            if (f.kind == Kind::Sphere ? (n.localFrame.origin - f.localFrame.origin).length() <= linearTol :
                                        coaxial(f.localFrame, n.localFrame)) ids.push_back(next);
        }
    }
    return ids;
}

// Use the actual circular edges in the cylinder's own frame. Projecting
// corners of a world AABB would extend an inclined bore past its blind floor.
struct CylinderSpan { double low, high; };

std::optional<CylinderSpan> cylinderSpan(const BrepBody& body, const std::vector<int>& ids, const Face& f) {
    const auto& axis = f.localFrame;
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    double area = 0;
    for (int id : ids) {
        area += body.inspectFaceExact(id).areaMm2;
        for (int edge : body.faceBoundaryEdges(id)) {
            const auto e = body.inspectEdge(edge);
            if (e.kind != AnalyticCurveKind::Circle || std::abs(e.radius - f.radius) > linearTol ||
                e.axisDir.cross(axis.zAxis).length() > angleTol ||
                radial(e.centerPt - axis.origin, axis.zAxis).length() > linearTol) continue;
            const double t = (e.centerPt - axis.origin).dot(axis.zAxis);
            lo = std::min(lo, t);
            hi = std::max(hi, t);
        }
    }
    // Never apply an entire annulus to an arc, slot or intersected wall.
    if (hi - lo <= linearTol || std::abs(area - 2 * pi * f.radius * (hi - lo)) >
                                    linearTol * std::max(1.0, area)) return std::nullopt;
    return CylinderSpan{lo, hi};
}

// Add or remove only the radial shell between the old and new walls.
BrepBody resizeTrimmedRoundFace(const BrepBody& body, const std::vector<int>& ids, const Face& f,
                                double radius, bool external) {
    const auto span = f.kind == Kind::Cylinder ? cylinderSpan(body, ids, f) : std::nullopt;
    auto makeTool = [&](double r) -> TopoDS_Shape {
        if (f.kind == Kind::Sphere) return BRepPrimAPI_MakeSphere(point(f.localFrame.origin), r).Shape();
        require(span.has_value(), "无法确定完整圆柱面的两端边界，已取消调整", ErrorCode::DegenerateGeometry);
        const auto start = f.localFrame.origin + f.localFrame.zAxis * span->low;
        // Coplanar annular caps work at both open and closed ends. Zero
        // overshoot at either end keeps even a submillimeter floor intact.
        return BRepPrimAPI_MakeCylinder(gp_Ax2(point(start), gp_Dir(vector(f.localFrame.zAxis))),
                                        r, span->high - span->low).Shape();
    };
    auto shell = BrepBody(difference(makeTool(std::max(radius, f.radius)), makeTool(std::min(radius, f.radius))));
    std::vector<int> clipped;
    if (f.kind == Kind::Sphere) for (int id : ids) {
        for (int support : adjacentFaces(body, id)) {
            if (std::find(ids.begin(), ids.end(), support) != ids.end() ||
                std::find(clipped.begin(), clipped.end(), support) != clipped.end()) continue;
            Face wall = body.inspectFace(support);
            require(wall.kind == Kind::Plane, "Radius change requires intersection with a curved adjacent support",
                    ErrorCode::DegenerateGeometry);
            const Vec3 sample = body.inspectFace(id).centroid;
            require(std::abs((sample - wall.centroid).dot(wall.outwardNormal)) > linearTol,
                    "Could not determine the trimmed side of the radius", ErrorCode::DegenerateGeometry);
            auto plane = BRepBuilderAPI_MakeFace(gp_Pln(point(wall.centroid), gp_Dir(vector(wall.outwardNormal)))).Face();
            auto half = BRepPrimAPI_MakeHalfSpace(plane, point(sample)).Solid();
            shell = take(ModelingOps::booleanOp(shell, BrepBody(half), BooleanMode::Intersect));
            clipped.push_back(support);
        }
    }
    require(shell.isValidSolid(), "Could not isolate the radial shell", ErrorCode::BooleanFailed);
    bool add = (radius > f.radius) == external;
    return unify(take(ModelingOps::booleanOp(body, shell, add ? BooleanMode::Unite : BooleanMode::Subtract)).shape());
}

bool existingEdge(const BrepBody& original, const TopoDS_Edge& candidate, const EdgeInspectionInfo& edge,
                  const gp_Pnt& nearChamfer) {
    auto probe = BRepBuilderAPI_MakeVertex(nearChamfer).Vertex();
    for (int i = 1; i <= original.edgeCount(); ++i) {
        if (candidate.IsSame(original.edgeAt(i))) return true;
        auto old = original.inspectEdge(i);
        if (edge.kind != old.kind) continue;
        bool sameSupport = edge.kind == AnalyticCurveKind::Line &&
            old.midTangent.cross(edge.midTangent).length() <= angleTol &&
            radial(old.midPt - edge.midPt, edge.midTangent).length() <= linearTol;
        if (edge.kind == AnalyticCurveKind::Circle)
            sameSupport = std::abs(edge.radius - old.radius) <= linearTol &&
                (edge.centerPt - old.centerPt).length() <= linearTol && edge.axisDir.cross(old.axisDir).length() <= angleTol;
        if (sameSupport) {
            BRepExtrema_DistShapeShape dist(probe, original.edgeAt(i));
            if (dist.IsDone() && dist.Value() <= linearTol) return true;
        }
        if ((edge.midPt - old.midPt).length() <= linearTol) return true;
    }
    return false;
}

int recoveredEdge(const BrepBody& original, int id, const BrepBody& sharp) {
    const Face chamfer = original.inspectFace(id);
    const auto boundary = original.faceBoundaryEdges(id);
    ShapeMap supports;
    for (int neighbor : adjacentFaces(original, id)) {
        int match = matchingFace(sharp, original.inspectFace(neighbor));
        if (match) supports.Add(sharp.faceAt(match));
    }
    Neighbors incident;
    TopExp::MapShapesAndUniqueAncestors(sharp.shape(), TopAbs_EDGE, TopAbs_FACE, incident);
    auto center = BRepBuilderAPI_MakeVertex(point(chamfer.centroid)).Vertex();
    int best = 0;
    double bestScore = std::numeric_limits<double>::infinity();
    for (int i = 1; i <= sharp.edgeCount(); ++i) {
        const auto& edge = sharp.edgeAt(i);
        if (BRep_Tool::Degenerated(edge)) continue;
        int walls = 0;
        for (const auto& f : incident.FindFromKey(edge)) if (supports.Contains(f)) ++walls;
        if (walls != 2) continue;
        const auto info = sharp.inspectEdge(i);
        BRepExtrema_DistShapeShape dist(center, edge);
        if (!dist.IsDone() || existingEdge(original, edge, info, dist.PointOnShape2(1))) continue;
        double alignment = 0;
        for (int b : boundary) {
            const auto rim = original.inspectEdge(b);
            if (rim.kind == AnalyticCurveKind::Circle && info.kind == rim.kind)
                alignment = std::max(alignment, std::abs(info.axisDir.dot(rim.axisDir)));
            else alignment = std::max(alignment, std::abs(info.midTangent.dot(rim.midTangent)));
        }
        double score = dist.Value() + (1 - alignment) * std::sqrt(chamfer.areaMm2);
        if (score < bestScore) { bestScore = score; best = i; }
    }
    require(best != 0, "Defeaturing did not recover an edge between the chamfer supports", ErrorCode::FilletFailed);
    return best;
}

} // namespace

BodyResult SyncModelingOps::replaceFaceWithPlane(const BrepBody& body, int id, const CoordinateSystem& plane) {
    return edit([&] {
        selection(body, {id});
        require(finite(plane.origin), "替换平面的位置无效");
        const Vec3 normal = unit(plane.zAxis);
        const auto face = body.inspectFace(id);
        const double alignment = normal.dot(face.outwardNormal);
        const double gap = (plane.origin - face.centroid).dot(normal);
        const bool parallel = face.kind == Kind::Plane && normal.cross(face.outwardNormal).length() <= angleTol;
        if (parallel && std::abs(gap) <= linearTol) return body;
        // Clip only the material swept by this trimmed wall. The plane never
        // serves as a half-space cutter on the complete solid.
        BrepBody result;
        if (parallel) {
            const auto sides = adjacentFaces(body, id);
            const bool prismatic = std::all_of(sides.begin(), sides.end(), [&](int side) {
                const Face wall = body.inspectFace(side);
                if (wall.kind == Kind::Plane) return std::abs(wall.outwardNormal.dot(normal)) <= angleTol;
                return wall.kind == Kind::Cylinder && wall.localFrame.zAxis.cross(normal).length() <= angleTol;
            });
            result = prismatic ? sweepPlanarFaces(body, {id}, gap / alignment)
                                : take(pullOrOffsetFaces(body, {id}, gap / alignment));
        } else {
            result = replaceWall(body, id, planeFace(plane.origin, normal, 1.0));
        }
        verifyLocalEdit(body, result, {id});
        bool reached = false;
        for (int i = 1; i <= result.faceCount() && !reached; ++i) {
            const auto f = result.inspectFace(i);
            reached = f.kind == Kind::Plane && f.outwardNormal.cross(normal).length() <= angleTol &&
                      std::abs((f.centroid - plane.origin).dot(normal)) <= linearTol;
        }
        require(reached, "选定面未到达替换平面", ErrorCode::InvalidOutput);
        return result;
    });
}

BodyResult SyncModelingOps::resizeCylindricalFace(const BrepBody& body, int id, double diameter) {
    return edit([&] {
        selection(body, {id});
        require(body.inspectFace(id).kind == Kind::Cylinder && std::isfinite(diameter) && diameter > 1e-4,
                "请选择圆柱面并输入有效的直径");
        return take(driveRadialDimension(body, id, diameter, true));
    });
}

BodyResult SyncModelingOps::resizeCylinderFaces(const BrepBody& body, const std::vector<int>& indices,
                                                double diameter) {
    return edit([&] {
        const auto ids = selection(body, indices);
        for (int id : ids) require(body.inspectFace(id).kind == Kind::Cylinder, "请选择圆柱面");
        BrepBody current = body;
        ShapeMap handled;
        for (int id : ids) {
            if (handled.Contains(body.faceAt(id))) continue;
            // A split cylinder is edited once. Keep disjoint coaxial intervals
            // separate, even when they have the same original radius.
            for (int patch : radialPatches(body, id, body.inspectFace(id))) handled.Add(body.faceAt(patch));
            current = take(resizeCylindricalFace(current, rebind(body, id, current), diameter));
        }
        return current;
    });
}

BodyResult SyncModelingOps::editBlendRadius(const BrepBody& body, const std::vector<int>& indices,
                                            double radius) {
    return edit([&] {
        const auto ids = selection(body, indices);
        for (int id : ids) {
            const auto kind = body.inspectFace(id).kind;
            require(kind == Kind::Cylinder || kind == Kind::Torus, "请选择圆角面");
        }
        BrepBody current = body;
        for (int id : ids) current = take(resizeBlendFace(current, rebind(body, id, current), radius));
        return current;
    });
}

BodyResult SyncModelingOps::resizeBlendFace(const BrepBody& body, int id, double radius) {
    return edit([&] {
        selection(body, {id});
        const Face f = body.inspectFace(id);
        require((f.kind == Kind::Cylinder || f.kind == Kind::Torus) && std::isfinite(radius) && radius > 1e-4,
                "请选择圆角面并输入有效的半径");
        if (std::abs(f.radius - radius) <= linearTol) return body;
        auto result = edit([&] {
            auto sharp = take(deleteFacesAndHeal(body, {id}));
            const int edge = recoveredEdge(body, id, sharp);
            return take(ModelingOps::edgeBlend(sharp, {{edge, radius, radius}}));
        });
        if (!result.ok() || result.value->solidCount() != body.solidCount() ||
            !radiusAchieved(body, *result.value, f, f.localFrame.origin, radius, true)) {
            const double delta = (externalRoundFace(body.faceAt(id)) ? 1 : -1) * (radius - f.radius);
            result = pullOrOffsetFaces(body, {id}, delta);
        }
        require(result.ok() && result.value->solidCount() == body.solidCount() &&
                radiusAchieved(body, *result.value, f, f.localFrame.origin, radius, true),
                "圆角未达到请求的半径，已取消操作", ErrorCode::FilletFailed);
        return std::move(*result.value);
    });
}

BodyResult SyncModelingOps::driveRadialDimension(const BrepBody& body, int id, double targetRadiusMm, bool isDiameter) {
    return edit([&] {
        selection(body, {id});
        const double radius = isDiameter ? targetRadiusMm / 2 : targetRadiusMm;
        require(std::isfinite(radius) && radius > Precision::Confusion(), "Radius must be positive and finite");
        const auto f = body.inspectFace(id);
        require(axial(f.kind) || f.kind == Kind::Sphere, "Select a cylindrical, conical, spherical or blend face");
        BRepAdaptor_Surface surface(body.faceAt(id));
        Vec3 section = f.localFrame.origin;
        double oldRadius = f.radius, factor = 1;
        if (f.kind == Kind::Cone) {
            auto cone = surface.Cone();
            if (cone.RefRadius() > linearTol) section = location(cone.Location());
            oldRadius = coneRadiusAt(cone, section);
            factor = std::cos(cone.SemiAngle());
        }
        if (std::abs(oldRadius - radius) <= linearTol) return body;
        const bool external = externalRoundFace(body.faceAt(id));
        auto patches = radialPatches(body, id, f);
        const auto span = f.kind == Kind::Cylinder ? cylinderSpan(body, patches, f) : std::nullopt;
        if (f.kind == Kind::Torus || (f.kind == Kind::Cylinder && !span && cylinderBlend(body, patches)))
            return take(resizeBlendFace(body, id, radius));
        auto validate = [&](BrepBody result) {
            require(result.solidCount() == body.solidCount(), "调整半径将改变实体数量", ErrorCode::InvalidOutput);
            for (int patch : patches)
                require(radiusAchieved(body, result, body.inspectFace(patch), section, radius, false),
                        "部分选定面未达到请求的半径", ErrorCode::InvalidOutput);
            if (span) {
                const double expected = (external ? 1 : -1) * pi * (radius * radius - oldRadius * oldRadius) *
                                        (span->high - span->low);
                const double actual = volume(result.shape()) - volume(body.shape());
                require(std::abs(expected - actual) <= 1e-5 * std::max(1.0, std::abs(expected)),
                        "调整圆柱面会改变孔深或切入相邻结构，已取消操作", ErrorCode::InvalidOutput);
            }
            if (f.kind == Kind::Cylinder) verifyLocalEdit(body, result, patches);
            return result;
        };
        const double distance = (external ? 1 : -1) * (radius - oldRadius) * factor;
        auto offset = edit([&] { return validate(take(pullOrOffsetFaces(body, patches, distance))); });
        if (offset.ok()) return std::move(*offset.value);
        require(f.kind == Kind::Sphere || f.kind == Kind::Cylinder, "Could not intersect resized surface with its supports",
                ErrorCode::DegenerateGeometry);
        return validate(resizeTrimmedRoundFace(body, patches, f, radius, external));
    });
}

BodyResult SyncModelingOps::resizeChamferFace(const BrepBody& body, int id, double newDistanceMm) {
    return edit([&] {
        selection(body, {id});
        require(std::isfinite(newDistanceMm) && newDistanceMm > Precision::Confusion(), "Invalid chamfer distance");
        auto sharp = take(deleteFacesAndHeal(body, {id}));
        int edge = recoveredEdge(body, id, sharp);
        BRepFilletAPI_MakeChamfer bevel(sharp.shape());
        bevel.Add(newDistanceMm, sharp.edgeAt(edge));
        bevel.Build();
        require(bevel.IsDone(), "Could not chamfer the recovered edge at this distance", ErrorCode::FilletFailed);
        return unify(bevel.Shape());
    });
}

BodyResult SyncModelingOps::radiateFaces(const BrepBody& body, const std::vector<int>& indices,
                                       const Vec3& axisOrigin, const Vec3& axisDir, double radialDeltaMm) {
    return edit([&] {
        auto ids = selection(body, indices);
        require(finite(axisOrigin) && std::isfinite(radialDeltaMm), "Invalid radiation axis origin or distance");
        const auto axis = unit(axisDir);
        if (std::abs(radialDeltaMm) <= linearTol) return body;
        struct Group { Vec3 shift; std::vector<int> faces; };
        std::vector<Group> groups;
        for (int id : ids) {
            Vec3 ray = radial(body.inspectFace(id).centroid - axisOrigin, axis);
            require(ray.length() > linearTol, "Face centroid lies on the radiation axis");
            Vec3 shift = unit(ray) * radialDeltaMm;
            auto group = std::find_if(groups.begin(), groups.end(), [&](const Group& g) {
                return (g.shift - shift).length() <= linearTol;
            });
            if (group == groups.end()) groups.push_back({shift, {id}});
            else group->faces.push_back(id);
        }
        BrepBody result = body;
        // Move intersecting outer walls against their original supports in one
        // offset, so both walls share the same rebuilt corner.
        std::vector<double> distances;
        for (int id : ids) {
            const Face f = body.inspectFace(id);
            if (f.kind != Kind::Plane) break;
            const Vec3 ray = unit(radial(f.centroid - axisOrigin, axis));
            if (ray.cross(f.outwardNormal).length() > angleTol) break;
            distances.push_back(radialDeltaMm * ray.dot(f.outwardNormal));
        }
        if (ids.size() > 1 && distances.size() == ids.size()) {
            auto moved = edit([&] { return unify(offsetWalls(body, ids, distances).body.shape()); });
            if (moved.ok() && std::all_of(groups.begin(), groups.end(), [&](const Group& g) {
                    return hasPose(body, *moved.value, g.faces, RigidTransform::translation(g.shift), false);
                })) return std::move(*moved.value);
        }
        for (const auto& g : groups) {
            std::vector<int> live;
            for (int id : g.faces) live.push_back(rebind(body, id, result));
            result = moveSelection(result, live, RigidTransform::translation(g.shift));
        }
        for (const auto& g : groups)
            require(hasPose(body, result, g.faces, RigidTransform::translation(g.shift), false),
                    "Radial moves give incompatible face positions", ErrorCode::InvalidOutput);
        return result;
    });
}

BodyResult SyncModelingOps::optimizeAndHealBody(const BrepBody& body, double toleranceMm) {
    return edit([&] {
        require(body.solidCount() && std::isfinite(toleranceMm) && toleranceMm > 0,
                "Healing requires a solid and a positive finite tolerance");
        // ShapeFix may update shared subshapes. Keep the imported body intact for undo.
        BRepBuilderAPI_Copy copy(body.shape());
        ShapeFix_Shape fix(copy.Shape());
        fix.SetPrecision(toleranceMm);
        fix.SetMaxTolerance(toleranceMm);
        fix.Perform();
        auto result = unify(fix.Shape(), toleranceMm, true);
        require(result.solidCount() == body.solidCount(), "Healing changed the number of solids", ErrorCode::InvalidOutput);
        return result;
    });
}

} // namespace ugnx

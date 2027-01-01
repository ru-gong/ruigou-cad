#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/core/standards_db.h"

#include <QFont>
#include <QFontMetricsF>
#include <QGuiApplication>
#include <QPainterPath>
#include <BRepAdaptor_CompCurve.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_FindPlane.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFill.hxx>
#include <BRepFeat_SplitShape.hxx>
#include <BiTgte_Blend.hxx>
#include <BRepTools_ReShape.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_Line.hxx>
#include <GeomLib.hxx>
#include <Geom_BoundedSurface.hxx>
#include <TopoDS_Shell.hxx>
#include <gp_GTrsf.hxx>
#include <limits>
#include <set>
#include <stdexcept>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepIntCurveSurface_Inter.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepOffset_Mode.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeSegment2d.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAbs_JoinType.hxx>
#include <GeomAbs_Shape.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Curve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>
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
#include <TopoDS_Shape.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Lin.hxx>
#include <gp_Lin2d.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ugnx {

namespace {

using ShapeIndexedMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using ShapeList = NCollection_List<TopoDS_Shape>;
using ShapeAncestorsMap = NCollection_IndexedDataMap<TopoDS_Shape, ShapeList, TopTools_ShapeMapHasher>;

constexpr double kPi = std::numbers::pi;
constexpr double kBooleanTolerance = 1e-5;
constexpr double kMaxBooleanTolerance = 5e-5;
static_assert(kBooleanTolerance <= kMaxBooleanTolerance && kMaxBooleanTolerance <= 5e-5);

bool finitePoint(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool validDirection(const Vec3& v) noexcept {
    return std::isfinite(v.lengthSq()) && v.lengthSq() > 1e-30;
}

inline gp_Pnt toGpPnt(const Vec3& v) {
    if (!finitePoint(v)) throw std::invalid_argument("Expected finite point coordinates");
    return gp_Pnt(v.x, v.y, v.z);
}

inline gp_Vec toGpVec(const Vec3& v) noexcept {
    return gp_Vec(v.x, v.y, v.z);
}

inline gp_Dir toGpDir(const Vec3& v) {
    if (!validDirection(v)) throw std::invalid_argument("Expected a finite non-zero direction");
    const Vec3 n = v.normalized();
    return gp_Dir(n.x, n.y, n.z);
}

inline Vec3 toVec3(const gp_Pnt& p) noexcept {
    return {p.X(), p.Y(), p.Z()};
}

inline gp_Ax2 toGpAx2(const CoordinateSystem& cs) {
    return gp_Ax2(toGpPnt(cs.origin), toGpDir(cs.zAxis), toGpDir(cs.xAxis));
}

inline gp_Ax3 toGpAx3(const CoordinateSystem& cs) {
    return gp_Ax3(toGpPnt(cs.origin), toGpDir(cs.zAxis), toGpDir(cs.xAxis));
}

TopoDS_Shape translateShape(const TopoDS_Shape& s, const Vec3& delta) {
    if (delta.lengthSq() < 1e-18) {
        return s;
    }
    gp_Trsf trsf;
    trsf.SetTranslation(toGpVec(delta));
    BRepBuilderAPI_Transform xform(s, trsf, true);
    return xform.Shape();
}

TopoDS_Shape unifySameDomainSafe(const TopoDS_Shape& s) {
    if (s.IsNull()) {
        return s;
    }
    try {
        ShapeUpgrade_UnifySameDomain unifier(s, true, true, false);
        unifier.SetLinearTolerance(kBooleanTolerance);
        unifier.SetAngularTolerance(Precision::Angular());
        unifier.Build();
        if (!unifier.Shape().IsNull() && BRepCheck_Analyzer(unifier.Shape()).IsValid()) {
            return unifier.Shape();
        }
    } catch (const Standard_Failure&) {
    }
    return s;
}

double signedPolygonArea2D(const std::vector<Vec2>& pts) noexcept {
    if (pts.size() < 3) {
        return 0.0;
    }
    // Translate first to avoid cancellation for small profiles far from the origin.
    double sum = 0.0;
    for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
        const Vec2 a = pts[i] - pts.front(), b = pts[i + 1] - pts.front();
        sum += a.x * b.y - b.x * a.y;
    }
    return 0.5 * sum;
}

std::vector<Vec2> sanitizeLoop2D(const std::vector<Vec2>& rawLoop) {
    std::vector<Vec2> clean;
    clean.reserve(rawLoop.size());
    for (const Vec2& p : rawLoop) {
        if (clean.empty() || (p - clean.back()).length() > 1e-6) {
            clean.push_back(p);
        }
    }
    if (clean.size() >= 2 && (clean.front() - clean.back()).length() <= 1e-6) {
        clean.pop_back();
    }
    return clean;
}

TopoDS_Wire extractSingleWire(const TopoDS_Shape& s) {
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
    BRepBuilderAPI_MakeWire mw;
    ShapeList edges;
    for (TopExp_Explorer exp(s, TopAbs_EDGE); exp.More(); exp.Next()) {
        edges.Append(exp.Current());
    }
    if (!edges.IsEmpty()) {
        mw.Add(edges);
        if (mw.IsDone()) {
            return mw.Wire();
        }
    }
    return {};
}

bool getWireStartAndEndTangent(
    const TopoDS_Wire& wire,
    gp_Pnt& startPt,
    gp_Dir& startTan,
    gp_Pnt& endPt,
    gp_Dir& endTan) {
    BRepTools_WireExplorer wexp(wire);
    if (!wexp.More()) {
        return false;
    }

    bool firstCaptured = false, lastCaptured = false;
    for (; wexp.More(); wexp.Next()) {
        const TopoDS_Edge& e = wexp.Current();
        if (BRep_Tool::Degenerated(e)) {
            continue;
        }
        BRepAdaptor_Curve c(e);
        const double u0 = c.FirstParameter();
        const double u1 = c.LastParameter();
        const bool rev = (wexp.Orientation() == TopAbs_REVERSED);

        gp_Pnt pA, pB;
        gp_Vec dA, dB;
        c.D1(rev ? u1 : u0, pA, dA);
        c.D1(rev ? u0 : u1, pB, dB);
        if (rev) {
            dA.Reverse();
            dB.Reverse();
        }

        if (!firstCaptured) {
            if (dA.SquareMagnitude() <= 1e-18) return false;
            startPt = pA;
            startTan = gp_Dir(dA);
            firstCaptured = true;
        }
        lastCaptured = dB.SquareMagnitude() > 1e-18;
        if (lastCaptured) {
            endPt = pB;
            endTan = gp_Dir(dB);
        }
    }
    return firstCaptured && lastCaptured;
}

bool resolveMetricThread(const HoleParams& p, double& diameter, double& pitch) {
    if (!std::isfinite(pitch) || pitch <= 0.0) return false;
    if (p.threadDesignation.empty()) return true;

    double specifiedPitch = 0.0;
    if (!StandardsDb::parseMetricThread(p.threadDesignation, diameter, specifiedPitch)) return false;
    if (specifiedPitch > 0.0) {
        pitch = specifiedPitch;
        return true;
    }

    // Older custom-hole records store e.g. M3 for a numeric 2.5 mm diameter.
    // Preserve the precise input in that case, and when only the numeric
    // diameter was changed from the default M8 selection.
    const HoleParams defaults;
    const bool roundedCustom = p.diameterMm != std::trunc(p.diameterMm) &&
        diameter == std::trunc(diameter) && std::abs(p.diameterMm - diameter) <= 0.5;
    if (roundedCustom || (p.diameterMm < 3.0 && p.threadDesignation == defaults.threadDesignation))
        diameter = p.diameterMm;

    // The default 1.25 mm belongs to M8. Do not inherit it on a bare M1.2, etc.
    if (diameter < 3.0 && pitch == defaults.threadPitchMm) {
        const auto coarse = StandardsDb::findClosestMetricCoarse(diameter);
        if (std::abs(coarse.nominalDiaMm - diameter) < 1e-9) pitch = coarse.pitchMm;
    }
    return true;
}

// Give OCCT a finite cutting face covering the workpiece in surface coordinates.
TopoDS_Face cuttingFace(const TopoDS_Face& source, const BoundingBox3D& bounds) {
    BRepAdaptor_Surface adaptor(source);
    auto surface = BRep_Tool::Surface(source);
    const double reach = std::max(1.0, bounds.diagonal());
    TopoDS_Face result;
    if (adaptor.GetType() == GeomAbs_Plane || adaptor.GetType() == GeomAbs_Cylinder) {
        const bool planar = adaptor.GetType() == GeomAbs_Plane;
        const gp_Ax3 axes = planar ? adaptor.Plane().Position() : adaptor.Cylinder().Position();
        gp_Vec center(axes.Location(), toGpPnt(bounds.center()));
        const double u = center.Dot(gp_Vec(axes.XDirection()));
        const double v = center.Dot(gp_Vec(planar ? axes.YDirection() : axes.Direction()));
        result = BRepBuilderAPI_MakeFace(surface, planar ? u - reach : 0.0,
            planar ? u + reach : 2 * kPi, v - reach, v + reach, Precision::Confusion()).Face();
    } else {
        auto bounded = occ::handle<Geom_BoundedSurface>::DownCast(surface->Copy());
        if (!bounded.IsNull()) {
            for (bool inU : {true, false}) {
                if (inU ? bounded->IsUClosed() : bounded->IsVClosed()) continue;
                for (bool after : {false, true})
                    GeomLib::ExtendSurfByLength(bounded, reach, 1, inU, after);
            }
            surface = bounded;
        }
        BRepBuilderAPI_MakeFace face(surface, Precision::Confusion());
        result = face.Face();
    }
    result.Orientation(source.Orientation());
    return result;
}

void splitShape(BRepAlgoAPI_Splitter& split, const TopoDS_Shape& arg, const TopoDS_Shape& tool) {
    ShapeList args, tools;
    args.Append(arg);
    tools.Append(tool);
    split.SetArguments(args);
    split.SetTools(tools);
    split.SetNonDestructive(true);
    split.Build();
    if (!split.IsDone() || split.Shape().IsNull()) throw std::runtime_error("Surface intersection failed");
}

TopoDS_Shape collectShapes(const std::vector<TopoDS_Shape>& pieces) {
    if (pieces.empty()) throw std::runtime_error("No geometry on the requested side");
    if (pieces.size() == 1) return pieces.front();
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    for (const auto& piece : pieces) builder.Add(compound, piece);
    return compound;
}

std::vector<gp_Pnt> profileSamples(const BrepBody& profile) {
    std::vector<gp_Pnt> points;
    for (int i = 1; i <= profile.vertexCount(); ++i) points.push_back(toGpPnt(profile.vertexPoint(i)));
    for (int i = 1; i <= profile.edgeCount(); ++i) {
        if (BRep_Tool::Degenerated(profile.edgeAt(i))) continue;
        BRepAdaptor_Curve curve(profile.edgeAt(i));
        for (int k = 1; k < 16; ++k)
            points.push_back(curve.Value(std::lerp(curve.FirstParameter(), curve.LastParameter(), k / 16.0)));
    }
    for (int i = 1; i <= profile.faceCount(); ++i) {
        const auto& face = profile.faceAt(i);
        BRepAdaptor_Surface surf(face);
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        for (int u = 1; u < 8; ++u) for (int v = 1; v < 8; ++v) {
            gp_Pnt2d uv(std::lerp(u0, u1, u / 8.0), std::lerp(v0, v1, v / 8.0));
            if (BRepClass_FaceClassifier(face, uv, Precision::Confusion()).State() == TopAbs_IN)
                points.push_back(surf.Value(uv.X(), uv.Y()));
        }
    }
    return points;
}

TopoDS_Shape extrusionStop(const BrepBody& profile, const BrepBody* host, const ExtrudeParams& p,
                           const Vec3& dir, double start, double& end) {
    const BrepBody* target = p.untilCustomSurface.isNull() ? host : &p.untilCustomSurface;
    if (!target || target->faceCount() == 0) throw std::invalid_argument("Extrusion limit requires a target face");
    const auto box = target->boundingBox();
    BoundingBox3D bounds = box;
    bounds.expand(profile.boundingBox());
    const auto startBox = profile.boundingBox();
    bounds.expand(startBox.minPt + dir * start);
    bounds.expand(startBox.maxPt + dir * start);
    const double margin = std::max(1.0, box.diagonal() * 0.25);
    TopoDS_Shape cutter = target->shape();
    const int faceIndex = !p.untilCustomSurface.isNull() ? (target->faceCount() == 1 ? 1 : 0) : p.untilFaceIndex;
    if (faceIndex < 0 || faceIndex > target->faceCount()) throw std::invalid_argument("Invalid extrusion stop face index");
    if (faceIndex) cutter = target->faceAt(faceIndex);
    const auto samples = profileSamples(profile);
    ShapeIndexedMap hitFaces;
    TopoDS_Face nearestFace;
    double maxHit = 0;
    auto measure = [&](const TopoDS_Shape& surface) {
        BRepIntCurveSurface_Inter ray;
        ray.Load(surface, Precision::Confusion());
        maxHit = 0.0;
        hitFaces.Clear();
        nearestFace.Nullify();
        double minHit = std::numeric_limits<double>::infinity();
        size_t hits = 0;
        for (const auto& pt : samples) {
            ray.Init(GeomAdaptor_Curve(new Geom_Line(pt.Translated(toGpVec(dir * start)), toGpDir(dir))));
            double first = std::numeric_limits<double>::infinity();
            TopoDS_Face hit;
            for (; ray.More(); ray.Next()) {
                if (ray.W() > Precision::Confusion() && ray.W() < first) {
                    first = ray.W();
                    hit = ray.Face();
                }
            }
            if (hit.IsNull()) continue;
            ++hits;
            hitFaces.Add(hit);
            maxHit = std::max(maxHit, first);
            if (first < minHit) { minHit = first; nearestFace = hit; }
        }
        return hits;
    };
    size_t hits = measure(cutter);
    if (!faceIndex && nearestFace.IsNull()) throw std::runtime_error("No forward intersection with extrusion stop");
    if (faceIndex || (hitFaces.Extent() == 1 && p.untilCustomSurface.isNull()) ||
        (p.limitType == ExtrudeLimitType::UntilSelectedFace && p.untilCustomSurface.isNull())) {
        const TopoDS_Face selected = faceIndex ? target->faceAt(faceIndex) : nearestFace;
        cutter = selected;
        if (hits != samples.size() || hitFaces.Extent() > 1 || p.thinWall || std::abs(p.draftAngleDeg) > 1e-6) {
            cutter = cuttingFace(selected, bounds);
            hits = measure(cutter);
        }
    }
    if (!hits) throw std::runtime_error("No forward intersection with extrusion stop");
    // A bounded freeform surface can have an extremum between rays. Its projected
    // bounding interval supplies a conservative upper bound for the overshoot.
    const auto stopBox = BrepBody(cutter).boundingBox();
    if (stopBox.valid() && stopBox.diagonal() < Precision::Infinite() / 2) {
        auto extent = [&](const BoundingBox3D& b) {
            const Vec3 size = b.size();
            return 0.5 * (std::abs(dir.x) * size.x + std::abs(dir.y) * size.y + std::abs(dir.z) * size.z);
        };
        maxHit = std::max(maxHit, (stopBox.center() - startBox.center()).dot(dir) +
                                  extent(stopBox) + extent(startBox) - start);
    }
    end = start + maxHit + margin;
    return cutter;
}

double shapeDistance(const TopoDS_Shape& a, const TopoDS_Shape& b) {
    BRepExtrema_DistShapeShape dist(a, b);
    if (!dist.IsDone()) throw std::runtime_error("Cannot classify split geometry");
    return dist.Value();
}

double shapeVolume(const TopoDS_Shape& s) {
    if (s.IsNull()) {
        return 0.0;
    }
    GProp_GProps props;
    BRepGProp::VolumeProperties(s, props);
    return std::max(0.0, props.Mass());
}

// A non-null compound can still be empty, inverted, or contain only shells.
bool validSolidResult(const TopoDS_Shape& shape) {
    if (shape.IsNull()) return false;
    TopExp_Explorer solids(shape, TopAbs_SOLID);
    if (!solids.More() || TopExp_Explorer(shape, TopAbs_FACE, TopAbs_SOLID).More()) return false;
    for (; solids.More(); solids.Next()) {
        const double volume = shapeVolume(solids.Current());
        if (!std::isfinite(volume) || volume <= 0.0) return false;
    }
    return BRepCheck_Analyzer(shape).IsValid();
}

// Preserve the unsimplified B-rep if same-domain unification damages it.
// Sheet and edge operations can legitimately yield an empty intersection.
TopoDS_Shape checkedBoolean(BRepAlgoAPI_BooleanOperation& op, bool requireSolid, bool simplify = true) {
    if (!op.IsDone() || op.HasErrors() || op.Shape().IsNull()) return {};
    const auto raw = op.Shape();
    auto valid = [&](const TopoDS_Shape& result) {
        return requireSolid ? validSolidResult(result) : !result.IsNull() && BRepCheck_Analyzer(result).IsValid();
    };
    if (!valid(raw)) return {};
    if (simplify) {
        try {
            op.SimplifyResult(true, true, Precision::Angular());
            if (op.Shape().IsSame(raw)) return raw;
            if (!valid(op.Shape())) return raw;
            if (!requireSolid) return op.Shape();
            const double original = shapeVolume(raw);
            if (BrepBody(op.Shape()).solidCount() == BrepBody(raw).solidCount() &&
                std::abs(original - shapeVolume(op.Shape())) <= 1e-9 * std::max(1.0, original))
                return op.Shape();
        } catch (const Standard_Failure&) {
            // Simplification is optional.
        }
    }
    return raw;
}

struct SectionLoop {
    TopoDS_Wire wire;
    TopoDS_Face disk;
    gp_Pnt center;
    double area = 0;
    int parent = -1;
    int depth = 0;
    Bnd_Box bounds;
};
using Section = std::vector<SectionLoop>;

// Each disk has its own bounded interior, independent of input winding.
// Once crossing/touching is excluded, a single boundary point is enough to
// determine containment (the centroid could lie inside a concentric hole).
Section classifySection(const TopoDS_Shape& shape, const gp_Pln* plane = nullptr) {
    ShapeIndexedMap wires;
    TopExp::MapShapes(shape, TopAbs_WIRE, wires);
    if (wires.IsEmpty()) {
        const auto wire = extractSingleWire(shape);
        if (wire.IsNull() || BrepBody(wire).edgeCount() != BrepBody(shape).edgeCount())
            throw std::invalid_argument("Section requires connected edges or wires");
        wires.Add(wire);
    } else if (TopExp_Explorer(shape, TopAbs_EDGE, TopAbs_WIRE).More()) {
        throw std::invalid_argument("Section contains loose edges alongside wires");
    }
    // A single open or non-planar wire is still a supported surface section.
    if (!plane && wires.Extent() == 1) return {{TopoDS::Wire(wires(1))}};

    gp_Pln commonPlane;
    if (plane) commonPlane = *plane;
    else {
        BRepBuilderAPI_FindPlane fit(shape, Precision::Confusion());
        if (!fit.Found()) throw std::invalid_argument("Section loops must be coplanar");
        commonPlane = fit.Plane()->Pln();
    }
    Section loops;
    for (int i = 1; i <= wires.Extent(); ++i) {
        const auto wire = TopoDS::Wire(wires(i));
        if (!BRep_Tool::IsClosed(wire)) throw std::invalid_argument("Section contains an open contour");
        BRepBuilderAPI_MakeFace face(commonPlane, wire, true);
        if (!face.IsDone() || !BRepCheck_Analyzer(face.Face()).IsValid())
            throw std::invalid_argument("Invalid planar section contour");
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face.Face(), props);
        const auto boundary = BRepTools::OuterWire(face.Face());
        if (boundary.IsNull() || !std::isfinite(props.Mass()) || !(props.Mass() > Precision::SquareConfusion()))
            throw std::invalid_argument("Section contour has no interior");
        loops.push_back({boundary, face.Face(), props.CentreOfMass(), props.Mass()});
        if (wires.Extent() > 1) BRepBndLib::Add(boundary, loops.back().bounds, false);
    }

    std::stable_sort(loops.begin(), loops.end(), [](const auto& a, const auto& b) { return a.area > b.area; });
    for (int i = 1; i < static_cast<int>(loops.size()); ++i) {
        auto& loop = loops[i];
        TopExp_Explorer vertex(loop.wire, TopAbs_VERTEX);
        if (!vertex.More()) throw std::invalid_argument("Section contour has no vertices");
        const gp_Pnt sample = BRep_Tool::Pnt(TopoDS::Vertex(vertex.Current()));
        for (int j = 0; j < i; ++j) {
            // Avoid curve/curve extrema for unrelated holes in large arrays.
            if (loop.bounds.IsOut(loops[j].bounds)) continue;
            if (shapeDistance(loop.wire, loops[j].wire) <= Precision::Confusion())
                throw std::invalid_argument("Section contours cross or touch");
            const auto state = BRepClass_FaceClassifier(loops[j].disk, sample, Precision::Confusion()).State();
            if (state == TopAbs_IN) {
                loop.parent = j;
                loop.depth = loops[j].depth + 1;
            } else if (state != TopAbs_OUT) {
                throw std::invalid_argument("Ambiguous section contour containment");
            }
        }
    }
    return loops;
}

TopoDS_Shape sectionFaces(const Section& loops) {
    std::vector<TopoDS_Shape> faces;
    for (int i = 0; i < static_cast<int>(loops.size()); ++i) {
        if (loops[i].depth % 2) continue;
        if (std::none_of(loops.begin(), loops.end(), [i](const auto& loop) { return loop.parent == i; })) {
            faces.push_back(loops[i].disk);
            continue;
        }
        BRepBuilderAPI_MakeFace face(loops[i].disk);
        for (const auto& hole : loops)
            if (hole.parent == i) face.Add(TopoDS::Wire(hole.wire.Reversed()));
        if (!face.IsDone() || !BRepCheck_Analyzer(face.Face()).IsValid())
            throw std::invalid_argument("Invalid section face or hole orientation");
        faces.push_back(face.Face());
    }
    return collectShapes(faces);
}

TopoDS_Shape promoteProfile(const BrepBody& profile) {
    if (profile.faceCount()) return profile.shape();
    const auto loops = classifySection(profile.shape());
    if (loops.size() > 1) return sectionFaces(loops);
    const auto& wire = loops.front().wire;
    if (BRep_Tool::IsClosed(wire)) {
        BRepBuilderAPI_MakeFace face(wire, true);
        if (face.IsDone()) return face.Face();
    }
    return profile.shape();
}

// Match siblings by position relative to their parent, so a change in hole
// size or wire traversal order does not cause two cavities to swap places.
Section matchSection(const Section& previous, const Section& current) {
    if (previous.size() != current.size())
        throw std::invalid_argument("Loft section contour counts differ");
    if (current.size() == 1) return current;
    auto rootCenter = [](const Section& section) {
        gp_XYZ sum(0, 0, 0);
        int count = 0;
        for (const auto& loop : section) if (loop.parent < 0) {
            sum += loop.center.XYZ();
            ++count;
        }
        const gp_Pnt center(sum / count);
        double spread = 0;
        for (const auto& loop : section)
            if (loop.parent < 0) spread += center.SquareDistance(loop.center);
        return std::pair{center, spread > 0 ? std::sqrt(spread / count) : 1.0};
    };
    const auto [prevCenter, prevScale] = rootCenter(previous);
    const auto [currCenter, currScale] = rootCenter(current);
    Section ordered;
    std::vector<int> mapping;
    std::vector<bool> used(current.size());
    for (const auto& ref : previous) {
        const int parent = ref.parent < 0 ? -1 : mapping[ref.parent];
        const gp_Vec from = gp_Vec(ref.parent < 0 ? prevCenter : previous[ref.parent].center, ref.center)
                            / (ref.parent < 0 ? prevScale : std::sqrt(previous[ref.parent].area));
        double bestDistance = std::numeric_limits<double>::infinity();
        int best = -1;
        for (int j = 0; j < static_cast<int>(current.size()); ++j) {
            if (used[j] || current[j].parent != parent) continue;
            const gp_Vec to = gp_Vec(parent < 0 ? currCenter : current[parent].center, current[j].center)
                              / (parent < 0 ? currScale : std::sqrt(current[parent].area));
            const double distance = (to - from).SquareMagnitude();
            if (distance < bestDistance) { bestDistance = distance; best = j; }
        }
        if (best < 0) throw std::invalid_argument("Loft sections have incompatible nesting");
        used[best] = true;
        mapping.push_back(best);
        ordered.push_back(current[best]);
        ordered.back().parent = ref.parent;
    }
    return ordered;
}

// Cut each odd-depth tool only from its immediate parent. Even-depth
// islands and disconnected outer regions remain independent solids.
TopoDS_Shape assembleSections(const Section& loops, std::vector<TopoDS_Shape> parts, bool solid) {
    if (!solid) return collectShapes(parts);
    std::vector<TopoDS_Shape> regions;
    for (int i = 0; i < static_cast<int>(loops.size()); ++i) {
        if (loops[i].depth % 2) continue;
        for (int j = i + 1; j < static_cast<int>(loops.size()); ++j) {
            if (loops[j].parent != i) continue;
            auto cut = ModelingOps::booleanOp(BrepBody(parts[i]), BrepBody(parts[j]), BooleanMode::Subtract);
            if (!cut.ok() || cut.value->solidCount() != 1)
                throw std::runtime_error("Hollow section cut failed or split its parent: " + cut.message);
            const double before = shapeVolume(parts[i]), cavity = shapeVolume(parts[j]);
            const double removed = before - shapeVolume(cut.value->shape());
            if (!(removed > 0 && cavity < before) ||
                std::abs(removed - cavity) > 1e-6 * cavity + 1e-12 * before + 1e-9)
                throw std::runtime_error("Section cavity leaves its parent or overlaps another cavity");
            parts[i] = cut.value->shape();
        }
        regions.push_back(parts[i]);
    }
    return collectShapes(regions);
}

} // namespace

// ============================================================================
// Analytic Primitives
// ============================================================================

Result<BrepBody> ModelingOps::makeBlock(const Vec3& corner, double dx, double dy, double dz) {
    if (!finitePoint(corner) || !finitePoint(corner + Vec3{dx, dy, dz}) ||
        std::abs(dx) < 1e-6 || std::abs(dy) < 1e-6 || std::abs(dz) < 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Block dimensions must be non-zero");
    }
    try {
        const Vec3 minPt{
            std::min(corner.x, corner.x + dx),
            std::min(corner.y, corner.y + dy),
            std::min(corner.z, corner.z + dz),
        };
        BRepPrimAPI_MakeBox mkBox(toGpPnt(minPt), std::abs(dx), std::abs(dy), std::abs(dz));
        mkBox.Build();
        if (!mkBox.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct block");
        }
        return Result<BrepBody>::success(BrepBody(mkBox.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT MakeBox failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::makeCylinder(const CoordinateSystem& baseCsys, double diameter, double height) {
    if (!std::isfinite(diameter) || !std::isfinite(height) || !finitePoint(baseCsys.origin) ||
        diameter <= 1e-6 || std::abs(height) <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Cylinder requires a positive diameter and non-zero height");
    }
    try {
        CoordinateSystem cs = baseCsys;
        double h = height;
        if (h < 0.0) {
            cs.origin = cs.origin + cs.zAxis.normalized() * h;
            h = -h;
        }
        BRepPrimAPI_MakeCylinder mkCyl(toGpAx2(cs), diameter * 0.5, h);
        mkCyl.Build();
        if (!mkCyl.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct cylinder");
        }
        return Result<BrepBody>::success(BrepBody(mkCyl.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT MakeCylinder failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::makeCone(
    const CoordinateSystem& baseCsys,
    double baseDia,
    double topDia,
    double height) {
    if (!std::isfinite(height) || !std::isfinite(baseDia + topDia) || !finitePoint(baseCsys.origin) ||
        height <= 1e-6 || baseDia < 0.0 || topDia < 0.0 || (baseDia + topDia) <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid cone radii or height");
    }
    if (std::abs(baseDia - topDia) <= 1e-6) {
        return makeCylinder(baseCsys, baseDia, height);
    }
    try {
        BRepPrimAPI_MakeCone mkCone(
            toGpAx2(baseCsys),
            std::max(0.0, baseDia * 0.5),
            std::max(0.0, topDia * 0.5),
            height);
        mkCone.Build();
        if (!mkCone.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct cone");
        }
        return Result<BrepBody>::success(BrepBody(mkCone.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT MakeCone failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::makeSphere(const Vec3& center, double diameter) {
    if (!finitePoint(center) || !std::isfinite(diameter) || diameter <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Sphere diameter must be positive");
    }
    try {
        BRepPrimAPI_MakeSphere mkSph(toGpPnt(center), diameter * 0.5);
        mkSph.Build();
        if (!mkSph.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct sphere");
        }
        return Result<BrepBody>::success(BrepBody(mkSph.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT MakeSphere failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::makeTorus(const CoordinateSystem& csys, double majorRadius, double minorRadius) {
    if (!finitePoint(csys.origin) || !std::isfinite(majorRadius + minorRadius) ||
        majorRadius <= 1e-6 || minorRadius <= 1e-6 || majorRadius <= minorRadius) {
        return Result<BrepBody>::failure(
            ErrorCode::InvalidInput,
            "Torus requires majorRadius > minorRadius > 0");
    }
    try {
        BRepPrimAPI_MakeTorus mkTorus(toGpAx2(csys), majorRadius, minorRadius);
        mkTorus.Build();
        if (!mkTorus.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct torus");
        }
        return Result<BrepBody>::success(BrepBody(mkTorus.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT MakeTorus failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

// ============================================================================
// Planar Profile Face (Outer Contour + Inner Hole Loops)
// ============================================================================

Result<BrepBody> ModelingOps::makePlanarProfileFace(
    const CoordinateSystem& plane,
    const std::vector<std::vector<Vec2>>& closedLoopsUV) {
    if (closedLoopsUV.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "No closed profile loops provided");
    }

    try {
        const gp_Pln gpPlane(toGpAx3(plane));
        std::vector<TopoDS_Shape> wires;
        for (const auto& raw : closedLoopsUV) {
            if (std::any_of(raw.begin(), raw.end(), [](const auto& p) {
                    return !std::isfinite(p.x) || !std::isfinite(p.y);
                })) throw std::invalid_argument("Profile coordinates must be finite");
            auto points = sanitizeLoop2D(raw);
            const double area = signedPolygonArea2D(points);
            if (!std::isfinite(area) || std::abs(area) <= Precision::SquareConfusion())
                throw std::invalid_argument("Degenerate planar profile contour");
            if (area < 0) std::reverse(points.begin(), points.end());
            BRepBuilderAPI_MakePolygon polygon;
            for (const auto& point : points) polygon.Add(toGpPnt(plane.toWorld(point)));
            polygon.Close();
            if (!polygon.IsDone()) throw std::runtime_error("Failed to close planar profile contour");
            wires.push_back(polygon.Wire());
        }
        const auto resultShape = sectionFaces(classifySection(collectShapes(wires), &gpPlane));
        return Result<BrepBody>::success(BrepBody(resultShape));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makePlanarProfileFace failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

// ============================================================================
// Swept / Sketched Solid Features
// ============================================================================

Result<BrepBody> ModelingOps::extrude(
    const BrepBody& profileFaceOrWire,
    const ExtrudeParams& params,
    const BrepBody* targetBody) {
    if (profileFaceOrWire.isNull() || !validDirection(params.direction) ||
        !std::isfinite(params.startDistanceMm) || !std::isfinite(params.endDistanceMm) ||
        !std::isfinite(params.draftAngleDeg) || std::abs(params.draftAngleDeg) >= 90.0) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid extrusion profile, direction, distance or draft");
    }

    try {
        Vec3 dir = params.direction.normalized();
        if (params.reverseDirection) {
            dir = -dir;
        }

        const BoundingBox3D profBox = profileFaceOrWire.boundingBox();
        const Vec3 profOrigin = profBox.center();

        TopoDS_Shape stopSurface;
        double dStart = params.startDistanceMm;
        double dEnd = params.endDistanceMm;

        switch (params.limitType) {
            case ExtrudeLimitType::Value:
                break;
            case ExtrudeLimitType::SymmetricValue: {
                const double half = std::abs(params.endDistanceMm);
                dStart = -half;
                dEnd = half;
                break;
            }
            case ExtrudeLimitType::ThroughAll: {
                if (targetBody != nullptr && !targetBody->isNull()) {
                    const BoundingBox3D tb = targetBody->boundingBox();
                    if (tb.valid()) {
                        double tMin = 1e30;
                        double tMax = -1e30;
                        for (int ix = 0; ix < 2; ++ix) {
                            for (int iy = 0; iy < 2; ++iy) {
                                for (int iz = 0; iz < 2; ++iz) {
                                    const Vec3 corner{
                                        ix ? tb.maxPt.x : tb.minPt.x,
                                        iy ? tb.maxPt.y : tb.minPt.y,
                                        iz ? tb.maxPt.z : tb.minPt.z,
                                    };
                                    const double t = (corner - profOrigin).dot(dir);
                                    tMin = std::min(tMin, t);
                                    tMax = std::max(tMax, t);
                                }
                            }
                        }
                        if (tMax > Precision::Confusion()) {
                            dEnd = tMax + 2.0;
                        } else if (tMin < -Precision::Confusion()) {
                            dEnd = tMin - 2.0;
                        } else {
                            dEnd = std::max(std::abs(params.endDistanceMm), tb.diagonal() + 5.0);
                        }
                    }
                }
                break;
            }
            case ExtrudeLimitType::UntilNext:
            case ExtrudeLimitType::UntilSelectedFace:
                stopSurface = extrusionStop(profileFaceOrWire, targetBody, params, dir, dStart, dEnd);
                break;
        }

        if (dEnd < dStart) {
            std::swap(dStart, dEnd);
        }
        const double span = dEnd - dStart;
        if (!std::isfinite(span) || span <= 1e-6) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Extrude span must be greater than zero");
        }

        const TopoDS_Shape baseShape = params.thinWall ? profileFaceOrWire.shape() : promoteProfile(profileFaceOrWire);
        TopoDS_Shape startShape = translateShape(baseShape, dir * dStart);
        TopoDS_Shape extrudedShape;

        const bool tapered = std::abs(params.draftAngleDeg) > 1e-6;
        const double taperOffset = -span * std::tan(params.draftAngleDeg * kPi / 180.0);
        auto draftSides = [&](const BrepBody& prism) {
            DraftFaceParams draft;
            draft.angleDeg = params.draftAngleDeg;
            draft.pullDirection = dir;
            const gp_Ax2 axes(toGpPnt(profOrigin + dir * dStart), toGpDir(dir));
            const gp_Dir x = axes.XDirection();
            draft.neutralPlane.origin = profOrigin + dir * dStart;
            draft.neutralPlane.xAxis = {x.X(), x.Y(), x.Z()};
            draft.neutralPlane.yAxis = dir.cross(draft.neutralPlane.xAxis);
            draft.neutralPlane.zAxis = dir;
            for (int i = 1; i <= prism.faceCount(); ++i)
                if (std::abs(prism.inspectFaceFast(i).outwardNormal.dot(dir)) < 1e-6)
                    draft.faceIndices.push_back(i);
            return draftFaces(prism, draft);
        };

        if (params.thinWall) {
            const double inner = params.thinWallInnerOffsetMm, outer = params.thinWallOuterOffsetMm;
            if (!std::isfinite(inner + outer) || inner < 0 || outer < 0 || inner + outer <= Precision::Confusion())
                throw std::invalid_argument("Thin-wall offsets must define a positive thickness");
            std::vector<TopoDS_Shape> walls;
            ShapeIndexedMap wires;
            TopExp::MapShapes(startShape, TopAbs_WIRE, wires);
            if (wires.IsEmpty()) {
                auto wire = extractSingleWire(startShape);
                if (!wire.IsNull()) wires.Add(wire);
            }
            for (int i = 1; i <= wires.Extent(); ++i) {
                const TopoDS_Wire wire = TopoDS::Wire(wires(i));
                if (BRep_Tool::IsClosed(wire)) {
                    BRepBuilderAPI_MakeFace disk(wire, true);
                    if (!disk.IsDone() || disk.Face().IsNull())
                        throw std::invalid_argument("Thin-wall contour must be planar");
                    auto offsetWire = [&](double distance) {
                        if (std::abs(distance) < Precision::Confusion()) return wire;
                        BRepOffsetAPI_MakeOffset offset(disk.Face(), GeomAbs_Intersection);
                        offset.Perform(distance);
                        if (!offset.IsDone()) throw std::runtime_error("Thin-wall contour offset failed");
                        ShapeIndexedMap result;
                        TopExp::MapShapes(offset.Shape(), TopAbs_WIRE, result);
                        if (result.Extent() != 1 || !BRep_Tool::IsClosed(result(1)))
                            throw std::runtime_error("Thin-wall offset collapsed or split the profile");
                        return TopoDS::Wire(result(1));
                    };
                    auto ring = [&](double delta) {
                        const auto outside = offsetWire(outer + delta);
                        const auto inside = offsetWire(-inner + delta);
                        const auto contours = classifySection(collectShapes({outside, inside}));
                        if (contours.size() != 2 || contours[1].parent != 0 || !contours[0].wire.IsSame(outside))
                            throw std::runtime_error("Thin-wall section collapsed or inverted");
                        return sectionFaces(contours);
                    };
                    const auto base = ring(0);
                    if (tapered) {
                        // Shift BOTH offsets by the same amount. Drafting each
                        // side inward independently would pinch off thin walls.
                        const auto top = translateShape(ring(taperOffset), dir * span);
                        auto wall = loftSections({BrepBody(base), BrepBody(top)}, true, true);
                        if (!wall.ok()) return wall;
                        walls.push_back(wall.value->shape());
                    } else {
                        walls.push_back(BRepPrimAPI_MakePrism(base, toGpVec(dir * span)).Shape());
                    }
                } else {
                    // A straight open rail has one offset normal. Translate
                    // its entire section so even a deep draft retains the
                    // specified thickness, including at both end faces.
                    if (tapered && BrepBody(wire).edgeCount() == 1) {
                        BRepTools_WireExplorer it(wire);
                        if (it.More() && BRepAdaptor_Curve(it.Current()).GetType() == GeomAbs_Line) {
                            gp_Pnt a, b;
                            gp_Dir tangent, endTangent;
                            if (!getWireStartAndEndTangent(wire, a, tangent, b, endTangent))
                                throw std::invalid_argument("Cannot determine the wall normal");
                            const gp_Vec normal = gp_Vec(tangent).Crossed(toGpVec(dir)).Normalized();
                            BRepBuilderAPI_MakePolygon outline;
                            outline.Add(a.Translated(normal * outer));
                            outline.Add(b.Translated(normal * outer));
                            outline.Add(b.Translated(normal * -inner));
                            outline.Add(a.Translated(normal * -inner));
                            outline.Close();
                            const auto base = BRepBuilderAPI_MakeFace(outline.Wire(), true).Face();
                            walls.push_back(BRepPrimAPI_MakePrism(base, toGpVec(dir * span) + normal * taperOffset).Shape());
                            continue;
                        }
                    }
                    BRepPrimAPI_MakePrism sheet(wire, toGpVec(dir * span));
                    BrepBody wall;
                    for (double offset : {outer, -inner}) {
                        if (std::abs(offset) <= Precision::Confusion()) continue;
                        BRepOffsetAPI_MakeThickSolid thicken;
                        thicken.MakeThickSolidBySimple(sheet.Shape(), offset);
                        if (!thicken.IsDone() || !validSolidResult(thicken.Shape()))
                            throw std::runtime_error("Failed to thicken open contour");
                        BrepBody side(thicken.Shape());
                        if (wall.isNull()) wall = std::move(side);
                        else {
                            auto joined = booleanOp(wall, side, BooleanMode::Unite);
                            if (!joined.ok()) return joined;
                            wall = std::move(*joined.value);
                        }
                    }
                    if (tapered) {
                        auto drafted = draftSides(wall);
                        if (!drafted.ok()) return drafted;
                        wall = std::move(*drafted.value);
                    }
                    walls.push_back(wall.shape());
                }
            }
            extrudedShape = collectShapes(walls);
        } else {
            BRepPrimAPI_MakePrism mkPrism(startShape, toGpVec(dir * span), true);
            mkPrism.Build();
            if (!mkPrism.IsDone()) {
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "BRepPrimAPI_MakePrism failed");
            }
            extrudedShape = mkPrism.Shape();

            if (tapered) {
                auto drafted = draftSides(BrepBody(extrudedShape));
                if (!drafted.ok()) {
                    // A ruled fallback is safe only for one closed boundary.
                    // Never discard holes or disconnected regions to get a result.
                    const auto loops = classifySection(startShape);
                    if (loops.size() != 1 || !BRep_Tool::IsClosed(loops.front().wire)) return drafted;
                    BRepOffsetAPI_MakeOffset offset(loops.front().wire, GeomAbs_Intersection);
                    offset.Perform(taperOffset);
                    if (!offset.IsDone()) return drafted;
                    const auto top = translateShape(offset.Shape(), dir * span);
                    drafted = loftSections({BrepBody(startShape), BrepBody(top)}, true, true);
                    if (!drafted.ok()) return drafted;
                }
                extrudedShape = drafted.value->shape();
            }
        }

        if (!stopSurface.IsNull()) {
            BRepAlgoAPI_Splitter split;
            splitShape(split, extrudedShape, stopSurface);
            std::vector<TopoDS_Shape> kept;
            auto farCap = translateShape(startShape, dir * span);
            if (tapered) {
                // The actual far cap of a drafted thin wall can be entirely
                // outside the footprint of the translated sketch.
                std::vector<TopoDS_Shape> caps;
                const auto end = toGpPnt(profOrigin + dir * dEnd);
                for (TopExp_Explorer it(extrudedShape, TopAbs_FACE); it.More(); it.Next()) {
                    BRepAdaptor_Surface surface(TopoDS::Face(it.Current()));
                    if (surface.GetType() == GeomAbs_Plane &&
                        surface.Plane().Axis().Direction().IsParallel(toGpDir(dir), Precision::Angular()) &&
                        surface.Plane().Distance(end) <= kBooleanTolerance)
                        caps.push_back(it.Current());
                }
                if (!caps.empty()) farCap = collectShapes(caps);
            }
            for (TopExp_Explorer it(split.Shape(), TopAbs_SOLID); it.More(); it.Next()) {
                if (shapeDistance(it.Current(), startShape) > 1e-5) continue;
                if (shapeDistance(it.Current(), farCap) <= 1e-5)
                    throw std::runtime_error("Stop face does not cover the complete extrusion");
                kept.push_back(it.Current());
            }
            extrudedShape = collectShapes(kept);
        }
        if ((params.thinWall || tapered) && !validSolidResult(extrudedShape))
            throw std::runtime_error("Extrusion did not produce a valid wall or drafted solid");
        BrepBody toolResult(extrudedShape);
        if (params.booleanMode != BooleanMode::None && targetBody != nullptr && !targetBody->isNull()) {
            return booleanOp(*targetBody, toolResult, params.booleanMode);
        }
        return Result<BrepBody>::success(std::move(toolResult));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT extrude failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::revolve(
    const BrepBody& profileFaceOrWire,
    const RevolveParams& params,
    const BrepBody* targetBody) {
    if (profileFaceOrWire.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Revolve profile is null");
    }
    const double spanDegRaw = params.endAngleDeg - params.startAngleDeg;
    if (!std::isfinite(spanDegRaw) || !validDirection(params.axisDirection) || std::abs(spanDegRaw) <= 1e-5) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Revolve requires a valid axis and a finite, non-zero angle span");
    }

    try {
        TopoDS_Shape baseShape = promoteProfile(profileFaceOrWire);

        gp_Ax1 axis(toGpPnt(params.axisOrigin), toGpDir(params.axisDirection));
        if (std::abs(params.startAngleDeg) > 1e-6) {
            gp_Trsf rotStart;
            rotStart.SetRotation(axis, params.startAngleDeg * kPi / 180.0);
            BRepBuilderAPI_Transform xf(baseShape, rotStart, true);
            baseShape = xf.Shape();
        }

        double spanRad = spanDegRaw * kPi / 180.0;
        if (spanRad < 0.0) {
            axis.Reverse();
            spanRad = -spanRad;
        }
        spanRad = std::min(2.0 * kPi, spanRad);

        TopoDS_Shape revShape;
        if (std::abs(spanRad - 2.0 * kPi) < 1e-6) {
            BRepPrimAPI_MakeRevol mkRev(baseShape, axis, true);
            mkRev.Build();
            if (!mkRev.IsDone()) {
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Full revolve failed");
            }
            revShape = mkRev.Shape();
        } else {
            BRepPrimAPI_MakeRevol mkRev(baseShape, axis, spanRad, true);
            mkRev.Build();
            if (!mkRev.IsDone()) {
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Partial revolve failed");
            }
            revShape = mkRev.Shape();
        }

        BrepBody revBody(revShape);
        if (params.booleanMode != BooleanMode::None && targetBody != nullptr && !targetBody->isNull()) {
            return booleanOp(*targetBody, revBody, params.booleanMode);
        }
        return Result<BrepBody>::success(std::move(revBody));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT revolve failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::sweepAlongPath(
    const BrepBody& sectionWireOrFace,
    const BrepBody& spineWire,
    bool makeSolid,
    const BrepBody* targetBody,
    BooleanMode boolMode) {
    if (sectionWireOrFace.isNull() || spineWire.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Sweep section and spine must be non-null");
    }

    try {
        const TopoDS_Wire spine = extractSingleWire(spineWire.shape());
        if (spine.IsNull() || BrepBody(spine).edgeCount() != spineWire.edgeCount())
            throw std::invalid_argument("Sweep requires a single connected spine");
        gp_Pnt spineStart, spineEnd;
        gp_Dir startTan, endTan;
        const bool hasEnds = getWireStartAndEndTangent(spine, spineStart, startTan, spineEnd, endTan);
        const BoundingBox3D secBox = sectionWireOrFace.boundingBox();
        bool needContactAlign = hasEnds && secBox.valid() &&
            (secBox.center() - toVec3(spineStart)).length() > std::max(2.0, secBox.diagonal() * 1.5);

        Section loops = classifySection(sectionWireOrFace.shape());
        const bool solid = makeSolid && BRep_Tool::IsClosed(loops.front().wire);
        if (needContactAlign && loops.size() > 1) {
            // WithContact moves each profile independently. Place the whole
            // section once to keep eccentric bores and multiple islands aligned.
            const gp_Pln plane = BRepAdaptor_Surface(loops.front().disk).Plane();
            gp_Dir normal = plane.Axis().Direction();
            if (normal.Dot(startTan) < 0) normal.Reverse();
            gp_Trsf placement;
            placement.SetRotation(gp_Quaternion(gp_Vec(normal), gp_Vec(startTan)));
            const gp_Pnt center = toGpPnt(secBox.center());
            placement.SetTranslationPart(gp_Vec(center.Transformed(placement), spineStart));
            const auto placed = BRepBuilderAPI_Transform(sectionWireOrFace.shape(), placement, true).Shape();
            loops = classifySection(placed);
            needContactAlign = false;
        }

        TopoDS_Shape swept;
        // A straight, normally incident sweep is exactly a prism. Keep analytic
        // circles and all cap holes, without any coincident-cap boolean cuts.
        if (solid && loops.size() > 1 && hasEnds && spineWire.edgeCount() == 1 &&
            BRepAdaptor_Curve(spineWire.edgeAt(1)).GetType() == GeomAbs_Line) {
            const gp_Pln plane = BRepAdaptor_Surface(loops.front().disk).Plane();
            if (plane.Distance(spineStart) <= Precision::Confusion() &&
                plane.Axis().Direction().IsParallel(startTan, Precision::Angular())) {
                BRepPrimAPI_MakePrism prism(sectionFaces(loops), gp_Vec(spineStart, spineEnd), true);
                if (prism.IsDone() && validSolidResult(prism.Shape())) {
                    double area = 0;
                    for (const auto& loop : loops) area += loop.depth % 2 ? -loop.area : loop.area;
                    const double expected = area * spineStart.Distance(spineEnd);
                    if (expected > 0 && std::abs(shapeVolume(prism.Shape()) - expected) <= 1e-8 * expected)
                        swept = prism.Shape();
                }
            }
        }
        if (swept.IsNull()) {
            std::vector<TopoDS_Shape> parts;
            for (const auto& loop : loops) {
                TopoDS_Shape part;
                try {
                    BRepOffsetAPI_MakePipeShell pipe(spine);
                    pipe.SetMode(false);
                    pipe.Add(loop.wire, needContactAlign, needContactAlign);
                    if (pipe.IsReady()) {
                        pipe.Build();
                        if (pipe.IsDone() && (!solid || pipe.MakeSolid()) &&
                            (!solid || validSolidResult(pipe.Shape()))) part = pipe.Shape();
                    }
                } catch (const Standard_Failure&) {
                    // Retry this same boundary with the pipe builder below.
                }
                if (part.IsNull()) {
                    TopoDS_Shape profile = loop.wire;
                    if (solid) {
                        BRepBuilderAPI_MakeFace disk(loop.wire, true);
                        if (!disk.IsDone() || disk.Face().IsNull())
                            throw std::invalid_argument("Cannot cap the sweep section");
                        profile = disk.Face();
                    }
                    BRepOffsetAPI_MakePipe pipe(spine, profile);
                    if (!pipe.IsDone() || pipe.Shape().IsNull() || (solid && !validSolidResult(pipe.Shape())))
                        throw std::runtime_error("Failed to sweep a section boundary");
                    part = pipe.Shape();
                }
                parts.push_back(part);
            }
            swept = assembleSections(loops, std::move(parts), solid);
        }

        BrepBody sweptBody(swept);
        if (boolMode != BooleanMode::None && targetBody != nullptr && !targetBody->isNull()) {
            return booleanOp(*targetBody, sweptBody, boolMode);
        }
        return Result<BrepBody>::success(std::move(sweptBody));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT sweepAlongPath failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::makeTube(
    const BrepBody& spineWire,
    double outerDiameterMm,
    double innerDiameterMm) {
    if (spineWire.isNull() || !std::isfinite(outerDiameterMm) || outerDiameterMm <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Tube requires valid spine and positive outer diameter");
    }
    if (!std::isfinite(innerDiameterMm) || innerDiameterMm < 0 ||
        (innerDiameterMm > 0 && innerDiameterMm <= 2 * Precision::Confusion()) ||
        innerDiameterMm >= outerDiameterMm - 2 * Precision::Confusion()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid tube bore diameter or wall thickness");
    }

    try {
        const TopoDS_Wire spine = extractSingleWire(spineWire.shape());
        gp_Pnt startPt, endPt;
        gp_Dir startTan, endTan;
        if (spine.IsNull() || !getWireStartAndEndTangent(spine, startPt, startTan, endPt, endTan)) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Unable to evaluate tube spine tangent");
        }

        const gp_Ax2 startAx(startPt, startTan);
        auto makeCircleWire = [](const gp_Ax2& ax, double radius) -> TopoDS_Wire {
            const gp_Circ circ(ax, radius);
            BRepBuilderAPI_MakeEdge me(circ);
            BRepBuilderAPI_MakeWire mw(me.Edge());
            return mw.Wire();
        };

        std::vector<TopoDS_Shape> circles{makeCircleWire(startAx, outerDiameterMm * 0.5)};
        if (innerDiameterMm > 0.0) circles.push_back(makeCircleWire(startAx, innerDiameterMm * 0.5));
        return sweepAlongPath(BrepBody(collectShapes(circles)), spineWire, true);
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeTube failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::loftSections(
    const std::vector<BrepBody>& sectionWires,
    bool makeSolid,
    bool ruled) {
    if (sectionWires.size() < 2) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Loft requires at least 2 section profiles");
    }

    try {
        std::vector<Section> sections;
        Section previous;
        for (std::size_t i = 0; i < sectionWires.size(); ++i) {
            const auto& sec = sectionWires[i];
            if (sec.isNull()) throw std::invalid_argument("Loft section is empty");
            if (sec.shape().ShapeType() == TopAbs_VERTEX) {
                if (i != 0 && i + 1 != sectionWires.size())
                    throw std::invalid_argument("Only the ends of a loft may be points");
                sections.emplace_back();
                continue;
            }
            Section loops = classifySection(sec.shape());
            if (!previous.empty()) loops = matchSection(previous, loops);
            previous = loops;
            sections.push_back(std::move(loops));
        }
        if (previous.empty() || (previous.size() > 1 && (sections.front().empty() || sections.back().empty())))
            throw std::invalid_argument("A point-ended loft requires a single contour");
        std::vector<TopoDS_Shape> parts;
        for (std::size_t j = 0; j < previous.size(); ++j) {
            BRepOffsetAPI_ThruSections loft(makeSolid, ruled, kBooleanTolerance);
            loft.SetMutableInput(false);
            loft.CheckCompatibility(true);
            for (std::size_t i = 0; i < sections.size(); ++i) {
                if (sections[i].empty()) loft.AddVertex(TopoDS::Vertex(sectionWires[i].shape()));
                else loft.AddWire(sections[i][j].wire);
            }
            loft.Build();
            if (!loft.IsDone() || loft.Shape().IsNull() || (makeSolid && !validSolidResult(loft.Shape())))
                throw std::runtime_error("Failed to loft contour " + std::to_string(j + 1));
            parts.push_back(loft.Shape());
        }
        return Result<BrepBody>::success(BrepBody(assembleSections(previous, std::move(parts), makeSolid)));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT loftSections failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

// ============================================================================
// Engineering Detail Features: Holes, Helical Thread, Blend, Chamfer, Shell, Draft, Rib
// ============================================================================

Result<BrepBody> ModelingOps::makeHoles(const BrepBody& targetBody, const HoleParams& params) {
    if (targetBody.isNull() || params.centers.empty() || !(params.diameterMm > 1e-4) ||
        params.type < HoleType::Simple || params.type > HoleType::TappedMetric ||
        !std::isfinite(params.diameterMm) || !std::all_of(params.centers.begin(), params.centers.end(), finitePoint) ||
        (!params.throughAll && (!std::isfinite(params.depthMm) || params.depthMm <= Precision::Confusion() ||
                                !std::isfinite(params.tipAngleDeg) || params.tipAngleDeg <= 0 || params.tipAngleDeg > 180)) ||
        !(params.axisDirection.lengthSq() > 1e-16) || !std::isfinite(params.axisDirection.lengthSq())) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid target body or hole parameters");
    }

    try {
        const Vec3 axisDir = params.axisDirection.normalized();
        Vec3 exitCorner;
        if (params.throughAll) {
            const auto bounds = targetBody.boundingBox();
            if (!bounds.valid()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "孔目标包围盒无效");
            // The support corner gives the farthest axial projection for all
            // eight corners, even for an oblique bore or a translated part.
            exitCorner = {axisDir.x < 0 ? bounds.minPt.x : bounds.maxPt.x,
                          axisDir.y < 0 ? bounds.minPt.y : bounds.maxPt.y,
                          axisDir.z < 0 ? bounds.minPt.z : bounds.maxPt.z};
        }

        double nominalThreadDia = params.diameterMm;
        double threadPitch = params.threadPitchMm;
        double drillDia = params.diameterMm;

        if (params.type == HoleType::TappedMetric) {
            if (!resolveMetricThread(params, nominalThreadDia, threadPitch))
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid metric thread designation or pitch");
            drillDia = StandardsDb::metricMinorDiameterMm(nominalThreadDia, threadPitch);
            if (!std::isfinite(drillDia) || drillDia <= 2 * Precision::Confusion())
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Metric thread requires a positive minor diameter");
            if (params.modelHelicalThread && (!std::isfinite(params.threadDepthMm) || params.threadDepthMm <= 0))
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Thread depth must be positive");
        }
        if (params.type == HoleType::Counterbore &&
            (!std::isfinite(params.cboreDiameterMm) || params.cboreDiameterMm <= drillDia + Precision::Confusion() ||
             !std::isfinite(params.cboreDepthMm) || params.cboreDepthMm <= Precision::Confusion() ||
             (!params.throughAll && params.cboreDepthMm > params.depthMm)))
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid counterbore diameter or depth");
        if (params.type == HoleType::Countersink &&
            (!std::isfinite(params.csinkDiameterMm) || params.csinkDiameterMm <= drillDia + Precision::Confusion() ||
             !std::isfinite(params.csinkAngleDeg) || params.csinkAngleDeg <= 0 || params.csinkAngleDeg >= 180))
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid countersink diameter or angle");

        const double drillR = drillDia * 0.5;
        const double entryPad = std::max(1.0, drillR * 0.25);
        auto boreDepth = [&](const Vec3& center) {
            return params.throughAll ? (exitCorner - center).dot(axisDir) + entryPad
                                     : params.depthMm;
        };

        ShapeList holeTools;
        for (const Vec3& center : params.centers) {
            const double cylDepth = boreDepth(center);
            if (!std::isfinite(cylDepth) || cylDepth <= 0)
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "孔轴方向未穿过目标体");
            const gp_Ax2 boreAx(toGpPnt(center - axisDir * entryPad), toGpDir(axisDir));
            TopoDS_Shape singleTool = BRepPrimAPI_MakeCylinder(boreAx, drillR, cylDepth + entryPad).Shape();

            // Conical twist-drill point tip (e.g. 118 deg) for blind holes
            if (!params.throughAll && params.tipAngleDeg < 180.0) {
                const double halfTipRad = 0.5 * params.tipAngleDeg * kPi / 180.0;
                const double tipH = drillR / std::tan(halfTipRad);
                if (!std::isfinite(tipH))
                    return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid drill tip height");
                if (tipH > Precision::Confusion()) {
                    const gp_Ax2 tipAx(toGpPnt(center + axisDir * cylDepth), toGpDir(axisDir));
                    TopoDS_Shape tipCone = BRepPrimAPI_MakeCone(tipAx, drillR, 0.0, tipH).Shape();
                    BRepAlgoAPI_Fuse fuseTip(singleTool, tipCone);
                    if (!fuseTip.IsDone() || fuseTip.Shape().IsNull())
                        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Failed to form drill point");
                    singleTool = fuseTip.Shape();
                }
            }

            // Counterbore
            if (params.type == HoleType::Counterbore) {
                const gp_Ax2 cbAx(toGpPnt(center - axisDir * entryPad), toGpDir(axisDir));
                TopoDS_Shape cbCyl =
                    BRepPrimAPI_MakeCylinder(cbAx, params.cboreDiameterMm * 0.5, params.cboreDepthMm + entryPad).Shape();
                BRepAlgoAPI_Fuse fuseCb(singleTool, cbCyl);
                if (!fuseCb.IsDone() || fuseCb.Shape().IsNull())
                    return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "沉孔刀具构造失败");
                singleTool = fuseCb.Shape();
            }

            // Countersink
            if (params.type == HoleType::Countersink) {
                const double csinkR = params.csinkDiameterMm * 0.5;
                const double halfCsinkRad = 0.5 * params.csinkAngleDeg * kPi / 180.0;
                const double csinkH = (csinkR - drillR) / std::tan(halfCsinkRad);
                if (!std::isfinite(csinkH) || csinkH <= Precision::Confusion() ||
                    (!params.throughAll && csinkH > cylDepth + Precision::Confusion()))
                    return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Countersink exceeds available hole depth");
                const gp_Ax2 csConeAx(toGpPnt(center), toGpDir(axisDir));
                TopoDS_Shape csCone = BRepPrimAPI_MakeCone(csConeAx, csinkR, drillR, csinkH).Shape();
                const gp_Ax2 csPadAx(toGpPnt(center - axisDir * entryPad), toGpDir(axisDir));
                TopoDS_Shape csPad = BRepPrimAPI_MakeCylinder(csPadAx, csinkR, entryPad).Shape();
                ShapeList args, tools;
                args.Append(singleTool);
                tools.Append(csCone);
                tools.Append(csPad);
                BRepAlgoAPI_Fuse fuseCs;
                fuseCs.SetArguments(args);
                fuseCs.SetTools(tools);
                fuseCs.Build();
                if (!fuseCs.IsDone() || fuseCs.Shape().IsNull())
                    return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Failed to form countersink tool");
                singleTool = fuseCs.Shape();
            }

            holeTools.Append(singleTool);
        }

        ShapeList cutArgs;
        cutArgs.Append(targetBody.shape());
        BRepAlgoAPI_Cut cutOp;
        cutOp.SetArguments(cutArgs);
        cutOp.SetTools(holeTools);
        cutOp.SetRunParallel(true);
        cutOp.SetNonDestructive(true);
        cutOp.SetFuzzyValue(kBooleanTolerance);
        cutOp.Build();
        const auto cutShape = checkedBoolean(cutOp, targetBody.solidCount() > 0);
        if (cutShape.IsNull() || (targetBody.solidCount() && !(shapeVolume(cutShape) < shapeVolume(targetBody.shape()))))
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Hole tools did not remove valid material");
        BrepBody resultBody(cutShape);

        // Optional authentic 3D helical threads for TappedMetric holes
        if (params.type == HoleType::TappedMetric && params.modelHelicalThread) {
            const Vec3 xHint = (std::abs(axisDir.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
            const Vec3 xAxis = (xHint - axisDir * xHint.dot(axisDir)).normalized();
            const Vec3 yAxis = axisDir.cross(xAxis).normalized();

            for (const Vec3& center : params.centers) {
                const double thLen = std::min(boreDepth(center), params.threadDepthMm);
                CoordinateSystem thCsys{center, xAxis, yAxis, axisDir};
                auto thRes = cutHelicalThread(resultBody, thCsys, nominalThreadDia, threadPitch, thLen, true);
                if (!thRes.ok()) return thRes;
                resultBody = std::move(*thRes.value);
            }
        }

        return Result<BrepBody>::success(std::move(resultBody));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeHoles failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> ModelingOps::cutHelicalThread(
    const BrepBody& targetBody,
    const CoordinateSystem& axisCsys,
    double nominalDiaMm,
    double pitchMm,
    double lengthMm,
    bool internalThread) {
    const double minorDiaMm = StandardsDb::metricMinorDiameterMm(nominalDiaMm, pitchMm);
    if (targetBody.isNull() || !std::isfinite(minorDiaMm) || minorDiaMm <= 2 * Precision::Confusion() ||
        pitchMm <= Precision::Confusion() || !std::isfinite(lengthMm) || lengthMm <= pitchMm * 0.25 ||
        !finitePoint(axisCsys.origin) || !validDirection(axisCsys.zAxis) ||
        !validDirection(axisCsys.zAxis.cross(axisCsys.xAxis))) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid helical thread parameters");
    }

    try {
        const double rMajor = nominalDiaMm * 0.5;
        const double rMinor = minorDiaMm * 0.5;

        // Start 0.5 pitch before origin so thread lead-in cuts cleanly across entry plane
        const Vec3 zDir = axisCsys.zAxis.normalized();
        const Vec3 xDir = (axisCsys.xAxis - zDir * axisCsys.xAxis.dot(zDir)).normalized();
        const Vec3 yDir = zDir.cross(xDir).normalized();
        const Vec3 startOrigin = axisCsys.origin - zDir * (0.5 * pitchMm);
        const double totalLen = lengthMm + 0.5 * pitchMm;
        const double turns = totalLen / pitchMm;
        if (!std::isfinite(turns) || std::ceil(turns / 4.0) > std::numeric_limits<int>::max())
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Thread turn count is out of range");

        const CoordinateSystem helixFrame{startOrigin, xDir, yDir, zDir};
        const double spineR = internalThread ? rMinor : rMajor;
        occ::handle<Geom_CylindricalSurface> cylSurf =
            new Geom_CylindricalSurface(toGpAx3(helixFrame), spineR);

        // Build helix wire in chunks of <= 4 turns so BSpline 3D approximation stays ultra-accurate
        BRepBuilderAPI_MakeWire helixWireBuilder;
        const int numSegments = std::max(1, static_cast<int>(std::ceil(turns / 4.0)));
        const double turnsPerSeg = turns / numSegments;

        for (int s = 0; s < numSegments; ++s) {
            const double u0 = (s * turnsPerSeg) * 2.0 * kPi;
            const double v0 = (s * turnsPerSeg) * pitchMm;
            const double u1 = ((s + 1) * turnsPerSeg) * 2.0 * kPi;
            const double v1 = ((s + 1) * turnsPerSeg) * pitchMm;

            GC_MakeSegment2d seg2d(gp_Pnt2d(u0, v0), gp_Pnt2d(u1, v1));
            if (!seg2d.IsDone())
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Invalid helix segment");
            BRepBuilderAPI_MakeEdge edgeMaker(seg2d.Value(), cylSurf);
            if (!edgeMaker.IsDone() || !BRepLib::BuildCurve3d(edgeMaker.Edge(), 1e-6, GeomAbs_C1, 14, 0))
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct helix edge");
            helixWireBuilder.Add(edgeMaker.Edge());
            if (!helixWireBuilder.IsDone())
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Disconnected helix segments");
        }

        const TopoDS_Wire helixWire = helixWireBuilder.Wire();

        // Build ISO 60 deg trapezoidal/triangular cutter section in (xDir, zDir) meridian plane at U = 0, V = 0
        // Extend the flanks past the bore without changing their 60-degree angle.
        const double clearance = internalThread ? std::min(0.08 * pitchMm, 0.5 * rMinor) : 0.08 * pitchMm;
        const double halfCrestZ = pitchMm / 16.0;
        const double halfBaseZ = halfCrestZ + (rMajor - rMinor + clearance) / std::sqrt(3.0);

        std::vector<gp_Pnt> profPts;
        if (internalThread) {
            const double rInnerClear = rMinor - clearance;
            const double rOuterCrest = rMajor;
            profPts = {
                toGpPnt(helixFrame.origin + xDir * rInnerClear - zDir * halfBaseZ),
                toGpPnt(helixFrame.origin + xDir * rOuterCrest - zDir * halfCrestZ),
                toGpPnt(helixFrame.origin + xDir * rOuterCrest + zDir * halfCrestZ),
                toGpPnt(helixFrame.origin + xDir * rInnerClear + zDir * halfBaseZ),
            };
        } else {
            const double rOuterClear = rMajor + clearance;
            const double rInnerRoot = rMinor;
            profPts = {
                toGpPnt(helixFrame.origin + xDir * rOuterClear - zDir * halfBaseZ),
                toGpPnt(helixFrame.origin + xDir * rInnerRoot - zDir * halfCrestZ),
                toGpPnt(helixFrame.origin + xDir * rInnerRoot + zDir * halfCrestZ),
                toGpPnt(helixFrame.origin + xDir * rOuterClear + zDir * halfBaseZ),
            };
        }

        BRepBuilderAPI_MakePolygon poly;
        for (const gp_Pnt& p : profPts) {
            poly.Add(p);
        }
        poly.Close();
        const TopoDS_Wire sectionWire = poly.Wire();

        // Sweep with Fixed BiNormal = helix axis so section stays upright in radial-axial plane!
        BRepOffsetAPI_MakePipeShell pipeShell(helixWire);
        pipeShell.SetMode(toGpDir(zDir));
        pipeShell.Add(sectionWire, false, false);
        pipeShell.Build();
        if (!pipeShell.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to sweep helical thread coil");
        }
        if (!pipeShell.MakeSolid() || !validSolidResult(pipeShell.Shape()))
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Invalid helical thread cutter");

        ShapeList args, tools;
        args.Append(targetBody.shape());
        tools.Append(pipeShell.Shape());

        BRepAlgoAPI_Cut cutOp;
        cutOp.SetArguments(args);
        cutOp.SetTools(tools);
        cutOp.SetRunParallel(true);
        cutOp.SetNonDestructive(true);
        cutOp.SetFuzzyValue(kBooleanTolerance);
        cutOp.Build();
        const auto cutShape = checkedBoolean(cutOp, true, false);
        if (cutShape.IsNull() || !(shapeVolume(cutShape) < shapeVolume(targetBody.shape())))
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Helical cut did not remove valid material");
        return Result<BrepBody>::success(BrepBody(cutShape));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT cutHelicalThread failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> ModelingOps::edgeBlend(const BrepBody& targetBody, const std::vector<EdgeBlendItem>& items) {
    if (targetBody.isNull() || items.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "EdgeBlend requires valid body and edge items");
    }

    try {
        BRepFilletAPI_MakeFillet mkFillet(targetBody.shape());
        const int nEdges = targetBody.edgeCount();
        for (const EdgeBlendItem& item : items) {
            const double r1 = item.radiusStartMm, r2 = item.radiusEndMm;
            if (item.edgeIndex < 1 || item.edgeIndex > nEdges || !std::isfinite(r1) || !std::isfinite(r2) ||
                r1 <= Precision::Confusion() || r2 <= Precision::Confusion())
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid blend edge or radius");
            const TopoDS_Edge& e = targetBody.edgeAt(item.edgeIndex);
            if (std::abs(r1 - r2) <= 1e-6) {
                mkFillet.Add(r1, e);
            } else {
                mkFillet.Add(r1, r2, e);
            }
        }

        mkFillet.Build();
        if (!mkFillet.IsDone() || mkFillet.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::FilletFailed, "OCCT BRepFilletAPI_MakeFillet failed");
        }
        return Result<BrepBody>::success(BrepBody(mkFillet.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::FilletFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT edgeBlend failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::FilletFailed, e.what());
    }
}

Result<BrepBody> ModelingOps::chamferEdges(const BrepBody& targetBody, const ChamferParams& params) {
    if (targetBody.isNull() || params.edgeIndices.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Chamfer requires valid body and edge indices");
    }

    try {
        ShapeAncestorsMap edgeToFaces;
        TopExp::MapShapesAndAncestors(targetBody.shape(), TopAbs_EDGE, TopAbs_FACE, edgeToFaces);

        BRepFilletAPI_MakeChamfer mkChamfer(targetBody.shape());
        const int nEdges = targetBody.edgeCount();
        const double d1 = params.distance1Mm, d2 = params.distance2Mm;
        if (!std::isfinite(d1) || d1 <= Precision::Confusion() ||
            (params.mode == ChamferMode::TwoDistances && (!std::isfinite(d2) || d2 <= Precision::Confusion())) ||
            (params.mode == ChamferMode::OffsetAndAngle && !(params.angleDeg > 0 && params.angleDeg < 90)))
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid chamfer distances or angle");
        const double angRad = params.angleDeg * kPi / 180.0;

        for (const int idx : params.edgeIndices) {
            if (idx < 1 || idx > nEdges)
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid chamfer edge index");
            const TopoDS_Edge& e = targetBody.edgeAt(idx);

            TopoDS_Face refFace;
            if (edgeToFaces.Contains(e) && !edgeToFaces.FindFromKey(e).IsEmpty()) {
                refFace = TopoDS::Face(edgeToFaces.FindFromKey(e).First());
            }

            if (params.mode != ChamferMode::Symmetric && refFace.IsNull())
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Chamfer edge has no reference face");
            switch (params.mode) {
                case ChamferMode::Symmetric: mkChamfer.Add(d1, e); break;
                case ChamferMode::TwoDistances: mkChamfer.Add(d1, d2, e, refFace); break;
                case ChamferMode::OffsetAndAngle: mkChamfer.AddDA(d1, angRad, e, refFace); break;
                default: return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid chamfer mode");
            }
        }

        mkChamfer.Build();
        if (!mkChamfer.IsDone() || mkChamfer.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::FilletFailed, "OCCT BRepFilletAPI_MakeChamfer failed");
        }
        return Result<BrepBody>::success(BrepBody(mkChamfer.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::FilletFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT chamferEdges failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::FilletFailed, e.what());
    }
}

Result<BrepBody> ModelingOps::shellSolid(const BrepBody& targetBody, const ShellParams& params) {
    if (targetBody.isNull() || !std::isfinite(params.defaultThicknessMm) ||
        std::abs(params.defaultThicknessMm) <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Shell requires valid solid and non-zero thickness");
    }

    try {
        // In ShellParams: positive = inward hollow; in OCCT Offset: negative = inward!
        const double occtOffset = -params.defaultThicknessMm;
        const int nFaces = targetBody.faceCount();

        ShapeList closingFaces;
        std::set<int> openings;
        for (const int index : params.openFaceIndices) {
            if (index < 1 || index > nFaces)
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid shell opening face");
            if (openings.insert(index).second) closingFaces.Append(targetBody.faceAt(index));
        }
        for (const auto& [index, thickness] : params.customFaceThicknesses) {
            if (index < 1 || index > nFaces || openings.contains(index) ||
                !std::isfinite(thickness) || std::abs(thickness) <= Precision::Confusion())
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid shell thickness or face");
        }

        // Closed hollow cavity (no pierced faces)
        if (closingFaces.IsEmpty() && params.customFaceThicknesses.empty()) {
            BRepOffsetAPI_MakeOffsetShape innerMaker;
            innerMaker.PerformByJoin(
                targetBody.shape(),
                occtOffset,
                1e-4,
                BRepOffset_Skin,
                false,
                false,
                GeomAbs_Intersection,
                true);
            if (!innerMaker.IsDone()) {
                innerMaker.PerformByJoin(
                    targetBody.shape(),
                    occtOffset,
                    1e-4,
                    BRepOffset_Skin,
                    false,
                    false,
                    GeomAbs_Arc,
                    true);
            }
            if (!innerMaker.IsDone()) {
                return Result<BrepBody>::failure(ErrorCode::ShellFailed, "Failed to compute closed hollow core");
            }
            if (occtOffset < 0.0) {
                return booleanOp(targetBody, BrepBody(innerMaker.Shape()), BooleanMode::Subtract);
            }
            return booleanOp(BrepBody(innerMaker.Shape()), targetBody, BooleanMode::Subtract);
        }

        // Multi-thickness shell via BRepOffset_MakeOffset
        if (!params.customFaceThicknesses.empty()) {
            for (const GeomAbs_JoinType joinType : {GeomAbs_Intersection, GeomAbs_Arc}) {
                try {
                    BRepOffset_MakeOffset mkThick;
                    mkThick.Initialize(
                        targetBody.shape(),
                        occtOffset,
                        1e-4,
                        BRepOffset_Skin,
                        false,
                        false,
                        joinType,
                        true,
                        true);
                    for (ShapeList::Iterator it(closingFaces); it.More(); it.Next()) {
                        mkThick.AddFace(TopoDS::Face(it.Value()));
                    }
                    for (const auto& [fIdx, customT] : params.customFaceThicknesses) {
                        mkThick.SetOffsetOnFace(targetBody.faceAt(fIdx), -customT);
                    }
                    mkThick.MakeThickSolid();
                    if (mkThick.IsDone() && !mkThick.Shape().IsNull()) {
                        return Result<BrepBody>::success(BrepBody(mkThick.Shape()));
                    }
                } catch (const Standard_Failure&) {
                }
            }
            return Result<BrepBody>::failure(ErrorCode::ShellFailed, "Multi-thickness shell failed");
        }

        // Standard uniform shell: try crisp Intersection join first, then Arc fallback
        for (const GeomAbs_JoinType joinType : {GeomAbs_Intersection, GeomAbs_Arc}) {
            try {
                BRepOffsetAPI_MakeThickSolid mkShell;
                mkShell.MakeThickSolidByJoin(
                    targetBody.shape(),
                    closingFaces,
                    occtOffset,
                    1e-4,
                    BRepOffset_Skin,
                    false,
                    false,
                    joinType,
                    true);
                if (mkShell.IsDone() && !mkShell.Shape().IsNull()) {
                    return Result<BrepBody>::success(BrepBody(mkShell.Shape()));
                }
            } catch (const Standard_Failure&) {
            }
        }

        return Result<BrepBody>::failure(ErrorCode::ShellFailed, "OCCT MakeThickSolidByJoin failed");
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::ShellFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT shellSolid failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::ShellFailed, e.what());
    }
}

Result<BrepBody> ModelingOps::draftFaces(const BrepBody& targetBody, const DraftFaceParams& params) {
    if (targetBody.isNull() || params.faceIndices.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Draft requires valid body and face indices");
    }
    using R = Result<BrepBody>;
    if (!validDirection(params.pullDirection) || !validDirection(params.neutralPlane.zAxis) ||
        !finitePoint(params.neutralPlane.origin) || !std::isfinite(params.angleDeg) || std::abs(params.angleDeg) >= 90)
        return R::failure(ErrorCode::InvalidInput, "Invalid draft plane, direction or angle");
    for (int index : params.faceIndices) {
        if (index < 1 || index > targetBody.faceCount())
            return R::failure(ErrorCode::InvalidInput, "Draft face index out of range: " + std::to_string(index));
    }
    if (std::abs(params.angleDeg) <= 1e-6) return R::success(targetBody);

    try {
        BRepOffsetAPI_DraftAngle draftAlgo(targetBody.shape());
        const gp_Dir pullDir = toGpDir(params.pullDirection);
        const gp_Pln neutralPln(toGpPnt(params.neutralPlane.origin), toGpDir(params.neutralPlane.zAxis));
        const double angRad = params.angleDeg * kPi / 180.0;
        ShapeIndexedMap applied;
        for (int index : params.faceIndices) {
            const auto& face = targetBody.faceAt(index);
            if (applied.Contains(face)) continue; // Already included by tangent propagation.
            const std::string label = "Draft face " + std::to_string(index);
            const BRepAdaptor_Surface surface(face);
            if (surface.GetType() != GeomAbs_Plane && surface.GetType() != GeomAbs_Cylinder &&
                surface.GetType() != GeomAbs_Cone)
                return R::failure(ErrorCode::InvalidInput, label + " has an unsupported surface");
            if (surface.GetType() == GeomAbs_Plane &&
                surface.Plane().Axis().Direction().IsParallel(neutralPln.Axis().Direction(), Precision::Angular()))
                return R::failure(ErrorCode::InvalidInput, label + " is parallel to the neutral plane");
            try {
                draftAlgo.Add(face, pullDir, angRad, neutralPln);
                if (!draftAlgo.AddDone())
                    return R::failure(ErrorCode::InvalidInput, label + " rejected by the draft builder");
                for (const auto& modified : draftAlgo.ModifiedFaces()) applied.Add(modified);
                if (!applied.Contains(face))
                    return R::failure(ErrorCode::InvalidInput, label + " was not included in the draft");
            } catch (const Standard_Failure& e) {
                return R::failure(ErrorCode::DegenerateGeometry,
                                  label + ": " + (e.GetMessageString() ? e.GetMessageString() : "draft failed"));
            }
        }
        draftAlgo.Build();
        if (!draftAlgo.IsDone() || draftAlgo.Shape().IsNull()) {
            const auto& problem = draftAlgo.ProblematicShape();
            for (int index : params.faceIndices)
                if (targetBody.faceAt(index).IsSame(problem))
                    return R::failure(ErrorCode::DegenerateGeometry, "Failed to draft face " + std::to_string(index));
            return R::failure(ErrorCode::DegenerateGeometry, "Could not rebuild all requested draft faces");
        }
        BrepBody result(draftAlgo.Shape());
        if (result.solidCount() != targetBody.solidCount() ||
            (targetBody.solidCount() ? !validSolidResult(result.shape()) : !BRepCheck_Analyzer(result.shape()).IsValid()))
            return R::failure(ErrorCode::DegenerateGeometry, "Draft collapsed or invalidated the input geometry");
        return R::success(std::move(result));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT draftFaces failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::makeRib(
    const BrepBody& targetBody,
    const CoordinateSystem& sketchPlane,
    const std::vector<Vec2>& openSpinePointsUV,
    double thicknessMm,
    double depthMm) {
    if (targetBody.isNull() || openSpinePointsUV.size() < 2 || !std::isfinite(thicknessMm + depthMm) ||
        thicknessMm <= 1e-4 || depthMm <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid Rib spine, thickness, or depth");
    }

    try {
        std::vector<Vec2> spine;
        spine.reserve(openSpinePointsUV.size());
        for (const Vec2& p : openSpinePointsUV) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y))
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Nonfinite rib spine point");
            if (spine.empty() || (p - spine.back()).length() > 1e-6) {
                spine.push_back(p);
            }
        }
        if (spine.size() < 2) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Rib spine has fewer than 2 distinct points");
        }

        // Compute mitered left/right offset chains of +-halfT in sketchPlane UV space
        const double halfT = 0.5 * thicknessMm;
        const std::size_t nPts = spine.size();
        std::vector<Vec2> segNormals(nPts - 1);
        for (std::size_t i = 0; i + 1 < nPts; ++i) {
            const Vec2 dir = (spine[i + 1] - spine[i]).normalized();
            segNormals[i] = Vec2{-dir.y, dir.x};
        }

        std::vector<Vec2> leftPts(nPts);
        std::vector<Vec2> rightPts(nPts);
        for (std::size_t i = 0; i < nPts; ++i) {
            Vec2 miterN;
            double scale = 1.0;
            if (i == 0) {
                miterN = segNormals[0];
            } else if (i == nPts - 1) {
                miterN = segNormals[nPts - 2];
            } else {
                const Vec2 sumN = segNormals[i - 1] + segNormals[i];
                if (sumN.lengthSq() > 1e-8) {
                    miterN = sumN.normalized();
                    const double denom = std::max(0.25, miterN.dot(segNormals[i]));
                    scale = std::min(3.0, 1.0 / denom);
                } else {
                    miterN = segNormals[i];
                }
            }
            leftPts[i] = spine[i] + miterN * (halfT * scale);
            rightPts[i] = spine[i] - miterN * (halfT * scale);
        }

        std::vector<Vec2> webLoop;
        webLoop.reserve(nPts * 2);
        for (std::size_t i = 0; i < nPts; ++i) {
            webLoop.push_back(leftPts[i]);
        }
        for (std::size_t i = nPts; i > 0; --i) {
            webLoop.push_back(rightPts[i - 1]);
        }

        auto faceRes = makePlanarProfileFace(sketchPlane, {webLoop});
        if (!faceRes.ok()) {
            return faceRes;
        }

        // Test extruding into -zAxis vs +zAxis to pick whichever penetrates targetBody
        const Vec3 zNorm = sketchPlane.zAxis.normalized();
        BRepPrimAPI_MakePrism prismNeg(faceRes.value->shape(), toGpVec(-zNorm * depthMm), true);
        BRepPrimAPI_MakePrism prismPos(faceRes.value->shape(), toGpVec(zNorm * depthMm), true);

        double overlapNeg = 0.0;
        double overlapPos = 0.0;
        if (prismNeg.IsDone()) {
            BRepAlgoAPI_Common comNeg(targetBody.shape(), prismNeg.Shape());
            if (comNeg.IsDone()) {
                overlapNeg = shapeVolume(comNeg.Shape());
            }
        }
        if (prismPos.IsDone()) {
            BRepAlgoAPI_Common comPos(targetBody.shape(), prismPos.Shape());
            if (comPos.IsDone()) {
                overlapPos = shapeVolume(comPos.Shape());
            }
        }

        TopoDS_Shape chosenRib;
        if (overlapNeg >= overlapPos && prismNeg.IsDone()) {
            chosenRib = prismNeg.Shape();
        } else if (prismPos.IsDone()) {
            chosenRib = prismPos.Shape();
        } else {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to extrude rib web");
        }

        return booleanOp(targetBody, BrepBody(chosenRib), BooleanMode::Unite);
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeRib failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

// ============================================================================
// Boolean, Split, Pattern, Mirror & Uniform Scale
// ============================================================================

Result<BrepBody> ModelingOps::booleanOp(
    const BrepBody& targetBody,
    const BrepBody& toolBody,
    BooleanMode mode) {
    if (targetBody.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Boolean target body is null");
    }
    if (mode == BooleanMode::None) {
        return Result<BrepBody>::success(targetBody);
    }
    if (toolBody.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Boolean tool body is null");
    }

    try {
        ShapeList args;
        ShapeList tools;
        args.Append(targetBody.shape());
        tools.Append(toolBody.shape());

        const bool requireSolid = targetBody.solidCount() > 0 && toolBody.solidCount() > 0;
        auto execWithFuzzyFallback = [&](auto makeOp) -> Result<BrepBody> {
            for (const double tolerance : {kBooleanTolerance, kMaxBooleanTolerance}) {
                try {
                    auto op = makeOp();
                    op.SetArguments(args);
                    op.SetTools(tools);
                    op.SetRunParallel(true);
                    op.SetNonDestructive(true);
                    op.SetFuzzyValue(tolerance);
                    op.Build();
                    // Feature replay uses the empty difference to distinguish
                    // material addition from removal. Preserve true empty sets
                    // on the first pass, never accept one on a fuzzy retry.
                    if (tolerance == kBooleanTolerance && mode != BooleanMode::Unite &&
                        op.IsDone() && !op.HasErrors() && !op.Shape().IsNull() &&
                        op.Shape().ShapeType() == TopAbs_COMPOUND && op.Shape().NbChildren() == 0)
                        return Result<BrepBody>::success(BrepBody(op.Shape()));
                    auto result = checkedBoolean(op, requireSolid);
                    if (!result.IsNull()) return Result<BrepBody>::success(BrepBody(result));
                    // A genuine empty intersection or complete subtraction must
                    // not become material simply by changing the tolerance.
                    if (requireSolid && op.IsDone() && !op.Shape().IsNull() &&
                        !TopExp_Explorer(op.Shape(), TopAbs_SOLID).More()) break;
                } catch (const Standard_Failure&) {
                    if (tolerance == kMaxBooleanTolerance) throw;
                }
            }
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed,
                "Boolean produced an empty or invalid result within the 0.00005 mm tolerance limit");
        };

        switch (mode) {
            case BooleanMode::Unite:
                return execWithFuzzyFallback([] { return BRepAlgoAPI_Fuse(); });
            case BooleanMode::Subtract:
                return execWithFuzzyFallback([] { return BRepAlgoAPI_Cut(); });
            case BooleanMode::Intersect:
                return execWithFuzzyFallback([] { return BRepAlgoAPI_Common(); });
            case BooleanMode::None:
                return Result<BrepBody>::success(targetBody);
        }
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Unknown BooleanMode");
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT booleanOp failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<std::vector<BrepBody>> ModelingOps::splitBodyByPlane(
    const BrepBody& targetBody,
    const CoordinateSystem& splitPlane) {
    if (targetBody.isNull()) {
        return Result<std::vector<BrepBody>>::failure(ErrorCode::InvalidInput, "Split target body is null");
    }

    try {
        const BoundingBox3D bbox = targetBody.boundingBox();
        const double halfSpan = std::max(500.0, bbox.diagonal() * 5.0);
        const Vec2 centerUV = splitPlane.projectToUV(bbox.center());

        const gp_Pln pln(toGpAx3(splitPlane));
        BRepBuilderAPI_MakeFace cutterMaker(
            pln,
            centerUV.x - halfSpan,
            centerUV.x + halfSpan,
            centerUV.y - halfSpan,
            centerUV.y + halfSpan);
        if (!cutterMaker.IsDone()) {
            return Result<std::vector<BrepBody>>::failure(
                ErrorCode::DegenerateGeometry,
                "Failed to build splitting plane face");
        }

        ShapeList args;
        ShapeList tools;
        args.Append(targetBody.shape());
        tools.Append(cutterMaker.Face());

        BRepAlgoAPI_Splitter splitter;
        splitter.SetArguments(args);
        splitter.SetTools(tools);
        splitter.SetRunParallel(true);
        splitter.SetNonDestructive(true);
        splitter.SetFuzzyValue(kBooleanTolerance);
        splitter.Build();
        std::vector<BrepBody> pieces;
        if (splitter.IsDone() && !splitter.Shape().IsNull()) {
            const TopoDS_Shape& splitResult = splitter.Shape();
            if (targetBody.solidCount() > 0) {
                ShapeIndexedMap solids;
                TopExp::MapShapes(splitResult, TopAbs_SOLID, solids);
                for (int i = 1; i <= solids.Extent(); ++i) {
                    const TopoDS_Shape& sol = solids.FindKey(i);
                    if (shapeVolume(sol) > 1e-6) {
                        pieces.emplace_back(unifySameDomainSafe(sol));
                    }
                }
            } else if (targetBody.faceCount() > 0) {
                ShapeIndexedMap shells;
                TopExp::MapShapes(splitResult, TopAbs_SHELL, shells);
                if (shells.Extent() > 0) {
                    for (int i = 1; i <= shells.Extent(); ++i) {
                        pieces.emplace_back(shells.FindKey(i));
                    }
                } else {
                    ShapeIndexedMap faces;
                    TopExp::MapShapes(splitResult, TopAbs_FACE, faces);
                    for (int i = 1; i <= faces.Extent(); ++i) {
                        pieces.emplace_back(faces.FindKey(i));
                    }
                }
            } else {
                ShapeIndexedMap edges;
                TopExp::MapShapes(splitResult, TopAbs_EDGE, edges);
                for (int i = 1; i <= edges.Extent(); ++i) {
                    pieces.emplace_back(edges.FindKey(i));
                }
            }
        }

        // Half-space box boolean fallback if BRepAlgoAPI_Splitter failed on a solid
        if (pieces.empty() && targetBody.solidCount() > 0) {
            const Vec3 zNorm = splitPlane.zAxis.normalized();
            const Vec3 xNorm = (splitPlane.xAxis - zNorm * splitPlane.xAxis.dot(zNorm)).normalized();
            for (double sideSign : {-1.0, 1.0}) {
                const double zStart = (sideSign < 0.0) ? -halfSpan : 0.0;
                const Vec3 corner = splitPlane.toWorld({centerUV.x - halfSpan, centerUV.y - halfSpan}, zStart);
                BRepPrimAPI_MakeBox halfBox(gp_Ax2(toGpPnt(corner), toGpDir(zNorm), toGpDir(xNorm)),
                                            2.0 * halfSpan, 2.0 * halfSpan, halfSpan);
                BRepAlgoAPI_Common comOp(targetBody.shape(), halfBox.Shape());
                if (comOp.IsDone() && !comOp.Shape().IsNull()) {
                    ShapeIndexedMap solids;
                    TopExp::MapShapes(comOp.Shape(), TopAbs_SOLID, solids);
                    for (int i = 1; i <= solids.Extent(); ++i) {
                        const TopoDS_Shape& sol = solids.FindKey(i);
                        if (shapeVolume(sol) > 1e-6) {
                            pieces.emplace_back(unifySameDomainSafe(sol));
                        }
                    }
                }
            }
        }

        if (pieces.empty()) {
            return Result<std::vector<BrepBody>>::failure(ErrorCode::BooleanFailed, "Split plane produced no valid pieces");
        }
        return Result<std::vector<BrepBody>>::success(std::move(pieces));
    } catch (const Standard_Failure& e) {
        return Result<std::vector<BrepBody>>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT splitBodyByPlane failure");
    } catch (const std::exception& e) {
        return Result<std::vector<BrepBody>>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

std::vector<RigidTransform> ModelingOps::computePatternTransforms(const PatternParams& params) {
    std::vector<RigidTransform> transforms;
    if (params.type == PatternParams::Type::Linear) {
        if (!std::isfinite(params.pitch1Mm) || !std::isfinite(params.pitch2Mm) ||
            (params.count1 > 1 && !validDirection(params.dir1)) ||
            (params.count2 > 1 && !validDirection(params.dir2))) return {};
        const Vec3 step1 = params.dir1.normalized() * params.pitch1Mm;
        const Vec3 step2 = params.dir2.normalized() * params.pitch2Mm;
        for (int i = 0; i < std::max(1, params.count1); ++i)
            for (int j = 0; j < std::max(1, params.count2); ++j)
                transforms.push_back(RigidTransform::translation(step1 * i + step2 * j));
    } else if (params.type == PatternParams::Type::Circular) {
        if (!validDirection(params.axisDir) || !finitePoint(params.axisOrigin) || !std::isfinite(params.spanAngleDeg))
            return {};
        const int count = std::max(1, params.circularCount);
        const bool full = std::abs(std::abs(params.spanAngleDeg) - 360.0) < 1e-4;
        const double step = params.spanAngleDeg * kPi / (180.0 * (full ? count : std::max(1, count - 1)));
        for (int i = 0; i < count; ++i)
            transforms.push_back(RigidTransform::axisAngle(params.axisOrigin, params.axisDir, step * i));
    } else if (params.type == PatternParams::Type::AlongCurve) {
        if (params.pathWireOrEdge.isNull() || params.pathCount < 1) return {};
        try {
            const TopoDS_Wire wire = extractSingleWire(params.pathWireOrEdge.shape());
            if (wire.IsNull()) return {};
            BRepAdaptor_CompCurve curve(wire, true);
            const double length = GCPnts_AbscissaPoint::Length(curve);
            if (length <= Precision::Confusion()) return {};
            const int intervals = BRep_Tool::IsClosed(wire) ? params.pathCount : std::max(1, params.pathCount - 1);
            RigidTransform seedFrame;
            Vec3 previousNormal;
            for (int i = 0; i < params.pathCount; ++i) {
                double u = curve.FirstParameter();
                if (i == intervals) u = curve.LastParameter();
                else if (i) {
                    GCPnts_AbscissaPoint point(1e-7, curve, length * i / intervals, u);
                    if (!point.IsDone()) return {};
                    u = point.Parameter();
                }
                RigidTransform frame;
                frame.trans = toVec3(curve.Value(u));
                if (params.alignToCurveTangent) {
                    gp_Pnt pt;
                    gp_Vec d1, d2;
                    curve.D2(u, pt, d1, d2);
                    if (d1.Magnitude() <= Precision::Confusion()) return {};
                    const Vec3 t = Vec3{d1.X(), d1.Y(), d1.Z()}.normalized();
                    Vec3 n{d2.X(), d2.Y(), d2.Z()};
                    n = n - t * n.dot(t);
                    if (n.lengthSq() < 1e-16) {
                        n = previousNormal - t * previousNormal.dot(t);
                        if (n.lengthSq() < 1e-16) {
                            const Vec3 up = std::abs(t.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{0, 1, 0};
                            n = up - t * up.dot(t);
                        }
                    }
                    n = n.normalized();
                    const Vec3 b = t.cross(n);
                    frame.rot = {t.x, n.x, b.x, t.y, n.y, b.y, t.z, n.z, b.z};
                    previousNormal = n;
                }
                if (!i) seedFrame = frame;
                transforms.push_back(i ? frame.compose(seedFrame.inverse()) : RigidTransform::identity());
            }
        } catch (const Standard_Failure&) { return {}; }
    }
    return transforms;
}

namespace {

Result<BrepBody> featureVolume(const BrepBody& host, const BrepBody& tool, BooleanMode mode) {
    using R = Result<BrepBody>;
    if (!host.solidCount() || (mode != BooleanMode::Subtract && mode != BooleanMode::Unite))
        return R::failure(ErrorCode::InvalidInput, "Feature placement requires a solid host and its material sign");
    if (tool.solidCount()) return R::success(tool);
    if (!tool.faceCount()) return R::failure(ErrorCode::InvalidInput, "Feature has no tool volume or selected faces");
    std::vector<int> faces;
    for (int i = 1; i <= tool.faceCount(); ++i) {
        int index = 0;
        for (int j = 1; j <= host.faceCount(); ++j)
            if (tool.faceAt(i).IsSame(host.faceAt(j))) { index = j; break; }
        if (!index) {
            const auto ref = tool.makeFaceRef(i);
            index = host.resolveFaceRef(ref);
            if (index < 1) return R::failure(ErrorCode::InvalidInput, "Feature face is missing from host");
            const auto candidate = host.makeFaceRef(index);
            if (candidate.surfKind != ref.surfKind || (candidate.centroid - ref.centroid).length() > 1e-5 ||
                std::abs(candidate.characteristicSize - ref.characteristicSize) > 1e-5 * std::max(1.0, ref.characteristicSize))
                return R::failure(ErrorCode::InvalidInput, "Feature face does not match its host");
        }
        faces.push_back(index);
    }
    auto healed = SyncModelingOps::deleteFacesAndHeal(host, faces);
    if (!healed.ok()) return healed;
    auto delta = mode == BooleanMode::Subtract ? ModelingOps::booleanOp(*healed.value, host, BooleanMode::Subtract)
                                               : ModelingOps::booleanOp(host, *healed.value, BooleanMode::Subtract);
    if (delta.ok() && !delta.value->solidCount()) return R::failure(ErrorCode::InvalidInput, "Empty feature volume");
    return delta;
}

} // namespace

Result<BrepBody> ModelingOps::patternFeatureToolOnBody(const BrepBody& hostBody, const BrepBody& tool,
                                                       BooleanMode mode, const PatternParams& params) {
    auto volume = featureVolume(hostBody, tool, mode);
    if (!volume.ok()) return volume;
    const auto transforms = computePatternTransforms(params);
    if (transforms.empty()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid pattern path or placements");
    auto body = Result<BrepBody>::success(hostBody);
    for (size_t i = 0; i < transforms.size() && body.ok(); ++i) {
        const auto instance = i ? volume.value->transformed(transforms[i]) : *volume.value;
        body = booleanOp(*body.value, instance, mode);
    }
    return body;
}

Result<BrepBody> ModelingOps::mirrorFeatureToolOnBody(const BrepBody& hostBody, const BrepBody& tool,
                                                      BooleanMode mode, const CoordinateSystem& plane) {
    auto volume = featureVolume(hostBody, tool, mode);
    if (!volume.ok()) return volume;
    auto reflected = mirrorBody(*volume.value, plane);
    return reflected.ok() ? booleanOp(hostBody, *reflected.value, mode) : reflected;
}

Result<BrepBody> ModelingOps::patternBody(
    const BrepBody& seedBody,
    const PatternParams& params,
    bool uniteInstances) {
    if (seedBody.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Pattern seed body is null");
    }

    try {
        std::vector<TopoDS_Shape> instances;

        const auto transforms = computePatternTransforms(params);
        if (transforms.empty()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid pattern path or placements");
        instances.push_back(seedBody.shape());
        for (size_t i = 1; i < transforms.size(); ++i)
            instances.push_back(seedBody.transformed(transforms[i]).shape());

        if (instances.size() == 1) {
            return Result<BrepBody>::success(BrepBody(instances[0]));
        }

        if (uniteInstances) {
            ShapeList args;
            ShapeList tools;
            args.Append(instances[0]);
            for (std::size_t i = 1; i < instances.size(); ++i) {
                tools.Append(instances[i]);
            }
            BRepAlgoAPI_Fuse fuseOp;
            fuseOp.SetArguments(args);
            fuseOp.SetTools(tools);
            fuseOp.SetRunParallel(true);
            fuseOp.SetNonDestructive(true);
            fuseOp.SetFuzzyValue(kBooleanTolerance);
            fuseOp.Build();
            const auto result = checkedBoolean(fuseOp, seedBody.solidCount() > 0);
            if (result.IsNull())
                return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Failed to unite pattern instances");
            return Result<BrepBody>::success(BrepBody(result));
        }

        TopoDS_Compound compound;
        BRep_Builder builder;
        builder.MakeCompound(compound);
        for (const TopoDS_Shape& inst : instances) {
            builder.Add(compound, inst);
        }
        return Result<BrepBody>::success(BrepBody(compound));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT patternBody failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::mirrorBody(
    const BrepBody& sourceBody,
    const CoordinateSystem& mirrorPlane,
    bool uniteWithOriginal) {
    if (sourceBody.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Mirror source body is null");
    }

    try {
        gp_Trsf mirrorTrsf;
        mirrorTrsf.SetMirror(toGpAx2(mirrorPlane));
        BRepBuilderAPI_Transform xform(sourceBody.shape(), mirrorTrsf, true);
        if (!xform.IsDone() || xform.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Mirror transformation failed");
        }

        BrepBody mirrored(xform.Shape());
        if (uniteWithOriginal) {
            return booleanOp(sourceBody, mirrored, BooleanMode::Unite);
        }
        return Result<BrepBody>::success(std::move(mirrored));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT mirrorBody failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<BrepBody> ModelingOps::scaleBodyUniform(
    const BrepBody& sourceBody,
    const Vec3& center,
    double scaleFactor) {
    if (sourceBody.isNull() || !finitePoint(center) || !std::isfinite(scaleFactor) || scaleFactor <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Scale requires non-null body and positive scaleFactor");
    }

    try {
        gp_Trsf scaleTrsf;
        scaleTrsf.SetScale(toGpPnt(center), scaleFactor);
        BRepBuilderAPI_Transform xform(sourceBody.shape(), scaleTrsf, true);
        if (!xform.IsDone() || xform.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Uniform scale transformation failed");
        }
        return Result<BrepBody>::success(BrepBody(xform.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT scaleBodyUniform failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

namespace {

using BodyResult = Result<BrepBody>;

template<class Operation>
BodyResult runGeometry(Operation operation) {
    try {
        return operation();
    } catch (const Standard_Failure& e) {
        return BodyResult::failure(ErrorCode::DegenerateGeometry, e.GetMessageString() ? e.GetMessageString() : "OCCT operation failed");
    } catch (const std::exception& e) {
        return BodyResult::failure(ErrorCode::InvalidInput, e.what());
    }
}

TopoDS_Face polygonFace(const std::vector<gp_Pnt>& vertices) {
    BRepBuilderAPI_MakePolygon wire;
    for (const auto& vertex : vertices) wire.Add(vertex);
    wire.Close();
    return BRepBuilderAPI_MakeFace(wire.Wire(), true).Face();
}

void addLine(BRepBuilderAPI_MakeWire& wire, const gp_Pnt& a, const gp_Pnt& b) {
    if (a.Distance(b) > Precision::Confusion()) wire.Add(BRepBuilderAPI_MakeEdge(a, b).Edge());
}

void addArc(BRepBuilderAPI_MakeWire& wire, const gp_Pnt& a, const gp_Pnt& mid, const gp_Pnt& b) {
    wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, mid, b).Value()).Edge());
}

} // namespace

namespace {

// Each contour has matching p-curves on two concentric cylinders. The ruled
// sides join corresponding edges, including those around glyph counters.
TopoDS_Solid wrappedGlyph(const std::vector<std::vector<Vec2>>& loops, const TextEmbossParams& p,
                          double inner, double outer) {
    double left = loops.front().front().x, right = left;
    for (auto v : loops.front()) { left = std::min(left, v.x); right = std::max(right, v.x); }
    if (right - left >= 2 * kPi * p.cylinderRadiusMm) throw std::invalid_argument("Glyph exceeds cylinder circumference");
    const double middle = (left + right) / 2;
    gp_Ax3 frame = toGpAx3(p.cylinderAxisFrame);
    frame.Rotate(frame.Axis(), middle / p.cylinderRadiusMm - kPi);
    auto uv = [&](Vec2 pt) { return gp_Pnt2d((pt.x - middle) / p.cylinderRadiusMm + kPi, pt.y); };
    BRepBuilderAPI_Sewing sew(1e-5);
    std::vector<TopoDS_Edge> lowerEdges;
    for (double radius : {inner, outer}) {
        occ::handle<Geom_CylindricalSurface> surface = new Geom_CylindricalSurface(frame, radius);
        std::vector<TopoDS_Wire> wires;
        size_t edgeIndex = 0;
        for (size_t n = 0; n < loops.size(); ++n) {
            auto points = loops[n];
            if ((signedPolygonArea2D(points) > 0) != (n == 0)) std::reverse(points.begin(), points.end());
            BRepBuilderAPI_MakeWire wire;
            for (size_t i = 0; i < points.size(); ++i) {
                auto segment = GC_MakeSegment2d(uv(points[i]), uv(points[(i + 1) % points.size()])).Value();
                TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(segment, surface).Edge();
                if (!BRepLib::BuildCurve3d(edge)) throw std::runtime_error("Invalid wrapped glyph edge");
                wire.Add(edge);
                if (radius == inner) lowerEdges.push_back(edge);
                else sew.Add(BRepFill::Face(lowerEdges[edgeIndex], edge));
                ++edgeIndex;
            }
            wires.push_back(wire.Wire());
        }
        BRepBuilderAPI_MakeFace cap(surface, wires.front(), true);
        for (size_t i = 1; i < wires.size(); ++i) cap.Add(wires[i]);
        TopoDS_Face end = cap.Face();
        if (radius == inner) end.Reverse();
        sew.Add(end);
    }
    sew.Perform();
    const auto shell = sew.SewedShape();
    if (shell.IsNull() || shell.ShapeType() != TopAbs_SHELL || !BRep_Tool::IsClosed(shell))
        throw std::runtime_error("Wrapped glyph did not form a closed shell");
    auto solid = BRepBuilderAPI_MakeSolid(TopoDS::Shell(shell)).Solid();
    if (!BRepLib::OrientClosedSolid(solid) || !BRepCheck_Analyzer(solid).IsValid())
        throw std::runtime_error("Invalid wrapped glyph solid");
    return solid;
}

} // namespace

Result<BrepBody> ModelingOps::make3DTextOrEmboss(const TextEmbossParams& p, const BrepBody* target) {
    return runGeometry([&] {
        if (!qobject_cast<QGuiApplication*>(QCoreApplication::instance()))
            throw std::invalid_argument("Text outlines require a Qt GUI application");
        if (p.text.empty() || !std::isfinite(p.fontHeightMm) || !std::isfinite(p.thicknessOrDepthMm) ||
            (p.wrapOnCylinder && !std::isfinite(p.cylinderRadiusMm)) ||
            !(p.fontHeightMm > 0 && p.thicknessOrDepthMm > 0))
            throw std::invalid_argument("Text, height and depth are required");
        if (p.booleanMode != BooleanMode::None && (!target || !target->solidCount()))
            throw std::invalid_argument("Emboss or engrave requires a solid target");
        auto family = QString::fromUtf8(p.fontFamily.c_str());
#ifdef __APPLE__
        if (family == QStringLiteral("Microsoft YaHei UI")) family = QStringLiteral("PingFang SC");
        else if (family == QStringLiteral("Segoe UI")) family = QStringLiteral("Helvetica Neue");
#endif
        QFont font(family);
        font.setPixelSize(256);
        font.setBold(p.bold);
        font.setItalic(p.italic);
        QPainterPath path;
        path.addText(0, 0, font, QString::fromUtf8(p.text.c_str()));
        // Some fonts draw a glyph as overlapping strokes. Flatten at the usual
        // resolution first, then align coincident edges before merging the fill.
        QPainterPath outlines;
        outlines.setFillRule(Qt::WindingFill);
        constexpr double subpixels = 1024.0;
        for (auto loop : path.toSubpathPolygons()) {
            for (auto& point : loop) {
                point.rx() = std::round(point.x() * subpixels) / subpixels;
                point.ry() = std::round(point.y() * subpixels) / subpixels;
            }
            outlines.addPolygon(loop);
        }
        const auto polygons = outlines.simplified().toSubpathPolygons();
        const double capHeight = QFontMetricsF(font).capHeight();
        if (polygons.empty() || capHeight <= 0) throw std::invalid_argument("Text has no drawable contours");
        const double scale = p.fontHeightMm / capHeight, mid = path.boundingRect().center().x();
        struct Contour { QPolygonF polygon; std::vector<Vec2> points; double area; int parent = -1; int depth = 0; };
        std::vector<Contour> contours;
        for (const auto& polygon : polygons) {
            std::vector<Vec2> points;
            for (const auto& pt : polygon) points.emplace_back((pt.x() - mid) * scale, -pt.y() * scale);
            points = sanitizeLoop2D(points);
            const double area = std::abs(signedPolygonArea2D(points));
            if (area > 1e-8) contours.push_back({polygon, std::move(points), area});
        }
        std::stable_sort(contours.begin(), contours.end(), [](const auto& a, const auto& b) { return a.area > b.area; });
        for (int i = 0; i < static_cast<int>(contours.size()); ++i) {
            for (int j = i - 1; j >= 0; --j) {
                if (contours[j].polygon.containsPoint(contours[i].polygon.front(), Qt::OddEvenFill)) {
                    contours[i].parent = j;
                    contours[i].depth = contours[j].depth + 1;
                    break;
                }
            }
        }
        const bool cut = p.booleanMode == BooleanMode::Subtract;
        std::vector<TopoDS_Shape> glyphs;
        for (int i = 0; i < static_cast<int>(contours.size()); ++i) {
            if (contours[i].depth % 2) continue;
            std::vector<std::vector<Vec2>> loops{contours[i].points};
            for (size_t j = i + 1; j < contours.size(); ++j)
                if (contours[j].parent == i) loops.push_back(contours[j].points);
            if (p.wrapOnCylinder) {
                const double inner = p.cylinderRadiusMm - p.thicknessOrDepthMm;
                const double outer = p.cylinderRadiusMm + p.thicknessOrDepthMm;
                if (inner <= 0) throw std::invalid_argument("Text depth exceeds cylinder radius");
                glyphs.push_back(wrappedGlyph(loops, p, inner, outer));
            } else {
                auto plane = p.placementFrame;
                if (cut) plane.origin = plane.origin + plane.zAxis * 0.2;
                auto face = makePlanarProfileFace(plane, loops);
                if (!face.ok()) return face;
                const double height = cut ? -p.thicknessOrDepthMm - 0.2 : p.thicknessOrDepthMm;
                glyphs.push_back(BRepPrimAPI_MakePrism(face.value->shape(), toGpVec(plane.zAxis * height)).Shape());
            }
        }
        BrepBody tool(collectShapes(glyphs));
        return p.booleanMode == BooleanMode::None ? BodyResult::success(std::move(tool)) : booleanOp(*target, tool, p.booleanMode);
    });
}

Result<BrepBody> ModelingOps::makeShaftGroove(const BrepBody& target, const ShaftGrooveParams& p) {
    return runGeometry([&] {
        const double surface = p.outerShaftDiaMm / 2, bottom = p.grooveBottomDiaMm / 2;
        const double sign = p.externalGroove ? -1.0 : 1.0;
        const double depth = (bottom - surface) * sign, half = p.grooveWidthMm / 2;
        if (target.solidCount() == 0 || !std::isfinite(surface + bottom + half) ||
            std::min({surface, bottom, half, depth}) <= Precision::Confusion())
            throw std::invalid_argument("Invalid groove diameters, width or host solid");
        const auto& cs = p.cylinderAxisFrame;
        auto pt = [&](double r, double z) { return toGpPnt(cs.origin + cs.xAxis * r + cs.zAxis * z); };
        const double outside = surface - sign * std::min(0.2, surface / 2);
        BRepBuilderAPI_MakeWire wire;
        addLine(wire, pt(outside, -half), pt(outside, half));
        if (p.section == GrooveCrossSection::Rectangular) {
            addLine(wire, pt(outside, half), pt(bottom, half));
            addLine(wire, pt(bottom, half), pt(bottom, -half));
            addLine(wire, pt(bottom, -half), pt(outside, -half));
        } else {
            const double shoulder = p.section == GrooveCrossSection::BallArc ? surface : bottom - sign * half;
            if (p.section == GrooveCrossSection::FullRadiusU && depth + Precision::Confusion() < half)
                throw std::invalid_argument("Full-radius U groove depth must accommodate its half-width");
            if (p.section != GrooveCrossSection::FullRadiusU && p.section != GrooveCrossSection::BallArc)
                throw std::invalid_argument("Unknown groove cross section");
            addLine(wire, pt(outside, half), pt(shoulder, half));
            addArc(wire, pt(shoulder, half), pt(bottom, 0), pt(shoulder, -half));
            addLine(wire, pt(shoulder, -half), pt(outside, -half));
        }
        TopoDS_Face profile = BRepBuilderAPI_MakeFace(wire.Wire(), true).Face();
        BRepPrimAPI_MakeRevol tool(profile, gp_Ax1(toGpPnt(cs.origin), toGpDir(cs.zAxis)), true);
        return booleanOp(target, BrepBody(tool.Shape()), BooleanMode::Subtract);
    });
}

Result<BrepBody> ModelingOps::makeMachinedSlot(const BrepBody& target, const MachinedSlotParams& p) {
    return runGeometry([&] {
        const double l = p.lengthMm / 2, w = p.widthMm / 2, d = p.totalDepthMm;
        if (!target.solidCount() || !std::isfinite(l + w + d) || std::min({l, w, d}) <= Precision::Confusion())
            throw std::invalid_argument("Slot requires a solid and positive dimensions");
        const auto& cs = p.placementFrame;
        auto pt = [&](double x, double y, double z) { return toGpPnt(cs.toWorld3({x, y, z})); };
        TopoDS_Face section;
        Vec3 sweep;
        if (p.kind == MachinedSlotKind::ObroundKeyway) {
            if (l < w) throw std::invalid_argument("Keyway length is smaller than its diameter");
            const double a = l - w;
            BRepBuilderAPI_MakeWire wire;
            addLine(wire, pt(-a, -w, 0.2), pt(a, -w, 0.2));
            addArc(wire, pt(a, -w, 0.2), pt(l, 0, 0.2), pt(a, w, 0.2));
            addLine(wire, pt(a, w, 0.2), pt(-a, w, 0.2));
            addArc(wire, pt(-a, w, 0.2), pt(-l, 0, 0.2), pt(-a, -w, 0.2));
            section = BRepBuilderAPI_MakeFace(wire.Wire(), true).Face();
            sweep = cs.zAxis * (-d - 0.2);
        } else {
            double base = w;
            std::vector<Vec2> yz{{-w, 0.2}, {w, 0.2}};
            switch (p.kind) {
                case MachinedSlotKind::RectangularStraight: break;
                case MachinedSlotKind::TSlot: {
                    base = p.bottomWidthMm / 2;
                    if (!std::isfinite(base + p.headHeightMm) || base <= w || p.headHeightMm <= 0 || p.headHeightMm >= d)
                        throw std::invalid_argument("Invalid T-slot head dimensions");
                    yz.emplace_back(w, p.headHeightMm - d);
                    yz.emplace_back(base, p.headHeightMm - d);
                    break;
                }
                case MachinedSlotKind::DovetailSlot: {
                    if (!std::isfinite(p.dovetailAngleDeg + p.bottomWidthMm) || p.dovetailAngleDeg <= 0 || p.dovetailAngleDeg >= 90)
                        throw std::invalid_argument("Dovetail flank angle must be between 0 and 90 degrees");
                    // A dimensioned base takes precedence. An unspecified base is derived from the flank angle.
                    base = p.bottomWidthMm > 0 ? p.bottomWidthMm / 2 : w + d / std::tan(p.dovetailAngleDeg * kPi / 180);
                    if (base <= w) throw std::invalid_argument("Dovetail base must be wider than its neck");
                    yz.emplace_back(w, 0);
                    break;
                }
                default: throw std::invalid_argument("Unknown slot cross section");
            }
            yz.emplace_back(base, -d);
            yz.emplace_back(-base, -d);
            if (p.kind == MachinedSlotKind::TSlot) {
                yz.emplace_back(-base, p.headHeightMm - d);
                yz.emplace_back(-w, p.headHeightMm - d);
            } else if (p.kind == MachinedSlotKind::DovetailSlot) yz.emplace_back(-w, 0);
            std::vector<gp_Pnt> vertices;
            for (const auto& v : yz) vertices.push_back(pt(-l, v.x, v.y));
            section = polygonFace(vertices);
            sweep = cs.xAxis * p.lengthMm;
        }
        BRepPrimAPI_MakePrism tool(section, toGpVec(sweep));
        return booleanOp(target, BrepBody(tool.Shape()), BooleanMode::Subtract);
    });
}

Result<BrepBody> ModelingOps::trimBodyBySheet(const BrepBody& target, const BrepBody& sheet, bool flipKeepSide) {
    return runGeometry([&] {
        if (!target.solidCount() || !sheet.faceCount()) throw std::invalid_argument("Trim requires a solid and a sheet");
        TopoDS_Shape tool = sheet.shape();
        if (sheet.faceCount() == 1 && BRepAdaptor_Surface(sheet.faceAt(1)).GetType() == GeomAbs_Plane)
            tool = cuttingFace(sheet.faceAt(1), target.boundingBox());
        BRepAlgoAPI_Splitter split;
        splitShape(split, target.shape(), tool);
        if (BrepBody(split.Shape()).solidCount() <= target.solidCount())
            throw std::runtime_error("Sheet does not separate the target solid");
        // Compare each solid's outward cut boundary to the oriented tool face.
        ShapeIndexedMap cutFaces;
        for (TopExp_Explorer it(tool, TopAbs_FACE); it.More(); it.Next()) {
            cutFaces.Add(it.Current());
            for (const auto& face : split.Modified(it.Current()))
                cutFaces.Add(face.Oriented(it.Current().Orientation()));
        }
        std::vector<TopoDS_Shape> kept;
        bool intersected = false;
        for (TopExp_Explorer it(split.Shape(), TopAbs_SOLID); it.More(); it.Next()) {
            std::optional<bool> negative;
            for (TopExp_Explorer f(it.Current(), TopAbs_FACE); f.More(); f.Next()) {
                const int idx = cutFaces.FindIndex(f.Current());
                if (!idx) continue;
                negative = f.Current().Orientation() == cutFaces(idx).Orientation();
                intersected = true;
                break;
            }
            if (!negative) {
                // Disconnected solids can lie wholly on either side without a new cut boundary.
                TopExp_Explorer vertex(it.Current(), TopAbs_VERTEX);
                if (!vertex.More()) throw std::runtime_error("Cannot classify disconnected solid");
                const auto point = BRep_Tool::Pnt(TopoDS::Vertex(vertex.Current()));
                double closest = std::numeric_limits<double>::infinity();
                for (TopExp_Explorer f(tool, TopAbs_FACE); f.More(); f.Next()) {
                    const auto face = TopoDS::Face(f.Current());
                    auto surface = BRep_Tool::Surface(face);
                    GeomAPI_ProjectPointOnSurf projection(point, surface);
                    if (!projection.NbPoints() || projection.LowerDistance() >= closest) continue;
                    double u, v;
                    projection.LowerDistanceParameters(u, v);
                    gp_Pnt q;
                    gp_Vec du, dv;
                    surface->D1(u, v, q, du, dv);
                    gp_Vec normal = du.Crossed(dv);
                    if (face.Orientation() == TopAbs_REVERSED) normal.Reverse();
                    negative = gp_Vec(q, point).Dot(normal) < 0;
                    closest = projection.LowerDistance();
                }
            }
            if (!negative.has_value()) throw std::runtime_error("Cannot classify trim side");
            if (*negative != flipKeepSide) kept.push_back(it.Current());
        }
        if (!intersected) throw std::runtime_error("Sheet does not divide the target");
        return BodyResult::success(BrepBody(collectShapes(kept)));
    });
}

Result<BrepBody> ModelingOps::divideFaces(const BrepBody& target, const BrepBody& toolBody) {
    return runGeometry([&] {
        if (!target.faceCount() || toolBody.isNull()) throw std::invalid_argument("Divide requires faces and a splitting tool");
        TopoDS_Shape tool = toolBody.shape();
        if (toolBody.faceCount() == 1 && BRepAdaptor_Surface(toolBody.faceAt(1)).GetType() == GeomAbs_Plane)
            tool = cuttingFace(toolBody.faceAt(1), target.boundingBox());
        if (!toolBody.faceCount()) {
            NCollection_Sequence<TopoDS_Shape> edges;
            for (int i = 1; i <= toolBody.edgeCount(); ++i) edges.Append(toolBody.edgeAt(i));
            BRepFeat_SplitShape imprint(target.shape());
            if (imprint.Add(edges)) {
                imprint.Build();
                if (imprint.IsDone() && !imprint.Shape().IsNull() &&
                    BrepBody(imprint.Shape()).faceCount() > target.faceCount() && BRepCheck_Analyzer(imprint.Shape()).IsValid())
                    return BodyResult::success(BrepBody(imprint.Shape()));
            }
        }
        // Intersect only the boundary shells. Splitting the volume would introduce an internal cap.
        occ::handle<BRepTools_ReShape> rebuild = new BRepTools_ReShape;
        for (TopExp_Explorer it(target.shape(), TopAbs_SHELL); it.More(); it.Next()) {
            BRepAlgoAPI_Splitter split;
            splitShape(split, it.Current(), tool);
            BRepBuilderAPI_Sewing sew;
            for (TopExp_Explorer f(split.Shape(), TopAbs_FACE); f.More(); f.Next()) sew.Add(f.Current());
            sew.Perform();
            TopExp_Explorer shell(sew.SewedShape(), TopAbs_SHELL);
            if (!shell.More()) throw std::runtime_error("Could not reconstruct divided shell");
            rebuild->Replace(it.Current(), shell.Current());
        }
        TopoDS_Shape output = rebuild->Apply(target.shape());
        if (!target.shellCount()) {
            BRepAlgoAPI_Splitter split;
            splitShape(split, target.shape(), tool);
            output = split.Shape();
        }
        BrepBody result(output);
        if (result.faceCount() <= target.faceCount() || result.solidCount() != target.solidCount() ||
            !BRepCheck_Analyzer(output).IsValid()) throw std::runtime_error("Tool did not produce a valid face division");
        return BodyResult::success(std::move(result));
    });
}

Result<BrepBody> ModelingOps::faceBlend(const BrepBody& target, const std::vector<int>& a,
                                        const std::vector<int>& b, double radius) {
    return runGeometry([&] {
        if (!std::isfinite(radius) || radius <= 0 || a.empty() || b.empty()) throw std::invalid_argument("Blend requires two face sets and positive radius");
        std::set<int> edgesA, common;
        for (int face : a) {
            if (face < 1 || face > target.faceCount()) throw std::invalid_argument("Invalid first blend face");
            const auto edges = target.faceBoundaryEdges(face);
            edgesA.insert(edges.begin(), edges.end());
        }
        for (int face : b) {
            if (face < 1 || face > target.faceCount() || std::find(a.begin(), a.end(), face) != a.end())
                throw std::invalid_argument("Invalid or overlapping second blend face set");
            for (int edge : target.faceBoundaryEdges(face)) if (edgesA.contains(edge)) common.insert(edge);
        }
        if (!common.empty()) {
            std::vector<EdgeBlendItem> items;
            for (int edge : common) items.push_back({edge, radius, radius});
            auto fillet = edgeBlend(target, items);
            if (fillet.ok()) return fillet;
        }
        BiTgte_Blend blend(target.shape(), radius, 1e-5, false);
        for (int first : a) for (int second : b) blend.SetFaces(target.faceAt(first), target.faceAt(second));
        blend.Perform(true);
        if (!blend.IsDone() || !blend.NbSurfaces() || blend.Shape().IsNull() ||
            !BRepCheck_Analyzer(blend.Shape()).IsValid() || BrepBody(blend.Shape()).solidCount() != target.solidCount())
            return BodyResult::failure(ErrorCode::FilletFailed, "Cannot construct rolling-ball contact on the selected faces");
        return BodyResult::success(BrepBody(blend.Shape()));
    });
}

Result<BrepBody> ModelingOps::scaleBodyAnisotropic(const BrepBody& source, const Vec3& center, const Vec3& scale) {
    return runGeometry([&] {
        if (source.isNull() || !finitePoint(center) || !finitePoint(scale) || !(scale.x > 0 && scale.y > 0 && scale.z > 0))
            throw std::invalid_argument("Scale factors must be positive");
        gp_GTrsf transform(gp_Mat(scale.x, 0, 0, 0, scale.y, 0, 0, 0, scale.z),
            gp_XYZ(center.x * (1 - scale.x), center.y * (1 - scale.y), center.z * (1 - scale.z)));
        return BodyResult::success(BrepBody(BRepBuilderAPI_GTransform(source.shape(), transform, true).Shape()));
    });
}

Result<BrepBody> ModelingOps::extractGeometry(const BrepBody& source, const std::vector<int>& faces, bool whole) {
    return runGeometry([&] {
        if (source.isNull()) throw std::invalid_argument("Extract source is empty");
        if (whole) return BodyResult::success(BrepBody(BRepBuilderAPI_Copy(source.shape()).Shape()));
        if (faces.empty()) throw std::invalid_argument("Select at least one face to extract");
        BRepBuilderAPI_Sewing sew;
        for (int i : std::set<int>(faces.begin(), faces.end())) {
            if (i < 1 || i > source.faceCount()) throw std::invalid_argument("Invalid extract face");
            sew.Add(BRepBuilderAPI_Copy(source.faceAt(i)).Shape());
        }
        sew.Perform();
        if (sew.SewedShape().IsNull()) throw std::runtime_error("Could not sew extracted faces");
        return BodyResult::success(BrepBody(sew.SewedShape()));
    });
}

} // namespace ugnx

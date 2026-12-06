#include "ugnx/kernel/modeling_ops.h"

#include <BRepAdaptor_Curve.hxx>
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
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Shape.hxx>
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
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <numbers>

namespace ugnx {

namespace {

using ShapeIndexedMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using ShapeList = NCollection_List<TopoDS_Shape>;
using ShapeAncestorsMap = NCollection_IndexedDataMap<TopoDS_Shape, ShapeList, TopTools_ShapeMapHasher>;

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

double signedPolygonArea2D(const std::vector<Vec2>& pts) noexcept {
    if (pts.size() < 3) {
        return 0.0;
    }
    double sum = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        const Vec2& a = pts[i];
        const Vec2& b = pts[(i + 1) % pts.size()];
        sum += (a.x * b.y - b.x * a.y);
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

    bool firstCaptured = false;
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

        if (!firstCaptured && dA.SquareMagnitude() > 1e-18) {
            startPt = pA;
            startTan = gp_Dir(dA);
            firstCaptured = true;
        }
        if (dB.SquareMagnitude() > 1e-18) {
            endPt = pB;
            endTan = gp_Dir(dB);
        }
    }
    return firstCaptured;
}

double defaultMetricCoarsePitch(double nominalDiaMm) noexcept {
    if (nominalDiaMm <= 2.2) return 0.4;
    if (nominalDiaMm <= 2.7) return 0.45;
    if (nominalDiaMm <= 3.2) return 0.5;
    if (nominalDiaMm <= 4.2) return 0.7;
    if (nominalDiaMm <= 5.2) return 0.8;
    if (nominalDiaMm <= 6.5) return 1.0;
    if (nominalDiaMm <= 8.5) return 1.25;
    if (nominalDiaMm <= 10.5) return 1.5;
    if (nominalDiaMm <= 12.5) return 1.75;
    if (nominalDiaMm <= 16.5) return 2.0;
    if (nominalDiaMm <= 20.5) return 2.5;
    if (nominalDiaMm <= 24.5) return 3.0;
    if (nominalDiaMm <= 30.5) return 3.5;
    return 4.0;
}

void parseMetricThreadDesignation(
    const std::string& text,
    double fallbackDia,
    double fallbackPitch,
    double& outDia,
    double& outPitch) {
    outDia = fallbackDia;
    outPitch = fallbackPitch;
    if (text.empty()) {
        if (outPitch <= 1e-4) {
            outPitch = defaultMetricCoarsePitch(outDia);
        }
        return;
    }

    std::size_t pos = 0;
    while (pos < text.size() && (text[pos] == ' ' || text[pos] == 'M' || text[pos] == 'm')) {
        ++pos;
    }
    if (pos < text.size() && std::isdigit(static_cast<unsigned char>(text[pos]))) {
        char* endPtr = nullptr;
        const double parsedD = std::strtod(text.c_str() + pos, &endPtr);
        if (parsedD > 0.5) {
            outDia = parsedD;
        }
        if (endPtr != nullptr) {
            const char* p = endPtr;
            while (*p == ' ' || *p == 'x' || *p == 'X' || *p == '*') {
                ++p;
            }
            if (std::isdigit(static_cast<unsigned char>(*p))) {
                const double parsedP = std::strtod(p, nullptr);
                if (parsedP > 0.05) {
                    outPitch = parsedP;
                    return;
                }
            }
        }
    }
    if (outPitch <= 1e-4) {
        outPitch = defaultMetricCoarsePitch(outDia);
    }
}

double shapeVolume(const TopoDS_Shape& s) {
    if (s.IsNull()) {
        return 0.0;
    }
    GProp_GProps props;
    BRepGProp::VolumeProperties(s, props);
    return std::max(0.0, props.Mass());
}

} // namespace

// ============================================================================
// Analytic Primitives
// ============================================================================

Result<BrepBody> ModelingOps::makeBlock(const Vec3& corner, double dx, double dy, double dz) {
    if (std::abs(dx) < 1e-6 || std::abs(dy) < 1e-6 || std::abs(dz) < 1e-6) {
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
    if (diameter <= 1e-6 || std::abs(height) <= 1e-6) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Cylinder diameter and height must be positive");
    }
    try {
        CoordinateSystem cs = baseCsys;
        double h = height;
        if (h < 0.0) {
            cs.origin = cs.origin + cs.zAxis * h;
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
    if (height <= 1e-6 || baseDia < 0.0 || topDia < 0.0 || (baseDia + topDia) <= 1e-6) {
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
    if (diameter <= 1e-6) {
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
    if (majorRadius <= 1e-6 || minorRadius <= 1e-6 || majorRadius <= minorRadius) {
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
        struct LoopData {
            std::vector<Vec2> pts;
            double signedArea = 0.0;
        };

        std::vector<LoopData> validLoops;
        validLoops.reserve(closedLoopsUV.size());
        for (const auto& raw : closedLoopsUV) {
            std::vector<Vec2> clean = sanitizeLoop2D(raw);
            if (clean.size() < 3) {
                continue;
            }
            const double area = signedPolygonArea2D(clean);
            if (std::abs(area) < 1e-8) {
                continue;
            }
            validLoops.push_back({std::move(clean), area});
        }

        if (validLoops.empty()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "All profile loops are degenerate");
        }

        // Largest loop first (outer boundary CCW, nested holes CW)
        std::sort(validLoops.begin(), validLoops.end(), [](const LoopData& a, const LoopData& b) {
            return std::abs(a.signedArea) > std::abs(b.signedArea);
        });

        auto buildWireFromUV = [&plane](std::vector<Vec2> pts, bool wantCCW) -> TopoDS_Wire {
            const double area = signedPolygonArea2D(pts);
            if ((wantCCW && area < 0.0) || (!wantCCW && area > 0.0)) {
                std::reverse(pts.begin(), pts.end());
            }
            BRepBuilderAPI_MakePolygon poly;
            for (const Vec2& uv : pts) {
                poly.Add(toGpPnt(plane.toWorld(uv)));
            }
            poly.Close();
            return poly.IsDone() ? poly.Wire() : TopoDS_Wire();
        };

        const gp_Pln gpPlane(toGpAx3(plane));
        const TopoDS_Wire outerWire = buildWireFromUV(validLoops[0].pts, true);
        if (outerWire.IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to build outer profile wire");
        }

        BRepBuilderAPI_MakeFace mkFace(gpPlane, outerWire, true);
        for (std::size_t i = 1; i < validLoops.size(); ++i) {
            const TopoDS_Wire innerWire = buildWireFromUV(validLoops[i].pts, false);
            if (!innerWire.IsNull()) {
                mkFace.Add(innerWire);
            }
        }

        if (!mkFace.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct planar profile face");
        }

        ShapeFix_Face fixer(mkFace.Face());
        fixer.FixAddNaturalBoundMode() = 0;
        fixer.FixOrientationMode() = 1;
        fixer.Perform();

        TopoDS_Shape resultShape = fixer.Result();
        if (resultShape.IsNull()) {
            resultShape = mkFace.Face();
        }
        BRepLib::BuildCurves3d(resultShape);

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
    if (profileFaceOrWire.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Extrude profile is null");
    }

    try {
        Vec3 dir = params.direction.normalized();
        if (params.reverseDirection) {
            dir = -dir;
        }

        const BoundingBox3D profBox = profileFaceOrWire.boundingBox();
        const Vec3 profOrigin = profBox.center();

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
                        if (tMax > 1e-3) {
                            dEnd = tMax + 2.0;
                        } else if (tMin < -1e-3) {
                            dEnd = std::abs(tMin) + 2.0;
                        } else {
                            dEnd = std::max(std::abs(params.endDistanceMm), tb.diagonal() + 5.0);
                        }
                    }
                }
                break;
            }
            case ExtrudeLimitType::UntilNext:
            case ExtrudeLimitType::UntilSelectedFace: {
                if (targetBody != nullptr && !targetBody->isNull()) {
                    BRepIntCurveSurface_Inter rayInter;
                    const gp_Lin rayLine(toGpPnt(profOrigin), toGpDir(dir));
                    rayInter.Init(targetBody->shape(), rayLine, 1e-4);
                    double closestHitW = 1e30;
                    for (; rayInter.More(); rayInter.Next()) {
                        const double w = rayInter.W();
                        if (w > 1e-3 && w < closestHitW) {
                            closestHitW = w;
                        }
                    }
                    if (closestHitW < 1e29) {
                        dEnd = closestHitW;
                    } else {
                        const BoundingBox3D tb = targetBody->boundingBox();
                        if (tb.valid()) {
                            dEnd = std::max(std::abs(params.endDistanceMm), (tb.center() - profOrigin).dot(dir));
                        }
                    }
                }
                break;
            }
        }

        if (dEnd < dStart) {
            std::swap(dStart, dEnd);
        }
        const double span = dEnd - dStart;
        if (span <= 1e-6) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Extrude span must be greater than zero");
        }

        TopoDS_Shape baseShape = profileFaceOrWire.shape();
        // Promote closed planar wire to face when not thin-walled so prism produces a solid
        if (!params.thinWall && profileFaceOrWire.faceCount() == 0) {
            const TopoDS_Wire w = extractSingleWire(baseShape);
            if (!w.IsNull() && BRep_Tool::IsClosed(w)) {
                BRepBuilderAPI_MakeFace mf(w, true);
                if (mf.IsDone()) {
                    baseShape = mf.Face();
                }
            }
        }

        TopoDS_Shape startShape = translateShape(baseShape, dir * dStart);
        TopoDS_Shape extrudedShape;

        if (params.thinWall) {
            // Thin-wall extrude: extrude boundary wire(s) into lateral shell, then thicken
            const TopoDS_Wire w = extractSingleWire(startShape);
            if (w.IsNull()) {
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Thin-wall extrude requires a valid wire/profile");
            }
            const double wallTotal = params.thinWallOuterOffsetMm + params.thinWallInnerOffsetMm;
            if (std::abs(wallTotal) <= 1e-5) {
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Thin-wall total thickness must be non-zero");
            }

            bool built2DRing = false;
            if (BRep_Tool::IsClosed(w)) {
                try {
                    TopoDS_Wire outerW = w;
                    if (std::abs(params.thinWallOuterOffsetMm) > 1e-5) {
                        BRepOffsetAPI_MakeOffset offOut(w, GeomAbs_Intersection, false);
                        offOut.Perform(params.thinWallOuterOffsetMm);
                        if (offOut.IsDone()) {
                            outerW = extractSingleWire(offOut.Shape());
                        }
                    }
                    BRepOffsetAPI_MakeOffset offIn(w, GeomAbs_Intersection, false);
                    offIn.Perform(-std::max(1e-4, wallTotal - params.thinWallOuterOffsetMm));
                    if (offIn.IsDone() && !outerW.IsNull()) {
                        TopoDS_Wire innerW = extractSingleWire(offIn.Shape());
                        if (!innerW.IsNull()) {
                            BRepBuilderAPI_MakeFace mfOuter(outerW, true);
                            if (mfOuter.IsDone()) {
                                const gp_Pln pln = BRepAdaptor_Surface(mfOuter.Face(), false).Plane();
                                BRepBuilderAPI_MakeFace mfRing(pln, outerW, true);
                                mfRing.Add(TopoDS::Wire(innerW.Reversed()));
                                if (mfRing.IsDone()) {
                                    ShapeFix_Face fixer(mfRing.Face());
                                    fixer.FixAddNaturalBoundMode() = 0;
                                    fixer.FixOrientationMode() = 1;
                                    fixer.Perform();
                                    BRepPrimAPI_MakePrism prism(fixer.Result(), toGpVec(dir * span), true);
                                    if (prism.IsDone()) {
                                        extrudedShape = prism.Shape();
                                        built2DRing = true;
                                    }
                                }
                            }
                        }
                    }
                } catch (const Standard_Failure&) {
                }
            }

            if (!built2DRing) {
                BRepPrimAPI_MakePrism shellPrism(w, toGpVec(dir * span), true);
                if (!shellPrism.IsDone()) {
                    return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to sweep thin-wall shell");
                }
                BRepOffsetAPI_MakeThickSolid thickener;
                thickener.MakeThickSolidBySimple(shellPrism.Shape(), wallTotal);
                if (!thickener.IsDone()) {
                    return Result<BrepBody>::failure(ErrorCode::ShellFailed, "Failed to thicken extruded wall");
                }
                extrudedShape = thickener.Shape();
            }
        } else {
            BRepPrimAPI_MakePrism mkPrism(startShape, toGpVec(dir * span), true);
            mkPrism.Build();
            if (!mkPrism.IsDone()) {
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "BRepPrimAPI_MakePrism failed");
            }
            extrudedShape = mkPrism.Shape();

            // Apply draft taper if requested
            if (std::abs(params.draftAngleDeg) > 1e-4) {
                const double draftRad = params.draftAngleDeg * kPi / 180.0;
                bool draftSucceeded = false;

                try {
                    BRepOffsetAPI_DraftAngle draftAlgo(extrudedShape);
                    const gp_Dir pullDir = toGpDir(dir);
                    const gp_Pln neutralPln(toGpPnt(profOrigin + dir * dStart), pullDir);
                    BrepBody tempBody(extrudedShape);
                    int addedCount = 0;
                    for (int fi = 1; fi <= tempBody.faceCount(); ++fi) {
                        const FaceInspectionInfo finfo = tempBody.inspectFace(fi);
                        if (std::abs(finfo.outwardNormal.dot(dir)) < 0.98) {
                            const TopoDS_Face& latFace = tempBody.faceAt(fi);
                            draftAlgo.Add(latFace, pullDir, draftRad, neutralPln);
                            if (!draftAlgo.AddDone()) {
                                draftAlgo.Remove(latFace);
                            } else {
                                ++addedCount;
                            }
                        }
                    }
                    if (addedCount > 0) {
                        draftAlgo.Build();
                        if (draftAlgo.IsDone() && !draftAlgo.Shape().IsNull()) {
                            extrudedShape = draftAlgo.Shape();
                            draftSucceeded = true;
                        }
                    }
                } catch (const Standard_Failure&) {
                }

                // Fallback via 2D offset wire + ruled ThruSections
                if (!draftSucceeded) {
                    const TopoDS_Wire baseWire = extractSingleWire(startShape);
                    if (!baseWire.IsNull()) {
                        const double offsetDelta = -span * std::tan(draftRad);
                        BRepOffsetAPI_MakeOffset mkOff(baseWire, GeomAbs_Intersection, false);
                        mkOff.Perform(offsetDelta);
                        if (mkOff.IsDone()) {
                            const TopoDS_Wire topWire =
                                extractSingleWire(translateShape(mkOff.Shape(), dir * span));
                            if (!topWire.IsNull()) {
                                BRepOffsetAPI_ThruSections loft(true, true, 1e-5);
                                loft.AddWire(baseWire);
                                loft.AddWire(topWire);
                                loft.Build();
                                if (loft.IsDone()) {
                                    extrudedShape = loft.Shape();
                                }
                            }
                        }
                    }
                }
            }
        }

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
    if (std::abs(spanDegRaw) <= 1e-5) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Revolve angle span must be non-zero");
    }

    try {
        TopoDS_Shape baseShape = profileFaceOrWire.shape();
        if (profileFaceOrWire.faceCount() == 0) {
            const TopoDS_Wire w = extractSingleWire(baseShape);
            if (!w.IsNull() && BRep_Tool::IsClosed(w)) {
                BRepBuilderAPI_MakeFace mf(w, true);
                if (mf.IsDone()) {
                    baseShape = mf.Face();
                }
            }
        }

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
        const TopoDS_Wire sectionWire = extractSingleWire(sectionWireOrFace.shape());
        if (spine.IsNull() || sectionWire.IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Sweep requires valid section and spine wires");
        }

        gp_Pnt spineStart, spineEnd;
        gp_Dir startTan, endTan;
        const bool hasEnds = getWireStartAndEndTangent(spine, spineStart, startTan, spineEnd, endTan);
        const BoundingBox3D secBox = sectionWireOrFace.boundingBox();
        const bool needContactAlign =
            hasEnds && secBox.valid() &&
            (secBox.center() - toVec3(spineStart)).length() > std::max(2.0, secBox.diagonal() * 1.5);

        TopoDS_Shape swept;
        bool pipeShellOk = false;
        try {
            BRepOffsetAPI_MakePipeShell pipeShell(spine);
            pipeShell.SetMode(false); // Corrected Frenet
            pipeShell.Add(sectionWire, needContactAlign, needContactAlign);
            if (pipeShell.IsReady()) {
                pipeShell.Build();
                if (pipeShell.IsDone()) {
                    if (makeSolid && BRep_Tool::IsClosed(sectionWire)) {
                        pipeShell.MakeSolid();
                    }
                    swept = pipeShell.Shape();
                    pipeShellOk = !swept.IsNull();
                }
            }
        } catch (const Standard_Failure&) {
        }

        if (!pipeShellOk) {
            TopoDS_Shape profForPipe = sectionWireOrFace.shape();
            if (makeSolid && sectionWireOrFace.faceCount() == 0 && BRep_Tool::IsClosed(sectionWire)) {
                BRepBuilderAPI_MakeFace mf(sectionWire, true);
                if (mf.IsDone()) {
                    profForPipe = mf.Face();
                }
            }
            BRepOffsetAPI_MakePipe fallbackPipe(spine, profForPipe);
            fallbackPipe.Build();
            if (!fallbackPipe.IsDone()) {
                return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Sweep along path failed");
            }
            swept = fallbackPipe.Shape();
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
    if (spineWire.isNull() || outerDiameterMm <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Tube requires valid spine and positive outer diameter");
    }
    if (innerDiameterMm >= outerDiameterMm - 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Tube inner diameter must be smaller than outer diameter");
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

        auto sweepSolidPipe = [&spine](const TopoDS_Wire& circleWire) -> TopoDS_Shape {
            try {
                BRepOffsetAPI_MakePipeShell ps(spine);
                ps.SetMode(false);
                ps.Add(circleWire, false, false);
                ps.Build();
                if (ps.IsDone()) {
                    ps.MakeSolid();
                    return ps.Shape();
                }
            } catch (const Standard_Failure&) {
            }
            BRepBuilderAPI_MakeFace disk(circleWire, true);
            BRepOffsetAPI_MakePipe mp(spine, disk.Face());
            mp.Build();
            return mp.IsDone() ? mp.Shape() : TopoDS_Shape();
        };

        const TopoDS_Shape outerSolid = sweepSolidPipe(makeCircleWire(startAx, outerDiameterMm * 0.5));
        if (outerSolid.IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to sweep outer tube solid");
        }

        if (innerDiameterMm <= 1e-4) {
            return Result<BrepBody>::success(BrepBody(outerSolid));
        }

        const double innerR = innerDiameterMm * 0.5;
        TopoDS_Shape innerTool = sweepSolidPipe(makeCircleWire(startAx, innerR));
        if (innerTool.IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to sweep inner tube bore");
        }

        // Extend open-spine inner tool slightly past both end caps so boolean Cut has no coplanar grazing caps
        if (!BRep_Tool::IsClosed(spine)) {
            const double pad = std::max(0.5, outerDiameterMm * 0.2);
            gp_Ax2 capStartAx(
                startPt.Translated(gp_Vec(startTan).Multiplied(-pad)),
                startTan);
            BRepPrimAPI_MakeCylinder startPlug(capStartAx, innerR, pad * 1.5);

            gp_Ax2 capEndAx(
                endPt.Translated(gp_Vec(endTan).Multiplied(-pad * 0.5)),
                endTan);
            BRepPrimAPI_MakeCylinder endPlug(capEndAx, innerR, pad * 1.5);

            ShapeList args, tools;
            args.Append(innerTool);
            tools.Append(startPlug.Shape());
            tools.Append(endPlug.Shape());
            BRepAlgoAPI_Fuse extFuse;
            extFuse.SetArguments(args);
            extFuse.SetTools(tools);
            extFuse.SetRunParallel(true);
            extFuse.Build();
            if (extFuse.IsDone()) {
                innerTool = extFuse.Shape();
            }
        }

        return booleanOp(BrepBody(outerSolid), BrepBody(innerTool), BooleanMode::Subtract);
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
        BRepOffsetAPI_ThruSections loft(makeSolid, ruled, 1e-5);
        loft.CheckCompatibility(true);

        int added = 0;
        for (const BrepBody& sec : sectionWires) {
            if (sec.isNull()) {
                continue;
            }
            if (sec.shape().ShapeType() == TopAbs_VERTEX) {
                loft.AddVertex(TopoDS::Vertex(sec.shape()));
                ++added;
            } else {
                const TopoDS_Wire w = extractSingleWire(sec.shape());
                if (!w.IsNull()) {
                    loft.AddWire(w);
                    ++added;
                }
            }
        }

        if (added < 2) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Insufficient valid section wires for loft");
        }

        loft.Build();
        if (!loft.IsDone() || loft.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "BRepOffsetAPI_ThruSections failed");
        }

        return Result<BrepBody>::success(BrepBody(loft.Shape()));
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
    if (targetBody.isNull() || params.centers.empty() || params.diameterMm <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid target body or hole parameters");
    }

    try {
        const Vec3 axisDir = params.axisDirection.normalized();
        const double diag = std::max(50.0, targetBody.boundingBox().diagonal());

        double nominalThreadDia = params.diameterMm;
        double threadPitch = params.threadPitchMm;
        double drillDia = params.diameterMm;

        if (params.type == HoleType::TappedMetric) {
            parseMetricThreadDesignation(
                params.threadDesignation,
                params.diameterMm,
                params.threadPitchMm,
                nominalThreadDia,
                threadPitch);
            // ISO 68-1 / GB/T 196 tap drill minor diameter: D - 1.082532 * P
            drillDia = std::max(0.4, nominalThreadDia - 1.08253175 * threadPitch);
        }

        const double drillR = drillDia * 0.5;
        const double entryPad = std::max(1.0, drillR * 0.25);
        const double cylDepth = params.throughAll ? (diag * 2.0) : std::max(0.1, params.depthMm);

        ShapeList holeTools;
        for (const Vec3& center : params.centers) {
            const gp_Ax2 boreAx(toGpPnt(center - axisDir * entryPad), toGpDir(axisDir));
            TopoDS_Shape singleTool = BRepPrimAPI_MakeCylinder(boreAx, drillR, cylDepth + entryPad).Shape();

            // Conical twist-drill point tip (e.g. 118 deg) for blind holes
            if (!params.throughAll && params.tipAngleDeg > 15.0 && params.tipAngleDeg < 179.9) {
                const double halfTipRad = 0.5 * params.tipAngleDeg * kPi / 180.0;
                const double tipH = drillR / std::tan(halfTipRad);
                if (tipH > 1e-4) {
                    const gp_Ax2 tipAx(toGpPnt(center + axisDir * cylDepth), toGpDir(axisDir));
                    TopoDS_Shape tipCone = BRepPrimAPI_MakeCone(tipAx, drillR, 0.0, tipH).Shape();
                    BRepAlgoAPI_Fuse fuseTip(singleTool, tipCone);
                    if (fuseTip.IsDone()) {
                        singleTool = fuseTip.Shape();
                    }
                }
            }

            // Counterbore
            if (params.type == HoleType::Counterbore &&
                params.cboreDiameterMm > drillDia + 1e-4 &&
                params.cboreDepthMm > 1e-4) {
                const gp_Ax2 cbAx(toGpPnt(center - axisDir * entryPad), toGpDir(axisDir));
                TopoDS_Shape cbCyl =
                    BRepPrimAPI_MakeCylinder(cbAx, params.cboreDiameterMm * 0.5, params.cboreDepthMm + entryPad).Shape();
                BRepAlgoAPI_Fuse fuseCb(singleTool, cbCyl);
                if (fuseCb.IsDone()) {
                    singleTool = fuseCb.Shape();
                }
            }

            // Countersink
            if (params.type == HoleType::Countersink &&
                params.csinkDiameterMm > drillDia + 1e-4 &&
                params.csinkAngleDeg > 10.0 &&
                params.csinkAngleDeg < 179.0) {
                const double csinkR = params.csinkDiameterMm * 0.5;
                const double halfCsinkRad = 0.5 * params.csinkAngleDeg * kPi / 180.0;
                const double csinkH = (csinkR - drillR) / std::tan(halfCsinkRad);
                if (csinkH > 1e-4) {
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
                    if (fuseCs.IsDone()) {
                        singleTool = fuseCs.Shape();
                    }
                }
            }

            holeTools.Append(singleTool);
        }

        ShapeList cutArgs;
        cutArgs.Append(targetBody.shape());
        BRepAlgoAPI_Cut cutOp;
        cutOp.SetArguments(cutArgs);
        cutOp.SetTools(holeTools);
        cutOp.SetRunParallel(true);
        cutOp.SetFuzzyValue(1e-5);
        cutOp.Build();
        if (!cutOp.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Failed to cut holes from target body");
        }
        cutOp.SimplifyResult(true, true, Precision::Angular());

        BrepBody resultBody(cutOp.Shape());

        // Optional authentic 3D helical threads for TappedMetric holes
        if (params.type == HoleType::TappedMetric && params.modelHelicalThread) {
            const double thLen = std::min(cylDepth, std::max(threadPitch * 1.5, params.threadDepthMm));
            const Vec3 xHint = (std::abs(axisDir.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
            const Vec3 xAxis = (xHint - axisDir * xHint.dot(axisDir)).normalized();
            const Vec3 yAxis = axisDir.cross(xAxis).normalized();

            for (const Vec3& center : params.centers) {
                CoordinateSystem thCsys{center, xAxis, yAxis, axisDir};
                auto thRes = cutHelicalThread(resultBody, thCsys, nominalThreadDia, threadPitch, thLen, true);
                if (thRes.ok()) {
                    resultBody = std::move(*thRes.value);
                }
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
    if (targetBody.isNull() || nominalDiaMm <= 0.5 || pitchMm <= 0.05 || lengthMm <= pitchMm * 0.25) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid helical thread parameters");
    }

    try {
        const double rMajor = nominalDiaMm * 0.5;
        const double hFund = (std::sqrt(3.0) * 0.5) * pitchMm; // ISO 60 deg fundamental triangle height
        const double threadDepth = (5.0 / 8.0) * hFund;
        const double rMinor = std::max(0.1, rMajor - threadDepth);

        // Start 0.5 pitch before origin so thread lead-in cuts cleanly across entry plane
        const Vec3 zDir = axisCsys.zAxis.normalized();
        const Vec3 xDir = (axisCsys.xAxis - zDir * axisCsys.xAxis.dot(zDir)).normalized();
        const Vec3 yDir = zDir.cross(xDir).normalized();
        const Vec3 startOrigin = axisCsys.origin - zDir * (0.5 * pitchMm);
        const double totalLen = lengthMm + 0.5 * pitchMm;
        const double turns = totalLen / pitchMm;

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
            if (!seg2d.IsDone()) {
                continue;
            }
            BRepBuilderAPI_MakeEdge edgeMaker(seg2d.Value(), cylSurf);
            if (edgeMaker.IsDone()) {
                const TopoDS_Edge& e = edgeMaker.Edge();
                BRepLib::BuildCurve3d(e, 1e-5, GeomAbs_C1, 14, 0);
                helixWireBuilder.Add(e);
            }
        }

        if (!helixWireBuilder.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to construct helical spine wire");
        }
        const TopoDS_Wire helixWire = helixWireBuilder.Wire();

        // Build ISO 60 deg trapezoidal/triangular cutter section in (xDir, zDir) meridian plane at U = 0, V = 0
        // Axial width strictly < pitchMm (0.84 * pitchMm) prevents adjacent coil self-intersection!
        const double halfBaseZ = 0.42 * pitchMm;
        const double halfCrestZ = 0.06 * pitchMm;

        std::vector<gp_Pnt> profPts;
        if (internalThread) {
            const double rInnerClear = std::max(0.05, rMinor - 0.08 * pitchMm);
            const double rOuterCrest = rMajor;
            profPts = {
                toGpPnt(helixFrame.origin + xDir * rInnerClear - zDir * halfBaseZ),
                toGpPnt(helixFrame.origin + xDir * rOuterCrest - zDir * halfCrestZ),
                toGpPnt(helixFrame.origin + xDir * rOuterCrest + zDir * halfCrestZ),
                toGpPnt(helixFrame.origin + xDir * rInnerClear + zDir * halfBaseZ),
            };
        } else {
            const double rOuterClear = rMajor + 0.08 * pitchMm;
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
        pipeShell.MakeSolid();

        ShapeList args, tools;
        args.Append(targetBody.shape());
        tools.Append(pipeShell.Shape());

        BRepAlgoAPI_Cut cutOp;
        cutOp.SetArguments(args);
        cutOp.SetTools(tools);
        cutOp.SetRunParallel(true);
        cutOp.SetFuzzyValue(1e-5);
        cutOp.Build();
        if (!cutOp.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "Failed to cut helical thread into body");
        }

        return Result<BrepBody>::success(BrepBody(cutOp.Shape()));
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
        int added = 0;
        const int nEdges = targetBody.edgeCount();

        for (const EdgeBlendItem& item : items) {
            if (item.edgeIndex < 1 || item.edgeIndex > nEdges) {
                continue;
            }
            const double r1 = std::max(1e-4, item.radiusStartMm);
            const double r2 = std::max(1e-4, item.radiusEndMm);
            const TopoDS_Edge& e = targetBody.edgeAt(item.edgeIndex);
            if (e.IsNull()) {
                continue;
            }
            if (std::abs(r1 - r2) <= 1e-6) {
                mkFillet.Add(r1, e);
            } else {
                mkFillet.Add(r1, r2, e);
            }
            ++added;
        }

        if (added == 0) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "No valid edge indices for EdgeBlend");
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
        const double d1 = std::max(1e-4, params.distance1Mm);
        const double d2 = std::max(1e-4, params.distance2Mm);
        const double angRad = std::clamp(params.angleDeg, 1.0, 89.0) * kPi / 180.0;

        int added = 0;
        for (const int idx : params.edgeIndices) {
            if (idx < 1 || idx > nEdges) {
                continue;
            }
            const TopoDS_Edge& e = targetBody.edgeAt(idx);
            if (e.IsNull()) {
                continue;
            }

            TopoDS_Face refFace;
            if (edgeToFaces.Contains(e) && !edgeToFaces.FindFromKey(e).IsEmpty()) {
                refFace = TopoDS::Face(edgeToFaces.FindFromKey(e).First());
            }

            switch (params.mode) {
                case ChamferMode::Symmetric:
                    mkChamfer.Add(d1, e);
                    break;
                case ChamferMode::TwoDistances:
                    if (!refFace.IsNull()) {
                        mkChamfer.Add(d1, d2, e, refFace);
                    } else {
                        mkChamfer.Add(d1, e);
                    }
                    break;
                case ChamferMode::OffsetAndAngle:
                    if (!refFace.IsNull()) {
                        mkChamfer.AddDA(d1, angRad, e, refFace);
                    } else {
                        mkChamfer.Add(d1, e);
                    }
                    break;
            }
            ++added;
        }

        if (added == 0) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "No valid edge indices for Chamfer");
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
    if (targetBody.isNull() || std::abs(params.defaultThicknessMm) <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Shell requires valid solid and non-zero thickness");
    }

    try {
        // In ShellParams: positive = inward hollow; in OCCT Offset: negative = inward!
        const double occtOffset = -params.defaultThicknessMm;
        const int nFaces = targetBody.faceCount();

        ShapeList closingFaces;
        for (const int fIdx : params.openFaceIndices) {
            if (fIdx >= 1 && fIdx <= nFaces) {
                closingFaces.Append(targetBody.faceAt(fIdx));
            }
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
                        if (fIdx >= 1 && fIdx <= nFaces) {
                            mkThick.SetOffsetOnFace(targetBody.faceAt(fIdx), -customT);
                        }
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
    if (std::abs(params.angleDeg) <= 1e-6) {
        return Result<BrepBody>::success(targetBody);
    }

    try {
        BRepOffsetAPI_DraftAngle draftAlgo(targetBody.shape());
        const gp_Dir pullDir = toGpDir(params.pullDirection);
        const gp_Pln neutralPln(toGpAx3(params.neutralPlane));
        const double angRad = params.angleDeg * kPi / 180.0;
        const int nFaces = targetBody.faceCount();

        int added = 0;
        for (const int fIdx : params.faceIndices) {
            if (fIdx < 1 || fIdx > nFaces) {
                continue;
            }
            const TopoDS_Face& f = targetBody.faceAt(fIdx);
            draftAlgo.Add(f, pullDir, angRad, neutralPln);
            if (!draftAlgo.AddDone()) {
                draftAlgo.Remove(f);
                return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Draft face rejected by BRepOffsetAPI_DraftAngle");
            }
            ++added;
        }

        if (added == 0) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "No valid faces selected for Draft");
        }

        draftAlgo.Build();
        if (!draftAlgo.IsDone() || draftAlgo.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Draft operation failed to build");
        }
        return Result<BrepBody>::success(BrepBody(draftAlgo.Shape()));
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
    if (targetBody.isNull() || openSpinePointsUV.size() < 2 || thicknessMm <= 1e-4 || depthMm <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid Rib spine, thickness, or depth");
    }

    try {
        std::vector<Vec2> spine;
        spine.reserve(openSpinePointsUV.size());
        for (const Vec2& p : openSpinePointsUV) {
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

        auto runBoolean = [&](BRepAlgoAPI_BooleanOperation& op, double fuzzyTol) -> Result<BrepBody> {
            op.SetArguments(args);
            op.SetTools(tools);
            op.SetRunParallel(true);
            op.SetNonDestructive(true);
            op.SetFuzzyValue(fuzzyTol);
            op.Build();
            if (!op.IsDone() || op.Shape().IsNull()) {
                return Result<BrepBody>::failure(ErrorCode::BooleanFailed, "OCCT Boolean operation failed");
            }
            try {
                op.SimplifyResult(true, true, Precision::Angular());
            } catch (const Standard_Failure&) {
            }
            return Result<BrepBody>::success(BrepBody(op.Shape()));
        };

        auto execWithFuzzyFallback = [&](auto makeOp) -> Result<BrepBody> {
            {
                auto op = makeOp();
                auto r = runBoolean(op, 1e-5);
                if (r.ok()) return r;
            }
            auto opRetry = makeOp();
            return runBoolean(opRetry, 1e-3);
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
        splitter.SetFuzzyValue(1e-5);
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

Result<BrepBody> ModelingOps::patternBody(
    const BrepBody& seedBody,
    const PatternParams& params,
    bool uniteInstances) {
    if (seedBody.isNull()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Pattern seed body is null");
    }

    try {
        std::vector<TopoDS_Shape> instances;

        if (params.type == PatternParams::Type::Linear) {
            const int n1 = std::max(1, params.count1);
            const int n2 = std::max(1, params.count2);
            const Vec3 d1 = params.dir1.normalized();
            const Vec3 d2 = params.dir2.normalized();
            instances.reserve(static_cast<std::size_t>(n1 * n2));

            for (int i = 0; i < n1; ++i) {
                for (int j = 0; j < n2; ++j) {
                    const Vec3 offset = d1 * (i * params.pitch1Mm) + d2 * (j * params.pitch2Mm);
                    instances.push_back(translateShape(seedBody.shape(), offset));
                }
            }
        } else {
            const int n = std::max(1, params.circularCount);
            const gp_Ax1 axis(toGpPnt(params.axisOrigin), toGpDir(params.axisDir));
            const double stepDeg = (std::abs(std::abs(params.spanAngleDeg) - 360.0) < 1e-4)
                                       ? (params.spanAngleDeg / n)
                                       : ((n > 1) ? (params.spanAngleDeg / (n - 1)) : 0.0);
            instances.reserve(static_cast<std::size_t>(n));

            for (int i = 0; i < n; ++i) {
                if (i == 0) {
                    instances.push_back(seedBody.shape());
                } else {
                    gp_Trsf rot;
                    rot.SetRotation(axis, (i * stepDeg) * kPi / 180.0);
                    BRepBuilderAPI_Transform xform(seedBody.shape(), rot, true);
                    instances.push_back(xform.Shape());
                }
            }
        }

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
            fuseOp.SetFuzzyValue(1e-5);
            fuseOp.Build();
            if (fuseOp.IsDone() && !fuseOp.Shape().IsNull()) {
                try {
                    fuseOp.SimplifyResult(true, true, Precision::Angular());
                } catch (const Standard_Failure&) {
                }
                return Result<BrepBody>::success(BrepBody(fuseOp.Shape()));
            }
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
    if (sourceBody.isNull() || scaleFactor <= 1e-6) {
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

} // namespace ugnx

#include "ugnx/ui/brand_art.h"
#include "ugnx/ui/viewport_3d.h"
#include "../scene_bounds.h"

#include "ugnx/feature/sketch_placement.h"
#include "ugnx/ui/block_ui_panel.h"
#include "ugnx/ui/command_registry.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/viewport_hud.h"
#include <BRepAdaptor_Curve.hxx>
#include <Standard_Failure.hxx>
#include <QClipboard>
#include <QCoreApplication>
#include <QOpenGLContext>
#include <QHelpEvent>
#include <QLocale>
#include <QToolTip>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopLoc_Location.hxx>
#include <bit>
#include <limits>
#include <QAction>
#include <QCursor>
#include <QEvent>
#include <QFileDialog>
#include <QFont>
#include <QFontMetricsF>
#include <QGenericMatrix>
#include <QGuiApplication>
#include <QInputDevice>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLineF>
#include <QLinearGradient>
#include <QMatrix4x4>
#include <QMenu>
#include <QMetaMethod>
#include <QMouseEvent>
#include <QNativeGestureEvent>
#include <QDebug>
#include <QOpenGLFramebufferObject>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QScopeGuard>
#include <QScopedValueRollback>
#include <QSignalBlocker>
#include <QSurfaceFormat>
#include <QVariant>
#include <QVector3D>
#include <QWheelEvent>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <unordered_map>

namespace ugnx::ui {

namespace {

#ifdef Q_OS_WIN
void configureWindowPresentation() {
    // DWM presents the composed window. Waiting for vblank again in Qt stalls
    // the UI thread even for progress-bar repaints while the viewport is hidden.
    auto format = QSurfaceFormat::defaultFormat();
    format.setSwapInterval(0);
    QSurfaceFormat::setDefaultFormat(format);
}
Q_COREAPP_STARTUP_FUNCTION(configureWindowPresentation)
#endif

constexpr double kPi = 3.14159265358979323846;
constexpr double kFovDeg = 32.0;

QFont badgeFont() {
#ifdef Q_OS_MACOS
    return ds::uiFont(7);
#else
    return QFont(QStringLiteral("Microsoft YaHei UI"), 7);
#endif
}

constexpr int kRightPanThreshold = 5;
constexpr int kRadialThreshold = 14;
struct RadialItem { const char* label; const char* command; const char* registryId = nullptr; };
constexpr std::array<RadialItem, 8> sketchRadial{{
    {"轮廓线", "UG_SKETCH_PROFILE"}, {"直线", "UG_SKETCH_LINE"}, {"圆", "UG_SKETCH_CIRCLE"},
    {"矩形", "UG_SKETCH_RECTANGLE"}, {"完成草图", "UG_SKETCH_FINISH"}, {"快速修剪", "UG_SKETCH_QUICK_TRIM"},
    {"快速尺寸", "UG_SKETCH_DIMENSION"}, {"几何约束", "UG_SKETCH_CONSTRAINTS", "UG_SKETCH_CONSTRAINT"}
}};
constexpr std::array<RadialItem, 8> modelRadial{{
    {"适合窗口", "UG_VIEW_FIT"}, {"带边着色", "UG_VIEW_SHADED_EDGES"}, {"淡化线框", "UG_VIEW_WIREFRAME_DIMMED"},
    {"测量", "UG_ANALYSIS_MEASURE", "UG_ANALYZE_MEASURE"}, {"正三轴测", "UG_VIEW_TRIMETRIC"}, {"动态剖切", "UG_VIEW_SECTIONING", "UG_VIEW_SECTION_TOGGLE"},
    {"隐藏所选", "UG_EDIT_BLANK_SELECTED"}, {"撤销", "UG_EDIT_UNDO"}
}};

int radialSector(QPoint offset) {
    if (std::hypot(offset.x(), offset.y()) < 22) return -1;
    const double angle = std::atan2(double(offset.x()), double(-offset.y()));
    return (int(std::floor(angle / (kPi / 4) + 0.5)) + 8) % 8;
}

struct CameraBasis {
    Vec3 eye;
    Vec3 fwd;
    Vec3 right;
    Vec3 up;
    double aspect = 1.0;
    double tanHalfFov = 0.2867453857588079; // tan(16 deg)
    double orthoHalfH = 75.0;
};

CameraBasis computeCameraBasis(
    const Vec3& target,
    double distance,
    const Vec3& forwardIn,
    const Vec3& upIn,
    int viewportW,
    int viewportH) {
    CameraBasis cb;
    cb.fwd = forwardIn.normalized();
    if (cb.fwd.lengthSq() < 1e-12) {
        cb.fwd = Vec3{-0.57735, 0.57735, -0.57735}.normalized();
    }

    Vec3 upRef = upIn.normalized();
    Vec3 r = cb.fwd.cross(upRef);
    if (r.lengthSq() < 1e-8) {
        upRef = (std::abs(cb.fwd.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{0.0, 1.0, 0.0};
        r = cb.fwd.cross(upRef);
    }
    cb.right = r.normalized();
    cb.up = cb.right.cross(cb.fwd).normalized();

    const double safeDist = std::max(1.0, distance);
    cb.eye = target - cb.fwd * safeDist;
    cb.aspect = static_cast<double>(std::max(1, viewportW)) / static_cast<double>(std::max(1, viewportH));
    cb.tanHalfFov = std::tan(kFovDeg * 0.5 * kPi / 180.0);
    cb.orthoHalfH = safeDist * cb.tanHalfFov;
    return cb;
}

QMatrix4x4 makeViewMatrix(const CameraBasis& cb, const Vec3& target) {
    QMatrix4x4 m;
    m.lookAt(
        QVector3D(static_cast<float>(cb.eye.x), static_cast<float>(cb.eye.y), static_cast<float>(cb.eye.z)),
        QVector3D(static_cast<float>(target.x), static_cast<float>(target.y), static_cast<float>(target.z)),
        QVector3D(static_cast<float>(cb.up.x), static_cast<float>(cb.up.y), static_cast<float>(cb.up.z)));
    return m;
}

float cameraNearZ(double distance) { return float(std::max(0.05, distance * 0.004)); }
float cameraFarZ(double distance) { return float(std::max(5000.0, distance * 60.0)); }

std::pair<double, double> cameraRayBounds(const Ray3D& ray, const Vec3& forward, double distance, bool ortho) {
    const double farZ = cameraFarZ(distance);
    if (ortho) return {0.0, 2 * farZ}; // Ray starts at -farZ.
    const double cosine = ray.direction.dot(forward.normalized());
    return {cameraNearZ(distance) / cosine, farZ / cosine};
}

QMatrix4x4 makeProjMatrix(const CameraBasis& cb, double camDistance, bool ortho) {
    QMatrix4x4 p;
    const float nearZ = cameraNearZ(camDistance);
    const float farZ = cameraFarZ(camDistance);
    if (ortho) {
        const float hh = static_cast<float>(cb.orthoHalfH);
        const float hw = static_cast<float>(cb.orthoHalfH * cb.aspect);
        p.ortho(-hw, hw, -hh, hh, -farZ, farZ);
    } else {
        p.perspective(static_cast<float>(kFovDeg), static_cast<float>(cb.aspect), nearZ, farZ);
    }
    return p;
}

QMatrix4x4 rigidTransformToMatrix(const RigidTransform& xf) {
    return QMatrix4x4(
        static_cast<float>(xf.rot[0]), static_cast<float>(xf.rot[1]), static_cast<float>(xf.rot[2]), static_cast<float>(xf.trans.x),
        static_cast<float>(xf.rot[3]), static_cast<float>(xf.rot[4]), static_cast<float>(xf.rot[5]), static_cast<float>(xf.trans.y),
        static_cast<float>(xf.rot[6]), static_cast<float>(xf.rot[7]), static_cast<float>(xf.rot[8]), static_cast<float>(xf.trans.z),
        0.0f, 0.0f, 0.0f, 1.0f);
}

double datumAxisLength(double cameraDistance) {
    return std::clamp(cameraDistance * 0.14, 18.0, 65.0);
}

double distancePointToSegment2D(const QPointF& p, const QPointF& a, const QPointF& b) {
    const QPointF ab = b - a;
    const double lenSq = ab.x() * ab.x() + ab.y() * ab.y();
    if (lenSq < 1e-9) {
        return std::hypot(p.x() - a.x(), p.y() - a.y());
    }
    const double t = std::clamp(((p.x() - a.x()) * ab.x() + (p.y() - a.y()) * ab.y()) / lenSq, 0.0, 1.0);
    const QPointF proj = a + ab * t;
    return std::hypot(p.x() - proj.x(), p.y() - proj.y());
}

double distanceVec2ToSegment(const Vec2& p, const Vec2& a, const Vec2& b) {
    const Vec2 ab = b - a;
    const double lenSq = ab.lengthSq();
    if (lenSq < 1e-12) {
        return (p - a).length();
    }
    const double t = std::clamp((p - a).dot(ab) / lenSq, 0.0, 1.0);
    return (p - (a + ab * t)).length();
}

bool segmentIntersectsRect2D(const QPointF& a, const QPointF& b, const QRectF& r) {
    if (std::max(a.x(), b.x()) < r.left() || std::min(a.x(), b.x()) > r.right() ||
        std::max(a.y(), b.y()) < r.top() || std::min(a.y(), b.y()) > r.bottom()) return false;
    if (r.contains(a) || r.contains(b)) {
        return true;
    }
    const QLineF seg(a, b);
    const std::array<QLineF, 4> borders{{
        QLineF(r.topLeft(), r.topRight()),
        QLineF(r.topRight(), r.bottomRight()),
        QLineF(r.bottomRight(), r.bottomLeft()),
        QLineF(r.bottomLeft(), r.topLeft()),
    }};
    for (const QLineF& bd : borders) {
        if (seg.intersects(bd, nullptr) == QLineF::BoundedIntersection) {
            return true;
        }
    }
    return false;
}

bool sameTopoRefIdentity(const TopoRef& a, const TopoRef& b) {
    return a.componentInstanceTag == b.componentInstanceTag &&
           a.sceneBodyTag == b.sceneBodyTag &&
           a.bodyFeatureTag == b.bodyFeatureTag &&
           a.kind == b.kind &&
           a.transientIndex == b.transientIndex &&
           a.pointSnap == b.pointSnap &&
           (a.pointSnap != "exact" || (a.exactPickPoint - b.exactPickPoint).lengthSq() <= 1e-12);
}

bool refMatchesBodyOwner(const TopoRef& r, SafeTag compInstTag, SafeTag bodyTag, SafeTag featTag) {
    if (compInstTag != kNullTag) {
        if (r.componentInstanceTag != kNullTag) {
            if (r.componentInstanceTag != compInstTag) return false;
        } else if (r.bodyFeatureTag != kNullTag && r.bodyFeatureTag != compInstTag) {
            return false;
        }
        if (r.sceneBodyTag != kNullTag && bodyTag != kNullTag) return r.sceneBodyTag == bodyTag;
        return !r.bodyFeatureTag || r.bodyFeatureTag == compInstTag || r.bodyFeatureTag == bodyTag || r.bodyFeatureTag == featTag;
    }
    if (r.componentInstanceTag != kNullTag) {
        return false;
    }
    if (r.sceneBodyTag != kNullTag && bodyTag != kNullTag) {
        return r.sceneBodyTag == bodyTag;
    }
    if (r.bodyFeatureTag == kNullTag) {
        return true;
    }
    return (r.bodyFeatureTag == bodyTag) || (r.bodyFeatureTag == featTag);
}

bool hoverMatchesBodyOwner(const PickHit& hit, SafeTag component, SafeTag body) {
    return hit.componentInstanceTag == component && hit.objectTag == body;
}

SafeTag displayTag(const PartDocument& doc, const SceneBodyObject& body) {
    return doc.layers().allObjectProps().contains(body.bodyTag) ? body.bodyTag : body.ownerFeatureTag;
}

bool bodyVisible(const PartDocument& doc, const SceneBodyObject& body) {
    const auto& layers = doc.layers();
    const auto& all = layers.allObjectProps();
    const auto it = all.find(displayTag(doc, body));
    return it == all.end() ? layers.isLayerVisible(layers.workLayer()) :
           !it->second.hidden && layers.isLayerVisible(it->second.layer);
}

bool componentVisible(const AssemblyDocument& doc, const AssemblyComponent& comp) {
    return comp.part && !comp.isSubAssemblyNode && doc.isEffectivelyVisible(comp);
}

// Resolve the side once for both shaders, the BVH and all auxiliary point tests.
// Sketch slicing supplies the reversed sketch normal in side mode 2.
std::optional<PickClipPlane> sectionClip(const Viewport3D& view) {
    const bool slicing = view.isInSketchTask() && view.isSketchSliceActive();
    if (!slicing && !view.isDynamicSectionEnabled()) return {};
    const auto& plane = slicing ? view.activeSketch()->plane() : view.sectionPlane();
    const int sectionSideMode = slicing ? 2 : 1;
    const Vec3 sectionNormal = slicing ? -plane.zAxis.normalized() : plane.zAxis.normalized();
    const Vec3 effectiveNormal = sectionSideMode == 2 ? -sectionNormal : sectionNormal;
    return PickClipPlane{plane.origin, effectiveNormal, 1e-4};
}

bool keepsPoint(const std::optional<PickClipPlane>& clip, const Vec3& p) {
    return !clip || (p - clip->origin).dot(clip->normal) <= clip->tolerance;
}

const ObjectDisplayProps& displayProps(const PartDocument& doc, const SceneBodyObject& body) {
    const auto& all = doc.layers().allObjectProps();
    const auto it = all.find(displayTag(doc, body));
    static const ObjectDisplayProps defaults;
    return it == all.end() ? defaults : it->second;
}

float bodyAlpha(const ObjectDisplayProps& props, const AssemblyComponent* comp, RenderStyleMode style, bool sketch) {
    float alpha = std::clamp(1.0f - props.translucencyPercent / 100.0f, 0.0f, 1.0f);
    if (comp && comp->useOverrideColor) alpha *= comp->overrideColor.a;
    if (style == RenderStyleMode::TranslucentXRay) alpha = std::min(alpha, 0.36f);
    if (sketch) alpha = std::min(alpha, comp ? 0.48f : 0.52f);
    return alpha;
}

bool bodyOccludes(const PartDocument& doc, const SceneBodyObject& body, const AssemblyComponent* comp,
                  RenderStyleMode style, bool sketch) {
    return !body.isCurve && (style == RenderStyleMode::WireframeDimmedHidden ||
        bodyAlpha(displayProps(doc, body), comp, style, sketch) >= 0.99f);
}

const AssemblyComponent* contextWorkComponent(const PartDocument* part, const AssemblyDocument* assembly,
                                             const AssemblyDocument* context, SafeTag workTag) {
    if (!part || assembly || !context || workTag == kNullTag) return nullptr;
    return context->findComponent(workTag);
}

template<class Visitor>
void visitContextPeerBodies(const AssemblyDocument* context, const AssemblyComponent* work, Visitor visit) {
    if (!work) return;
    const auto workInverse = context->designWorldTransform(*work).inverse();
    for (const auto& peer : context->components()) {
        if (peer.instanceTag == work->instanceTag || !componentVisible(*context, peer)) continue;
        const auto placement = workInverse.compose(context->designWorldTransform(peer));
        for (const auto& body : peer.part->activeBodies()) {
            if (bodyVisible(*peer.part, body)) visit(peer, body, placement);
        }
    }
}

detail::FramingBounds visibleSceneBounds(const PartDocument* part, const AssemblyDocument* assembly,
                                         SafeTag movingBody, const RigidTransform& moveXf) {
    detail::FramingBounds scene;
    if (assembly) {
        scene.reserve(assembly->components().size());
        for (const auto& comp : assembly->components()) {
            if (!componentVisible(*assembly, comp)) continue;
            const auto xf = assembly->displayWorldTransform(comp);
            for (const auto& body : comp.part->activeBodies()) {
                if (bodyVisible(*comp.part, body))
                    scene.expand(detail::placedBounds(body.mesh.bounds, xf));
            }
        }
    } else if (part) {
        scene.reserve(part->activeBodies().size());
        for (const auto& body : part->activeBodies()) {
            if (bodyVisible(*part, body))
                scene.expand(body.bodyTag == movingBody ? detail::placedBounds(body.mesh.bounds, moveXf)
                                                        : body.mesh.bounds);
        }
    }
    return scene;
}

template<class Visitor>
void visitSectionComponents(const AssemblyDocument& assembly, Visitor visit) {
    static constexpr std::array palette{
        ColorRgba::fromRgb8(0xE0, 0x7A, 0x5F), ColorRgba::fromRgb8(0x8C, 0x6A, 0x0E),
        ColorRgba::fromRgb8(0x81, 0xB2, 0x9A), ColorRgba::fromRgb8(0xF2, 0xCC, 0x8F),
        ColorRgba::fromRgb8(0xAD, 0x5D, 0x86), ColorRgba::fromRgb8(0x2F, 0x85, 0x5A),
        ColorRgba::fromRgb8(0xF1, 0x5B, 0xB5), ColorRgba::fromRgb8(0x78, 0x75, 0x6E)
    };
    const auto& steel = MaterialLibrary::defaultMaterial();
    auto usesDefaultSteel = [&](const AssemblyComponent& comp) {
        if (!comp.part || comp.useOverrideColor) return false;
        const auto& mat = comp.part->material();
        return mat.id == steel.id && mat.baseColor.r == steel.baseColor.r &&
               mat.baseColor.g == steel.baseColor.g && mat.baseColor.b == steel.baseColor.b;
    };
    const auto& components = assembly.components();
    const bool sharedSteel = std::count_if(components.begin(), components.end(), usesDefaultSteel) > 1;
    size_t steelIndex = 0;
    std::map<std::array<float, 3>, size_t> occurrences;
    for (const auto& comp : components) {
        if (!comp.part) continue;
        const auto& base = comp.useOverrideColor ? comp.overrideColor : comp.part->material().baseColor;
        ColorRgba color{std::lerp(base.r, 1.f, .23f), std::lerp(base.g, .92f, .18f),
                        std::lerp(base.b, .76f, .12f), 1.f};
        if (sharedSteel && usesDefaultSteel(comp)) {
            color = palette[steelIndex++ % palette.size()];
        } else {
            const size_t repeat = occurrences[{base.r, base.g, base.b}]++;
            if (repeat > 0) {
                const auto& accent = palette[(repeat - 1) % palette.size()];
                color = {std::lerp(color.r, accent.r, .38f), std::lerp(color.g, accent.g, .38f),
                         std::lerp(color.b, accent.b, .38f), 1.f};
            }
        }
        if (componentVisible(assembly, comp)) visit(comp, color);
    }
}

Vec3 componentLocalCenter(const AssemblyComponent& comp) {
    if (!comp.part) return Vec3{0.0, 0.0, 0.0};
    BoundingBox3D box;
    for (const auto& b : comp.part->activeBodies()) {
        if (b.mesh.bounds.valid()) {
            box.expand(b.mesh.bounds);
        }
    }
    return box.valid() ? box.center() : Vec3{0.0, 0.0, 0.0};
}

Vec3 componentWorldCenter(const AssemblyDocument& doc, const AssemblyComponent& comp) {
    const RigidTransform xf = doc.displayWorldTransform(comp);
    return xf.applyPoint(componentLocalCenter(comp));
}

void hashCombineU64(std::uint64_t& seed, std::uint64_t val) noexcept {
    seed ^= val + 0x9e3779b97f4a7c15ULL + (seed << 6) + (seed >> 2);
}

void hashCombineDouble(std::uint64_t& seed, double v) noexcept {
    const auto q = static_cast<std::int64_t>(std::llround(v * 1000.0));
    hashCombineU64(seed, static_cast<std::uint64_t>(q));
}

std::uint64_t computeSectionSceneSignature(
    const PartDocument* partDoc,
    const AssemblyDocument* assyDoc,
    const AssemblyDocument* context,
    const AssemblyComponent* work,
    bool seeThruPeers,
    const CoordinateSystem& secPlane) {
    std::uint64_t h = 1469598103934665603ULL;
    hashCombineDouble(h, secPlane.origin.x);
    hashCombineDouble(h, secPlane.origin.y);
    hashCombineDouble(h, secPlane.origin.z);
    hashCombineDouble(h, secPlane.zAxis.x);
    hashCombineDouble(h, secPlane.zAxis.y);
    hashCombineDouble(h, secPlane.zAxis.z);

    auto hashPlacement = [&](const RigidTransform& xf) {
        // Rounding a rotation coefficient can move the cut appreciably on a long part.
        for (double r : xf.rot) hashCombineU64(h, std::hash<double>{}(r));
        hashCombineU64(h, qHashMulti(0, xf.trans.x, xf.trans.y, xf.trans.z));
    };
    if (assyDoc != nullptr) {
        hashCombineU64(h, 0xA551ULL);
        hashCombineU64(h, assyDoc->isExplodedViewActive() ? 1ULL : 0ULL);
        visitSectionComponents(*assyDoc, [&](const AssemblyComponent& comp, ColorRgba capColor) {
            hashCombineU64(h, comp.instanceTag);
            hashCombineDouble(h, capColor.r);
            hashCombineDouble(h, capColor.g);
            hashCombineDouble(h, capColor.b);
            hashPlacement(assyDoc->displayWorldTransform(comp));
            for (const auto& b : comp.part->activeBodies()) {
                if (b.isCurve || b.isSheet) continue;
                const bool vis = bodyVisible(*comp.part, b);
                if (!vis) continue;
                hashCombineU64(h, b.bodyTag);
                hashCombineU64(h, std::hash<TopoDS_Shape>{}(b.brep.shape()));
                hashCombineU64(h, b.mesh.vertices.size());
                hashCombineU64(h, b.mesh.indices.size());
                hashCombineDouble(h, b.mesh.bounds.minPt.x);
                hashCombineDouble(h, b.mesh.bounds.maxPt.x);
                hashCombineDouble(h, b.mesh.bounds.maxPt.z);
            }
        });
    } else if (partDoc != nullptr) {
        hashCombineU64(h, 0xFA27ULL);
        for (const auto& b : partDoc->activeBodies()) {
            if (b.isCurve || b.isSheet) continue;
            const bool vis = bodyVisible(*partDoc, b);
            if (!vis) continue;
            hashCombineU64(h, b.bodyTag);
            hashCombineU64(h, std::hash<TopoDS_Shape>{}(b.brep.shape()));
            hashCombineU64(h, b.mesh.vertices.size());
            hashCombineU64(h, b.mesh.indices.size());
            hashCombineDouble(h, b.mesh.bounds.minPt.x);
            hashCombineDouble(h, b.mesh.bounds.minPt.y);
            hashCombineDouble(h, b.mesh.bounds.minPt.z);
            hashCombineDouble(h, b.mesh.bounds.maxPt.x);
            hashCombineDouble(h, b.mesh.bounds.maxPt.y);
            hashCombineDouble(h, b.mesh.bounds.maxPt.z);
        }
        if (work) {
            hashCombineU64(h, work->instanceTag);
            hashCombineU64(h, seeThruPeers);
            if (!seeThruPeers) {
                visitContextPeerBodies(context, work, [&](const AssemblyComponent& peer, const SceneBodyObject& b,
                                                           const RigidTransform& placement) {
                    if (b.isCurve || b.isSheet || b.brep.isNull()) return;
                    hashCombineU64(h, peer.instanceTag);
                    hashPlacement(placement);
                    hashCombineU64(h, b.bodyTag);
                    hashCombineU64(h, b.mesh.meshRevisionId);
                    hashCombineU64(h, std::hash<TopoDS_Shape>{}(b.brep.shape()));
                });
            }
        }
    }
    return h;
}

std::unordered_map<const Viewport3D*, std::uint64_t>& sectionSignatureMap() {
    static std::unordered_map<const Viewport3D*, std::uint64_t> sMap;
    return sMap;
}

// Ensures every section cap mesh has 45-degree cross-section hatch polylines if none were pre-populated
void ensureSectionCapHatchLines(RenderMesh& cap, const CoordinateSystem& plane) {
    if (cap.vertices.empty() || cap.indices.size() < 3) return;

    bool hasExplicitHatch = false;
    const Vec3 diag45 = (plane.xAxis + plane.yAxis).normalized();
    int diag2PtCount = 0;
    for (const auto& ep : cap.edges) {
        if (!ep.isSharpOrBoundary || ep.isSeam || ep.edgeIndex <= 0) {
            hasExplicitHatch = true;
            break;
        }
        if (ep.points.size() == 2) {
            const Vec3 d = (ep.points[1] - ep.points[0]).normalized();
            if (std::abs(d.dot(diag45)) > 0.998) {
                ++diag2PtCount;
            }
        }
    }
    if (hasExplicitHatch || diag2PtCount >= 3) {
        return;
    }

    double minS = 1e30, maxS = -1e30;
    for (const auto& v : cap.vertices) {
        const Vec2 uv = plane.projectToUV(Vec3{v.px, v.py, v.pz});
        const double s = (uv.x - uv.y) * 0.7071067811865475;
        minS = std::min(minS, s);
        maxS = std::max(maxS, s);
    }
    if (!(minS < maxS)) return;

    const double span = maxS - minS;
    const double pitch = std::clamp(span / 18.0, 2.5, 10.0);
    const double startS = std::ceil(minS / pitch) * pitch;

    for (double sVal = startS; sVal < maxS - 1e-4; sVal += pitch) {
        std::vector<double> tCrossings;
        for (std::size_t ti = 0; ti + 2 < cap.indices.size(); ti += 3) {
            const auto& v0 = cap.vertices[cap.indices[ti]];
            const auto& v1 = cap.vertices[cap.indices[ti + 1]];
            const auto& v2 = cap.vertices[cap.indices[ti + 2]];
            const std::array<Vec2, 3> uv{{
                plane.projectToUV(Vec3{v0.px, v0.py, v0.pz}),
                plane.projectToUV(Vec3{v1.px, v1.py, v1.pz}),
                plane.projectToUV(Vec3{v2.px, v2.py, v2.pz}),
            }};
            std::array<double, 3> sv{{
                (uv[0].x - uv[0].y) * 0.7071067811865475 - sVal,
                (uv[1].x - uv[1].y) * 0.7071067811865475 - sVal,
                (uv[2].x - uv[2].y) * 0.7071067811865475 - sVal,
            }};
            std::array<double, 3> tv{{
                (uv[0].x + uv[0].y) * 0.7071067811865475,
                (uv[1].x + uv[1].y) * 0.7071067811865475,
                (uv[2].x + uv[2].y) * 0.7071067811865475,
            }};

            double hits[3];
            int hitCount = 0;
            for (int e = 0; e < 3; ++e) {
                const int nxt = (e + 1) % 3;
                const double sA = sv[e];
                const double sB = sv[nxt];
                if ((sA < 0.0 && sB >= 0.0) || (sB < 0.0 && sA >= 0.0)) {
                    const double denom = sB - sA;
                    if (std::abs(denom) > 1e-12) {
                        const double frac = -sA / denom;
                        if (hitCount < 3) {
                            hits[hitCount++] = tv[e] + frac * (tv[nxt] - tv[e]);
                        }
                    }
                }
            }
            if (hitCount >= 2) {
                tCrossings.push_back(std::min(hits[0], hits[1]));
                tCrossings.push_back(std::max(hits[0], hits[1]));
            }
        }
        if (tCrossings.size() < 2) continue;

        // Merge overlapping collinear intervals from adjacent triangles on this scanline
        std::vector<std::pair<double, double>> intervals;
        intervals.reserve(tCrossings.size() / 2);
        for (std::size_t i = 0; i + 1 < tCrossings.size(); i += 2) {
            if (tCrossings[i + 1] - tCrossings[i] > 1e-4) {
                intervals.emplace_back(tCrossings[i], tCrossings[i + 1]);
            }
        }
        if (intervals.empty()) continue;
        std::sort(intervals.begin(), intervals.end());

        std::vector<std::pair<double, double>> merged;
        merged.push_back(intervals.front());
        for (std::size_t i = 1; i < intervals.size(); ++i) {
            if (intervals[i].first <= merged.back().second + 0.05) {
                merged.back().second = std::max(merged.back().second, intervals[i].second);
            } else {
                merged.push_back(intervals[i]);
            }
        }

        for (const auto& [t0, t1] : merged) {
            if (t1 - t0 < 0.2) continue;
            const Vec2 uv0{(t0 + sVal) * 0.7071067811865475, (t0 - sVal) * 0.7071067811865475};
            const Vec2 uv1{(t1 + sVal) * 0.7071067811865475, (t1 - sVal) * 0.7071067811865475};
            EdgePolyline hp;
            hp.edgeIndex = 0;
            hp.isSharpOrBoundary = false;
            hp.isSeam = false;
            hp.points = {plane.toWorld(uv0), plane.toWorld(uv1)};
            cap.edges.push_back(std::move(hp));
        }
    }
}

// Event filter handling Tab switching, Return commit, Escape cancel, and direct numeric entry for Sketch Dynamic Input
class SketchDynamicInputFilter final : public QObject {
public:
    SketchDynamicInputFilter(
        Viewport3D* viewport,
        QLineEdit* input1,
        QLineEdit* input2,
        std::function<bool()> onCommit,
        std::function<void()> onCancel)
        : QObject(viewport),
          viewport_(viewport),
          input1_(input1),
          input2_(input2),
          onCommit_(std::move(onCommit)),
          onCancel_(std::move(onCancel)) {}

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (event->type() != QEvent::KeyPress || !input1_ || !input1_->isVisible()) {
            return QObject::eventFilter(watched, event);
        }

        auto* ke = static_cast<QKeyEvent*>(event);
        const int key = ke->key();

        if (key == Qt::Key_Tab || key == Qt::Key_Backtab) {
            if (input2_ && input2_->isVisible()) {
                if (input1_->hasFocus()) {
                    input2_->setFocus();
                    input2_->selectAll();
                } else {
                    input1_->setFocus();
                    input1_->selectAll();
                }
            } else {
                input1_->setFocus();
                input1_->selectAll();
            }
            return true;
        }

        if (key == Qt::Key_Return || key == Qt::Key_Enter) {
            if (onCommit_ && onCommit_()) {
                return true;
            }
            return QObject::eventFilter(watched, event);
        }

        if (key == Qt::Key_Escape && (watched == input1_ || watched == input2_)) {
            if (onCancel_) {
                onCancel_();
            }
            return true;
        }

        if (watched == viewport_ && !(ke->modifiers() & (Qt::ControlModifier | Qt::AltModifier))) {
            const QString txt = ke->text();
            if (txt.size() == 1) {
                const QChar ch = txt[0];
                if (ch.isDigit() || ch == QLatin1Char('-') || ch == QLatin1Char('.')) {
                    input1_->setFocus();
                    input1_->setProperty("userEdited", true);
                    input1_->setText(txt);
                    input1_->setCursorPosition(1);
                    return true;
                }
            }
        }

        return QObject::eventFilter(watched, event);
    }

private:
    Viewport3D* viewport_ = nullptr;
    QLineEdit* input1_ = nullptr;
    QLineEdit* input2_ = nullptr;
    std::function<bool()> onCommit_;
    std::function<void()> onCancel_;
};

// Keep the low end of the scalar legend and the shaded model in sync across themes.
QColor heatmapLow(const ds::UiPalette& pal) {
    return pal.dark ? pal.warningBg : pal.accent;
}
const std::array<QColor, 4> kHeatmapUpperStops{{
    QColor(47, 133, 90), QColor(163, 201, 58),
    QColor(234, 179, 8), QColor(235, 45, 40)
}};
const QColor kHeatmapNeutral(100, 100, 100);
const QColor kHeatmapUnmeasured(174, 170, 162);

EdgeInspectionInfo hoverEdgeInfo(const SceneBodyObject& body, int index) {
    if (body.brep.edgeCount() <= 256) return body.brep.inspectEdge(index);
    EdgeInspectionInfo info;
    info.edgeIndex = index;
    try {
        BRepAdaptor_Curve curve(body.brep.edgeAt(index));
        if (curve.GetType() == GeomAbs_Circle) {
            info.kind = AnalyticCurveKind::Circle;
            info.radius = curve.Circle().Radius();
            info.closed = std::abs(curve.LastParameter() - curve.FirstParameter()) >= 2 * kPi - 1e-7;
            return info;
        }
        if (curve.GetType() == GeomAbs_Line) {
            info.kind = AnalyticCurveKind::Line;
            info.lengthMm = curve.Value(curve.FirstParameter()).Distance(curve.Value(curve.LastParameter()));
            return info;
        }
    } catch (const Standard_Failure&) {
        // Degenerate imported edges may only have a display polyline.
    }
    const auto& edges = body.mesh.edges;
    const auto it = std::lower_bound(edges.begin(), edges.end(), index,
        [](const EdgePolyline& poly, int i) { return poly.edgeIndex < i; });
    if (it != edges.end() && it->edgeIndex == index) {
        for (std::size_t j = 1; j < it->points.size(); ++j)
            info.lengthMm += (it->points[j] - it->points[j - 1]).length();
    }
    return info;
}

const FaceTriRange* faceRange(const RenderMesh& mesh, int index) {
    if (index < 1 || std::size_t(index) >= mesh.faceRanges.size()) return nullptr;
    const auto& range = mesh.faceRanges[index];
    if (!range.indexCount || std::size_t(range.firstIndex) + range.indexCount > mesh.indices.size()) return nullptr;
    return &range;
}

struct GpuScalar {
    float value, weight;
};

GpuScalar scalarSample(const RenderMesh& mesh, std::size_t i) {
    const auto& mask = mesh.scalarValidMask;
    const float value = mesh.vertices[i].scalarField;
    if (!std::isfinite(value) || (!mask.empty() && (i >= mask.size() || !mask[i]))) return {0, 0};
    return {value, 1};
}

struct GpuSolidVertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b;
    GpuScalar scalar;
};

struct GpuLineVertex {
    float px, py, pz;
    float r, g, b, a;
    float distancePx = 0;
};

constexpr const char* kSolidVertSrc = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;
layout(location = 3) in vec2 aScalar;
uniform int uUnsignedScalar;

uniform mat4 uModel;
uniform mat4 uMVP;
uniform mat3 uNormalMat;
uniform int uUseUniformBaseColor;
uniform vec3 uUniformBaseColor;

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vColor;
out vec2 vScalar;

void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(uNormalMat * aNormal);
    vColor = uUseUniformBaseColor != 0 ? uUniformBaseColor : aColor;
    vScalar = uUnsignedScalar != 0 && aScalar.x < 0.0 ? vec2(0.0) : aScalar;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

constexpr const char* kSolidFragSrc = R"(#version 330 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vColor;
in vec2 vScalar;

uniform vec3 uCameraPos;
uniform vec3 uCamForward;
uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform int uOrtho;
uniform float uAlpha;
uniform int uRenderMode; // 0=Studio, 1=Zebra, 2=Heatmap, 3=Preview, 4=Flat, 5=Selected body
uniform vec3 uBodySelectionColor;
uniform float uMetallic;
uniform float uRoughness;

uniform int uSectionEnabled;
uniform vec3 uSectionOrigin;
uniform vec3 uSectionNormal;

uniform float uScalarMin;
uniform float uScalarMax;

out vec4 FragColor;

uniform vec3 uHeatmapStops[5];
uniform vec3 uHeatmapNeutral;
uniform vec3 uHeatmapUnmeasured;

vec3 evalRainbow(float t) {
    t = clamp(t, 0.0, 1.0);
    if (t < 0.125) return mix(uHeatmapStops[0], uHeatmapNeutral, t * 8.0);
    if (t < 0.25) return mix(uHeatmapNeutral, uHeatmapStops[1], (t - 0.125) * 8.0);
    if (t < 0.50) return mix(uHeatmapStops[1], uHeatmapStops[2], (t - 0.25) * 4.0);
    if (t < 0.75) return mix(uHeatmapStops[2], uHeatmapStops[3], (t - 0.50) * 4.0);
    return mix(uHeatmapStops[3], uHeatmapStops[4], (t - 0.75) * 4.0);
}

void main() {
    if (uSectionEnabled != 0) {
        if (dot(vWorldPos - uSectionOrigin, uSectionNormal) > 1e-4) {
            discard;
        }
    }

    if (uRenderMode == 4) {
        FragColor = vec4(vColor, uAlpha);
        return;
    }
    vec3 N = normalize(vNormal);
    bool backFace = !gl_FrontFacing;
    if (backFace) {
        N = -N;
    }

    vec3 V = (uOrtho != 0) ? normalize(-uCamForward) : normalize(uCameraPos - vWorldPos);

    if (uRenderMode == 1) {
        vec3 R = reflect(-V, N);
        float wave = sin(R.z * 28.0 + R.x * 11.0 + R.y * 7.0);
        float stripe = smoothstep(-0.09, 0.09, wave);
        vec3 zebra = mix(vec3(0.12, 0.12, 0.11), vec3(1.0, 0.99, 0.97), stripe);
        float rim = pow(1.0 - max(dot(N, V), 0.0), 2.5);
        vec3 finalCol = mix(zebra, vColor, 0.14) + vec3(0.16, 0.15, 0.13) * rim;
        FragColor = vec4(finalCol, uAlpha);
        return;
    }

    if (uRenderMode == 2) {
        float denom = max(1e-6, uScalarMax - uScalarMin);
        // Interpolate valid measurements only. Unknowns must not pull values toward zero.
        float t = (vScalar.x / max(vScalar.y, 1e-6) - uScalarMin) / denom;
        vec3 hm = vScalar.y < 0.5 ? uHeatmapUnmeasured : evalRainbow(t);
        float ndv = max(dot(N, V), 0.0);
        FragColor = vec4(hm * (0.64 + 0.36 * ndv), uAlpha);
        return;
    }

    if (uRenderMode == 3) {
        float ndv = max(dot(N, V), 0.0);
        float fresnel = pow(1.0 - ndv, 2.2);
        vec3 col = vColor * (0.55 + 0.45 * ndv) + vec3(0.22) * fresnel;
        FragColor = vec4(col, uAlpha);
        return;
    }

    // 3-Light Industrial CAD Studio Shader (Key Headlight + Warm Sky Fill + Cool Rim Fresnel)
    vec3 baseCol = backFace && (uSectionEnabled != 0)
        ? mix(vColor, vec3(0.76, 0.46, 0.32), 0.42)
        : vColor;

    vec3 Lkey  = normalize(V - uCamRight * 0.32 + uCamUp * 0.48);
    vec3 Lsky  = normalize(vec3(0.25, -0.35, 0.90));
    vec3 Lback = normalize(-V + uCamRight * 0.45 - uCamUp * 0.25);

    float diffKey  = max(dot(N, Lkey), 0.0);
    float diffSky  = max(dot(N, Lsky), 0.0) * 0.32;
    float diffBack = max(dot(N, Lback), 0.0) * 0.18;

    vec3 H = normalize(Lkey + V);
    float shininess = mix(96.0, 18.0, clamp(uRoughness, 0.05, 0.95));
    float spec = pow(max(dot(N, H), 0.0), shininess) * mix(0.18, 0.52, clamp(uMetallic, 0.0, 1.0));
    float rim = pow(1.0 - max(dot(N, V), 0.0), 3.2) * 0.16;

    vec3 ambient = baseCol * 0.27;
    vec3 diffuse = baseCol * (0.62 * diffKey + diffSky + diffBack);
    vec3 specTint = mix(vec3(1.0), baseCol + vec3(0.35), 0.35 * uMetallic);
    vec3 lit = ambient + diffuse + specTint * spec + vec3(0.86, 0.84, 0.78) * rim;

    lit = clamp(lit, 0.0, 1.0);
    if (uRenderMode == 5) lit = mix(lit, uBodySelectionColor, 0.72);
    FragColor = vec4(lit, uAlpha);
}
)";

constexpr const char* kLineVertSrc = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aColor;
layout(location = 2) in float aDistancePx;
noperspective out float vDistancePx;

uniform mat4 uModel;
uniform mat4 uMVP;
uniform int uScreenSpaceNdc;
uniform vec3 uBackgroundTop;
uniform vec3 uBackgroundBottom;
uniform int uUseUniformLineColor;
uniform vec4 uUniformLineColor;

out vec3 vWorldPos;
out vec4 vColor;

void main() {
    vDistancePx = aDistancePx;
    vColor = uUseUniformLineColor != 0 ? uUniformLineColor : aColor;
    if (uScreenSpaceNdc != 0) {
        vWorldPos = vec3(0.0);
        vColor = vec4(mix(uBackgroundBottom, uBackgroundTop, aPos.y * 0.5 + 0.5), 1.0);
        gl_Position = vec4(aPos.xy, 0.999, 1.0);
    } else {
        vec4 wp = uModel * vec4(aPos, 1.0);
        vWorldPos = wp.xyz;
        gl_Position = uMVP * vec4(aPos, 1.0);
    }
}
)";

constexpr const char* kLineFragSrc = R"(#version 330 core
in vec3 vWorldPos;
in vec4 vColor;
noperspective in float vDistancePx;
uniform int uDashDot;
uniform int uStudioGround;
uniform vec4 uGroundFootprint; // Center XY and shadow radii in world millimeters.
uniform float uGridStep;

uniform int uSectionEnabled;
uniform vec3 uSectionOrigin;
uniform vec3 uSectionNormal;

out vec4 FragColor;

float gridCoverage(vec2 xy, float pitch) {
    vec2 cell = xy / pitch;
    vec2 pixel = max(fwidth(cell), vec2(0.0001));
    vec2 distancePx = abs(fract(cell + 0.5) - 0.5) / pixel;
    vec2 line = (1.0 - smoothstep(vec2(0.1), vec2(1.15), distancePx))
              * (1.0 - smoothstep(vec2(0.15), vec2(0.5), pixel));
    return max(line.x, line.y);
}

void main() {
    if (uStudioGround != 0) {
        vec2 delta = vWorldPos.xy - uGroundFootprint.xy;
        float radius = length(delta / uGroundFootprint.zw);
        float shadow = 0.25 * (1.0 - smoothstep(0.12, 1.45, radius));
        float fade = 1.0 - smoothstep(12.0, 20.0, length(delta) / uGridStep);
        float grid = fade * (0.12 * gridCoverage(vWorldPos.xy, uGridStep)
                           + 0.13 * gridCoverage(vWorldPos.xy, 5.0 * uGridStep));
        float alpha = shadow + grid * (1.0 - shadow);
        vec3 color = mix(vColor.rgb, vec3(0.075, 0.072, 0.065), shadow / max(alpha, 0.0001));
        FragColor = vec4(color, alpha);
        return;
    }
    if (uSectionEnabled != 0) {
        if (dot(vWorldPos - uSectionOrigin, uSectionNormal) > 1e-4) {
            discard;
        }
    }
    if (uDashDot != 0) {
        float phase = mod(vDistancePx, 16.0);
        if ((phase > 8.0 && phase < 11.0) || phase > 13.0) discard;
    }
    FragColor = vColor;
}
)";

QString constraintBadgeText(SketchConstraintKind kind) {
    switch (kind) {
    case SketchConstraintKind::Horizontal:     return QStringLiteral("H");
    case SketchConstraintKind::Vertical:       return QStringLiteral("V");
    case SketchConstraintKind::Perpendicular:  return QStringLiteral("⊥");
    case SketchConstraintKind::Parallel:       return QStringLiteral("∥");
    case SketchConstraintKind::Tangent:        return QStringLiteral("T");
    case SketchConstraintKind::Concentric:     return QStringLiteral("◎");
    case SketchConstraintKind::EqualLength:
    case SketchConstraintKind::EqualRadius:    return QStringLiteral("=");
    case SketchConstraintKind::Symmetric:      return QStringLiteral("⌯");
    case SketchConstraintKind::Midpoint:       return QStringLiteral("M");
    case SketchConstraintKind::Fixed:          return QStringLiteral("固");
    case SketchConstraintKind::Collinear:      return QStringLiteral("共");
    case SketchConstraintKind::Coincident:
    case SketchConstraintKind::PointOnCurve:
    default:                                   return QString();
    }
}

void drawArrowHead(QPainter& p, const QPointF& from, const QPointF& to, const QColor& col, double head) {
    const double dx = to.x() - from.x();
    const double dy = to.y() - from.y();
    const double len = std::hypot(dx, dy);
    if (len < 1e-3) return;
    const double ux = dx / len;
    const double uy = dy / len;
    QPolygonF tri;
    tri << to
        << QPointF(to.x() - ux * head - uy * head * 0.52, to.y() - uy * head + ux * head * 0.52)
        << QPointF(to.x() - ux * head + uy * head * 0.52, to.y() - uy * head - ux * head * 0.52);
    p.setPen(Qt::NoPen);
    p.setBrush(col);
    p.drawPolygon(tri);
}

void drawHudArrow(QPainter& p, const QPointF& from, const QPointF& to, const QColor& col, double width = 1.8, double head = 6.0) {
    p.setPen(QPen(col, width, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawLine(from, to);
    drawArrowHead(p, from, to, col, head);
}

template<class Project>
QPainterPath regionPath(const SketchClosedRegion& region, Project project) {
    QPainterPath path;
    path.setFillRule(Qt::OddEvenFill);
    auto add = [&](const std::vector<Vec2>& polygon) {
        if (polygon.size() < 3) return;
        path.moveTo(project(polygon.front()));
        for (size_t i = 1; i < polygon.size(); ++i) path.lineTo(project(polygon[i]));
        path.closeSubpath();
    };
    add(region.outerPolygonUV);
    for (const auto& hole : region.holePolygonsUV) add(hole);
    return path;
}

int regionAtUV(const std::vector<SketchClosedRegion>& regions, const Vec2& uv, double boundaryTol) {
    int nearest = 0;
    double distance = boundaryTol;
    for (const auto& r : regions) {
        if (regionPath(r, [](Vec2 p) { return QPointF(p.x, p.y); }).contains({uv.x, uv.y})) return r.regionId;
        auto test = [&](const std::vector<Vec2>& loop) {
            for (size_t i = 0; i < loop.size(); ++i) {
                double d = distanceVec2ToSegment(uv, loop[i], loop[(i+1) % loop.size()]);
                if (d < distance) { nearest = r.regionId; distance = d; }
            }
        };
        test(r.outerPolygonUV);
        for (const auto& hole : r.holePolygonsUV) test(hole);
    }
    return nearest;
}

std::uint64_t sketchGeometrySignature(const Sketch& sk) {
    std::uint64_t h = 0;
    auto real = [&](double v) { hashCombineU64(h, std::bit_cast<std::uint64_t>(v)); };
    const auto& pl = sk.plane();
    for (Vec3 v : {pl.origin, pl.xAxis, pl.yAxis, pl.zAxis}) { real(v.x); real(v.y); real(v.z); }
    for (const auto& p : sk.points()) { hashCombineU64(h, p.id); real(p.pos.x); real(p.pos.y); }
    for (const auto& c : sk.curves()) {
        for (int k : {c.id, int(c.type), c.p1, c.p2, c.p3, int(c.construction)}) hashCombineU64(h, k);
        for (int id : c.splinePoints) hashCombineU64(h, id);
        real(c.radius); real(c.minorRadius); real(c.rotationRad);
    }
    return h;
}

RenderMesh sketchCurveMesh(const Sketch& sketch, bool construction) {
    Sketch subset = sketch;
    std::erase_if(subset.curvesMut(), [&](const auto& c) { return c.construction != construction; });
    RenderMesh mesh;
    for (const auto& [a, b] : SketchSolverAndTools::sampleCurveSegmentsForDisplay(subset, 96)) {
        const Vec3 start = sketch.plane().toWorld(a), end = sketch.plane().toWorld(b);
        if (mesh.edges.empty() || (mesh.edges.back().points.back() - start).lengthSq() > 1e-14) {
            mesh.edges.emplace_back();
            mesh.edges.back().points.push_back(start);
        }
        mesh.edges.back().points.push_back(end);
    }
    return mesh;
}

int findNearestSketchCurve(const Sketch& sk, const Vec2& uv, double maxTolMm, bool linesOnly = false) {
    int bestId = 0;
    double bestDist = maxTolMm;

    for (const auto& c : sk.curves()) {
        if (linesOnly && c.type != SketchCurveType::LineSegment) continue;
        double d = 1e30;
        switch (c.type) {
        case SketchCurveType::LineSegment: {
            const auto* a = sk.findPoint(c.p1);
            const auto* b = sk.findPoint(c.p2);
            if (a && b) d = distanceVec2ToSegment(uv, a->pos, b->pos);
            break;
        }
        case SketchCurveType::Circle: {
            if (const auto* cp = sk.findPoint(c.p1)) {
                d = std::abs((uv - cp->pos).length() - c.radius);
            }
            break;
        }
        case SketchCurveType::Arc: {
            const auto* cp = sk.findPoint(c.p1);
            const auto* ps = sk.findPoint(c.p2);
            const auto* pe = sk.findPoint(c.p3);
            if (cp && ps && pe) {
                const double a0 = std::atan2(ps->pos.y - cp->pos.y, ps->pos.x - cp->pos.x);
                double a1 = std::atan2(pe->pos.y - cp->pos.y, pe->pos.x - cp->pos.x);
                while (a1 <= a0) a1 += 2.0 * kPi;
                double ang = std::atan2(uv.y - cp->pos.y, uv.x - cp->pos.x);
                while (ang < a0) ang += 2.0 * kPi;
                if (ang <= a1 + 0.08) {
                    d = std::abs((uv - cp->pos).length() - c.radius);
                } else {
                    d = std::min((uv - ps->pos).length(), (uv - pe->pos).length());
                }
            }
            break;
        }
        case SketchCurveType::Ellipse: {
            if (const auto* cp = sk.findPoint(c.p1)) {
                const double cs = std::cos(c.rotationRad);
                const double sn = std::sin(c.rotationRad);
                Vec2 prev;
                for (int i = 0; i <= 48; ++i) {
                    const double a = (2.0 * kPi * i) / 48.0;
                    const double lx = c.radius * std::cos(a);
                    const double ly = c.minorRadius * std::sin(a);
                    const Vec2 pt = cp->pos + Vec2{lx * cs - ly * sn, lx * sn + ly * cs};
                    if (i > 0) d = std::min(d, distanceVec2ToSegment(uv, prev, pt));
                    prev = pt;
                }
            }
            break;
        }
        case SketchCurveType::Spline: {
            std::vector<Vec2> pts;
            for (int pid : c.splinePoints) {
                if (const auto* sp = sk.findPoint(pid)) pts.push_back(sp->pos);
            }
            for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                d = std::min(d, distanceVec2ToSegment(uv, pts[i], pts[i + 1]));
            }
            break;
        }
        }
        if (d < bestDist) {
            bestDist = d;
            bestId = c.id;
        }
    }
    return bestId;
}

std::vector<const BrepBody*> collectVisibleBackgroundBodies(
    const PartDocument* partDoc, const AssemblyDocument* assembly, const AssemblyDocument* context,
    SafeTag workTag, std::vector<BrepBody>& placedPeers) {
    std::vector<const BrepBody*> out;
    if (!partDoc) return out;
    for (const auto& b : partDoc->activeBodies()) {
        if (b.brep.isNull() || b.isCurve) continue;
        if (!bodyVisible(*partDoc, b)) {
            continue;
        }
        out.push_back(&b.brep);
    }
    const auto* work = contextWorkComponent(partDoc, assembly, context, workTag);
    visitContextPeerBodies(context, work, [&](const AssemblyComponent&, const SceneBodyObject& body, const RigidTransform& xf) {
        if (body.brep.isNull()) return;
        // Locate the shared B-rep without copying its geometry on each cursor event.
        gp_Trsf placement;
        placement.SetValues(xf.rot[0], xf.rot[1], xf.rot[2], xf.trans.x,
                            xf.rot[3], xf.rot[4], xf.rot[5], xf.trans.y,
                            xf.rot[6], xf.rot[7], xf.rot[8], xf.trans.z);
        placedPeers.emplace_back(body.brep.shape().Moved(TopLoc_Location(placement)));
    });
    for (const auto& body : placedPeers) out.push_back(&body);
    return out;
}

struct AngularDimensionGeometry {
    Vec2 vertex, dirA, dirB;
    double sweep = 0;
};

std::optional<AngularDimensionGeometry> angularGeometry(const Sketch& sketch, const SketchDimension& dim) {
    const auto* a = sketch.findCurve(dim.entityA);
    const auto* b = sketch.findCurve(dim.entityB);
    if (!a || !b || a->type != SketchCurveType::LineSegment || b->type != SketchCurveType::LineSegment) return {};
    const Vec2 p = sketch.findPoint(a->p1)->pos, q = sketch.findPoint(b->p1)->pos;
    Vec2 da = (sketch.findPoint(a->p2)->pos - p).normalized();
    Vec2 db = (sketch.findPoint(b->p2)->pos - q).normalized();
    const double cross = da.cross(db);
    if (std::abs(cross) < 1e-8) return {};
    Vec2 vertex = p + da * ((q-p).cross(db) / cross);
    if (da.dot(db) * std::cos(dim.value * kPi / 180.0) < 0) db = -db;
    if ((da + db).dot(dim.labelOffsetUV) < 0) { da = -da; db = -db; }
    return AngularDimensionGeometry{vertex, da, db, std::atan2(da.cross(db), da.dot(db))};
}

bool computeDimensionAnchors(const Sketch& sk, const SketchDimension& dim, Vec2& anchorA, Vec2& anchorB, bool& hasTwo) {
    hasTwo = false;
    if (dim.kind == SketchDimensionKind::Angular) {
        if (auto arc = angularGeometry(sk, dim)) {
            anchorA = anchorB = arc->vertex;
            return true;
        }
    }
    if (dim.kind == SketchDimensionKind::Radius || dim.kind == SketchDimensionKind::Diameter) {
        const auto* cv = sk.findCurve(dim.entityA);
        if (!cv) return false;
        const auto* cp = sk.findPoint(cv->p1);
        if (!cp) return false;
        anchorA = cp->pos;
        anchorB = cp->pos + Vec2{cv->radius * 0.7071, cv->radius * 0.7071};
        return true;
    }
    if (dim.entityAIsPoint && dim.entityBIsPoint) {
        const auto* pa = sk.findPoint(dim.entityA);
        const auto* pb = sk.findPoint(dim.entityB);
        if (!pa || !pb) return false;
        anchorA = pa->pos;
        anchorB = pb->pos;
        hasTwo = true;
        return true;
    }
    if (!dim.entityAIsPoint) {
        const auto* cv = sk.findCurve(dim.entityA);
        if (!cv) return false;
        const auto* pa = sk.findPoint(cv->p1);
        const auto* pb = sk.findPoint(cv->p2);
        if (!pa || !pb) return false;
        anchorA = pa->pos;
        anchorB = pb->pos;
        hasTwo = true;
        return true;
    }
    return false;
}

bool createThreePointGeometry(SketchInteractiveTool tool, Sketch& sk, Vec2 a, Vec2 b, Vec2 c) {
    const Vec2 axis = b - a;
    if (axis.length() < 1e-7) return false;
    switch (tool) {
    case SketchInteractiveTool::Arc3Point: return sk.addArc3Points(a, b, c) != 0;
    case SketchInteractiveTool::Circle3Point: return sk.addCircle3Points(a, b, c) != 0;
    case SketchInteractiveTool::RotatedRectangle3Pt: return !sk.addRotatedRectangle3Point(a, b, c).empty();
    case SketchInteractiveTool::EllipseCenter:
        return sk.addEllipse(a, axis.length(), std::abs(axis.normalized().cross(c-a)), std::atan2(axis.y, axis.x)) != 0;
    case SketchInteractiveTool::ArcCenterEndpoints: {
        if ((c-a).length() < 1e-7) return false;
        const Vec2 end = a + (c-a).normalized() * axis.length();
        return (end-b).length() > 1e-7 && sk.addArcCenterEndpoints(a, b, end) != 0;
    }
    default: return false;
    }
}

bool isDynamicInputSketchTool(SketchInteractiveTool tool) {
    switch (tool) {
    case SketchInteractiveTool::Line:
    case SketchInteractiveTool::ProfileContinuous:
    case SketchInteractiveTool::CircleCenter:
    case SketchInteractiveTool::Rectangle2Point:
    case SketchInteractiveTool::CenterRectangle:
    case SketchInteractiveTool::ObroundSlot:
    case SketchInteractiveTool::RegularPolygon:
        return true;
    default:
        return false;
    }
}

void updateSketchDynamicInputBoxes(
    SketchInteractiveTool tool,
    bool inSketch,
    const std::vector<Vec2>& strokePts,
    const Vec2& curUV,
    const QPoint& cursorScreenPos,
    int vpW,
    int vpH,
    QLineEdit* in1,
    QLineEdit* in2,
    bool resetUserEdited = false) {
    if (!in1 || !in2) return;

    if (resetUserEdited) {
        in1->setProperty("userEdited", false);
        in2->setProperty("userEdited", false);
    }

    if (!inSketch || strokePts.empty() || !isDynamicInputSketchTool(tool)) {
        in1->hide();
        in2->hide();
        return;
    }

    bool show1 = true;
    bool show2 = true;
    double val1 = 0.0;
    double val2 = 0.0;
    QString tip1;
    QString tip2;

    const Vec2 pFirst = strokePts.front();
    const Vec2 pLast  = strokePts.back();

    switch (tool) {
    case SketchInteractiveTool::Line:
    case SketchInteractiveTool::ProfileContinuous: {
        const Vec2 d = curUV - pLast;
        val1 = d.length();
        val2 = (val1 > 1e-6) ? (std::atan2(d.y, d.x) * 180.0 / kPi) : 0.0;
        tip1 = QStringLiteral("长度 L (mm)");
        tip2 = QStringLiteral("角度 ∠ (deg)");
        break;
    }
    case SketchInteractiveTool::CircleCenter: {
        val1 = 2.0 * (curUV - pFirst).length();
        show2 = false;
        tip1 = QStringLiteral("直径 Φ (mm)");
        break;
    }
    case SketchInteractiveTool::Rectangle2Point: {
        val1 = std::abs(curUV.x - pFirst.x);
        val2 = std::abs(curUV.y - pFirst.y);
        tip1 = QStringLiteral("宽度 W (mm)");
        tip2 = QStringLiteral("高度 H (mm)");
        break;
    }
    case SketchInteractiveTool::CenterRectangle: {
        val1 = 2.0 * std::abs(curUV.x - pFirst.x);
        val2 = 2.0 * std::abs(curUV.y - pFirst.y);
        tip1 = QStringLiteral("中心矩形宽 W (mm)");
        tip2 = QStringLiteral("中心矩形高 H (mm)");
        break;
    }
    case SketchInteractiveTool::ObroundSlot: {
        if (strokePts.size() == 1) {
            val1 = (curUV - pFirst).length();
            val2 = 12.0;
        } else {
            val1 = (strokePts[1] - pFirst).length();
            val2 = std::max(4.0, 2.0 * distanceVec2ToSegment(curUV, pFirst, strokePts[1]));
        }
        tip1 = QStringLiteral("中心距 L (mm)");
        tip2 = QStringLiteral("腰形槽宽 D (mm)");
        break;
    }
    case SketchInteractiveTool::RegularPolygon: {
        const Vec2 d = curUV - pFirst;
        val1 = d.length();
        val2 = (val1 > 1e-6) ? (std::atan2(d.y, d.x) * 180.0 / kPi) : 0.0;
        tip1 = QStringLiteral("外接圆半径 R (mm)");
        tip2 = QStringLiteral("起始角 ∠ (deg)");
        break;
    }
    default:
        in1->hide();
        in2->hide();
        return;
    }

    const int x1 = std::clamp(cursorScreenPos.x() + 22, 6, std::max(6, vpW - in1->width() - 6));
    const int y1 = std::clamp(cursorScreenPos.y() + 18, 6, std::max(6, vpH - in1->height() - 6));
    in1->move(x1, y1);
    in1->setToolTip(tip1);
    if (!in1->property("userEdited").toBool()) {
        QSignalBlocker b1(in1);
        in1->setText(QString::number(val1, 'f', 2));
        if (in1->hasFocus()) in1->selectAll();
    }
    if (show1 && !in1->isVisible()) in1->show();

    if (show2) {
        const int x2 = std::clamp(cursorScreenPos.x() + 22, 6, std::max(6, vpW - in2->width() - 6));
        const int y2 = std::clamp(cursorScreenPos.y() + 46, 6, std::max(6, vpH - in2->height() - 6));
        in2->move(x2, y2);
        in2->setToolTip(tip2);
        if (!in2->property("userEdited").toBool()) {
            QSignalBlocker b2(in2);
            in2->setText(QString::number(val2, 'f', 2));
            if (in2->hasFocus()) in2->selectAll();
        }
        if (!in2->isVisible()) in2->show();
    } else {
        in2->hide();
    }
}

} // namespace

// ============================================================================
// Viewport3D Construction & Lifecycle
// ============================================================================

Viewport3D::Viewport3D(QWidget* parent)
    : QOpenGLWidget(parent) {
    QSurfaceFormat fmt = QSurfaceFormat::defaultFormat();
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    fmt.setStencilBufferSize(8);
    fmt.setSamples(4);
    setFormat(fmt);

    setAutoFillBackground(false);
    setMouseTracking(true);
    importCard_ = new QWidget(this);
    importCard_->setObjectName(QStringLiteral("NxImportProgressCard"));
    importCard_->setAttribute(Qt::WA_TransparentForMouseEvents);
    importCard_->setAttribute(Qt::WA_NoSystemBackground);
    importCard_->hide();
    importHudTimer_.setSingleShot(true);
    importHudTimer_.setTimerType(Qt::PreciseTimer);
    connect(&importHudTimer_, &QTimer::timeout, this, [this] {
        if (importFinishedElapsed_.isValid()) {
            const auto elapsed = importFinishedElapsed_.elapsed();
            if (elapsed >= 1360) {
                clearImportProgressState();
                return;
            }
            importHudTimer_.start(elapsed < 1200 ? int(1200 - elapsed) : 16);
        } else if (importProgress_.visible && !importProgress_.failed && importElapsed_.elapsed() < 2000) {
            // Redraw when ETA becomes eligible even if progress has stopped changing.
            importHudTimer_.start(int(2000 - importElapsed_.elapsed()));
        }
        update();
    });
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(320, 240);
    quickPickHoldTimer_ = new QTimer(this);
    quickPickHoldTimer_->setSingleShot(true);
    quickPickHoldTimer_->setInterval(450);
    connect(quickPickHoldTimer_, &QTimer::timeout, this, &Viewport3D::quickPickHeld);

    trackpadRollHudTimer_.setSingleShot(true);
    trackpadRollHudTimer_.setTimerType(Qt::PreciseTimer);
    connect(&trackpadRollHudTimer_, &QTimer::timeout, this, [this] {
        trackpadRollHudActive_ = false;
        update();
    });

    onCanvasInput_ = new QLineEdit(this);
    onCanvasInput_->setFixedSize(94, 24);
    onCanvasInput_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    onCanvasInput_->hide();

    connect(onCanvasInput_, &QLineEdit::returnPressed, this, [this]() {
        if (!manipulator_.visible) return;
        const QString txt = onCanvasInput_->text().trimmed();
        double val = manipulator_.currentValue;
        bool valid = false;
        if (partDoc_) {
            const auto res = partDoc_->expressions().evaluateFormula(txt.toStdString());
            if (res.ok()) {
                val = *res.value;
                valid = true;
            }
        }
        if (!valid) {
            val = txt.toDouble(&valid);
        }
        if (valid) {
            manipulator_.currentValue = val;
            emit manipulatorDragged(manipulator_.parameterKey, val);
            setFocus();
            update();
        }
    });

    // Compact NX On-Cursor Sketch Dynamic Input Boxes (72x24 px at +(22,18) & +(22,46))
    dynInput1_ = new QLineEdit(this);
    dynInput1_->setFixedSize(72, 24);
    dynInput1_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    dynInput1_->hide();

    dynInput2_ = new QLineEdit(this);
    dynInput2_->setFixedSize(72, 24);
    dynInput2_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    dynInput2_->hide();

    connect(dynInput1_, &QLineEdit::textEdited, this, [this]() {
        dynInput1_->setProperty("userEdited", true);
    });
    connect(dynInput2_, &QLineEdit::textEdited, this, [this]() {
        dynInput2_->setProperty("userEdited", true);
    });

    auto commitSketchDynamicInput = [this]() -> bool {
        if (!isInSketchTask() || !activeSketch_ || strokePointsUV_.empty() || !isDynamicInputSketchTool(sketchTool_)) {
            return false;
        }

        auto evalBox = [this](QLineEdit* box, double fallback, std::string* formulaOut = nullptr) -> double {
            if (!box) return fallback;
            const QString raw = box->text().trimmed();
            if (raw.isEmpty()) {
                if (formulaOut) *formulaOut = QString::number(fallback, 'f', 2).toStdString();
                return fallback;
            }
            if (partDoc_) {
                const auto res = partDoc_->expressions().evaluateFormula(raw.toStdString());
                if (res.ok()) {
                    if (formulaOut) *formulaOut = raw.toStdString();
                    return *res.value;
                }
            }
            bool ok = false;
            const double v = raw.toDouble(&ok);
            if (ok) {
                if (formulaOut) *formulaOut = raw.toStdString();
                return v;
            }
            if (formulaOut) *formulaOut = QString::number(fallback, 'f', 2).toStdString();
            return fallback;
        };

        const Vec2 cur = currentSnap_.snappedUV;
        const Vec2 pFirst = strokePointsUV_.front();
        const Vec2 pLast  = strokePointsUV_.back();
        bool committed = false;

        switch (sketchTool_) {
        case SketchInteractiveTool::Line:
        case SketchInteractiveTool::ProfileContinuous: {
            const Vec2 rawDelta = cur - pLast;
            const double defLen = std::max(1.0, rawDelta.length());
            const double defAng = (rawDelta.length() > 1e-6) ? (std::atan2(rawDelta.y, rawDelta.x) * 180.0 / kPi) : 0.0;
            std::string fLen, fAng;
            const double len = evalBox(dynInput1_, defLen, &fLen);
            const double angDeg = evalBox(dynInput2_, defAng, &fAng);
            const bool typedAngle = dynInput2_->property("userEdited").toBool();

            if (len > 1e-3) {
                if (partDoc_) partDoc_->pushUndoMark("动态输入草图直线");
                const double angRad = angDeg * kPi / 180.0;
                const Vec2 endUV = pLast + Vec2{len * std::cos(angRad), len * std::sin(angRad)};
                int p1 = 0;
                for (const auto& pt : activeSketch_->points()) {
                    if ((pt.pos - pLast).length() < 1e-3) { p1 = pt.id; break; }
                }
                if (p1 == 0) p1 = activeSketch_->addPoint(pLast);
                const int p2 = activeSketch_->addPoint(endUV);
                const int cid = activeSketch_->addLine(p1, p2);

                SketchDimension dLen;
                dLen.kind = SketchDimensionKind::LinearParallel;
                dLen.entityA = p1;
                dLen.entityB = p2;
                dLen.entityAIsPoint = true;
                dLen.entityBIsPoint = true;
                dLen.value = len;
                dLen.formulaText = fLen;
                dLen.labelOffsetUV = Vec2{0.0, 10.0};
                activeSketch_->addDimension(dLen);

                if (typedAngle) {
                    SketchDimension dAng;
                    dAng.kind = SketchDimensionKind::Angular;
                    dAng.entityA = cid;
                    dAng.entityB = 0;
                    dAng.entityAIsPoint = false;
                    dAng.value = angDeg;
                    dAng.formulaText = fAng;
                    dAng.labelOffsetUV = Vec2{0.0, -12.0};
                    activeSketch_->addDimension(dAng);
                } else if (std::abs(std::sin(angRad)) < 1e-3) {
                    activeSketch_->addConstraint(SketchConstraint{0, SketchConstraintKind::Horizontal, cid, 0, 0, false, false});
                } else if (std::abs(std::cos(angRad)) < 1e-3) {
                    activeSketch_->addConstraint(SketchConstraint{0, SketchConstraintKind::Vertical, cid, 0, 0, false, false});
                }

                if (sketchTool_ == SketchInteractiveTool::Line) {
                    strokePointsUV_.clear();
                } else {
                    strokePointsUV_.push_back(endUV);
                }
                committed = true;
            }
            break;
        }
        case SketchInteractiveTool::CircleCenter: {
            std::string fDia;
            const double dia = evalBox(dynInput1_, std::max(2.0, 2.0 * (cur - pFirst).length()), &fDia);
            if (dia > 0.2) {
                if (partDoc_) partDoc_->pushUndoMark("动态输入草图圆");
                const int cid = activeSketch_->addCircle(pFirst, dia * 0.5);
                if (cid > 0) {
                    SketchDimension dim;
                    dim.kind = SketchDimensionKind::Diameter;
                    dim.entityA = cid;
                    dim.entityAIsPoint = false;
                    dim.value = dia;
                    dim.formulaText = fDia;
                    dim.labelOffsetUV = Vec2{dia * 0.35 + 8.0, dia * 0.35 + 6.0};
                    activeSketch_->addDimension(dim);
                }
                strokePointsUV_.clear();
                committed = true;
            }
            break;
        }
        case SketchInteractiveTool::Rectangle2Point: {
            std::string fW, fH;
            const double w = std::abs(evalBox(dynInput1_, std::max(2.0, std::abs(cur.x - pFirst.x)), &fW));
            const double h = std::abs(evalBox(dynInput2_, std::max(2.0, std::abs(cur.y - pFirst.y)), &fH));
            if (w > 0.2 && h > 0.2) {
                if (partDoc_) partDoc_->pushUndoMark("动态输入两点矩形");
                const double sx = (cur.x >= pFirst.x) ? 1.0 : -1.0;
                const double sy = (cur.y >= pFirst.y) ? 1.0 : -1.0;
                const auto lines = activeSketch_->addRectangle2Point(pFirst, Vec2{pFirst.x + sx * w, pFirst.y + sy * h}, true);
                if (lines.size() == 4) {
                    SketchDimension dW;
                    dW.kind = SketchDimensionKind::LinearParallel;
                    dW.entityA = lines[0];
                    dW.entityAIsPoint = false;
                    dW.value = w;
                    dW.formulaText = fW;
                    dW.labelOffsetUV = Vec2{0.0, -10.0};
                    activeSketch_->addDimension(dW);

                    SketchDimension dH;
                    dH.kind = SketchDimensionKind::LinearParallel;
                    dH.entityA = lines[1];
                    dH.entityAIsPoint = false;
                    dH.value = h;
                    dH.formulaText = fH;
                    dH.labelOffsetUV = Vec2{12.0, 0.0};
                    activeSketch_->addDimension(dH);
                }
                strokePointsUV_.clear();
                committed = true;
            }
            break;
        }
        case SketchInteractiveTool::CenterRectangle: {
            std::string fW, fH;
            const double w = std::abs(evalBox(dynInput1_, std::max(4.0, 2.0 * std::abs(cur.x - pFirst.x)), &fW));
            const double h = std::abs(evalBox(dynInput2_, std::max(4.0, 2.0 * std::abs(cur.y - pFirst.y)), &fH));
            if (w > 0.2 && h > 0.2) {
                if (partDoc_) partDoc_->pushUndoMark("动态输入中心矩形");
                const auto lines = activeSketch_->addCenterRectangle(pFirst, w, h, true);
                if (lines.size() == 4) {
                    SketchDimension dW;
                    dW.kind = SketchDimensionKind::LinearParallel;
                    dW.entityA = lines[0];
                    dW.entityAIsPoint = false;
                    dW.value = w;
                    dW.formulaText = fW;
                    dW.labelOffsetUV = Vec2{0.0, -10.0};
                    activeSketch_->addDimension(dW);

                    SketchDimension dH;
                    dH.kind = SketchDimensionKind::LinearParallel;
                    dH.entityA = lines[1];
                    dH.entityAIsPoint = false;
                    dH.value = h;
                    dH.formulaText = fH;
                    dH.labelOffsetUV = Vec2{12.0, 0.0};
                    activeSketch_->addDimension(dH);
                }
                strokePointsUV_.clear();
                committed = true;
            }
            break;
        }
        case SketchInteractiveTool::ObroundSlot: {
            const Vec2 bRef = (strokePointsUV_.size() >= 2) ? strokePointsUV_[1] : cur;
            const Vec2 axisVec = bRef - pFirst;
            const Vec2 dir = (axisVec.length() > 1e-6) ? axisVec.normalized() : Vec2{1.0, 0.0};
            std::string fL, fD;
            const double len = std::abs(evalBox(dynInput1_, std::max(10.0, axisVec.length()), &fL));
            const double defDia = (strokePointsUV_.size() >= 2)
                ? std::max(4.0, 2.0 * distanceVec2ToSegment(cur, pFirst, bRef))
                : 12.0;
            const double dia = std::abs(evalBox(dynInput2_, defDia, &fD));
            if (len > 0.5 && dia > 0.5) {
                if (partDoc_) partDoc_->pushUndoMark("动态输入腰形槽");
                const auto curves = activeSketch_->addObroundSlot(pFirst, pFirst + dir * len, dia);
                if (curves.size() == 4) {
                    SketchDimension dDia;
                    dDia.kind = SketchDimensionKind::Diameter;
                    dDia.entityA = curves[0];
                    dDia.entityAIsPoint = false;
                    dDia.value = dia;
                    dDia.formulaText = fD;
                    dDia.labelOffsetUV = Vec2{-dia * 0.5 - 8.0, dia * 0.5 + 6.0};
                    activeSketch_->addDimension(dDia);

                    SketchDimension dLen;
                    dLen.kind = SketchDimensionKind::LinearParallel;
                    dLen.entityA = curves[1];
                    dLen.entityAIsPoint = false;
                    dLen.value = len;
                    dLen.formulaText = fL;
                    dLen.labelOffsetUV = Vec2{0.0, -dia * 0.5 - 8.0};
                    activeSketch_->addDimension(dLen);
                }
                strokePointsUV_.clear();
                committed = true;
            }
            break;
        }
        case SketchInteractiveTool::RegularPolygon: {
            const Vec2 rawDelta = cur - pFirst;
            const double defR = std::max(5.0, rawDelta.length());
            const double defAng = (rawDelta.length() > 1e-6) ? (std::atan2(rawDelta.y, rawDelta.x) * 180.0 / kPi) : 0.0;
            std::string fR, fAng;
            const double r = std::abs(evalBox(dynInput1_, defR, &fR));
            const double angDeg = evalBox(dynInput2_, defAng, &fAng);
            if (r > 0.5) {
                if (partDoc_) partDoc_->pushUndoMark("动态输入正多边形");
                const std::size_t prevCurves = activeSketch_->curves().size();
                const auto edges = activeSketch_->addRegularPolygon(pFirst, 6, r, angDeg * kPi / 180.0);
                if (!edges.empty()) {
                    int circumCircleId = 0;
                    for (std::size_t i = prevCurves; i < activeSketch_->curves().size(); ++i) {
                        const auto& cv = activeSketch_->curves()[i];
                        if (cv.construction && cv.type == SketchCurveType::Circle) {
                            circumCircleId = cv.id;
                            break;
                        }
                    }
                    if (circumCircleId > 0) {
                        SketchDimension dRad;
                        dRad.kind = SketchDimensionKind::Radius;
                        dRad.entityA = circumCircleId;
                        dRad.entityAIsPoint = false;
                        dRad.value = r;
                        dRad.formulaText = fR;
                        dRad.labelOffsetUV = Vec2{r * 0.7 + 8.0, r * 0.7 + 6.0};
                        activeSketch_->addDimension(dRad);
                    }
                }
                strokePointsUV_.clear();
                committed = true;
            }
            break;
        }
        default:
            break;
        }

        if (committed) {
            reSolveActiveSketch();
            updateSketchDynamicInputBoxes(
                sketchTool_, isInSketchTask(), strokePointsUV_, currentSnap_.snappedUV,
                lastMousePos_, width(), height(), dynInput1_, dynInput2_, true);
            setFocus();
            update();
            return true;
        }
        return false;
    };

    auto cancelSketchDynamicInput = [this]() {
        strokePointsUV_.clear();
        dynInput1_->hide();
        dynInput2_->hide();
        setFocus();
        update();
    };

    auto* dynFilter = new SketchDynamicInputFilter(
        this, dynInput1_, dynInput2_, commitSketchDynamicInput, cancelSketchDynamicInput);
    installEventFilter(dynFilter);
    dynInput1_->installEventFilter(dynFilter);
    dynInput2_->installEventFilter(dynFilter);

    hudToolbar_ = new HeadsUpViewToolbar(this);
    selectionChip_ = new SelectionChip(this);
    contextBanner_ = new InContextBanner(this);
    connect(hudToolbar_, &HeadsUpViewToolbar::commandRequested, this, &Viewport3D::radialCommandTriggered);
    connect(selectionChip_, &SelectionChip::clearClicked, this, [this] {
        clearSelection();
        emit selectionClearRequested();
    });
    connect(contextBanner_, &InContextBanner::returnClicked, this, [this] {
        emit radialCommandTriggered(QStringLiteral("UG_ASSY_RETURN_PARENT"));
    });
    connect(contextBanner_, &InContextBanner::seeThruToggled, this, &Viewport3D::setContextPeersSeeThru);
    for (auto* child : findChildren<QWidget*>(Qt::FindDirectChildrenOnly)) child->installEventFilter(this);
    for (auto* child : contextBanner_->findChildren<QWidget*>(Qt::FindDirectChildrenOnly)) child->installEventFilter(this);
    cursorBadgeTimer_.setSingleShot(true);
    cursorBadgeTimer_.setTimerType(Qt::PreciseTimer);
    cursorBadgeTimer_.setInterval(ds::motion::badgeDelayMs);
    connect(&cursorBadgeTimer_, &QTimer::timeout, this, [this] {
        if (!canShowCursorBadge()) return;
        cursorHoverSummary_ = hoverSummaryText();
        cursorBadgeReady_ = true;
        update();
    });
    setThemeMode(themeMode_);
    repositionHud();
}

Viewport3D::~Viewport3D() {
    sectionSignatureMap().erase(this);
    disconnect(contextDestruction_);
    releaseGlResources();
}

void Viewport3D::deleteGpuEntry(const GpuMeshEntry& entry) {
    const GLuint names[]{entry.solidVbo, entry.solidEbo, entry.sharpEdgeVbo, entry.allEdgeVbo, entry.scalarVbo};
    glDeleteBuffers(GLsizei(std::size(names)), names);
}

Viewport3D::GpuMeshEntry& Viewport3D::gpuEntry(std::uint64_t revision) {
    auto [it, inserted] = gpuMeshCache_.try_emplace(revision);
    auto& entry = it->second;
    if (inserted) {
        gpuLru_.push_front(revision);
        entry.lru = gpuLru_.begin();
    } else if (entry.lastFrame != gpuFrame_) {
        gpuLru_.splice(gpuLru_.begin(), gpuLru_, entry.lru);
    }
    entry.lastFrame = gpuFrame_;
    return entry;
}

void Viewport3D::trimGpuCache() {
    // Trim after all passes so even an oversized visible working set stays resident.
    constexpr std::size_t maxMeshes = 4096;
    constexpr std::size_t budget = 512ULL * 1024 * 1024;
    while (gpuMeshCache_.size() > maxMeshes || gpuBytes_ > budget) {
        const auto oldest = gpuMeshCache_.find(gpuLru_.back());
        if (oldest->second.lastFrame == gpuFrame_) break;
        gpuBytes_ -= oldest->second.bytes;
        deleteGpuEntry(oldest->second);
        gpuLru_.pop_back();
        gpuMeshCache_.erase(oldest);
    }
}

void Viewport3D::releaseGlResources() {
    if (!glReady_ && !solidShader_) return;
    makeCurrent();
    if (context() && QOpenGLContext::currentContext() == context()) {
        for (const auto& [revision, entry] : gpuMeshCache_) deleteGpuEntry(entry);
        glDeleteVertexArrays(1, &vao_);
        glDeleteBuffers(1, &vbo_);
        glDeleteBuffers(1, &ebo_);
        glDeleteBuffers(1, &screenQuadVbo_);
        glDeleteTextures(1, &hudTex_);
    }
    gpuMeshCache_.clear();
    gpuLru_.clear();
    gpuBytes_ = 0;
    uploadedHudSignature_.reset();
    solidShader_.reset();
    lineShader_.reset();
    hudShader_.reset();
    vao_ = vbo_ = ebo_ = screenQuadVbo_ = hudTex_ = 0;
    hudTexW_ = hudTexH_ = 0;
    glReady_ = false;
    if (context() && QOpenGLContext::currentContext() == context()) doneCurrent();
}

// ============================================================================
// Document, Theme, Render Style & Section Controls
// ============================================================================

void Viewport3D::setPartDocument(PartDocument* doc) {
    if (partDoc_ != doc) {
        clearPinnedMeasurements();
        defectMarkers_.clear();
        if (contextAssyDoc_) {
            const auto* work = contextAssyDoc_->findComponent(contextWorkCompTag_);
            if (!work || work->part.get() != doc) clearContextAssemblyForWorkPart();
        }
        clearNurbsPoleCage();
        modelSketches_.clear();
        selectedSketchRegions_.clear();
        syncSelectionChip();
        hoveredSketchRegion_.reset();
        setPartMoveBodyTag(kNullTag);
        wcsDynamicsActive_ = false;
        triadHandle_ = 0;
        quickPickHoldTimer_->stop();
    }
    ++hudRevision_;
    partDoc_ = doc;
    clearHover();
    syncContextBanner();
    hudToolbar_->syncState();
    sectionCapDirty_ = true;
    update();
}

void Viewport3D::setAssemblyDocument(AssemblyDocument* assyDoc) {
    if (assyDoc_ != assyDoc) {
        clearPinnedMeasurements();
        clearNurbsPoleCage();
        selectedSketchRegions_.clear();
        syncSelectionChip();
        hoveredSketchRegion_.reset();
        displayedDof_.reset();
        defectMarkers_.clear();
    }
    if (assyDoc && contextAssyDoc_) clearContextAssemblyForWorkPart();
    ++hudRevision_;
    assyDoc_ = assyDoc;
    if (assyDoc_) wcs_ = assyDoc_->referenceCsys();
    clearHover();
    syncContextBanner();
    if (assyDoc_ == nullptr) {
        assyMoveCompTag_ = kNullTag;
        triadHandle_ = 0;
    }
    sectionCapDirty_ = true;
    update();
}

void Viewport3D::setContextAssemblyForWorkPart(AssemblyDocument* contextAssy, SafeTag workCompInstanceTag) {
    ++hudRevision_;
    const auto* work = contextAssy ? contextAssy->findComponent(workCompInstanceTag) : nullptr;
    contextAssyDoc_ = work && work->part ? contextAssy : nullptr;
    contextWorkCompTag_ = contextAssyDoc_ ? workCompInstanceTag : kNullTag;
    syncContextBanner();
    currentSnap_ = {};
    sectionCapDirty_ = true;
    clearHover();
}

void Viewport3D::clearContextAssemblyForWorkPart() {
    setContextAssemblyForWorkPart(nullptr, kNullTag);
}

void Viewport3D::setContextPeersSeeThru(bool seeThru) {
    if (contextPeersSeeThru_ == seeThru) return;
    contextPeersSeeThru_ = seeThru;
    ++hudRevision_;
    sectionCapDirty_ = true;
    if (contextBanner_) contextBanner_->setSeeThruChecked(seeThru);
    clearHover();
    update();
}

bool Viewport3D::effectiveContextPeersSeeThru() const noexcept {
    return contextPeersSeeThru_ || isInSketchTask() || renderStyle_ == RenderStyleMode::TranslucentXRay;
}

void Viewport3D::setDisplayedComponentDof(const std::optional<ComponentDofInfo>& dofInfo) {
    ++hudRevision_;
    displayedDof_ = dofInfo;
    repositionHud();
    update();
}

void Viewport3D::clearDisplayedComponentDof() {
    setDisplayedComponentDof(std::nullopt);
}

void Viewport3D::setGeometryDefectMarkers(const std::vector<GeometryDefectItem>& defects) {
    ++hudRevision_;
    defectMarkers_ = defects;
    update();
}

void Viewport3D::clearGeometryDefectMarkers() {
    ++hudRevision_;
    defectMarkers_.clear();
    update();
}

void Viewport3D::setThemeMode(ThemeMode mode) {
    if (themeMode_ != mode && contextAssyDoc_) sectionCapDirty_ = true;
    themeMode_ = mode;
    hudPalette_ = ds::palette(themeMode_);
    const auto& pal = hudPalette_;
    const auto inputStyle = QStringLiteral(
        "QLineEdit { background: %1; color: %2; border: 1px solid %3; border-radius: 4px; padding: 1px 5px; }"
        "QLineEdit:focus { border: 2px solid %4; background: %5; }");
    for (auto* edit : {onCanvasInput_, dynInput1_, dynInput2_}) {
        edit->setFont(ds::numericFont(ds::type::caption + 0.5, QFont::DemiBold));
        edit->setStyleSheet(inputStyle.arg(ds::css(pal.hudBg), ds::css(pal.hudText),
            ds::css(edit == onCanvasInput_ ? pal.slot1 : pal.slot2), ds::css(pal.slot1), ds::css(pal.slot1Bg)));
    }
    hudToolbar_->setThemeMode(mode);
    selectionChip_->setThemeMode(mode);
    contextBanner_->setThemeMode(mode);
    update();
}

void Viewport3D::setRenderStyle(RenderStyleMode style) {
    if (contextAssyDoc_ && renderStyle_ != style) clearHover();
    renderStyle_ = style;
    hudToolbar_->syncState();
    update();
}

void Viewport3D::setDynamicSectionEnabled(bool enabled, const CoordinateSystem& clipPlane) {
    sectionEnabled_ = enabled;
    sectionPlane_ = clipPlane;
    currentSnap_ = {};
    sectionCapDirty_ = true;
    if (!sectionEnabled_) {
        sectionCapMeshes_.clear();
        sectionCapColors_.clear();
    }
    hudToolbar_->syncState();
    clearHover();
}

void Viewport3D::setSectionOffset(double offsetMm) {
    const Vec3 n = sectionPlane_.zAxis.normalized();
    const Vec3 baseOrigin = sectionPlane_.origin - n * sectionPlane_.origin.dot(n);
    sectionPlane_.origin = baseOrigin + n * offsetMm;
    currentSnap_ = {};
    sectionCapDirty_ = true;
    clearHover();
}

void Viewport3D::rebuildSectionCapCache(const AssemblyComponent* work, bool seeThruPeers) {
    sectionCapMeshes_.clear();
    sectionCapColors_.clear();
    sectionCapDirty_ = false;
    if (!sectionEnabled_) {
        return;
    }

    auto addComponentCap = [&](const SceneBodyObject& b, const RigidTransform& xf, ColorRgba color) {
        if (b.isCurve || b.isSheet || b.brep.isNull()) return;
        RenderMesh cap = Tessellator::computeSectionCapMesh(b.brep, sectionPlane_, xf);
        if (cap.empty()) return;
        ensureSectionCapHatchLines(cap, sectionPlane_);
        sectionCapMeshes_.push_back(std::move(cap));
        sectionCapColors_.push_back(color);
    };
    if (assyDoc_ != nullptr) {
        visitSectionComponents(*assyDoc_, [&](const AssemblyComponent& comp, ColorRgba color) {
            const RigidTransform xf = assyDoc_->displayWorldTransform(comp);
            for (const auto& b : comp.part->activeBodies()) {
                if (bodyVisible(*comp.part, b)) addComponentCap(b, xf, color);
            }
        });
    } else if (partDoc_ != nullptr) {
        for (const auto& b : partDoc_->activeBodies()) {
            if (b.isCurve || b.isSheet || b.brep.isNull()) continue;
            if (!bodyVisible(*partDoc_, b)) {
                continue;
            }
            RenderMesh cap = Tessellator::computeSectionCapMesh(
                b.brep, sectionPlane_, partPlacement(b.bodyTag));
            if (!cap.empty()) {
                ensureSectionCapHatchLines(cap, sectionPlane_);
                sectionCapMeshes_.push_back(std::move(cap));
                sectionCapColors_.push_back({0.86f, 0.74f, 0.52f, 1.0f});
            }
        }
        if (work && !seeThruPeers) {
            const auto bronze = ds::mix(hudPalette_.warning, hudPalette_.hudTextDim, 0.25);
            const auto color = ColorRgba::fromRgb8(bronze.red(), bronze.green(), bronze.blue());
            visitContextPeerBodies(contextAssyDoc_, work, [&](const AssemblyComponent&, const SceneBodyObject& b,
                                                               const RigidTransform& placement) {
                addComponentCap(b, placement, color);
            });
        }
    }
}

// ============================================================================
// Camera Controls (Fit, Standard Views, F8 Snap Closest Orthographic)
// ============================================================================

void Viewport3D::fitViewToScene() {
    clearHover();
    if (isInSketchTask() && activeSketch_) {
        BoundingBox3D skBox;
        for (const auto& pt : activeSketch_->points()) {
            skBox.expand(activeSketch_->plane().toWorld(pt.pos));
        }
        for (const auto& c : activeSketch_->curves()) {
            if (c.type == SketchCurveType::Circle || c.type == SketchCurveType::Arc) {
                if (const auto* cp = activeSketch_->findPoint(c.p1)) {
                    skBox.expand(activeSketch_->plane().toWorld(cp->pos + Vec2{c.radius, c.radius}));
                    skBox.expand(activeSketch_->plane().toWorld(cp->pos - Vec2{c.radius, c.radius}));
                }
            }
        }
        if (skBox.valid() && skBox.diagonal() > 1.0) {
            camTarget_ = skBox.center();
            camDistance_ = std::max(80.0, skBox.diagonal() * 2.1);
        } else {
            camTarget_ = activeSketch_->plane().origin;
            camDistance_ = 220.0;
        }
        camForward_ = (-activeSketch_->plane().zAxis).normalized();
        camUp_ = activeSketch_->plane().yAxis.normalized();
        update();
        return;
    }

    auto scene = visibleSceneBounds(partDoc_, assyDoc_, partMoveBodyTag_, partMoveDeltaXf_);
    if (hasPreview_) scene.expand(previewMesh_.bounds);
    const auto sceneBox = scene.bounds();

    if (sceneBox.valid()) {
        camTarget_ = sceneBox.center();
        const double diag = std::max(25.0, sceneBox.diagonal());
        const double halfAngle = (kFovDeg * 0.5) * kPi / 180.0;
        camDistance_ = (diag * 0.62) / std::tan(halfAngle);
    } else {
        camTarget_ = Vec3{0.0, 0.0, 0.0};
        camDistance_ = 240.0;
    }
    update();
}

void Viewport3D::setStandardView(const Vec3& forwardDir, const Vec3& upDir) {
    clearHover();
    camForward_ = forwardDir.normalized();
    camUp_ = upDir.normalized();
    update();
}

double Viewport3D::virtualTrackballRadiusPx() const noexcept {
    return std::max(48.0, 0.38 * std::min(renderWidth(), renderHeight()));
}

void Viewport3D::rollViewByDegrees(double clockwiseDegrees) {
    const auto cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const auto rotation = RigidTransform::axisAngle({}, cb.fwd, -clockwiseDegrees * (kPi / 180.0));
    setStandardView(cb.fwd, rotation.applyVector(cb.up));
}

void Viewport3D::setTrimetricView() {
    setStandardView({-0.45, 0.78, -0.43}, {0, 0, 1});
}

void Viewport3D::setIsometricView() {
    setStandardView({-1, 1, -1}, {0, 0, 1});
}

void Viewport3D::setWcsVisible(bool visible) {
    wcsVisible_ = visible;
    if (!assyDoc_ && partDoc_) partDoc_->setWcsVisible(visible);
    if (!visible) setWcsDynamicsActive(false);
    hudToolbar_->syncState();
    update();
}

bool Viewport3D::isWcsVisible() const noexcept {
    return (!assyDoc_ && partDoc_) ? partDoc_->isWcsVisible() : wcsVisible_;
}

void Viewport3D::setWcsDynamicsActive(bool active) {
    wcsDynamicsActive_ = active;
    if (active && !isWcsVisible()) setWcsVisible(true);
    if (!active && dragTarget_ == TriadTarget::Wcs) triadHandle_ = 0;
    update();
}

CoordinateSystem Viewport3D::wcsFrame() const noexcept {
    return (!assyDoc_ && partDoc_) ? partDoc_->wcs() : wcs_;
}

void Viewport3D::setWcsFrame(const CoordinateSystem& frame) {
    wcs_ = frame;
    if (!assyDoc_ && partDoc_) partDoc_->setWcs(frame);
    emit wcsFrameChanged(frame);
    update();
}

void Viewport3D::setPreviewCsys(const std::optional<CoordinateSystem>& csys, SafeTag editingDatumTag) {
    previewCsys_ = csys;
    previewCsysEditingTag_ = csys.has_value() ? editingDatumTag : kNullTag;
    update();
}

void Viewport3D::clearPreviewCsys() {
    previewCsys_.reset();
    previewCsysEditingTag_ = kNullTag;
    update();
}

void Viewport3D::setSketchPlacementPreview(const std::optional<CoordinateSystem>& frame) {
    if (!frame && !sketchPlacementPreview_) return;
    sketchPlacementPreview_ = frame;
    ++hudRevision_;
    update();
}

void Viewport3D::clearSketchPlacementPreview() {
    setSketchPlacementPreview(std::nullopt);
}

void Viewport3D::setSketchPlacementCollector(const QString& key) {
    auto target = SketchPickTarget::None;
    if (key == "hostPlane" || key == "hostFace") target = SketchPickTarget::Plane;
    else if (key == "pathEdge") target = SketchPickTarget::Path;
    else if (key == "refDirection") target = SketchPickTarget::Direction;
    else if (key == "originRef") target = SketchPickTarget::Origin;
    if (sketchPickTarget_ == target) return;
    sketchPickTarget_ = target;
    clearHover();
}

void Viewport3D::setAdaptiveDirectionPicking(bool enabled) {
    if (adaptiveDirectionPicking_ == enabled) return;
    adaptiveDirectionPicking_ = enabled;
    clearHover();
}

void Viewport3D::setModelSketchRegionPickingAllowed(bool allowed) {
    if (modelSketchRegionPickingAllowed_ == allowed) return;
    modelSketchRegionPickingAllowed_ = allowed;
    clearHover();
}

bool Viewport3D::pickingDirection() const noexcept {
    return sketchPickTarget_ == SketchPickTarget::Direction ||
           (sketchPickTarget_ == SketchPickTarget::None && adaptiveDirectionPicking_);
}

// A collector narrows picking without changing the user's selection-bar setting.
SelectionFilterKind Viewport3D::effectiveSelectionFilter() const noexcept {
    switch (sketchPickTarget_) {
    case SketchPickTarget::Plane:
        return selectionFilter_ == SelectionFilterKind::DatumOnly ? selectionFilter_ : SelectionFilterKind::FaceOnly;
    case SketchPickTarget::Path: return SelectionFilterKind::EdgeOnly;
    case SketchPickTarget::Origin: return SelectionFilterKind::VertexPoint;
    case SketchPickTarget::None:
        if (!adaptiveDirectionPicking_) return selectionFilter_;
        [[fallthrough]];
    case SketchPickTarget::Direction:
        // Datum-only remains an explicit way to reach a plane obscured by a solid.
        return selectionFilter_ == SelectionFilterKind::DatumOnly ? selectionFilter_ : SelectionFilterKind::NoFilter;
    }
    return selectionFilter_;
}

void Viewport3D::setPartMoveBodyTag(SafeTag tag) {
    if (partMoveBodyTag_ != tag) {
        partMoveBodyTag_ = tag;
        resetPartMovePreviewTransform();
    }
}

RigidTransform Viewport3D::partPlacement(SafeTag bodyTag) const {
    return bodyTag == partMoveBodyTag_ ? partMoveDeltaXf_ : RigidTransform::identity();
}

void Viewport3D::resetPartMovePreviewTransform() {
    sectionCapDirty_ = true;
    partMoveDeltaXf_ = RigidTransform::identity();
    if (dragTarget_ == TriadTarget::Part) triadHandle_ = 0;
    update();
}

void Viewport3D::snapToClosestOrthographicView() {
    static constexpr std::array<Vec3, 6> kAxes{{
        { 1.0,  0.0,  0.0},
        {-1.0,  0.0,  0.0},
        { 0.0,  1.0,  0.0},
        { 0.0, -1.0,  0.0},
        { 0.0,  0.0,  1.0},
        { 0.0,  0.0, -1.0},
    }};

    const CameraBasis cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());

    Vec3 bestFwd = kAxes[0];
    double bestFwdDot = -2.0;
    for (const Vec3& a : kAxes) {
        const double d = cb.fwd.dot(a);
        if (d > bestFwdDot) {
            bestFwdDot = d;
            bestFwd = a;
        }
    }

    Vec3 bestUp{0.0, 0.0, 1.0};
    double bestUpDot = -2.0;
    for (const Vec3& a : kAxes) {
        if (std::abs(a.dot(bestFwd)) > 0.5) continue;
        const double d = cb.up.dot(a);
        if (d > bestUpDot) {
            bestUpDot = d;
            bestUp = a;
        }
    }

    setStandardView(bestFwd, bestUp);
    emit statusPromptRequested(QStringLiteral("已捕捉对齐到最近正交平面视图 (F8)"));
    update();
}

// ============================================================================
// Preview, Interference, Curvature Comb, Heatmap, Manipulator & Overlays
// ============================================================================

void Viewport3D::setPreviewBody(const std::optional<BrepBody>& body, bool isSubtractPreview) {
    if (!body.has_value() || body->isNull()) {
        clearPreviewBody();
        return;
    }
    previewMesh_ = Tessellator::tessellate(*body);
    hasPreview_ = !previewMesh_.empty();
    previewIsSubtract_ = isSubtractPreview;
    update();
}

void Viewport3D::clearPreviewBody() {
    hasPreview_ = false;
    previewMesh_ = RenderMesh{};
    update();
}

void Viewport3D::setInterferenceBodies(const std::vector<BrepBody>& redBodies) {
    interferenceMeshes_.clear();
    interferenceMeshes_.reserve(redBodies.size());
    for (const auto& b : redBodies) {
        if (!b.isNull()) {
            interferenceMeshes_.push_back(Tessellator::tessellate(b));
        }
    }
    update();
}

void Viewport3D::setCurvatureComb(const std::vector<CurvatureCombTooth>& comb) {
    curvatureComb_ = comb;
    update();
}

void Viewport3D::setNurbsPoleCage(const std::optional<NurbsControlGrid>& grid, SafeTag targetBodyTag, int faceIndex) {
    if (!grid || grid->uCount <= 0 || grid->vCount <= 0 ||
        grid->poles.size() != static_cast<size_t>(grid->uCount) * grid->vCount ||
        grid->poles.size() > static_cast<size_t>(std::numeric_limits<int>::max())) {
        clearNurbsPoleCage();
        return;
    }
    // A live preview may refresh this same grid from a signal handler mid-drag.
    if (!nurbsCage_ || targetBodyTag != nurbsTargetBodyTag_ || faceIndex != nurbsFaceIndex_ ||
        grid->uCount != nurbsCage_->uCount || grid->vCount != nurbsCage_->vCount) {
        if (draggingPoleIndex_ >= 0) unsetCursor();
        hoveredPoleIndex_ = draggingPoleIndex_ = -1;
    }
    nurbsTargetBodyTag_ = targetBodyTag;
    nurbsFaceIndex_ = faceIndex;
    nurbsCage_ = grid;
    update();
}

void Viewport3D::clearNurbsPoleCage() {
    if (draggingPoleIndex_ >= 0) unsetCursor();
    draggingPoleIndex_ = hoveredPoleIndex_ = -1;
    nurbsCage_.reset();
    nurbsTargetBodyTag_ = kNullTag;
    nurbsFaceIndex_ = 1;
    update();
}

void Viewport3D::setHeatmapLegend(const QString& title, const ScalarFieldStats& stats) {
    ++hudRevision_;
    heatmapTitle_ = title;
    heatmapStats_ = stats;
    setRenderStyle(RenderStyleMode::ScalarHeatmap);
}

void Viewport3D::setManipulator(const ManipulatorHandle3D& handle) {
    manipulator_ = handle;
    if (manipulator_.visible && !isInSketchTask()) {
        if (!onCanvasInput_->hasFocus()) {
            onCanvasInput_->setText(QString::number(manipulator_.currentValue, 'f', 2));
        }
        onCanvasInput_->show();
    } else {
        onCanvasInput_->hide();
    }
    update();
}

void Viewport3D::hideManipulator() {
    manipulator_.visible = false;
    draggingManipulator_ = false;
    if (onCanvasInput_) {
        onCanvasInput_->hide();
    }
    update();
}

void Viewport3D::setMeasurementOverlay(const MeasurementOverlay3D& overlay) {
    liveArrowHits_.clear();
    ++hudRevision_;
    measurementOverlay_ = overlay;
    measurementOverlay_.pinId = 0;
    measurementOverlay_.pinTag.clear();
    update();
}

void Viewport3D::clearMeasurementOverlay() {
    liveArrowHits_.clear();
    ++hudRevision_;
    measurementOverlay_ = MeasurementOverlay3D{};
    update();
}

void Viewport3D::setConstructionHighlights(const std::vector<TopoRef>& refs) {
    ++hudRevision_;
    constructionRefs_ = refs;
    update();
}

int Viewport3D::pinMeasurement(MeasurementOverlay3D ov) {
    if (pinnedOverlays_.size() >= 24) {
        const auto message = QStringLiteral("最多固定 24 组标注，请先清除部分");
        QToolTip::showText(mapToGlobal(rect().center()), message, this);
        emit statusPromptRequested(message);
        return 0;
    }
    const int id = nextPinId_++;
    ov.pinId = id;
    ov.pinTag = QStringLiteral("M%1").arg(id);
    ++hudRevision_;
    pinnedOverlays_.push_back(std::move(ov));
    update();
    emit pinnedMeasurementsChanged(int(pinnedOverlays_.size()));
    return id;
}

void Viewport3D::unpinMeasurement(int pinId) {
    if (!std::erase_if(pinnedOverlays_, [pinId](const auto& ov) { return ov.pinId == pinId; })) return;
    ++hudRevision_;
    std::erase_if(pinLabelHits_, [pinId](const auto& hit) { return hit.id == pinId; });
    if (hoveredPinId_ == pinId) hoveredPinId_ = 0;
    if (pinnedOverlays_.empty()) pinClearRect_ = {};
    update();
    emit pinnedMeasurementsChanged(int(pinnedOverlays_.size()));
}

void Viewport3D::clearPinnedMeasurements() {
    nextPinId_ = 1;
    if (pinnedOverlays_.empty()) return;
    ++hudRevision_;
    pinnedOverlays_.clear();
    pinLabelHits_.clear();
    hoveredPinId_ = 0;
    pinClearRect_ = {};
    update();
    emit pinnedMeasurementsChanged(0);
}

void Viewport3D::markPinnedStale(std::uint64_t currentShapeRevision) {
    for (auto& ov : pinnedOverlays_) {
        if (!ov.stale && ov.shapeRevision != currentShapeRevision) {
            ov.stale = true;
            ++hudRevision_;
        }
    }
    update();
}

void Viewport3D::setImportProgressState(const ImportProgressViewState& state) {
    if (!state.visible) {
        clearImportProgressState();
        return;
    }
    const bool newJob = !importProgress_.visible || ((importProgress_.finished || importProgress_.failed) && !state.finished && !state.failed);
    if (newJob) {
        suppressImportCompletion_ = false;
        importElapsed_.start();
        importFinishedElapsed_.invalidate();
        importCardRect_ = importActionRect_ = importDetailsRect_ = {};
        importCard_->hide();
    }
    if (state.finished && !state.failed && !newJob && !importProgress_.finished)
        suppressImportCompletion_ = importElapsed_.elapsed() < 400 && importCardRect_.isEmpty();
    const bool alreadyCanceling = !newJob && importProgress_.canceling;
    importProgress_ = state;
    importProgress_.canceling = (state.canceling || alreadyCanceling) && !state.finished && !state.failed;
    importProgress_.percent = std::clamp(state.percent, 0, 100);
    if (state.failed) {
        importFinishedElapsed_.invalidate();
        importHudTimer_.stop();
        update();
    } else if (state.finished) {
        if (!importFinishedElapsed_.isValid()) {
            importFinishedElapsed_.start();
            importHudTimer_.start(1200);
            update();
        }
    } else {
        const int delay = std::max(50, 400 - int(importElapsed_.elapsed()));
        if (!importHudTimer_.isActive() || importHudTimer_.remainingTime() > delay) importHudTimer_.start(delay);
    }
}

void Viewport3D::clearImportProgressState() {
    importProgress_ = {};
    suppressImportCompletion_ = false;
    importCardRect_ = importActionRect_ = importDetailsRect_ = {};
    importCard_->hide();
    importHudTimer_.stop();
    importElapsed_.invalidate();
    importFinishedElapsed_.invalidate();
    update();
}

void Viewport3D::requestImportCancel() {
    if (importProgress_.finished || importProgress_.failed || importProgress_.canceling) return;
    importProgress_.canceling = true;
    update();
    emit importCancelRequested();
}

void Viewport3D::setCurrentSelection(const std::vector<TopoRef>& refs) {
    selectedRefs_ = refs;
    syncSelectionChip();
    update();
}

void Viewport3D::setDualSlotHighlights(
    const std::vector<TopoRef>& slot1Orange,
    const std::vector<TopoRef>& slot2) {
    slot1OrangeRefs_ = slot1Orange;
    slot2Refs_ = slot2;
    syncSelectionChip();
    update();
}

void Viewport3D::clearSelection() {
    selectedSketchRegions_.clear();
    selectedRefs_.clear();
    syncSelectionChip();
    update();
}

void Viewport3D::setAssemblyMoveComponentTag(SafeTag instanceTag) {
    assyMoveCompTag_ = instanceTag;
    triadHandle_ = 0;
    update();
}

// ============================================================================
// Sketch Task Lifecycle
// ============================================================================

void Viewport3D::enterSketchTask(Sketch* activeSketch, SafeTag sketchFeatureTag) {
    trackpadMode_ = TrackpadScrollMode::None;
    setPartMoveBodyTag(kNullTag);
    quickPickHoldTimer_->stop();
    pendingSketchCurveId_ = 0;
    hoveredSketchRegion_.reset();
    activeSketch_ = activeSketch;
    activeSketchFeatTag_ = sketchFeatureTag;
    strokePointsUV_.clear();
    draggingSketchPointId_ = 0;
    draggingSketchDimId_ = 0;
    pickedSketchEntities_.clear();
    currentSnap_ = SketchSnapResult{};
    hideManipulator();
    if (dynInput1_) dynInput1_->hide();
    if (dynInput2_) dynInput2_->hide();

    if (activeSketch_) {
        camTarget_ = activeSketch_->plane().origin;
        camForward_ = (-activeSketch_->plane().zAxis).normalized();
        camUp_ = activeSketch_->plane().yAxis.normalized();
        reSolveActiveSketch();
        fitViewToScene();
    }
    clearHover();
    sketchDimensionRects_.clear();
    hudToolbar_->syncState();
    repositionHud();
    update();
}

void Viewport3D::exitSketchTask() {
    trackpadMode_ = TrackpadScrollMode::None;
    activeSketchRegions_.clear();
    openSketchEnds_.clear();
    hoveredSketchRegion_.reset();
    pendingSketchCurveId_ = 0;
    activeSketch_ = nullptr;
    activeSketchFeatTag_ = kNullTag;
    strokePointsUV_.clear();
    draggingSketchPointId_ = 0;
    draggingSketchDimId_ = 0;
    pickedSketchEntities_.clear();
    currentSnap_ = SketchSnapResult{};
    if (dynInput1_) dynInput1_->hide();
    if (dynInput2_) dynInput2_->hide();
    camForward_ = Vec3{-0.57735, 0.57735, -0.57735}.normalized();
    camUp_ = Vec3{0.0, 0.0, 1.0};
    clearHover();
    sketchDimensionRects_.clear();
    hudToolbar_->syncState();
    repositionHud();
    update();
}

void Viewport3D::setSketchTool(SketchInteractiveTool tool) {
    pendingSketchCurveId_ = 0;
    sketchTool_ = tool;
    strokePointsUV_.clear();
    draggingSketchPointId_ = 0;
    draggingSketchDimId_ = 0;
    if (dynInput1_) dynInput1_->hide();
    if (dynInput2_) dynInput2_->hide();
    update();
}

void Viewport3D::reSolveActiveSketch() {
    if (!activeSketch_) return;
    const ExpressionTable* exprs = partDoc_ ? &partDoc_->expressions() : nullptr;
    ++hudRevision_;
    lastSolveReport_ = SketchSolverAndTools::solve(*activeSketch_, exprs);
    activeSketchRegions_ = SketchSolverAndTools::extractClosedRegions(*activeSketch_);
    if (showOpenEndsDiag_) openSketchEnds_ = SketchSolverAndTools::findOpenProfileEnds(*activeSketch_);
    const auto removed = std::erase_if(selectedSketchRegions_, [&](RegionKey key) {
        return key.first == activeSketchFeatTag_ && key.second > int(activeSketchRegions_.size());
    });
    if (removed) syncSelectionChip();
    emit sketchModified(lastSolveReport_);
    update();
}

void Viewport3D::setSketchSliceActive(bool sliceOn) {
    sketchSliceActive_ = sliceOn;
    currentSnap_ = {};
    clearHover();
}

void Viewport3D::setShowOpenEndsDiagnostic(bool show) {
    showOpenEndsDiag_ = show;
    openSketchEnds_ = show && activeSketch_ ? SketchSolverAndTools::findOpenProfileEnds(*activeSketch_)
                                            : std::vector<SketchOpenEndDiagnostic>{};
    update();
}

void Viewport3D::togglePickedSketchConstruction() {
    if (!activeSketch_ || pickedSketchEntities_.empty()) return;
    if (partDoc_) partDoc_->pushUndoMark("切换草图参考几何");
    for (const auto& [id, isPoint] : pickedSketchEntities_) activeSketch_->toggleCurveConstruction(id);
    reSolveActiveSketch();
}

void Viewport3D::clearSelectedSketchRegions() {
    selectedSketchRegions_.clear();
    syncSelectionChip();
    update();
}

void Viewport3D::selectSketchRegion(RegionKey region, bool additive) {
    if (!additive) {
        selectedSketchRegions_.clear();
        selectedRefs_.clear();
    }
    const auto it = std::find(selectedSketchRegions_.begin(), selectedSketchRegions_.end(), region);
    if (it != selectedSketchRegions_.end()) selectedSketchRegions_.erase(it);
    else selectedSketchRegions_.push_back(region);
    syncSelectionChip();
    emit sketchRegionPicked(region.first, region.second, additive);
    update();
}

QColor Viewport3D::regionColor(RegionKey key) const {
    const auto& pal = hudPalette_;
    const bool selected = std::find(selectedSketchRegions_.begin(), selectedSketchRegions_.end(), key) != selectedSketchRegions_.end();
    QColor color = selected ? pal.slot1 : pal.preselect;
    color.setAlpha(selected ? 110 : hoveredSketchRegion_ == key ? 95 : 46);
    return color;
}

bool Viewport3D::profileCommandActive() const {
    if (!modelSketchRegionPickingAllowed_ || pickingDirection()) return false;
    const auto* panel = window()->findChild<BlockUiDialogPanel*>();
    return panel && panel->isVisible() && (panel->activeCommandId() == QStringLiteral("UG_MODELING_EXTRUDED_FEATURE") ||
                                          panel->activeCommandId() == QStringLiteral("UG_MODELING_REVOLVED_FEATURE"));
}

void Viewport3D::refreshModelSketchCache() {
    if (!partDoc_ || assyDoc_) { modelSketches_.clear(); return; }
    std::set<SafeTag> visible;
    const auto& features = partDoc_->features();
    for (size_t i = 0; i < features.size(); ++i) {
        if (partDoc_->rollbackIndex() >= 0 && i > size_t(partDoc_->rollbackIndex())) break;
        const auto& f = features[i];
        if (f.kind != FeatureKind::Sketch || f.suppressed || f.failed || !f.ownedSketch ||
            !partDoc_->layers().isObjectVisible(f.tag)) continue;
        if (!f.suppressExpression.empty()) {
            const auto value = partDoc_->expressions().evaluateFormula(f.suppressExpression);
            if (!value.ok() || *value.value > 0.5) continue;
        }
        visible.insert(f.tag);
        const auto& sketch = *f.ownedSketch;
        const auto signature = sketchGeometrySignature(sketch);
        auto [it, fresh] = modelSketches_.try_emplace(f.tag);
        auto& cache = it->second;
        if (!fresh && signature == cache.signature) continue;
        cache.signature = signature;
        cache.plane = sketch.plane();
        cache.regions = SketchSolverAndTools::extractClosedRegions(sketch);
        cache.regionMeshes.clear();
        for (const auto& region : cache.regions) cache.regionMeshes.push_back(Tessellator::tessellate(region.planarFace));
        cache.curves = sketchCurveMesh(sketch, false);
        cache.constructionCurves = sketchCurveMesh(sketch, true);
    }
    std::erase_if(modelSketches_, [&](const auto& entry) { return !visible.contains(entry.first); });
    const auto removed = std::erase_if(selectedSketchRegions_, [&](RegionKey key) {
        const auto it = modelSketches_.find(key.first);
        return it == modelSketches_.end() || key.second > int(it->second.regions.size());
    });
    if (removed) syncSelectionChip();
}

std::optional<Viewport3D::RegionKey> Viewport3D::modelSketchRegionAt(const QPoint& pos) {
    if (!modelSketchRegionPickingAllowed_ || adaptiveDirectionPicking_ || sketchPickTarget_ != SketchPickTarget::None)
        return {};
    if (!sketchDisplayVisible_ || !partDoc_ || assyDoc_ || activeSketch_) return {};
    const bool through = profileCommandActive();
    if (!through && effectiveSelectionFilter() != SelectionFilterKind::NoFilter) return {};
    refreshModelSketchCache();
    const auto ray = screenToWorldRay(pos);
    const auto clip = sectionClip(*this);
    const auto [rayTMin, rayTMax] = cameraRayBounds(ray, camForward_, camDistance_, orthographic_);
    std::optional<RegionKey> result;
    double closest = std::numeric_limits<double>::infinity();
    for (const auto& [tag, cache] : modelSketches_) {
        const auto& pl = cache.plane;
        const double denom = pl.zAxis.dot(ray.direction);
        if (std::abs(denom) < 1e-9) continue;
        const double t = (pl.origin - ray.origin).dot(pl.zAxis) / denom;
        if (t < rayTMin || t > rayTMax || t >= closest) continue;
        const Vec3 hit = ray.origin + ray.direction * t;
        if (!keepsPoint(clip, hit)) continue;
        const int id = regionAtUV(cache.regions, pl.projectToUV(hit), worldPickRadiusMm());
        if (id) { result = RegionKey{tag, id}; closest = t; }
    }
    if (result && !through && renderStyle_ != RenderStyleMode::Wireframe &&
        renderStyle_ != RenderStyleMode::TranslucentXRay) {
        for (const auto& hit : hitsAt(pos, PickPurpose::Camera)) {
            if (hit.kind != SubshapeKind::Face || hit.distanceAlongRay >= closest - 1e-4) continue;
            if (hit.componentInstanceTag != kNullTag) {
                if (effectiveContextPeersSeeThru() || !contextAssyDoc_) continue;
                const auto* peer = contextAssyDoc_->findComponent(hit.componentInstanceTag);
                const auto* body = peer && peer->part ? peer->part->findBody(hit.objectTag) : nullptr;
                if (body && bodyOccludes(*peer->part, *body, peer, renderStyle_, false)) return {};
                continue;
            }
            const auto* body = partDoc_->findBody(hit.objectTag);
            if (body && !body->isCurve && bodyAlpha(displayProps(*partDoc_, *body), nullptr, renderStyle_, false) >= 0.99f)
                return {};
        }
    }
    return result;
}

void Viewport3D::clearPickedSketchEntities() {
    pickedSketchEntities_.clear();
    update();
}

// ============================================================================
// Coordinate Projection Helpers
// ============================================================================

Ray3D Viewport3D::screenToWorldRay(const QPoint& logicalPos) const {
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const double ndcX = (2.0 * logicalPos.x() / std::max(1, width())) - 1.0;
    const double ndcY = 1.0 - (2.0 * logicalPos.y() / std::max(1, height()));

    if (orthographic_) {
        const Vec3 orig = cb.eye +
            cb.right * (ndcX * cb.orthoHalfH * cb.aspect) +
            cb.up * (ndcY * cb.orthoHalfH);
        // Orthographic projection spans [-farZ, +farZ] relative to the eye.
        return Ray3D{orig - cb.fwd * cameraFarZ(camDistance_), cb.fwd};
    }

    const Vec3 dir = (cb.fwd +
        cb.right * (ndcX * cb.aspect * cb.tanHalfFov) +
        cb.up * (ndcY * cb.tanHalfFov)).normalized();
    return Ray3D{cb.eye, dir};
}

QPointF Viewport3D::worldToScreen(const Vec3& worldPt, bool* inFrontOut) const {
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, renderWidth(), renderHeight());
    const Vec3 rel = worldPt - cb.eye;
    const double zCam = rel.dot(cb.fwd);
    const double xCam = rel.dot(cb.right);
    const double yCam = rel.dot(cb.up);

    const auto farZ = cameraFarZ(camDistance_);
    const bool inFront = zCam >= (orthographic_ ? -farZ : cameraNearZ(camDistance_)) && zCam <= farZ;
    if (inFrontOut) {
        *inFrontOut = inFront;
    }

    double ndcX = 0.0;
    double ndcY = 0.0;
    if (orthographic_) {
        ndcX = xCam / std::max(1e-6, cb.orthoHalfH * cb.aspect);
        ndcY = yCam / std::max(1e-6, cb.orthoHalfH);
    } else {
        const double denom = std::max(0.05, zCam) * cb.tanHalfFov;
        ndcX = xCam / std::max(1e-6, denom * cb.aspect);
        ndcY = yCam / std::max(1e-6, denom);
    }

    return QPointF(
        (ndcX + 1.0) * 0.5 * renderWidth(),
        (1.0 - ndcY) * 0.5 * renderHeight());
}

Vec2 Viewport3D::screenToSketchUV(const QPoint& logicalPos) const {
    if (!activeSketch_) return Vec2{0.0, 0.0};
    const Ray3D ray = screenToWorldRay(logicalPos);
    const CoordinateSystem& pl = activeSketch_->plane();
    const Vec3 n = pl.zAxis.normalized();
    const double denom = ray.direction.dot(n);
    if (std::abs(denom) > 1e-8) {
        const double t = (pl.origin - ray.origin).dot(n) / denom;
        return pl.projectToUV(ray.origin + ray.direction * t);
    }
    return pl.projectToUV(camTarget_);
}

// ============================================================================
// OpenGL 3.3 Core Initialization & Rendering
// ============================================================================

void Viewport3D::initializeGL() {
    glReady_ = false;
    if (!initializeOpenGLFunctions()) {
        qWarning() << "Viewport3D needs OpenGL 3.3 core functions" << context()->format();
        return;
    }
    disconnect(contextDestruction_);
    contextDestruction_ = connect(context(), &QOpenGLContext::aboutToBeDestroyed,
                                  this, &Viewport3D::releaseGlResources, Qt::DirectConnection);
    gpuMeshCache_.clear();
    gpuLru_.clear();
    gpuBytes_ = 0;
    uploadedHudSignature_.reset();
    gpuFrame_ = 0;
    hudTex_ = 0;
    hudTexW_ = hudTexH_ = 0;
    hudShader_.reset();

    auto buildProgram = [](auto& program, const char* name, const char* vertex, const char* fragment) {
        program = std::make_unique<QOpenGLShaderProgram>();
        if (!program->addShaderFromSourceCode(QOpenGLShader::Vertex, vertex) ||
            !program->addShaderFromSourceCode(QOpenGLShader::Fragment, fragment) || !program->link()) {
            qWarning().noquote() << "Viewport3D shader compilation or link failed" << name << program->log();
            return false;
        }
        return true;
    };
    constexpr auto hudVert = R"(#version 330 core
        layout(location = 0) in vec3 aPos;
        layout(location = 1) in vec4 aUv;
        out vec2 vUv;
        void main() { vUv = aUv.xy; gl_Position = vec4(aPos.xy, 0.0, 1.0); }
    )";
    constexpr auto hudFrag = R"(#version 330 core
        in vec2 vUv;
        uniform sampler2D uHudTex;
        out vec4 FragColor;
        void main() { FragColor = texture(uHudTex, vUv); }
    )";
    if (!buildProgram(solidShader_, "solid", kSolidVertSrc, kSolidFragSrc) ||
        !buildProgram(lineShader_, "line", kLineVertSrc, kLineFragSrc) ||
        !buildProgram(hudShader_, "HUD", hudVert, hudFrag)) return;
    if (!solidShader_->bind()) {
        qWarning().noquote() << "Viewport3D solid shader bind failed" << solidShader_->log();
        return;
    }
    const auto rgb = [](const QColor& c) { return QVector3D(c.redF(), c.greenF(), c.blueF()); };
    std::array<QVector3D, kHeatmapUpperStops.size()> stops;
    std::transform(kHeatmapUpperStops.begin(), kHeatmapUpperStops.end(), stops.begin(), rgb);
    solidShader_->setUniformValueArray("uHeatmapStops[1]", stops.data(), int(stops.size()));
    solidShader_->setUniformValue("uHeatmapNeutral", rgb(kHeatmapNeutral));
    solidShader_->setUniformValue("uHeatmapUnmeasured", rgb(kHeatmapUnmeasured));
    solidShader_->release();

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);
    glGenBuffers(1, &ebo_);
    glGenBuffers(1, &screenQuadVbo_);
    const std::array<GpuLineVertex, 6> screenQuad{{
        {-1.0f, -1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f},
        { 1.0f, -1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f},
        { 1.0f,  1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f},
        {-1.0f, -1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f},
        { 1.0f,  1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f},
        {-1.0f,  1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f},
    }};

    glBindBuffer(GL_ARRAY_BUFFER, screenQuadVbo_);
    glBufferData(GL_ARRAY_BUFFER, sizeof(screenQuad), screenQuad.data(), GL_STATIC_DRAW);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    glReady_ = true;
}

void Viewport3D::resizeGL(int w, int h) {
    if (!glReady_) return;
    const qreal dpr = devicePixelRatioF();
    glViewport(0, 0, std::max(1, qRound(w * dpr)), std::max(1, qRound(h * dpr)));
}

QImage Viewport3D::captureHighResImage(int widthPx, int heightPx, bool transparentBackground) {
    const QSize size(widthPx, heightPx);
    if (size.isEmpty()) return {};
    QScopedValueRollback<bool> capture(capturingImage_, true);
    auto* previousContext = QOpenGLContext::currentContext();
    auto* previousSurface = previousContext ? previousContext->surface() : nullptr;
    auto restoreContext = qScopeGuard([&] {
        if (previousContext && previousSurface) previousContext->makeCurrent(previousSurface);
        else if (context() && QOpenGLContext::currentContext() == context()) doneCurrent();
    });
    if (context() && isValid() && glReady_) {
        if (previousContext != context()) makeCurrent();
        if (QOpenGLContext::currentContext() == context()) {
            GLint previousRead = 0, previousDraw = 0, viewport[4]{};
            glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &previousRead);
            glGetIntegerv(GL_DRAW_FRAMEBUFFER_BINDING, &previousDraw);
            glGetIntegerv(GL_VIEWPORT, viewport);
            auto restoreFbo = qScopeGuard([&] {
                glBindFramebuffer(GL_READ_FRAMEBUFFER, previousRead);
                glBindFramebuffer(GL_DRAW_FRAMEBUFFER, previousDraw);
                glViewport(viewport[0], viewport[1], viewport[2], viewport[3]);
            });
            QOpenGLFramebufferObjectFormat format;
            format.setAttachment(QOpenGLFramebufferObject::CombinedDepthStencil);
            format.setInternalTextureFormat(GL_RGBA8);
            QOpenGLFramebufferObject fbo(size, format);
            if (fbo.isValid() && fbo.bind()) {
                QScopedValueRollback<QSize> dimensions(captureSize_, size);
                QScopedValueRollback<bool> background(transparentCapture_, transparentBackground);
                paintGL();
                auto image = fbo.toImage();
                if (!image.isNull()) return image;
            }
        }
    }
    const auto image = grabFramebuffer();
    return image.isNull() ? image : image.scaled(size, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
}

std::optional<std::uint64_t> Viewport3D::hudSignature(qreal dpr) const {
    // Captures share the texture. Timed overlays and live editors also have paint-time
    // state (hit rectangles, input widgets, animations) that cannot be skipped.
    if (capturingImage_ || importProgress_.visible || orbiting_ || trackpadRollHudActive_ || boxSelecting_ ||
        radialMenuActive_ || manipulator_.visible || nurbsCage_ || !defectMarkers_.empty() ||
        previewCsys_ || triadHandle_ || assyMoveCompTag_ || partMoveBodyTag_ ||
        draggingSketchDimId_ || draggingSketchPointId_ || !strokePointsUV_.empty()) return {};

    std::uint64_t h = qHashMulti(0, hudRevision_, renderWidth(), renderHeight(), dpr,
        int(themeMode_), int(renderStyle_), orthographic_, sectionEnabled_, datumDisplayVisible_, pickingDirection(),
        sketchDisplayVisible_, hudToolbarVisible_, wcsDynamicsActive_, isWcsVisible(), hoveredPinId_,
        bool(assyDoc_), bool(partDoc_), contextWorkCompTag_, cursorPrompt_, cubeHoverPos_.value_or(QPoint(-1,-1)));
    auto add = [&](std::uint64_t v) { hashCombineU64(h, v); };
    auto point = [&](const Vec3& p) { add(qHashMulti(0, p.x, p.y, p.z)); };
    auto frame = [&](const CoordinateSystem& cs) {
        point(cs.origin); point(cs.xAxis); point(cs.yAxis); point(cs.zAxis);
    };
    point(camForward_);
    point(camUp_);
    point(camTarget_);
    add(qHash(camDistance_));
    if (isWcsVisible()) frame(wcsFrame());
    if (sectionEnabled_) frame(sectionPlane_);
    if (activeSketch_) {
        add(sketchGeometrySignature(*activeSketch_));
        add(qHashMulti(0, activeSketchFeatTag_, int(sketchTool_), sketchSliceActive_, showOpenEndsDiag_,
                       pendingSketchCurveId_, hoveredSketchRegion_ ? hoveredSketchRegion_->second : 0));
        for (const auto& [id, isPoint] : pickedSketchEntities_) add(qHashMulti(0, id, isPoint));
        for (const auto& d : activeSketch_->dimensions())
            add(qHashMulti(0, d.id, d.value, d.labelOffsetUV.x, d.labelOffsetUV.y, d.conflicting, d.referenceOnly));
        if (sketchTool_ == SketchInteractiveTool::RapidDimensionSmart ||
            sketchTool_ == SketchInteractiveTool::AddLinearDimension) add(qHash(lastMousePos_));
        const auto& snap = currentSnap_;
        if (snap.kind != SketchSnapKind::None || !snap.badgeLabel.empty())
            add(qHashMulti(0, int(snap.kind), snap.snappedUV.x, snap.snappedUV.y, std::hash<std::string>{}(snap.badgeLabel)));
        if (snap.inferredHorizontal || snap.inferredVertical || snap.inferredTangent || snap.inferredPerpendicular)
            add(qHashMulti(0, snap.guideLineStartUV.x, snap.guideLineStartUV.y, snap.guideLineEndUV.x, snap.guideLineEndUV.y));
    }
    if (assyDoc_ && displayedDof_ && displayedDof_->instanceTag) {
        const auto* comp = assyDoc_->findComponent(displayedDof_->instanceTag);
        add(comp && componentVisible(*assyDoc_, *comp));
    }
    if (assyDoc_ && assyDoc_->isExplodedViewActive()) {
        add(assyDoc_->components().size());
        for (const auto& comp : assyDoc_->components()) {
            add(qHashMulti(0, comp.instanceTag, comp.parentComponentTag, comp.visible, comp.suppressed));
            point(comp.explosionOffset);
            point(comp.transform.trans);
            for (double r : comp.transform.rot) add(qHash(r));
            if (comp.part)
                for (const auto& b : comp.part->activeBodies()) add(b.mesh.meshRevisionId);
        }
    }
    if (!activeSketch_ && datumDisplayVisible_) {
        if (!hoveredDatumAxis_.isNull()) add(qHashMulti(0, hoveredDatumAxis_.x1(), hoveredDatumAxis_.y1(),
                                                       hoveredDatumAxis_.x2(), hoveredDatumAxis_.y2()));
        if (assyDoc_) frame(assyDoc_->referenceCsys());
        else if (partDoc_) {
            add(partDoc_->layers().isLayerVisible(LayerManager::kLayerDatums));
            add(partDoc_->activeDatums().size());
            for (const auto& d : partDoc_->activeDatums()) {
                if (d.featureTag && !partDoc_->layers().isObjectVisible(d.featureTag)) continue;
                add(qHashMulti(0, int(d.kind), d.displayHalfSizeMm));
                frame(d.csys);
            }
        }
    }
    // Annotation previews can mutate the document in place without a document reset.
    if (!assyDoc_ && partDoc_) {
        for (const auto& pmi : partDoc_->pmiAnnotations()) {
            if (!pmi.visible) continue;
            point(pmi.attachPointA); point(pmi.attachPointB); point(pmi.textLeaderPos);
            add(int(pmi.kind));
            add(std::hash<std::string>{}(pmi.primaryText));
            if (pmi.kind == PmiAnnotationKind::FeatureControlFrame3D)
                add(std::hash<std::string>{}(pmi.fcf.formattedSummary()));
        }
    }
    // A face/edge preselection normally changes only the GPU passes.
    if (hoverHit_ && (hoverHit_->kind == SubshapeKind::Vertex || !hoverSnapBadge_.empty())) {
        add(qHashMulti(0, int(hoverHit_->kind), int(pointSnapMode_)));
        point(hoverHit_->hitPoint);
        add(std::hash<std::string>{}(hoverSnapBadge_));
    }
    if (cursorBadgeReady_ && canShowCursorBadge() && (!cursorPrompt_.isEmpty() || !cursorHoverSummary_.isEmpty()))
        add(qHashMulti(0, lastMousePos_, cursorHoverSummary_));
    // Floating widgets affect the placement of the pin pill and watermark.
    for (auto* child : children()) {
        if (auto* widget = qobject_cast<QWidget*>(child); widget && widget->isVisible())
            add(qHash(widget->geometry()));
    }
    return h;
}

void Viewport3D::paintGL() {
    if (!glReady_) return;
    ++gpuFrame_;

    const auto* work = contextWorkComponent(partDoc_, assyDoc_, contextAssyDoc_, contextWorkCompTag_);
    const bool seeThruPeers = effectiveContextPeersSeeThru();
    const bool slicing = activeSketch_ && sketchSliceActive_;
    if (sectionEnabled_ && !slicing) {
        auto& sigMap = sectionSignatureMap();
        const auto curSig = computeSectionSceneSignature(partDoc_, assyDoc_, contextAssyDoc_, work, seeThruPeers, sectionPlane_);
        const auto it = sigMap.find(this);
        if (sectionCapDirty_ || it == sigMap.end() || it->second != curSig) {
            rebuildSectionCapCache(work, seeThruPeers);
            sigMap[this] = curSig;
        }
    }

    const qreal dpr = captureSize_.isValid() ? 1.0 : devicePixelRatioF();
    glViewport(0, 0, std::max(1, qRound(renderWidth() * dpr)), std::max(1, qRound(renderHeight() * dpr)));

    const ThemeTokens theme = HorizonTheme::tokens(themeMode_);
    const auto& pal = hudPalette_;
    const auto gpuColor = [](QColor c) { return ColorRgba::fromRgb8(c.red(), c.green(), c.blue()); };
    const std::array<ColorRgba, 5> highlights{{{}, gpuColor(pal.slot1), gpuColor(pal.slot2),
        gpuColor(pal.axisZ), gpuColor(pal.preselect)}};
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, renderWidth(), renderHeight());
    const QMatrix4x4 viewMat = makeViewMatrix(cb, camTarget_);
    const QMatrix4x4 projMat = makeProjMatrix(cb, camDistance_, orthographic_);
    const QMatrix4x4 vpMat = projMat * viewMat;

    if (transparentCapture_) glClearColor(0, 0, 0, 0);
    else glClearColor(theme.viewportTopGrad.redF(), theme.viewportTopGrad.greenF(), theme.viewportTopGrad.blueF(), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);

    // 1. Smooth Vertical Studio Background Gradient Pass
    if (!transparentCapture_) {
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glDisable(GL_BLEND);

        lineShader_->bind();
        lineShader_->setUniformValue("uScreenSpaceNdc", 1);
        lineShader_->setUniformValue("uSectionEnabled", 0);

        auto rgb = [](const QColor& c) { return QVector3D(c.redF(), c.greenF(), c.blueF()); };
        lineShader_->setUniformValue("uBackgroundTop", rgb(theme.viewportTopGrad));
        lineShader_->setUniformValue("uBackgroundBottom", rgb(theme.viewportBottomGrad));
        glBindBuffer(GL_ARRAY_BUFFER, screenQuadVbo_);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
        glDisableVertexAttribArray(2);
        glDisableVertexAttribArray(3);

        glDrawArrays(GL_TRIANGLES, 0, 6);
        lineShader_->release();

        glDepthMask(GL_TRUE);
    }

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDisable(GL_CULL_FACE);

    // The studio floor uses the scene projection and sits behind the model and all HUD passes.
    if (renderStyle_ == RenderStyleMode::ShadedOnly && !activeSketch_ && !transparentCapture_) {
        auto scene = visibleSceneBounds(partDoc_, assyDoc_, partMoveBodyTag_, partMoveDeltaXf_);
        visitContextPeerBodies(contextAssyDoc_, work, [&](const AssemblyComponent&, const SceneBodyObject& body,
                                                           const RigidTransform& xf) {
            scene.expand(detail::placedBounds(body.mesh.bounds, xf));
        });
        if (hasPreview_) scene.expand(previewMesh_.bounds);
        const auto bounds = scene.bounds();
        if (bounds.valid()) {
            const Vec3 center = bounds.center(), size = bounds.size();
            const double span = std::max({size.x, size.y, size.z * .25, 1.0});
            const double decade = std::pow(10.0, std::floor(std::log10(span / 10.0)));
            const double units = span / (10.0 * decade);
            const double pitch = decade * (units <= 1.0 ? 1.0 : units <= 2.0 ? 2.0 : units <= 5.0 ? 5.0 : 10.0);
            const float z = float(bounds.minPt.z - span * 0.001);
            const ColorRgba grid = themeMode_ == ThemeMode::HorizonDark
                ? ColorRgba::fromRgb8(168, 163, 150) : ColorRgba::fromRgb8(110, 106, 96);
            auto corner = [&](int x, int y) -> GpuLineVertex {
                return {float(center.x + x * 20.0 * pitch), float(center.y + y * 20.0 * pitch),
                        z, grid.r, grid.g, grid.b, 1.0f};
            };
            const std::array floor{corner(-1, -1), corner(1, -1), corner(-1, 1), corner(1, 1)};
            lineShader_->bind();
            lineShader_->setUniformValue("uScreenSpaceNdc", 0);
            lineShader_->setUniformValue("uModel", QMatrix4x4{});
            lineShader_->setUniformValue("uMVP", vpMat);
            lineShader_->setUniformValue("uStudioGround", 1);
            lineShader_->setUniformValue("uGridStep", float(pitch));
            lineShader_->setUniformValue("uGroundFootprint", QVector4D(float(center.x), float(center.y),
                float(std::max(size.x * .58, span * .08)), float(std::max(size.y * .58, span * .08))));
            glBindBuffer(GL_ARRAY_BUFFER, vbo_);
            glBufferData(GL_ARRAY_BUFFER, sizeof(floor), floor.data(), GL_STREAM_DRAW);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), nullptr);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<void*>(3 * sizeof(float)));
            glDisableVertexAttribArray(2);
            glDisableVertexAttribArray(3);
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_FALSE);
            glDrawArrays(GL_TRIANGLE_STRIP, 0, GLsizei(floor.size()));
            glDepthMask(GL_TRUE);
            lineShader_->setUniformValue("uStudioGround", 0);
            lineShader_->release();
        }
    }

    const auto clip = sectionClip(*this);
    const int clipMode = int(clip.has_value());
    const auto clipPlane = clip.value_or(PickClipPlane{});
    const Vec3 secN = clipPlane.normal;
    const QVector3D glSecOrig(float(clipPlane.origin.x), float(clipPlane.origin.y), float(clipPlane.origin.z));
    const QVector3D glSecNorm(
        static_cast<float>(secN.x),
        static_cast<float>(secN.y),
        static_cast<float>(secN.z));

    solidShader_->bind();
    solidShader_->setUniformValue("uCameraPos", QVector3D(
        static_cast<float>(cb.eye.x), static_cast<float>(cb.eye.y), static_cast<float>(cb.eye.z)));
    solidShader_->setUniformValue("uCamForward", QVector3D(
        static_cast<float>(cb.fwd.x), static_cast<float>(cb.fwd.y), static_cast<float>(cb.fwd.z)));
    solidShader_->setUniformValue("uCamRight", QVector3D(
        static_cast<float>(cb.right.x), static_cast<float>(cb.right.y), static_cast<float>(cb.right.z)));
    solidShader_->setUniformValue("uCamUp", QVector3D(
        static_cast<float>(cb.up.x), static_cast<float>(cb.up.y), static_cast<float>(cb.up.z)));
    solidShader_->setUniformValue("uOrtho", orthographic_ ? 1 : 0);
    solidShader_->setUniformValue("uSectionOrigin", glSecOrig);
    solidShader_->setUniformValue("uSectionNormal", glSecNorm);
    // Thickness and unsigned body deviation report mm. Draft and curvature are signed.
    solidShader_->setUniformValue("uUnsignedScalar", int(heatmapStats_.unitLabel == "mm"));
    solidShader_->setUniformValue("uScalarMin", static_cast<float>(heatmapStats_.minValue));
    solidShader_->setUniformValue("uScalarMax", static_cast<float>(heatmapStats_.maxValue));
    if (renderStyle_ == RenderStyleMode::ScalarHeatmap) {
        const auto low = heatmapLow(pal);
        solidShader_->setUniformValue("uHeatmapStops[0]", low.redF(), low.greenF(), low.blueF());
    }
    solidShader_->release();
    lineShader_->bind();
    lineShader_->setUniformValue("uSectionOrigin", glSecOrig);
    lineShader_->setUniformValue("uSectionNormal", glSecNorm);
    lineShader_->release();

    struct Highlights {
        int whole = 0;
        std::map<int, int> slices;
    };
    auto bodyHighlights = [&](SafeTag comp, SafeTag body, SafeTag feature, SubshapeKind kind) {
        Highlights result;
        if (!comp && !body && !feature) return result;
        auto add = [&](SubshapeKind selectedKind, int index, int color) {
            if (kind == SubshapeKind::Face && (selectedKind == SubshapeKind::Solid || selectedKind == SubshapeKind::Shell)) {
                if (!result.whole) result.whole = color;
            } else if (selectedKind == kind) result.slices.try_emplace(index, color);
        };
        auto collect = [&](const std::vector<TopoRef>& refs, int color) {
            for (const auto& ref : refs) {
                if (ref.pointSnap.empty() && refMatchesBodyOwner(ref, comp, body, feature))
                    add(ref.kind, ref.transientIndex, color);
            }
        };
        collect(slot1OrangeRefs_, 1);
        collect(slot2Refs_, 2);
        collect(constructionRefs_, 3);
        collect(selectedRefs_, 1);
        if (hoverHit_ && hoverMatchesBodyOwner(*hoverHit_, comp, body))
            add(hoverHit_->kind, hoverHit_->subshapeIndex, 4);
        return result;
    };

    auto drawRenderMeshSolid = [&](
        const RenderMesh& mesh,
        const QMatrix4x4& modelMat,
        const ColorRgba& baseCol,
        float metallic,
        float roughness,
        float alpha,
        int shaderMode,
        SafeTag compInstTag,
        SafeTag bodyTag,
        SafeTag featTag,
        bool enableSectionClip = true,
        const std::map<int, ColorRgba>* faceColors = nullptr,
        const std::vector<std::uint32_t>* subset = nullptr, const FaceTriRange* onlyRange = nullptr) {
        if (mesh.vertices.empty() || mesh.indices.empty()) return;

        const auto hl = shaderMode == 3 ? Highlights{} : bodyHighlights(compInstTag, bodyTag, featTag, SubshapeKind::Face);
        const bool tintBody = hl.whole == 1 || hl.whole == 2;
        const auto& indices = subset ? *subset : mesh.indices;
        auto* entry = mesh.meshRevisionId && !subset ? &gpuEntry(mesh.meshRevisionId) : nullptr;
        if (!entry || !entry->solidVbo) {
            std::vector<GpuSolidVertex> vertices;
            if (entry) {
                // Cached draws supply color as a uniform. Upload the worker's mesh directly.
                glGenBuffers(1, &entry->solidVbo);
                glGenBuffers(1, &entry->solidEbo);
                const auto bytes = mesh.vertices.size() * sizeof(MeshVertex) + indices.size() * sizeof(std::uint32_t);
                entry->bytes += bytes;
                gpuBytes_ += bytes;
            } else {
                vertices.reserve(mesh.vertices.size());
                for (const auto& v : mesh.vertices) {
                    ColorRgba col = baseCol;
                    if (faceColors) {
                        const auto it = faceColors->find(v.faceIndex);
                        if (it != faceColors->end()) col = it->second;
                    }
                    if (hl.whole) {
                        if (!tintBody) col = highlights[hl.whole];
                    }
                    else if (auto it = hl.slices.find(v.faceIndex); it != hl.slices.end()) col = highlights[it->second];
                    vertices.push_back({v.px, v.py, v.pz, v.nx, v.ny, v.nz, col.r, col.g, col.b, scalarSample(mesh, vertices.size())});
                }
            }
            const GLenum usage = entry ? GL_STATIC_DRAW : GL_STREAM_DRAW;
            glBindBuffer(GL_ARRAY_BUFFER, entry ? entry->solidVbo : vbo_);
            if (entry)
                glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(mesh.vertices.size()*sizeof(MeshVertex)), mesh.vertices.data(), usage);
            else
                glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(vertices.size()*sizeof(GpuSolidVertex)), vertices.data(), usage);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, entry ? entry->solidEbo : ebo_);
            glBufferData(GL_ELEMENT_ARRAY_BUFFER, GLsizeiptr(indices.size() * sizeof(std::uint32_t)), indices.data(), usage);
        } else {
            glBindBuffer(GL_ARRAY_BUFFER, entry->solidVbo);
            glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, entry->solidEbo);
        }

        solidShader_->bind();
        solidShader_->setUniformValue("uModel", modelMat);
        solidShader_->setUniformValue("uMVP", vpMat * modelMat);
        solidShader_->setUniformValue("uNormalMat", modelMat.normalMatrix());
        solidShader_->setUniformValue("uAlpha", alpha);
        solidShader_->setUniformValue("uRenderMode", shaderMode);
        solidShader_->setUniformValue("uMetallic", metallic);
        solidShader_->setUniformValue("uRoughness", roughness);
        solidShader_->setUniformValue("uSectionEnabled", enableSectionClip ? clipMode : 0);

        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.2f, 1.2f);

        if (alpha < 0.99f) {
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        } else {
            glDisable(GL_BLEND);
        }

        const GLsizei stride = entry ? sizeof(MeshVertex) : sizeof(GpuSolidVertex);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, nullptr);
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(3*sizeof(float)));
        if (entry) glDisableVertexAttribArray(2);
        else {
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(6*sizeof(float)));
        }
        if (shaderMode != 2) {
            glDisableVertexAttribArray(3);
        } else if (entry) {
            // Geometry and the index buffer are keyed by meshRevisionId. Refresh only
            // this compact attribute stream when an analysis changes, leaving the BVH alone.
            const bool upload = !entry->scalarVbo || entry->scalarRevisionId != mesh.scalarRevisionId ||
                                entry->scalarValidMask != mesh.scalarValidMask;
            if (!entry->scalarVbo) {
                glGenBuffers(1, &entry->scalarVbo);
                const auto bytes = mesh.vertices.size() * sizeof(GpuScalar);
                entry->bytes += bytes;
                gpuBytes_ += bytes;
            }
            glBindBuffer(GL_ARRAY_BUFFER, entry->scalarVbo);
            if (upload) {
                std::vector<GpuScalar> samples;
                samples.reserve(mesh.vertices.size());
                for (std::size_t i = 0; i < mesh.vertices.size(); ++i) samples.push_back(scalarSample(mesh, i));
                glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(samples.size() * sizeof(GpuScalar)), samples.data(), GL_DYNAMIC_DRAW);
                entry->scalarRevisionId = mesh.scalarRevisionId;
                entry->scalarValidMask = mesh.scalarValidMask;
            }
            glEnableVertexAttribArray(3);
            glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, sizeof(GpuScalar), nullptr);
        } else {
            glEnableVertexAttribArray(3);
            glVertexAttribPointer(3, 2, GL_FLOAT, GL_FALSE, stride,
                                  reinterpret_cast<const void*>(offsetof(GpuSolidVertex, scalar)));
        }

        auto setColor = [&](const ColorRgba& col) {
            solidShader_->setUniformValue("uUniformBaseColor", QVector3D(col.r, col.g, col.b));
        };
        auto drawRange = [&](const FaceTriRange& range) {
            glDrawElements(GL_TRIANGLES, GLsizei(range.indexCount), GL_UNSIGNED_INT,
                           reinterpret_cast<const void*>(std::size_t(range.firstIndex) * sizeof(std::uint32_t)));
        };
        solidShader_->setUniformValue("uUseUniformBaseColor", int(entry != nullptr));
        if (entry) setColor(hl.whole && !tintBody ? highlights[hl.whole] : baseCol);
        if (tintBody) {
            const auto& slot = highlights[hl.whole];
            solidShader_->setUniformValue("uBodySelectionColor", QVector3D(slot.r, slot.g, slot.b));
            solidShader_->setUniformValue("uRenderMode", 5);
        } else if (hl.whole) solidShader_->setUniformValue("uRenderMode", 0);
        if (onlyRange) drawRange(*onlyRange);
        else glDrawElements(GL_TRIANGLES, GLsizei(indices.size()), GL_UNSIGNED_INT, nullptr);

        if (entry && !onlyRange && (!hl.whole || tintBody)) {
            if (faceColors && !faceColors->empty()) {
                glDepthFunc(GL_LEQUAL);
                for (const auto& [index, col] : *faceColors) {
                    if (const auto* range = faceRange(mesh, index)) {
                        setColor(col);
                        drawRange(*range);
                    }
                }
            }
            if (!hl.whole && !hl.slices.empty()) {
                glPolygonOffset(0.85f, 0.85f);
                solidShader_->setUniformValue("uRenderMode", 0);
                for (const auto& [index, color] : hl.slices) {
                    if (const auto* range = faceRange(mesh, index)) {
                        setColor(highlights[color]);
                        drawRange(*range);
                    }
                }
            }
        }

        glDisable(GL_POLYGON_OFFSET_FILL);
        solidShader_->release();
    };

    const bool overlayEdges = !isInSketchTask() || sketchTool_ == SketchInteractiveTool::SketchProject3D;
    auto drawRenderMeshEdges = [&](
        const RenderMesh& mesh,
        const QMatrix4x4& modelMat,
        const ColorRgba& defaultEdgeCol,
        bool drawAllEdges,
        SafeTag compInstTag,
        SafeTag bodyTag,
        SafeTag featTag, bool dashDot = false, const BrepBody* curve = nullptr, bool highlightPass = false) {
        const bool pointsOnly = mesh.edges.empty() && curve && curve->edgeCount() == 0;
        if (mesh.edges.empty() && !pointsOnly) return;

        const auto hl = (!overlayEdges || highlightPass) ? bodyHighlights(compInstTag, bodyTag, featTag, SubshapeKind::Edge) : Highlights{};
        if (!pointsOnly && !drawAllEdges && hl.slices.empty()) return;
        auto* entry = mesh.meshRevisionId && !dashDot && !pointsOnly ? &gpuEntry(mesh.meshRevisionId) : nullptr;
        const bool wire = renderStyle_ == RenderStyleMode::Wireframe || renderStyle_ == RenderStyleMode::WireframeDimmedHidden;

        auto appendPolyline = [&](std::vector<GpuLineVertex>& vertices, const EdgePolyline& edge, ColorRgba col) {
            double distancePx = 0;
            auto append = [&](const Vec3& p) {
                vertices.push_back({float(p.x), float(p.y), float(p.z), col.r, col.g, col.b, col.a, float(distancePx)});
            };
            for (std::size_t i = 1; i < edge.points.size(); ++i) {
                append(edge.points[i - 1]);
                if (dashDot) distancePx += QLineF(worldToScreen(edge.points[i - 1]), worldToScreen(edge.points[i])).length();
                append(edge.points[i]);
            }
        };
        auto cacheEdges = [&](bool all) {
            auto& buffer = all ? entry->allEdgeVbo : entry->sharpEdgeVbo;
            if (buffer) return;
            std::vector<GpuLineVertex> vertices;
            for (const auto& edge : mesh.edges) {
                if (edge.isSeam || (!all && !edge.isSharpOrBoundary)) continue;
                const auto first = GLint(vertices.size());
                appendPolyline(vertices, edge, {1, 1, 1, 1});
                if (all && GLint(vertices.size()) > first)
                    entry->edgeSliceByIdx.emplace(edge.edgeIndex, std::pair{first, GLsizei(vertices.size() - first)});
            }
            (all ? entry->allVertCount : entry->sharpVertCount) = GLsizei(vertices.size());
            const auto bytes = vertices.size() * sizeof(GpuLineVertex);
            entry->bytes += bytes;
            gpuBytes_ += bytes;
            glGenBuffers(1, &buffer);
            glBindBuffer(GL_ARRAY_BUFFER, buffer);
            glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(vertices.size() * sizeof(GpuLineVertex)), vertices.data(), GL_STATIC_DRAW);
        };
        GLsizei baseCount = 0;
        GLuint baseBuffer = vbo_;
        if (entry) {
            if (drawAllEdges) {
                cacheEdges(wire);
                baseBuffer = wire ? entry->allEdgeVbo : entry->sharpEdgeVbo;
                baseCount = wire ? entry->allVertCount : entry->sharpVertCount;
            }
            if (!hl.slices.empty()) cacheEdges(true);
        } else {
            std::vector<GpuLineVertex> vertices;
            if (pointsOnly) {
                for (int i = 1; i <= curve->vertexCount(); ++i) {
                    const auto p = curve->vertexPoint(i);
                    const auto& c = defaultEdgeCol;
                    vertices.push_back({float(p.x), float(p.y), float(p.z), c.r, c.g, c.b, c.a});
                }
            }
            for (const auto& edge : mesh.edges) {
                const auto it = hl.slices.find(edge.edgeIndex);
                if (it == hl.slices.end() && (!drawAllEdges || (!wire && !edge.isSharpOrBoundary))) continue;
                appendPolyline(vertices, edge, it == hl.slices.end() ? defaultEdgeCol : highlights[it->second]);
            }
            if (vertices.empty()) return;
            glBindBuffer(GL_ARRAY_BUFFER, vbo_);
            glBufferData(GL_ARRAY_BUFFER, GLsizeiptr(vertices.size() * sizeof(GpuLineVertex)), vertices.data(), GL_STREAM_DRAW);
            baseCount = GLsizei(vertices.size());
        }

        lineShader_->bind();
        lineShader_->setUniformValue("uScreenSpaceNdc", 0);
        lineShader_->setUniformValue("uModel", modelMat);
        lineShader_->setUniformValue("uMVP", vpMat * modelMat);
        lineShader_->setUniformValue("uSectionEnabled", clipMode);

        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glLineWidth(1.0f);

        auto bindLines = [&](GLuint buffer) {
            glBindBuffer(GL_ARRAY_BUFFER, buffer);
            glEnableVertexAttribArray(0);
            glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), nullptr);
            glEnableVertexAttribArray(1);
            glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
            glEnableVertexAttribArray(2);
            glVertexAttribPointer(2, 1, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(offsetof(GpuLineVertex, distancePx)));
            glDisableVertexAttribArray(3);
        };
        auto setColor = [&](const ColorRgba& c) {
            lineShader_->setUniformValue("uUniformLineColor", QVector4D(c.r, c.g, c.b, c.a));
        };
        lineShader_->setUniformValue("uUseUniformLineColor", int(entry != nullptr));
        lineShader_->setUniformValue("uDashDot", int(dashDot));
        if (pointsOnly) glPointSize(static_cast<float>(5.0 * dpr));
        if (baseCount) {
            bindLines(baseBuffer);
            if (entry) setColor(defaultEdgeCol);
            glDrawArrays(pointsOnly ? GL_POINTS : GL_LINES, 0, baseCount);
        }
        if (entry && !hl.slices.empty()) {
            if (!baseCount || baseBuffer != entry->allEdgeVbo) bindLines(entry->allEdgeVbo);
            glLineWidth(2.0f);
            for (const auto& [index, color] : hl.slices) {
                if (auto it = entry->edgeSliceByIdx.find(index); it != entry->edgeSliceByIdx.end()) {
                    setColor(highlights[color]);
                    glDrawArrays(GL_LINES, it->second.first, it->second.second);
                }
            }
            glLineWidth(1.0f);
        }
        lineShader_->setUniformValue("uUseUniformLineColor", 0);
        if (pointsOnly) glPointSize(1.0f);
        glDisableVertexAttribArray(2);
        lineShader_->setUniformValue("uDashDot", 0);
        lineShader_->release();
    };

    // 2. Render Solids & Sheet/Curve Bodies
    int solidMode = 0;
    if (renderStyle_ == RenderStyleMode::ZebraAnalysis) solidMode = 1;
    else if (renderStyle_ == RenderStyleMode::ScalarHeatmap) solidMode = 2;

    const ColorRgba sharpEdgeCol = (themeMode_ == ThemeMode::HorizonDark)
        ? ColorRgba{0.89f, 0.88f, 0.85f, 0.90f}
        : ColorRgba{0.13f, 0.13f, 0.12f, 0.92f};

    const bool showAllEdges = (renderStyle_ == RenderStyleMode::ShadedWithEdges) ||
                              (renderStyle_ == RenderStyleMode::Wireframe) ||
                              (renderStyle_ == RenderStyleMode::TranslucentXRay);

    auto projectedDiameter = [&](const BoundingBox3D& bounds, const QMatrix4x4& model, double& depth) {
        double diameter = std::numeric_limits<double>::infinity();
        if (bounds.valid()) {
            const auto clip = vpMat * model;
            unsigned outside = 63;
            for (int corner = 0; corner < 8 && outside; ++corner) {
                const auto p = clip * QVector4D(float(corner & 1 ? bounds.maxPt.x : bounds.minPt.x),
                    float(corner & 2 ? bounds.maxPt.y : bounds.minPt.y), float(corner & 4 ? bounds.maxPt.z : bounds.minPt.z), 1);
                outside &= (p.x() < -p.w()) | ((p.x() > p.w()) << 1) |
                           ((p.y() < -p.w()) << 2) | ((p.y() > p.w()) << 3) |
                           ((p.z() < -p.w()) << 4) | ((p.z() > p.w()) << 5);
            }
            if (outside) return -1.0;
            const Vec3 c = bounds.center();
            const auto center = model.map(QVector3D(float(c.x), float(c.y), float(c.z)));
            const double span = bounds.size().length();
            depth = (Vec3{center.x(), center.y(), center.z()} - cb.eye).dot(cb.fwd);
            const double halfHeight = orthographic_ ? cb.orthoHalfH : std::max(0.05, depth - span / 2) * cb.tanHalfFov;
            diameter = span * renderHeight() * dpr / (2 * halfHeight);
        }
        return diameter;
    };

    struct VisibleBody {
        const PartDocument* doc;
        const SceneBodyObject* body;
        const AssemblyComponent* component;
        QMatrix4x4 model;
        double diameterPx, depth;
        const ObjectDisplayProps* props;
        float alpha;
        bool isContextPeer = false;

        std::array<SafeTag, 3> highlightTags() const {
            // Instance and body tags can overlap tags owned by the work part.
            if (isContextPeer) return {kNullTag, kNullTag, kNullTag};
            return {component ? component->instanceTag : kNullTag, body->bodyTag, body->ownerFeatureTag};
        }
    };
    std::vector<VisibleBody> visibleBodies;
    std::size_t totalSceneTriangles = 0;
    auto addBody = [&](const PartDocument& doc, const SceneBodyObject& b, const AssemblyComponent* comp,
                       const QMatrix4x4& model, bool isContextPeer = false) {
        if (!isContextPeer && !bodyVisible(doc, b)) return;
        double depth = 0;
        const auto diameter = projectedDiameter(b.mesh.bounds, model, depth);
        if (diameter < 0) return;
        const auto& props = displayProps(doc, b);
        const float alpha = bodyAlpha(props, comp, renderStyle_, isInSketchTask());
        visibleBodies.push_back({&doc, &b, comp, model, diameter, depth, &props, alpha, isContextPeer});
        totalSceneTriangles += b.mesh.triangleCount();
    };
    if (assyDoc_) {
        for (const auto& comp : assyDoc_->components()) {
            if (!componentVisible(*assyDoc_, comp)) continue;
            const auto model = rigidTransformToMatrix(assyDoc_->displayWorldTransform(comp));
            for (const auto& b : comp.part->activeBodies()) addBody(*comp.part, b, &comp, model);
        }
    } else if (partDoc_) {
        for (const auto& b : partDoc_->activeBodies()) {
            if (hasPreview_ && nurbsCage_ && b.bodyTag == nurbsTargetBodyTag_ && renderStyle_ == RenderStyleMode::ZebraAnalysis) continue;
            addBody(*partDoc_, b, nullptr, rigidTransformToMatrix(partPlacement(b.bodyTag)));
        }
    }
    struct GhostBody { const SceneBodyObject* body; QMatrix4x4 model; double depth, diameterPx; };
    std::vector<GhostBody> ghosts;
    visitContextPeerBodies(contextAssyDoc_, work, [&](const AssemblyComponent& peer, const SceneBodyObject& body,
                                                       const RigidTransform& xf) {
        const auto model = rigidTransformToMatrix(xf);
        if (!seeThruPeers) {
            addBody(*peer.part, body, &peer, model, true);
            return;
        }
        double depth = 0;
        const auto diameter = projectedDiameter(body.mesh.bounds, model, depth);
        if (diameter < 0) return;
        ghosts.push_back({&body, model, depth, diameter});
        totalSceneTriangles += body.mesh.triangleCount();
    });
    const bool heavy = totalSceneTriangles > 250000;
    const auto* assembly = assyDoc_ ? assyDoc_ : contextAssyDoc_;
    const bool cullSmall = heavy || (assembly && assembly->components().size() > 24);
    const bool moving = orbiting_ || panning_ || rightPanning_ || zoomDragging_;
    auto protectedBody = [&](const VisibleBody& item) {
        if (item.isContextPeer) return false;
        const auto tag = item.component ? item.component->instanceTag : kNullTag;
        const auto& b = *item.body;
        if (hoverHit_ && ((tag && hoverHit_->componentInstanceTag == tag) || hoverMatchesBodyOwner(*hoverHit_, tag, b.bodyTag))) return true;
        auto matches = [&](const auto& refs) {
            return std::any_of(refs.begin(), refs.end(), [&](const TopoRef& r) {
                return (tag && r.componentInstanceTag == tag) || refMatchesBodyOwner(r, tag, b.bodyTag, b.ownerFeatureTag);
            });
        };
        return matches(selectedRefs_) || matches(slot1OrangeRefs_) || matches(slot2Refs_) || matches(constructionRefs_);
    };
    if (cullSmall) {
        std::erase_if(visibleBodies, [&](const VisibleBody& item) {
            return item.diameterPx < 1.5 && !protectedBody(item);
        });
    }
    auto skipEdges = [&](const VisibleBody& item) {
        return moving && heavy && item.diameterPx < 22;
    };
    auto drawContextPeers = [&] {
        std::stable_sort(ghosts.begin(), ghosts.end(), [](const GhostBody& a, const GhostBody& b) {
            return a.depth > b.depth;
        });
        glDepthMask(GL_FALSE);
        for (const auto& ghost : ghosts) {
            const auto& body = *ghost.body;
            if (cullSmall && ghost.diameterPx < 1.5) continue;
            const auto& model = ghost.model;
            if (!body.isCurve) {
                if (!body.isSheet) glEnable(GL_CULL_FACE);
                drawRenderMeshSolid(body.mesh, model, {.62f, .60f, .55f}, .12f, .7f, .24f,
                                    0, kNullTag, kNullTag, kNullTag);
                glDisable(GL_CULL_FACE);
            }
            if (moving && heavy && ghost.diameterPx < 22) continue;
            drawRenderMeshEdges(body.mesh, model, {.55f, .53f, .48f, .38f}, true,
                                kNullTag, kNullTag, kNullTag, false, body.isCurve ? &body.brep : nullptr);
        }
        glDepthMask(GL_TRUE);
    };
    // In sketch and X-ray views the work part is translucent too. Composite it over the references.
    const bool ghostFirst = isInSketchTask() || renderStyle_ == RenderStyleMode::TranslucentXRay;
    if (!ghosts.empty() && ghostFirst) drawContextPeers();

    std::vector<const VisibleBody*> transparent;
    auto drawBody = [&](const VisibleBody& item) {
        const auto& doc = *item.doc;
        const auto& b = *item.body;
        const auto& model = item.model;
        const auto* comp = item.component;
        const auto& props = *item.props;
        const auto& mat = doc.material();
        const float alpha = item.alpha;
        ColorRgba col = props.hasCustomColor ? props.color : mat.baseColor;
        if (!comp && !props.hasCustomColor && b.isSheet) col = {0.88f, 0.81f, 0.63f, 0.90f};
        if (comp && comp->useOverrideColor) col = comp->overrideColor;
        const auto [hlCompTag, hlBodyTag, hlFeatTag] = item.highlightTags();
        if (renderStyle_ != RenderStyleMode::Wireframe && !b.isCurve) {
            const auto* colors = &props.faceColors;
            if (colors->empty() && b.ownerFeatureTag != b.bodyTag) {
                const auto& all = doc.layers().allObjectProps();
                if (auto it = all.find(b.ownerFeatureTag); it != all.end()) colors = &it->second.faceColors;
            }
            drawRenderMeshSolid(b.mesh, model, col, mat.metallic, mat.roughness, alpha, solidMode,
                                hlCompTag, hlBodyTag, hlFeatTag, true, solidMode == 0 ? colors : nullptr);
        }
        if (skipEdges(item)) return;
        const ColorRgba edgeCol = !comp && b.isCurve ? ColorRgba{0.18f, 0.52f, 0.35f, 1.0f} : sharpEdgeCol;
        drawRenderMeshEdges(b.mesh, model, edgeCol, showAllEdges || b.isCurve, hlCompTag, hlBodyTag, hlFeatTag,
                            false, b.isCurve ? &b.brep : nullptr);
    };
    const bool dimmed = renderStyle_ == RenderStyleMode::WireframeDimmedHidden;
    if (dimmed) {
        glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
        for (const auto& item : visibleBodies) {
            if (!item.body->isCurve)
                drawRenderMeshSolid(item.body->mesh, item.model, sharpEdgeCol, 0, 1, 1, 0, kNullTag, kNullTag, kNullTag);
        }
        glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
        glDepthMask(GL_FALSE);
        auto drawEdges = [&](ColorRgba color) {
            for (const auto& item : visibleBodies) {
                if (skipEdges(item)) continue;
                const auto& b = *item.body;
                const auto [hlCompTag, hlBodyTag, hlFeatTag] = item.highlightTags();
                drawRenderMeshEdges(b.mesh, item.model, color, true, hlCompTag, hlBodyTag, hlFeatTag,
                                    false, b.isCurve ? &b.brep : nullptr);
            }
        };
        glDepthFunc(GL_GREATER);
        drawEdges({0.56f, 0.55f, 0.52f, themeMode_ == ThemeMode::HorizonDark ? 0.32f : 0.28f});
        glDepthFunc(GL_LEQUAL);
        drawEdges({sharpEdgeCol.r, sharpEdgeCol.g, sharpEdgeCol.b, 0.96f});
        glDepthMask(GL_TRUE);
    } else {
        glDepthMask(GL_TRUE);
        for (const auto& item : visibleBodies) {
            if (item.alpha < 0.99f) transparent.push_back(&item);
            else drawBody(item);
        }
    }

    // 2B. Solid section caps with component-specific fills, cut contours and 45° hatching.
    if (sectionEnabled_ && !slicing && !sectionCapMeshes_.empty()) {
        const QMatrix4x4 identityMat;
        const Vec3 diag45 = (sectionPlane_.xAxis + sectionPlane_.yAxis).normalized();

        for (size_t i = 0; i < sectionCapMeshes_.size(); ++i) {
            const auto& cap = sectionCapMeshes_[i];
            const auto& capFillCol = sectionCapColors_[i];
            if (!dimmed && renderStyle_ != RenderStyleMode::Wireframe && !cap.vertices.empty() && !cap.indices.empty()) {
                drawRenderMeshSolid(
                    cap, identityMat, capFillCol, 0.30f, 0.48f,
                    (renderStyle_ == RenderStyleMode::TranslucentXRay) ? 0.58f : 1.0f,
                    0, kNullTag, kNullTag, kNullTag, false);
            }

            if (!cap.edges.empty()) {
                int diag2PtCount = 0;
                bool hasExplicitHatch = false;
                for (const auto& ep : cap.edges) {
                    if (!ep.isSharpOrBoundary || ep.isSeam || ep.edgeIndex <= 0) {
                        hasExplicitHatch = true;
                    } else if (ep.points.size() == 2) {
                        const Vec3 d = (ep.points[1] - ep.points[0]).normalized();
                        if (std::abs(d.dot(diag45)) > 0.998) ++diag2PtCount;
                    }
                }

                std::vector<GpuLineVertex> capLines;
                for (const auto& ep : cap.edges) {
                    if (ep.points.size() < 2) continue;
                    bool isHatch = !ep.isSharpOrBoundary || ep.isSeam || ep.edgeIndex <= 0;
                    if (!isHatch && !hasExplicitHatch && diag2PtCount >= 3 && ep.points.size() == 2) {
                        const Vec3 d = (ep.points[1] - ep.points[0]).normalized();
                        if (std::abs(d.dot(diag45)) > 0.998) {
                            isHatch = true;
                        }
                    }

                    const ColorRgba lc = isHatch
                        ? ColorRgba{0.22f, 0.18f, 0.14f, 0.78f}  // Thin dark 45° hatch lines
                        : ColorRgba{0.96f, 0.34f, 0.08f, 1.00f}; // Bright NX orange-red cut contour

                    for (std::size_t i = 0; i + 1 < ep.points.size(); ++i) {
                        const Vec3 a = ep.points[i] - secN * 0.02;
                        const Vec3 b = ep.points[i + 1] - secN * 0.02;
                        capLines.push_back(GpuLineVertex{
                            static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z),
                            lc.r, lc.g, lc.b, lc.a});
                        capLines.push_back(GpuLineVertex{
                            static_cast<float>(b.x), static_cast<float>(b.y), static_cast<float>(b.z),
                            lc.r, lc.g, lc.b, lc.a});
                    }
                }

                if (!capLines.empty()) {
                    lineShader_->bind();
                    lineShader_->setUniformValue("uScreenSpaceNdc", 0);
                    lineShader_->setUniformValue("uModel", identityMat);
                    lineShader_->setUniformValue("uMVP", vpMat);
                    lineShader_->setUniformValue("uSectionEnabled", 0);

                    glEnable(GL_BLEND);
                    glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
                    glLineWidth(1.0f);

                    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
                    glBufferData(
                        GL_ARRAY_BUFFER,
                        static_cast<GLsizeiptr>(capLines.size() * sizeof(GpuLineVertex)),
                        capLines.data(),
                        GL_STREAM_DRAW);
                    glEnableVertexAttribArray(0);
                    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(0));
                    glEnableVertexAttribArray(1);
                    glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
                    glDisableVertexAttribArray(2);
                    glDisableVertexAttribArray(3);

                    glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(capLines.size()));
                    lineShader_->release();
                }
            }
        }
    }

    // Blend after opaque geometry and section caps, keeping their depth for every layer.
    if (!transparent.empty()) {
        std::stable_sort(transparent.begin(), transparent.end(), [](const auto* a, const auto* b) {
            return a->depth > b->depth;
        });
        glDepthMask(GL_FALSE);
        for (const auto* item : transparent) drawBody(*item);
        glDepthMask(GL_TRUE);
    }

    if (!ghosts.empty() && !ghostFirst) drawContextPeers();

    if (sketchDisplayVisible_ && !activeSketch_ && partDoc_ && !assyDoc_) {
        refreshModelSketchCache();
        const QMatrix4x4 identity;
        const bool through = profileCommandActive();
        if (through) glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        for (const auto& [tag, cache] : modelSketches_) {
            for (size_t i = 0; i < cache.regionMeshes.size(); ++i) {
                const QColor color = regionColor({tag, cache.regions[i].regionId});
                drawRenderMeshSolid(cache.regionMeshes[i], identity, ColorRgba::fromRgb8(color.red(), color.green(), color.blue()),
                                    0, 1, color.alphaF(), 4, kNullTag, kNullTag, kNullTag);
            }
            drawRenderMeshEdges(cache.curves, identity, gpuColor(pal.dark ? QColor(108, 203, 152) : QColor(47, 133, 90)), true, 0, 0, 0);
            drawRenderMeshEdges(cache.constructionCurves, identity, ColorRgba::fromRgb8(155, 122, 70), true, 0, 0, 0, true);
        }
        glDepthMask(GL_TRUE);
        if (through) glEnable(GL_DEPTH_TEST);
    }

    // 3. SIMPL Live Translucent Preview Body (Amber Add / Ruby Subtract)
    if (hasPreview_ && !previewMesh_.empty()) {
        const QMatrix4x4 identityMat;
        const ColorRgba prevCol = previewIsSubtract_
            ? ColorRgba{0.92f, 0.22f, 0.24f, 1.0f}
            : ColorRgba{0.96f, 0.60f, 0.08f, 1.0f};
        const ColorRgba prevEdgeCol = previewIsSubtract_
            ? ColorRgba{0.98f, 0.30f, 0.30f, 0.95f}
            : ColorRgba{0.95f, 0.48f, 0.0f, 0.95f};

        const bool zebraCage = nurbsCage_ && renderStyle_ == RenderStyleMode::ZebraAnalysis;
        glDepthMask(zebraCage ? GL_TRUE : GL_FALSE);
        drawRenderMeshSolid(previewMesh_, identityMat, prevCol, 0.3f, 0.4f, zebraCage ? 1.0f : 0.48f,
                            zebraCage ? solidMode : 3, kNullTag, kNullTag, kNullTag);
        glDepthMask(GL_TRUE);
        if (!zebraCage) drawRenderMeshEdges(previewMesh_, identityMat, prevEdgeCol, true, kNullTag, kNullTag, kNullTag);
    }

    // 4. Interference Volume Highlight Meshes (Vivid Crimson)
    if (!interferenceMeshes_.empty()) {
        const QMatrix4x4 identityMat;
        glDepthMask(GL_FALSE);
        for (const auto& im : interferenceMeshes_) {
            drawRenderMeshSolid(im, identityMat, ColorRgba{0.96f, 0.12f, 0.16f, 1.0f},
                                0.2f, 0.35f, 0.76f, 3, kNullTag, kNullTag, kNullTag);
            drawRenderMeshEdges(im, identityMat, ColorRgba{1.0f, 0.2f, 0.2f, 1.0f}, true, kNullTag, kNullTag, kNullTag);
        }
        glDepthMask(GL_TRUE);
    }

    // 5. 3D Curvature Comb Spikes & Envelope
    if (!curvatureComb_.empty()) {
        const auto combColor = gpuColor(pal.slot2);
        std::vector<GpuLineVertex> combVerts;
        combVerts.reserve(curvatureComb_.size() * 4);
        for (std::size_t i = 0; i < curvatureComb_.size(); ++i) {
            const auto& t = curvatureComb_[i];
            combVerts.push_back({static_cast<float>(t.curvePoint.x), static_cast<float>(t.curvePoint.y), static_cast<float>(t.curvePoint.z),
                                 combColor.r, combColor.g, combColor.b, 0.95f});
            combVerts.push_back({static_cast<float>(t.combTipPoint.x), static_cast<float>(t.combTipPoint.y), static_cast<float>(t.combTipPoint.z),
                                 combColor.r, combColor.g, combColor.b, 0.95f});
            if (i > 0) {
                const auto& prev = curvatureComb_[i - 1];
                combVerts.push_back({static_cast<float>(prev.combTipPoint.x), static_cast<float>(prev.combTipPoint.y), static_cast<float>(prev.combTipPoint.z),
                                     0.96f, 0.56f, 0.08f, 1.0f});
                combVerts.push_back({static_cast<float>(t.combTipPoint.x), static_cast<float>(t.combTipPoint.y), static_cast<float>(t.combTipPoint.z),
                                     0.96f, 0.56f, 0.08f, 1.0f});
            }
        }

        const QMatrix4x4 identityMat;
        lineShader_->bind();
        lineShader_->setUniformValue("uScreenSpaceNdc", 0);
        lineShader_->setUniformValue("uModel", identityMat);
        lineShader_->setUniformValue("uMVP", vpMat);
        lineShader_->setUniformValue("uSectionEnabled", 0);

        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(combVerts.size() * sizeof(GpuLineVertex)),
                     combVerts.data(), GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(combVerts.size()));
        lineShader_->release();
    }

    // Preserve the always-visible selection outline using only the referenced GPU slices.
    auto hasEdges = [](const auto& refs) {
        return std::any_of(refs.begin(), refs.end(), [](const TopoRef& r) { return r.kind == SubshapeKind::Edge; });
    };
    if (overlayEdges && (hasEdges(slot1OrangeRefs_) || hasEdges(slot2Refs_) || hasEdges(constructionRefs_) ||
        hasEdges(selectedRefs_) || (hoverHit_ && hoverHit_->kind == SubshapeKind::Edge))) {
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        for (const auto& item : visibleBodies) {
            if (item.isContextPeer || skipEdges(item)) continue;
            const auto [hlCompTag, hlBodyTag, hlFeatTag] = item.highlightTags();
            drawRenderMeshEdges(item.body->mesh, item.model, sharpEdgeCol, false, hlCompTag, hlBodyTag, hlFeatTag,
                                false, nullptr, true);
        }
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);
    }

    // Reveal Quick Pick candidates through occluding geometry.
    if (quickPickOpen_ && hoverHit_ && (hoverHit_->kind == SubshapeKind::Face ||
        hoverHit_->kind == SubshapeKind::Solid || hoverHit_->kind == SubshapeKind::Shell)) {
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        for (const auto& item : visibleBodies) {
            if (item.isContextPeer) continue;
            const auto& b = *item.body;
            const auto* comp = item.component;
            if (!hoverMatchesBodyOwner(*hoverHit_, comp ? comp->instanceTag : kNullTag, b.bodyTag)) continue;
            const FaceTriRange* range = nullptr;
            if (hoverHit_->kind == SubshapeKind::Face) {
                range = faceRange(b.mesh, hoverHit_->subshapeIndex);
                if (!range) continue;
            }
            drawRenderMeshSolid(b.mesh, item.model, highlights[4], 0, 0.5f, 0.55f, 3, 0, 0, 0, true, nullptr, nullptr, range);
        }
        glDepthMask(GL_TRUE);
        glEnable(GL_DEPTH_TEST);
    }

    // 6. Composite Crisp HiDPI 2D HUD & Sketch Layer via OpenGL 3.3 Core Textured Quad
    // Paint to a premultiplied RGBA texture for both widget and transparent image capture.
    {
        const int wPx = std::max(1, qRound(renderWidth() * dpr));
        const int hPx = std::max(1, qRound(renderHeight() * dpr));
        const bool resized = wPx != hudTexW_ || hPx != hudTexH_;
        auto signature = hudSignature(dpr);
        // Selected vertex markers follow component pose changes during in-place motion previews.
        if (signature && hasVertexHighlights()) {
            for (const auto& item : visibleBodies) {
                hashCombineU64(*signature, item.body->mesh.meshRevisionId);
                hashCombineU64(*signature, item.component ? item.component->instanceTag : item.body->bodyTag);
                for (int i = 0; i < 16; ++i) hashCombineU64(*signature, std::bit_cast<std::uint32_t>(item.model.constData()[i]));
            }
        }
        const bool dirty = resized || !signature || signature != uploadedHudSignature_;
        if (dirty) {
            if (resized) hudBuffer_ = QImage(wPx, hPx, QImage::Format_RGBA8888_Premultiplied);
            hudBuffer_.setDevicePixelRatio(dpr);
            hudBuffer_.fill(Qt::transparent);
            QPainter hudPainter(&hudBuffer_);
            hudPainter.setRenderHint(QPainter::Antialiasing, true);
            hudPainter.setRenderHint(QPainter::TextAntialiasing, true);
            drawOverlayHudAndSketch(hudPainter);
        }

        if (hudTex_ == 0) {
            glGenTextures(1, &hudTex_);
        }

        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        // Source-over blending preserves the exported alpha channel.
        glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, hudTex_);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        if (resized) {
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
            glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, wPx, hPx, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            hudTexW_ = wPx;
            hudTexH_ = hPx;
        }
        if (dirty) {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, wPx, hPx, GL_RGBA, GL_UNSIGNED_BYTE, hudBuffer_.constBits());
            uploadedHudSignature_ = signature;
        }

        // QImage row 0 is top of widget (v=0 at NDC y=+1, v=1 at NDC y=-1)
        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, screenQuadVbo_);
        hudShader_->bind();
        hudShader_->setUniformValue("uHudTex", 0);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
        glDisableVertexAttribArray(2);
        glDisableVertexAttribArray(3);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        hudShader_->release();
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
    trimGpuCache();
    glUseProgram(0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
}

// ============================================================================
// 2D QPainter Overlays (Datum CSYS, Multi-Slot Highlights, Snap, Measure, Box, Assy, Sketch)
// ============================================================================

void Viewport3D::drawComponentDofOverlay(QPainter& painter) {
    const auto& dof = *displayedDof_;
    if (assyDoc_ && dof.instanceTag) {
        const auto* comp = assyDoc_->findComponent(dof.instanceTag);
        if (!comp || !componentVisible(*assyDoc_, *comp)) return;
    }
    const auto& pal = hudPalette_;
    const QColor translation = pal.success, rotation = pal.warning;
    const auto cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, renderWidth(), renderHeight());
    const auto& origin = dof.originWorld;
    bool visible = false;
    const QPointF center = worldToScreen(origin, &visible);
    if (visible) {
        const double depth = orthographic_ ? camDistance_ : (origin - cb.eye).dot(cb.fwd);
        const double worldPerPixel = 2 * depth * cb.tanHalfFov / std::max(1, renderHeight());
        painter.save();
        for (const auto& axis : dof.freeTranslationAxesWorld) {
            if (axis.lengthSq() < 1e-12) continue;
            const Vec3 offset = axis.normalized() * (55 * worldPerPixel);
            bool frontA, frontB;
            const auto a = worldToScreen(origin - offset, &frontA);
            const auto b = worldToScreen(origin + offset, &frontB);
            if (!frontA || !frontB) continue;
            if (QLineF(a, b).length() < 8) {
                // A translation viewed end-on projects to a single point.
                painter.setPen(QPen(translation, 2.8));
                painter.setBrush(Qt::NoBrush);
                painter.drawEllipse(center, 6, 6);
                painter.setBrush(translation);
                painter.drawEllipse(center, 1.5, 1.5);
            } else {
                drawHudArrow(painter, center, a, translation, 3.2, 9);
                drawHudArrow(painter, center, b, translation, 3.2, 9);
            }
        }
        for (const auto& axis : dof.freeRotationAxesWorld) {
            if (axis.lengthSq() < 1e-12) continue;
            const Vec3 n = axis.normalized();
            const Vec3 u = n.cross(std::abs(n.dot(cb.fwd)) < .95 ? cb.fwd : cb.up).normalized();
            const Vec3 v = n.cross(u);
            QPolygonF arc;
            constexpr int segments = 40;
            for (int i = 0; i <= segments; ++i) {
                const double angle = (-200.0 + 290.0 * i / segments) * kPi / 180;
                bool inFront;
                arc << worldToScreen(origin + (u * std::cos(angle) + v * std::sin(angle)) * (33 * worldPerPixel), &inFront);
                if (!inFront) { arc.clear(); break; }
            }
            if (arc.size() < 2) continue;
            painter.setBrush(Qt::NoBrush);
            painter.setPen(QPen(rotation, 2.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            painter.drawPolyline(arc);
            drawHudArrow(painter, arc[arc.size() - 2], arc.back(), rotation, 2.8, 8);
        }
        painter.restore();
    }
    const int maxWidth = !capturingImage_ && hudToolbarVisible_ && width() >= 640 ?
        hudToolbar_->x() - 18 : renderWidth() - 152;
    ds::drawHudPill(painter, {12, 40}, Qt::AlignLeft, QString::fromStdString(dof.summaryZh).simplified(),
                    pal, ds::Tone::Success, maxWidth);
}

void Viewport3D::drawGeometryDefectOverlay(QPainter& painter) {
    const auto& pal = hudPalette_;
    const QColor crimson = pal.error;
    struct Subshapes { std::set<int> edges, faces; };
    std::map<const SceneBodyObject*, Subshapes> highlights;
    std::vector<std::pair<int, Vec3>> pins;
    for (size_t i = 0; i < defectMarkers_.size(); ++i) {
        const auto& d = defectMarkers_[i];
        if (assyDoc_ || !partDoc_) {
            if (i < 15) pins.emplace_back(int(i + 1), d.locationWorld);
            else break;
            continue;
        }
        const auto& bodies = partDoc_->activeBodies();
        const SceneBodyObject* owner = bodies.size() == 1 ? &bodies.front() : nullptr;
        // Report indices are body-local. The kernel records the edge midpoint or face centroid.
        if (!owner && d.subshapeIndex > 0) {
            for (const auto& b : bodies) {
                if (b.brep.isNull()) continue;
                Vec3 location;
                if (d.subshapeKind == SubshapeKind::Face && d.subshapeIndex <= b.brep.faceCount())
                    location = b.brep.inspectFace(d.subshapeIndex).centroid;
                else if (d.subshapeKind == SubshapeKind::Edge && d.subshapeIndex <= b.brep.edgeCount()) {
                    const auto& edge = b.brep.edgeAt(d.subshapeIndex);
                    if (BRep_Tool::Degenerated(edge)) {
                        const auto pole = TopExp::FirstVertex(edge);
                        if (pole.IsNull()) continue;
                        const auto p = BRep_Tool::Pnt(pole);
                        location = {p.X(), p.Y(), p.Z()};
                    } else location = b.brep.inspectEdge(d.subshapeIndex).midPt;
                }
                else continue;
                if ((location - d.locationWorld).lengthSq() < 1e-10) { owner = &b; break; }
            }
        }
        if (owner && !partDoc_->layers().isObjectVisible(displayTag(*partDoc_, *owner))) continue;
        if (owner && d.subshapeIndex > 0) {
            if (d.subshapeKind == SubshapeKind::Face) highlights[owner].faces.insert(d.subshapeIndex);
            if (d.subshapeKind == SubshapeKind::Edge) highlights[owner].edges.insert(d.subshapeIndex);
        }
        if (i < 15) pins.emplace_back(int(i + 1), owner ? partPlacement(owner->bodyTag).applyPoint(d.locationWorld)
                                                        : d.locationWorld);
    }

    painter.save();
    for (const auto& [body, refs] : highlights) {
        const auto& mesh = body->mesh;
        const auto xf = partPlacement(body->bodyTag);
        if (!refs.faces.empty()) {
            QPainterPath faces;
            faces.setFillRule(Qt::WindingFill);
            for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
                if (!refs.faces.contains(mesh.vertices[mesh.indices[i]].faceIndex)) continue;
                std::array<QPointF, 3> tri;
                bool visible = true;
                for (int j = 0; j < 3 && visible; ++j) {
                    const auto& v = mesh.vertices[mesh.indices[i + j]];
                    tri[j] = worldToScreen(xf.applyPoint({v.px, v.py, v.pz}), &visible);
                }
                if (!visible) continue;
                const QPointF ab = tri[1] - tri[0], ac = tri[2] - tri[0];
                if (ab.x() * ac.y() < ab.y() * ac.x()) std::swap(tri[1], tri[2]);
                faces.moveTo(tri[0]);
                faces.lineTo(tri[1]);
                faces.lineTo(tri[2]);
                faces.closeSubpath();
            }
            QColor fill = crimson;
            fill.setAlpha(185);
            painter.fillPath(faces, fill);
        }
        painter.setPen(QPen(crimson, 3.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(Qt::NoBrush);
        for (const auto& edge : mesh.edges) {
            if (!refs.edges.contains(edge.edgeIndex)) continue;
            QPainterPath path;
            bool started = false;
            for (const auto& point : edge.points) {
                bool inFront;
                const auto screen = worldToScreen(xf.applyPoint(point), &inFront);
                if (inFront && started) path.lineTo(screen);
                else if (inFront) path.moveTo(screen);
                started = inFront;
            }
            painter.drawPath(path);
        }
    }
    painter.setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
    std::vector<QPointF> labels;
    for (const auto& [number, location] : pins) {
        bool visible;
        const QPointF target = worldToScreen(location, &visible);
        if (!visible || !QRectF(0, 0, renderWidth(), renderHeight()).contains(target)) continue;
        QPointF label;
        for (int slot = 0; slot < 24; ++slot) {
            const double angle = (slot % 8 - 1) * kPi / 4;
            const double radius = 22 + 18 * (slot / 8);
            label = target + QPointF(std::cos(angle), std::sin(angle)) * radius;
            label.setX(std::clamp(label.x(), 10.0, std::max(10.0, renderWidth() - 10.0)));
            label.setY(std::clamp(label.y(), 10.0, std::max(10.0, renderHeight() - 10.0)));
            if (std::none_of(labels.begin(), labels.end(), [&](QPointF p) { return QLineF(label, p).length() < 20; })) break;
        }
        labels.push_back(label);
        painter.setPen(QPen(crimson, 1.8));
        painter.drawLine(target, label);
        painter.setBrush(crimson);
        painter.drawEllipse(target, 2.5, 2.5);
        painter.setPen(QPen(pal.textOnAccent, 1.2));
        painter.drawEllipse(label, 9.5, 9.5);
        painter.drawText(QRectF(label - QPointF(10, 10), QSizeF(20, 20)), Qt::AlignCenter, QString::number(number));
    }
    painter.restore();
}

bool Viewport3D::hasVertexHighlights() const {
    auto hasVertices = [](const auto& refs) {
        return std::any_of(refs.begin(), refs.end(), [](const TopoRef& ref) {
            return ref.isDirectionPoint();
        });
    };
    return hasVertices(selectedRefs_) || hasVertices(slot1OrangeRefs_) ||
           hasVertices(slot2Refs_) || hasVertices(constructionRefs_);
}

void Viewport3D::drawOverlayHudAndSketch(QPainter& painter) {
    const auto clip = sectionClip(*this);
    const auto& pal = hudPalette_;

    // 1. Origin Datum CSYS + Active Datum Planes / Axes
    if (!isInSketchTask()) {
        drawDatumCsysOverlay(painter);
        drawSketchPlacementPreview(painter);
    }

    // 2. Interactive 2D Sketch Canvas (when in Sketch Task)
    if (isInSketchTask() && activeSketch_) {
        drawSketchCanvasOverlay(painter);
    }

    // Edge slices are highlighted on the GPU. Only vertex markers require HUD projection.
    if ((!isInSketchTask() || sketchTool_ == SketchInteractiveTool::SketchProject3D) &&
        (hasVertexHighlights() || (hoverHit_ && hoverHit_->kind == SubshapeKind::Vertex))) {
        auto drawBodyHighlights = [&](const SceneBodyObject& b, SafeTag compTag, const RigidTransform& xf) {
            // Vertices
            auto drawVertexSet = [&](const std::vector<TopoRef>& refs, const QColor& col) {
                for (const auto& r : refs) {
                    if (!refMatchesBodyOwner(r, compTag, b.bodyTag, b.ownerFeatureTag)) continue;
                    if (!r.isDirectionPoint()) continue;
                    Vec3 wp = r.hasExactPickPoint ? r.exactPickPoint : xf.applyPoint(r.centroid);
                    if (r.kind == SubshapeKind::Vertex && !b.brep.isNull() &&
                        r.transientIndex >= 1 && r.transientIndex <= b.brep.vertexCount()) {
                        wp = xf.applyPoint(b.brep.vertexPoint(r.transientIndex));
                    }
                    bool inFront = false;
                    const QPointF sp = worldToScreen(wp, &inFront);
                    if (!inFront || !keepsPoint(clip, wp)) continue;
                    painter.setPen(QPen(pal.textOnAccent, 1.6));
                    painter.setBrush(col);
                    painter.drawEllipse(sp, 5.2, 5.2);
                }
            };

            drawVertexSet(selectedRefs_, pal.slot1);
            drawVertexSet(slot1OrangeRefs_, pal.slot1);
            drawVertexSet(constructionRefs_, pal.axisZ);
            if (!slot2Refs_.empty()) {
                drawVertexSet(slot2Refs_, pal.slot2);
            }
            if (hoverHit_.has_value() && hoverMatchesBodyOwner(*hoverHit_, compTag, b.bodyTag) &&
                hoverHit_->kind == SubshapeKind::Vertex && keepsPoint(clip, hoverHit_->hitPoint)) {
                bool inFront = false;
                const QPointF sp = worldToScreen(hoverHit_->hitPoint, &inFront);
                if (inFront) {
                    painter.setPen(QPen(pal.textOnAccent, 1.5));
                    painter.setBrush(pal.preselect);
                    painter.drawEllipse(sp, 5.0, 5.0);
                }
            }
        };

        if (assyDoc_ != nullptr) {
            for (const auto& comp : assyDoc_->components()) {
                if (!componentVisible(*assyDoc_, comp)) continue;
                const RigidTransform xf = assyDoc_->displayWorldTransform(comp);
                for (const auto& b : comp.part->activeBodies()) {
                    if (!bodyVisible(*comp.part, b)) continue;
                    drawBodyHighlights(b, comp.instanceTag, xf);
                }
            }
        } else if (partDoc_) {
            for (const auto& b : partDoc_->activeBodies()) {
                if (!bodyVisible(*partDoc_, b)) {
                    continue;
                }
                drawBodyHighlights(b, kNullTag, partPlacement(b.bodyTag));
            }
        }
    }

    QRectF snapLabel;
    // 3B. Exact 3D Point-Snap Hover Marker Glyph & Badge Tag
    if (!isInSketchTask() && hoverHit_ && !hoverSnapBadge_.empty() && keepsPoint(clip, hoverHit_->hitPoint)) {
        bool inFront = false;
        const QPointF sp = worldToScreen(hoverHit_->hitPoint, &inFront);
        if (inFront) {
            const QString badge = QString::fromStdString(hoverSnapBadge_);
            const QColor snapCol = pal.slot1;
            painter.setPen(QPen(pal.hudShadow, 3.6));
            painter.setBrush(Qt::NoBrush);

            auto strokeSnapGlyph = [&](const QPen& pen) {
                painter.setPen(pen);
                painter.setBrush(Qt::NoBrush);
                if (badge.contains(QStringLiteral("端点")) || pointSnapMode_ == PointSnapMode::Endpoint ||
                    hoverHit_->kind == SubshapeKind::Vertex) {
                    painter.drawRect(QRectF(sp.x() - 5.2, sp.y() - 5.2, 10.4, 10.4));
                } else if (badge.contains(QStringLiteral("中点")) || pointSnapMode_ == PointSnapMode::Midpoint) {
                    QPolygonF tri;
                    tri << QPointF(sp.x(), sp.y() - 6.5)
                        << QPointF(sp.x() - 5.8, sp.y() + 4.8)
                        << QPointF(sp.x() + 5.8, sp.y() + 4.8);
                    painter.drawPolygon(tri);
                } else if (badge.contains(QStringLiteral("圆心")) || badge.contains(QStringLiteral("中心")) ||
                           pointSnapMode_ == PointSnapMode::ArcCenter) {
                    painter.drawEllipse(sp, 5.8, 5.8);
                    painter.drawLine(QPointF(sp.x() - 8.2, sp.y()), QPointF(sp.x() + 8.2, sp.y()));
                    painter.drawLine(QPointF(sp.x(), sp.y() - 8.2), QPointF(sp.x(), sp.y() + 8.2));
                } else if (badge.contains(QStringLiteral("象限")) || pointSnapMode_ == PointSnapMode::Quadrant) {
                    QPolygonF dia;
                    dia << QPointF(sp.x(), sp.y() - 6.5)
                        << QPointF(sp.x() + 6.5, sp.y())
                        << QPointF(sp.x(), sp.y() + 6.5)
                        << QPointF(sp.x() - 6.5, sp.y());
                    painter.drawPolygon(dia);
                } else {
                    painter.drawLine(QPointF(sp.x() - 6.2, sp.y()), QPointF(sp.x() + 6.2, sp.y()));
                    painter.drawLine(QPointF(sp.x(), sp.y() - 6.2), QPointF(sp.x(), sp.y() + 6.2));
                    painter.drawEllipse(sp, 2.0, 2.0);
                }
            };

            strokeSnapGlyph(QPen(pal.hudShadow, 3.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            strokeSnapGlyph(QPen(snapCol, 2.1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));

            QFont sFont = badgeFont();
            sFont.setBold(true);
            painter.setFont(sFont);
            const double bw = std::max(36.0, QFontMetricsF(sFont).horizontalAdvance(badge) + 12.0);
            const QRectF tagRect(
                std::clamp(sp.x() + 10.0, 4.0, std::max(4.0, renderWidth() - bw - 4.0)),
                std::clamp(sp.y() - 20.0, 4.0, std::max(4.0, renderHeight() - 22.0)),
                bw, 17.0);
            snapLabel = tagRect;
            painter.setPen(QPen(pal.slot1Bg, 0.9));
            painter.setBrush(snapCol);
            painter.drawRoundedRect(tagRect, 4.0, 4.0);
            painter.setPen(pal.textOnAccent);
            painter.drawText(tagRect, Qt::AlignCenter, badge);
        }
    }

    // 4. 3D PMI MBD Annotations (Projected Leaders, Dimensions & GD&T Feature Control Frames)
    if (assyDoc_ == nullptr && partDoc_ && !partDoc_->pmiAnnotations().empty()) {
        const QFont pmiFont = ds::uiFont(ds::type::caption + 0.5, QFont::DemiBold);
        painter.setFont(pmiFont);
        const QFontMetricsF fm(pmiFont);

        for (const auto& pmi : partDoc_->pmiAnnotations()) {
            if (!pmi.visible) continue;
            bool visA = false, visL = false;
            const QPointF sA = worldToScreen(pmi.attachPointA, &visA);
            const QPointF sB = worldToScreen(pmi.attachPointB);
            const QPointF sL = worldToScreen(pmi.textLeaderPos, &visL);
            if (!visA || !visL) continue;

            const QColor pmiCol = pal.accentText;
            const QColor boxBg  = pal.hudBg;

            if (pmi.kind == PmiAnnotationKind::LinearDimension3D) {
                const QPointF midAB = (sA + sB) * 0.5;
                const QPointF off = sL - midAB;
                const QPointF extA = sA + off * 0.65;
                const QPointF extB = sB + off * 0.65;
                painter.setPen(QPen(pmiCol, 1.2));
                painter.drawLine(sA, extA);
                painter.drawLine(sB, extB);
                drawHudArrow(painter, (extA + extB) * 0.5, extA, pmiCol, 1.3, 5.0);
                drawHudArrow(painter, (extA + extB) * 0.5, extB, pmiCol, 1.3, 5.0);
            } else {
                drawHudArrow(painter, sL, sA, pmiCol, 1.4, 5.5);
            }

            QString txt = QString::fromStdString(pmi.primaryText);
            if (pmi.kind == PmiAnnotationKind::FeatureControlFrame3D) {
                txt = QString::fromStdString(pmi.fcf.formattedSummary());
                if (txt.isEmpty()) {
                    txt = QStringLiteral("⌖ | Φ%1 | %2")
                              .arg(pmi.fcf.toleranceValueMm, 0, 'f', 2)
                              .arg(QString::fromStdString(pmi.fcf.primaryDatum.empty() ? "A" : pmi.fcf.primaryDatum));
                }
            } else if (pmi.kind == PmiAnnotationKind::DatumSymbol3D) {
                txt = QStringLiteral("[%1]").arg(txt.isEmpty() ? QStringLiteral("A") : txt);
            }

            const double w = std::max(44.0, fm.horizontalAdvance(txt) + 14.0);
            const QRectF box(sL.x() - w * 0.5, sL.y() - 11.0, w, 22.0);
            painter.setPen(QPen(pmiCol, 1.4));
            painter.setBrush(boxBg);
            if (pmi.kind == PmiAnnotationKind::FeatureControlFrame3D) {
                painter.drawRect(box);
            } else {
                painter.drawRoundedRect(box, 4.0, 4.0);
            }
            painter.setPen(pal.hudText);
            painter.drawText(box, Qt::AlignCenter, txt);
        }
    }

    // 5. Assembly Explosion Trace Lines + 6-DOF Component Move Triad
    drawExplosionTracesAndTriad(painter);
    drawTriad(painter, TriadTarget::Wcs);
    drawTriad(painter, TriadTarget::Part);

    // 6. 3D Direct Manipulation Arrow Handle
    drawManipulatorOverlay(painter);

    // 7. 3D Engineering Measurement Callout Overlay
    drawNurbsPoleCage(painter);
    drawMeasurementOverlay(painter);
    if (!defectMarkers_.empty()) drawGeometryDefectOverlay(painter);
    if (displayedDof_) drawComponentDofOverlay(painter);

    // 8. Rubber-Band Box Selection Rectangle
    drawBoxSelectionOverlay(painter);

    // 9. Scalar Heatmap Rainbow Colorbar Legend
    if (renderStyle_ == RenderStyleMode::ScalarHeatmap) {
        const double barX = renderWidth() - 92.0;
        const double barY = 176.0;
        const double barW = 16.0;
        const double barH = 160.0;

        QRectF card(barX - 10.0, barY - 26.0, 94.0, barH + 62.0);
        ds::drawHudPanel(painter, card, pal);
        painter.setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
        painter.setPen(pal.hudText);
        painter.drawText(QRectF(card.left() + 6, card.top() + 4, card.width() - 12, 18),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         heatmapTitle_.isEmpty() ? QStringLiteral("云图分析") : heatmapTitle_);

        QLinearGradient grad(barX, barY + barH, barX, barY);
        grad.setColorAt(0, heatmapLow(pal));
        for (size_t i = 0; i < kHeatmapUpperStops.size(); ++i)
            grad.setColorAt((i + 1) * 0.25, kHeatmapUpperStops[i]);
        grad.setColorAt(0.125, kHeatmapNeutral);
        painter.setPen(QPen(pal.borderStrong, 1.0));
        painter.setBrush(grad);
        painter.drawRect(QRectF(barX, barY, barW, barH));

        painter.fillRect(QRectF(barX, barY + barH + 14, barW, 10), kHeatmapUnmeasured);
        painter.setFont(ds::uiFont(7));
        painter.setPen(pal.hudTextDim);
        painter.drawText(QRectF(barX + barW + 6, barY + barH + 10, 56, 18),
                         Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("未测量"));
        painter.setFont(ds::numericFont(7));
        const QString unit = QString::fromStdString(heatmapStats_.unitLabel);
        for (int i = 0; i <= 4; ++i) {
            const double frac = i / 4.0;
            const double val = heatmapStats_.maxValue - frac * (heatmapStats_.maxValue - heatmapStats_.minValue);
            const double y = barY + frac * barH;
            painter.drawLine(QPointF(barX + barW, y), QPointF(barX + barW + 4.0, y));
            painter.drawText(QRectF(barX + barW + 6.0, y - 8.0, 62.0, 16.0),
                             Qt::AlignLeft | Qt::AlignVCenter,
                             QStringLiteral("%1%2").arg(val, 0, 'f', 2).arg(unit));
        }
    }

    // 10. Top-Left Mode Pill + Bottom-Left WCS Triad + Top-Right Interactive ViewCube
    {
        QString badgeText = QStringLiteral("带边着色");
        if (isInSketchTask()) {
            badgeText = QStringLiteral("草图任务环境  |  %1")
                .arg(QString::fromStdString(
                    lastSolveReport_.statusTextZh.empty() ? "实时几何约束求解" : lastSolveReport_.statusTextZh));
        } else {
            switch (renderStyle_) {
            case RenderStyleMode::ShadedWithEdges: badgeText = QStringLiteral("带边着色 (Shaded)"); break;
            case RenderStyleMode::ShadedOnly:      badgeText = QStringLiteral("艺术外观 (Studio)"); break;
            case RenderStyleMode::Wireframe:       badgeText = QStringLiteral("静态线框 (Wireframe)"); break;
            case RenderStyleMode::WireframeDimmedHidden: badgeText = QStringLiteral("淡化隐藏线"); break;
            case RenderStyleMode::TranslucentXRay: badgeText = QStringLiteral("半透明透视 (X-Ray)"); break;
            case RenderStyleMode::ZebraAnalysis:   badgeText = QStringLiteral("反射斑马纹 (Zebra)"); break;
            case RenderStyleMode::ScalarHeatmap:   badgeText = QStringLiteral("工程云图 (Heatmap)"); break;
            }
            if (assyDoc_ && assyDoc_->isExplodedViewActive()) {
                badgeText += QStringLiteral("  ·  爆炸视图");
            }
        }

        const auto tone = !isInSketchTask() ? ds::Tone::Neutral :
            lastSolveReport_.state == SketchDofState::OverConstrained ? ds::Tone::Error : ds::Tone::Accent;
        if (sectionEnabled_) badgeText += QStringLiteral(" · 剖切");
        const int maxWidth = !capturingImage_ && hudToolbarVisible_ && width() >= 640 ?
            hudToolbar_->x() - 20 : renderWidth() - 152;
        ds::drawHudPill(painter, {12, 8}, Qt::AlignLeft, badgeText.simplified(), pal, tone, maxWidth);
    }

    drawWcsTriadHud(painter);
    drawViewCubeHud(painter);
    if ((orbiting_ || trackpadRollHudActive_) && !isInSketchTask() && !capturingImage_) {
        painter.save();
        const auto p = worldToScreen(orbiting_ ? orbitPivotWorld_ : trackpadPivotWorld_);
        painter.setPen(QPen(pal.warning, 2));
        painter.setBrush(pal.warningBg);
        painter.drawEllipse(p, 3.5, 3.5);
        painter.drawLine(p - QPointF(8, 0), p - QPointF(4, 0));
        painter.drawLine(p + QPointF(4, 0), p + QPointF(8, 0));
        painter.drawLine(p - QPointF(0, 8), p - QPointF(0, 4));
        painter.drawLine(p + QPointF(0, 4), p + QPointF(0, 8));

        const QPointF center(renderWidth() * 0.5, renderHeight() * 0.5);
        const double radius = virtualTrackballRadiusPx();
        const bool rollActive = (orbiting_ && orbitScreenRollMode_) || trackpadRollHudActive_;
        QColor ring = rollActive ? pal.warning : pal.hudBorder;
        ring.setAlpha(rollActive ? 185 : 125);
        painter.translate(center);
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(ring, rollActive ? 1.8 : 1.2, rollActive ? Qt::SolidLine : Qt::DashLine));
        painter.drawEllipse(QPointF(), radius, radius);

        painter.setPen(QPen(ring, rollActive ? 1.8 : 1.2, Qt::SolidLine, Qt::RoundCap));
        for (int i = 0; i < 4; ++i) {
            if (rollActive) {
                // Place a pair of arrowheads on the arc around each cardinal point.
                constexpr double halfSpan = 10.0;
                const double tipX = std::sqrt(radius * radius - halfSpan * halfSpan);
                for (double side : {-1.0, 1.0}) {
                    const QPointF tip(tipX, side * halfSpan);
                    painter.drawLine(tip, tip + QPointF(-4, -side * 5));
                    painter.drawLine(tip, tip + QPointF(4, -side * 5));
                }
            } else {
                painter.drawLine(QPointF(radius, 0), QPointF(radius + 6, 0));
            }
            painter.rotate(90);
        }
        painter.restore();
    }
    if (radialMenuActive_) {
        painter.save();
        painter.translate(rightPressPos_);
        painter.setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
        const auto& items = isInSketchTask() ? sketchRadial : modelRadial;
        for (int i = 0; i < 8; ++i) {
            const double start = 112.5 - i * 45.0;
            QPainterPath wedge;
            wedge.arcMoveTo(QRectF(-96, -96, 192, 192), start);
            wedge.arcTo(QRectF(-96, -96, 192, 192), start, -45);
            wedge.arcTo(QRectF(-28, -28, 56, 56), start - 45, 45);
            wedge.closeSubpath();
            painter.setPen(QPen(pal.hudBorder, 1));
            painter.setBrush(i == radialHoverSector_ ? pal.checked : pal.hudBg);
            painter.drawPath(wedge);
            const double angle = i * kPi / 4;
            const QPointF label(65 * std::sin(angle), -65 * std::cos(angle));
            const auto& item = items[i];
            const auto* command = CommandRegistry::findById(QString::fromLatin1(item.registryId ? item.registryId : item.command));
            if (command) VectorIcons::icon(command->icon, pal.dark).paint(&painter,
                QRect(qRound(label.x()) - 8, qRound(label.y()) - 14, 16, 16));
            painter.setPen(i == radialHoverSector_ ? pal.accentText : pal.hudText);
            painter.drawText(QRectF(label.x()-28, label.y()+2, 56, 16), Qt::AlignCenter, QString::fromUtf8(item.label));
        }
        painter.setPen(QPen(pal.hudBorder, 1));
        painter.setBrush(pal.hudBg);
        painter.drawEllipse(QPointF(), 28, 28);
        if (radialHoverSector_ >= 0) {
            const auto& item = items[radialHoverSector_];
            const auto* command = CommandRegistry::findById(QString::fromLatin1(item.registryId ? item.registryId : item.command));
            if (command && !command->shortcut.isEmpty()) {
                const QFontMetricsF fm(ds::uiFont(ds::type::caption, QFont::DemiBold));
                const double w = std::max<double>(ds::size::keycapH, fm.horizontalAdvance(command->shortcut) + 10);
                ds::drawKeycap(painter, {-w / 2, -ds::size::keycapH / 2.0}, command->shortcut, pal);
            }
        }
        painter.restore();
    }
    if (!capturingImage_) drawMeasurementAndImportControls(painter);
    drawCursorBadge(painter, snapLabel);
}

void Viewport3D::drawSketchPlacementPreview(QPainter& painter) {
    if (!sketchPlacementPreview_ || isInSketchTask()) return;
    const auto& frame = *sketchPlacementPreview_;
    const auto& pal = hudPalette_;
    bool visible = false;
    const auto center = worldToScreen(frame.origin, &visible);
    if (!visible) return;
    const double halfSize = std::clamp(camDistance_ * 0.18, 24.0, 110.0);
    const auto project = [&](double u, double v) {
        return worldToScreen(frame.origin + frame.xAxis * (u * halfSize) + frame.yAxis * (v * halfSize));
    };
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    QColor fill = pal.slot1;
    fill.setAlpha(28);
    painter.setBrush(fill);
    painter.setPen(QPen(pal.slot1, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPolygon(QPolygonF{project(-1, -1), project(1, -1), project(1, 1), project(-1, 1)});
    QColor grid = pal.slot1;
    grid.setAlpha(95);
    painter.setPen(QPen(grid, 0.9));
    for (double t : {-0.5, 0.0, 0.5}) {
        painter.drawLine(project(t, -1), project(t, 1));
        painter.drawLine(project(-1, t), project(1, t));
    }

    const double arrowLen = halfSize * 0.72;
    painter.setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
    const auto axis = [&](const Vec3& dir, const QColor& color, const QString& label) {
        const auto tip = worldToScreen(frame.origin + dir * arrowLen);
        const double length = QLineF(center, tip).length();
        drawHudArrow(painter, center, tip, pal.hudShadow, 5.0, 10.0);
        drawHudArrow(painter, center, tip, color, 2.8, 8.0);
        const auto offset = length > 1.0 ? (tip - center) * (18.0 / length) : QPointF(15, -14);
        QRectF tag = QFontMetricsF(painter.font()).boundingRect(label).adjusted(-4, -2, 4, 2);
        tag.moveCenter(tip + offset);
        painter.setPen(QPen(color, 1.0));
        painter.setBrush(pal.hudBg);
        painter.drawRoundedRect(tag, 3, 3);
        painter.drawText(tag, Qt::AlignCenter, label);
    };
    axis(frame.xAxis, pal.axisX, QStringLiteral("XH"));
    axis(frame.yAxis, pal.slot2, QStringLiteral("YV"));
    axis(frame.zAxis, pal.slot1, QStringLiteral("ZN"));
    painter.setPen(QPen(pal.hudBg, 1.5));
    painter.setBrush(pal.hudText);
    painter.drawEllipse(center, 4.0, 4.0);
    painter.restore();
}

void Viewport3D::drawDatumCsysOverlay(QPainter& painter) {
    const auto& pal = hudPalette_;
    if (!datumDisplayVisible_ && !previewCsys_.has_value()) return;
    auto renderCsys = [&](const CoordinateSystem& csys, double halfSz, bool isPreview = false) {
        bool visO = false;
        const QPointF sO = worldToScreen(csys.origin, &visO);
        if (!visO) return;

        // 3 Translucent Selectable Datum Plane Rectangles (XY, YZ, ZX)
        const double plSz = halfSz * 0.62;
        struct PlaneQuad {
            Vec3 uDir;
            Vec3 vDir;
            QColor border;
            QColor fill;
        };
        const auto withAlpha = [](QColor color, int alpha) {
            color.setAlpha(alpha);
            return color;
        };
        const int borderAlpha = isPreview ? 220 : 165;
        const int fillAlpha = isPreview ? 48 : 28;
        const std::array<PlaneQuad, 3> quads{{
            {csys.xAxis, csys.yAxis, withAlpha(pal.axisZ, borderAlpha), withAlpha(pal.axisZ, fillAlpha)},
            {csys.yAxis, csys.zAxis, withAlpha(pal.axisX, borderAlpha), withAlpha(pal.axisX, fillAlpha)},
            {csys.zAxis, csys.xAxis, withAlpha(pal.axisY, borderAlpha), withAlpha(pal.axisY, fillAlpha)},
        }};

        for (const auto& q : quads) {
            QPolygonF poly;
            poly << sO
                 << worldToScreen(csys.origin + q.uDir * plSz)
                 << worldToScreen(csys.origin + q.uDir * plSz + q.vDir * plSz)
                 << worldToScreen(csys.origin + q.vDir * plSz);
            painter.setPen(QPen(q.border, isPreview ? 1.35 : 1.0, isPreview ? Qt::SolidLine : Qt::DashLine));
            painter.setBrush(q.fill);
            painter.drawPolygon(poly);
        }

        // Keep the source axes available when a direction is being chosen.
        if (!pickingDirection() && sketchPlacementPreview_ && (sketchPlacementPreview_->origin - csys.origin).lengthSq() < 1e-8) return;
        if ((wcsDynamicsActive_ || partMoveBodyTag_ != kNullTag) && !isPreview) return;
        if (isPreview && wcsDynamicsActive_) return;
        const QPointF sX = worldToScreen(csys.origin + csys.xAxis * halfSz);
        const QPointF sY = worldToScreen(csys.origin + csys.yAxis * halfSz);
        const QPointF sZ = worldToScreen(csys.origin + csys.zAxis * halfSz);

        const double strokeW = isPreview ? 2.5 : 1.9;
        const double headSz = isPreview ? 7.2 : 6.2;
        drawHudArrow(painter, sO, sX, pal.axisX, strokeW, headSz);
        drawHudArrow(painter, sO, sY, pal.axisY, strokeW, headSz);
        drawHudArrow(painter, sO, sZ, pal.axisZ, strokeW, headSz);

        if (isPreview) {
            painter.setPen(QPen(pal.focusRing, 1.8));
            painter.setBrush(pal.card);
            painter.drawEllipse(sO, 4.0, 4.0);
        }

        painter.setFont(ds::uiFont(isPreview ? 8.2 : 7.5, QFont::DemiBold));
        painter.setPen(pal.axisX); painter.drawText(sX + QPointF(4, 4), QStringLiteral("XC"));
        painter.setPen(pal.axisY); painter.drawText(sY + QPointF(4, 4), QStringLiteral("YC"));
        painter.setPen(pal.axisZ); painter.drawText(sZ + QPointF(4, -4), QStringLiteral("ZC"));
    };

    const double adaptiveAxisLen = datumAxisLength(camDistance_);
    if (datumDisplayVisible_) {
        if (assyDoc_ != nullptr) {
            if (pickingDirection() || !previewCsys_.has_value()) {
                renderCsys(assyDoc_->referenceCsys(), adaptiveAxisLen, false);
            }
        } else if (partDoc_ && !partDoc_->activeDatums().empty()) {
            for (const auto& d : partDoc_->activeDatums()) {
                if (partDoc_ && d.featureTag != kNullTag && !partDoc_->layers().isObjectVisible(d.featureTag)) continue;
                if (d.kind == FeatureKind::DatumCsys) {
                    if (!pickingDirection() && previewCsys_.has_value() &&
                        (previewCsysEditingTag_ == d.featureTag || previewCsysEditingTag_ == kNullTag)) {
                        continue;
                    }
                    renderCsys(d.csys, adaptiveAxisLen, false);
                } else if (d.kind == FeatureKind::DatumPlane) {
                const double s = d.displayHalfSizeMm;
                QPolygonF pl;
                pl << worldToScreen(d.csys.origin - d.csys.xAxis * s - d.csys.yAxis * s)
                   << worldToScreen(d.csys.origin + d.csys.xAxis * s - d.csys.yAxis * s)
                   << worldToScreen(d.csys.origin + d.csys.xAxis * s + d.csys.yAxis * s)
                   << worldToScreen(d.csys.origin - d.csys.xAxis * s + d.csys.yAxis * s);
                painter.setPen(QPen(pal.slot2, 1.3, Qt::DashDotLine));
                QColor fill = pal.slot2;
                fill.setAlpha(35);
                painter.setBrush(fill);
                painter.drawPolygon(pl);
            } else if (d.kind == FeatureKind::DatumAxis) {
                const double s = std::max(25.0, d.displayHalfSizeMm);
                bool v0 = false, v1 = false;
                const QPointF p0 = worldToScreen(d.csys.origin - d.csys.zAxis * s, &v0);
                const QPointF p1 = worldToScreen(d.csys.origin + d.csys.zAxis * s, &v1);
                if (v0 && v1) {
                    painter.setPen(QPen(pal.slot2, 1.6, Qt::DashDotLine));
                    painter.drawLine(p0, p1);
                    drawHudArrow(painter, (p0 + p1) * 0.5, p1, pal.slot2, 1.6, 5.8);
                }
            }
        }
        } else if (!partDoc_ || partDoc_->layers().isLayerVisible(LayerManager::kLayerDatums)) {
            if (pickingDirection() || !previewCsys_.has_value()) {
                renderCsys(CoordinateSystem::worldXY(), adaptiveAxisLen, false);
            }
        }
    }
    if (previewCsys_.has_value()) {
        renderCsys(*previewCsys_, adaptiveAxisLen * 1.15, true);
    }
    if (datumDisplayVisible_ && !hoveredDatumAxis_.isNull() && !capturingImage_)
        drawHudArrow(painter, hoveredDatumAxis_.p1(), hoveredDatumAxis_.p2(), pal.preselect, 3.1, 7.2);
}

void Viewport3D::drawWcsTriadHud(QPainter& painter) {
    const auto& pal = hudPalette_;
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, renderWidth(), renderHeight());
    const QPointF origin(44.0, renderHeight() - 42.0);
    const double len = 28.0;

    auto projDir = [&](const Vec3& axis) -> QPointF {
        return QPointF(origin.x() + axis.dot(cb.right) * len,
                       origin.y() - axis.dot(cb.up) * len);
    };

    const QPointF px = projDir(Vec3{1, 0, 0});
    const QPointF py = projDir(Vec3{0, 1, 0});
    const QPointF pz = projDir(Vec3{0, 0, 1});

    drawHudArrow(painter, origin, px, pal.axisX, 2.0, 5.5);
    drawHudArrow(painter, origin, py, pal.axisY, 2.0, 5.5);
    drawHudArrow(painter, origin, pz, pal.axisZ, 2.0, 5.5);

    painter.setPen(Qt::NoPen);
    painter.setBrush(pal.warning);
    painter.drawEllipse(origin, 2.8, 2.8);

    painter.setFont(ds::uiFont(7.5, QFont::DemiBold));
    painter.setPen(pal.axisX); painter.drawText(px + QPointF(3, 4), QStringLiteral("X"));
    painter.setPen(pal.axisY); painter.drawText(py + QPointF(3, 4), QStringLiteral("Y"));
    painter.setPen(pal.axisZ); painter.drawText(pz + QPointF(3, -3), QStringLiteral("Z"));
}

namespace {

struct CubeFace {
    QString label;
    Vec3 normal, u, v;
};
const std::array<CubeFace, 6> cubeFaces{{
    {QStringLiteral("前"), {0,-1,0}, {1,0,0}, {0,0,1}},
    {QStringLiteral("后"), {0,1,0}, {-1,0,0}, {0,0,1}},
    {QStringLiteral("右"), {1,0,0}, {0,1,0}, {0,0,1}},
    {QStringLiteral("左"), {-1,0,0}, {0,-1,0}, {0,0,1}},
    {QStringLiteral("顶"), {0,0,1}, {1,0,0}, {0,1,0}},
    {QStringLiteral("底"), {0,0,-1}, {1,0,0}, {0,-1,0}}
}};

int cubeBand(double fraction) { return fraction < 0.25 ? -1 : fraction > 0.75 ? 1 : 0; }

Vec3 cubeDirection(const CubeFace& face, int u, int v) {
    return (face.normal + face.u * u + face.v * v).normalized();
}

struct ProjectedCubeFace {
    const CubeFace* face;
    double facing;
    QPolygonF polygon;
};

std::vector<ProjectedCubeFace> projectCube(QPointF center, const CameraBasis& camera) {
    const auto project = [&](Vec3 vertex) {
        return center + QPointF(28 * vertex.dot(camera.right), -28 * vertex.dot(camera.up));
    };
    std::vector<ProjectedCubeFace> faces;
    for (const auto& face : cubeFaces) {
        const double facing = face.normal.dot(-camera.fwd);
        if (facing < 1e-6) continue;
        faces.push_back({&face, facing,
            {project(face.normal - face.u + face.v), project(face.normal + face.u + face.v),
             project(face.normal + face.u - face.v), project(face.normal - face.u - face.v)}});
    }
    return faces;
}

enum class CubeControl { None, Zone, Home, Ccw, Cw, Iso, Tfr };
struct CubeButton {
    CubeControl control;
    QRect rect;
    CadIconId icon;
    QString text, tooltip;
};
std::array<CubeButton, 5> cubeButtons(QPoint c) {
    return {{
        {CubeControl::Home, QRect(c + QPoint(-50,-52), QSize(18,18)), CadIconId::UiHome, {}, QStringLiteral("主页视图 (Home)")},
        {CubeControl::Ccw, QRect(c + QPoint(36,-52), QSize(16,16)), CadIconId::UiRotateCcw, {}, QStringLiteral("逆时针旋转 90°")},
        {CubeControl::Cw, QRect(c + QPoint(55,-52), QSize(16,16)), CadIconId::UiRotateCw, {}, QStringLiteral("顺时针旋转 90°")},
        {CubeControl::Iso, QRect(c + QPoint(-36,49), QSize(34,18)), CadIconId::ViewFit, QStringLiteral("ISO"), QStringLiteral("正等轴测 (End)")},
        {CubeControl::Tfr, QRect(c + QPoint(2,49), QSize(34,18)), CadIconId::ViewFit, QStringLiteral("TFR"), QStringLiteral("正三轴测 (Home)")}
    }};
}

struct CubeHit {
    CubeControl control = CubeControl::None;
    const CubeFace* face = nullptr;
    int du = 0, dv = 0;
    QString tooltip;
};

CubeHit cubeHitAt(QPoint pos, QPoint center, const CameraBasis& camera) {
    if (!QRect(center + QPoint(-52,-54), QSize(125,124)).contains(pos)) return {};
    for (const auto& button : cubeButtons(center)) {
        if (button.rect.contains(pos)) return {button.control, nullptr, 0, 0, button.tooltip};
    }
    for (const auto& projected : projectCube(center, camera)) {
        QTransform inverse;
        if (!projected.polygon.containsPoint(pos, Qt::OddEvenFill) ||
            !QTransform::quadToSquare(projected.polygon, inverse)) continue;
        const QPointF uv = inverse.map(QPointF(pos));
        // Screen rows run downwards. The face's v basis runs towards its top edge.
        return {CubeControl::Zone, projected.face, cubeBand(uv.x()), cubeBand(1 - uv.y()), {}};
    }
    return {};
}

QRectF cubeCell(int du, int dv) {
    constexpr std::array<double, 4> boundaries{0, 25, 75, 100};
    return QRectF(QPointF(boundaries[du+1], boundaries[1-dv]),
                  QPointF(boundaries[du+2], boundaries[2-dv]));
}
} // namespace

Vec3 Viewport3D::viewCubeRegionDirection(const QString& face, double u, double v) {
    for (const auto& f : cubeFaces)
        if (f.label == face) return cubeDirection(f, cubeBand(u), cubeBand(v));
    return {};
}

void Viewport3D::drawViewCubeHud(QPainter& painter) {
    const auto& pal = hudPalette_;
    const auto camera = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, renderWidth(), renderHeight());
    const QPoint center(renderWidth() - 76, 76);
    const CubeHit hover = cubeHoverPos_ && !capturingImage_ ? cubeHitAt(*cubeHoverPos_, center, camera) : CubeHit{};
    const QPolygonF square{{0,0}, {100,0}, {100,100}, {0,100}};
    QFont labelFont = ds::uiFont(ds::type::caption, QFont::DemiBold);
    labelFont.setPixelSize(34);
    painter.save();
    for (const auto& projected : projectCube(center, camera)) {
        QColor fill = pal.card.toHsv();
        fill.setHsv(fill.hsvHue(), fill.hsvSaturation(),
                    qRound(pal.dark ? 48 + 44 * projected.facing : 205 + 46 * projected.facing), 238);
        painter.setPen(QPen(pal.borderStrong, 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(fill);
        painter.drawPolygon(projected.polygon);
        QTransform transform;
        if (!QTransform::quadToQuad(square, projected.polygon, transform)) continue;
        QPainterPath facePath;
        facePath.addPolygon(projected.polygon);
        facePath.closeSubpath();
        painter.save();
        painter.setClipPath(facePath, Qt::IntersectClip);
        painter.setTransform(transform, true);
        if (hover.face == projected.face) {
            QColor highlight = pal.focusRing;
            highlight.setAlpha(110);
            painter.fillRect(cubeCell(hover.du, hover.dv), highlight);
        }
        if (viewCubeLabelVisible(projected.facing)) {
            QColor ink = pal.hudText;
            ink.setAlphaF(std::clamp((projected.facing - 0.30) / 0.15, 0.0, 1.0));
            painter.setPen(ink);
            painter.setFont(labelFont);
            painter.drawText(QRectF(0, 0, 100, 100), Qt::AlignCenter, projected.face->label);
        }
        painter.restore();
    }
    painter.setFont(ds::uiFont(7.5, QFont::DemiBold));
    for (const auto& button : cubeButtons(center)) {
        if (!button.text.isEmpty() || hover.control == button.control) {
            painter.setPen(QPen(pal.hudBorder, 1));
            painter.setBrush(hover.control == button.control ? pal.checked : pal.hudBg);
            painter.drawRoundedRect(button.rect, 8, 8);
        }
        if (button.text.isEmpty()) VectorIcons::icon(button.icon, pal.dark).paint(&painter, button.rect);
        else {
            painter.setPen(pal.accentText);
            painter.drawText(button.rect, Qt::AlignCenter, button.text);
        }
    }
    painter.restore();
}

bool Viewport3D::updateCubeHover(const QPoint& pos) {
    if (pos.x() >= width() - 130 && pos.y() <= 146) {
        const auto camera = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
        if (cubeHitAt(pos, {width() - 76, 76}, camera).control != CubeControl::None) {
            clearHover();
            cubeHoverPos_ = pos;
            update();
            return true;
        }
    }
    if (cubeHoverPos_) {
        cubeHoverPos_.reset();
        update();
    }
    return false;
}

bool Viewport3D::handleViewCubeClick(const QPoint& pos) {
    const auto camera = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const auto hit = cubeHitAt(pos, {width() - 76, 76}, camera);
    switch (hit.control) {
    case CubeControl::Home:
    case CubeControl::Tfr: setTrimetricView(); break;
    case CubeControl::Iso: setIsometricView(); break;
    case CubeControl::Ccw: rollView90(false); break;
    case CubeControl::Cw: rollView90(true); break;
    case CubeControl::Zone: {
        const Vec3 direction = cubeDirection(*hit.face, hit.du, hit.dv);
        setStandardView(-direction, std::abs(direction.z) > 0.95 ? hit.face->v : Vec3{0,0,1});
        break;
    }
    case CubeControl::None: return false;
    }
    emit statusPromptRequested(hit.face ? QStringLiteral("视图方位 · %1").arg(hit.face->label) : hit.tooltip);
    return true;
}

bool Viewport3D::event(QEvent* event) {
    if (event->type() == QEvent::NativeGesture) {
        auto* gesture = static_cast<QNativeGestureEvent*>(event);
        if (gesture->gestureType() == Qt::ZoomNativeGesture) {
            zoomAt(gesture->position().toPoint(), 1.0 / std::max(0.01, 1.0 + gesture->value()));
            event->accept();
            return true;
        }
        if (gesture->gestureType() == Qt::RotateNativeGesture) {
            const Vec3 pivot = resolveOrbitPivotAt(gesture->position().toPoint());
            clearHover();
            applyScreenNormalRoll(-gesture->value() * (kPi / 180.0), pivot);
            armTrackpadRollHud(pivot);
            event->accept();
            return true;
        }
        if (gesture->gestureType() == Qt::SmartZoomNativeGesture) {
            fitViewToScene();
            event->accept();
            return true;
        }
    }
    if (event->type() == QEvent::ToolTip) {
        auto* help = static_cast<QHelpEvent*>(event);
        if (importProgress_.failed && importCardRect_.contains(help->pos())) {
            QToolTip::showText(help->globalPos(), importProgress_.detailError, this);
            return true;
        }
        const auto camera = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
        const auto hit = cubeHitAt(help->pos(), {width() - 76, 76}, camera);
        if (!hit.tooltip.isEmpty()) {
            QToolTip::showText(help->globalPos(), hit.tooltip, this);
            return true;
        }
    }
    return QOpenGLWidget::event(event);
}

void Viewport3D::drawManipulatorOverlay(QPainter& painter) {
    if (!manipulator_.visible || isInSketchTask()) {
        if (onCanvasInput_ && onCanvasInput_->isVisible()) {
            onCanvasInput_->hide();
        }
        return;
    }

    const Vec3 dir = manipulator_.direction.normalized();
    const double minVisual = std::max(12.0, camDistance_ * 0.08);
    const double offsetDist = (std::abs(manipulator_.currentValue) < minVisual)
        ? (manipulator_.currentValue >= 0.0 ? minVisual : -minVisual)
        : manipulator_.currentValue;

    const Vec3 tipWorld = manipulator_.origin + dir * offsetDist;
    bool vis0 = false, vis1 = false;
    const QPointF s0 = worldToScreen(manipulator_.origin, &vis0);
    const QPointF s1 = worldToScreen(tipWorld, &vis1);
    if (!vis0 || !vis1) {
        onCanvasInput_->hide();
        return;
    }

    const auto& pal = hudPalette_;
    QColor glowCol = pal.slot1;
    glowCol.setAlpha(draggingManipulator_ ? 120 : 75);
    painter.setPen(QPen(glowCol, 8.0, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(s0, s1);

    painter.setPen(QPen(pal.slot1, 3.4, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(s0, s1);

    painter.setPen(QPen(pal.warning, 1.4));
    painter.setBrush(pal.slot1Bg);
    painter.drawEllipse(s0, 4.5, 4.5);

    QPointF axis2D = s1 - s0;
    const double len2D = std::hypot(axis2D.x(), axis2D.y());
    const QPointF u = (len2D > 1e-3) ? (axis2D / len2D) : QPointF(0.0, -1.0);
    const QPointF n(-u.y(), u.x());

    QPolygonF cone;
    cone << (s1 + u * 8.0)
         << (s1 - u * 10.0 + n * 6.5)
         << (s1 - u * 10.0 - n * 6.5);
    painter.setPen(QPen(pal.warning, 1.3));
    painter.setBrush(draggingManipulator_ ? pal.warning : pal.slot1);
    painter.drawPolygon(cone);

    if (onCanvasInput_ && !captureSize_.isValid()) {
        const int boxX = std::clamp(qRound(s1.x() + 16.0), 8, std::max(8, renderWidth() - onCanvasInput_->width() - 8));
        const int boxY = std::clamp(qRound(s1.y() - 12.0), 8, std::max(8, renderHeight() - onCanvasInput_->height() - 8));
        onCanvasInput_->move(boxX, boxY);
        if (!onCanvasInput_->hasFocus()) {
            onCanvasInput_->setText(QString::number(manipulator_.currentValue, 'f', 2));
        }
        if (!onCanvasInput_->isVisible()) {
            onCanvasInput_->show();
        }
    }
}

bool Viewport3D::hitTestManipulator(const QPoint& pos) const {
    if (!manipulator_.visible || isInSketchTask()) return false;
    const Vec3 dir = manipulator_.direction.normalized();
    const double minVisual = std::max(12.0, camDistance_ * 0.08);
    const double offsetDist = (std::abs(manipulator_.currentValue) < minVisual)
        ? (manipulator_.currentValue >= 0.0 ? minVisual : -minVisual)
        : manipulator_.currentValue;

    bool vis0 = false, vis1 = false;
    const QPointF s0 = worldToScreen(manipulator_.origin, &vis0);
    const QPointF s1 = worldToScreen(manipulator_.origin + dir * offsetDist, &vis1);
    if (!vis0 || !vis1) return false;

    if (std::hypot(pos.x() - s1.x(), pos.y() - s1.y()) <= 16.0) return true;
    return distancePointToSegment2D(QPointF(pos), s0, s1) <= 9.0;
}

struct Viewport3D::OverlayLayout {
    struct Label {
        const MeasurementOverlay3D* overlay;
        QPointF anchor, offset;
        QString main, sub;
        QColor color;
        bool primary, compact;
        QPointF radialDirection{};
        bool dimension = false;
    };
    std::vector<Label> labels;
    std::vector<QLineF> segments;
    std::vector<QRectF> obstacles, placed;

    void addTip(QPointF p, double radius) {
        obstacles.emplace_back(p.x() - radius, p.y() - radius, 2 * radius, 2 * radius);
    }
};

void Viewport3D::drawMeasurementOverlay(QPainter& painter) {
    if (!capturingImage_) {
        pinLabelHits_.clear();
        liveArrowHits_.clear();
    }
    if (pinnedOverlays_.empty() && !measurementOverlay_.active) return;
    OverlayLayout layout;
    const auto opacity = [&](const MeasurementOverlay3D& ov) {
        return !ov.pinId || ov.pinId == hoveredPinId_ ? 1.0 : 0.80;
    };
    auto render = [&](const MeasurementOverlay3D& ov) {
        painter.save();
        if (ov.schema == 2) drawOverlayPrimitives(painter, ov, opacity(ov), layout);
        else {
            painter.setOpacity(opacity(ov));
            drawLegacyMeasurement(painter, ov, layout);
        }
        painter.restore();
    };
    for (const auto& ov : pinnedOverlays_) render(ov);
    if (measurementOverlay_.active) render(measurementOverlay_);
    // All geometry is now projected. Reserve dimension and live callouts before pins.
    const auto priority = [](const OverlayLayout::Label& l) {
        return l.dimension ? 0 : (l.overlay->pinId ? 3 : 1) + int(!l.primary && l.radialDirection.isNull());
    };
    std::stable_sort(layout.labels.begin(), layout.labels.end(), [&](const auto& a, const auto& b) {
        return priority(a) < priority(b);
    });
    painter.save();
    for (const auto& l : layout.labels) {
        painter.setOpacity(opacity(*l.overlay));
        drawOverlayLabel(painter, *l.overlay, l.anchor, l.offset, l.main, l.sub, l.color, l.primary,
                         l.compact, layout, l.radialDirection);
    }
    painter.restore();
}

void Viewport3D::drawOverlayLabel(QPainter& painter, const MeasurementOverlay3D& ov, QPointF anchor,
                                  QPointF offset, QString main, QString sub, QColor accent, bool primary,
                                  bool compact, OverlayLayout& layout, QPointF radialDirection) {
    auto& placed = layout.placed;
    const auto& pal = hudPalette_;
    if (ov.stale) {
        accent = pal.textDisabled;
        sub += QStringLiteral("（已过期）");
    }
    const auto mainFont = ds::uiFont(primary ? 10 : compact ? 7.5 : 9, QFont::Bold);
    const auto subFont = ds::uiFont(8);
    const auto chipFont = ds::uiFont(7.5, QFont::DemiBold);
    const QFontMetricsF fm(mainFont, painter.device()), fs(subFont, painter.device());
    const double chip = ov.pinId ? QFontMetricsF(chipFont, painter.device()).horizontalAdvance(ov.pinTag) + 12 : 0;
    const QRectF viewport(8, 8, std::max(1, renderWidth() - 16), std::max(1, renderHeight() - 16));
    const double padding = compact ? 5 : 9;
    const double width = std::min({viewport.width(), 420.0, std::max(primary ? 96.0 : compact ? 24.0 : 84.0,
        std::max(fm.horizontalAdvance(main), fs.horizontalAdvance(sub)) + 2 * padding + chip)});
    const double textWidth = std::max(1.0, width - 2 * padding - chip);
    const int flags = Qt::AlignCenter | Qt::TextWordWrap | Qt::TextWrapAnywhere;
    const QRectF measure(0, 0, textWidth, 10000);
    const double mainH = std::max(fm.height(), fm.boundingRect(measure, flags, main).height());
    const double subH = sub.isEmpty() ? 0.0 : std::max(fs.height(), fs.boundingRect(measure, flags, sub).height());
    const double height = std::max(compact ? 17.0 : 26.0, mainH + subH + (compact ? 4 : 8));

    const bool offscreen = !viewport.contains(anchor);
    const QPointF reference(std::clamp(anchor.x(), viewport.left(), viewport.right()),
                            std::clamp(anchor.y(), viewport.top(), viewport.bottom()));
    const double xMax = std::max(viewport.left(), viewport.right() - width);
    const double yMax = std::max(viewport.top(), viewport.bottom() - height);
    const double outsideX = std::abs(reference.x() - anchor.x());
    const double outsideY = std::abs(reference.y() - anchor.y());
    auto clampRect = [&](QRectF r) {
        r.moveLeft(std::clamp(r.left(), viewport.left(), xMax));
        r.moveTop(std::clamp(r.top(), viewport.top(), yMax));
        if (offscreen && outsideX > outsideY) r.moveLeft(anchor.x() < reference.x() ? viewport.left() : xMax);
        else if (offscreen) r.moveTop(anchor.y() < reference.y() ? viewport.top() : yMax);
        return r;
    };
    QRectF best;
    double leastOverlap = std::numeric_limits<double>::infinity();
    // Attach at the intersection with the centerline, including along an arc's bisector.
    auto leaderEnd = [&](const QRectF& r) {
        const QPointF delta = anchor - r.center();
        const double extent = 2 * std::max(std::abs(delta.x()) / width, std::abs(delta.y()) / height);
        return r.center() + delta / std::max(1., extent);
    };
    auto consider = [&](QRectF r, bool mustFit) {
        if (mustFit && !offscreen && !viewport.contains(r)) return false;
        r = clampRect(r);
        double score = 0;
        const auto end = leaderEnd(r);
        for (const auto& prior : placed) {
            const auto overlap = r.intersected(prior.adjusted(-4, -4, 4, 4));
            if (!overlap.isEmpty()) score += 10000 + overlap.width() * overlap.height();
            if (segmentIntersectsRect2D(anchor, end, prior)) score += 1400;
        }
        const auto padded = r.adjusted(-3, -3, 3, 3);
        for (const auto& obstacle : layout.obstacles) {
            if (padded.intersects(obstacle)) score += 1200;
            if (!obstacle.contains(anchor) && segmentIntersectsRect2D(anchor, end, obstacle)) score += 300;
        }
        for (const auto& line : layout.segments)
            if (segmentIntersectsRect2D(line.p1(), line.p2(), padded)) score += 600;
        if (score < leastOverlap) { best = r; leastOverlap = score; }
        return score == 0;
    };
    auto candidate = [&](QPointF delta) {
        QRectF r(0, 0, width, height);
        r.moveCenter(reference + delta);
        return r;
    };
    auto outward = [&](QPointF direction, double gap) {
        const double extent = (width * std::abs(direction.x()) + height * std::abs(direction.y())) / 2;
        return candidate(direction * (extent + gap));
    };
    if (!radialDirection.isNull()) {
        for (double gap : {24., 38., 64., 90.})
            if (consider(outward(radialDirection, gap), true)) break;
    } else consider(candidate(offset), true);
    constexpr double diagonal = .7071067811865475;
    const std::array<QPointF, 8> directions{{{0,-1}, {0,1}, {1,0}, {-1,0}, {diagonal,-diagonal},
        {-diagonal,-diagonal}, {diagonal,diagonal}, {-diagonal,diagonal}}};
    for (double gap : {16., 38., 66., 94.}) {
        if (leastOverlap == 0) break;
        for (const auto& direction : directions)
            if (consider(outward(direction, gap), true)) break;
    }
    if (leastOverlap > 0) {
        consider(candidate(offset), false);
        // Closely spaced pins can exhaust the radial candidates. Try the free spans beside
        // occupied rectangles, retaining the least-overlap result if the viewport is full.
        std::vector<double> rows{best.top(), viewport.top()};
        for (const auto& r : placed) { rows.push_back(r.bottom() + 4); rows.push_back(r.top() - height - 4); }
        for (double y : rows) {
            if (leastOverlap == 0) break;
            if (consider({reference.x() - width / 2, y, width, height}, false)) break;
            for (const auto& r : placed) {
                if (consider({r.right() + 4, y, width, height}, false)) break;
            }
            if (leastOverlap > 0) consider({viewport.left(), y, width, height}, false);
        }
    }
    const auto rect = best;
    placed.push_back(rect);
    if (ov.pinId && !capturingImage_) pinLabelHits_.push_back({rect, ov.pinId, main});

    const QPointF side = leaderEnd(rect);
    if (offscreen) {
        const QLineF leader(side, anchor);
        if (leader.length() > 0) drawArrowHead(painter, side, side + (anchor - side) * (10 / leader.length()), accent, 10);
    } else if (!rect.contains(anchor)) {
        const bool legacyArrow = ov.schema != 2 && !ov.isDualEntity;
        painter.setPen(QPen(accent, legacyArrow ? 2.1 : 1.2, ov.stale ? Qt::DashLine : legacyArrow ? Qt::SolidLine : Qt::DotLine));
        painter.drawLine(anchor, side);
        if (legacyArrow) drawArrowHead(painter, side, anchor, accent, 7);
        layout.segments.emplace_back(anchor, side);
    }
    const double radius = compact ? 5 : 8;
    painter.setPen(Qt::NoPen);
    painter.setBrush(pal.hudShadow);
    painter.drawRoundedRect(rect.translated(0, 2), radius, radius);
    if (ov.pinId && ov.pinId == hoveredPinId_) {
        painter.setPen(QPen(accent, 1));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(rect.adjusted(-1.5, -1.5, 1.5, 1.5), radius + 1, radius + 1);
    }
    painter.setPen(QPen(accent, compact ? 1.0 : 1.8, ov.stale ? Qt::DashLine : Qt::SolidLine));
    painter.setBrush(pal.hudBg);
    painter.drawRoundedRect(rect, radius, radius);
    if (ov.pinId) {
        const QRectF pill(rect.left() + padding, rect.center().y() - 8, chip - 4, 16);
        painter.setPen(Qt::NoPen);
        painter.setBrush(ov.stale ? pal.textDisabled : pal.accent);
        painter.drawRoundedRect(pill, 8, 8);
        painter.setFont(chipFont);
        painter.setPen(ov.stale ? pal.textPrimary : pal.textOnAccent);
        painter.drawText(pill, Qt::AlignCenter, ov.pinTag);
    }
    QRectF row(rect.left() + padding + chip, rect.center().y() - (mainH + subH) / 2, textWidth, mainH);
    painter.setFont(mainFont);
    painter.setPen(ov.stale ? pal.textDisabled : compact ? accent : pal.hudText);
    painter.drawText(row, flags, main);
    if (!sub.isEmpty()) {
        row.moveTop(row.bottom());
        row.setHeight(subH);
        painter.setFont(subFont);
        painter.setPen(ov.stale ? pal.textDisabled : pal.info);
        painter.drawText(row, flags, sub);
    }
}

void Viewport3D::drawOverlayPrimitives(QPainter& painter, const MeasurementOverlay3D& ov, double alphaScale,
                                       OverlayLayout& layout) {
    const auto& pal = hudPalette_;
    const auto camera = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, renderWidth(), renderHeight());
    const std::array<QColor, 9> colors{{pal.slot1, pal.slot2, pal.axisZ, pal.axisX,
        pal.axisY, pal.axisZ, pal.hudText, pal.hudTextDim, pal.success}};
    auto color = [&](OverlayColor role) { return ov.stale ? pal.textDisabled : colors[std::size_t(role)]; };
    auto pen = [&](QColor c, double width, Qt::PenStyle style = Qt::SolidLine) {
        return QPen(c, width, ov.stale ? Qt::DashLine : style, Qt::RoundCap, Qt::RoundJoin);
    };
    auto worldPerPixel = [&](const Vec3& p) {
        const double halfHeight = orthographic_ ? camera.orthoHalfH :
            std::max(0.05, (p - camera.eye).dot(camera.fwd)) * camera.tanHalfFov;
        return 2 * halfHeight / std::max(1, renderHeight());
    };
    auto visible = [&](const Vec3& p) { return orthographic_ || (p - camera.eye).dot(camera.fwd) > 0.05; };
    auto line = [&](QPointF a, QPointF b, QColor c, double width, Qt::PenStyle style, bool headA, bool headB) {
        layout.segments.emplace_back(a, b);
        if (headA) layout.addTip(a, 7);
        if (headB) layout.addTip(b, 7);
        painter.setPen(pen(c, width, style));
        painter.drawLine(a, b);
        if (headA) drawArrowHead(painter, b, a, c, 7);
        if (headB) drawArrowHead(painter, a, b, c, 7);
    };
    auto polygon = [&](const std::array<Vec3, 4>& points, QColor c, double opacity) {
        QPolygonF poly;
        for (const auto& p : points) {
            if (!visible(p)) return;
            poly << worldToScreen(p);
        }
        painter.setPen(pen(c, 1));
        c.setAlphaF(std::clamp(opacity, 0.0, 1.0));
        painter.setBrush(c);
        painter.drawPolygon(poly);
        for (int i = 0; i < poly.size(); ++i) layout.segments.emplace_back(poly[i], poly[(i + 1) % poly.size()]);
    };
    painter.setOpacity(alphaScale);
    for (const auto& quad : ov.quads) {
        const auto half = quad.halfPx * worldPerPixel(quad.center);
        const auto u = quad.u.normalized() * half, v = quad.v.normalized() * half;
        polygon({quad.center-u-v, quad.center+u-v, quad.center+u+v, quad.center-u+v}, color(quad.color), quad.fillAlpha);
    }

    for (const auto& box : ov.boxes) {
        Vec3 center;
        for (const auto& p : box.corner) center = center + p / 8;
        // Identify min/max along each supplied box axis, independent of the producer's corner winding.
        std::array<Vec3, 8> corners;
        const bool hasAxes = box.axis[0].lengthSq() && box.axis[1].lengthSq() && box.axis[2].lengthSq();
        unsigned assigned = 0;
        for (int i = 0; i < 8; ++i) {
            const auto d = box.corner[i] - center;
            const int key = hasAxes ? int(d.dot(box.axis[0]) > 0) | (int(d.dot(box.axis[1]) > 0) << 1) |
                                      (int(d.dot(box.axis[2]) > 0) << 2) : i;
            corners[key] = box.corner[i];
            assigned |= 1u << key;
        }
        if (assigned != 0xff) std::copy_n(box.corner, 8, corners.begin());
        const std::array<OverlayColor, 3> roles{OverlayColor::AxisX, OverlayColor::AxisY, OverlayColor::AxisZ};
        for (int axis = 0; axis < 3; ++axis) {
            const int bit = 1 << axis;
            for (int i = 0; i < 8; ++i) {
                if ((i & bit) || !visible(corners[i]) || !visible(corners[i | bit])) continue;
                line(worldToScreen(corners[i]), worldToScreen(corners[i | bit]), color(box.color), 1.2, Qt::DashLine, false, false);
            }
            if (!box.dims || !visible(corners[0]) || !visible(corners[bit])) continue;
            const auto a = worldToScreen(corners[0]), b = worldToScreen(corners[bit]);
            const auto mid = (a + b) / 2;
            const auto length = QLineF(a, b).length();
            QPointF n(0, -1);
            if (length > 0.001) n = QPointF(a.y() - b.y(), b.x() - a.x()) / length;
            if (QPointF::dotProduct(mid - worldToScreen(center), n) < 0) n = -n;
            const auto c = color(roles[axis]);
            if (length >= 24) {
                line(a + n * 14, b + n * 14, c, 1.4, Qt::SolidLine, true, true);
                line(a + n * 11, a + n * 17, c, 1, Qt::SolidLine, false, false);
                line(b + n * 11, b + n * 17, c, 1, Qt::SolidLine, false, false);
            }
            layout.labels.push_back({&ov, mid + n * 14, {}, QStringLiteral("%1 %2").arg(QChar("LWH"[axis])).arg(box.len[axis], 0, 'f', 2),
                                     {}, c, false, true, n, true});
        }
    }
    struct ArcPath { QPainterPath stroke; QColor color; Qt::PenStyle style; };
    std::vector<ArcPath> arcs;
    for (const auto& arc : ov.arcs) {
        if (!visible(arc.center)) continue;
        const double radius = arc.radiusPx * worldPerPixel(arc.center);
        QPainterPath stroke;
        for (int i = 0; i <= 48; ++i) {
            const double angle = arc.sweepRad * i / 48;
            const auto p = arc.center + (arc.e1 * std::cos(angle) + arc.e2 * std::sin(angle)) * radius;
            if (!visible(p)) { stroke = {}; break; }
            if (i == 0) stroke.moveTo(worldToScreen(p));
            else stroke.lineTo(worldToScreen(p));
        }
        if (stroke.isEmpty()) continue;
        for (int i = 1; i < stroke.elementCount(); ++i)
            layout.segments.emplace_back(stroke.elementAt(i-1), stroke.elementAt(i));
        if (arc.fillSector) {
            auto sector = stroke;
            sector.lineTo(worldToScreen(arc.center));
            sector.closeSubpath();
            layout.obstacles.push_back(sector.boundingRect());
            auto fill = color(arc.color);
            fill.setAlphaF(0.35f);
            painter.fillPath(sector, fill);
        }
        arcs.push_back({std::move(stroke), color(arc.color), arc.style});
    }
    for (const auto& seg : ov.segs) {
        const Vec3 end = seg.lengthPx ? seg.a + (seg.b-seg.a).normalized() * (seg.lengthPx * worldPerPixel(seg.a)) : seg.b;
        if (!visible(seg.a) || !visible(end)) continue;
        const auto a = worldToScreen(seg.a), b = worldToScreen(end);
        if (seg.halo) {
            painter.setPen(pen(ov.stale ? pal.textDisabled : pal.hudShadow, seg.widthPx + 2.4, seg.style));
            painter.drawLine(a, b);
        }
        line(a, b, color(seg.color), seg.widthPx, seg.style, seg.arrowA, seg.arrowB);
    }
    for (const auto& arc : arcs) {
        painter.setBrush(Qt::NoBrush);
        painter.setPen(pen(arc.color, 1.6, arc.style));
        painter.drawPath(arc.stroke);
    }
    for (const auto& arrow : ov.arrows) {
        const auto tip = arrow.origin + arrow.dir.normalized() * (arrow.lengthPx * worldPerPixel(arrow.origin));
        if (!visible(arrow.origin) || !visible(tip) || arrow.dir.lengthSq() < 1e-12) continue;
        const auto a = worldToScreen(arrow.origin), b = worldToScreen(tip);
        const auto c = color(arrow.color);
        line(a, b, c, 2.4, Qt::SolidLine, false, true);
        if (!arrow.tag.isEmpty()) {
            painter.setFont(ds::uiFont(8, QFont::DemiBold));
            const QPointF baseline = b + QPointF(5, -5);
            const QFontMetricsF metrics(painter.font(), painter.device());
            const QRectF tag = metrics.tightBoundingRect(arrow.tag).translated(baseline).adjusted(-2, -2, 2, 2);
            layout.obstacles.push_back(tag);
            painter.setPen(Qt::NoPen);
            painter.setBrush(pal.hudBg);
            painter.drawRoundedRect(tag, 3, 3);
            painter.setPen(c);
            painter.drawText(baseline, arrow.tag);
        }
        if (!ov.pinId && !capturingImage_ && !arrow.vcKey.isEmpty()) liveArrowHits_.emplace_back(QLineF(a,b), arrow.vcKey);
    }
    for (const auto& marker : ov.markers) {
        if (!visible(marker.p)) continue;
        const auto p = worldToScreen(marker.p);
        const auto c = color(marker.color);
        const auto size = double(marker.sizePx), r = size * 0.5;
        layout.addTip(p, marker.shape == MarkerShape::Target ? size * .8 : r + 2);
        auto screenLeg = [&](Vec3 axis, double px) {
            const auto d = worldToScreen(marker.p + axis.normalized() * (px * worldPerPixel(marker.p))) - p;
            const double length = std::hypot(d.x(), d.y());
            return length < 1e-5 ? QPointF{} : d * (px / length);
        };
        auto cross = [&](double half) {
            painter.drawLine(p - QPointF(half, 0), p + QPointF(half, 0));
            painter.drawLine(p - QPointF(0, half), p + QPointF(0, half));
        };
        painter.setPen(pen(c, 1.6));
        painter.setBrush(Qt::NoBrush);
        switch (marker.shape) {
        case MarkerShape::Dot:
            painter.setPen(pen(ov.stale ? c : pal.textOnAccent, 1.6));
            painter.setBrush(c);
            painter.drawEllipse(p, r, r);
            break;
        case MarkerShape::Ring:
            painter.drawEllipse(p, r, r);
            break;
        case MarkerShape::Cross:
            cross(r);
            break;
        case MarkerShape::Target:
            painter.drawEllipse(p, r, r);
            cross(size * 0.8);
            painter.setBrush(c);
            painter.drawEllipse(p, 2.5, 2.5);
            break;
        case MarkerShape::CenterCross:
            painter.drawEllipse(p, r, r);
            cross(r + 2.2);
            break;
        case MarkerShape::RightAngle: {
            const auto a = screenLeg(marker.aux1, size), b = screenLeg(marker.aux2, size);
            painter.setPen(pen(c, 1.2));
            painter.drawPolyline(QPolygonF{p + a, p + a + b, p + b});
            layout.segments.emplace_back(p + a, p + a + b);
            layout.segments.emplace_back(p + a + b, p + b);
            break;
        }
        case MarkerShape::PlaneGlyph: {
            const auto n = marker.aux1.normalized();
            const auto u = n.cross(std::abs(n.dot(camera.up)) < .9 ? camera.up : camera.right).normalized();
            const auto v = n.cross(u).normalized();
            const auto half = size * worldPerPixel(marker.p);
            polygon({marker.p+u*half, marker.p+v*half, marker.p-u*half, marker.p-v*half}, c, .14);
            break;
        }
        case MarkerShape::Cog: {
            std::array<Vec3, 3> axes{{{1,0,0}, {0,1,0}, {0,0,1}}};
            if (!ov.boxes.empty() && ov.boxes.front().axis[0].lengthSq())
                std::copy_n(ov.boxes.front().axis, 3, axes.begin());
            if (marker.aux1.lengthSq() && marker.aux2.lengthSq())
                axes = {marker.aux1, marker.aux2, marker.aux1.cross(marker.aux2)};
            std::array<QPointF, 3> tips;
            painter.setPen(pen(QColor(24, 23, 20, 155), 3.6));
            for (int i = 0; i < 3; ++i) {
                tips[i] = p + screenLeg(axes[i], 22);
                painter.drawLine(p, tips[i]);
            }
            painter.drawEllipse(p, r, r);
            for (int i = 0; i < 3; ++i) {
                const auto tip = tips[i];
                const auto axisColor = color(OverlayColor(int(OverlayColor::AxisX) + i));
                line(p, tip, axisColor, 2.2, Qt::SolidLine, false, false);
                painter.setBrush(axisColor);
                painter.drawEllipse(tip, 1.5, 1.5);
            }
            const QRectF disk(p.x() - r, p.y() - r, size, size);
            const auto ink = ov.stale ? c : pal.hudText;
            painter.setPen(Qt::NoPen);
            for (int q = 0; q < 4; ++q) {
                painter.setBrush(q % 2 ? pal.hudBg : ink);
                painter.drawPie(disk, q * 90 * 16, 90 * 16);
            }
            painter.setPen(pen(ink, 1.4));
            painter.setBrush(Qt::NoBrush);
            painter.drawEllipse(disk);
            break;
        }
        }
    }
    for (const auto& label : ov.labels) {
        QPointF anchor = worldToScreen(label.anchor), direction;
        if (label.radialAnchorPx > 0) {
            const Vec3 tip = label.anchor + label.radialDirection * (label.radialAnchorPx * worldPerPixel(label.anchor));
            const auto projected = worldToScreen(tip);
            const double length = QLineF(anchor, projected).length();
            if (length > .01) direction = (projected - anchor) / length;
            anchor = projected;
        }
        layout.labels.push_back({&ov, anchor, label.preferredOffsetPx, label.main, label.sub,
                                 color(label.accent), label.primary, !label.primary && label.sub.isEmpty(), direction});
    }
}

void Viewport3D::drawLegacyMeasurement(QPainter& painter, const MeasurementOverlay3D& ov, OverlayLayout& layout) {

    auto pal = hudPalette_;
    if (ov.stale) pal.slot1 = pal.slot2 = pal.textOnAccent = pal.textDisabled;
    const auto style = [&](Qt::PenStyle normal) { return ov.stale ? Qt::DashLine : normal; };
    auto arrow = [&](QPointF from, QPointF to, QColor color, double width, double head) {
        layout.segments.emplace_back(from, to);
        layout.addTip(to, head);
        if (ov.stale) {
            painter.setPen(QPen(pal.textDisabled, width, Qt::DashLine));
            painter.drawLine(from, to);
            drawArrowHead(painter, from, to, pal.textDisabled, head);
        } else drawHudArrow(painter, from, to, color, width, head);
    };

    auto drawCalloutPill = [&](QPointF origin, const QPointF& anchor, const QString& mainTxt, const QString& subTxt, const QColor& accentCol) {
        const QString primary = mainTxt.isEmpty()
            ? QStringLiteral("%1 mm").arg(ov.primaryValueMm, 0, 'f', 3)
            : mainTxt;

        layout.labels.push_back({&ov, origin, anchor - origin, primary, subTxt, accentCol, false, false});
    };

    if (!ov.isDualEntity) {
        bool visA = false;
        const QPointF sA = worldToScreen(ov.pointA, &visA);
        if (!visA) return;

        const QPointF badgeCenter(
            std::clamp(sA.x() + 72.0, 60.0, std::max(60.0, renderWidth() - 90.0)),
            std::clamp(sA.y() - 48.0, 36.0, std::max(36.0, renderHeight() - 48.0)));

        layout.addTip(sA, 7);
        painter.setPen(QPen(pal.textOnAccent, 1.6, style(Qt::SolidLine)));
        painter.setBrush(pal.slot1);
        painter.drawEllipse(sA, 5.0, 5.0);

        drawCalloutPill(sA, badgeCenter, ov.badgeText, ov.subBadgeText, pal.slot1);
        return;
    }

    // Dual-Entity Measurement Overlay
    bool visA = false, visB = false;
    const QPointF sA = worldToScreen(ov.pointA, &visA);
    const QPointF sB = worldToScreen(ov.pointB, &visB);
    if (!visA && !visB) return;

    // 1. Optional Orthogonal ΔX (Red), ΔY (Green), ΔZ (Rosewood) Component Legs
    if (ov.showDeltaXYZ) {
        const Vec3& pA = ov.pointA;
        const Vec3& pB = ov.pointB;
        const Vec3 pX{pB.x, pA.y, pA.z};
        const Vec3 pXY{pB.x, pB.y, pA.z};

        auto drawDeltaLeg = [&](const Vec3& fromW, const Vec3& toW, double deltaMm, const QString& axisName, QColor col) {
            if (ov.stale) col = pal.textDisabled;
            if (std::abs(deltaMm) < 1e-3) return;
            bool vf = false, vt = false;
            const QPointF sf = worldToScreen(fromW, &vf);
            const QPointF st = worldToScreen(toW, &vt);
            if (!vf || !vt) return;

            painter.setPen(QPen(col, 1.7, Qt::DashLine, Qt::RoundCap));
            painter.drawLine(sf, st);
            layout.segments.emplace_back(sf, st);

            if (std::hypot(st.x() - sf.x(), st.y() - sf.y()) > 26.0) {
                const QString lbl = QStringLiteral("Δ%1 %2").arg(axisName).arg(std::abs(deltaMm), 0, 'f', 2);
                layout.labels.push_back({&ov, (sf + st) * .5, {}, lbl, {}, col, false, true});
            }
        };

        drawDeltaLeg(pA,  pX,  pB.x - pA.x, QStringLiteral("X"), pal.axisX);
        drawDeltaLeg(pX,  pXY, pB.y - pA.y, QStringLiteral("Y"), pal.axisY);
        drawDeltaLeg(pXY, pB,  pB.z - pA.z, QStringLiteral("Z"), pal.axisZ);
    }

    // 2. Optional Hole / Cylinder Center-to-Center Bamboo Axis Line (centerA <-> centerB)
    if (ov.hasCenterAxis) {
        bool vCA = false, vCB = false;
        const QPointF sCA = worldToScreen(ov.centerA, &vCA);
        const QPointF sCB = worldToScreen(ov.centerB, &vCB);
        if (vCA && vCB) {
            const QColor axisLineColor = pal.slot2;
            painter.setPen(QPen(axisLineColor, 1.3, style(Qt::DashDotLine)));
            painter.drawLine(sA, sCA);
            painter.drawLine(sB, sCB);
            layout.segments.emplace_back(sA, sCA);
            layout.segments.emplace_back(sB, sCB);
            layout.segments.emplace_back(sCA, sCB);

            const QPointF midC = (sCA + sCB) * 0.5;
            if (std::hypot(sCB.x() - sCA.x(), sCB.y() - sCA.y()) > 16.0) {
                arrow(midC, sCA, axisLineColor, 2.0, 6.2);
                arrow(midC, sCB, axisLineColor, 2.0, 6.2);
            } else {
                painter.setPen(QPen(axisLineColor, 2.0, style(Qt::SolidLine)));
                painter.drawLine(sCA, sCB);
            }

            for (const QPointF& sc : {sCA, sCB}) {
                layout.addTip(sc, 7);
                painter.setPen(QPen(axisLineColor, 1.6, style(Qt::SolidLine)));
                painter.setBrush(Qt::NoBrush);
                painter.drawEllipse(sc, 4.8, 4.8);
                painter.drawLine(QPointF(sc.x() - 7.0, sc.y()), QPointF(sc.x() + 7.0, sc.y()));
                painter.drawLine(QPointF(sc.x(), sc.y() - 7.0), QPointF(sc.x(), sc.y() + 7.0));
            }
        }
    }

    // 3. Primary Dimension Line pointA <-> pointB with Filled Arrowheads & Slot-Colored Endpoint Dots
    const QPointF midAB = (sA + sB) * 0.5;
    layout.segments.emplace_back(sA, sB);
    layout.addTip(sA, 5);
    layout.addTip(sB, 5);
    const double segPx = std::hypot(sB.x() - sA.x(), sB.y() - sA.y());
    painter.setPen(QPen(ov.stale ? pal.textDisabled : pal.hudShadow, 4.4, style(Qt::SolidLine), Qt::RoundCap));
    painter.drawLine(sA, sB);

    if (segPx > 18.0) {
        arrow(midAB, sA, pal.slot1, 2.3, 6.8);
        arrow(midAB, sB, pal.slot1, 2.3, 6.8);
    } else {
        painter.setPen(QPen(pal.slot1, 2.3, style(Qt::SolidLine), Qt::RoundCap));
        painter.drawLine(sA, sB);
    }

    painter.setPen(QPen(pal.textOnAccent, 1.6, style(Qt::SolidLine)));
    painter.setBrush(pal.slot1);
    painter.drawEllipse(sA, 5.0, 5.0);

    painter.setPen(QPen(pal.textOnAccent, 1.6, style(Qt::SolidLine)));
    painter.setBrush(pal.slot2);
    painter.drawEllipse(sB, 5.0, 5.0);

    // 4. Rounded Pill Callout Badge at Midpoint
    QPointF perp(0.0, -28.0);
    if (segPx > 8.0) {
        const QPointF dir = (sB - sA) / segPx;
        QPointF n(-dir.y(), dir.x());
        if (n.y() > 0.0) n = -n;
        perp = n * 28.0;
    }
    const QPointF pillPos = midAB + perp;
    drawCalloutPill(midAB, pillPos, ov.badgeText, ov.subBadgeText, pal.slot1);
}

void Viewport3D::drawMeasurementAndImportControls(QPainter& painter) {
    QRectF pinPill;
    pinClearRect_ = {};
    if (!pinnedOverlays_.empty()) {
        int bottom = height() - 12;
        if (selectionChip_->isVisible()) bottom = std::min(bottom, selectionChip_->y() - 8);
        const QRectF corner(width() - 168, bottom - 24, 156, 24);
        if (hudToolbar_->isVisible() && corner.intersects(hudToolbar_->geometry()))
            bottom = hudToolbar_->y() - 8;
        pinPill = ds::drawHudPill(painter, {double(width() - 12), double(bottom)}, Qt::AlignRight | Qt::AlignBottom,
            QStringLiteral("📌 %1 组标注  ✕").arg(pinnedOverlays_.size()), hudPalette_, ds::Tone::Accent);
        pinClearRect_ = QRectF(pinPill.right() - 30, pinPill.top(), 30, pinPill.height());
    }
    drawImportProgressCard(painter, pinPill);
    if (width() >= 480 && height() >= 320) drawBrandWatermark(painter, pinPill);
}

void Viewport3D::drawImportProgressCard(QPainter& painter, const QRectF& pinPill) {
    if (!importProgress_.visible) return;
    const auto& state = importProgress_;
    if (!state.failed && (state.finished ? suppressImportCompletion_ : importElapsed_.elapsed() < 400)) return;

    const auto& pal = hudPalette_;
    const auto tone = state.failed ? pal.error : state.finished ? pal.success : pal.focusRing;
    const double w = std::clamp(width() - 16.0, 1.0, 380.0);
    QRectF card((width() - w) / 2, std::max(0, height() - 96), w, 72);
    auto avoid = [&](const QRectF& hud) {
        if (!hud.isEmpty() && card.intersects(hud.adjusted(0, -8, 0, 8)))
            card.moveBottom(std::max(card.height(), hud.top() - 8));
    };
    if (selectionChip_->isVisible()) avoid(selectionChip_->geometry());
    avoid(pinPill);
    if (hudToolbar_->isVisible()) avoid(hudToolbar_->geometry());
    importCardRect_ = card;
    importDetailsRect_ = {};
    if (importCard_->geometry() != card.toAlignedRect()) importCard_->setGeometry(card.toAlignedRect());
    if (importCard_->isHidden()) importCard_->show();
    painter.save();
    if (importFinishedElapsed_.isValid()) {
        const auto t = (importFinishedElapsed_.elapsed() - 1200) / 160.0;
        painter.setOpacity(1.0 - std::clamp(t, 0.0, 1.0));
    }
    ds::drawHudPanel(painter, card, pal);
    const QRectF content = card.adjusted(12, 6, -12, -6);
    const QRectF icon(content.left(), content.top() + 3, 16, 16);
    painter.setPen(QPen(tone, 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.setBrush(Qt::NoBrush);
    const auto center = icon.center();
    if (state.failed) {
        painter.drawEllipse(icon.adjusted(1, 1, -1, -1));
        painter.drawLine(center - QPointF(0, 3.5), center + QPointF(0, 1));
        painter.drawPoint(center + QPointF(0, 4));
    } else if (state.finished) {
        painter.drawPolyline(QPolygonF{center + QPointF(-6, 0), center + QPointF(-2, 4), center + QPointF(6, -5)});
    } else {
        painter.drawLine(center - QPointF(0, 6), center + QPointF(0, 2));
        painter.drawPolyline(QPolygonF{center + QPointF(-4, -1), center + QPointF(0, 3), center + QPointF(4, -1)});
        painter.drawLine(center + QPointF(-6, 6), center + QPointF(6, 6));
    }
    const auto actionFont = ds::uiFont(8.5, QFont::DemiBold);
    painter.setFont(actionFont);
    auto button = [&](double right, const QString& text, bool enabled) {
        const auto bw = QFontMetricsF(actionFont).horizontalAdvance(text) + 12;
        QRectF rect(right - bw, content.top(), bw, 22);
        painter.setPen(enabled ? pal.accentText : pal.textDisabled);
        painter.drawText(rect, Qt::AlignCenter, text);
        return rect;
    };
    importActionRect_ = button(content.right(), state.finished || state.failed ? QStringLiteral("关闭") : QStringLiteral("取消"), !state.canceling);
    auto titleRight = importActionRect_.left() - 4;
    if (state.failed) {
        importDetailsRect_ = button(titleRight, QStringLiteral("详情"), true);
        titleRight = importDetailsRect_.left() - 4;
    }
    const auto titleFont = ds::uiFont(9, QFont::DemiBold);
    painter.setFont(titleFont);
    painter.setPen(pal.hudText);
    const QRectF title(icon.right() + 6, content.top(), std::max(0.0, titleRight - icon.right() - 6), 22);
    painter.drawText(title, Qt::AlignLeft | Qt::AlignVCenter,
        QFontMetricsF(titleFont).elidedText(state.titleText, Qt::ElideMiddle, title.width()));

    painter.setFont(ds::numericFont(8.5));
    painter.setPen(pal.textSecondary);
    const QRectF percent(content.right() - 40, content.top() + 23, 40, 18);
    painter.drawText(percent, Qt::AlignRight | Qt::AlignVCenter, QStringLiteral("%1%").arg(state.percent));
    const QRectF stage(content.left(), percent.top(), std::max(0.0, percent.left() - content.left() - 6), 18);
    const auto stageFont = ds::uiFont(8.5);
    painter.setFont(stageFont);
    QString stageText = state.canceling ? QStringLiteral("正在取消…") : state.stageText;
    if (state.failed && !state.detailError.isEmpty()) stageText = state.detailError.section(QChar('\n'), 0, 0);
    painter.drawText(stage, Qt::AlignLeft | Qt::AlignVCenter, QFontMetricsF(stageFont).elidedText(stageText, Qt::ElideRight, stage.width()));

    painter.setFont(ds::uiFont(8));
    const auto eta = importElapsed_.elapsed() >= 2000 ? state.etaText : QString{};
    const double etaW = eta.isEmpty() ? 0 : std::min(content.width() / 2, QFontMetricsF(painter.font()).horizontalAdvance(eta) + 8);
    const QRectF etaRect(content.right() - etaW, content.top() + 43, etaW, 16);
    painter.drawText(etaRect, Qt::AlignRight | Qt::AlignVCenter, eta);
    const QRectF track(content.left(), etaRect.center().y() - 2, std::max(0.0, content.width() - etaW), 4);
    painter.setPen(Qt::NoPen);
    painter.setBrush(pal.divider);
    painter.drawRoundedRect(track, 2, 2);
    painter.setBrush(tone);
    painter.drawRoundedRect(QRectF(track.left(), track.top(), track.width() * state.percent / 100, 4.0), 2, 2);
    painter.restore();
}

void Viewport3D::drawBoxSelectionOverlay(QPainter& painter) {
    const auto& pal = hudPalette_;
    if (!boxSelecting_) return;
    if (std::abs(boxCurrentPos_.x() - pressMousePos_.x()) <= 4 &&
        std::abs(boxCurrentPos_.y() - pressMousePos_.y()) <= 4) {
        return;
    }

    const QRectF rect = QRectF(pressMousePos_, boxCurrentPos_).normalized();
    const bool insideWindow = (boxCurrentPos_.x() >= pressMousePos_.x());

    const QColor border = insideWindow ? pal.focusRing : pal.slot2;
    QColor fill = border;
    fill.setAlpha(38);
    painter.setPen(QPen(border, 1.8, insideWindow ? Qt::SolidLine : Qt::DashLine));
    painter.setBrush(fill);
    painter.drawRect(rect);

    if (rect.width() > 86.0 && rect.height() > 32.0) {
        QFont f = badgeFont();
        f.setBold(true);
        painter.setFont(f);
        painter.setPen(insideWindow ? pal.info : pal.success);
        painter.drawText(
            rect.adjusted(6.0, 4.0, -6.0, -4.0),
            Qt::AlignBottom | Qt::AlignRight,
            insideWindow ? QStringLiteral("窗口全包含") : QStringLiteral("相交框选"));
    }
}

void Viewport3D::drawExplosionTracesAndTriad(QPainter& painter) {
    const auto& pal = hudPalette_;
    if (!assyDoc_ || isInSketchTask()) return;

    // 1. Exploded View Dash-Dot 3D Trace Lines (Slot 2 Bamboo)
    if (assyDoc_->isExplodedViewActive()) {
        const auto traces = assyDoc_->computeExplosionTraceLines();
        for (const auto& seg : traces) {
            if ((seg.endWorld - seg.startWorld).lengthSq() < 1e-4) continue;
            bool visS = false, visE = false;
            const QPointF s0 = worldToScreen(seg.startWorld, &visS);
            const QPointF s1 = worldToScreen(seg.endWorld, &visE);
            if (!visS || !visE) continue;

            painter.setPen(QPen(pal.hudShadow, 3.0, Qt::SolidLine, Qt::RoundCap));
            painter.drawLine(s0, s1);

            painter.setPen(QPen(pal.slot2, 1.8, Qt::DashDotLine, Qt::RoundCap));
            painter.drawLine(s0, s1);

            painter.setPen(QPen(pal.slot2, 1.4));
            painter.setBrush(pal.textOnAccent);
            painter.drawEllipse(s0, 3.2, 3.2);
            painter.setBrush(pal.slot2);
            painter.drawEllipse(s1, 3.4, 3.4);
        }
    }

    drawTriad(painter, TriadTarget::Assembly);
}

namespace {
struct TriadAxis {
    int transId, rotId;
    Vec3 axis, ringU, ringV;
    QColor col;
    const char* label;
    const char* wcsLabel;
};

std::array<TriadAxis, 3> triadAxes(const CoordinateSystem& cs, const ds::UiPalette& pal) {
    return {{
        {1, 4, cs.xAxis, cs.yAxis, cs.zAxis, pal.axisX, "+X", "XC"},
        {2, 5, cs.yAxis, cs.zAxis, cs.xAxis, pal.axisY, "+Y", "YC"},
        {3, 6, cs.zAxis, cs.xAxis, cs.yAxis, pal.axisZ, "+Z", "ZC"}
    }};
}
} // namespace

std::optional<CoordinateSystem> Viewport3D::triadFrame(TriadTarget target) const {
    if (isInSketchTask()) return std::nullopt;
    CoordinateSystem cs;
    switch (target) {
    case TriadTarget::Wcs:
        if (!wcsDynamicsActive_ && sketchPlacementPreview_ &&
            (sketchPlacementPreview_->origin - wcsFrame().origin).lengthSq() < 1e-8) break;
        if (isWcsVisible()) return wcsFrame();
        break;
    case TriadTarget::Part:
        if (!assyDoc_ && partDoc_ && partMoveBodyTag_ != kNullTag) {
            if (const auto* b = partDoc_->findBody(partMoveBodyTag_)) {
                cs.origin = partMoveDeltaXf_.applyPoint(b->mesh.bounds.center());
                return cs;
            }
        }
        break;
    case TriadTarget::Assembly:
        if (assyDoc_ && assyMoveCompTag_ != kNullTag) {
            const auto* comp = assyDoc_->findComponent(assyMoveCompTag_);
            if (comp && componentVisible(*assyDoc_, *comp)) {
                cs.origin = componentWorldCenter(*assyDoc_, *comp);
                return cs;
            }
        }
        break;
    }
    return std::nullopt;
}

void Viewport3D::drawTriad(QPainter& painter, TriadTarget target) {
    const auto& pal = hudPalette_;
    const auto frame = triadFrame(target);
    if (!frame) return;
    const Vec3 center = frame->origin;
    bool visible = false;
    const QPointF sC = worldToScreen(center, &visible);
    if (!visible) return;
    const bool rings = target != TriadTarget::Wcs || wcsDynamicsActive_;
    const double axisLen = std::clamp(camDistance_ * 0.16, 18.0, 95.0);
    const double ringRad = axisLen * 0.68;
    const auto defs = triadAxes(*frame, hudPalette_);
    // Rotation Ring Handles (4..6)
    for (const auto& d : defs) {
        if (!rings) break;
        const bool activeRing = (dragTarget_ == target && triadHandle_ == d.rotId);
        const QColor ringCol = activeRing ? pal.warning : d.col;
        QPainterPath arcPath;
        for (int i = 0; i <= 20; ++i) {
            const double ang = (15.0 + 60.0 * (i / 20.0)) * kPi / 180.0;
            const Vec3 wp = center + (d.ringU * std::cos(ang) + d.ringV * std::sin(ang)) * ringRad;
            const QPointF sp = worldToScreen(wp);
            if (i == 0) arcPath.moveTo(sp);
            else arcPath.lineTo(sp);
        }
        painter.setPen(QPen(pal.hudShadow, 4.6, Qt::SolidLine, Qt::RoundCap));
        painter.setBrush(Qt::NoBrush);
        painter.drawPath(arcPath);

        painter.setPen(QPen(ringCol, activeRing ? 3.2 : 2.3, Qt::SolidLine, Qt::RoundCap));
        painter.drawPath(arcPath);

        const double midAng = 45.0 * kPi / 180.0;
        const QPointF bead = worldToScreen(center + (d.ringU * std::cos(midAng) + d.ringV * std::sin(midAng)) * ringRad);
        painter.setPen(QPen(pal.textOnAccent, 1.3));
        painter.setBrush(ringCol);
        painter.drawEllipse(bead, activeRing ? 5.2 : 4.2, activeRing ? 5.2 : 4.2);
    }

    // Translation Arrow Handles (1..3)
    painter.setFont(ds::uiFont(7.5, QFont::DemiBold));

    for (const auto& d : defs) {
        const bool activeTrans = (dragTarget_ == target && triadHandle_ == d.transId);
        const QColor col = activeTrans ? pal.warning : d.col;
        bool visT = false;
        const QPointF sTip = worldToScreen(center + d.axis * axisLen, &visT);
        if (!visT) continue;

        painter.setPen(QPen(pal.hudShadow, 5.2, Qt::SolidLine, Qt::RoundCap));
        painter.drawLine(sC, sTip);
        drawHudArrow(painter, sC, sTip, col, activeTrans ? 3.5 : 2.7, 7.6);

        painter.setPen(col);
        painter.drawText(sTip + QPointF(5.0, -4.0), QString::fromLatin1(target == TriadTarget::Wcs ? d.wcsLabel : d.label));
    }

    painter.setPen(QPen(pal.borderStrong, 1.5));
    painter.setBrush(target == TriadTarget::Wcs && rings ? pal.warning : pal.card);
    painter.drawEllipse(sC, 4.8, 4.8);
}

int Viewport3D::hitTestTriad(const QPoint& pos, TriadTarget target) const {
    const auto frame = triadFrame(target);
    if (!frame) return 0;
    const auto center = frame->origin;
    bool visible = false;
    const auto sC = worldToScreen(center, &visible);
    if (!visible) return 0;
    const bool rings = target != TriadTarget::Wcs || wcsDynamicsActive_;
    const double axisLen = std::clamp(camDistance_ * 0.16, 18.0, 95.0);
    const double ringRad = axisLen * 0.68;
    const QPointF p(pos);
    const auto triadDefs = triadAxes(*frame, hudPalette_);
    int bestAxis = 0;
    double bestDist = 14.0;

    // 1. Check arrow tips & ring grab beads first
    for (const auto& d : triadDefs) {
        const QPointF sTip = worldToScreen(center + d.axis * axisLen);
        const double dTip = std::hypot(p.x() - sTip.x(), p.y() - sTip.y());
        if (dTip < bestDist) {
            bestDist = dTip;
            bestAxis = d.transId;
        }
        const double midAng = 45.0 * kPi / 180.0;
        const QPointF sBead = worldToScreen(center + (d.ringU * std::cos(midAng) + d.ringV * std::sin(midAng)) * ringRad);
        const double dBead = std::hypot(p.x() - sBead.x(), p.y() - sBead.y());
        if (rings && dBead < bestDist) {
            bestDist = dBead;
            bestAxis = d.rotId;
        }
    }
    if (bestAxis != 0) return bestAxis;

    // 2. Check ring arcs & arrow shafts
    bestDist = 9.5;
    for (const auto& d : triadDefs) {
        QPointF prev;
        for (int i = 0; rings && i <= 16; ++i) {
            const double ang = (15.0 + 60.0 * (i / 16.0)) * kPi / 180.0;
            const QPointF cur = worldToScreen(center + (d.ringU * std::cos(ang) + d.ringV * std::sin(ang)) * ringRad);
            if (i > 0) {
                const double segD = distancePointToSegment2D(p, prev, cur);
                if (segD < bestDist) {
                    bestDist = segD;
                    bestAxis = d.rotId;
                }
            }
            prev = cur;
        }
        const QPointF sTip = worldToScreen(center + d.axis * axisLen);
        const double shaftD = distancePointToSegment2D(p, sC, sTip);
        if (shaftD < bestDist) {
            bestDist = shaftD;
            bestAxis = d.transId;
        }
    }
    return bestAxis;
}

// ============================================================================
// Interactive 2D Sketch Canvas Overlay
// ============================================================================

std::optional<SketchDimension> Viewport3D::smartLineDimension(const QPoint& cursor) const {
    if (!activeSketch_ || !pendingSketchCurveId_) return {};
    const auto* line = activeSketch_->findCurve(pendingSketchCurveId_);
    if (!line || line->type != SketchCurveType::LineSegment) return {};
    const Vec2 a = activeSketch_->findPoint(line->p1)->pos, b = activeSketch_->findPoint(line->p2)->pos;
    const Vec2 d = b-a, uv = screenToSketchUV(cursor);
    if (d.length() < 1e-7) return {};
    SketchDimension dim;
    dim.entityA = line->id;
    dim.entityAIsPoint = false;
    dim.labelOffsetUV = uv - (a+b) * 0.5;
    const double tol = std::max(0.05, (screenToSketchUV(cursor + QPoint(6, 0)) - uv).length());
    const int hit = findNearestSketchCurve(*activeSketch_, uv, tol, true);
    if (hit && hit != line->id) {
        const auto* second = activeSketch_->findCurve(hit);
        const Vec2 e = activeSketch_->findPoint(second->p2)->pos - activeSketch_->findPoint(second->p1)->pos;
        if (std::abs(d.normalized().cross(e.normalized())) > 1e-6) {
            dim.kind = SketchDimensionKind::Angular;
            dim.entityB = hit;
            dim.entityBIsPoint = false;
            dim.value = std::acos(std::clamp(std::abs(d.normalized().dot(e.normalized())), 0.0, 1.0)) * 180.0 / kPi;
            if (auto arc = angularGeometry(*activeSketch_, dim)) {
                dim.labelOffsetUV = uv - arc->vertex;
                arc = angularGeometry(*activeSketch_, dim);
                dim.labelOffsetUV = (arc->dirA + arc->dirB).normalized() * std::max(4.0, dim.labelOffsetUV.length());
            }
            return dim;
        }
    }
    const double x = std::abs(dim.labelOffsetUV.x), y = std::abs(dim.labelOffsetUV.y);
    const bool diagonal = x > 0.4*y && y > 0.4*x;
    if (diagonal && std::abs(dim.labelOffsetUV.normalized().dot(d.normalized())) < 0.55) {
        dim.kind = SketchDimensionKind::LinearParallel;
        dim.value = d.length();
    } else if (x > y) {
        dim.kind = SketchDimensionKind::VerticalDistance;
        dim.value = std::abs(d.y);
    } else {
        dim.kind = SketchDimensionKind::HorizontalDistance;
        dim.value = std::abs(d.x);
    }
    return dim;
}

int Viewport3D::sketchDimensionAt(const QPoint& pos) const {
    if (!activeSketch_) return 0;
    for (const auto& dim : activeSketch_->dimensions()) {
        if (auto it = sketchDimensionRects_.find(dim.id); it != sketchDimensionRects_.end()) {
            if (it->second.contains(pos)) return dim.id;
            continue;
        }
        Vec2 a, b;
        bool two = false;
        if (!computeDimensionAnchors(*activeSketch_, dim, a, b, two)) continue;
        const QPointF center = worldToScreen(activeSketch_->plane().toWorld((a+b)*0.5 + dim.labelOffsetUV));
        if (QRectF(center - QPointF(36, 14), QSizeF(72, 28)).contains(pos)) return dim.id;
    }
    return 0;
}

void Viewport3D::drawSketchCanvasOverlay(QPainter& painter) {
    if (!activeSketch_) return;
    const auto& pal = hudPalette_;
    const CoordinateSystem& pl = activeSketch_->plane();

    auto uvToScreen = [&](const Vec2& uv) -> QPointF {
        return worldToScreen(pl.toWorld(uv));
    };

    // 1. Adaptive Millimeter Major/Minor Sketch Grid + XC/YC Axes
    const double rawStep = std::max(5.0, camDistance_ * 0.08);
    double majorStep = 10.0;
    if (rawStep > 120.0) majorStep = 100.0;
    else if (rawStep > 55.0) majorStep = 50.0;
    else if (rawStep > 24.0) majorStep = 20.0;
    const double minorStep = majorStep / 5.0;

    const Vec2 centerUV = pl.projectToUV(camTarget_);
    const int halfCount = 12;
    const double minU = std::floor((centerUV.x - halfCount * majorStep) / majorStep) * majorStep;
    const double maxU = std::ceil((centerUV.x + halfCount * majorStep) / majorStep) * majorStep;
    const double minV = std::floor((centerUV.y - halfCount * majorStep) / majorStep) * majorStep;
    const double maxV = std::ceil((centerUV.y + halfCount * majorStep) / majorStep) * majorStep;

    QColor grid = pal.borderStrong;
    grid.setAlpha(pal.dark ? 48 : 64);
    const QPen minorPen(grid, 0.8);
    grid.setAlpha(120);
    const QPen majorPen(grid, 1.0);

    painter.setPen(minorPen);
    for (double u = minU; u <= maxU + 1e-6; u += minorStep) {
        painter.drawLine(uvToScreen(Vec2{u, minV}), uvToScreen(Vec2{u, maxV}));
    }
    for (double v = minV; v <= maxV + 1e-6; v += minorStep) {
        painter.drawLine(uvToScreen(Vec2{minU, v}), uvToScreen(Vec2{maxU, v}));
    }

    painter.setPen(majorPen);
    for (double u = minU; u <= maxU + 1e-6; u += majorStep) {
        painter.drawLine(uvToScreen(Vec2{u, minV}), uvToScreen(Vec2{u, maxV}));
    }
    for (double v = minV; v <= maxV + 1e-6; v += majorStep) {
        painter.drawLine(uvToScreen(Vec2{minU, v}), uvToScreen(Vec2{maxU, v}));
    }

    // Sketch Origin & XC / YC Axes
    drawHudArrow(painter, uvToScreen(Vec2{minU * 0.4, 0.0}), uvToScreen(Vec2{majorStep * 4.0, 0.0}), pal.axisX, 1.7, 6.0);
    drawHudArrow(painter, uvToScreen(Vec2{0.0, minV * 0.4}), uvToScreen(Vec2{0.0, majorStep * 4.0}), pal.axisY, 1.7, 6.0);
    painter.setPen(pal.axisX); painter.drawText(uvToScreen(Vec2{majorStep * 4.15, 0.0}) + QPointF(4, 4), QStringLiteral("+XC"));
    painter.setPen(pal.axisY); painter.drawText(uvToScreen(Vec2{0.0, majorStep * 4.15}) + QPointF(4, -2), QStringLiteral("+YC"));

    for (const auto& region : activeSketchRegions_) {
        painter.fillPath(regionPath(region, uvToScreen), regionColor({activeSketchFeatTag_, region.regionId}));
    }

    // 2. Determine DOF Color for Sketch Curves
    QColor dofColor = pal.accentText;
    if (lastSolveReport_.state == SketchDofState::FullyConstrained) {
        dofColor = pal.success;
    } else if (lastSolveReport_.state == SketchDofState::OverConstrained) {
        dofColor = pal.error;
    }

    auto pickedEntityRank = [&](int id, bool isPoint) -> int {
        for (std::size_t i = 0; i < pickedSketchEntities_.size(); ++i) {
            if (pickedSketchEntities_[i].first == id && pickedSketchEntities_[i].second == isPoint) {
                return static_cast<int>(i);
            }
        }
        return -1;
    };

    int pendingCurveA = pendingSketchCurveId_;
    if (!strokePointsUV_.empty() &&
        (sketchTool_ == SketchInteractiveTool::SketchFillet ||
         sketchTool_ == SketchInteractiveTool::SketchChamfer ||
         sketchTool_ == SketchInteractiveTool::SketchMirror)) {
        pendingCurveA = static_cast<int>(std::round(strokePointsUV_.front().x));
    }

    auto curvePath = [&](const SketchCurveEntity& c) {
        QPainterPath path;
        switch (c.type) {
        case SketchCurveType::LineSegment: {
            const auto* pa = activeSketch_->findPoint(c.p1);
            const auto* pb = activeSketch_->findPoint(c.p2);
            if (pa && pb) { path.moveTo(uvToScreen(pa->pos)); path.lineTo(uvToScreen(pb->pos)); }
            break;
        }
        case SketchCurveType::Circle: {
            const auto* pc = activeSketch_->findPoint(c.p1);
            if (pc) {
                for (int i = 0; i <= 64; ++i) {
                    const double a = (2.0 * kPi * i) / 64.0;
                    const QPointF sp = uvToScreen(pc->pos + Vec2{c.radius * std::cos(a), c.radius * std::sin(a)});
                    if (i == 0) path.moveTo(sp);
                    else path.lineTo(sp);
                }
            }
            break;
        }
        case SketchCurveType::Arc: {
            const auto* pc = activeSketch_->findPoint(c.p1);
            const auto* ps = activeSketch_->findPoint(c.p2);
            const auto* pe = activeSketch_->findPoint(c.p3);
            if (pc && ps && pe) {
                const double a0 = std::atan2(ps->pos.y - pc->pos.y, ps->pos.x - pc->pos.x);
                double a1 = std::atan2(pe->pos.y - pc->pos.y, pe->pos.x - pc->pos.x);
                while (a1 <= a0) a1 += 2.0 * kPi;
                const double r = std::max(0.1, (ps->pos - pc->pos).length());
                for (int i = 0; i <= 48; ++i) {
                    const double a = a0 + (a1 - a0) * (i / 48.0);
                    const QPointF sp = uvToScreen(pc->pos + Vec2{r * std::cos(a), r * std::sin(a)});
                    if (i == 0) path.moveTo(sp);
                    else path.lineTo(sp);
                }
            }
            break;
        }
        case SketchCurveType::Ellipse: {
            const auto* pc = activeSketch_->findPoint(c.p1);
            if (pc) {
                const double cs = std::cos(c.rotationRad);
                const double sn = std::sin(c.rotationRad);
                for (int i = 0; i <= 64; ++i) {
                    const double a = (2.0 * kPi * i) / 64.0;
                    const double lx = c.radius * std::cos(a);
                    const double ly = c.minorRadius * std::sin(a);
                    const Vec2 uv = pc->pos + Vec2{lx * cs - ly * sn, lx * sn + ly * cs};
                    const QPointF sp = uvToScreen(uv);
                    if (i == 0) path.moveTo(sp);
                    else path.lineTo(sp);
                }
            }
            break;
        }
        case SketchCurveType::Spline: {
            std::vector<Vec2> pts;
            for (int pid : c.splinePoints) {
                if (const auto* sp = activeSketch_->findPoint(pid)) pts.push_back(sp->pos);
            }
            if (pts.size() >= 2) {
                path.moveTo(uvToScreen(pts.front()));
                for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                    const Vec2 p0 = (i > 0) ? pts[i - 1] : pts[i];
                    const Vec2 p1 = pts[i];
                    const Vec2 p2 = pts[i + 1];
                    const Vec2 p3 = (i + 2 < pts.size()) ? pts[i + 2] : pts[i + 1];
                    const Vec2 c1 = p1 + (p2 - p0) * (1.0 / 6.0);
                    const Vec2 c2 = p2 - (p3 - p1) * (1.0 / 6.0);
                    path.cubicTo(uvToScreen(c1), uvToScreen(c2), uvToScreen(p2));
                }
            }
            break;
        }
        }
        return path;
    };

    // 3. Draw All Sketch Curves (with Amber / Bamboo Highlight for PickConstraintEntities!)
    for (const auto& c : activeSketch_->curves()) {
        const int pickRank = pickedEntityRank(c.id, false);
        painter.setBrush(Qt::NoBrush);

        const auto strokeStyle = c.construction ? Qt::DashDotLine : Qt::SolidLine;
        if (pickRank >= 0) {
            const QColor hlCol = pickRank == 0 ? pal.slot1 : pal.slot2;
            painter.setPen(QPen(QColor(hlCol.red(), hlCol.green(), hlCol.blue(), 95), 6.2, strokeStyle, Qt::RoundCap, Qt::RoundJoin));
            painter.drawPath(curvePath(c));
            painter.setPen(QPen(hlCol, 3.1, strokeStyle, Qt::RoundCap, Qt::RoundJoin));
            painter.drawPath(curvePath(c));
            continue;
        }

        if (c.id == pendingCurveA) {
            painter.setPen(QPen(pal.slot1, 3.0, strokeStyle, Qt::RoundCap, Qt::RoundJoin));
            painter.drawPath(curvePath(c));
            continue;
        }

        if (c.construction) {
            painter.setPen(QPen(pal.hudTextDim, 1.5, Qt::DashDotLine));
        } else {
            painter.setPen(QPen(dofColor, 2.3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        }
        painter.drawPath(curvePath(c));
    }

    // 4. Draw All Sketch Points (with Amber / Bamboo Highlight when Picked!)
    for (const auto& pt : activeSketch_->points()) {
        const QPointF sp = uvToScreen(pt.pos);
        const int pickRank = pickedEntityRank(pt.id, true);
        if (pickRank >= 0) {
            const QColor hlCol = pickRank == 0 ? pal.slot1 : pal.slot2;
            painter.setPen(QPen(hlCol, 2.0));
            painter.setBrush(QColor(hlCol.red(), hlCol.green(), hlCol.blue(), 65));
            painter.drawEllipse(sp, 6.8, 6.8);
            painter.setPen(QPen(pal.textOnAccent, 1.3));
            painter.setBrush(hlCol);
            painter.drawEllipse(sp, 4.2, 4.2);
        } else {
            painter.setPen(QPen(pal.card, 1.2));
            painter.setBrush(pt.fixed ? pal.warning : (pt.construction ? pal.hudTextDim : dofColor));
            painter.drawEllipse(sp, 3.3, 3.3);
        }
    }

    if (showOpenEndsDiag_) {
        painter.setPen(QPen(pal.error, 2.2));
        painter.setBrush(Qt::NoBrush);
        for (const auto& end : openSketchEnds_) painter.drawEllipse(uvToScreen(end.posUV), 7.0, 7.0);
    }

    // Reserve axis arrowheads first, then place dimensions before geometric constraints.
    std::vector<QRectF> occupied;
    for (Vec2 tip : {Vec2{majorStep * 4, 0}, Vec2{0, majorStep * 4}}) {
        const QPointF p = uvToScreen(tip);
        occupied.emplace_back(p - QPointF(10, 10), QSizeF(20, 20));
    }
    auto collision = [&](const QRectF& r) {
        return std::find_if(occupied.begin(), occupied.end(), [&](const QRectF& other) {
            return other.intersects(r.adjusted(-1,-1,1,1));
        });
    };
    auto localPlacement = [&](const QRectF& desired, QPointF tangent) -> std::optional<QRectF> {
        if (collision(desired) == occupied.end()) return desired;
        const double length = std::hypot(tangent.x(), tangent.y());
        tangent = length > 1e-6 ? tangent / length : QPointF(1,0);
        const QPointF normal(tangent.y(), -tangent.x());
        for (int step : {12, 24}) {
            for (QPointF direction : {normal, -normal, tangent, -tangent}) {
                const auto candidate = desired.translated(direction * step);
                if (collision(candidate) == occupied.end()) return candidate;
            }
        }
        return {};
    };
    auto freePlacement = [&](QRectF desired, QPointF tangent) {
        if (auto nearby = localPlacement(desired, tangent)) return *nearby;
        // Dense dimension stacks remain selectable individually.
        for (auto hit = collision(desired); hit != occupied.end(); hit = collision(desired))
            desired.moveTop(hit->bottom() + 2);
        return desired;
    };

    if (!capturingImage_) sketchDimensionRects_.clear();
    const QFont dimFont = ds::numericFont(ds::type::caption, QFont::DemiBold);
    painter.setFont(dimFont);
    const QFontMetricsF dimFm(dimFont);

    auto drawDimension = [&](const SketchDimension& dim, bool preview) {
        Vec2 anchorA{0, 0}, anchorB{0, 0};
        bool hasTwo = false;
        if (!computeDimensionAnchors(*activeSketch_, dim, anchorA, anchorB, hasTwo)) {
            return;
        }

        const Vec2 mid = (anchorA + anchorB) * 0.5;
        const Vec2 labelUV = mid + dim.labelOffsetUV;
        const QPointF sA = uvToScreen(anchorA);
        const QPointF sB = uvToScreen(anchorB);
        const QPointF sL = uvToScreen(labelUV);

        const bool isDraggingThis = (draggingSketchDimId_ == dim.id);
        const QColor dCol = dim.conflicting ? pal.error
                          : preview ? pal.slot1
                          : dim.referenceOnly ? pal.hudTextDim
                          : isDraggingThis  ? pal.slot1
                          : pal.accentText;
        painter.setPen(QPen(dCol, 1.2));
        if (dim.kind == SketchDimensionKind::Angular) {
            auto arc = angularGeometry(*activeSketch_, dim);
            if (!arc) return;
            const double radius = std::max(0.1, dim.labelOffsetUV.length());
            QPainterPath path;
            const double start = std::atan2(arc->dirA.y, arc->dirA.x);
            for (int i = 0; i <= 32; ++i) {
                const double angle = start + arc->sweep * i / 32;
                const QPointF p = uvToScreen(arc->vertex + Vec2{std::cos(angle), std::sin(angle)} * radius);
                if (i == 0) path.moveTo(p); else path.lineTo(p);
            }
            painter.setBrush(Qt::NoBrush);
            painter.drawPath(path);
            for (Vec2 dir : {arc->dirA, arc->dirB})
                painter.drawLine(uvToScreen(arc->vertex), uvToScreen(arc->vertex + dir * radius));
        } else if (hasTwo) {
            Vec2 e1 = anchorA + dim.labelOffsetUV, e2 = anchorB + dim.labelOffsetUV;
            if (dim.kind == SketchDimensionKind::HorizontalDistance) {
                e1 = {anchorA.x, labelUV.y};
                e2 = {anchorB.x, labelUV.y};
            } else if (dim.kind == SketchDimensionKind::VerticalDistance) {
                e1 = {labelUV.x, anchorA.y};
                e2 = {labelUV.x, anchorB.y};
            } else if ((anchorB-anchorA).lengthSq() > 1e-14) {
                Vec2 along = (anchorB-anchorA).normalized();
                Vec2 offset = dim.labelOffsetUV - along * along.dot(dim.labelOffsetUV);
                e1 = anchorA + offset;
                e2 = anchorB + offset;
            }
            const QPointF eA = uvToScreen(e1), eB = uvToScreen(e2);
            painter.drawLine(sA, eA);
            painter.drawLine(sB, eB);
            drawHudArrow(painter, (eA + eB) * 0.5, eA, dCol, 1.2, 4.8);
            drawHudArrow(painter, (eA + eB) * 0.5, eB, dCol, 1.2, 4.8);
        } else {
            drawHudArrow(painter, sL, sB, dCol, 1.3, 5.2);
        }

        QString prefix;
        QString suffix;
        if (dim.kind == SketchDimensionKind::Diameter) prefix = QStringLiteral("Φ");
        else if (dim.kind == SketchDimensionKind::Radius) prefix = QStringLiteral("R");
        else if (dim.kind == SketchDimensionKind::Angular) suffix = QStringLiteral("°");

        QString labelTxt = QStringLiteral("%1%2%3").arg(prefix).arg(dim.value, 0, 'f', 2).arg(suffix);
        if (!dim.expressionName.empty()) {
            labelTxt = QStringLiteral("%1 = %2").arg(QString::fromStdString(dim.expressionName), labelTxt);
        }
        if (dim.referenceOnly) {
            labelTxt = QStringLiteral("(%1)").arg(labelTxt);
        }

        const double boxW = std::max(46.0, dimFm.horizontalAdvance(labelTxt) + 14.0);
        const QRectF pill = freePlacement({sL.x() - boxW * 0.5, sL.y() - 10.5, boxW, 21.0}, sB - sA);
        occupied.push_back(pill);
        if (!preview && !capturingImage_) sketchDimensionRects_[dim.id] = pill;
        if (QLineF(sL, pill.center()).length() > 1) painter.drawLine(sL, pill.center());
        painter.setPen(QPen(dCol, isDraggingThis ? 2.0 : 1.4));
        painter.setBrush(pal.hudBg);
        painter.drawRoundedRect(pill, 4.0, 4.0);
        painter.setPen(dim.conflicting || dim.referenceOnly ? dCol : pal.hudText);
        painter.drawText(pill, Qt::AlignCenter, labelTxt);
    };
    for (const auto& dim : activeSketch_->dimensions()) drawDimension(dim, false);
    if (sketchTool_ == SketchInteractiveTool::RapidDimensionSmart || sketchTool_ == SketchInteractiveTool::AddLinearDimension) {
        if (auto preview = smartLineDimension(lastMousePos_)) drawDimension(*preview, true);
    }

    struct ConstraintBadge {
        size_t rectIndex;
        QPointF anchor, tangent;
        std::map<QString, int> counts;
        bool conflicting;
        QString text() const {
            QStringList glyphs;
            for (const auto& [glyph, count] : counts)
                glyphs << (count > 1 ? QStringLiteral("%1×%2").arg(glyph).arg(count) : glyph);
            return glyphs.join(QStringLiteral("·"));
        }
    };
    std::vector<ConstraintBadge> badges;
    painter.setFont(ds::uiFont(7.5, QFont::DemiBold));
    for (const auto& constraint : activeSketch_->constraints()) {
        QString glyph = constraintBadgeText(constraint.kind);
        if (glyph.isEmpty() && constraint.conflicting) glyph = QStringLiteral("!");
        if (glyph.isEmpty()) continue;
        QPointF anchor, tangent(1, 0);
        if (constraint.entityAIsPoint) {
            const auto* point = activeSketch_->findPoint(constraint.entityA);
            if (!point) continue;
            anchor = uvToScreen(point->pos);
        } else {
            const auto* curve = activeSketch_->findCurve(constraint.entityA);
            if (!curve) continue;
            const auto path = curvePath(*curve);
            if (path.isEmpty()) continue;
            const double t = curve->type == SketchCurveType::Circle ? 0.125 : 0.5;
            anchor = path.pointAtPercent(t);
            tangent = path.pointAtPercent(t + 0.01) - path.pointAtPercent(t - 0.01);
        }
        QRectF desired(anchor + QPointF(0, -18), QSizeF(16, 16));
        const auto nearby = localPlacement(desired, tangent);
        if (!nearby && !badges.empty()) {
            auto nearest = std::min_element(badges.begin(), badges.end(), [&](const auto& a, const auto& b) {
                return QLineF(a.anchor, anchor).length() < QLineF(b.anchor, anchor).length();
            });
            if (QLineF(nearest->anchor, anchor).length() <= 48) {
                ++nearest->counts[glyph];
                nearest->conflicting |= constraint.conflicting;
                auto& current = occupied[nearest->rectIndex];
                QRectF compound = current;
                current = {};
                compound.setWidth(painter.fontMetrics().horizontalAdvance(nearest->text()) + 8);
                current = freePlacement(compound, nearest->tangent);
                continue;
            }
        }
        badges.push_back({occupied.size(), anchor, tangent, {{glyph, 1}}, constraint.conflicting});
        occupied.push_back(nearby ? *nearby : freePlacement(desired, tangent));
    }
    for (const auto& badge : badges) {
        const auto& r = occupied[badge.rectIndex];
        painter.setPen(QPen(badge.conflicting ? pal.error : pal.info, 1.1));
        painter.setBrush(badge.conflicting ? pal.errorBg : pal.infoBg);
        painter.drawRoundedRect(r, 4, 4);
        painter.drawText(r, Qt::AlignCenter, badge.text());
    }
    const QPointF origin = uvToScreen({0,0});
    const QRectF marker = freePlacement({origin - QPointF(3,3), QSizeF(6,6)}, {1,0});
    painter.setPen(QPen(pal.hudTextDim, 1));
    if (marker.center() != origin) painter.drawLine(origin, marker.center());
    painter.setBrush(pal.card);
    painter.drawEllipse(marker);

    // 7. Live Rubber-Band Preview for Active Sketch Drawing Tool
    const Vec2 curUV = currentSnap_.snappedUV;
    if (!strokePointsUV_.empty()) {
        painter.setPen(QPen(pal.slot1, 1.9, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        const Vec2 p0 = strokePointsUV_.front();
        const Vec2 pLast = strokePointsUV_.back();

        switch (sketchTool_) {
        case SketchInteractiveTool::ProfileContinuous:
        case SketchInteractiveTool::Line:
        case SketchInteractiveTool::RapidDimensionSmart:
        case SketchInteractiveTool::AddLinearDimension:
            painter.drawLine(uvToScreen(pLast), uvToScreen(curUV));
            break;
        case SketchInteractiveTool::CircleCenter: {
            const double r = (curUV - p0).length();
            QPainterPath cp;
            for (int i = 0; i <= 48; ++i) {
                const double a = (2.0 * kPi * i) / 48.0;
                const QPointF sp = uvToScreen(p0 + Vec2{r * std::cos(a), r * std::sin(a)});
                if (i == 0) cp.moveTo(sp);
                else cp.lineTo(sp);
            }
            painter.drawPath(cp);
            break;
        }
        case SketchInteractiveTool::Arc3Point:
        case SketchInteractiveTool::EllipseCenter:
        case SketchInteractiveTool::ArcCenterEndpoints:
        case SketchInteractiveTool::Circle3Point:
        case SketchInteractiveTool::RotatedRectangle3Pt: {
            Sketch preview;
            if (strokePointsUV_.size() == 2 && createThreePointGeometry(sketchTool_, preview, p0, pLast, curUV)) {
                for (const auto& [a,b] : SketchSolverAndTools::sampleCurveSegmentsForDisplay(preview, 64))
                    painter.drawLine(uvToScreen(a), uvToScreen(b));
            } else painter.drawLine(uvToScreen(pLast), uvToScreen(curUV));
            break;
        }
        case SketchInteractiveTool::Rectangle2Point: {
            QPolygonF rPoly;
            rPoly << uvToScreen(p0)
                  << uvToScreen(Vec2{curUV.x, p0.y})
                  << uvToScreen(curUV)
                  << uvToScreen(Vec2{p0.x, curUV.y});
            painter.drawPolygon(rPoly);
            break;
        }
        case SketchInteractiveTool::CenterRectangle: {
            const double dx = std::abs(curUV.x - p0.x);
            const double dy = std::abs(curUV.y - p0.y);
            QPolygonF rPoly;
            rPoly << uvToScreen(Vec2{p0.x - dx, p0.y - dy})
                  << uvToScreen(Vec2{p0.x + dx, p0.y - dy})
                  << uvToScreen(Vec2{p0.x + dx, p0.y + dy})
                  << uvToScreen(Vec2{p0.x - dx, p0.y + dy});
            painter.drawPolygon(rPoly);
            break;
        }
        case SketchInteractiveTool::ObroundSlot: {
            if (strokePointsUV_.size() == 1) {
                painter.drawLine(uvToScreen(p0), uvToScreen(curUV));
            } else {
                const Vec2 b = strokePointsUV_[1];
                const double r = std::max(2.0, distanceVec2ToSegment(curUV, p0, b));
                const Vec2 axis = b - p0;
                const double len = axis.length();
                if (len > 1e-4) {
                    const Vec2 dir = axis / len;
                    const Vec2 perp{-dir.y, dir.x};
                    painter.drawLine(uvToScreen(p0 - perp * r), uvToScreen(b - perp * r));
                    painter.drawLine(uvToScreen(b + perp * r), uvToScreen(p0 + perp * r));
                    const double baseA = std::atan2(perp.y, perp.x);
                    QPainterPath caps;
                    for (int i = 0; i <= 24; ++i) {
                        const double a = baseA + kPi * (i / 24.0);
                        const QPointF sp = uvToScreen(p0 + Vec2{r * std::cos(a), r * std::sin(a)});
                        if (i == 0) caps.moveTo(sp);
                        else caps.lineTo(sp);
                    }
                    for (int i = 0; i <= 24; ++i) {
                        const double a = (baseA + kPi) + kPi * (i / 24.0);
                        const QPointF sp = uvToScreen(b + Vec2{r * std::cos(a), r * std::sin(a)});
                        if (i == 0) caps.moveTo(sp);
                        else caps.lineTo(sp);
                    }
                    painter.drawPath(caps);
                }
            }
            break;
        }
        case SketchInteractiveTool::RegularPolygon: {
            const double r = std::max(1.0, (curUV - p0).length());
            const double aStart = std::atan2(curUV.y - p0.y, curUV.x - p0.x);
            QPolygonF hex;
            for (int i = 0; i < 6; ++i) {
                const double a = aStart + i * kPi / 3.0;
                hex << uvToScreen(p0 + Vec2{r * std::cos(a), r * std::sin(a)});
            }
            painter.drawPolygon(hex);
            break;
        }
        case SketchInteractiveTool::StudioSpline: {
            QPainterPath sp;
            sp.moveTo(uvToScreen(strokePointsUV_.front()));
            for (std::size_t i = 1; i < strokePointsUV_.size(); ++i) {
                sp.lineTo(uvToScreen(strokePointsUV_[i]));
            }
            sp.lineTo(uvToScreen(curUV));
            painter.drawPath(sp);
            break;
        }
        default:
            break;
        }
    }

    // 8. Inference Guide Lines & Orange NX Snap Marker (including 3D Background Snaps!)
    if (currentSnap_.inferredHorizontal || currentSnap_.inferredVertical ||
        currentSnap_.inferredTangent || currentSnap_.inferredPerpendicular) {
        painter.setPen(QPen(pal.slot1, 1.2, Qt::DashLine));
        painter.drawLine(uvToScreen(currentSnap_.guideLineStartUV), uvToScreen(currentSnap_.guideLineEndUV));
    }

    if (currentSnap_.kind != SketchSnapKind::None || !currentSnap_.badgeLabel.empty()) {
        const QPointF sp = uvToScreen(curUV);
        painter.setPen(QPen(pal.slot1, 2.0));
        painter.setBrush(Qt::NoBrush);
        if (currentSnap_.kind == SketchSnapKind::Endpoint) {
            painter.drawRect(QRectF(sp.x() - 4.5, sp.y() - 4.5, 9.0, 9.0));
        } else if (currentSnap_.kind == SketchSnapKind::Midpoint) {
            QPolygonF tri{QPointF(sp.x(), sp.y() - 5.5), QPointF(sp.x() - 5.0, sp.y() + 4.5), QPointF(sp.x() + 5.0, sp.y() + 4.5)};
            painter.drawPolygon(tri);
        } else if (currentSnap_.kind == SketchSnapKind::Center) {
            painter.drawEllipse(sp, 5.2, 5.2);
            painter.drawLine(QPointF(sp.x() - 7.5, sp.y()), QPointF(sp.x() + 7.5, sp.y()));
            painter.drawLine(QPointF(sp.x(), sp.y() - 7.5), QPointF(sp.x(), sp.y() + 7.5));
        } else if (currentSnap_.kind == SketchSnapKind::Quadrant) {
            QPolygonF dia{QPointF(sp.x(), sp.y() - 5.5), QPointF(sp.x() + 5.5, sp.y()),
                          QPointF(sp.x(), sp.y() + 5.5), QPointF(sp.x() - 5.5, sp.y())};
            painter.drawPolygon(dia);
        } else {
            painter.drawEllipse(sp, 5.0, 5.0);
        }

        if (!currentSnap_.badgeLabel.empty()) {
            const QString btxt = QString::fromStdString(currentSnap_.badgeLabel);
            QFont sf = badgeFont();
            sf.setBold(true);
            painter.setFont(sf);
            const double bw = std::max(36.0, QFontMetricsF(sf).horizontalAdvance(btxt) + 12.0);
            const QRectF tagRect(sp.x() + 9.0, sp.y() - 18.0, bw, 17.0);
            painter.setPen(Qt::NoPen);
            painter.setBrush(btxt.startsWith(QStringLiteral("3D")) ? pal.slot2 : pal.slot1);
            painter.drawRoundedRect(tagRect, 3.5, 3.5);
            painter.setPen(pal.textOnAccent);
            painter.drawText(tagRect, Qt::AlignCenter, btxt);
        }
    }
}

// ============================================================================
// Mouse, Wheel, Double-Click, Quick Pick & Keyboard Interaction
// ============================================================================

namespace {

const SceneBodyObject* resolveHitSceneBody(
    const PartDocument* partDoc,
    const AssemblyDocument* assyDoc,
    const PickHit& hit,
    RigidTransform* worldXfOut,
    SafeTag* ownerFeatureTagOut) {
    if (worldXfOut) *worldXfOut = RigidTransform::identity();
    if (ownerFeatureTagOut) *ownerFeatureTagOut = hit.objectTag;

    if (assyDoc != nullptr && hit.componentInstanceTag != kNullTag) {
        if (const AssemblyComponent* comp = assyDoc->findComponent(hit.componentInstanceTag)) {
            if (worldXfOut) *worldXfOut = assyDoc->displayWorldTransform(*comp);
            if (comp->part) {
                if (const SceneBodyObject* sb = comp->part->findBody(hit.objectTag)) {
                    if (ownerFeatureTagOut) {
                        *ownerFeatureTagOut = (sb->ownerFeatureTag != kNullTag) ? sb->ownerFeatureTag : sb->bodyTag;
                    }
                    return sb;
                }
                if (const SceneBodyObject* prim = comp->part->primarySolidBody()) {
                    if (ownerFeatureTagOut) {
                        *ownerFeatureTagOut = (prim->ownerFeatureTag != kNullTag) ? prim->ownerFeatureTag : prim->bodyTag;
                    }
                    return prim;
                }
            }
        }
        return nullptr;
    }

    if (partDoc != nullptr) {
        if (const SceneBodyObject* sb = partDoc->findBody(hit.objectTag)) {
            if (ownerFeatureTagOut) {
                *ownerFeatureTagOut = (sb->ownerFeatureTag != kNullTag) ? sb->ownerFeatureTag : sb->bodyTag;
            }
            return sb;
        }
        for (const auto& b : partDoc->activeBodies()) {
            if (b.ownerFeatureTag == hit.objectTag) {
                if (ownerFeatureTagOut) *ownerFeatureTagOut = b.ownerFeatureTag;
                return &b;
            }
        }
    }
    return nullptr;
}

} // namespace

Vec3 Viewport3D::visibleSnapPoint(const BrepBody& body, const PickHit& hit, const RigidTransform& xf,
                                  std::string* badge) const {
    // In automatic direction mode an edge is a curve, even at its midpoint.
    // Keep the actual point for local tangents and surface normals.
    if (pickingDirection() && pointSnapMode_ == PointSnapMode::AutoInfer && hit.kind != SubshapeKind::Vertex) {
        const auto point = Tessellator::snapPointOnHit(body, hit, PointSnapMode::FacePoint, xf);
        return keepsPoint(sectionClip(*this), point) ? point : hit.hitPoint;
    }
    // Picking a rim as an origin requests its center, even on circles much wider
    // than the snap tolerance. Explicit point-snap modes still take precedence.
    if (sketchPickTarget_ == SketchPickTarget::Origin && pointSnapMode_ == PointSnapMode::AutoInfer &&
        hit.kind == SubshapeKind::Edge && hit.subshapeIndex >= 1 && hit.subshapeIndex <= body.edgeCount()) {
        const auto edge = body.inspectEdge(hit.subshapeIndex);
        if (edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse) {
            const auto center = xf.applyPoint(edge.centerPt);
            if (keepsPoint(sectionClip(*this), center)) {
                if (badge) *badge = "圆心";
                return center;
            }
        }
    }
    const Vec3 snapped = Tessellator::snapPointOnHit(body, hit, pointSnapMode_, xf, badge);
    // Automatic endpoint/center inference in the kernel also has a model-space
    // tolerance. Do not jump many pixels away from a magnified micro-feature.
    const bool distantAutoSnap = pointSnapMode_ == PointSnapMode::AutoInfer &&
        (snapped - hit.hitPoint).length() > worldPickRadiusMm();
    if (!distantAutoSnap && keepsPoint(sectionClip(*this), snapped)) return snapped;
    if (badge) badge->clear();
    return hit.hitPoint;
}

TopoRef Viewport3D::pickRef(const PickHit& hit, SubshapeKind kindOverride, int idxOverride) const {
    RigidTransform worldXf;
    SafeTag ownerTag = hit.objectTag;
    const auto* sb = resolveHitSceneBody(partDoc_, assyDoc_, hit, &worldXf, &ownerTag);
    if (sb && !assyDoc_) worldXf = partPlacement(sb->bodyTag);

    TopoRef ref;
    ref.bodyFeatureTag = ownerTag;
    ref.kind = kindOverride;
    ref.transientIndex = idxOverride;

    if (sb && !sb->brep.isNull()) {
        if (kindOverride == SubshapeKind::Face && idxOverride >= 1 && idxOverride <= sb->brep.faceCount()) {
            ref = sb->brep.makeFaceRef(idxOverride, ownerTag);
        } else if (kindOverride == SubshapeKind::Edge && idxOverride >= 1 && idxOverride <= sb->brep.edgeCount()) {
            ref = sb->brep.makeEdgeRef(idxOverride, ownerTag);
        } else if (kindOverride == SubshapeKind::Vertex && idxOverride >= 1 && idxOverride <= sb->brep.vertexCount()) {
            ref = sb->brep.makeVertexRef(idxOverride, ownerTag);
        } else if (kindOverride == SubshapeKind::Solid || kindOverride == SubshapeKind::Shell) {
            ref.bodyFeatureTag = ownerTag;
            ref.kind = sb->isSheet ? SubshapeKind::Shell : SubshapeKind::Solid;
            ref.transientIndex = 1;
            ref.centroid = worldXf.applyPoint(sb->brep.boundingBox().center());
        }

        std::string badge;
        ref.exactPickPoint = visibleSnapPoint(sb->brep, hit, worldXf, &badge);
        ref.hasExactPickPoint = true;
        // Store explicit snap intent separately from the edge's persistent
        // identity. A clipped snap falling back to the raw hit has no badge.
        // Idle selections can become the toolbar vector as well. Leave
        // references for other commands (e.g. a revolved profile) unchanged.
        const bool idleSelection = sketchPickTarget_ == SketchPickTarget::None &&
                                   modelSketchRegionPickingAllowed_ && !profileCommandActive();
        if ((pickingDirection() || idleSelection) && !badge.empty() && pointSnapMode_ != PointSnapMode::AutoInfer) {
            if (kindOverride == SubshapeKind::Edge) {
                const bool round = ref.curveKind == AnalyticCurveKind::Circle || ref.curveKind == AnalyticCurveKind::Ellipse;
                if (pointSnapMode_ == PointSnapMode::Endpoint || (pointSnapMode_ == PointSnapMode::Quadrant && !round)) {
                    const auto edge = sb->brep.inspectEdge(idxOverride);
                    const auto local = worldXf.inverse().applyPoint(ref.exactPickPoint);
                    ref.pointSnap = (local - edge.startPt).lengthSq() <= (local - edge.endPt).lengthSq() ? "start" : "end";
                } else if (pointSnapMode_ == PointSnapMode::ArcCenter) ref.pointSnap = round ? "center" : "mid";
                else if (pointSnapMode_ == PointSnapMode::Midpoint) ref.pointSnap = "mid";
                else ref.pointSnap = "exact";
            } else if (kindOverride == SubshapeKind::Face &&
                       (pointSnapMode_ == PointSnapMode::FacePoint ||
                        (pointSnapMode_ == PointSnapMode::ArcCenter && badge == "圆心"))) {
                ref.pointSnap = "exact";
            }
        }
    } else {
        ref.exactPickPoint = hit.hitPoint;
        ref.hasExactPickPoint = true;
    }

    ref.pickUV = hit.hitUV;
    ref.hasPickUV = hit.hasHitUV;
    if (sb) ref.sourceShapeRevision = sb->brep.shapeRevisionId();
    ref.sceneBodyTag = (sb != nullptr) ? sb->bodyTag : hit.objectTag;
    ref.componentInstanceTag = hit.componentInstanceTag;
    return ref;
}

SketchSnapResult Viewport3D::sketchSnapAt(const Vec2& uv, const std::optional<Vec2>& strokeStart) const {
    const auto clip = sectionClip(*this);
    const double radius = worldPickRadiusMm();
    std::vector<BrepBody> peers;
    const auto bodies = collectVisibleBackgroundBodies(partDoc_, assyDoc_, contextAssyDoc_, contextWorkCompTag_, peers);
    if (!clip) return SketchSolverAndTools::snapCursorWith3DBackground(*activeSketch_, uv, radius, bodies, strokeStart);

    // The background solver returns only UV. For sections filter the source in 3D
    // before projection, preserving the solver's sketch / endpoint-center / midpoint priority.
    auto local = SketchSolverAndTools::snapCursor(*activeSketch_, uv, radius, strokeStart);
    using Kind = SketchSnapKind;
    switch (local.kind) {
    case Kind::Origin: case Kind::Endpoint: case Kind::Center:
    case Kind::Midpoint: case Kind::Quadrant: case Kind::Intersection: return local;
    default: break;
    }
    const auto& frame = activeSketch_->plane();
    const auto normal = frame.zAxis.normalized();
    SketchSnapResult best;
    double bestDistance = radius;
    auto consider = [&](const Vec3& point, Kind kind) {
        if (!keepsPoint(clip, point)) return;
        const auto projected = frame.projectToUV(point);
        const auto distance = (projected - uv).length();
        if (distance > radius) return;
        if (best.kind != Kind::None) {
            if (kind == Kind::Midpoint && best.kind != Kind::Midpoint) return;
            if ((kind == Kind::Midpoint) == (best.kind == Kind::Midpoint) && distance > bestDistance) return;
        }
        bestDistance = distance;
        best.kind = kind;
        best.snappedUV = projected;
    };
    for (const auto* body : bodies) {
        for (int i = 1; i <= body->vertexCount(); ++i) consider(body->vertexPoint(i), Kind::Endpoint);
        for (int i = 1; i <= body->edgeCount(); ++i) {
            const auto edge = body->inspectEdge(i);
            if (edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse)
                consider(edge.centerPt, Kind::Center);
            if (!edge.closed && edge.lengthMm > 1e-6) {
                consider(edge.startPt, Kind::Endpoint);
                consider(edge.endPt, Kind::Endpoint);
                consider(edge.midPt, Kind::Midpoint);
            }
        }
        for (int i = 1; i <= body->faceCount(); ++i) {
            const auto face = body->inspectFace(i);
            auto center = face.localFrame.origin;
            if (face.kind == AnalyticSurfaceKind::Cylinder || face.kind == AnalyticSurfaceKind::Cone) {
                const auto axis = face.localFrame.zAxis.normalized();
                const double denom = axis.dot(normal);
                if (std::abs(denom) > 1e-3) center = center + axis * ((frame.origin - center).dot(normal) / denom);
            } else if (face.kind != AnalyticSurfaceKind::Sphere && face.kind != AnalyticSurfaceKind::Torus) continue;
            consider(center, Kind::Center);
        }
    }
    if (best.kind == Kind::None) return local;
    best.badgeLabel = best.kind == Kind::Endpoint ? "3D端点" : best.kind == Kind::Center ? "3D圆心" : "3D中点";
    if (strokeStart) {
        const auto delta = best.snappedUV - *strokeStart;
        if (delta.length() > 1e-4) {
            best.inferredHorizontal = std::abs(delta.y) <= radius * 0.25;
            best.inferredVertical = !best.inferredHorizontal && std::abs(delta.x) <= radius * 0.25;
            if (best.inferredHorizontal || best.inferredVertical) {
                best.guideLineStartUV = *strokeStart;
                best.guideLineEndUV = best.snappedUV;
            }
        }
    }
    return best;
}

double Viewport3D::worldPickRadiusMm() const {
    // Logical pixels, independent of Retina scaling. The kernel expands vertices by 1.25.
    constexpr double radiusPx = 6.4;
    return std::max(1e-3, radiusPx * 2 * camDistance_ * std::tan(kFovDeg * kPi / 360) / std::max(1, height()));
}

std::vector<PickHit> Viewport3D::hitsAt(const QPoint& pos, PickPurpose purpose) const {
    const bool camera = purpose == PickPurpose::Camera;
    const bool projection = purpose == PickPurpose::SketchProjection;
    const bool activation = purpose == PickPurpose::Activation;
    const auto filter = camera || projection || activation ? SelectionFilterKind::NoFilter : effectiveSelectionFilter();
    if (filter == SelectionFilterKind::DatumOnly) return {};

    const auto* work = contextWorkComponent(partDoc_, assyDoc_, contextAssyDoc_, contextWorkCompTag_);
    const bool checkPeerOcclusion = work && purpose == PickPurpose::Select && !effectiveContextPeersSeeThru() &&
        renderStyle_ != RenderStyleMode::Wireframe;
    const auto ray = screenToWorldRay(pos);
    const auto clip = sectionClip(*this);
    std::vector<PickClipPlane> worldClipPlanes;
    if (clip) worldClipPlanes.push_back(*clip);
    const auto [rayTMin, rayTMax] = cameraRayBounds(ray, camForward_, camDistance_, orthographic_);
    const double radius = worldPickRadiusMm();
    const bool allowFaces = filter == SelectionFilterKind::NoFilter || filter == SelectionFilterKind::FaceOnly ||
                            filter == SelectionFilterKind::SolidBody;
    const bool allowEdges = filter == SelectionFilterKind::NoFilter || filter == SelectionFilterKind::EdgeOnly ||
                            sketchPickTarget_ == SketchPickTarget::Origin;
    const bool allowVerts = !camera && !projection &&
        (filter == SelectionFilterKind::NoFilter || filter == SelectionFilterKind::VertexPoint);
    const bool checkOcclusion = (allowEdges || allowVerts) && !camera && !projection &&
        purpose != PickPurpose::QuickPick && renderStyle_ != RenderStyleMode::Wireframe &&
        renderStyle_ != RenderStyleMode::TranslucentXRay;
    double opaqueDepth = std::numeric_limits<double>::infinity();
    double peerOpaqueDepth = std::numeric_limits<double>::infinity();
    std::vector<PickHit> hits;
    auto keepHit = [&](const PickHit& h) {
        return h.distanceAlongRay >= rayTMin && h.distanceAlongRay <= rayTMax && keepsPoint(clip, h.hitPoint);
    };
    bool cameraEdgeFallback = false;
    auto collect = [&](const PartDocument& doc, const SceneBodyObject& body, const AssemblyComponent* comp,
                       const RigidTransform& xf) {
        if (!bodyVisible(doc, body)) return;
        const bool selectable = camera || activation || doc.layers().isObjectSelectable(displayTag(doc, body));
        // Even a visible, non-selectable plate hides edges. Test its faces without offering them.
        const bool occluder = checkOcclusion && bodyOccludes(doc, body, comp, renderStyle_, isInSketchTask());
        if (!selectable && !occluder) return;
        const bool faces = !cameraEdgeFallback && ((selectable && allowFaces) || occluder);
        const bool edges = selectable && allowEdges && (!camera || cameraEdgeFallback);
        const bool vertices = selectable && allowVerts;
        auto candidates = comp || body.bodyTag == partMoveBodyTag_
            ? Tessellator::pickBodyTransformed(body.bodyTag, comp ? comp->instanceTag : kNullTag,
                comp ? comp->instanceName : body.name, body.brep, body.mesh, xf, ray, radius,
                faces, edges, vertices, worldClipPlanes, rayTMin)
            : Tessellator::pickBody(body.bodyTag, body.name, body.brep, body.mesh, ray, radius,
                faces, edges, vertices, worldClipPlanes, rayTMin);
        for (auto& h : candidates) {
            if (!keepHit(h)) continue;
            if (h.kind == SubshapeKind::Face) {
                if (occluder) opaqueDepth = std::min(opaqueDepth, h.distanceAlongRay);
                if (!allowFaces) continue;
            }
            if (selectable) hits.push_back(std::move(h));
        }
    };
    auto visitScene = [&] {
        if (assyDoc_) {
            for (const auto& comp : assyDoc_->components()) {
                if (!componentVisible(*assyDoc_, comp)) continue;
                const auto xf = assyDoc_->displayWorldTransform(comp);
                for (const auto& body : comp.part->activeBodies()) collect(*comp.part, body, &comp, xf);
            }
        } else if (partDoc_) {
            for (const auto& body : partDoc_->activeBodies()) collect(*partDoc_, body, nullptr, partPlacement(body.bodyTag));
            if (!work || !(camera || activation || checkPeerOcclusion)) return;
            visitContextPeerBodies(contextAssyDoc_, work, [&](const AssemblyComponent& peer, const SceneBodyObject& body,
                                                               const RigidTransform& placement) {
                if (camera || activation) {
                    collect(*peer.part, body, &peer, placement);
                    return;
                }
                // Peer faces block all regular work-part picks, even with a faces-only filter.
                if (!bodyOccludes(*peer.part, body, &peer, renderStyle_, isInSketchTask())) return;
                const auto faces = Tessellator::pickBodyTransformed(body.bodyTag, peer.instanceTag, peer.instanceName,
                    body.brep, body.mesh, placement, ray, radius, true, false, false, worldClipPlanes, rayTMin);
                for (const auto& h : faces) {
                    if (h.kind == SubshapeKind::Face && keepHit(h))
                        peerOpaqueDepth = std::min(peerOpaqueDepth, h.distanceAlongRay);
                }
            });
        }
    };
    visitScene();
    if (camera && hits.empty()) {
        cameraEdgeFallback = true;
        visitScene();
    }

    // Accommodate sloped faces while limiting depth bias even at a distant zoom.
    const double bias = std::min(0.5, radius * 0.35);
    auto detail = [](const PickHit& h) { return h.kind == SubshapeKind::Edge || h.kind == SubshapeKind::Vertex; };
    if (checkOcclusion) {
        std::erase_if(hits, [&](const PickHit& h) { return detail(h) && h.distanceAlongRay > opaqueDepth + bias; });
    }
    if (checkPeerOcclusion) {
        std::erase_if(hits, [&](const PickHit& h) { return h.distanceAlongRay > peerOpaqueDepth + bias; });
    }
    const bool direction = !camera && !projection && !activation && pickingDirection();
    auto depth = [&](const PickHit& h) {
        // Pixel rounding can place a connected edge slightly closer than its
        // vertex. Restore vertex priority after visibility/occlusion testing.
        if (direction && h.kind == SubshapeKind::Vertex) return h.distanceAlongRay - 2 * bias;
        return h.distanceAlongRay - (detail(h) ? bias : 0.0);
    };
    std::stable_sort(hits.begin(), hits.end(), [&](const PickHit& a, const PickHit& b) {
        return depth(a) < depth(b);
    });
    if (camera || projection || activation || direction ||
        (filter != SelectionFilterKind::NoFilter && filter != SelectionFilterKind::SolidBody)) return hits;
    std::vector<PickHit> bodies;
    std::set<std::pair<SafeTag, SafeTag>> seen;
    for (const auto& hit : hits) {
        if (hit.kind != SubshapeKind::Face || !seen.emplace(hit.componentInstanceTag, hit.objectTag).second) continue;
        const auto* b = resolveHitSceneBody(partDoc_, assyDoc_, hit, nullptr, nullptr);
        if (!b) continue;
        auto candidate = hit;
        candidate.kind = b->isSheet ? SubshapeKind::Shell : SubshapeKind::Solid;
        candidate.subshapeIndex = 1;
        candidate.displayLabel = b->name + (b->isSheet ? " - 片体" : " - 实体");
        bodies.push_back(std::move(candidate));
    }
    if (filter == SelectionFilterKind::SolidBody) return bodies;
    hits.insert(hits.end(), bodies.begin(), bodies.end());
    return hits;
}

void Viewport3D::selectPickedRef(const TopoRef& ref, bool toggle) {
    if (!toggle) selectedRefs_.clear();
    const auto it = std::find_if(selectedRefs_.begin(), selectedRefs_.end(),
                                 [&](const auto& r) { return sameTopoRefIdentity(r, ref); });
    if (it == selectedRefs_.end()) selectedRefs_.push_back(ref);
    else if (toggle) selectedRefs_.erase(it);
    syncSelectionChip();
    emit entityPicked(ref, toggle);
}

void Viewport3D::alignWcsToSelection() {
    if (selectedRefs_.empty()) return;
    const auto& ref = selectedRefs_.back();
    PickHit hit;
    hit.objectTag = ref.sceneBodyTag ? ref.sceneBodyTag : ref.bodyFeatureTag;
    hit.componentInstanceTag = ref.componentInstanceTag;
    RigidTransform placement;
    const auto* body = resolveHitSceneBody(partDoc_, assyDoc_, hit, &placement, nullptr);
    if (!body || body->brep.isNull()) return;
    if (!assyDoc_) placement = partPlacement(body->bodyTag);
    CoordinateSystem frame = wcsFrame();
    if (ref.kind == SubshapeKind::Face) {
        const int idx = body->brep.resolveFaceRef(ref);
        if (idx < 1) return;
        const auto face = body->brep.inspectFace(idx);
        if (face.kind != AnalyticSurfaceKind::Plane && face.kind != AnalyticSurfaceKind::Cylinder) return;
        const auto& c = face.localFrame;
        frame = {placement.applyPoint(c.origin), placement.applyVector(c.xAxis),
                 placement.applyVector(c.yAxis), placement.applyVector(c.zAxis)};
    } else if (ref.kind == SubshapeKind::Edge) {
        const int idx = body->brep.resolveEdgeRef(ref);
        if (idx < 1) return;
        const auto edge = body->brep.inspectEdge(idx);
        frame.origin = placement.applyPoint(edge.midPt);
        frame.xAxis = placement.applyVector(edge.midTangent).normalized();
        Vec3 up = frame.zAxis;
        if (std::abs(up.dot(frame.xAxis)) > 0.99) up = frame.yAxis;
        frame.yAxis = up.cross(frame.xAxis).normalized();
        frame.zAxis = frame.xAxis.cross(frame.yAxis).normalized();
    } else if (ref.kind == SubshapeKind::Vertex) {
        const int idx = body->brep.resolveVertexRef(ref);
        if (idx < 1) return;
        frame.origin = placement.applyPoint(body->brep.vertexPoint(idx));
    } else {
        return;
    }
    if (partDoc_) partDoc_->pushUndoMark("对齐工作坐标系");
    setWcsVisible(true);
    setWcsFrame(frame);
}

void Viewport3D::quickPickHeld() {
    if (!(QGuiApplication::mouseButtons() & Qt::LeftButton)) return;
    const auto hits = hitsAt(pressMousePos_, PickPurpose::QuickPick);
    // A filter can leave just one occluded edge or vertex and exclude its occluding face.
    if (hits.size() >= 2 || (hits.size() == 1 && hitsAt(pressMousePos_).empty())) {
        boxSelecting_ = false;
        consumeLeftRelease_ = true;
        showQuickPickMenu(mapToGlobal(pressMousePos_), hits, QGuiApplication::keyboardModifiers().testFlag(Qt::ControlModifier));
    }
}

Vec3 Viewport3D::resolveOrbitPivotAt(const QPoint& pos) const {
    if (rotateAboutCursor_ && !isInSketchTask()) {
        const auto hits = hitsAt(pos, PickPurpose::Camera);
        if (!hits.empty()) return hits.front().hitPoint;
    }
    return camTarget_;
}

void Viewport3D::beginOrbit(const QPoint& pos, bool forceLinearRoll) {
    orbiting_ = true;
    orbitPivotWorld_ = resolveOrbitPivotAt(pos);
    orbitLinearRollMode_ = forceLinearRoll;
    const QPointF center(width() * 0.5, height() * 0.5);
    const double distFromCenter = std::hypot(pos.x() - center.x(), pos.y() - center.y());
    orbitScreenRollMode_ = forceLinearRoll || distFromCenter > virtualTrackballRadiusPx();
    setCursor(Qt::ClosedHandCursor);
    update();
}

void Viewport3D::setTrackpadNavigationMode(bool enabled) {
    if (trackpadNavigationMode_ == enabled) return;
    trackpadNavigationMode_ = enabled;
    emit trackpadNavigationModeChanged(enabled);
}

void Viewport3D::resetCameraDrag() {
    orbiting_ = panning_ = rightPanning_ = zoomDragging_ = false;
    orbitScreenRollMode_ = orbitLinearRollMode_ = false;
}

void Viewport3D::applyOrbitScreenXY(double dxPx, double dyPx, const Vec3& pivotWorld) {
    const auto cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const auto yaw = RigidTransform::axisAngle(pivotWorld, cb.up, -dxPx * 0.0075);
    const auto pitch = RigidTransform::axisAngle(pivotWorld, yaw.applyVector(cb.right), -dyPx * 0.0075);
    const auto rotation = pitch.compose(yaw);
    camForward_ = rotation.applyVector(cb.fwd).normalized();
    Vec3 nextUp = rotation.applyVector(cb.up);
    nextUp = nextUp - camForward_ * nextUp.dot(camForward_);
    camUp_ = nextUp.lengthSq() > 1e-12 ? nextUp.normalized() : cb.up;
    camTarget_ = rotation.applyPoint(cb.eye) + camForward_ * camDistance_;
    update();
}

void Viewport3D::applyScreenNormalRoll(double clockwiseRadians, const Vec3& pivotWorld) {
    const auto cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const auto rotation = RigidTransform::axisAngle(pivotWorld, cb.fwd, -clockwiseRadians);
    camForward_ = cb.fwd;
    Vec3 nextUp = rotation.applyVector(cb.up);
    nextUp = nextUp - camForward_ * nextUp.dot(camForward_);
    if (nextUp.lengthSq() > 1e-12) camUp_ = nextUp.normalized();
    camTarget_ = rotation.applyPoint(cb.eye) + camForward_ * camDistance_;
    update();
}

void Viewport3D::applyPanScreenXY(double dxPx, double dyPx) {
    const auto cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const double halfH = orthographic_ ? cb.orthoHalfH : camDistance_ * cb.tanHalfFov;
    const double worldPerPx = (2.0 * halfH) / std::max(1, height());
    camTarget_ = camTarget_ - cb.right * (dxPx * worldPerPx) + cb.up * (dyPx * worldPerPx);
    update();
}

void Viewport3D::armTrackpadRollHud(const Vec3& pivot) {
    trackpadRollHudActive_ = true;
    trackpadPivotWorld_ = pivot;
    trackpadRollHudTimer_.start(360);
    update();
}

void Viewport3D::finishSketchStroke() {
    if (activeSketch_ && sketchTool_ == SketchInteractiveTool::StudioSpline && strokePointsUV_.size() >= 2) {
        if (partDoc_) partDoc_->pushUndoMark("绘制艺术样条");
        activeSketch_->addSpline(strokePointsUV_);
        reSolveActiveSketch();
    }
    pendingSketchCurveId_ = 0;
    strokePointsUV_.clear();
    updateSketchDynamicInputBoxes(sketchTool_, isInSketchTask(), strokePointsUV_, currentSnap_.snappedUV,
                                 lastMousePos_, width(), height(), dynInput1_, dynInput2_, true);
    update();
}

void Viewport3D::drawNurbsPoleCage(QPainter& painter) const {
    const auto& pal = hudPalette_;
    if (!nurbsCage_) return;
    const auto& grid = *nurbsCage_;
    std::vector<std::optional<QPointF>> screen;
    screen.reserve(grid.poles.size());
    for (const Vec3& pole : grid.poles) {
        bool visible;
        const auto point = worldToScreen(pole, &visible);
        screen.push_back(visible ? std::optional(point) : std::nullopt);
    }
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing);
    auto drawFamily = [&](int rows, int columns, int rowStride, int columnStride, QColor color) {
        painter.setPen(QPen(color, 1.5, Qt::DashLine));
        for (int row = 0; row < rows; ++row) {
            QPolygonF line;
            for (int column = 0; column < columns; ++column) {
                const auto& pt = screen[row * rowStride + column * columnStride];
                if (pt) line << *pt;
                else { painter.drawPolyline(line); line.clear(); }
            }
            painter.drawPolyline(line);
        }
    };
    drawFamily(grid.vCount, grid.uCount, 1, grid.vCount, pal.slot1);
    drawFamily(grid.uCount, grid.vCount, grid.vCount, 1, pal.slot2);
    painter.setPen(QPen(pal.borderStrong, 1));
    painter.setBrush(pal.slot1Bg);
    const int active = draggingPoleIndex_ >= 0 ? draggingPoleIndex_ : hoveredPoleIndex_;
    for (int i = 0; i < static_cast<int>(screen.size()); ++i) {
        if (screen[i] && i != active) painter.drawEllipse(*screen[i], 5.5, 5.5);
    }
    if (active >= 0 && screen[active]) {
        painter.setBrush(pal.warning);
        painter.drawEllipse(*screen[active], 5.5, 5.5);
    }
    painter.restore();
}

int Viewport3D::nurbsPoleAt(const QPoint& pos) const {
    if (!nurbsCage_) return -1;
    int best = -1;
    double bestDistSq = 100.0;
    for (int i = 0; i < static_cast<int>(nurbsCage_->poles.size()); ++i) {
        bool visible;
        const QPointF delta = worldToScreen(nurbsCage_->poles[i], &visible) - QPointF(pos);
        const double distSq = QPointF::dotProduct(delta, delta);
        if (!visible || distSq > bestDistSq) continue;
        if (distSq == bestDistSq && best >= 0 &&
            (nurbsCage_->poles[i] - nurbsCage_->poles[best]).dot(camForward_) >= 0.0) continue;
        best = i;
        bestDistSq = distSq;
    }
    return best;
}

void Viewport3D::mousePressEvent(QMouseEvent* event) {
    setFocus();
    const QPoint pos = event->position().toPoint();
    const auto mods = event->modifiers();
    lastMousePos_ = pos;
    cancelledButtons_.setFlag(event->button(), false);
    resetCursorBadge();
    update();
    quickPickHoldTimer_->stop();
    if (event->buttons() == Qt::LeftButton && !(mods & Qt::AltModifier) &&
        (pinClearRect_.contains(pos) || importCardRect_.contains(pos))) {
        cancelledButtons_.setFlag(Qt::LeftButton);
        if (pinClearRect_.contains(pos)) clearPinnedMeasurements();
        else if (importDetailsRect_.contains(pos)) {
            const auto detail = importProgress_.detailError;
            emit importErrorDetailsRequested(detail);
        } else if (importActionRect_.contains(pos)) {
            if (importProgress_.failed || importProgress_.finished) clearImportProgressState();
            else requestImportCancel();
        }
        event->accept();
        return;
    }
    // While constructing a second vector, allow picking the first arrow's
    // anchor or the geometry beneath its shaft as the next reference.
    if (!pickingDirection() && event->buttons() == Qt::LeftButton &&
        event->modifiers() == Qt::NoModifier && !liveArrowAt(pos).isEmpty()) {
        // Both releases in a double-click must bypass model selection, which could replace this live overlay.
        cancelledButtons_.setFlag(Qt::LeftButton);
        event->accept();
        return;
    }
    if (event->buttons() == Qt::RightButton) {
        for (const auto& label : pinLabelHits_) {
            if (!label.rect.contains(pos)) continue;
            const int id = label.id;
            const QString value = label.value;
            cancelledButtons_.setFlag(Qt::RightButton);
            QMenu menu(this);
            auto* copy = menu.addAction(QStringLiteral("复制数值"));
            auto* unpin = menu.addAction(QStringLiteral("取消固定"));
            auto* clear = menu.addAction(QStringLiteral("清除全部固定标注"));
            const auto* action = menu.exec(event->globalPosition().toPoint());
            if (action == copy) QGuiApplication::clipboard()->setText(value);
            else if (action == unpin) unpinMeasurement(id);
            else if (action == clear) clearPinnedMeasurements();
            event->accept();
            return;
        }
    }
    if (event->button() == Qt::MiddleButton || (event->buttons() & Qt::MiddleButton)) {
        if (event->button() == Qt::MiddleButton) mb2PressPos_ = pos;
        resetCameraDrag();
        rightPressPending_ = radialMenuActive_ = boxSelecting_ = false;
        if (event->buttons() & Qt::LeftButton) {
            consumeLeftRelease_ = true;
            triadHandle_ = draggingSketchPointId_ = draggingSketchDimId_ = 0;
            draggingManipulator_ = false;
            draggingPoleIndex_ = -1;
        }
        if ((mods & Qt::AltModifier) || ((mods & Qt::ControlModifier) && (mods & Qt::ShiftModifier))) {
            beginOrbit(pos, true);
        } else if ((mods & Qt::ShiftModifier) || (event->buttons() & Qt::RightButton)) {
            panning_ = true;
            setCursor(Qt::SizeAllCursor);
        } else if ((mods & Qt::ControlModifier) || (event->buttons() & Qt::LeftButton)) {
            zoomDragging_ = true;
            setCursor(Qt::SizeVerCursor);
        } else {
            beginOrbit(pos);
        }
        update();
        return;
    }

    if (event->button() == Qt::RightButton) {
        // Some platforms deliver a two-finger press as an ordinary mouse click.
        // Keep the press-time device and modifier choice for the entire drag.
        const bool touchpad = event->device() && event->device()->type() == QInputDevice::DeviceType::TouchPad;
        rightDragPans_ = (trackpadNavigationMode_ || touchpad) && !(mods & (Qt::ControlModifier | Qt::MetaModifier));
        if (!rightDragPans_ && isInSketchTask() && (!strokePointsUV_.empty() || pendingSketchCurveId_)) {
            finishSketchStroke();
            return;
        }
        rightPressPending_ = true;
        rightPressPos_ = pos;
        radialMenuActive_ = false;
        radialHoverSector_ = -1;
        return;
    }

    if (event->button() == Qt::LeftButton) {
        pressMousePos_ = pos;
        consumeLeftRelease_ = false;
        if (mods & Qt::AltModifier) {
            boxSelecting_ = false;
            if (mods & Qt::ShiftModifier) {
                panning_ = true;
                setCursor(Qt::SizeAllCursor);
                update();
            } else {
                beginOrbit(pos, mods.testFlag(Qt::ControlModifier));
            }
            return;
        }
    }
    if (event->button() != Qt::LeftButton) {
        QOpenGLWidget::mousePressEvent(event);
        return;
    }

    // 1. Top-Right Interactive ViewCube Click
    if (handleViewCubeClick(pos)) {
        consumeLeftRelease_ = true;
        return;
    }

    draggingPoleIndex_ = nurbsPoleAt(pos);
    if (draggingPoleIndex_ >= 0) {
        hoveredPoleIndex_ = draggingPoleIndex_;
        consumeLeftRelease_ = true;
        setCursor(Qt::ClosedHandCursor);
        update();
        return;
    }

    for (auto target : {TriadTarget::Assembly, TriadTarget::Part, TriadTarget::Wcs}) {
        if (target == TriadTarget::Wcs && !wcsDynamicsActive_) continue;
        const int handle = hitTestTriad(pos, target);
        if (!handle) continue;
        dragTarget_ = target;
        triadHandle_ = handle;
        dragStartFrame_ = *triadFrame(target);
        if (target == TriadTarget::Part) dragStartXf_ = partMoveDeltaXf_;
        if (target == TriadTarget::Assembly) dragStartXf_ = assyDoc_->findComponent(assyMoveCompTag_)->transform;
        if (target == TriadTarget::Wcs && partDoc_) partDoc_->pushUndoMark("移动工作坐标系");
        setCursor(Qt::ClosedHandCursor);
        return;
    }

    // 3. 3D Manipulator Arrow Drag Start
    if (!pickingDirection() && hitTestManipulator(pos)) {
        draggingManipulator_ = true;
        manipDragStartVal_ = manipulator_.currentValue;
        setCursor(Qt::SizeVerCursor);
        return;
    }

    // 4. Interactive In-Viewport 2D Sketch Task Tools
    if (isInSketchTask() && activeSketch_) {
        const double pickTolMm = worldPickRadiusMm();

        // Allow dragging existing SketchDimension labels when not mid-stroke
        if (!pendingSketchCurveId_ && strokePointsUV_.empty() &&
            (sketchTool_ == SketchInteractiveTool::SelectAndDrag ||
             sketchTool_ == SketchInteractiveTool::RapidDimensionSmart ||
             sketchTool_ == SketchInteractiveTool::AddLinearDimension ||
             sketchTool_ == SketchInteractiveTool::AddRadiusDiameterDim ||
             sketchTool_ == SketchInteractiveTool::PickConstraintEntities)) {
            draggingSketchDimId_ = sketchDimensionAt(pos);
            if (draggingSketchDimId_) {
                setCursor(Qt::ClosedHandCursor);
                update();
                return;
            }
        }

        // 3D Edge / Face Projection into Active Sketch
        if (sketchTool_ == SketchInteractiveTool::SketchProject3D) {
            const auto hits = hitsAt(pos, PickPurpose::SketchProjection);
            if (!hits.empty()) {
                const PickHit& hit = hits.front();
                const SceneBodyObject* sb = resolveHitSceneBody(partDoc_, nullptr, hit, nullptr, nullptr);
                if (sb && !sb->brep.isNull()) {
                    if (hit.kind == SubshapeKind::Edge) {
                        if (partDoc_) partDoc_->pushUndoMark("投影三维边到草图");
                        const int cid = SketchSolverAndTools::project3DEdgeIntoSketch(
                            *activeSketch_, sb->brep, hit.subshapeIndex);
                        if (cid > 0) {
                            reSolveActiveSketch();
                            emit statusPromptRequested(QStringLiteral("已将三维边 #%1 投影至当前草图").arg(hit.subshapeIndex));
                        }
                    } else if (hit.kind == SubshapeKind::Face) {
                        if (partDoc_) partDoc_->pushUndoMark("投影三维面环到草图");
                        const auto cids = SketchSolverAndTools::project3DFaceLoopsIntoSketch(
                            *activeSketch_, sb->brep, hit.subshapeIndex);
                        if (!cids.empty()) {
                            reSolveActiveSketch();
                            emit statusPromptRequested(
                                QStringLiteral("已将三维面 #%1 的 %2 条边界投影至当前草图")
                                    .arg(hit.subshapeIndex)
                                    .arg(cids.size()));
                        }
                    }
                }
            }
            update();
            return;
        }

        const bool useStrokeRef = !strokePointsUV_.empty() && isDynamicInputSketchTool(sketchTool_);
        const std::optional<Vec2> strokeStart = useStrokeRef
            ? std::optional<Vec2>(strokePointsUV_.back())
            : std::nullopt;
        currentSnap_ = sketchSnapAt(screenToSketchUV(pos), strokeStart);
        const Vec2 uv = currentSnap_.snappedUV;

        auto ensurePointId = [&](const Vec2& pUV, int snappedPtId) -> int {
            if (snappedPtId > 0 && activeSketch_->findPoint(snappedPtId) != nullptr) {
                return snappedPtId;
            }
            return activeSketch_->addPoint(pUV);
        };

        switch (sketchTool_) {
        case SketchInteractiveTool::SelectAndDrag: {
            draggingSketchPointId_ = 0;
            double bestD = pickTolMm * 1.4;
            for (const auto& pt : activeSketch_->points()) {
                if (pt.fixed) continue;
                const double d = (pt.pos - uv).length();
                if (d < bestD) {
                    bestD = d;
                    draggingSketchPointId_ = pt.id;
                }
            }
            if (draggingSketchPointId_ == 0) {
                quickPickHoldTimer_->start();
                const int hitCv = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 1.8, false);
                if (hitCv > 0) {
                    if (!(event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier))) {
                        pickedSketchEntities_.clear();
                    }
                    const std::pair<int, bool> entry{hitCv, false};
                    auto it = std::find(pickedSketchEntities_.begin(), pickedSketchEntities_.end(), entry);
                    if (it != pickedSketchEntities_.end()) {
                        pickedSketchEntities_.erase(it);
                    } else {
                        pickedSketchEntities_.push_back(entry);
                    }
                    emit sketchConstraintEntitiesPicked(pickedSketchEntities_);
                } else {
                    const int region = regionAtUV(activeSketchRegions_, screenToSketchUV(pos), 0);
                    if (region) {
                        quickPickHoldTimer_->stop();
                        if (!(event->modifiers() & Qt::ControlModifier)) pickedSketchEntities_.clear();
                        selectSketchRegion({activeSketchFeatTag_, region}, event->modifiers().testFlag(Qt::ControlModifier));
                    } else {
                        boxSelecting_ = true;
                        boxCurrentPos_ = pos;
                    }
                }
            }
            break;
        }
        case SketchInteractiveTool::PickConstraintEntities: {
            int hitPt = 0;
            double bestPtD = pickTolMm * 1.6;
            for (const auto& pt : activeSketch_->points()) {
                const double d = (pt.pos - screenToSketchUV(pos)).length();
                if (d < bestPtD) {
                    bestPtD = d;
                    hitPt = pt.id;
                }
            }
            std::pair<int, bool> target{0, false};
            if (hitPt > 0) {
                target = {hitPt, true};
            } else {
                const int hitCv = findNearestSketchCurve(*activeSketch_, screenToSketchUV(pos), pickTolMm * 2.0, false);
                if (hitCv > 0) {
                    target = {hitCv, false};
                }
            }

            if (target.first > 0) {
                auto it = std::find(pickedSketchEntities_.begin(), pickedSketchEntities_.end(), target);
                if (it != pickedSketchEntities_.end()) {
                    pickedSketchEntities_.erase(it);
                } else {
                    pickedSketchEntities_.push_back(target);
                }
                emit sketchConstraintEntitiesPicked(pickedSketchEntities_);
                emit statusPromptRequested(
                    QStringLiteral("已选 %1 个草图约束对象（琥珀色=对象1，竹青色=对象2）").arg(pickedSketchEntities_.size()));
            } else {
                boxSelecting_ = true;
                boxCurrentPos_ = pos;
            }
            break;
        }
        case SketchInteractiveTool::QuickTrim: {
            if (SketchSolverAndTools::quickTrimAt(*activeSketch_, uv, pickTolMm * 1.5)) {
                reSolveActiveSketch();
                emit statusPromptRequested(QStringLiteral("快速修剪已打断并移除曲线子段"));
            }
            break;
        }
        case SketchInteractiveTool::ProfileContinuous: {
            if (strokePointsUV_.empty()) {
                strokePointsUV_.push_back(uv);
            } else {
                const Vec2 prevUV = strokePointsUV_.back();
                if ((uv - prevUV).length() > 1e-3) {
                    int p1 = 0;
                    for (const auto& pt : activeSketch_->points()) {
                        if ((pt.pos - prevUV).length() < 1e-3) { p1 = pt.id; break; }
                    }
                    if (p1 == 0) p1 = activeSketch_->addPoint(prevUV);
                    const int p2 = ensurePointId(uv, currentSnap_.targetPointId);
                    const int cid = activeSketch_->addLine(p1, p2);
                    if (currentSnap_.inferredHorizontal) {
                        activeSketch_->addConstraint(SketchConstraint{0, SketchConstraintKind::Horizontal, cid, 0, 0, false, false});
                    } else if (currentSnap_.inferredVertical) {
                        activeSketch_->addConstraint(SketchConstraint{0, SketchConstraintKind::Vertical, cid, 0, 0, false, false});
                    }
                    reSolveActiveSketch();
                    if ((uv - strokePointsUV_.front()).length() < 1e-3 && strokePointsUV_.size() >= 2) {
                        strokePointsUV_.clear();
                    } else {
                        strokePointsUV_.push_back(uv);
                    }
                }
            }
            break;
        }
        case SketchInteractiveTool::Line: {
            if (strokePointsUV_.empty()) {
                strokePointsUV_.push_back(uv);
            } else {
                const Vec2 a = strokePointsUV_.front();
                if ((uv - a).length() > 1e-3) {
                    int p1 = 0;
                    for (const auto& pt : activeSketch_->points()) {
                        if ((pt.pos - a).length() < 1e-3) { p1 = pt.id; break; }
                    }
                    if (p1 == 0) p1 = activeSketch_->addPoint(a);
                    const int p2 = ensurePointId(uv, currentSnap_.targetPointId);
                    const int cid = activeSketch_->addLine(p1, p2);
                    if (currentSnap_.inferredHorizontal) {
                        activeSketch_->addConstraint(SketchConstraint{0, SketchConstraintKind::Horizontal, cid, 0, 0, false, false});
                    } else if (currentSnap_.inferredVertical) {
                        activeSketch_->addConstraint(SketchConstraint{0, SketchConstraintKind::Vertical, cid, 0, 0, false, false});
                    }
                    strokePointsUV_.clear();
                    reSolveActiveSketch();
                }
            }
            break;
        }
        case SketchInteractiveTool::CircleCenter: {
            if (strokePointsUV_.empty()) {
                strokePointsUV_.push_back(uv);
            } else {
                const double r = (uv - strokePointsUV_.front()).length();
                if (r > 0.2) {
                    activeSketch_->addCircle(strokePointsUV_.front(), r);
                    strokePointsUV_.clear();
                    reSolveActiveSketch();
                }
            }
            break;
        }
        case SketchInteractiveTool::SketchPoint:
            if (partDoc_) partDoc_->pushUndoMark("草图点");
            activeSketch_->addPoint(uv, false, false);
            reSolveActiveSketch();
            break;
        case SketchInteractiveTool::QuickExtend:
            if (partDoc_) partDoc_->pushUndoMark("快速延伸");
            if (SketchSolverAndTools::quickExtendAt(*activeSketch_, uv, pickTolMm * 2.0)) reSolveActiveSketch();
            break;
        case SketchInteractiveTool::MakeCorner: {
            const Vec2 raw = screenToSketchUV(pos);
            const int id = findNearestSketchCurve(*activeSketch_, raw, pickTolMm);
            const auto* c = activeSketch_->findCurve(id);
            if (!c || (c->type != SketchCurveType::LineSegment && c->type != SketchCurveType::Arc)) break;
            if (!pendingSketchCurveId_) {
                pendingSketchCurveId_ = id;
                strokePointsUV_ = {raw};
                emit statusPromptRequested(QStringLiteral("选择第二条曲线要保留的一侧"));
            } else if (pendingSketchCurveId_ != id) {
                if (partDoc_) partDoc_->pushUndoMark("制作尖角");
                if (SketchSolverAndTools::makeCorner(*activeSketch_, pendingSketchCurveId_, strokePointsUV_.front(), id, raw)) {
                    pendingSketchCurveId_ = 0;
                    strokePointsUV_.clear();
                    reSolveActiveSketch();
                } else emit statusPromptRequested(QStringLiteral("这两条曲线无法形成尖角"));
            }
            break;
        }
        case SketchInteractiveTool::EllipseCenter:
        case SketchInteractiveTool::ArcCenterEndpoints:
        case SketchInteractiveTool::Circle3Point:
        case SketchInteractiveTool::RotatedRectangle3Pt:
        case SketchInteractiveTool::Arc3Point:
            if (strokePointsUV_.size() < 2) {
                if (strokePointsUV_.empty() || (uv-strokePointsUV_.front()).length() > 1e-7) strokePointsUV_.push_back(uv);
            } else {
                if (partDoc_) partDoc_->pushUndoMark("绘制草图几何");
                if (createThreePointGeometry(sketchTool_, *activeSketch_, strokePointsUV_[0], strokePointsUV_[1], uv)) {
                    strokePointsUV_.clear();
                    reSolveActiveSketch();
                } else emit statusPromptRequested(QStringLiteral("请选择有效的第三点"));
            }
            break;
        case SketchInteractiveTool::Rectangle2Point: {
            if (strokePointsUV_.empty()) {
                strokePointsUV_.push_back(uv);
            } else {
                const Vec2 a = strokePointsUV_.front();
                if (std::abs(uv.x - a.x) > 0.2 && std::abs(uv.y - a.y) > 0.2) {
                    activeSketch_->addRectangle2Point(a, uv, true);
                    strokePointsUV_.clear();
                    reSolveActiveSketch();
                }
            }
            break;
        }
        case SketchInteractiveTool::CenterRectangle: {
            if (strokePointsUV_.empty()) {
                strokePointsUV_.push_back(uv);
            } else {
                const Vec2 c = strokePointsUV_.front();
                const double w = 2.0 * std::abs(uv.x - c.x);
                const double h = 2.0 * std::abs(uv.y - c.y);
                if (w > 0.4 && h > 0.4) {
                    activeSketch_->addCenterRectangle(c, w, h, true);
                    strokePointsUV_.clear();
                    reSolveActiveSketch();
                }
            }
            break;
        }
        case SketchInteractiveTool::ObroundSlot: {
            strokePointsUV_.push_back(uv);
            if (strokePointsUV_.size() >= 3) {
                const Vec2 a = strokePointsUV_[0];
                const Vec2 b = strokePointsUV_[1];
                const double d = std::max(4.0, 2.0 * distanceVec2ToSegment(strokePointsUV_[2], a, b));
                activeSketch_->addObroundSlot(a, b, d);
                strokePointsUV_.clear();
                reSolveActiveSketch();
            }
            break;
        }
        case SketchInteractiveTool::RegularPolygon: {
            if (strokePointsUV_.empty()) {
                strokePointsUV_.push_back(uv);
            } else {
                const Vec2 c = strokePointsUV_.front();
                const double r = (uv - c).length();
                if (r > 0.5) {
                    const double ang = std::atan2(uv.y - c.y, uv.x - c.x);
                    activeSketch_->addRegularPolygon(c, 6, r, ang);
                    strokePointsUV_.clear();
                    reSolveActiveSketch();
                }
            }
            break;
        }
        case SketchInteractiveTool::StudioSpline: {
            strokePointsUV_.push_back(uv);
            break;
        }
        case SketchInteractiveTool::SketchFillet: {
            const int hitLine = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 2.0, true);
            if (hitLine > 0) {
                if (strokePointsUV_.empty()) {
                    strokePointsUV_.push_back(Vec2{static_cast<double>(hitLine), 0.0});
                    emit statusPromptRequested(QStringLiteral("已选第一条边，请点击相邻第二条直线以创建圆角"));
                } else {
                    const int lineA = static_cast<int>(std::round(strokePointsUV_.front().x));
                    strokePointsUV_.clear();
                    if (lineA != hitLine) {
                        if (partDoc_) partDoc_->pushUndoMark("草图圆角");
                        SketchSolverAndTools::filletCorner(*activeSketch_, lineA, hitLine, 5.0);
                        reSolveActiveSketch();
                    }
                }
            }
            break;
        }
        case SketchInteractiveTool::SketchChamfer: {
            const int hitLine = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 2.0, true);
            if (hitLine > 0) {
                if (strokePointsUV_.empty()) {
                    strokePointsUV_.push_back(Vec2{static_cast<double>(hitLine), 0.0});
                    emit statusPromptRequested(QStringLiteral("已选第一条直线，请点击相邻第二条直线以创建 3×3 倒斜角"));
                } else {
                    const int lineA = static_cast<int>(std::round(strokePointsUV_.front().x));
                    strokePointsUV_.clear();
                    if (lineA != hitLine) {
                        if (partDoc_) partDoc_->pushUndoMark("草图倒斜角");
                        const auto res = SketchSolverAndTools::chamferCorner(*activeSketch_, lineA, hitLine, 3.0, 3.0);
                        reSolveActiveSketch();
                        if (res.ok()) {
                            emit statusPromptRequested(QStringLiteral("已创建草图等距倒斜角 (3.0 × 3.0 mm)"));
                        }
                    }
                }
            }
            break;
        }
        case SketchInteractiveTool::SketchOffset: {
            const int hitCurve = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 2.2, false);
            if (hitCurve > 0) {
                if (partDoc_) partDoc_->pushUndoMark("草图偏置曲线");
                const auto created = SketchSolverAndTools::offsetChain(*activeSketch_, {hitCurve}, 5.0);
                if (!created.empty()) {
                    reSolveActiveSketch();
                    emit statusPromptRequested(QStringLiteral("已生成 %1 条草图偏置曲线 (+5.0 mm)").arg(created.size()));
                }
            }
            break;
        }
        case SketchInteractiveTool::SketchMirror: {
            if (strokePointsUV_.empty()) {
                const int hitCurve = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 2.2, false);
                if (hitCurve > 0) {
                    strokePointsUV_.push_back(Vec2{static_cast<double>(hitCurve), 0.0});
                    emit statusPromptRequested(QStringLiteral("已选待镜像曲线，请点击作为对称中心线的草图直线"));
                }
            } else {
                const int mirrorLine = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 2.2, true);
                if (mirrorLine > 0) {
                    std::vector<int> srcIds{static_cast<int>(std::round(strokePointsUV_.front().x))};
                    for (const auto& [eid, isPt] : pickedSketchEntities_) {
                        if (!isPt && eid != mirrorLine &&
                            std::find(srcIds.begin(), srcIds.end(), eid) == srcIds.end()) {
                            srcIds.push_back(eid);
                        }
                    }
                    srcIds.erase(std::remove(srcIds.begin(), srcIds.end(), mirrorLine), srcIds.end());
                    strokePointsUV_.clear();
                    if (!srcIds.empty()) {
                        if (partDoc_) partDoc_->pushUndoMark("草图镜像曲线");
                        const auto created = SketchSolverAndTools::mirrorEntities(*activeSketch_, srcIds, mirrorLine);
                        if (!created.empty()) {
                            reSolveActiveSketch();
                            emit statusPromptRequested(QStringLiteral("已完成 %1 条草图曲线对称镜像").arg(created.size()));
                        }
                    }
                }
            }
            break;
        }
        case SketchInteractiveTool::RapidDimensionSmart:
        case SketchInteractiveTool::AddLinearDimension:
        case SketchInteractiveTool::AddRadiusDiameterDim: {
            SketchDimension dim;
            const Vec2 raw = screenToSketchUV(pos);
            const double hitTol = std::max(0.05, (screenToSketchUV(pos + QPoint(7, 0)) - raw).length());
            const auto* c = activeSketch_->findCurve(findNearestSketchCurve(*activeSketch_, raw, hitTol));
            if (pendingSketchCurveId_) {
                const auto placed = smartLineDimension(pos);
                if (!placed) break;
                dim = *placed;
                pendingSketchCurveId_ = 0;
            } else if (c && (c->type == SketchCurveType::Circle || c->type == SketchCurveType::Arc) &&
                       strokePointsUV_.empty()) {
                dim.kind = c->type == SketchCurveType::Circle ? SketchDimensionKind::Diameter : SketchDimensionKind::Radius;
                dim.entityA = c->id;
                dim.entityAIsPoint = false;
                dim.value = (dim.kind == SketchDimensionKind::Diameter ? 2.0 : 1.0) * c->radius;
                dim.labelOffsetUV = {c->radius + 8, c->radius + 6};
            } else if (sketchTool_ != SketchInteractiveTool::AddRadiusDiameterDim) {
                const auto* pt = activeSketch_->findPoint(currentSnap_.targetPointId);
                const bool pointHit = pt && (pt->pos - raw).length() < hitTol &&
                    (!c || !strokePointsUV_.empty() || sketchTool_ == SketchInteractiveTool::AddLinearDimension);
                if (pointHit) {
                    if (strokePointsUV_.empty()) {
                        strokePointsUV_ = {{double(pt->id), 0}, pt->pos};
                        emit statusPromptRequested(QStringLiteral("选择第二个草图点"));
                        break;
                    }
                    const auto* first = activeSketch_->findPoint(int(strokePointsUV_.front().x));
                    if (!first || first->id == pt->id) break;
                    dim.kind = SketchDimensionKind::LinearParallel;
                    dim.entityA = first->id;
                    dim.entityB = pt->id;
                    dim.value = (first->pos - pt->pos).length();
                    strokePointsUV_.clear();
                } else if (c && c->type == SketchCurveType::LineSegment && strokePointsUV_.empty()) {
                    pendingSketchCurveId_ = c->id;
                    emit statusPromptRequested(QStringLiteral("移动并点击放置尺寸，或选择另一条直线标注角度"));
                    break;
                } else break;
            } else break;
            if (partDoc_) partDoc_->pushUndoMark("标注草图尺寸");
            dim.formulaText = QString::number(dim.value, 'g', 16).toStdString();
            activeSketch_->addDimension(dim);
            reSolveActiveSketch();
            break;
        }
        case SketchInteractiveTool::SketchProject3D:
            break;
        }

        updateSketchDynamicInputBoxes(
            sketchTool_, isInSketchTask(), strokePointsUV_, currentSnap_.snappedUV,
            pos, width(), height(), dynInput1_, dynInput2_, true);
        update();
        return;
    }

    // 5. 3D Mode: Quick Pick (Shift+Left on overlapping entities) or Start Empty-Space Box / Single-Pick
    const bool quickPick = event->modifiers().testFlag(Qt::ShiftModifier);
    const auto allHits = hitsAt(pos, quickPick ? PickPurpose::QuickPick : PickPurpose::Select);
    quickPickHoldTimer_->start();
    const bool multiToggle = (event->modifiers() & Qt::ControlModifier) != 0;
    if (quickPick && (allHits.size() > 1 || (allHits.size() == 1 && hitsAt(pos).empty()))) {
        quickPickHoldTimer_->stop();
        consumeLeftRelease_ = true;
        showQuickPickMenu(event->globalPosition().toPoint(), allHits, multiToggle);
        return;
    }

    if (allHits.empty()) {
        // Pressed on empty background (or datum): start tracking rubber-band box selection immediately
        boxSelecting_ = true;
        boxCurrentPos_ = pos;
    } else {
        boxSelecting_ = false;
        boxCurrentPos_ = pos;
    }
}

void Viewport3D::dragTriad(const QPoint& pos, bool smooth) {
    if (!triadFrame(dragTarget_)) return;
    const Vec3 axis = triadAxes(dragStartFrame_, hudPalette_)[(triadHandle_ - 1) % 3].axis;
    const auto center = worldToScreen(dragStartFrame_.origin);
    const QPointF travel(pos - pressMousePos_);
    RigidTransform delta;
    if (triadHandle_ <= 3) {
        const auto dir = worldToScreen(dragStartFrame_.origin + axis * 10) - center;
        const double lengthSq = QPointF::dotProduct(dir, dir);
        if (lengthSq < 1e-6) return;
        const double mm = 10 * QPointF::dotProduct(travel, dir) / lengthSq;
        delta = RigidTransform::translation(axis * (std::round(mm * 20) / 20));
    } else {
        const QPointF a = QPointF(pressMousePos_) - center, b = QPointF(pos) - center;
        const double facing = axis.dot(camForward_);
        double angle = (travel.x() - travel.y()) * 0.01;
        if (std::abs(facing) > 0.2 && a.manhattanLength() > 8 && b.manhattanLength() > 8) {
            angle = std::atan2(a.x() * b.y() - a.y() * b.x(), QPointF::dotProduct(a, b)) * (facing >= 0 ? 1 : -1);
        }
        const double step = (dragTarget_ == TriadTarget::Assembly ? 0.5 : 5.0) * kPi / 180;
        if (!smooth || dragTarget_ == TriadTarget::Assembly) angle = std::round(angle / step) * step;
        auto pivot = dragStartFrame_.origin;
        if (dragTarget_ == TriadTarget::Assembly && assyDoc_->isExplodedViewActive())
            pivot = pivot - assyDoc_->findComponent(assyMoveCompTag_)->explosionOffset;
        delta = RigidTransform::axisAngle(pivot, axis, angle);
    }
    if (dragTarget_ == TriadTarget::Wcs) {
        setWcsFrame({delta.applyPoint(dragStartFrame_.origin), delta.applyVector(dragStartFrame_.xAxis),
                     delta.applyVector(dragStartFrame_.yAxis), delta.applyVector(dragStartFrame_.zAxis)});
    } else if (dragTarget_ == TriadTarget::Part) {
        partMoveDeltaXf_ = delta.compose(dragStartXf_);
        sectionCapDirty_ = true;
        emit partBodyMoveDragged(partMoveBodyTag_, partMoveDeltaXf_);
    } else {
        auto* comp = assyDoc_->findComponent(assyMoveCompTag_);
        comp->transform = delta.compose(dragStartXf_);
        sectionCapDirty_ = true;
        emit assemblyComponentMoved(assyMoveCompTag_, comp->transform);
    }
    update();
}

void Viewport3D::mouseMoveEvent(QMouseEvent* event) {
    const QPoint pos = event->position().toPoint();
    const QPoint delta = pos - lastMousePos_;
    lastMousePos_ = pos;
    if (event->buttons() & cancelledButtons_) return;
    int pin = 0;
    if (event->buttons() == Qt::NoButton) {
        for (const auto& hit : pinLabelHits_) {
            if (hit.rect.contains(pos)) { pin = hit.id; break; }
        }
    }
    if (pin != hoveredPinId_) { hoveredPinId_ = pin; update(); }
    if (event->buttons() == Qt::NoButton && (pin || pinClearRect_.contains(pos) || importCardRect_.contains(pos))) {
        if (hoverHit_ || cubeHoverPos_ || hoveredSketchRegion_) clearHover();
        return;
    }
    if (event->buttons() == Qt::NoButton && updateCubeHover(pos)) return;

    if (nurbsCage_ && draggingPoleIndex_ >= 0 && (event->buttons() & Qt::LeftButton)) {
        if (delta.isNull()) return;
        const auto camera = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
        auto& pole = nurbsCage_->poles[draggingPoleIndex_];
        const double depth = (pole - camera.eye).dot(camera.fwd);
        const double halfHeight = orthographic_ ? camera.orthoHalfH : std::max(0.05, depth) * camera.tanHalfFov;
        const double mmPerPixel = 2.0 * halfHeight / std::max(1, height());
        if (event->modifiers().testFlag(Qt::ShiftModifier)) {
            pole.z -= delta.y() * mmPerPixel;
        } else {
            pole = pole + (camera.right * delta.x() - camera.up * delta.y()) * mmPerPixel;
        }
        // Keep signal arguments alive if a receiver replaces or closes the cage.
        const Vec3 position = pole;
        const auto grid = *nurbsCage_;
        const int index = draggingPoleIndex_;
        emit nurbsPoleMoved(index / grid.vCount, index % grid.vCount, position, grid);
        emit cursorWorldCoordinatesChanged(position);
        update();
        return;
    }
    const int hover = event->buttons() == Qt::NoButton ? nurbsPoleAt(pos) : -1;
    if (hover != hoveredPoleIndex_) {
        hoveredPoleIndex_ = hover;
        update();
    }

    // Emit live 3D / Sketch world coordinates to Status Bar
    {
        const Ray3D r = screenToWorldRay(pos);
        if (isInSketchTask() && activeSketch_) {
            const Vec2 uv = screenToSketchUV(pos);
            emit cursorWorldCoordinatesChanged(activeSketch_->plane().toWorld(uv));
        } else if (hoverHit_.has_value()) {
            emit cursorWorldCoordinatesChanged(hoverHit_->hitPoint);
        } else {
            const Vec3 forward = camForward_.normalized();
            const Vec3 focalPt = r.origin + r.direction * ((camTarget_ - r.origin).dot(forward) / r.direction.dot(forward));
            emit cursorWorldCoordinatesChanged(focalPt);
        }
    }

    if ((pos - pressMousePos_).manhattanLength() > 5) quickPickHoldTimer_->stop();
    if (rightPanning_ && (event->buttons() & Qt::RightButton)) {
        applyPanScreenXY(delta.x(), delta.y());
        return;
    }
    if (rightPressPending_ && (event->buttons() & Qt::RightButton)) {
        const QPoint offset = pos - rightPressPos_;
        if (rightDragPans_) {
            if (offset.manhattanLength() < kRightPanThreshold) return;
            rightPanning_ = true;
            rightPressPending_ = radialMenuActive_ = false;
            radialHoverSector_ = -1;
            clearHover();
            setCursor(Qt::SizeAllCursor);
            applyPanScreenXY(offset.x(), offset.y());
            return;
        }
        if (offset.manhattanLength() >= kRadialThreshold) radialMenuActive_ = true;
        radialHoverSector_ = radialSector(offset);
        update();
        return;
    }

    if (orbiting_) {
        const auto leftRollMods = Qt::ControlModifier | Qt::AltModifier;
        const bool directRoll = orbitLinearRollMode_ ||
            ((event->buttons() & Qt::MiddleButton) && (event->modifiers() & Qt::AltModifier)) ||
            ((event->buttons() & Qt::LeftButton) && (event->modifiers() & leftRollMods) == leftRollMods);
        if (directRoll) {
            orbitScreenRollMode_ = true;
            applyScreenNormalRoll(delta.x() * 0.008, orbitPivotWorld_);
        } else if (orbitScreenRollMode_) {
            const QPointF center(width() * 0.5, height() * 0.5);
            const QPointF a = QPointF(pos - delta) - center;
            const QPointF b = QPointF(pos) - center;
            if (QPointF::dotProduct(a, a) > 16.0 && QPointF::dotProduct(b, b) > 16.0) {
                const double cwAngle = std::atan2(a.x() * b.y() - a.y() * b.x(), QPointF::dotProduct(a, b));
                applyScreenNormalRoll(cwAngle, orbitPivotWorld_);
            } else {
                applyScreenNormalRoll(delta.x() * 0.008, orbitPivotWorld_);
            }
        } else {
            applyOrbitScreenXY(delta.x(), delta.y(), orbitPivotWorld_);
        }
        return;
    }

    if (zoomDragging_) {
        camDistance_ = std::clamp(camDistance_ * std::exp(delta.y() * 0.012), 2.0, 80000.0);
        update();
        return;
    }

    if (panning_) {
        applyPanScreenXY(delta.x(), delta.y());
        return;
    }

    if (triadHandle_ != 0) {
        dragTriad(pos, event->modifiers().testFlag(Qt::ShiftModifier));
        return;
    }

    if (draggingManipulator_ && manipulator_.visible) {
        const Vec3 dir = manipulator_.direction.normalized();
        const QPointF p0 = worldToScreen(manipulator_.origin);
        const QPointF pUnit = worldToScreen(manipulator_.origin + dir * 10.0);
        const QPointF screenAxis = pUnit - p0;
        const double pxPer10Mm = std::hypot(screenAxis.x(), screenAxis.y());
        if (pxPer10Mm > 1e-3) {
            const QPointF totalDrag(pos - pressMousePos_);
            const double projPx = (totalDrag.x() * screenAxis.x() + totalDrag.y() * screenAxis.y()) / pxPer10Mm;
            const double deltaMm = (projPx / pxPer10Mm) * 10.0;
            manipulator_.currentValue = std::round((manipDragStartVal_ + deltaMm) * 20.0) / 20.0;
            if (onCanvasInput_ && !onCanvasInput_->hasFocus()) {
                onCanvasInput_->setText(QString::number(manipulator_.currentValue, 'f', 2));
            }
            emit manipulatorDragged(manipulator_.parameterKey, manipulator_.currentValue);
            update();
        }
        return;
    }

    // Sketch Task Live Snap (with 3D Background), Dimension Drag, Point Drag, Box Select & Dynamic Input
    if (isInSketchTask() && activeSketch_) {
        const double pickTolMm = worldPickRadiusMm();
        const Vec2 rawUV = screenToSketchUV(pos);
        const int hovered = regionAtUV(activeSketchRegions_, rawUV, 0);
        hoveredSketchRegion_ = hovered ? std::optional(RegionKey{activeSketchFeatTag_, hovered}) : std::nullopt;

        if (draggingSketchDimId_ > 0 && (event->buttons() & Qt::LeftButton)) {
            if (SketchDimension* dim = activeSketch_->findDimension(draggingSketchDimId_)) {
                Vec2 a{0, 0}, b{0, 0};
                bool hasTwo = false;
                if (computeDimensionAnchors(*activeSketch_, *dim, a, b, hasTwo)) {
                    dim->labelOffsetUV = rawUV - (a + b) * 0.5;
                    update();
                    return;
                }
            }
        }

        if (draggingSketchPointId_ > 0 && (event->buttons() & Qt::LeftButton)) {
            if (auto* pt = activeSketch_->findPoint(draggingSketchPointId_)) {
                pt->pos = rawUV;
                reSolveActiveSketch();
                return;
            }
        }

        if (boxSelecting_ && (event->buttons() & Qt::LeftButton)) {
            boxCurrentPos_ = pos;
            update();
            return;
        }

        if (sketchTool_ == SketchInteractiveTool::QuickTrim && (event->buttons() & Qt::LeftButton)) {
            if (SketchSolverAndTools::quickTrimAt(*activeSketch_, rawUV, pickTolMm * 1.4)) {
                reSolveActiveSketch();
                return;
            }
        }

        if (sketchTool_ == SketchInteractiveTool::SketchProject3D) {
            const auto hits = hitsAt(pos, PickPurpose::SketchProjection);
            hoverHit_ = hits.empty() ? std::nullopt : std::optional<PickHit>(hits.front());
            update();
            return;
        }

        const bool useStrokeRef = !strokePointsUV_.empty() && isDynamicInputSketchTool(sketchTool_);
        const std::optional<Vec2> strokeStart = useStrokeRef
            ? std::optional<Vec2>(strokePointsUV_.back())
            : std::nullopt;
        currentSnap_ = sketchSnapAt(rawUV, strokeStart);

        updateSketchDynamicInputBoxes(
            sketchTool_, isInSketchTask(), strokePointsUV_, currentSnap_.snappedUV,
            pos, width(), height(), dynInput1_, dynInput2_, false);
        update();
        return;
    }

    // 3D Rubber-Band Box Selection Drag (> 6 px threshold when dragging with Left Button)
    if (event->buttons() & Qt::LeftButton) {
        const double dragDist = std::hypot(pos.x() - pressMousePos_.x(), pos.y() - pressMousePos_.y());
        if (boxSelecting_ || dragDist > 6.0) {
            boxSelecting_ = true;
            boxCurrentPos_ = pos;
            hoverHit_.reset();
            hoveredDatumAxis_ = {};
            hoverSnapBadge_.clear();
            update();
            return;
        }
    }

    updateModelHover(pos);
}

void Viewport3D::updateModelHover(const QPoint& pos) {
    // Hover Pre-Highlighting & Exact 3D Point Snap in 3D Mode (Part & Assembly!)
    std::optional<PickHit> nextHover;
    std::string nextBadge;
    if (effectiveSelectionFilter() != SelectionFilterKind::DatumOnly && (partDoc_ != nullptr || assyDoc_ != nullptr)) {
        auto hits = hitsAt(pos);
        if (!hits.empty()) {
            nextHover = hits.front();
            RigidTransform worldXf = RigidTransform::identity();
            const SceneBodyObject* sb = resolveHitSceneBody(partDoc_, assyDoc_, *nextHover, &worldXf, nullptr);
            if (sb && !sb->brep.isNull()) {
                if (!assyDoc_) worldXf = partPlacement(sb->bodyTag);
                nextHover->hitPoint = visibleSnapPoint(sb->brep, *nextHover, worldXf, &nextBadge);
            }
        }
    }

    QLineF nextAxis;
    if ((!nextHover || nextHover->kind == SubshapeKind::Face) && datumAxisAt(pos, &nextAxis)) {
        nextHover.reset();
        nextBadge.clear();
    }
    const auto nextRegion = modelSketchRegionAt(pos);
    if (nextRegion) { nextHover.reset(); nextBadge.clear(); }
    const bool targetChanged = nextAxis != hoveredDatumAxis_ || nextHover.has_value() != hoverHit_.has_value() ||
        (nextHover && hoverHit_ && (nextHover->componentInstanceTag != hoverHit_->componentInstanceTag ||
         nextHover->objectTag != hoverHit_->objectTag || nextHover->kind != hoverHit_->kind ||
         nextHover->subshapeIndex != hoverHit_->subshapeIndex));
    const bool regionChanged = hoveredSketchRegion_ != nextRegion;
    hoveredSketchRegion_ = nextRegion;
    if (targetChanged || regionChanged) resetCursorBadge();
    const bool changed = targetChanged || regionChanged || nextBadge != hoverSnapBadge_ ||
        (nextHover && hoverHit_ && (nextHover->hitPoint - hoverHit_->hitPoint).lengthSq() > 1e-4);
    hoveredDatumAxis_ = nextAxis;
    hoverHit_ = std::move(nextHover);
    hoverSnapBadge_ = std::move(nextBadge);
    armCursorBadge();
    if (changed || cursorBadgeReady_) update();
}

void Viewport3D::mouseReleaseEvent(QMouseEvent* event) {
    const QPoint pos = event->position().toPoint();
    quickPickHoldTimer_->stop();
    if (cancelledButtons_.testFlag(event->button())) {
        cancelledButtons_.setFlag(event->button(), false);
        return;
    }
    const auto refreshHover = qScopeGuard([&] {
        if (event->buttons() != Qt::NoButton || !canShowCursorBadge() || childAt(pos)) return;
        if (!updateCubeHover(pos)) updateModelHover(pos);
    });
    if (event->button() == Qt::MiddleButton) {
        resetCameraDrag();
        unsetCursor();
        if ((pos - mb2PressPos_).manhattanLength() <= 5) {
            if (isInSketchTask() && sketchTool_ == SketchInteractiveTool::StudioSpline && !strokePointsUV_.empty())
                finishSketchStroke();
            else emit middleButtonClicked();
        }
        update();
        return;
    }
    if (event->button() == Qt::RightButton) {
        const bool pending = rightPressPending_, radial = radialMenuActive_;
        rightPressPending_ = radialMenuActive_ = false;
        if (rightPanning_) {
            rightPanning_ = false;
            unsetCursor();
            update();
            return;
        }
        radialHoverSector_ = radialSector(pos - rightPressPos_);
        if (radial && radialHoverSector_ >= 0) {
            const auto& items = isInSketchTask() ? sketchRadial : modelRadial;
            emit radialCommandTriggered(QString::fromLatin1(items[radialHoverSector_].command));
        } else if (pending && !radial && (pos - rightPressPos_).manhattanLength() <
                   (rightDragPans_ ? kRightPanThreshold : kRadialThreshold)) {
            // A right drag can pan an unfinished sketch without ending the stroke.
            if (isInSketchTask() && (!strokePointsUV_.empty() || pendingSketchCurveId_)) {
                finishSketchStroke();
                return;
            }
            const int dimId = sketchDimensionAt(pos);
            if (dimId) {
                QMenu menu(this);
                auto* toggle = menu.addAction(QStringLiteral("驱动尺寸 ↔ 参考尺寸 (括号)"));
                if (menu.exec(mapToGlobal(pos)) == toggle && activeSketch_) {
                    if (auto* dim = activeSketch_->findDimension(dimId)) {
                        if (partDoc_) partDoc_->pushUndoMark("切换参考尺寸");
                        dim->referenceOnly = !dim->referenceOnly;
                        if (!dim->referenceOnly && dim->expressionName.empty())
                            dim->formulaText = QString::number(dim->value, 'g', 16).toStdString();
                        reSolveActiveSketch();
                    }
                }
                return;
            }
            std::optional<PickHit> top;
            const auto hits = hitsAt(pos);
            if (!hits.empty()) {
                top = hits.front();
                if (effectiveSelectionFilter() == SelectionFilterKind::SolidBody) {
                    top->kind = SubshapeKind::Solid;
                    top->subshapeIndex = 1;
                }
                const auto ref = pickRef(*top, top->kind, top->subshapeIndex);
                top->kind = ref.kind;
                if (std::none_of(selectedRefs_.begin(), selectedRefs_.end(), [&](const auto& r) { return sameTopoRefIdentity(r, ref); })) {
                    selectPickedRef(ref, false);
                }
            }
            emit contextMenuRequestedAt(mapToGlobal(pos), top);
        }
        update();
        return;
    }
    // The left button can be released first in a two-button zoom drag.
    const bool wasOrbiting = orbiting_;
    const bool wasPanning = panning_;
    const bool wasZoom = zoomDragging_;
    resetCameraDrag();
    if (event->button() == Qt::LeftButton && consumeLeftRelease_) {
        if (wasOrbiting || wasPanning || wasZoom) unsetCursor();
        if (draggingPoleIndex_ >= 0) {
            draggingPoleIndex_ = -1;
            hoveredPoleIndex_ = nurbsPoleAt(pos);
            unsetCursor();
        }
        consumeLeftRelease_ = false;
        boxSelecting_ = false;
        update();
        return;
    }
    const bool wasManip = draggingManipulator_;
    const bool wasTriad = (triadHandle_ != 0);
    const bool wasSketchPt = (draggingSketchPointId_ != 0);
    const bool wasSketchDim = (draggingSketchDimId_ != 0);

    draggingManipulator_ = false;
    triadHandle_ = 0;
    draggingSketchPointId_ = 0;
    draggingSketchDimId_ = 0;
    unsetCursor();

    if (event->button() != Qt::LeftButton || wasOrbiting || wasPanning || wasZoom ||
        wasManip || wasTriad || wasSketchPt || wasSketchDim) {
        boxSelecting_ = false;
        update();
        QOpenGLWidget::mouseReleaseEvent(event);
        return;
    }

    const bool ctrlHeld = (event->modifiers() & Qt::ControlModifier) != 0;
    const bool ctrlOrShiftHeld = (event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) != 0;
    const int boxDx = std::abs(pos.x() - pressMousePos_.x());
    const int boxDy = std::abs(pos.y() - pressMousePos_.y());

    const auto clip = sectionClip(*this);
    const QRectF rect = QRectF(pressMousePos_, pos).normalized();
    const bool insideWindow = pos.x() >= pressMousePos_.x();
    struct BoxState {
        std::optional<Vec3> sample;
        bool allIn = true, anyIn = false;
        bool selected(bool window) const { return sample && (window ? allIn : anyIn); }
    };
    // Clip before projecting. A cut triangle can become a quad, and the new cut
    // edge matters for crossing selections even if no original corner is inside.
    auto testPrimitive = [&](BoxState& state, std::initializer_list<Vec3> points) {
        if (insideWindow ? !state.allIn : state.anyIn) return;
        std::array<Vec3, 4> kept;
        int count = 0;
        const bool polygon = points.size() == 3;
        Vec3 prev = polygon ? *(points.end() - 1) : *points.begin();
        for (const auto& point : points) {
            if (clip && keepsPoint(clip, prev) != keepsPoint(clip, point)) {
                const double d0 = (prev - clip->origin).dot(clip->normal) - clip->tolerance;
                const double d1 = (point - clip->origin).dot(clip->normal) - clip->tolerance;
                kept[count++] = prev + (point - prev) * (d0 / (d0 - d1));
            }
            if (keepsPoint(clip, point)) {
                kept[count++] = point;
                if (!state.sample) state.sample = point;
            }
            prev = point;
        }
        if (!count) return;
        std::array<QPointF, 4> projected;
        bool allVisible = true;
        for (int i = 0; i < count; ++i) {
            bool visible = false;
            projected[i] = worldToScreen(kept[i], &visible);
            allVisible &= visible;
            const bool inside = visible && rect.contains(projected[i]);
            state.allIn &= inside;
            state.anyIn |= inside;
        }
        if (insideWindow || state.anyIn || !allVisible || count < 2) return;
        bool containsCenter = false;
        for (int i = polygon ? 0 : 1; i < count; ++i) {
            const QPointF& a = projected[(i + count - 1) % count];
            const QPointF& b = projected[i];
            if (segmentIntersectsRect2D(a, b, rect)) { state.anyIn = true; return; }
            // The entire marquee may lie inside one large projected triangle.
            const auto c = rect.center();
            if (polygon && (a.y() > c.y()) != (b.y() > c.y()) &&
                c.x() < a.x() + (c.y() - a.y()) * (b.x() - a.x()) / (b.y() - a.y()))
                containsCenter = !containsCenter;
        }
        state.anyIn |= containsCenter;
    };

    // 1. Sketch Mode Box Selection Release
    if (isInSketchTask() && activeSketch_) {
        if (boxSelecting_) {
            boxSelecting_ = false;
            if (boxDx > 4 && boxDy > 4) {
                const CoordinateSystem& pl = activeSketch_->plane();

                if (!ctrlOrShiftHeld) {
                    pickedSketchEntities_.clear();
                }

                auto addSketchPick = [&](int id, bool isPt) {
                    const std::pair<int, bool> item{id, isPt};
                    if (std::find(pickedSketchEntities_.begin(), pickedSketchEntities_.end(), item) == pickedSketchEntities_.end()) {
                        pickedSketchEntities_.push_back(item);
                    }
                };

                for (const auto& pt : activeSketch_->points()) {
                    if (pt.fixed) continue;
                    BoxState state;
                    testPrimitive(state, {pl.toWorld(pt.pos)});
                    if (state.selected(insideWindow)) {
                        addSketchPick(pt.id, true);
                    }
                }

                for (const auto& c : activeSketch_->curves()) {
                    std::vector<Vec2> samples;
                    if (c.type == SketchCurveType::LineSegment) {
                        const auto* pa = activeSketch_->findPoint(c.p1);
                        const auto* pb = activeSketch_->findPoint(c.p2);
                        if (pa && pb) samples = {pa->pos, (pa->pos + pb->pos) * 0.5, pb->pos};
                    } else if (c.type == SketchCurveType::Circle) {
                        if (const auto* cp = activeSketch_->findPoint(c.p1)) {
                            for (int i = 0; i < 12; ++i) {
                                const double a = (2.0 * kPi * i) / 12.0;
                                samples.push_back(cp->pos + Vec2{c.radius * std::cos(a), c.radius * std::sin(a)});
                            }
                        }
                    } else if (c.type == SketchCurveType::Arc) {
                        const auto* cp = activeSketch_->findPoint(c.p1);
                        const auto* ps = activeSketch_->findPoint(c.p2);
                        const auto* pe = activeSketch_->findPoint(c.p3);
                        if (cp && ps && pe) {
                            const double a0 = std::atan2(ps->pos.y - cp->pos.y, ps->pos.x - cp->pos.x);
                            double a1 = std::atan2(pe->pos.y - cp->pos.y, pe->pos.x - cp->pos.x);
                            while (a1 <= a0) a1 += 2.0 * kPi;
                            for (int i = 0; i <= 8; ++i) {
                                const double a = a0 + (a1 - a0) * (i / 8.0);
                                samples.push_back(cp->pos + Vec2{c.radius * std::cos(a), c.radius * std::sin(a)});
                            }
                        }
                    } else if (c.type == SketchCurveType::Spline) {
                        for (int pid : c.splinePoints) {
                            if (const auto* sp = activeSketch_->findPoint(pid)) samples.push_back(sp->pos);
                        }
                    }

                    BoxState state;
                    for (std::size_t i = 1; i < samples.size(); ++i)
                        testPrimitive(state, {pl.toWorld(samples[i - 1]), pl.toWorld(samples[i])});
                    if (c.type == SketchCurveType::Circle && !samples.empty())
                        testPrimitive(state, {pl.toWorld(samples.back()), pl.toWorld(samples.front())});
                    if (state.selected(insideWindow)) {
                        addSketchPick(c.id, false);
                    }
                }

                emit sketchConstraintEntitiesPicked(pickedSketchEntities_);
            } else if (!ctrlOrShiftHeld) {
                clearSelectedSketchRegions();
                pickedSketchEntities_.clear();
                emit sketchConstraintEntitiesPicked(pickedSketchEntities_);
            }
            update();
        }
        QOpenGLWidget::mouseReleaseEvent(event);
        return;
    }

    // 2. 3D Rubber-Band Box Selection Completion (drag > 4x4 px)
    if (boxSelecting_ && (boxDx > 4 && boxDy > 4)) {
        boxSelecting_ = false;
        const auto filter = effectiveSelectionFilter();

        std::vector<TopoRef> boxedRefs;
        auto pushUniqueRef = [&](const TopoRef& r) {
            for (const auto& ex : boxedRefs) {
                if (sameTopoRefIdentity(ex, r)) return;
            }
            boxedRefs.push_back(r);
        };

        auto collectBodyBoxRefs = [&](const SceneBodyObject& b, SafeTag compInstTag, const RigidTransform& xf) {
            const SafeTag ownerTag = (b.ownerFeatureTag != kNullTag) ? b.ownerFeatureTag : b.bodyTag;
            auto finalizeRef = [&](TopoRef r, const BoxState& state) {
                r.sceneBodyTag = b.bodyTag;
                r.componentInstanceTag = compInstTag;
                const Vec3 center = xf.applyPoint(r.centroid);
                r.exactPickPoint = keepsPoint(clip, center) ? center : *state.sample;
                r.hasExactPickPoint = true;
                pushUniqueRef(r);
            };

            auto world = [&](const MeshVertex& v) { return xf.applyPoint({v.px, v.py, v.pz}); };
            auto testTriangles = [&](auto&& stateForFace) {
                for (std::size_t i = 0; i + 2 < b.mesh.indices.size(); i += 3) {
                    const auto& a = b.mesh.vertices[b.mesh.indices[i]];
                    auto& state = stateForFace(a.faceIndex);
                    if (insideWindow ? !state.allIn : state.anyIn) continue;
                    testPrimitive(state, {world(a), world(b.mesh.vertices[b.mesh.indices[i + 1]]),
                                          world(b.mesh.vertices[b.mesh.indices[i + 2]])});
                }
                if (b.mesh.indices.empty()) {
                    for (const auto& v : b.mesh.vertices) testPrimitive(stateForFace(v.faceIndex), {world(v)});
                }
            };

            if (filter == SelectionFilterKind::SolidBody) {
                BoxState state;
                testTriangles([&](int) -> BoxState& { return state; });
                if (state.selected(insideWindow)) {
                    TopoRef r;
                    r.bodyFeatureTag = ownerTag;
                    r.kind = b.isSheet ? SubshapeKind::Shell : SubshapeKind::Solid;
                    r.transientIndex = 1;
                    r.centroid = b.mesh.bounds.center();
                    finalizeRef(r, state);
                }
                return;
            }

            if (filter == SelectionFilterKind::VertexPoint && !b.brep.isNull()) {
                const int nv = b.brep.vertexCount();
                for (int vi = 1; vi <= nv; ++vi) {
                    BoxState state;
                    testPrimitive(state, {xf.applyPoint(b.brep.vertexPoint(vi))});
                    if (state.selected(insideWindow)) finalizeRef(b.brep.makeVertexRef(vi, ownerTag), state);
                }
                return;
            }

            // Edges (EdgeOnly or NoFilter)
            if (filter == SelectionFilterKind::EdgeOnly || filter == SelectionFilterKind::NoFilter) {
                for (const auto& ep : b.mesh.edges) {
                    if (ep.points.empty() || ep.edgeIndex < 1) continue;
                    if (ep.isSeam && filter != SelectionFilterKind::EdgeOnly) continue;

                    BoxState state;
                    if (ep.points.size() == 1) testPrimitive(state, {xf.applyPoint(ep.points.front())});
                    for (std::size_t i = 1; i < ep.points.size(); ++i)
                        testPrimitive(state, {xf.applyPoint(ep.points[i - 1]), xf.applyPoint(ep.points[i])});
                    if (state.selected(insideWindow)) {
                        TopoRef r;
                        if (!b.brep.isNull() && ep.edgeIndex <= b.brep.edgeCount()) {
                            r = b.brep.makeEdgeRef(ep.edgeIndex, ownerTag);
                        } else {
                            r.bodyFeatureTag = ownerTag;
                            r.kind = SubshapeKind::Edge;
                            r.transientIndex = ep.edgeIndex;
                            r.centroid = ep.points[ep.points.size() / 2];
                        }
                        finalizeRef(r, state);
                    }
                }
            }

            // Faces (FaceOnly or NoFilter)
            if (filter == SelectionFilterKind::FaceOnly || filter == SelectionFilterKind::NoFilter) {
                std::map<int, BoxState> faceStates;
                testTriangles([&](int fi) -> BoxState& { return faceStates[fi]; });
                for (const auto& [fi, state] : faceStates) {
                    if (fi >= 1 && state.selected(insideWindow)) {
                        TopoRef r;
                        if (!b.brep.isNull() && fi <= b.brep.faceCount()) {
                            r = b.brep.makeFaceRef(fi, ownerTag);
                        } else {
                            r.bodyFeatureTag = ownerTag;
                            r.kind = SubshapeKind::Face;
                            r.transientIndex = fi;
                        }
                        finalizeRef(r, state);
                    }
                }
            }
        };

        if (assyDoc_ != nullptr) {
            for (const auto& comp : assyDoc_->components()) {
                if (!componentVisible(*assyDoc_, comp)) continue;
                const RigidTransform xf = assyDoc_->displayWorldTransform(comp);
                for (const auto& b : comp.part->activeBodies()) {
                    if (!comp.part->layers().isObjectSelectable(displayTag(*comp.part, b))) continue;
                    collectBodyBoxRefs(b, comp.instanceTag, xf);
                }
            }
        } else if (partDoc_ != nullptr) {
            for (const auto& b : partDoc_->activeBodies()) {
                if (!partDoc_->layers().isObjectSelectable(displayTag(*partDoc_, b))) continue;
                collectBodyBoxRefs(b, kNullTag, partPlacement(b.bodyTag));
            }
        }

        const std::vector<TopoRef> prevSelection = selectedRefs_;
        if (!ctrlOrShiftHeld) {
            selectedRefs_ = boxedRefs;
        } else {
            for (const auto& r : boxedRefs) {
                bool exists = false;
                for (const auto& ex : selectedRefs_) {
                    if (sameTopoRefIdentity(ex, r)) { exists = true; break; }
                }
                if (!exists) selectedRefs_.push_back(r);
            }
        }

        bool selectionChanged = (selectedRefs_.size() != prevSelection.size());
        if (!selectionChanged) {
            for (std::size_t i = 0; i < selectedRefs_.size(); ++i) {
                if (!sameTopoRefIdentity(selectedRefs_[i], prevSelection[i])) {
                    selectionChanged = true;
                    break;
                }
            }
        }

        syncSelectionChip();
        emit boxSelectionCompleted(boxedRefs, ctrlOrShiftHeld);
        if (selectionChanged) {
            // Batch consumers have already handled these picks, including navigation.
            QScopedValueRollback<bool> dispatch(dispatchingBoxPicks_, true);
            for (std::size_t i = 0; i < boxedRefs.size(); ++i) {
                emit entityPicked(boxedRefs[i], ctrlOrShiftHeld || i > 0);
            }
        }

        emit statusPromptRequested(
            QStringLiteral("%1已框选 %2 个图元")
                .arg(insideWindow ? QStringLiteral("窗口包含：") : QStringLiteral("相交框选："))
                .arg(boxedRefs.size()));
        update();
        QOpenGLWidget::mouseReleaseEvent(event);
        return;
    }

    // 3. Single-Click 3D Picking (click drag <= 6 px)
    boxSelecting_ = false;
    const bool singleClick = boxDx <= 6 && boxDy <= 6;
    if (singleClick) {
        if (auto region = modelSketchRegionAt(pos)) {
            selectSketchRegion(*region, ctrlHeld);
            return;
        }
        if (modelSketchRegionPickingAllowed_ && !ctrlHeld && !selectedSketchRegions_.empty()) clearSelectedSketchRegions();
    }
    const auto allHits = hitsAt(pos);

    if (!allHits.empty()) {
        const PickHit& hit = allHits.front();
        // Respect visible vertex and edge hits. A drawn datum arrow can be
        // picked over a face, but the translucent quads must not mask it.
        if (singleClick && pickingDirection() && hit.kind == SubshapeKind::Face && tryPickDatum(pos, ctrlHeld, true)) {
            update();
            return;
        }
        SafeTag owner = hit.objectTag;
        const auto* body = resolveHitSceneBody(partDoc_, assyDoc_, hit, nullptr, &owner);
        std::vector<int> indices;
        if (sketchPickTarget_ == SketchPickTarget::None && !adaptiveDirectionPicking_ && body && !body->brep.isNull()) {
            if (hit.kind == SubshapeKind::Face && faceSelectionRule_ != FaceSelectionRule::SingleFace) {
                indices = body->brep.selectFacesByRule(faceSelectionRule_, hit.subshapeIndex);
            } else if (hit.kind == SubshapeKind::Edge) {
                switch (edgeChainIntent_) {
                case EdgeChainIntent::SingleEdge: break;
                case EdgeChainIntent::TangentChain:
                    indices = body->brep.tangentEdgeChain(hit.subshapeIndex);
                    break;
                case EdgeChainIntent::ConnectedChain:
                case EdgeChainIntent::ConnectedStopIntersection:
                    indices = body->brep.connectedEdgeChain(hit.subshapeIndex, edgeChainIntent_ == EdgeChainIntent::ConnectedStopIntersection);
                    break;
                case EdgeChainIntent::FaceBoundary:
                    for (int i = 1; i <= body->brep.faceCount(); ++i) {
                        auto loop = body->brep.faceBoundaryEdges(i);
                        if (std::find(loop.begin(), loop.end(), hit.subshapeIndex) != loop.end()) {
                            indices = std::move(loop);
                            break;
                        }
                    }
                    break;
                }
            }
        }
        if (indices.empty()) indices.push_back(hit.subshapeIndex);
        // Collect before emitting: a collector can regenerate the document in its signal handler.
        std::vector<TopoRef> refs;
        refs.reserve(indices.size());
        for (int index : indices) {
            if (index == hit.subshapeIndex) {
                refs.push_back(pickRef(hit, hit.kind, index));
                continue;
            }
            auto ref = hit.kind == SubshapeKind::Edge ? body->brep.makeEdgeRef(index, owner) : body->brep.makeFaceRef(index, owner);
            ref.sceneBodyTag = body->bodyTag;
            ref.componentInstanceTag = hit.componentInstanceTag;
            refs.push_back(ref);
        }
        for (std::size_t i = 0; i < refs.size(); ++i) selectPickedRef(refs[i], ctrlHeld || i > 0);

        update();
        QOpenGLWidget::mouseReleaseEvent(event);
        return;
    }

    if (singleClick && !effectiveContextPeersSeeThru()) {
        const auto* work = contextWorkComponent(partDoc_, assyDoc_, contextAssyDoc_, contextWorkCompTag_);
        if (work) {
            const auto hits = hitsAt(pos, PickPurpose::Activation);
            const auto tag = hits.empty() ? kNullTag : hits.front().componentInstanceTag;
            if (tag != kNullTag && tag != contextWorkCompTag_) {
                const auto* peer = contextAssyDoc_->findComponent(tag);
                if (!ctrlOrShiftHeld) clearSelection();
                if (peer) {
                    emit statusPromptRequested(QStringLiteral("当前原位编辑：%1 · 双击【%2】可切换为工作部件")
                        .arg(QString::fromStdString(work->instanceName), QString::fromStdString(peer->instanceName)));
                }
                update();
                QOpenGLWidget::mouseReleaseEvent(event);
                return;
            }
        }
    }

    const bool datumPicked = singleClick && tryPickDatum(pos, ctrlHeld);
    if (!datumPicked && !ctrlOrShiftHeld) clearSelection();
    update();
    QOpenGLWidget::mouseReleaseEvent(event);
}

std::optional<TopoRef> Viewport3D::datumAxisAt(const QPoint& pos, QLineF* projected) const {
    if (!datumDisplayVisible_ || !pickingDirection()) return {};
    std::optional<TopoRef> best;
    double nearest = 6.4;
    auto consider = [&](SafeTag tag, int index, Vec3 origin, Vec3 direction, double from, double to) {
        bool v0 = false, v1 = false;
        const auto p0 = worldToScreen(origin + direction * from, &v0);
        const auto p1 = worldToScreen(origin + direction * to, &v1);
        if (!v0 || !v1 || QLineF(p0, p1).length() < 1.0) return;
        const auto distance = distancePointToSegment2D(pos, p0, p1);
        if (distance > nearest) return;
        nearest = distance;
        auto& ref = best.emplace();
        ref.bodyFeatureTag = tag;
        ref.kind = SubshapeKind::Edge;
        ref.transientIndex = index;
        ref.direction = direction;
        ref.exactPickPoint = origin;
        ref.hasExactPickPoint = true;
        if (projected) *projected = QLineF(p0, p1);
    };
    auto csys = [&](SafeTag tag, const CoordinateSystem& frame) {
        if (wcsDynamicsActive_ || partMoveBodyTag_) return;
        // Negative indices distinguish the three drawn positive axes from
        // ordinary B-rep edges and preserve the axis choice if the CSYS moves.
        const double len = datumAxisLength(camDistance_);
        consider(tag, -1, frame.origin, frame.xAxis, 0, len);
        consider(tag, -2, frame.origin, frame.yAxis, 0, len);
        consider(tag, -3, frame.origin, frame.zAxis, 0, len);
    };
    if (assyDoc_) csys(kNullTag, assyDoc_->referenceCsys());
    else if (partDoc_ && !partDoc_->activeDatums().empty()) {
        for (const auto& d : partDoc_->activeDatums()) {
            if (!partDoc_->layers().isObjectSelectable(d.featureTag)) continue;
            if (d.kind == FeatureKind::DatumCsys) csys(d.featureTag, d.csys);
            else if (d.kind == FeatureKind::DatumAxis) {
                const double len = std::max(25.0, d.displayHalfSizeMm);
                consider(d.featureTag, 0, d.csys.origin, d.csys.zAxis, -len, len);
            }
        }
    } else if (!partDoc_ || partDoc_->layers().isLayerSelectable(LayerManager::kLayerDatums)) {
        csys(kNullTag, CoordinateSystem::worldXY());
    }
    return best;
}

bool Viewport3D::tryPickDatum(const QPoint& pos, bool toggle, bool axesOnly) {
    if (!datumDisplayVisible_ || (assyDoc_ && !pickingDirection())) return false;
    if (auto axis = datumAxisAt(pos)) {
        selectPickedRef(*axis, toggle);
        return true;
    }
    if (axesOnly || sketchPickTarget_ == SketchPickTarget::Path || sketchPickTarget_ == SketchPickTarget::Origin)
        return false;

    // In an isometric view one principal plane may be covered entirely by the
    // other two. Rank overlapping hits by distance to each projected center.
    double nearest = std::numeric_limits<double>::infinity();
    SafeTag tag = kNullTag;
    std::optional<CoordinateSystem> picked;
    QString label;
    auto consider = [&](SafeTag owner, const CoordinateSystem& frame, double lo, double hi, const QString& name) {
        auto project = [&](double u, double v) {
            return worldToScreen(frame.origin + frame.xAxis * u + frame.yAxis * v);
        };
        const QPolygonF quad{project(lo, lo), project(hi, lo), project(hi, hi), project(lo, hi)};
        if (!quad.containsPoint(pos, Qt::OddEvenFill)) return;
        const double mid = (lo + hi) * 0.5;
        const auto distance = QLineF(pos, project(mid, mid)).length();
        if (distance >= nearest) return;
        nearest = distance;
        picked = frame;
        tag = owner;
        label = name;
    };
    auto considerCsys = [&](SafeTag owner, const CoordinateSystem& cs) {
        const double s = datumAxisLength(camDistance_) * 0.62;
        consider(owner, principalPlane(cs, 0), 0, s, QStringLiteral("基准平面 XY"));
        consider(owner, principalPlane(cs, 1), 0, s, QStringLiteral("基准平面 YZ"));
        consider(owner, principalPlane(cs, 2), 0, s, QStringLiteral("基准平面 ZX"));
    };
    if (assyDoc_) considerCsys(kNullTag, assyDoc_->referenceCsys());
    else if (partDoc_ && !partDoc_->activeDatums().empty()) {
        for (const auto& d : partDoc_->activeDatums()) {
            if (!partDoc_->layers().isObjectSelectable(d.featureTag)) continue;
            if (d.kind == FeatureKind::DatumPlane)
                consider(d.featureTag, d.csys, -d.displayHalfSizeMm, d.displayHalfSizeMm, QString::fromStdString(d.name));
            else if (d.kind == FeatureKind::DatumCsys)
                considerCsys(d.featureTag, d.csys);
        }
    } else if (!partDoc_ || partDoc_->layers().isLayerSelectable(LayerManager::kLayerDatums)) {
        considerCsys(kNullTag, CoordinateSystem::worldXY());
    }
    if (!picked) return false;
    emit statusPromptRequested(QStringLiteral("已选择 %1").arg(label));
    emit datumPlanePicked(tag, *picked);
    return true;
}

QString Viewport3D::liveArrowAt(QPointF pos) const {
    QString key;
    double closest = 10.0;
    for (const auto& [line, candidate] : liveArrowHits_) {
        const auto distance = distancePointToSegment2D(pos, line.p1(), line.p2());
        if (distance <= closest) { closest = distance; key = candidate; }
    }
    return key;
}

void Viewport3D::mouseDoubleClickEvent(QMouseEvent* event) {
    const QPoint pos = event->position().toPoint();

    quickPickHoldTimer_->stop();
    if (event->button() == Qt::LeftButton) {
        // A rapid second point must still reach the active collector, even
        // when the projected location also touches the WCS or a datum.
        if (pickingDirection()) {
            mousePressEvent(event);
            return;
        }
        const auto key = liveArrowAt(pos);
        if (!key.isEmpty()) {
            cancelledButtons_.setFlag(Qt::LeftButton);
            event->accept();
            emit vectorArrowDoubleClicked(key);
            return;
        }
    }
    if (event->button() == Qt::LeftButton && hitTestTriad(pos, TriadTarget::Wcs)) {
        consumeLeftRelease_ = true;
        setWcsDynamicsActive(!wcsDynamicsActive_);
        return;
    }
    // The projected origin can overlap the peer under the cursor. Resolve that peer first.
    std::optional<SafeTag> partDatum;
    if (event->button() == Qt::LeftButton && datumDisplayVisible_ && !isInSketchTask()) {
        const double axisLen = datumAxisLength(camDistance_);
        auto hitDatumCsys = [&](const CoordinateSystem& cs) {
            bool visO = false;
            const QPointF sO = worldToScreen(cs.origin, &visO);
            if (!visO) return false;
            const QPointF p(pos);
            if (QLineF(p, sO).length() <= 14.0) return true;
            for (const Vec3& dir : {cs.xAxis, cs.yAxis, cs.zAxis}) {
                const QPointF tip = worldToScreen(cs.origin + dir * axisLen);
                if (distancePointToSegment2D(p, sO, tip) <= 10.0) return true;
            }
            return false;
        };
        if (assyDoc_ != nullptr) {
            if (hitDatumCsys(assyDoc_->referenceCsys())) {
                consumeLeftRelease_ = true;
                event->accept();
                emit datumCsysDoubleClicked(kNullTag);
                return;
            }
        } else if (partDoc_) {
            for (const auto& d : partDoc_->activeDatums()) {
                if (d.kind == FeatureKind::DatumCsys && partDoc_->layers().isObjectVisible(d.featureTag) &&
                    hitDatumCsys(d.csys)) {
                    partDatum = d.featureTag;
                    break;
                }
            }
        }
    }
    if (isInSketchTask() && activeSketch_) {
        // 1. Finish StudioSpline on double-click
        if (sketchTool_ == SketchInteractiveTool::StudioSpline && strokePointsUV_.size() >= 2) {
            if (partDoc_) partDoc_->pushUndoMark("绘制艺术样条");
            activeSketch_->addSpline(strokePointsUV_);
            strokePointsUV_.clear();
            reSolveActiveSketch();
            return;
        }

        // 2. Double-Click Sketch Driving Dimension to Edit Formula/Value Inline!
        draggingSketchDimId_ = 0;
        if (auto* picked = activeSketch_->findDimension(sketchDimensionAt(pos))) {
            auto& dim = *picked;
            const QString initial = !dim.formulaText.empty()
                ? QString::fromStdString(dim.formulaText)
                : QString::number(dim.value, 'f', 2);

            bool ok = false;
            const QString entered = QInputDialog::getText(
                this,
                QStringLiteral("编辑草图驱动尺寸"),
                QStringLiteral("输入尺寸数值或表达式公式 (如 80 或 length / 2):"),
                QLineEdit::Normal,
                initial,
                &ok);
            if (ok && !entered.trimmed().isEmpty()) {
                const QString clean = entered.trimmed();
                double newVal = dim.value;
                bool parsed = false;
                if (partDoc_) {
                    const auto res = partDoc_->expressions().evaluateFormula(clean.toStdString());
                    if (res.ok()) {
                        newVal = *res.value;
                        parsed = true;
                        if (!dim.expressionName.empty()) {
                            partDoc_->expressions().setExpression(dim.expressionName, clean.toStdString());
                        }
                    }
                }
                if (!parsed) {
                    newVal = clean.toDouble(&parsed);
                }
                if (parsed && (dim.kind == SketchDimensionKind::Angular || newVal > 1e-4)) {
                    dim.value = newVal;
                    dim.formulaText = clean.toStdString();
                    reSolveActiveSketch();
                }
            }
            return;
        }
    }

    const auto* work = contextWorkComponent(partDoc_, assyDoc_, contextAssyDoc_, contextWorkCompTag_);
    if (event->button() == Qt::LeftButton && (assyDoc_ || work)) {
        if (handleViewCubeClick(pos) || hitTestManipulator(pos) || nurbsPoleAt(pos) >= 0) {
            consumeLeftRelease_ = true;
            return;
        }
        bool sketchHit = false;
        if (activeSketch_) {
            const Vec2 uv = screenToSketchUV(pos);
            const double tol = worldPickRadiusMm();
            sketchHit = !strokePointsUV_.empty() || pendingSketchCurveId_ != 0 ||
                findNearestSketchCurve(*activeSketch_, uv, tol) != 0 ||
                regionAtUV(activeSketchRegions_, uv, tol) != 0 ||
                std::any_of(activeSketch_->points().begin(), activeSketch_->points().end(),
                            [&](const auto& point) { return (point.pos - uv).length() <= tol; });
        }
        if (!sketchHit) {
            // Activation and background detection use all visible topology regardless of the modeling filter.
            const auto hits = hitsAt(pos, PickPurpose::Activation);
            const auto tag = hits.empty() ? kNullTag : hits.front().componentInstanceTag;
            const bool activate = tag != kNullTag && (assyDoc_ || tag != contextWorkCompTag_);
            const bool returnToParent = work && hits.empty() && !partDatum && !modelSketchRegionAt(pos);
            if (activate || returnToParent) {
                consumeLeftRelease_ = true;
                event->accept();
                emit assemblyComponentDoubleClicked(tag);
                return;
            }
        }
    }
    if (partDatum) {
        consumeLeftRelease_ = true;
        event->accept();
        emit datumCsysDoubleClicked(*partDatum);
        return;
    }

    QOpenGLWidget::mouseDoubleClickEvent(event);
}

void Viewport3D::wheelEvent(QWheelEvent* event) {
    const bool isTrackpad = (event->device() && event->device()->type() == QInputDevice::DeviceType::TouchPad) ||
                            event->phase() != Qt::NoScrollPhase || !event->pixelDelta().isNull();
    if (isTrackpad) {
        event->accept();
        const auto phase = event->phase();
        const auto mods = event->modifiers() & (Qt::ShiftModifier | Qt::ControlModifier | Qt::AltModifier);
        if (phase == Qt::ScrollEnd) {
            trackpadMode_ = TrackpadScrollMode::None;
            return;
        }
        if (phase == Qt::ScrollMomentum) {
            // Coasting must never start a new gesture when a modifier changes.
            if (trackpadMode_ == TrackpadScrollMode::None || mods != trackpadLatchedMods_) {
                trackpadMode_ = TrackpadScrollMode::None;
                return;
            }
        } else if (phase == Qt::ScrollBegin || trackpadMode_ == TrackpadScrollMode::None ||
                   mods != trackpadLatchedMods_) {
            if (mods & Qt::ControlModifier) {
                trackpadMode_ = TrackpadScrollMode::Zoom;
            } else if (mods & Qt::ShiftModifier) {
                trackpadMode_ = TrackpadScrollMode::Pan;
            } else if (mods & Qt::AltModifier) {
                trackpadMode_ = isInSketchTask() ? TrackpadScrollMode::Orbit : TrackpadScrollMode::ScreenRoll;
            } else {
                trackpadMode_ = isInSketchTask() ? TrackpadScrollMode::Pan : TrackpadScrollMode::Orbit;
            }
            trackpadLatchedMods_ = mods;
            trackpadPivotWorld_ = resolveOrbitPivotAt(event->position().toPoint());
        }

        const QPointF px = !event->pixelDelta().isNull() ? QPointF(event->pixelDelta())
                                                         : QPointF(event->angleDelta()) / 2.0;
        if (px.isNull()) return;
        switch (trackpadMode_) {
        case TrackpadScrollMode::Orbit:
            clearHover();
            applyOrbitScreenXY(px.x() * 0.85, px.y() * 0.85, trackpadPivotWorld_);
            break;
        case TrackpadScrollMode::Pan:
            clearHover();
            applyPanScreenXY(px.x(), px.y());
            break;
        case TrackpadScrollMode::ScreenRoll: {
            clearHover();
            const double rollPx = std::abs(px.x()) >= std::abs(px.y()) ? px.x() : -px.y();
            applyScreenNormalRoll(rollPx * 0.0065, trackpadPivotWorld_);
            armTrackpadRollHud(trackpadPivotWorld_);
            break;
        }
        case TrackpadScrollMode::Zoom: {
            const double steps = px.y() / 60.0;
            if (std::abs(steps) > 1e-6) {
                zoomAt(event->position().toPoint(), std::pow(0.86, invertWheelZoom_ ? -steps : steps));
            }
            break;
        }
        case TrackpadScrollMode::None:
            break;
        }
        return;
    }

    double steps = event->angleDelta().y() / 120.0;
    if (steps == 0.0) steps = event->pixelDelta().y() / 60.0;
    if (steps == 0.0) {
        event->ignore();
        return;
    }
    zoomAt(event->position().toPoint(), std::pow(0.86, invertWheelZoom_ ? -steps : steps));
    event->accept();
}

void Viewport3D::zoomAt(const QPoint& pos, double factor) {
    if (!std::isfinite(factor) || factor <= 0 || factor == 1) return;
    clearHover();
    const Ray3D ray = screenToWorldRay(pos);
    // Orthographic zoom needs only the target plane, independent of scene depth.
    double hitDist = (camTarget_ - ray.origin).dot(camForward_.normalized()) /
                     ray.direction.dot(camForward_.normalized());
    if (!orthographic_) {
        const auto hits = hitsAt(pos, PickPurpose::Camera);
        if (!hits.empty()) hitDist = std::clamp(hits.front().distanceAlongRay, camDistance_ * 0.2, camDistance_ * 3.0);
    }
    const Vec3 focus = ray.origin + ray.direction * hitDist;
    const double distance = std::clamp(camDistance_ * factor, 2.0, 80000.0);
    camTarget_ = focus + (camTarget_ - focus) * (distance / camDistance_);
    camDistance_ = distance;

    update();
}

void Viewport3D::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_Delete && hoveredPinId_ > 0) {
        unpinMeasurement(hoveredPinId_);
        event->accept();
        return;
    }
    if (event->key() == Qt::Key_Escape && (orbiting_ || panning_ || rightPanning_ || zoomDragging_)) {
        cancelledButtons_ |= QGuiApplication::mouseButtons();
        resetCameraDrag();
        unsetCursor();
        update();
        event->accept();
        return;
    }
    if (event->key() == Qt::Key_Escape && importProgress_.visible && !importProgress_.finished && !importProgress_.failed) {
        requestImportCancel();
        event->accept();
        return;
    }
    const auto mods = event->modifiers();
    if ((mods & Qt::AltModifier) && !(mods & Qt::ControlModifier) &&
        (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right)) {
        const double step = (mods & Qt::ShiftModifier) ? 5.0 : 15.0;
        rollViewByDegrees(event->key() == Qt::Key_Right ? step : -step);
        event->accept();
        return;
    }
    if (mods == (Qt::ControlModifier | Qt::AltModifier)) {
        switch (event->key()) {
        case Qt::Key_T: setStandardView({0, 0, -1}, {0, 1, 0}); return;
        case Qt::Key_F: setStandardView({0, 1, 0}, {0, 0, 1}); return;
        case Qt::Key_R: setStandardView({-1, 0, 0}, {0, 0, 1}); return;
        case Qt::Key_L: setStandardView({1, 0, 0}, {0, 0, 1}); return;
        }
    }
    if (event->key() == Qt::Key_W && !(mods & (Qt::ControlModifier | Qt::AltModifier))) {
        if (partDoc_) partDoc_->pushUndoMark("显示工作坐标系");
        setWcsVisible(!isWcsVisible());
        return;
    }
    if (event->key() == Qt::Key_Home) {
        if (mods & Qt::AltModifier) {
            const auto frame = wcsFrame();
            setStandardView(-frame.zAxis, frame.yAxis);
        } else setTrimetricView();
        return;
    }
    if (event->key() == Qt::Key_End) {
        setIsometricView();
        return;
    }
    if (event->key() == Qt::Key_T && mods == Qt::ControlModifier && !isInSketchTask() && partDoc_ && !assyDoc_) {
        if (!selectedRefs_.empty()) setPartMoveBodyTag(selectedRefs_.back().sceneBodyTag);
        emit radialCommandTriggered(QStringLiteral("UG_EDIT_MOVE_OBJECT"));
        return;
    }
    if (event->key() == Qt::Key_H && mods == (Qt::ControlModifier | Qt::ShiftModifier)) {
        emit radialCommandTriggered(QStringLiteral("UG_VIEW_HIGH_QUALITY_IMAGE"));
        return;
    }
    if (event->key() == Qt::Key_Delete) {
        if (activeSketch_) {
            if (pickedSketchEntities_.empty()) return;
            if (partDoc_) partDoc_->pushUndoMark("删除草图几何体");
            for (const auto& [id, isPoint] : pickedSketchEntities_) {
                if (isPoint) activeSketch_->removePoint(id);
                else activeSketch_->removeCurve(id);
            }
            clearPickedSketchEntities();
            emit sketchConstraintEntitiesPicked(pickedSketchEntities_);
            reSolveActiveSketch();
        }
        emit deleteShortcutPressed();
        return;
    }
    if (event->key() == Qt::Key_F) {
        fitViewToScene();
        return;
    }
    if (event->key() == Qt::Key_F8) {
        snapToClosestOrthographicView();
        return;
    }
    if (event->key() == Qt::Key_Escape) {
        if (rightPressPending_ || radialMenuActive_) {
            rightPressPending_ = radialMenuActive_ = false;
            radialHoverSector_ = -1;
            update();
            return;
        }
        if (partMoveBodyTag_ != kNullTag && !assyDoc_) {
            const auto tag = partMoveBodyTag_;
            setPartMoveBodyTag(kNullTag);
            emit partBodyMoveDragged(tag, partMoveDeltaXf_);
            return;
        }
        if (boxSelecting_) {
            boxSelecting_ = false;
            cancelledButtons_ |= Qt::LeftButton;
            update();
            return;
        }
        if (!strokePointsUV_.empty() || pendingSketchCurveId_) {
            pendingSketchCurveId_ = 0;
            strokePointsUV_.clear();
            if (dynInput1_) dynInput1_->hide();
            if (dynInput2_) dynInput2_->hide();
            update();
            return;
        }
        if (!pickedSketchEntities_.empty()) {
            pickedSketchEntities_.clear();
            emit sketchConstraintEntitiesPicked(pickedSketchEntities_);
            update();
            return;
        }
        if (draggingManipulator_ || triadHandle_ ||
            draggingPoleIndex_ >= 0 || draggingSketchPointId_ || draggingSketchDimId_) {
            cancelledButtons_ |= QGuiApplication::mouseButtons();
            draggingManipulator_ = false;
            triadHandle_ = draggingSketchPointId_ = draggingSketchDimId_ = 0;
            draggingPoleIndex_ = -1;
            unsetCursor();
            update();
            return;
        }
        clearSelection();
        emit escapeIdle();
        return;
    }
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) &&
        isInSketchTask() && activeSketch_ &&
        sketchTool_ == SketchInteractiveTool::StudioSpline &&
        strokePointsUV_.size() >= 2) {
        if (partDoc_) partDoc_->pushUndoMark("绘制艺术样条");
        activeSketch_->addSpline(strokePointsUV_);
        strokePointsUV_.clear();
        reSolveActiveSketch();
        return;
    }

    QOpenGLWidget::keyPressEvent(event);
}

void Viewport3D::showQuickPickMenu(
    const QPoint& globalPos,
    const std::vector<PickHit>& hits,
    bool multiToggle) {
    QMenu menu(this);
    menu.setTitle(QStringLiteral("快速拾取 (Quick Pick)"));

    auto* headerAct = menu.addAction(QStringLiteral("快速拾取重叠几何体 (%1)").arg(hits.size()));
    headerAct->setEnabled(false);
    menu.addSeparator();

    quickPickOpen_ = true;
    hoverSnapBadge_.clear();
    connect(&menu, &QMenu::hovered, this, [this, &hits](QAction* action) {
        bool ok = false;
        const auto index = action->data().toULongLong(&ok);
        if (ok && index < hits.size()) hoverHit_ = hits[index];
        else hoverHit_.reset();
        update();
    });
    for (std::size_t i = 0; i < hits.size(); ++i) {
        const PickHit& h = hits[i];
        QString label = QString::fromStdString(h.displayLabel);
        if (label.isEmpty()) {
            QString kindName = QStringLiteral("图元");
            if (h.kind == SubshapeKind::Face) kindName = QStringLiteral("面");
            else if (h.kind == SubshapeKind::Edge) kindName = QStringLiteral("边");
            else if (h.kind == SubshapeKind::Vertex) kindName = QStringLiteral("顶点");
            label = QStringLiteral("对象 #%1 - %2 #%3").arg(h.objectTag).arg(kindName).arg(h.subshapeIndex);
        }

        QAction* act = menu.addAction(QStringLiteral("%1. %2").arg(i + 1).arg(label));
        act->setData(QVariant::fromValue(qulonglong(i)));
        connect(act, &QAction::triggered, this, [this, h, multiToggle]() {
            const SubshapeKind targetKind = (effectiveSelectionFilter() == SelectionFilterKind::SolidBody)
                ? SubshapeKind::Solid
                : h.kind;
            const int targetIdx = (effectiveSelectionFilter() == SelectionFilterKind::SolidBody)
                ? 1
                : h.subshapeIndex;
            const TopoRef ref = pickRef(h, targetKind, targetIdx);
            selectPickedRef(ref, multiToggle);
            update();
        });
    }

    menu.exec(globalPos);
    quickPickOpen_ = false;
    hoverHit_.reset();
    update();
}

void Viewport3D::resizeEvent(QResizeEvent* event) {
    repositionHud();
    QOpenGLWidget::resizeEvent(event);
}

void Viewport3D::repositionHud() {
    if (!hudToolbar_ || !contextBanner_ || !selectionChip_) return;
    const int bannerY = displayedDof_ ? 70 : 40;
    hudToolbar_->reposition(contextBanner_->isHidden() ? bannerY : bannerY + 32);
    const int bannerWidth = hudToolbarVisible_ && width() >= 640 && bannerY <= hudToolbar_->geometry().bottom() ?
        hudToolbar_->x() - 18 : width() - 152;
    contextBanner_->reposition(bannerY, bannerWidth);
    selectionChip_->reposition();
}

void Viewport3D::syncContextBanner() {
    const auto* work = contextWorkComponent(partDoc_, assyDoc_, contextAssyDoc_, contextWorkCompTag_);
    contextBanner_->setComponentName(work ? QString::fromStdString(work->instanceName) : QString());
    repositionHud();
}

void Viewport3D::syncSelectionChip() {
    ++hudRevision_;
    selectionChip_->setSummary(selectionSummaryText(), int(slot1OrangeRefs_.size()), int(slot2Refs_.size()));
}

void Viewport3D::setHudToolbarVisible(bool visible) {
    hudToolbarVisible_ = visible;
    hudToolbar_->setVisible(visible);
    repositionHud();
    update();
}

bool Viewport3D::isHudToolbarVisible() const noexcept { return hudToolbarVisible_; }

void Viewport3D::setCursorPrompt(const QString& prompt) {
    cursorPrompt_ = prompt.simplified();
    if (!cursorBadgeReady_) armCursorBadge();
    update();
}

void Viewport3D::setCursorBadgeEnabled(bool enabled) noexcept {
    cursorBadgeEnabled_ = enabled;
    resetCursorBadge();
    if (enabled) armCursorBadge();
    update();
}

void Viewport3D::resetCursorBadge() {
    cursorBadgeTimer_.stop();
    cursorBadgeReady_ = false;
    cursorHoverSummary_.clear();
}

void Viewport3D::clearHover() {
    resetCursorBadge();
    cubeHoverPos_.reset();
    hoverHit_.reset();
    hoveredDatumAxis_ = {};
    hoverSnapBadge_.clear();
    hoveredSketchRegion_.reset();
    hoveredPoleIndex_ = -1;
    update();
}

void Viewport3D::enterEvent(QEnterEvent* event) {
    QOpenGLWidget::enterEvent(event);
    lastMousePos_ = event->position().toPoint();
    if (!childAt(lastMousePos_) && QGuiApplication::mouseButtons() == Qt::NoButton &&
        !updateCubeHover(lastMousePos_) && !isInSketchTask())
        updateModelHover(lastMousePos_);
}

void Viewport3D::leaveEvent(QEvent* event) {
    if (hoveredPinId_) { hoveredPinId_ = 0; update(); }
    clearHover();
    QOpenGLWidget::leaveEvent(event);
}

bool Viewport3D::eventFilter(QObject* watched, QEvent* event) {
    if (event->type() == QEvent::Enter && (watched->parent() == this || watched->parent() == contextBanner_))
        clearHover();
    return QOpenGLWidget::eventFilter(watched, event);
}

bool Viewport3D::canShowCursorBadge() const {
    return cursorBadgeEnabled_ && !capturingImage_ && !isInSketchTask() && underMouse() &&
           rect().contains(lastMousePos_) && !childAt(lastMousePos_) &&
           QGuiApplication::mouseButtons() == Qt::NoButton && !orbiting_ && !panning_ &&
           !rightPanning_ && !zoomDragging_ && !boxSelecting_ && !draggingManipulator_ && !quickPickOpen_ &&
           !rightPressPending_ && !cubeHoverPos_;
}

void Viewport3D::armCursorBadge() {
    if (!cursorBadgeReady_ && !cursorBadgeTimer_.isActive() && canShowCursorBadge() &&
        (hoverHit_ || !cursorPrompt_.isEmpty())) cursorBadgeTimer_.start();
}

void Viewport3D::drawBrandWatermark(QPainter& p, const QRectF& pinPill) {
    const bool dark = themeMode_ == ThemeMode::HorizonDark;
    const QColor ink = dark ? QColor(236, 237, 233, 60) : QColor(30, 32, 29, 64);
    const QString text = QStringLiteral("RuiGou CAD · RuGong Studio");
    const QFont font = ds::uiFont(8, QFont::DemiBold);
    const qreal textW = QFontMetricsF(font, p.device()).horizontalAdvance(text);
    qreal rightEdge = width() - 14;
    qreal x = rightEdge - textW;
    const qreal y = height() - 24;
    QRectF wm(x - 19, y - 2, 19 + textW, 20);
    auto avoid = [&](const QRectF& bounds) {
        if (!bounds.isEmpty() && wm.intersects(bounds.adjusted(-8, -4, 8, 4))) {
            rightEdge = std::min<qreal>(rightEdge, bounds.left() - 14);
            x = rightEdge - textW;
            wm.moveLeft(x - 19);
        }
    };
    const auto children = findChildren<QWidget*>(QString(), Qt::FindDirectChildrenOnly);
    for (int pass = 0; pass < 2; ++pass) {
        avoid(pinPill);
        for (const auto* child : children)
            if (child->isVisible()) avoid(child->geometry());
    }
    if (wm.left() < 16) return;

    p.save();
    p.setFont(font);
    BrandArt::paintEmblem(p, {x - 19, y, 14, 14}, BrandArt::Style::Mono, dark, ink);
    p.setPen(ink);
    p.drawText(QRectF(x, y - 2, textW, 18), Qt::AlignVCenter | Qt::AlignLeft, text);
    p.restore();
}

void Viewport3D::drawCursorBadge(QPainter& painter, const QRectF& snapLabel) {
    if (!cursorBadgeReady_ || !canShowCursorBadge() ||
        (cursorPrompt_.isEmpty() && cursorHoverSummary_.isEmpty())) return;
    const auto& pal = hudPalette_;
    const auto promptFont = ds::uiFont(ds::type::caption + 0.5, QFont::DemiBold);
    const auto summaryFont = ds::uiFont(ds::type::caption + 0.5);
    const QFontMetricsF promptMetrics(promptFont), summaryMetrics(summaryFont);
    const double maxText = width() - 28;
    const auto prompt = promptMetrics.elidedText(cursorPrompt_, Qt::ElideRight, maxText);
    const auto summary = summaryMetrics.elidedText(cursorHoverSummary_, Qt::ElideRight, maxText);
    const double w = std::max(promptMetrics.horizontalAdvance(prompt), summaryMetrics.horizontalAdvance(summary)) + 20;
    const double h = 10 + (prompt.isEmpty() ? 0 : promptMetrics.height()) +
                     (summary.isEmpty() ? 0 : summaryMetrics.height());
    double x = lastMousePos_.x() + 16, y = lastMousePos_.y() + 20;
    if (x + w > width() - 4) x = lastMousePos_.x() - w - 16;
    if (y + h > height() - 4) y = lastMousePos_.y() - h - 12;
    QRectF box(std::clamp(x, 4.0, std::max(4.0, width()-w-4)),
               std::clamp(y, 4.0, std::max(4.0, height()-h-4)), w, h);
    if (box.intersects(snapLabel)) {
        if (snapLabel.bottom() + 4 + h <= height() - 4) box.moveTop(snapLabel.bottom() + 4);
        else box.moveBottom(snapLabel.top() - 4);
    }
    painter.save();
    ds::drawHudPanel(painter, box, pal);
    QPointF baseline = box.topLeft() + QPointF(10, 5);
    if (!prompt.isEmpty()) {
        painter.setFont(promptFont);
        painter.setPen(pal.accentText);
        painter.drawText(baseline + QPointF(0, promptMetrics.ascent()), prompt);
        baseline.ry() += promptMetrics.height();
    }
    painter.setFont(summaryFont);
    painter.setPen(pal.hudText);
    painter.drawText(baseline + QPointF(0, summaryMetrics.ascent()), summary);
    painter.restore();
}

QString Viewport3D::selectionSummaryText() const {
    int faces = 0, edges = 0, vertices = 0, bodies = 0, components = 0;
    for (const auto& ref : selectedRefs_) {
        if (!ref.pointSnap.empty()) { ++vertices; continue; }
        switch (ref.kind) {
        case SubshapeKind::Face: ++faces; break;
        case SubshapeKind::Edge: ++edges; break;
        case SubshapeKind::Vertex: ++vertices; break;
        case SubshapeKind::Solid:
        case SubshapeKind::Shell:
            if (ref.componentInstanceTag) ++components;
            else ++bodies;
            break;
        }
    }
    QStringList counts;
    if (faces) counts << QStringLiteral("%1 个面").arg(faces);
    if (edges) counts << QStringLiteral("%1 条边").arg(edges);
    if (vertices) counts << QStringLiteral("%1 个点").arg(vertices);
    if (bodies) counts << QStringLiteral("%1 个实体").arg(bodies);
    if (components) counts << QStringLiteral("%1 个组件").arg(components);
    if (!selectedSketchRegions_.empty()) counts << QStringLiteral("%1 个草图区域").arg(selectedSketchRegions_.size());
    return counts.join(QStringLiteral(" · "));
}

QString Viewport3D::hoverSummaryText() const {
    if (!hoverHit_) return {};
    const auto& hit = *hoverHit_;
    const auto* body = resolveHitSceneBody(partDoc_, assyDoc_, hit, nullptr, nullptr);
    if (!body) return {};
    const int i = hit.subshapeIndex;
    QString text;
    switch (hit.kind) {
    case SubshapeKind::Face: {
        if (body->brep.isNull() || i < 1 || i > body->brep.faceCount()) return {};
        FaceInspectionInfo face;
        if (body->brep.faceCount() > 128) {
            const auto quick = body->brep.inspectFaceFast(i);
            face.kind = quick.kind;
            face.radius = quick.radius;
            face.areaMm2 = i < static_cast<int>(body->mesh.faceRanges.size()) ? body->mesh.faceRanges[i].meshAreaMm2 : 0.0;
        } else {
            face = body->brep.inspectFace(i);
        }
        switch (face.kind) {
        case AnalyticSurfaceKind::Plane:
            text = QStringLiteral("平面 · 面积 %1 mm²").arg(QLocale(QLocale::Chinese).toString(face.areaMm2, 'f', 1)); break;
        case AnalyticSurfaceKind::Cylinder: text = QStringLiteral("圆柱面 Ø%1 mm").arg(2 * face.radius, 0, 'f', 2); break;
        case AnalyticSurfaceKind::Cone: text = QStringLiteral("圆锥面"); break;
        case AnalyticSurfaceKind::Sphere: text = QStringLiteral("球面 SR%1").arg(face.radius, 0, 'f', 2); break;
        case AnalyticSurfaceKind::Torus: text = QStringLiteral("环面 R%1").arg(face.radius, 0, 'f', 2); break;
        default: text = QStringLiteral("自由曲面"); break;
        }
        break;
    }
    case SubshapeKind::Edge: {
        if (body->brep.isNull() || i < 1 || i > body->brep.edgeCount()) return {};
        const auto edge = hoverEdgeInfo(*body, i);
        if (edge.kind == AnalyticCurveKind::Circle)
            text = edge.closed ? QStringLiteral("圆 Ø%1").arg(2 * edge.radius, 0, 'f', 2) :
                                 QStringLiteral("圆弧边 R%1").arg(edge.radius, 0, 'f', 2);
        else text = (edge.kind == AnalyticCurveKind::Line ? QStringLiteral("直线边 L=%1 mm") :
                     QStringLiteral("样条边 L=%1 mm")).arg(edge.lengthMm, 0, 'f', 2);
        break;
    }
    case SubshapeKind::Vertex:
        text = QStringLiteral("顶点 (%1, %2, %3)").arg(hit.hitPoint.x, 0, 'f', 1)
            .arg(hit.hitPoint.y, 0, 'f', 1).arg(hit.hitPoint.z, 0, 'f', 1);
        break;
    case SubshapeKind::Shell: text = QStringLiteral("片体"); break;
    case SubshapeKind::Solid: text = QStringLiteral("实体"); break;
    }
    const auto label = QString::fromStdString(hit.displayLabel);
    const auto separator = label.indexOf(QStringLiteral(" - "));
    QString owner = separator > 0 ? label.left(separator) : QString();
    const auto* comp = assyDoc_ ? assyDoc_->findComponent(hit.componentInstanceTag) : nullptr;
    const QString componentName = comp ? QString::fromStdString(comp->instanceName) : QString();
    if (comp && owner == componentName) owner = QString::fromStdString(body->name);
    if (!owner.isEmpty() && owner != componentName) text += QStringLiteral(" · ") + owner;
    if (!componentName.isEmpty()) text += QStringLiteral(" · ") + componentName;
    return text;
}

void Viewport3D::setDatumDisplayVisible(bool visible) {
    if (datumDisplayVisible_ == visible) return;
    datumDisplayVisible_ = visible;
    hoveredDatumAxis_ = {};
    hudToolbar_->syncState();
    emit datumDisplayVisibilityChanged(visible);
    update();
}

bool Viewport3D::isDatumDisplayVisible() const noexcept { return datumDisplayVisible_; }

void Viewport3D::setSketchDisplayVisible(bool visible) {
    sketchDisplayVisible_ = visible;
    hoveredSketchRegion_.reset();
    hudToolbar_->syncState();
    update();
}

bool Viewport3D::isSketchDisplayVisible() const noexcept { return sketchDisplayVisible_; }

void Viewport3D::rollView90(bool clockwise) {
    const auto rotation = RigidTransform::axisAngle({}, camForward_, clockwise ? -kPi / 2 : kPi / 2);
    setStandardView(camForward_, rotation.applyVector(camUp_));
}

} // namespace ugnx::ui

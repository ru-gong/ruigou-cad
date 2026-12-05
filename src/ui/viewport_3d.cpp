#include "ugnx/ui/viewport_3d.h"

#include <QAction>
#include <QCursor>
#include <QFont>
#include <QFontMetricsF>
#include <QGenericMatrix>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLinearGradient>
#include <QMatrix4x4>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QSurfaceFormat>
#include <QVector3D>
#include <QWheelEvent>

#include <algorithm>
#include <array>
#include <cmath>

namespace ugnx::ui {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFovDeg = 32.0;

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

QMatrix4x4 makeProjMatrix(const CameraBasis& cb, double camDistance, bool ortho) {
    QMatrix4x4 p;
    const float nearZ = static_cast<float>(std::max(0.05, camDistance * 0.004));
    const float farZ  = static_cast<float>(std::max(5000.0, camDistance * 60.0));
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

Vec3 rotateAroundAxis(const Vec3& v, const Vec3& unitAxis, double angleRad) {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    return v * c + unitAxis.cross(v) * s + unitAxis * (unitAxis.dot(v) * (1.0 - c));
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

QColor rainbowColorAt(double normT) {
    const double t = std::clamp(normT, 0.0, 1.0);
    struct Stop { double p; int r, g, b; };
    static constexpr std::array<Stop, 5> kStops{{
        {0.00,  30,  82, 235},
        {0.25,  10, 190, 224},
        {0.50,  34, 197,  94},
        {0.75, 245, 208,  32},
        {1.00, 235,  45,  40},
    }};
    for (std::size_t i = 0; i + 1 < kStops.size(); ++i) {
        if (t <= kStops[i + 1].p) {
            const double local = (t - kStops[i].p) / (kStops[i + 1].p - kStops[i].p);
            const int r = qRound(kStops[i].r + local * (kStops[i + 1].r - kStops[i].r));
            const int g = qRound(kStops[i].g + local * (kStops[i + 1].g - kStops[i].g));
            const int b = qRound(kStops[i].b + local * (kStops[i + 1].b - kStops[i].b));
            return QColor(r, g, b);
        }
    }
    return QColor(235, 45, 40);
}

struct GpuSolidVertex {
    float px, py, pz;
    float nx, ny, nz;
    float r, g, b;
    float scalar;
};

struct GpuLineVertex {
    float px, py, pz;
    float r, g, b, a;
};

constexpr const char* kSolidVertSrc = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
layout(location = 2) in vec3 aColor;
layout(location = 3) in float aScalar;

uniform mat4 uModel;
uniform mat4 uMVP;
uniform mat3 uNormalMat;

out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vColor;
out float vScalar;

void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vNormal = normalize(uNormalMat * aNormal);
    vColor = aColor;
    vScalar = aScalar;
    gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

constexpr const char* kSolidFragSrc = R"(#version 330 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vColor;
in float vScalar;

uniform vec3 uCameraPos;
uniform vec3 uCamForward;
uniform vec3 uCamRight;
uniform vec3 uCamUp;
uniform int uOrtho;
uniform float uAlpha;
uniform int uRenderMode; // 0=Studio, 1=Zebra, 2=Heatmap, 3=Preview
uniform float uMetallic;
uniform float uRoughness;

uniform int uSectionEnabled;
uniform vec3 uSectionOrigin;
uniform vec3 uSectionNormal;

uniform float uScalarMin;
uniform float uScalarMax;

out vec4 FragColor;

vec3 evalRainbow(float t) {
    t = clamp(t, 0.0, 1.0);
    if (t < 0.25) return mix(vec3(0.12, 0.32, 0.92), vec3(0.04, 0.75, 0.88), t * 4.0);
    if (t < 0.50) return mix(vec3(0.04, 0.75, 0.88), vec3(0.13, 0.77, 0.37), (t - 0.25) * 4.0);
    if (t < 0.75) return mix(vec3(0.13, 0.77, 0.37), vec3(0.96, 0.82, 0.12), (t - 0.50) * 4.0);
    return mix(vec3(0.96, 0.82, 0.12), vec3(0.92, 0.18, 0.16), (t - 0.75) * 4.0);
}

void main() {
    if (uSectionEnabled != 0) {
        if (dot(vWorldPos - uSectionOrigin, uSectionNormal) > 0.0) {
            discard;
        }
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
        vec3 zebra = mix(vec3(0.08, 0.11, 0.15), vec3(0.97, 0.99, 1.0), stripe);
        float rim = pow(1.0 - max(dot(N, V), 0.0), 2.5);
        vec3 finalCol = mix(zebra, vColor, 0.14) + vec3(0.08, 0.14, 0.20) * rim;
        FragColor = vec4(finalCol, uAlpha);
        return;
    }

    if (uRenderMode == 2) {
        float denom = max(1e-6, uScalarMax - uScalarMin);
        float t = (vScalar - uScalarMin) / denom;
        vec3 hm = evalRainbow(t);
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
    vec3 lit = ambient + diffuse + specTint * spec + vec3(0.55, 0.72, 0.88) * rim;

    FragColor = vec4(clamp(lit, 0.0, 1.0), uAlpha);
}
)";

constexpr const char* kLineVertSrc = R"(#version 330 core
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aColor;

uniform mat4 uModel;
uniform mat4 uMVP;
uniform int uScreenSpaceNdc;

out vec3 vWorldPos;
out vec4 vColor;

void main() {
    if (uScreenSpaceNdc != 0) {
        vWorldPos = vec3(0.0);
        vColor = aColor;
        gl_Position = vec4(aPos.xy, 0.999, 1.0);
    } else {
        vec4 wp = uModel * vec4(aPos, 1.0);
        vWorldPos = wp.xyz;
        vColor = aColor;
        gl_Position = uMVP * vec4(aPos, 1.0);
    }
}
)";

constexpr const char* kLineFragSrc = R"(#version 330 core
in vec3 vWorldPos;
in vec4 vColor;

uniform int uSectionEnabled;
uniform vec3 uSectionOrigin;
uniform vec3 uSectionNormal;

out vec4 FragColor;

void main() {
    if (uSectionEnabled != 0) {
        if (dot(vWorldPos - uSectionOrigin, uSectionNormal) > 0.001) {
            discard;
        }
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

void drawHudArrow(QPainter& p, const QPointF& from, const QPointF& to, const QColor& col, double width = 1.8, double head = 6.0) {
    p.setPen(QPen(col, width, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawLine(from, to);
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

} // namespace

// ============================================================================
// Viewport3D Construction & Lifecycle
// ============================================================================

Viewport3D::Viewport3D(QWidget* parent)
    : QOpenGLWidget(parent) {
    QSurfaceFormat fmt;
    fmt.setVersion(3, 3);
    fmt.setProfile(QSurfaceFormat::CoreProfile);
    fmt.setDepthBufferSize(24);
    fmt.setStencilBufferSize(8);
    fmt.setSamples(4);
    setFormat(fmt);

    setAutoFillBackground(false);
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(320, 240);

    onCanvasInput_ = new QLineEdit(this);
    onCanvasInput_->setFixedSize(94, 24);
    onCanvasInput_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    onCanvasInput_->setStyleSheet(QStringLiteral(
        "QLineEdit { background-color: rgba(255, 255, 255, 244); color: #0F172A; "
        "border: 2px solid #E87400; border-radius: 4px; font-weight: 700; font-size: 9pt; padding: 1px 6px; }"));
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
}

Viewport3D::~Viewport3D() {
    if (glReady_ && context()) {
        makeCurrent();
        if (vao_ != 0) glDeleteVertexArrays(1, &vao_);
        if (vbo_ != 0) glDeleteBuffers(1, &vbo_);
        if (ebo_ != 0) glDeleteBuffers(1, &ebo_);
        solidShader_.reset();
        lineShader_.reset();
        doneCurrent();
    }
}

// ============================================================================
// Document, Theme, Render Style & Section Controls
// ============================================================================

void Viewport3D::setPartDocument(PartDocument* doc) {
    partDoc_ = doc;
    hoverHit_.reset();
    update();
}

void Viewport3D::setAssemblyDocument(AssemblyDocument* assyDoc) {
    assyDoc_ = assyDoc;
    hoverHit_.reset();
    update();
}

void Viewport3D::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    update();
}

void Viewport3D::setRenderStyle(RenderStyleMode style) {
    renderStyle_ = style;
    update();
}

void Viewport3D::setDynamicSectionEnabled(bool enabled, const CoordinateSystem& clipPlane) {
    sectionEnabled_ = enabled;
    sectionPlane_ = clipPlane;
    update();
}

void Viewport3D::setSectionOffset(double offsetMm) {
    const Vec3 n = sectionPlane_.zAxis.normalized();
    const Vec3 baseOrigin = sectionPlane_.origin - n * sectionPlane_.origin.dot(n);
    sectionPlane_.origin = baseOrigin + n * offsetMm;
    update();
}

// ============================================================================
// Camera Controls (Fit, Standard Views, F8 Snap Closest Orthographic)
// ============================================================================

void Viewport3D::fitViewToScene() {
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

    BoundingBox3D sceneBox;
    if (assyDoc_ && !assyDoc_->components().empty()) {
        for (const auto& comp : assyDoc_->components()) {
            if (!comp.visible || !comp.part) continue;
            const RigidTransform xf = assyDoc_->effectiveTransform(comp);
            for (const auto& b : comp.part->activeBodies()) {
                if (b.mesh.bounds.valid()) {
                    const Vec3 mn = b.mesh.bounds.minPt;
                    const Vec3 mx = b.mesh.bounds.maxPt;
                    for (int ix = 0; ix < 2; ++ix) {
                        for (int iy = 0; iy < 2; ++iy) {
                            for (int iz = 0; iz < 2; ++iz) {
                                sceneBox.expand(xf.applyPoint(Vec3{
                                    ix ? mx.x : mn.x,
                                    iy ? mx.y : mn.y,
                                    iz ? mx.z : mn.z}));
                            }
                        }
                    }
                }
            }
        }
    } else if (partDoc_) {
        for (const auto& b : partDoc_->activeBodies()) {
            if (!partDoc_->layers().isObjectVisible(b.bodyTag)) continue;
            sceneBox.expand(b.mesh.bounds);
        }
    }

    if (hasPreview_ && previewMesh_.bounds.valid()) {
        sceneBox.expand(previewMesh_.bounds);
    }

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
    camForward_ = forwardDir.normalized();
    camUp_ = upDir.normalized();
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

    camForward_ = bestFwd;
    camUp_ = bestUp;
    emit statusPromptRequested(QStringLiteral("已捕捉对齐到最近正交平面视图 (F8)"));
    update();
}

// ============================================================================
// Preview, Interference, Curvature Comb, Heatmap & Manipulator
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

void Viewport3D::setHeatmapLegend(const QString& title, const ScalarFieldStats& stats) {
    heatmapTitle_ = title;
    heatmapStats_ = stats;
    renderStyle_ = RenderStyleMode::ScalarHeatmap;
    update();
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

void Viewport3D::setCurrentSelection(const std::vector<TopoRef>& refs) {
    selectedRefs_ = refs;
    update();
}

void Viewport3D::clearSelection() {
    selectedRefs_.clear();
    update();
}

// ============================================================================
// Sketch Task Lifecycle
// ============================================================================

void Viewport3D::enterSketchTask(Sketch* activeSketch, SafeTag sketchFeatureTag) {
    activeSketch_ = activeSketch;
    activeSketchFeatTag_ = sketchFeatureTag;
    strokePointsUV_.clear();
    draggingSketchPointId_ = 0;
    currentSnap_ = SketchSnapResult{};
    hideManipulator();

    if (activeSketch_) {
        camTarget_ = activeSketch_->plane().origin;
        camForward_ = (-activeSketch_->plane().zAxis).normalized();
        camUp_ = activeSketch_->plane().yAxis.normalized();
        reSolveActiveSketch();
        fitViewToScene();
    }
    update();
}

void Viewport3D::exitSketchTask() {
    activeSketch_ = nullptr;
    activeSketchFeatTag_ = kNullTag;
    strokePointsUV_.clear();
    draggingSketchPointId_ = 0;
    currentSnap_ = SketchSnapResult{};
    camForward_ = Vec3{-0.57735, 0.57735, -0.57735}.normalized();
    camUp_ = Vec3{0.0, 0.0, 1.0};
    update();
}

void Viewport3D::setSketchTool(SketchInteractiveTool tool) {
    sketchTool_ = tool;
    strokePointsUV_.clear();
    draggingSketchPointId_ = 0;
    update();
}

void Viewport3D::reSolveActiveSketch() {
    if (!activeSketch_) return;
    const ExpressionTable* exprs = partDoc_ ? &partDoc_->expressions() : nullptr;
    lastSolveReport_ = SketchSolverAndTools::solve(*activeSketch_, exprs);
    emit sketchModified(lastSolveReport_);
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
        return Ray3D{orig, cb.fwd};
    }

    const Vec3 dir = (cb.fwd +
        cb.right * (ndcX * cb.aspect * cb.tanHalfFov) +
        cb.up * (ndcY * cb.tanHalfFov)).normalized();
    return Ray3D{cb.eye, dir};
}

QPointF Viewport3D::worldToScreen(const Vec3& worldPt, bool* inFrontOut) const {
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const Vec3 rel = worldPt - cb.eye;
    const double zCam = rel.dot(cb.fwd);
    const double xCam = rel.dot(cb.right);
    const double yCam = rel.dot(cb.up);

    const bool inFront = orthographic_ ? true : (zCam > 0.05);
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
        (ndcX + 1.0) * 0.5 * width(),
        (1.0 - ndcY) * 0.5 * height());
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
    initializeOpenGLFunctions();

    solidShader_ = std::make_unique<QOpenGLShaderProgram>();
    solidShader_->addShaderFromSourceCode(QOpenGLShader::Vertex, kSolidVertSrc);
    solidShader_->addShaderFromSourceCode(QOpenGLShader::Fragment, kSolidFragSrc);
    solidShader_->link();

    lineShader_ = std::make_unique<QOpenGLShaderProgram>();
    lineShader_->addShaderFromSourceCode(QOpenGLShader::Vertex, kLineVertSrc);
    lineShader_->addShaderFromSourceCode(QOpenGLShader::Fragment, kLineFragSrc);
    lineShader_->link();

    glGenVertexArrays(1, &vao_);
    glGenBuffers(1, &vbo_);
    glGenBuffers(1, &ebo_);

    glReady_ = true;
}

void Viewport3D::resizeGL(int w, int h) {
    const qreal dpr = devicePixelRatioF();
    glViewport(0, 0, std::max(1, qRound(w * dpr)), std::max(1, qRound(h * dpr)));
}

void Viewport3D::paintGL() {
    if (!glReady_) return;

    const qreal dpr = devicePixelRatioF();
    glViewport(0, 0, std::max(1, qRound(width() * dpr)), std::max(1, qRound(height() * dpr)));

    const ThemeTokens theme = HorizonTheme::tokens(themeMode_);
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const QMatrix4x4 viewMat = makeViewMatrix(cb, camTarget_);
    const QMatrix4x4 projMat = makeProjMatrix(cb, camDistance_, orthographic_);
    const QMatrix4x4 vpMat = projMat * viewMat;

    glClearColor(theme.viewportTopGrad.redF(), theme.viewportTopGrad.greenF(), theme.viewportTopGrad.blueF(), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    glBindVertexArray(vao_);
    glBindBuffer(GL_ARRAY_BUFFER, vbo_);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, ebo_);

    // 1. Smooth Vertical Studio Background Gradient Pass
    {
        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glDisable(GL_BLEND);

        const float tr = theme.viewportTopGrad.redF();
        const float tg = theme.viewportTopGrad.greenF();
        const float tb = theme.viewportTopGrad.blueF();
        const float br = theme.viewportBottomGrad.redF();
        const float bg = theme.viewportBottomGrad.greenF();
        const float bb = theme.viewportBottomGrad.blueF();

        const std::array<GpuLineVertex, 6> bgQuad{{
            {-1.0f, -1.0f, 0.0f, br, bg, bb, 1.0f},
            { 1.0f, -1.0f, 0.0f, br, bg, bb, 1.0f},
            { 1.0f,  1.0f, 0.0f, tr, tg, tb, 1.0f},
            {-1.0f, -1.0f, 0.0f, br, bg, bb, 1.0f},
            { 1.0f,  1.0f, 0.0f, tr, tg, tb, 1.0f},
            {-1.0f,  1.0f, 0.0f, tr, tg, tb, 1.0f},
        }};

        lineShader_->bind();
        lineShader_->setUniformValue("uScreenSpaceNdc", 1);
        lineShader_->setUniformValue("uSectionEnabled", 0);

        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(sizeof(bgQuad)), bgQuad.data(), GL_STREAM_DRAW);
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

    const Vec3 secN = sectionPlane_.zAxis.normalized();
    const QVector3D glSecOrig(
        static_cast<float>(sectionPlane_.origin.x),
        static_cast<float>(sectionPlane_.origin.y),
        static_cast<float>(sectionPlane_.origin.z));
    const QVector3D glSecNorm(
        static_cast<float>(secN.x),
        static_cast<float>(secN.y),
        static_cast<float>(secN.z));

    auto isFaceSelected = [&](SafeTag bodyTag, SafeTag featTag, int faceIdx) -> bool {
        for (const auto& r : selectedRefs_) {
            const bool ownerMatch = (r.bodyFeatureTag == kNullTag) ||
                                    (r.bodyFeatureTag == bodyTag) ||
                                    (r.bodyFeatureTag == featTag);
            if (!ownerMatch) continue;
            if (r.kind == SubshapeKind::Solid || r.kind == SubshapeKind::Shell) return true;
            if (r.kind == SubshapeKind::Face && r.transientIndex == faceIdx) return true;
        }
        return false;
    };

    auto isFaceHovered = [&](SafeTag bodyTag, SafeTag featTag, int faceIdx) -> bool {
        if (!hoverHit_.has_value()) return false;
        const bool ownerMatch = (hoverHit_->objectTag == bodyTag) || (hoverHit_->objectTag == featTag);
        if (!ownerMatch) return false;
        if (hoverHit_->kind == SubshapeKind::Solid) return true;
        return hoverHit_->kind == SubshapeKind::Face && hoverHit_->subshapeIndex == faceIdx;
    };

    auto isEdgeSelected = [&](SafeTag bodyTag, SafeTag featTag, int edgeIdx) -> bool {
        for (const auto& r : selectedRefs_) {
            const bool ownerMatch = (r.bodyFeatureTag == kNullTag) ||
                                    (r.bodyFeatureTag == bodyTag) ||
                                    (r.bodyFeatureTag == featTag);
            if (ownerMatch && r.kind == SubshapeKind::Edge && r.transientIndex == edgeIdx) {
                return true;
            }
        }
        return false;
    };

    auto isEdgeHovered = [&](SafeTag bodyTag, SafeTag featTag, int edgeIdx) -> bool {
        if (!hoverHit_.has_value()) return false;
        return ((hoverHit_->objectTag == bodyTag) || (hoverHit_->objectTag == featTag)) &&
               hoverHit_->kind == SubshapeKind::Edge &&
               hoverHit_->subshapeIndex == edgeIdx;
    };

    auto drawRenderMeshSolid = [&](
        const RenderMesh& mesh,
        const QMatrix4x4& modelMat,
        const ColorRgba& baseCol,
        float metallic,
        float roughness,
        float alpha,
        int shaderMode,
        SafeTag bodyTag,
        SafeTag featTag) {
        if (mesh.vertices.empty() || mesh.indices.empty()) return;

        std::vector<GpuSolidVertex> gpuVerts;
        gpuVerts.reserve(mesh.vertices.size());
        for (const auto& v : mesh.vertices) {
            float cr = baseCol.r;
            float cg = baseCol.g;
            float cbCol = baseCol.b;
            if (shaderMode != 3) {
                if (isFaceSelected(bodyTag, featTag, v.faceIndex)) {
                    cr = 0.96f; cg = 0.50f; cbCol = 0.08f; // NX Selection Orange
                } else if (isFaceHovered(bodyTag, featTag, v.faceIndex)) {
                    cr = 0.28f; cg = 0.74f; cbCol = 0.96f; // NX Hover Cyan
                }
            }
            gpuVerts.push_back(GpuSolidVertex{
                v.px, v.py, v.pz,
                v.nx, v.ny, v.nz,
                cr, cg, cbCol,
                v.scalarField});
        }

        solidShader_->bind();
        solidShader_->setUniformValue("uModel", modelMat);
        solidShader_->setUniformValue("uMVP", vpMat * modelMat);
        solidShader_->setUniformValue("uNormalMat", modelMat.normalMatrix());
        solidShader_->setUniformValue("uCameraPos", QVector3D(
            static_cast<float>(cb.eye.x), static_cast<float>(cb.eye.y), static_cast<float>(cb.eye.z)));
        solidShader_->setUniformValue("uCamForward", QVector3D(
            static_cast<float>(cb.fwd.x), static_cast<float>(cb.fwd.y), static_cast<float>(cb.fwd.z)));
        solidShader_->setUniformValue("uCamRight", QVector3D(
            static_cast<float>(cb.right.x), static_cast<float>(cb.right.y), static_cast<float>(cb.right.z)));
        solidShader_->setUniformValue("uCamUp", QVector3D(
            static_cast<float>(cb.up.x), static_cast<float>(cb.up.y), static_cast<float>(cb.up.z)));
        solidShader_->setUniformValue("uOrtho", orthographic_ ? 1 : 0);
        solidShader_->setUniformValue("uAlpha", alpha);
        solidShader_->setUniformValue("uRenderMode", shaderMode);
        solidShader_->setUniformValue("uMetallic", metallic);
        solidShader_->setUniformValue("uRoughness", roughness);
        solidShader_->setUniformValue("uSectionEnabled", sectionEnabled_ ? 1 : 0);
        solidShader_->setUniformValue("uSectionOrigin", glSecOrig);
        solidShader_->setUniformValue("uSectionNormal", glSecNorm);
        solidShader_->setUniformValue("uScalarMin", static_cast<float>(heatmapStats_.minValue));
        solidShader_->setUniformValue("uScalarMax", static_cast<float>(heatmapStats_.maxValue));

        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.0f, 1.0f);

        if (alpha < 0.99f) {
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        } else {
            glDisable(GL_BLEND);
        }

        glBufferData(
            GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(gpuVerts.size() * sizeof(GpuSolidVertex)),
            gpuVerts.data(),
            GL_STREAM_DRAW);
        glBufferData(
            GL_ELEMENT_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(mesh.indices.size() * sizeof(std::uint32_t)),
            mesh.indices.data(),
            GL_STREAM_DRAW);

        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuSolidVertex), reinterpret_cast<const void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(GpuSolidVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
        glEnableVertexAttribArray(2);
        glVertexAttribPointer(2, 3, GL_FLOAT, GL_FALSE, sizeof(GpuSolidVertex), reinterpret_cast<const void*>(6 * sizeof(float)));
        glEnableVertexAttribArray(3);
        glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(GpuSolidVertex), reinterpret_cast<const void*>(9 * sizeof(float)));

        glDrawElements(GL_TRIANGLES, static_cast<GLsizei>(mesh.indices.size()), GL_UNSIGNED_INT, nullptr);

        glDisable(GL_POLYGON_OFFSET_FILL);
        solidShader_->release();
    };

    auto drawRenderMeshEdges = [&](
        const RenderMesh& mesh,
        const QMatrix4x4& modelMat,
        const ColorRgba& defaultEdgeCol,
        bool drawAllEdges,
        SafeTag bodyTag,
        SafeTag featTag) {
        if (mesh.edges.empty()) return;

        std::vector<GpuLineVertex> lineVerts;
        for (const auto& ep : mesh.edges) {
            const bool sel = isEdgeSelected(bodyTag, featTag, ep.edgeIndex);
            const bool hov = isEdgeHovered(bodyTag, featTag, ep.edgeIndex);
            if (!drawAllEdges && !sel && !hov) continue;
            if (!ep.isSharpOrBoundary && renderStyle_ != RenderStyleMode::Wireframe && !sel && !hov) continue;
            if (ep.points.size() < 2) continue;

            ColorRgba c = defaultEdgeCol;
            if (sel) {
                c = ColorRgba{1.0f, 0.48f, 0.0f, 1.0f}; // Bright NX #FF7A00
            } else if (hov) {
                c = ColorRgba{0.18f, 0.80f, 1.0f, 1.0f}; // Hover Cyan
            }

            for (std::size_t i = 0; i + 1 < ep.points.size(); ++i) {
                const Vec3& a = ep.points[i];
                const Vec3& b = ep.points[i + 1];
                lineVerts.push_back(GpuLineVertex{
                    static_cast<float>(a.x), static_cast<float>(a.y), static_cast<float>(a.z),
                    c.r, c.g, c.b, c.a});
                lineVerts.push_back(GpuLineVertex{
                    static_cast<float>(b.x), static_cast<float>(b.y), static_cast<float>(b.z),
                    c.r, c.g, c.b, c.a});
            }
        }

        if (lineVerts.empty()) return;

        lineShader_->bind();
        lineShader_->setUniformValue("uScreenSpaceNdc", 0);
        lineShader_->setUniformValue("uModel", modelMat);
        lineShader_->setUniformValue("uMVP", vpMat * modelMat);
        lineShader_->setUniformValue("uSectionEnabled", sectionEnabled_ ? 1 : 0);
        lineShader_->setUniformValue("uSectionOrigin", glSecOrig);
        lineShader_->setUniformValue("uSectionNormal", glSecNorm);

        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);
        glLineWidth(1.0f);

        glBufferData(
            GL_ARRAY_BUFFER,
            static_cast<GLsizeiptr>(lineVerts.size() * sizeof(GpuLineVertex)),
            lineVerts.data(),
            GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
        glDisableVertexAttribArray(2);
        glDisableVertexAttribArray(3);

        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(lineVerts.size()));
        lineShader_->release();
    };

    // 2. Render Solids & Sheet/Curve Bodies
    int solidMode = 0;
    if (renderStyle_ == RenderStyleMode::ZebraAnalysis) solidMode = 1;
    else if (renderStyle_ == RenderStyleMode::ScalarHeatmap) solidMode = 2;

    const ColorRgba sharpEdgeCol = (themeMode_ == ThemeMode::HorizonDark)
        ? ColorRgba{0.78f, 0.84f, 0.91f, 0.90f}
        : ColorRgba{0.12f, 0.17f, 0.24f, 0.92f};

    const bool showAllEdges = (renderStyle_ == RenderStyleMode::ShadedWithEdges) ||
                              (renderStyle_ == RenderStyleMode::Wireframe) ||
                              (renderStyle_ == RenderStyleMode::TranslucentXRay);

    if (assyDoc_ && !assyDoc_->components().empty()) {
        for (const auto& comp : assyDoc_->components()) {
            if (!comp.visible || !comp.part) continue;
            const QMatrix4x4 modelMat = rigidTransformToMatrix(assyDoc_->effectiveTransform(comp));
            const auto& mat = comp.part->material();
            const ColorRgba col = comp.useOverrideColor ? comp.overrideColor : mat.baseColor;
            const float alpha = (renderStyle_ == RenderStyleMode::TranslucentXRay) ? 0.36f
                              : (isInSketchTask() ? 0.48f : 1.0f);

            for (const auto& b : comp.part->activeBodies()) {
                if (renderStyle_ != RenderStyleMode::Wireframe && !b.isCurve) {
                    if (alpha < 0.99f) glDepthMask(GL_FALSE);
                    drawRenderMeshSolid(b.mesh, modelMat, col, mat.metallic, mat.roughness, alpha, solidMode,
                                        comp.instanceTag, b.ownerFeatureTag);
                    if (alpha < 0.99f) glDepthMask(GL_TRUE);
                }
                drawRenderMeshEdges(b.mesh, modelMat, sharpEdgeCol, showAllEdges || b.isCurve,
                                    comp.instanceTag, b.ownerFeatureTag);
            }
        }
    } else if (partDoc_) {
        const auto& mat = partDoc_->material();
        const QMatrix4x4 identityMat;

        for (const auto& b : partDoc_->activeBodies()) {
            if (!partDoc_->layers().isObjectVisible(b.bodyTag) &&
                !partDoc_->layers().isObjectVisible(b.ownerFeatureTag)) {
                continue;
            }
            const ObjectDisplayProps props = partDoc_->layers().objectProps(b.bodyTag);
            ColorRgba col = props.hasCustomColor ? props.color : mat.baseColor;
            if (!props.hasCustomColor && b.isSheet) {
                col = ColorRgba{0.44f, 0.72f, 0.88f, 0.90f};
            }

            float alpha = std::clamp(1.0f - props.translucencyPercent / 100.0f, 0.1f, 1.0f);
            if (renderStyle_ == RenderStyleMode::TranslucentXRay) alpha = 0.36f;
            else if (isInSketchTask()) alpha = std::min(alpha, 0.52f);

            if (renderStyle_ != RenderStyleMode::Wireframe && !b.isCurve) {
                if (alpha < 0.99f) glDepthMask(GL_FALSE);
                drawRenderMeshSolid(b.mesh, identityMat, col, mat.metallic, mat.roughness, alpha, solidMode,
                                    b.bodyTag, b.ownerFeatureTag);
                if (alpha < 0.99f) glDepthMask(GL_TRUE);
            }

            const ColorRgba edgeCol = b.isCurve ? ColorRgba{0.0f, 0.58f, 0.78f, 1.0f} : sharpEdgeCol;
            drawRenderMeshEdges(b.mesh, identityMat, edgeCol, showAllEdges || b.isCurve,
                                b.bodyTag, b.ownerFeatureTag);
        }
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

        glDepthMask(GL_FALSE);
        drawRenderMeshSolid(previewMesh_, identityMat, prevCol, 0.3f, 0.4f, 0.48f, 3, kNullTag, kNullTag);
        glDepthMask(GL_TRUE);
        drawRenderMeshEdges(previewMesh_, identityMat, prevEdgeCol, true, kNullTag, kNullTag);
    }

    // 4. Interference Volume Highlight Meshes (Vivid Crimson)
    if (!interferenceMeshes_.empty()) {
        const QMatrix4x4 identityMat;
        glDepthMask(GL_FALSE);
        for (const auto& im : interferenceMeshes_) {
            drawRenderMeshSolid(im, identityMat, ColorRgba{0.96f, 0.12f, 0.16f, 1.0f},
                                0.2f, 0.35f, 0.76f, 3, kNullTag, kNullTag);
            drawRenderMeshEdges(im, identityMat, ColorRgba{1.0f, 0.2f, 0.2f, 1.0f}, true, kNullTag, kNullTag);
        }
        glDepthMask(GL_TRUE);
    }

    // 5. 3D Curvature Comb Spikes & Envelope
    if (!curvatureComb_.empty()) {
        std::vector<GpuLineVertex> combVerts;
        combVerts.reserve(curvatureComb_.size() * 4);
        for (std::size_t i = 0; i < curvatureComb_.size(); ++i) {
            const auto& t = curvatureComb_[i];
            combVerts.push_back({static_cast<float>(t.curvePoint.x), static_cast<float>(t.curvePoint.y), static_cast<float>(t.curvePoint.z),
                                 0.04f, 0.78f, 0.88f, 0.95f});
            combVerts.push_back({static_cast<float>(t.combTipPoint.x), static_cast<float>(t.combTipPoint.y), static_cast<float>(t.combTipPoint.z),
                                 0.04f, 0.78f, 0.88f, 0.95f});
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

        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(combVerts.size() * sizeof(GpuLineVertex)),
                     combVerts.data(), GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
        glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(combVerts.size()));
        lineShader_->release();
    }

    // 6. Composite Crisp HiDPI 2D HUD & Sketch Layer via OpenGL 3.3 Core Textured Quad
    // (100% immune to QOpenGL2PaintEngineEx Core Profile issues & preserves FBO alpha = 1.0!)
    {
        const int wPx = std::max(1, qRound(width() * dpr));
        const int hPx = std::max(1, qRound(height() * dpr));
        QImage hudImg(wPx, hPx, QImage::Format_RGBA8888_Premultiplied);
        hudImg.setDevicePixelRatio(dpr);
        hudImg.fill(Qt::transparent);
        {
            QPainter hudPainter(&hudImg);
            hudPainter.setRenderHint(QPainter::Antialiasing, true);
            hudPainter.setRenderHint(QPainter::TextAntialiasing, true);
            drawOverlayHudAndSketch(hudPainter);
        }

        static std::unique_ptr<QOpenGLShaderProgram> sHudShader;
        static unsigned int sHudTex = 0;
        if (!sHudShader) {
            sHudShader = std::make_unique<QOpenGLShaderProgram>();
            sHudShader->addShaderFromSourceCode(QOpenGLShader::Vertex,
                "#version 330 core\n"
                "layout(location = 0) in vec3 aPos;\n"
                "layout(location = 1) in vec4 aUv;\n"
                "out vec2 vUv;\n"
                "void main() { vUv = aUv.xy; gl_Position = vec4(aPos.xy, 0.0, 1.0); }\n");
            sHudShader->addShaderFromSourceCode(QOpenGLShader::Fragment,
                "#version 330 core\n"
                "in vec2 vUv;\n"
                "uniform sampler2D uHudTex;\n"
                "out vec4 FragColor;\n"
                "void main() { FragColor = texture(uHudTex, vUv); }\n");
            sHudShader->link();
        }
        if (sHudTex == 0) {
            glGenTextures(1, &sHudTex);
        }

        glDisable(GL_DEPTH_TEST);
        glDepthMask(GL_FALSE);
        glEnable(GL_BLEND);
        // Premultiplied RGBA source over opaque FBO while keeping FBO alpha = 1.0
        glBlendFuncSeparate(GL_ONE, GL_ONE_MINUS_SRC_ALPHA, GL_ZERO, GL_ONE);

        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, sHudTex);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, wPx, hPx, 0, GL_RGBA, GL_UNSIGNED_BYTE, hudImg.constBits());

        // QImage row 0 is top of widget (v=0 at NDC y=+1, v=1 at NDC y=-1)
        const std::array<GpuLineVertex, 6> hudQuad{{
            {-1.0f, -1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f},
            { 1.0f, -1.0f, 0.0f, 1.0f, 1.0f, 0.0f, 1.0f},
            { 1.0f,  1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f},
            {-1.0f, -1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 1.0f},
            { 1.0f,  1.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f},
            {-1.0f,  1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f},
        }};

        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        sHudShader->bind();
        sHudShader->setUniformValue("uHudTex", 0);
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(sizeof(hudQuad)), hudQuad.data(), GL_STREAM_DRAW);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(GpuLineVertex), reinterpret_cast<const void*>(3 * sizeof(float)));
        glDisableVertexAttribArray(2);
        glDisableVertexAttribArray(3);
        glDrawArrays(GL_TRIANGLES, 0, 6);
        sHudShader->release();
        glBindTexture(GL_TEXTURE_2D, 0);
    }

    glDisableVertexAttribArray(0);
    glDisableVertexAttribArray(1);
    glDisableVertexAttribArray(2);
    glDisableVertexAttribArray(3);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
    glUseProgram(0);
    glDisable(GL_BLEND);
    glEnable(GL_DEPTH_TEST);
    glDepthMask(GL_TRUE);
}

// ============================================================================
// 2D QPainter Overlays (Datum CSYS, PMI, Heatmap, WCS Triad, ViewCube, Sketch)
// ============================================================================

void Viewport3D::drawOverlayHudAndSketch(QPainter& painter) {
    const bool dark = (themeMode_ == ThemeMode::HorizonDark);

    // 1. Origin Datum CSYS + Active Datum Planes
    if (!isInSketchTask()) {
        drawDatumCsysOverlay(painter);
    }

    // 2. Interactive 2D Sketch Canvas (when in Sketch Task)
    if (isInSketchTask() && activeSketch_) {
        drawSketchCanvasOverlay(painter);
    }

    // 3. Thick Anti-Aliased Highlight Overlay for Selected / Hovered Edges & Vertices
    if (partDoc_ && !isInSketchTask()) {
        for (const auto& b : partDoc_->activeBodies()) {
            for (const auto& ep : b.mesh.edges) {
                bool sel = false;
                for (const auto& r : selectedRefs_) {
                    if ((r.bodyFeatureTag == kNullTag || r.bodyFeatureTag == b.bodyTag || r.bodyFeatureTag == b.ownerFeatureTag) &&
                        r.kind == SubshapeKind::Edge && r.transientIndex == ep.edgeIndex) {
                        sel = true;
                        break;
                    }
                }
                const bool hov = hoverHit_.has_value() &&
                                 (hoverHit_->objectTag == b.bodyTag || hoverHit_->objectTag == b.ownerFeatureTag) &&
                                 hoverHit_->kind == SubshapeKind::Edge &&
                                 hoverHit_->subshapeIndex == ep.edgeIndex;
                if (!sel && !hov) continue;

                QPainterPath edgePath;
                bool started = false;
                for (const Vec3& wp : ep.points) {
                    bool inFront = false;
                    const QPointF sp = worldToScreen(wp, &inFront);
                    if (!inFront) { started = false; continue; }
                    if (!started) { edgePath.moveTo(sp); started = true; }
                    else { edgePath.lineTo(sp); }
                }
                painter.setPen(QPen(sel ? QColor("#FF7A00") : QColor("#38BDF8"), sel ? 2.8 : 2.2));
                painter.setBrush(Qt::NoBrush);
                painter.drawPath(edgePath);
            }
        }
    }

    // 4. 3D PMI MBD Annotations (Projected Leaders, Dimensions & GD&T Feature Control Frames)
    if (partDoc_ && !partDoc_->pmiAnnotations().empty()) {
        QFont pmiFont(QStringLiteral("Microsoft YaHei UI"), 8);
        pmiFont.setBold(true);
        painter.setFont(pmiFont);
        const QFontMetricsF fm(pmiFont);

        for (const auto& pmi : partDoc_->pmiAnnotations()) {
            if (!pmi.visible) continue;
            bool visA = false, visL = false;
            const QPointF sA = worldToScreen(pmi.attachPointA, &visA);
            const QPointF sB = worldToScreen(pmi.attachPointB);
            const QPointF sL = worldToScreen(pmi.textLeaderPos, &visL);
            if (!visA || !visL) continue;

            const QColor pmiCol = dark ? QColor("#38BDF8") : QColor("#005A7A");
            const QColor boxBg  = dark ? QColor(28, 36, 46, 232) : QColor(255, 255, 255, 238);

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
            painter.setPen(dark ? QColor("#F1F5F9") : QColor("#0F172A"));
            painter.drawText(box, Qt::AlignCenter, txt);
        }
    }

    // 5. 3D Direct Manipulation Arrow Handle
    drawManipulatorOverlay(painter);

    // 6. Scalar Heatmap Rainbow Colorbar Legend
    if (renderStyle_ == RenderStyleMode::ScalarHeatmap) {
        const double barX = width() - 92.0;
        const double barY = 152.0;
        const double barW = 16.0;
        const double barH = 160.0;

        QRectF card(barX - 10.0, barY - 26.0, 94.0, barH + 46.0);
        painter.setPen(QPen(dark ? QColor("#475569") : QColor("#CBD5E1"), 1.0));
        painter.setBrush(dark ? QColor(24, 30, 38, 220) : QColor(255, 255, 255, 228));
        painter.drawRoundedRect(card, 6.0, 6.0);

        QFont fTitle(QStringLiteral("Microsoft YaHei UI"), 8);
        fTitle.setBold(true);
        painter.setFont(fTitle);
        painter.setPen(dark ? QColor("#E2E8F0") : QColor("#1E293B"));
        painter.drawText(QRectF(card.left() + 6, card.top() + 4, card.width() - 12, 18),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         heatmapTitle_.isEmpty() ? QStringLiteral("云图分析") : heatmapTitle_);

        QLinearGradient grad(barX, barY + barH, barX, barY);
        for (int i = 0; i <= 4; ++i) {
            const double t = i * 0.25;
            grad.setColorAt(t, rainbowColorAt(t));
        }
        painter.setPen(QPen(dark ? QColor("#94A3B8") : QColor("#334155"), 1.0));
        painter.setBrush(grad);
        painter.drawRect(QRectF(barX, barY, barW, barH));

        QFont fTick(QStringLiteral("Segoe UI"), 7);
        painter.setFont(fTick);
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

    // 7. Top-Left Mode Pill + Bottom-Left WCS Triad + Top-Right Interactive ViewCube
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
            case RenderStyleMode::TranslucentXRay: badgeText = QStringLiteral("半透明透视 (X-Ray)"); break;
            case RenderStyleMode::ZebraAnalysis:   badgeText = QStringLiteral("反射斑马纹 (Zebra)"); break;
            case RenderStyleMode::ScalarHeatmap:   badgeText = QStringLiteral("工程云图 (Heatmap)"); break;
            }
            if (sectionEnabled_) {
                badgeText += QStringLiteral("  ·  剖切开启");
            }
        }

        QFont pillFont(QStringLiteral("Microsoft YaHei UI"), 8);
        pillFont.setBold(true);
        painter.setFont(pillFont);
        const double pw = QFontMetricsF(pillFont).horizontalAdvance(badgeText) + 22.0;
        const QRectF pillRect(12.0, 10.0, pw, 24.0);
        painter.setPen(QPen(dark ? QColor("#36414F") : QColor("#CBD5E1"), 1.0));
        painter.setBrush(dark ? QColor(24, 30, 38, 200) : QColor(255, 255, 255, 212));
        painter.drawRoundedRect(pillRect, 12.0, 12.0);
        painter.setPen(isInSketchTask()
            ? (lastSolveReport_.state == SketchDofState::OverConstrained ? QColor("#DC2626") : QColor("#006487"))
            : (dark ? QColor("#CBD5E1") : QColor("#334155")));
        painter.drawText(pillRect, Qt::AlignCenter, badgeText);
    }

    drawWcsTriadHud(painter);
    drawViewCubeHud(painter);
}

void Viewport3D::drawDatumCsysOverlay(QPainter& painter) {
    auto renderCsys = [&](const CoordinateSystem& csys, double halfSz) {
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
        const std::array<PlaneQuad, 3> quads{{
            {csys.xAxis, csys.yAxis, QColor(0, 114, 178, 170),  QColor(56, 189, 248, 36)},
            {csys.yAxis, csys.zAxis, QColor(220, 38, 38, 150),  QColor(248, 113, 113, 28)},
            {csys.zAxis, csys.xAxis, QColor(22, 163, 74, 150),  QColor(74, 222, 128, 28)},
        }};

        for (const auto& q : quads) {
            QPolygonF poly;
            poly << sO
                 << worldToScreen(csys.origin + q.uDir * plSz)
                 << worldToScreen(csys.origin + q.uDir * plSz + q.vDir * plSz)
                 << worldToScreen(csys.origin + q.vDir * plSz);
            painter.setPen(QPen(q.border, 1.0, Qt::DashLine));
            painter.setBrush(q.fill);
            painter.drawPolygon(poly);
        }

        const QPointF sX = worldToScreen(csys.origin + csys.xAxis * halfSz);
        const QPointF sY = worldToScreen(csys.origin + csys.yAxis * halfSz);
        const QPointF sZ = worldToScreen(csys.origin + csys.zAxis * halfSz);

        drawHudArrow(painter, sO, sX, QColor("#DC2626"), 1.9, 6.2);
        drawHudArrow(painter, sO, sY, QColor("#16A34A"), 1.9, 6.2);
        drawHudArrow(painter, sO, sZ, QColor("#2563EB"), 1.9, 6.2);

        QFont f(QStringLiteral("Segoe UI"), 8);
        f.setBold(true);
        painter.setFont(f);
        painter.setPen(QColor("#DC2626")); painter.drawText(sX + QPointF(4, 4), QStringLiteral("XC"));
        painter.setPen(QColor("#16A34A")); painter.drawText(sY + QPointF(4, 4), QStringLiteral("YC"));
        painter.setPen(QColor("#2563EB")); painter.drawText(sZ + QPointF(4, -4), QStringLiteral("ZC"));
    };

    const double adaptiveAxisLen = std::clamp(camDistance_ * 0.14, 18.0, 65.0);
    if (partDoc_ && !partDoc_->activeDatums().empty()) {
        for (const auto& d : partDoc_->activeDatums()) {
            if (d.kind == FeatureKind::DatumCsys) {
                renderCsys(d.csys, adaptiveAxisLen);
            } else if (d.kind == FeatureKind::DatumPlane) {
                const double s = d.displayHalfSizeMm;
                QPolygonF pl;
                pl << worldToScreen(d.csys.origin - d.csys.xAxis * s - d.csys.yAxis * s)
                   << worldToScreen(d.csys.origin + d.csys.xAxis * s - d.csys.yAxis * s)
                   << worldToScreen(d.csys.origin + d.csys.xAxis * s + d.csys.yAxis * s)
                   << worldToScreen(d.csys.origin - d.csys.xAxis * s + d.csys.yAxis * s);
                painter.setPen(QPen(QColor("#0284C7"), 1.3, Qt::DashDotLine));
                painter.setBrush(QColor(14, 165, 233, 35));
                painter.drawPolygon(pl);
            }
        }
    } else {
        renderCsys(CoordinateSystem::worldXY(), adaptiveAxisLen);
    }
}

void Viewport3D::drawWcsTriadHud(QPainter& painter) {
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const QPointF origin(44.0, height() - 42.0);
    const double len = 28.0;

    auto projDir = [&](const Vec3& axis) -> QPointF {
        return QPointF(origin.x() + axis.dot(cb.right) * len,
                       origin.y() - axis.dot(cb.up) * len);
    };

    const QPointF px = projDir(Vec3{1, 0, 0});
    const QPointF py = projDir(Vec3{0, 1, 0});
    const QPointF pz = projDir(Vec3{0, 0, 1});

    drawHudArrow(painter, origin, px, QColor("#EF4444"), 2.0, 5.5);
    drawHudArrow(painter, origin, py, QColor("#22C55E"), 2.0, 5.5);
    drawHudArrow(painter, origin, pz, QColor("#3B82F6"), 2.0, 5.5);

    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor("#F59E0B"));
    painter.drawEllipse(origin, 2.8, 2.8);

    QFont f(QStringLiteral("Segoe UI"), 8);
    f.setBold(true);
    painter.setFont(f);
    painter.setPen(QColor("#EF4444")); painter.drawText(px + QPointF(3, 4), QStringLiteral("X"));
    painter.setPen(QColor("#22C55E")); painter.drawText(py + QPointF(3, 4), QStringLiteral("Y"));
    painter.setPen(QColor("#3B82F6")); painter.drawText(pz + QPointF(3, -3), QStringLiteral("Z"));
}

namespace {

struct ViewCubeFaceDef {
    const char* label;
    Vec3 normal;
    Vec3 uAxis;
    Vec3 vAxis;
    Vec3 targetCamForward;
    Vec3 targetCamUp;
};

constexpr std::array<ViewCubeFaceDef, 6> kViewCubeFaces{{
    {"前", { 0, -1,  0}, { 1,  0,  0}, {0, 0, 1}, { 0,  1,  0}, {0,  0, 1}},
    {"后", { 0,  1,  0}, {-1,  0,  0}, {0, 0, 1}, { 0, -1,  0}, {0,  0, 1}},
    {"右", { 1,  0,  0}, { 0,  1,  0}, {0, 0, 1}, {-1,  0,  0}, {0,  0, 1}},
    {"左", {-1,  0,  0}, { 0, -1,  0}, {0, 0, 1}, { 1,  0,  0}, {0,  0, 1}},
    {"顶", { 0,  0,  1}, { 1,  0,  0}, {0, 1, 0}, { 0,  0, -1}, {0,  1, 0}},
    {"底", { 0,  0, -1}, { 1,  0,  0}, {0,-1, 0}, { 0,  0,  1}, {0, -1, 0}},
}};

} // namespace

void Viewport3D::drawViewCubeHud(QPainter& painter) {
    const bool dark = (themeMode_ == ThemeMode::HorizonDark);
    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, width(), height());

    const QPointF center(width() - 64.0, 62.0);
    const double s = 23.0;

    auto projCubePt = [&](const Vec3& p) -> QPointF {
        return QPointF(center.x() + p.dot(cb.right) * s,
                       center.y() - p.dot(cb.up) * s);
    };

    struct ProjectedFace {
        double depth = 0.0;
        double facing = 0.0;
        QPolygonF poly;
        QString label;
    };
    std::vector<ProjectedFace> visFaces;

    for (const auto& fd : kViewCubeFaces) {
        const double facing = fd.normal.dot(-cb.fwd);
        if (facing <= 0.02) continue;
        QPolygonF poly;
        poly << projCubePt(fd.normal - fd.uAxis - fd.vAxis)
             << projCubePt(fd.normal + fd.uAxis - fd.vAxis)
             << projCubePt(fd.normal + fd.uAxis + fd.vAxis)
             << projCubePt(fd.normal - fd.uAxis + fd.vAxis);
        visFaces.push_back({facing, facing, poly, QString::fromUtf8(fd.label)});
    }

    std::sort(visFaces.begin(), visFaces.end(), [](const ProjectedFace& a, const ProjectedFace& b) {
        return a.depth < b.depth;
    });

    QFont cubeFont(QStringLiteral("Microsoft YaHei UI"), 8);
    cubeFont.setBold(true);
    painter.setFont(cubeFont);

    for (const auto& vf : visFaces) {
        const int shade = dark
            ? qRound(48 + 44 * vf.facing)
            : qRound(205 + 46 * vf.facing);
        const QColor fillCol = dark ? QColor(shade, shade + 10, shade + 22, 235)
                                    : QColor(shade - 10, shade - 4, shade, 238);
        painter.setPen(QPen(dark ? QColor("#94A3B8") : QColor("#334155"), 1.3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.setBrush(fillCol);
        painter.drawPolygon(vf.poly);

        QPointF centroid(0, 0);
        for (const QPointF& pt : vf.poly) centroid += pt;
        centroid /= static_cast<double>(vf.poly.size());

        painter.setPen(dark ? QColor("#F8FAFC") : QColor("#0F172A"));
        painter.drawText(QRectF(centroid.x() - 16, centroid.y() - 10, 32, 20), Qt::AlignCenter, vf.label);
    }

    // Interactive ISO Pill Button right below ViewCube
    const QRectF isoPill(center.x() - 38.0, center.y() + 40.0, 76.0, 20.0);
    painter.setPen(QPen(QColor("#006487"), 1.1));
    painter.setBrush(dark ? QColor(24, 56, 74, 225) : QColor(240, 249, 255, 235));
    painter.drawRoundedRect(isoPill, 10.0, 10.0);

    QFont isoFont(QStringLiteral("Microsoft YaHei UI"), 7);
    isoFont.setBold(true);
    painter.setFont(isoFont);
    painter.setPen(dark ? QColor("#7DD3FC") : QColor("#006487"));
    painter.drawText(isoPill, Qt::AlignCenter, QStringLiteral("等轴测 ISO"));
}

bool Viewport3D::handleViewCubeClick(const QPoint& pos) {
    const QPointF center(width() - 64.0, 62.0);
    const QRectF isoPill(center.x() - 38.0, center.y() + 40.0, 76.0, 20.0);
    if (isoPill.contains(pos)) {
        setStandardView(Vec3{-0.57735, 0.57735, -0.57735}, Vec3{0.0, 0.0, 1.0});
        emit statusPromptRequested(QStringLiteral("视图已切换至：正等轴测图 (ISO)"));
        return true;
    }

    const CameraBasis cb = computeCameraBasis(
        camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const double s = 23.0;
    auto projCubePt = [&](const Vec3& p) -> QPointF {
        return QPointF(center.x() + p.dot(cb.right) * s,
                       center.y() - p.dot(cb.up) * s);
    };

    int bestIdx = -1;
    double bestFacing = -1.0;
    for (std::size_t i = 0; i < kViewCubeFaces.size(); ++i) {
        const auto& fd = kViewCubeFaces[i];
        const double facing = fd.normal.dot(-cb.fwd);
        if (facing <= 0.02) continue;
        QPolygonF poly;
        poly << projCubePt(fd.normal - fd.uAxis - fd.vAxis)
             << projCubePt(fd.normal + fd.uAxis - fd.vAxis)
             << projCubePt(fd.normal + fd.uAxis + fd.vAxis)
             << projCubePt(fd.normal - fd.uAxis + fd.vAxis);
        if (poly.containsPoint(pos, Qt::OddEvenFill) && facing > bestFacing) {
            bestFacing = facing;
            bestIdx = static_cast<int>(i);
        }
    }

    if (bestIdx >= 0) {
        const auto& fd = kViewCubeFaces[static_cast<std::size_t>(bestIdx)];
        setStandardView(fd.targetCamForward, fd.targetCamUp);
        emit statusPromptRequested(QStringLiteral("视图已切换至：%1视图").arg(QString::fromUtf8(fd.label)));
        return true;
    }
    return false;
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

    // Outer Halo + Bold Shaded Shaft + Origin Grip + Cone Arrowhead
    const QColor glowCol = draggingManipulator_ ? QColor(255, 165, 0, 120) : QColor(232, 116, 0, 75);
    painter.setPen(QPen(glowCol, 8.0, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(s0, s1);

    painter.setPen(QPen(QColor("#E87400"), 3.4, Qt::SolidLine, Qt::RoundCap));
    painter.drawLine(s0, s1);

    painter.setPen(QPen(QColor("#7C2D12"), 1.4));
    painter.setBrush(QColor("#FDBA74"));
    painter.drawEllipse(s0, 4.5, 4.5);

    QPointF axis2D = s1 - s0;
    const double len2D = std::hypot(axis2D.x(), axis2D.y());
    const QPointF u = (len2D > 1e-3) ? (axis2D / len2D) : QPointF(0.0, -1.0);
    const QPointF n(-u.y(), u.x());

    QPolygonF cone;
    cone << (s1 + u * 8.0)
         << (s1 - u * 10.0 + n * 6.5)
         << (s1 - u * 10.0 - n * 6.5);
    painter.setPen(QPen(QColor("#7C2D12"), 1.3));
    painter.setBrush(draggingManipulator_ ? QColor("#FACC15") : QColor("#F59E0B"));
    painter.drawPolygon(cone);

    // Position On-Canvas Dimension Box right beside the arrow tip
    if (onCanvasInput_) {
        const int boxX = std::clamp(qRound(s1.x() + 16.0), 8, std::max(8, width() - onCanvasInput_->width() - 8));
        const int boxY = std::clamp(qRound(s1.y() - 12.0), 8, std::max(8, height() - onCanvasInput_->height() - 8));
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

// ============================================================================
// Interactive 2D Sketch Canvas Overlay
// ============================================================================

void Viewport3D::drawSketchCanvasOverlay(QPainter& painter) {
    if (!activeSketch_) return;
    const bool dark = (themeMode_ == ThemeMode::HorizonDark);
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

    const QPen minorPen(dark ? QColor(148, 163, 184, 24) : QColor(100, 116, 139, 28), 0.8);
    const QPen majorPen(dark ? QColor(148, 163, 184, 58) : QColor(71, 85, 105, 58), 1.0);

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
    drawHudArrow(painter, uvToScreen(Vec2{minU * 0.4, 0.0}), uvToScreen(Vec2{majorStep * 4.0, 0.0}), QColor("#DC2626"), 1.7, 6.0);
    drawHudArrow(painter, uvToScreen(Vec2{0.0, minV * 0.4}), uvToScreen(Vec2{0.0, majorStep * 4.0}), QColor("#16A34A"), 1.7, 6.0);
    painter.setPen(QColor("#DC2626")); painter.drawText(uvToScreen(Vec2{majorStep * 4.15, 0.0}) + QPointF(4, 4), QStringLiteral("+XC"));
    painter.setPen(QColor("#16A34A")); painter.drawText(uvToScreen(Vec2{0.0, majorStep * 4.15}) + QPointF(4, -2), QStringLiteral("+YC"));

    // 2. Determine DOF Color for Sketch Curves
    QColor dofColor = dark ? QColor("#38BDF8") : QColor("#0369A1"); // UnderConstrained Royal Blue
    if (lastSolveReport_.state == SketchDofState::FullyConstrained) {
        dofColor = dark ? QColor("#22C55E") : QColor("#15803D"); // Emerald Green
    } else if (lastSolveReport_.state == SketchDofState::OverConstrained) {
        dofColor = dark ? QColor("#F87171") : QColor("#DC2626"); // OverConstrained Crimson
    }

    // 3. Draw All Sketch Curves
    for (const auto& c : activeSketch_->curves()) {
        if (c.construction) {
            painter.setPen(QPen(dark ? QColor("#94A3B8") : QColor("#64748B"), 1.5, Qt::DashDotLine));
        } else {
            painter.setPen(QPen(dofColor, 2.3, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        }
        painter.setBrush(Qt::NoBrush);

        switch (c.type) {
        case SketchCurveType::LineSegment: {
            const auto* pa = activeSketch_->findPoint(c.p1);
            const auto* pb = activeSketch_->findPoint(c.p2);
            if (pa && pb) {
                painter.drawLine(uvToScreen(pa->pos), uvToScreen(pb->pos));
            }
            break;
        }
        case SketchCurveType::Circle: {
            const auto* pc = activeSketch_->findPoint(c.p1);
            if (pc) {
                QPainterPath path;
                for (int i = 0; i <= 64; ++i) {
                    const double a = (2.0 * kPi * i) / 64.0;
                    const QPointF sp = uvToScreen(pc->pos + Vec2{c.radius * std::cos(a), c.radius * std::sin(a)});
                    if (i == 0) path.moveTo(sp);
                    else path.lineTo(sp);
                }
                painter.drawPath(path);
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
                QPainterPath path;
                for (int i = 0; i <= 48; ++i) {
                    const double a = a0 + (a1 - a0) * (i / 48.0);
                    const QPointF sp = uvToScreen(pc->pos + Vec2{r * std::cos(a), r * std::sin(a)});
                    if (i == 0) path.moveTo(sp);
                    else path.lineTo(sp);
                }
                painter.drawPath(path);
            }
            break;
        }
        case SketchCurveType::Ellipse: {
            const auto* pc = activeSketch_->findPoint(c.p1);
            if (pc) {
                const double cs = std::cos(c.rotationRad);
                const double sn = std::sin(c.rotationRad);
                QPainterPath path;
                for (int i = 0; i <= 64; ++i) {
                    const double a = (2.0 * kPi * i) / 64.0;
                    const double lx = c.radius * std::cos(a);
                    const double ly = c.minorRadius * std::sin(a);
                    const Vec2 uv = pc->pos + Vec2{lx * cs - ly * sn, lx * sn + ly * cs};
                    const QPointF sp = uvToScreen(uv);
                    if (i == 0) path.moveTo(sp);
                    else path.lineTo(sp);
                }
                painter.drawPath(path);
            }
            break;
        }
        case SketchCurveType::Spline: {
            std::vector<Vec2> pts;
            for (int pid : c.splinePoints) {
                if (const auto* sp = activeSketch_->findPoint(pid)) pts.push_back(sp->pos);
            }
            if (pts.size() >= 2) {
                QPainterPath path;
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
                painter.drawPath(path);
            }
            break;
        }
        }
    }

    // 4. Draw All Sketch Points
    for (const auto& pt : activeSketch_->points()) {
        const QPointF sp = uvToScreen(pt.pos);
        painter.setPen(QPen(dark ? QColor("#0F172A") : QColor("#FFFFFF"), 1.2));
        painter.setBrush(pt.fixed ? QColor("#D97706") : dofColor);
        painter.drawEllipse(sp, 3.3, 3.3);
    }

    // 5. Draw Geometric Constraint Badges (H, V, ⊥, T, =, ◎, ∥)
    QFont badgeFont(QStringLiteral("Segoe UI"), 7);
    badgeFont.setBold(true);
    painter.setFont(badgeFont);

    auto entityMidUV = [&](int id, bool isPoint) -> std::optional<Vec2> {
        if (isPoint) {
            if (const auto* pt = activeSketch_->findPoint(id)) return pt->pos;
            return std::nullopt;
        }
        const auto* cv = activeSketch_->findCurve(id);
        if (!cv) return std::nullopt;
        if (cv->type == SketchCurveType::LineSegment) {
            const auto* a = activeSketch_->findPoint(cv->p1);
            const auto* b = activeSketch_->findPoint(cv->p2);
            if (a && b) return (a->pos + b->pos) * 0.5;
        } else if (const auto* c = activeSketch_->findPoint(cv->p1)) {
            return c->pos + Vec2{cv->radius * 0.707, cv->radius * 0.707};
        }
        return std::nullopt;
    };

    int badgeIdx = 0;
    for (const auto& con : activeSketch_->constraints()) {
        const QString glyph = constraintBadgeText(con.kind);
        if (glyph.isEmpty()) continue;
        const auto uvOpt = entityMidUV(con.entityA, con.entityAIsPoint);
        if (!uvOpt.has_value()) continue;

        const QPointF sp = uvToScreen(*uvOpt) + QPointF(8.0 + (badgeIdx % 2) * 14.0, -10.0);
        ++badgeIdx;
        const QRectF bRect(sp.x() - 8.0, sp.y() - 8.0, 16.0, 16.0);
        painter.setPen(QPen(con.conflicting ? QColor("#DC2626") : QColor("#0284C7"), 1.1));
        painter.setBrush(con.conflicting ? QColor("#FEE2E2") : (dark ? QColor("#1E293B") : QColor("#E0F2FE")));
        painter.drawRoundedRect(bRect, 4.0, 4.0);
        painter.setPen(con.conflicting ? QColor("#B91C1C") : (dark ? QColor("#7DD3FC") : QColor("#0369A1")));
        painter.drawText(bRect, Qt::AlignCenter, glyph);
    }

    // 6. Draw Driving Sketch Dimensions (Double-clickable!)
    QFont dimFont(QStringLiteral("Segoe UI"), 8);
    dimFont.setBold(true);
    painter.setFont(dimFont);
    const QFontMetricsF dimFm(dimFont);

    for (const auto& dim : activeSketch_->dimensions()) {
        Vec2 anchorA{0, 0}, anchorB{0, 0};
        bool hasTwo = false;

        if (dim.kind == SketchDimensionKind::Radius || dim.kind == SketchDimensionKind::Diameter) {
            const auto* cv = activeSketch_->findCurve(dim.entityA);
            if (!cv) continue;
            const auto* cp = activeSketch_->findPoint(cv->p1);
            if (!cp) continue;
            anchorA = cp->pos;
            anchorB = cp->pos + Vec2{cv->radius * 0.7071, cv->radius * 0.7071};
        } else if (dim.entityAIsPoint && dim.entityBIsPoint) {
            const auto* pa = activeSketch_->findPoint(dim.entityA);
            const auto* pb = activeSketch_->findPoint(dim.entityB);
            if (!pa || !pb) continue;
            anchorA = pa->pos;
            anchorB = pb->pos;
            hasTwo = true;
        } else if (!dim.entityAIsPoint) {
            const auto* cv = activeSketch_->findCurve(dim.entityA);
            if (!cv) continue;
            const auto* pa = activeSketch_->findPoint(cv->p1);
            const auto* pb = activeSketch_->findPoint(cv->p2);
            if (!pa || !pb) continue;
            anchorA = pa->pos;
            anchorB = pb->pos;
            hasTwo = true;
        } else {
            continue;
        }

        const Vec2 mid = (anchorA + anchorB) * 0.5;
        const Vec2 labelUV = mid + dim.labelOffsetUV;
        const QPointF sA = uvToScreen(anchorA);
        const QPointF sB = uvToScreen(anchorB);
        const QPointF sL = uvToScreen(labelUV);

        const QColor dCol = dim.conflicting ? QColor("#DC2626") : (dark ? QColor("#FBBF24") : QColor("#006487"));
        painter.setPen(QPen(dCol, 1.2));
        if (hasTwo) {
            const QPointF delta = sL - (sA + sB) * 0.5;
            const QPointF eA = sA + delta;
            const QPointF eB = sB + delta;
            painter.drawLine(sA, eA);
            painter.drawLine(sB, eB);
            drawHudArrow(painter, (eA + eB) * 0.5, eA, dCol, 1.2, 4.8);
            drawHudArrow(painter, (eA + eB) * 0.5, eB, dCol, 1.2, 4.8);
        } else {
            drawHudArrow(painter, sL, sB, dCol, 1.3, 5.2);
        }

        QString prefix;
        if (dim.kind == SketchDimensionKind::Diameter) prefix = QStringLiteral("Φ");
        else if (dim.kind == SketchDimensionKind::Radius) prefix = QStringLiteral("R");

        QString labelTxt = QStringLiteral("%1%2").arg(prefix).arg(dim.value, 0, 'f', 2);
        if (!dim.expressionName.empty()) {
            labelTxt = QStringLiteral("%1 = %2").arg(QString::fromStdString(dim.expressionName), labelTxt);
        }
        if (dim.referenceOnly) {
            labelTxt = QStringLiteral("(%1)").arg(labelTxt);
        }

        const double boxW = std::max(46.0, dimFm.horizontalAdvance(labelTxt) + 14.0);
        const QRectF pill(sL.x() - boxW * 0.5, sL.y() - 10.5, boxW, 21.0);
        painter.setPen(QPen(dCol, 1.4));
        painter.setBrush(dark ? QColor(24, 32, 42, 240) : QColor(255, 255, 255, 244));
        painter.drawRoundedRect(pill, 4.0, 4.0);
        painter.setPen(dim.conflicting ? QColor("#DC2626") : (dark ? QColor("#F8FAFC") : QColor("#0F172A")));
        painter.drawText(pill, Qt::AlignCenter, labelTxt);
    }

    // 7. Live Rubber-Band Preview for Active Sketch Drawing Tool
    const Vec2 curUV = currentSnap_.snappedUV;
    if (!strokePointsUV_.empty()) {
        painter.setPen(QPen(QColor("#E87400"), 1.9, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
        const Vec2 p0 = strokePointsUV_.front();
        const Vec2 pLast = strokePointsUV_.back();

        switch (sketchTool_) {
        case SketchInteractiveTool::ProfileContinuous:
        case SketchInteractiveTool::Line:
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
            for (std::size_t i = 0; i + 1 < strokePointsUV_.size(); ++i) {
                painter.drawLine(uvToScreen(strokePointsUV_[i]), uvToScreen(strokePointsUV_[i + 1]));
            }
            painter.drawLine(uvToScreen(pLast), uvToScreen(curUV));
            break;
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
        case SketchInteractiveTool::ObroundSlot:
            painter.drawLine(uvToScreen(p0), uvToScreen(strokePointsUV_.size() > 1 ? strokePointsUV_[1] : curUV));
            break;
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

    // 8. Inference Guide Lines & Orange NX Snap Marker
    if (currentSnap_.inferredHorizontal || currentSnap_.inferredVertical ||
        currentSnap_.inferredTangent || currentSnap_.inferredPerpendicular) {
        painter.setPen(QPen(QColor("#F97316"), 1.2, Qt::DashLine));
        painter.drawLine(uvToScreen(currentSnap_.guideLineStartUV), uvToScreen(currentSnap_.guideLineEndUV));
    }

    if (currentSnap_.kind != SketchSnapKind::None || !currentSnap_.badgeLabel.empty()) {
        const QPointF sp = uvToScreen(curUV);
        painter.setPen(QPen(QColor("#E87400"), 2.0));
        painter.setBrush(Qt::NoBrush);
        if (currentSnap_.kind == SketchSnapKind::Endpoint) {
            painter.drawRect(QRectF(sp.x() - 4.5, sp.y() - 4.5, 9.0, 9.0));
        } else if (currentSnap_.kind == SketchSnapKind::Midpoint) {
            QPolygonF tri{QPointF(sp.x(), sp.y() - 5.5), QPointF(sp.x() - 5.0, sp.y() + 4.5), QPointF(sp.x() + 5.0, sp.y() + 4.5)};
            painter.drawPolygon(tri);
        } else {
            painter.drawEllipse(sp, 5.0, 5.0);
        }

        if (!currentSnap_.badgeLabel.empty()) {
            const QString btxt = QString::fromStdString(currentSnap_.badgeLabel);
            const QRectF tagRect(sp.x() + 9.0, sp.y() - 18.0, 36.0, 16.0);
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor("#E87400"));
            painter.drawRoundedRect(tagRect, 3.0, 3.0);
            painter.setPen(Qt::white);
            painter.drawText(tagRect, Qt::AlignCenter, btxt);
        }
    }
}

// ============================================================================
// Mouse, Wheel, Double-Click, Quick Pick & Keyboard Interaction
// ============================================================================

namespace {

int findNearestSketchCurve(const Sketch& sk, const Vec2& uv, double maxTolMm, bool linesOnly = false) {
    int bestId = 0;
    double bestDist = maxTolMm;

    for (const auto& c : sk.curves()) {
        if (linesOnly && c.type != SketchCurveType::LineSegment) continue;
        double d = 1e30;
        if (c.type == SketchCurveType::LineSegment) {
            const auto* a = sk.findPoint(c.p1);
            const auto* b = sk.findPoint(c.p2);
            if (a && b) d = distanceVec2ToSegment(uv, a->pos, b->pos);
        } else if (c.type == SketchCurveType::Circle || c.type == SketchCurveType::Arc) {
            if (const auto* cp = sk.findPoint(c.p1)) {
                d = std::abs((uv - cp->pos).length() - c.radius);
            }
        }
        if (d < bestDist) {
            bestDist = d;
            bestId = c.id;
        }
    }
    return bestId;
}

} // namespace

void Viewport3D::mousePressEvent(QMouseEvent* event) {
    setFocus();
    const QPoint pos = event->position().toPoint();
    lastMousePos_ = pos;
    pressMousePos_ = pos;

    // Middle-drag Orbit / Shift+Middle Pan / Alt+Left Orbit / Right-drag Pan
    if (event->button() == Qt::MiddleButton) {
        if (event->modifiers() & Qt::ShiftModifier) {
            panning_ = true;
            setCursor(Qt::SizeAllCursor);
        } else {
            orbiting_ = true;
            setCursor(Qt::ClosedHandCursor);
        }
        return;
    }

    if (event->button() == Qt::RightButton) {
        if (isInSketchTask() && !strokePointsUV_.empty()) {
            if (sketchTool_ == SketchInteractiveTool::StudioSpline && strokePointsUV_.size() >= 2 && activeSketch_) {
                if (partDoc_) partDoc_->pushUndoMark("绘制艺术样条");
                activeSketch_->addSpline(strokePointsUV_);
                reSolveActiveSketch();
            }
            strokePointsUV_.clear();
            update();
            return;
        }
        panning_ = true;
        setCursor(Qt::SizeAllCursor);
        return;
    }

    if (event->button() == Qt::LeftButton && (event->modifiers() & Qt::AltModifier)) {
        orbiting_ = true;
        setCursor(Qt::ClosedHandCursor);
        return;
    }

    if (event->button() != Qt::LeftButton) {
        QOpenGLWidget::mousePressEvent(event);
        return;
    }

    // 1. Top-Right Interactive ViewCube Click
    if (handleViewCubeClick(pos)) {
        return;
    }

    // 2. 3D Manipulator Arrow Drag Start
    if (hitTestManipulator(pos)) {
        draggingManipulator_ = true;
        manipDragStartVal_ = manipulator_.currentValue;
        setCursor(Qt::SizeVerCursor);
        return;
    }

    // 3. Interactive In-Viewport 2D Sketch Task Tools
    if (isInSketchTask() && activeSketch_) {
        const double pickTolMm = std::max(1.5, camDistance_ * 0.018);
        const std::optional<Vec2> strokeStart =
            (strokePointsUV_.empty() || sketchTool_ == SketchInteractiveTool::SketchFillet)
                ? std::nullopt
                : std::optional<Vec2>(strokePointsUV_.back());
        currentSnap_ = SketchSolverAndTools::snapCursor(
            *activeSketch_, screenToSketchUV(pos), pickTolMm, strokeStart);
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
        case SketchInteractiveTool::Arc3Point: {
            strokePointsUV_.push_back(uv);
            if (strokePointsUV_.size() >= 3) {
                activeSketch_->addArc3Points(strokePointsUV_[0], strokePointsUV_[1], strokePointsUV_[2]);
                strokePointsUV_.clear();
                reSolveActiveSketch();
            }
            break;
        }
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
                        SketchSolverAndTools::filletCorner(*activeSketch_, lineA, hitLine, 5.0);
                        reSolveActiveSketch();
                    }
                }
            }
            break;
        }
        case SketchInteractiveTool::AddLinearDimension: {
            if (currentSnap_.targetPointId > 0) {
                if (strokePointsUV_.empty()) {
                    strokePointsUV_.push_back(Vec2{static_cast<double>(currentSnap_.targetPointId), 0.0});
                    strokePointsUV_.push_back(uv);
                    emit statusPromptRequested(QStringLiteral("已选第一个草图点，请点击第二个草图点标注线性尺寸"));
                } else if (strokePointsUV_.size() >= 2) {
                    const int ptA = static_cast<int>(std::round(strokePointsUV_[0].x));
                    const int ptB = currentSnap_.targetPointId;
                    strokePointsUV_.clear();
                    const auto* pa = activeSketch_->findPoint(ptA);
                    const auto* pb = activeSketch_->findPoint(ptB);
                    if (pa && pb && ptA != ptB) {
                        SketchDimension dim;
                        dim.kind = SketchDimensionKind::LinearParallel;
                        dim.entityA = ptA;
                        dim.entityB = ptB;
                        dim.entityAIsPoint = true;
                        dim.entityBIsPoint = true;
                        dim.value = (pb->pos - pa->pos).length();
                        dim.formulaText = QString::number(dim.value, 'f', 2).toStdString();
                        dim.labelOffsetUV = Vec2{0.0, 10.0};
                        activeSketch_->addDimension(dim);
                        reSolveActiveSketch();
                    }
                }
                break;
            }
            strokePointsUV_.clear();
            const int hitLine = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 1.8, true);
            if (hitLine > 0) {
                if (const auto* cv = activeSketch_->findCurve(hitLine)) {
                    const auto* pa = activeSketch_->findPoint(cv->p1);
                    const auto* pb = activeSketch_->findPoint(cv->p2);
                    if (pa && pb) {
                        SketchDimension dim;
                        dim.kind = SketchDimensionKind::LinearParallel;
                        dim.entityA = cv->p1;
                        dim.entityB = cv->p2;
                        dim.entityAIsPoint = true;
                        dim.entityBIsPoint = true;
                        dim.value = (pb->pos - pa->pos).length();
                        dim.formulaText = QString::number(dim.value, 'f', 2).toStdString();
                        dim.labelOffsetUV = Vec2{0.0, 10.0};
                        activeSketch_->addDimension(dim);
                        reSolveActiveSketch();
                    }
                }
            }
            break;
        }
        case SketchInteractiveTool::AddRadiusDiameterDim: {
            const int hitCurve = findNearestSketchCurve(*activeSketch_, uv, pickTolMm * 2.0, false);
            if (const auto* cv = activeSketch_->findCurve(hitCurve)) {
                if (cv->type == SketchCurveType::Circle || cv->type == SketchCurveType::Arc) {
                    SketchDimension dim;
                    dim.kind = (cv->type == SketchCurveType::Circle)
                        ? SketchDimensionKind::Diameter
                        : SketchDimensionKind::Radius;
                    dim.entityA = cv->id;
                    dim.entityAIsPoint = false;
                    dim.value = (dim.kind == SketchDimensionKind::Diameter) ? (cv->radius * 2.0) : cv->radius;
                    dim.formulaText = QString::number(dim.value, 'f', 2).toStdString();
                    dim.labelOffsetUV = Vec2{cv->radius + 8.0, cv->radius + 6.0};
                    activeSketch_->addDimension(dim);
                    reSolveActiveSketch();
                }
            }
            break;
        }
        }
        update();
        return;
    }

    // 4. 3D BVH Ray-Picking + Edge Chain Intent + Quick Pick (Shift+Left)
    const Ray3D ray = screenToWorldRay(pos);
    const CameraBasis cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
    const double worldPerPx = (2.0 * camDistance_ * cb.tanHalfFov) / std::max(1, height());
    const double pickRadMm = std::max(0.8, worldPerPx * 7.5);

    const bool allowFaces = (selectionFilter_ == SelectionFilterKind::NoFilter) ||
                            (selectionFilter_ == SelectionFilterKind::FaceOnly) ||
                            (selectionFilter_ == SelectionFilterKind::SolidBody);
    const bool allowEdges = (selectionFilter_ == SelectionFilterKind::NoFilter) ||
                            (selectionFilter_ == SelectionFilterKind::EdgeOnly);
    const bool allowVerts = (selectionFilter_ == SelectionFilterKind::NoFilter) ||
                            (selectionFilter_ == SelectionFilterKind::VertexPoint);

    std::vector<PickHit> allHits;
    if (selectionFilter_ != SelectionFilterKind::DatumOnly) {
        if (assyDoc_ && !assyDoc_->components().empty()) {
            for (const auto& comp : assyDoc_->components()) {
                if (!comp.visible || !comp.part) continue;
                const RigidTransform xf = assyDoc_->effectiveTransform(comp);
                const RigidTransform invXf = xf.inverse();
                const Ray3D localRay{invXf.applyPoint(ray.origin), invXf.applyVector(ray.direction).normalized()};
                for (const auto& b : comp.part->activeBodies()) {
                    auto hits = Tessellator::pickBody(
                        comp.instanceTag, comp.instanceName, b.brep, b.mesh,
                        localRay, pickRadMm, allowFaces, allowEdges, allowVerts);
                    for (auto& h : hits) {
                        h.hitPoint = xf.applyPoint(h.hitPoint);
                        h.hitNormal = xf.applyVector(h.hitNormal).normalized();
                        allHits.push_back(std::move(h));
                    }
                }
            }
        } else if (partDoc_) {
            for (const auto& b : partDoc_->activeBodies()) {
                if (!partDoc_->layers().isObjectSelectable(b.bodyTag)) continue;
                auto hits = Tessellator::pickBody(
                    b.bodyTag, b.name, b.brep, b.mesh,
                    ray, pickRadMm, allowFaces, allowEdges, allowVerts);
                allHits.insert(allHits.end(), hits.begin(), hits.end());
            }
        }
    }

    std::sort(allHits.begin(), allHits.end(), [](const PickHit& a, const PickHit& b) {
        const bool aEdgeOrVert = (a.kind == SubshapeKind::Edge || a.kind == SubshapeKind::Vertex);
        const bool bEdgeOrVert = (b.kind == SubshapeKind::Edge || b.kind == SubshapeKind::Vertex);
        if (aEdgeOrVert != bEdgeOrVert && std::abs(a.distanceAlongRay - b.distanceAlongRay) < 3.0) {
            return aEdgeOrVert;
        }
        return a.distanceAlongRay < b.distanceAlongRay;
    });

    const bool multiToggle = (event->modifiers() & Qt::ControlModifier) != 0;

    if ((event->modifiers() & Qt::ShiftModifier) && allHits.size() > 1) {
        showQuickPickMenu(event->globalPosition().toPoint(), allHits, multiToggle);
        return;
    }

    if (!allHits.empty()) {
        const PickHit& hit = allHits.front();
        const BrepBody* hitBrep = nullptr;
        SafeTag ownerTag = hit.objectTag;

        if (partDoc_) {
            if (const SceneBodyObject* sb = partDoc_->findBody(hit.objectTag)) {
                hitBrep = &sb->brep;
                ownerTag = (sb->ownerFeatureTag != kNullTag) ? sb->ownerFeatureTag : sb->bodyTag;
            }
        } else if (assyDoc_) {
            if (const AssemblyComponent* comp = assyDoc_->findComponent(hit.objectTag)) {
                if (comp->part && !comp->part->activeBodies().empty()) {
                    hitBrep = &comp->part->activeBodies().front().brep;
                }
            }
        }

        if (!multiToggle) {
            selectedRefs_.clear();
        }

        auto applySingleHit = [&](SubshapeKind kind, int idx) {
            TopoRef ref;
            ref.bodyFeatureTag = ownerTag;
            ref.kind = kind;
            ref.transientIndex = idx;
            if (hitBrep && !hitBrep->isNull()) {
                if (kind == SubshapeKind::Face && idx >= 1 && idx <= hitBrep->faceCount()) {
                    ref = hitBrep->makeFaceRef(idx, ownerTag);
                } else if (kind == SubshapeKind::Edge && idx >= 1 && idx <= hitBrep->edgeCount()) {
                    ref = hitBrep->makeEdgeRef(idx, ownerTag);
                } else if (kind == SubshapeKind::Vertex && idx >= 1 && idx <= hitBrep->vertexCount()) {
                    ref = hitBrep->makeVertexRef(idx, ownerTag);
                }
            }
            selectedRefs_.push_back(ref);
            emit entityPicked(ref, multiToggle);
        };

        if (selectionFilter_ == SelectionFilterKind::SolidBody) {
            applySingleHit(SubshapeKind::Solid, 1);
        } else if (hit.kind == SubshapeKind::Edge && hitBrep && !hitBrep->isNull() &&
                   edgeChainIntent_ != EdgeChainIntent::SingleEdge) {
            std::vector<int> chain;
            if (edgeChainIntent_ == EdgeChainIntent::TangentChain) {
                chain = hitBrep->tangentEdgeChain(hit.subshapeIndex);
            } else if (edgeChainIntent_ == EdgeChainIntent::FaceBoundary) {
                for (int fi = 1; fi <= hitBrep->faceCount(); ++fi) {
                    auto loop = hitBrep->faceBoundaryEdges(fi);
                    if (std::find(loop.begin(), loop.end(), hit.subshapeIndex) != loop.end()) {
                        chain = std::move(loop);
                        break;
                    }
                }
                if (chain.empty()) chain.push_back(hit.subshapeIndex);
            }
            for (std::size_t i = 0; i < chain.size(); ++i) {
                TopoRef r = hitBrep->makeEdgeRef(chain[i], ownerTag);
                selectedRefs_.push_back(r);
                emit entityPicked(r, multiToggle || i > 0);
            }
        } else {
            applySingleHit(hit.kind, hit.subshapeIndex);
        }

        update();
        return;
    }

    // 5. Datum CSYS Plane Picking Fallback (XY / YZ / ZX)
    {
        const double plSz = std::clamp(camDistance_ * 0.14, 18.0, 65.0) * 0.62;
        const std::array<std::pair<CoordinateSystem, const char*>, 3> planes{{
            {CoordinateSystem::worldXY(), "基准平面 XY"},
            {CoordinateSystem::worldYZ(), "基准平面 YZ"},
            {CoordinateSystem::worldZX(), "基准平面 ZX"},
        }};
        for (const auto& [pl, name] : planes) {
            QPolygonF quad;
            quad << worldToScreen(pl.origin)
                 << worldToScreen(pl.origin + pl.xAxis * plSz)
                 << worldToScreen(pl.origin + pl.xAxis * plSz + pl.yAxis * plSz)
                 << worldToScreen(pl.origin + pl.yAxis * plSz);
            if (quad.containsPoint(pos, Qt::OddEvenFill)) {
                SafeTag dTag = kNullTag;
                if (partDoc_ && !partDoc_->activeDatums().empty()) {
                    dTag = partDoc_->activeDatums().front().featureTag;
                }
                emit datumPlanePicked(dTag, pl);
                emit statusPromptRequested(QStringLiteral("已选择 %1").arg(QString::fromUtf8(name)));
                update();
                return;
            }
        }
    }

    if (!multiToggle) {
        clearSelection();
    }
}

void Viewport3D::mouseMoveEvent(QMouseEvent* event) {
    const QPoint pos = event->position().toPoint();
    const QPoint delta = pos - lastMousePos_;
    lastMousePos_ = pos;

    // Emit live 3D / Sketch world coordinates to Status Bar
    {
        const Ray3D r = screenToWorldRay(pos);
        if (isInSketchTask() && activeSketch_) {
            const Vec2 uv = screenToSketchUV(pos);
            emit cursorWorldCoordinatesChanged(activeSketch_->plane().toWorld(uv));
        } else {
            const Vec3 focalPt = r.origin + r.direction * camDistance_;
            emit cursorWorldCoordinatesChanged(focalPt);
        }
    }

    if (orbiting_) {
        const CameraBasis cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
        const double yaw = -delta.x() * 0.0075;
        const double pitch = -delta.y() * 0.0075;

        const Vec3 worldUp{0.0, 0.0, 1.0};
        Vec3 newFwd = rotateAroundAxis(cb.fwd, worldUp, yaw);
        Vec3 newUp  = rotateAroundAxis(cb.up,  worldUp, yaw);
        const Vec3 newRight = newFwd.cross(newUp).normalized();

        newFwd = rotateAroundAxis(newFwd, newRight, pitch).normalized();
        newUp  = newRight.cross(newFwd).normalized();

        camForward_ = newFwd;
        camUp_ = newUp;
        update();
        return;
    }

    if (panning_) {
        const CameraBasis cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
        const double worldPerPx = (2.0 * camDistance_ * cb.tanHalfFov) / std::max(1, height());
        camTarget_ = camTarget_ - cb.right * (delta.x() * worldPerPx) + cb.up * (delta.y() * worldPerPx);
        update();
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

    // Sketch Task Live Snap, Rubber-Band & Point Dragging
    if (isInSketchTask() && activeSketch_) {
        const double pickTolMm = std::max(1.5, camDistance_ * 0.018);
        const Vec2 rawUV = screenToSketchUV(pos);

        if (draggingSketchPointId_ > 0 && (event->buttons() & Qt::LeftButton)) {
            if (auto* pt = activeSketch_->findPoint(draggingSketchPointId_)) {
                pt->pos = rawUV;
                reSolveActiveSketch();
                return;
            }
        }

        if (sketchTool_ == SketchInteractiveTool::QuickTrim && (event->buttons() & Qt::LeftButton)) {
            if (SketchSolverAndTools::quickTrimAt(*activeSketch_, rawUV, pickTolMm * 1.4)) {
                reSolveActiveSketch();
                return;
            }
        }

        const std::optional<Vec2> strokeStart =
            (strokePointsUV_.empty() || sketchTool_ == SketchInteractiveTool::SketchFillet)
                ? std::nullopt
                : std::optional<Vec2>(strokePointsUV_.back());
        currentSnap_ = SketchSolverAndTools::snapCursor(
            *activeSketch_, rawUV, pickTolMm, strokeStart);
        update();
        return;
    }

    // Hover Pre-Highlighting in 3D Mode
    std::optional<PickHit> nextHover;
    if (partDoc_ && selectionFilter_ != SelectionFilterKind::DatumOnly) {
        const Ray3D ray = screenToWorldRay(pos);
        const CameraBasis cb = computeCameraBasis(camTarget_, camDistance_, camForward_, camUp_, width(), height());
        const double worldPerPx = (2.0 * camDistance_ * cb.tanHalfFov) / std::max(1, height());
        const double pickRadMm = std::max(0.8, worldPerPx * 7.0);

        const bool allowFaces = (selectionFilter_ == SelectionFilterKind::NoFilter) ||
                                (selectionFilter_ == SelectionFilterKind::FaceOnly) ||
                                (selectionFilter_ == SelectionFilterKind::SolidBody);
        const bool allowEdges = (selectionFilter_ == SelectionFilterKind::NoFilter) ||
                                (selectionFilter_ == SelectionFilterKind::EdgeOnly);
        const bool allowVerts = (selectionFilter_ == SelectionFilterKind::NoFilter) ||
                                (selectionFilter_ == SelectionFilterKind::VertexPoint);

        for (const auto& b : partDoc_->activeBodies()) {
            if (!partDoc_->layers().isObjectSelectable(b.bodyTag)) continue;
            auto hits = Tessellator::pickBody(
                b.bodyTag, b.name, b.brep, b.mesh, ray, pickRadMm, allowFaces, allowEdges, allowVerts);
            for (const auto& h : hits) {
                if (!nextHover.has_value() || h.distanceAlongRay < nextHover->distanceAlongRay) {
                    nextHover = h;
                }
            }
        }
    }

    const bool changed = (nextHover.has_value() != hoverHit_.has_value()) ||
        (nextHover.has_value() && hoverHit_.has_value() &&
         (nextHover->objectTag != hoverHit_->objectTag ||
          nextHover->kind != hoverHit_->kind ||
          nextHover->subshapeIndex != hoverHit_->subshapeIndex));
    if (changed) {
        hoverHit_ = nextHover;
        update();
    }
}

void Viewport3D::mouseReleaseEvent(QMouseEvent* event) {
    orbiting_ = false;
    panning_ = false;
    draggingManipulator_ = false;
    draggingSketchPointId_ = 0;
    unsetCursor();
    QOpenGLWidget::mouseReleaseEvent(event);
}

void Viewport3D::mouseDoubleClickEvent(QMouseEvent* event) {
    const QPoint pos = event->position().toPoint();

    if (isInSketchTask() && activeSketch_) {
        // 1. Finish StudioSpline on double-click
        if (sketchTool_ == SketchInteractiveTool::StudioSpline && strokePointsUV_.size() >= 2) {
            activeSketch_->addSpline(strokePointsUV_);
            strokePointsUV_.clear();
            reSolveActiveSketch();
            return;
        }

        // 2. Double-Click Sketch Driving Dimension to Edit Formula/Value Inline!
        const CoordinateSystem& pl = activeSketch_->plane();
        for (auto& dim : activeSketch_->dimensionsMut()) {
            Vec2 anchorA{0, 0}, anchorB{0, 0};
            if (dim.kind == SketchDimensionKind::Radius || dim.kind == SketchDimensionKind::Diameter) {
                const auto* cv = activeSketch_->findCurve(dim.entityA);
                if (!cv) continue;
                const auto* cp = activeSketch_->findPoint(cv->p1);
                if (!cp) continue;
                anchorA = cp->pos;
                anchorB = cp->pos + Vec2{cv->radius * 0.7071, cv->radius * 0.7071};
            } else if (dim.entityAIsPoint && dim.entityBIsPoint) {
                const auto* pa = activeSketch_->findPoint(dim.entityA);
                const auto* pb = activeSketch_->findPoint(dim.entityB);
                if (!pa || !pb) continue;
                anchorA = pa->pos;
                anchorB = pb->pos;
            } else if (!dim.entityAIsPoint) {
                const auto* cv = activeSketch_->findCurve(dim.entityA);
                if (!cv) continue;
                const auto* pa = activeSketch_->findPoint(cv->p1);
                const auto* pb = activeSketch_->findPoint(cv->p2);
                if (!pa || !pb) continue;
                anchorA = pa->pos;
                anchorB = pb->pos;
            } else {
                continue;
            }

            const Vec2 labelUV = (anchorA + anchorB) * 0.5 + dim.labelOffsetUV;
            const QPointF sL = worldToScreen(pl.toWorld(labelUV));
            if (QRectF(sL.x() - 36.0, sL.y() - 14.0, 72.0, 28.0).contains(pos)) {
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
                    if (parsed && newVal > 1e-4) {
                        dim.value = newVal;
                        dim.formulaText = clean.toStdString();
                        reSolveActiveSketch();
                    }
                }
                return;
            }
        }
    }

    QOpenGLWidget::mouseDoubleClickEvent(event);
}

void Viewport3D::wheelEvent(QWheelEvent* event) {
    const int deltaY = event->angleDelta().y();
    if (deltaY == 0) return;

    const QPoint cursorPos = event->position().toPoint();
    const Ray3D beforeRay = screenToWorldRay(cursorPos);
    const Vec3 focusPt = beforeRay.origin + beforeRay.direction * camDistance_;

    const double factor = (deltaY > 0) ? 0.86 : (1.0 / 0.86);
    camDistance_ = std::clamp(camDistance_ * factor, 2.0, 80000.0);

    const Ray3D afterRay = screenToWorldRay(cursorPos);
    const Vec3 afterPt = afterRay.origin + afterRay.direction * camDistance_;
    camTarget_ = camTarget_ + (focusPt - afterPt);

    update();
}

void Viewport3D::keyPressEvent(QKeyEvent* event) {
    if (event->key() == Qt::Key_F) {
        fitViewToScene();
        return;
    }
    if (event->key() == Qt::Key_F8) {
        snapToClosestOrthographicView();
        return;
    }
    if (event->key() == Qt::Key_Escape) {
        if (!strokePointsUV_.empty()) {
            strokePointsUV_.clear();
            update();
            return;
        }
        clearSelection();
        return;
    }
    if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) &&
        isInSketchTask() && activeSketch_ &&
        sketchTool_ == SketchInteractiveTool::StudioSpline &&
        strokePointsUV_.size() >= 2) {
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

    auto* headerAct = menu.addAction(QStringLiteral("🎯 快速拾取重叠几何体 (%1)").arg(hits.size()));
    headerAct->setEnabled(false);
    menu.addSeparator();

    const std::size_t maxItems = std::min<std::size_t>(hits.size(), 12);
    for (std::size_t i = 0; i < maxItems; ++i) {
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
        connect(act, &QAction::triggered, this, [this, h, multiToggle]() {
            if (!multiToggle) {
                selectedRefs_.clear();
            }
            TopoRef ref;
            ref.bodyFeatureTag = h.objectTag;
            ref.kind = h.kind;
            ref.transientIndex = h.subshapeIndex;

            if (partDoc_) {
                if (const SceneBodyObject* sb = partDoc_->findBody(h.objectTag)) {
                    const SafeTag ownerTag = (sb->ownerFeatureTag != kNullTag) ? sb->ownerFeatureTag : sb->bodyTag;
                    if (h.kind == SubshapeKind::Face) ref = sb->brep.makeFaceRef(h.subshapeIndex, ownerTag);
                    else if (h.kind == SubshapeKind::Edge) ref = sb->brep.makeEdgeRef(h.subshapeIndex, ownerTag);
                    else if (h.kind == SubshapeKind::Vertex) ref = sb->brep.makeVertexRef(h.subshapeIndex, ownerTag);
                }
            }
            selectedRefs_.push_back(ref);
            emit entityPicked(ref, multiToggle);
            update();
        });
    }

    menu.exec(globalPos);
}

} // namespace ugnx::ui

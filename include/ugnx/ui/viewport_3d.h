#pragma once

#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/types.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/sketch/sketch_solver.h"
#include "ugnx/ui/horizon_theme.h"
#include <QLineEdit>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QPoint>
#include <memory>
#include <vector>

namespace ugnx::ui {

enum class RenderStyleMode {
    ShadedWithEdges, // 带边着色 (NX Default)
    ShadedOnly,      // 艺术外观着色
    Wireframe,       // 静态线框
    TranslucentXRay, // 半透明透视
    ZebraAnalysis,   // 斑马纹反射分析
    ScalarHeatmap,   // 拔模 / 壁厚 / 曲率 / 偏差彩虹云图
};

enum class SelectionFilterKind {
    NoFilter,    // 无过滤 (智能全选)
    FaceOnly,    // 面
    EdgeOnly,    // 边
    SolidBody,   // 实体/片体
    VertexPoint, // 点/顶点
    DatumOnly,   // 基准平面/坐标系
};

enum class EdgeChainIntent {
    SingleEdge,      // 单条边
    TangentChain,    // 相切边链
    FaceBoundary,    // 面边界环
};

enum class SketchInteractiveTool {
    SelectAndDrag,
    ProfileContinuous,
    Line,
    CircleCenter,
    Arc3Point,
    Rectangle2Point,
    CenterRectangle,
    ObroundSlot,
    RegularPolygon,
    StudioSpline,
    QuickTrim,
    SketchFillet,
    AddLinearDimension,
    AddRadiusDiameterDim,
};

struct ManipulatorHandle3D {
    bool visible = false;
    Vec3 origin{0.0, 0.0, 0.0};
    Vec3 direction{0.0, 0.0, 1.0};
    double currentValue = 25.0;
    QString parameterKey; // Syncs directly with BlockUiDialogPanel field!
    QString unitSuffix = "mm";
};

class Viewport3D : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core {
    Q_OBJECT
public:
    explicit Viewport3D(QWidget* parent = nullptr);
    ~Viewport3D() override;

    void setPartDocument(PartDocument* doc);
    void setAssemblyDocument(AssemblyDocument* assyDoc); // Non-null when in Assembly mode
    void setThemeMode(ThemeMode mode);

    // Display & Section Controls
    void setRenderStyle(RenderStyleMode style);
    [[nodiscard]] RenderStyleMode renderStyle() const noexcept { return renderStyle_; }
    void setSelectionFilter(SelectionFilterKind filter) noexcept { selectionFilter_ = filter; }
    void setEdgeChainIntent(EdgeChainIntent intent) noexcept { edgeChainIntent_ = intent; }

    void setDynamicSectionEnabled(bool enabled, const CoordinateSystem& clipPlane = CoordinateSystem::worldZX());
    [[nodiscard]] bool isDynamicSectionEnabled() const noexcept { return sectionEnabled_; }
    [[nodiscard]] const CoordinateSystem& sectionPlane() const noexcept { return sectionPlane_; }
    void setSectionOffset(double offsetMm);

    // Camera Controls (Standard NX Views + Smooth Fit + F8 Snap Closest Ortho)
    void fitViewToScene();
    void setStandardView(const Vec3& forwardDir, const Vec3& upDir);
    void snapToClosestOrthographicView(); // F8!

    // SIMPL Live Translucent Preview Body + Interference Red Bodies + Curvature Comb
    void setPreviewBody(const std::optional<BrepBody>& body, bool isSubtractPreview = false);
    void clearPreviewBody();
    void setInterferenceBodies(const std::vector<BrepBody>& redBodies);
    void setCurvatureComb(const std::vector<CurvatureCombTooth>& comb);
    void setHeatmapLegend(const QString& title, const ScalarFieldStats& stats);

    // 3D Direct Manipulation Arrow Handle + On-Canvas Floating Dimension Box
    void setManipulator(const ManipulatorHandle3D& handle);
    void hideManipulator();

    // Selection Access
    [[nodiscard]] const std::vector<TopoRef>& currentSelection() const noexcept { return selectedRefs_; }
    void setCurrentSelection(const std::vector<TopoRef>& refs);
    void clearSelection();

    // Interactive In-Viewport 2D Sketch Task Environment
    void enterSketchTask(Sketch* activeSketch, SafeTag sketchFeatureTag);
    void exitSketchTask();
    [[nodiscard]] bool isInSketchTask() const noexcept { return activeSketch_ != nullptr; }
    [[nodiscard]] Sketch* activeSketch() const noexcept { return activeSketch_; }
    void setSketchTool(SketchInteractiveTool tool);
    [[nodiscard]] SketchInteractiveTool sketchTool() const noexcept { return sketchTool_; }
    [[nodiscard]] const SketchSolveReport& lastSketchSolveReport() const noexcept { return lastSolveReport_; }
    void reSolveActiveSketch();

signals:
    void entityPicked(const TopoRef& ref, bool multiSelectToggle);
    void datumPlanePicked(SafeTag datumFeatureTag, const CoordinateSystem& plane);
    void manipulatorDragged(const QString& parameterKey, double newValue);
    void sketchModified(const SketchSolveReport& report);
    void cursorWorldCoordinatesChanged(const Vec3& pos);
    void statusPromptRequested(const QString& prompt);

protected:
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void paintGL() override;

    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;

private:
    Ray3D screenToWorldRay(const QPoint& logicalPos) const;
    QPointF worldToScreen(const Vec3& worldPt, bool* inFrontOut = nullptr) const;
    Vec2 screenToSketchUV(const QPoint& logicalPos) const;

    void drawOverlayHudAndSketch(QPainter& painter);
    void drawViewCubeHud(QPainter& painter);
    void drawWcsTriadHud(QPainter& painter);
    void drawDatumCsysOverlay(QPainter& painter);
    void drawManipulatorOverlay(QPainter& painter);
    void drawSketchCanvasOverlay(QPainter& painter);
    bool handleViewCubeClick(const QPoint& pos);
    bool hitTestManipulator(const QPoint& pos) const;
    void showQuickPickMenu(const QPoint& globalPos, const std::vector<PickHit>& hits, bool multiToggle);

    PartDocument* partDoc_ = nullptr;
    AssemblyDocument* assyDoc_ = nullptr;
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    RenderStyleMode renderStyle_ = RenderStyleMode::ShadedWithEdges;
    SelectionFilterKind selectionFilter_ = SelectionFilterKind::NoFilter;
    EdgeChainIntent edgeChainIntent_ = EdgeChainIntent::SingleEdge;

    // Camera (Orbit target + distance + orthonormal right/up/forward)
    Vec3 camTarget_{0.0, 0.0, 0.0};
    double camDistance_ = 260.0;
    Vec3 camForward_{-0.57735, 0.57735, -0.57735};
    Vec3 camUp_{0.0, 0.0, 1.0};
    bool orthographic_ = false;

    // Mouse interaction state
    QPoint lastMousePos_;
    QPoint pressMousePos_;
    bool orbiting_ = false;
    bool panning_ = false;
    bool draggingManipulator_ = false;
    double manipDragStartVal_ = 0.0;

    // Dynamic Sectioning
    bool sectionEnabled_ = false;
    CoordinateSystem sectionPlane_ = CoordinateSystem::worldZX();

    // Preview & Analysis Overlays
    bool hasPreview_ = false;
    bool previewIsSubtract_ = false;
    RenderMesh previewMesh_;
    std::vector<RenderMesh> interferenceMeshes_;
    std::vector<CurvatureCombTooth> curvatureComb_;
    QString heatmapTitle_;
    ScalarFieldStats heatmapStats_;

    // Selection & Hover
    std::vector<TopoRef> selectedRefs_;
    std::optional<PickHit> hoverHit_;

    // 3D Handle + On-Canvas Floating Input
    ManipulatorHandle3D manipulator_;
    QLineEdit* onCanvasInput_ = nullptr;

    // Sketch Task State
    Sketch* activeSketch_ = nullptr;
    SafeTag activeSketchFeatTag_ = kNullTag;
    SketchInteractiveTool sketchTool_ = SketchInteractiveTool::SelectAndDrag;
    SketchSolveReport lastSolveReport_;
    SketchSnapResult currentSnap_;
    std::vector<Vec2> strokePointsUV_;
    int draggingSketchPointId_ = 0;

    // OpenGL Shaders & Buffers
    std::unique_ptr<QOpenGLShaderProgram> solidShader_;
    std::unique_ptr<QOpenGLShaderProgram> lineShader_;
    unsigned int vao_ = 0;
    unsigned int vbo_ = 0;
    unsigned int ebo_ = 0;
    bool glReady_ = false;
};

} // namespace ugnx::ui

#pragma once

#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/types.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/sketch/sketch_solver.h"
#include "ugnx/ui/horizon_theme.h"
#include "ugnx/ui/ui_design_tokens.h"
#include <QElapsedTimer>
#include <QImage>
#include <QLineF>
#include <QKeyEvent>
#include <QLineEdit>
#include <QMouseEvent>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLShaderProgram>
#include <QOpenGLWidget>
#include <QPoint>
#include <QString>
#include <QTimer>
#include <QWheelEvent>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <unordered_map>
#include <vector>

namespace ugnx::ui {

enum class RenderStyleMode {
    ShadedWithEdges, // 带边着色 (NX Default)
    ShadedOnly,      // 艺术外观着色
    Wireframe,       // 静态线框
    WireframeDimmedHidden = 6, // 淡化隐藏线 (keep existing toolbar indices)
    TranslucentXRay = 3, // 半透明透视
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
    ConnectedChain = 3,
    ConnectedStopIntersection,
    FaceBoundary = 2,    // 面边界环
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
    SketchChamfer,
    SketchOffset,
    SketchMirror,
    SketchProject3D,
    PickConstraintEntities,
    EllipseCenter,
    ArcCenterEndpoints,
    Circle3Point,
    RotatedRectangle3Pt,
    SketchPoint,
    QuickExtend,
    MakeCorner,
    RapidDimensionSmart,
};

enum class OverlayColor : std::uint8_t { Slot1, Slot2, Amber, AxisX, AxisY, AxisZ, Neutral, Dim, Success };

struct OverlaySeg {
    Vec3 a, b;
    OverlayColor color = OverlayColor::Slot1;
    float widthPx = 2.0f;
    Qt::PenStyle style = Qt::SolidLine;
    bool arrowA = false, arrowB = false;
    bool halo = true;
    // For a view-scaled tick, b defines its direction from a.
    float lengthPx = 0;
};
struct OverlayArrow {
    Vec3 origin, dir;
    float lengthPx = 56.f;
    OverlayColor color = OverlayColor::Amber;
    QString tag, vcKey;
};
struct OverlayArc {
    Vec3 center, e1, e2;
    double sweepRad = 0;
    float radiusPx = 48.f;
    OverlayColor color = OverlayColor::Slot1;
    bool fillSector = true;
    Qt::PenStyle style = Qt::SolidLine;
};
enum class MarkerShape : std::uint8_t { Dot, Ring, Cross, Target, Cog, RightAngle, PlaneGlyph, CenterCross };
struct OverlayMarker {
    Vec3 p;
    MarkerShape shape = MarkerShape::Dot;
    OverlayColor color = OverlayColor::Slot1;
    float sizePx = 10.f;
    Vec3 aux1{}, aux2{};
};
struct OverlayBox {
    Vec3 corner[8];
    OverlayColor color = OverlayColor::Amber;
    bool dims = true;
    Vec3 axis[3];
    double len[3];
};
struct OverlayQuad {
    Vec3 center, u, v;
    float halfPx = 60.f;
    OverlayColor color = OverlayColor::Amber;
    float fillAlpha = 0.14f;
};
struct OverlayLabel {
    Vec3 anchor;
    QString main, sub;
    OverlayColor accent = OverlayColor::Slot1;
    bool primary = false;
    QPointF preferredOffsetPx{56, -40};
    Vec3 radialDirection{};
    float radialAnchorPx = 0;
};

struct MeasurementOverlay3D {
    bool active = false;
    bool isDualEntity = false;
    Vec3 pointA{0.0, 0.0, 0.0};
    Vec3 pointB{0.0, 0.0, 0.0};
    bool showDeltaXYZ = false;
    bool hasCenterAxis = false;
    Vec3 centerA{0.0, 0.0, 0.0};
    Vec3 centerB{0.0, 0.0, 0.0};
    double primaryValueMm = 0.0;
    double secondaryAngleDeg = 0.0;
    QString badgeText;
    QString subBadgeText;
    int schema = 1;
    std::vector<OverlaySeg> segs;
    std::vector<OverlayArrow> arrows;
    std::vector<OverlayArc> arcs;
    std::vector<OverlayMarker> markers;
    std::vector<OverlayBox> boxes;
    std::vector<OverlayQuad> quads;
    std::vector<OverlayLabel> labels;
    int pinId = 0;
    QString pinTag;
    std::uint64_t shapeRevision = 0;
    bool stale = false;
};

struct ImportProgressViewState {
    bool visible = false;
    bool finished = false;
    bool failed = false;
    bool canceling = false;
    QString titleText, stageText;
    int percent = 0;
    QString etaText, detailError;
};

struct ManipulatorHandle3D {
    bool visible = false;
    Vec3 origin{0.0, 0.0, 0.0};
    Vec3 direction{0.0, 0.0, 1.0};
    double currentValue = 25.0;
    QString parameterKey; // Syncs directly with BlockUiDialogPanel field!
    QString unitSuffix = "mm";
};

class HeadsUpViewToolbar;
class SelectionChip;
class InContextBanner;

class Viewport3D : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core {
    Q_OBJECT
public:
    explicit Viewport3D(QWidget* parent = nullptr);
    ~Viewport3D() override;

    void setPartDocument(PartDocument* doc);
    void setAssemblyDocument(AssemblyDocument* assyDoc); // Non-null when in Assembly mode
    // In-context modeling keeps peer appearances unless see-through is requested.
    void setContextAssemblyForWorkPart(AssemblyDocument* contextAssy, SafeTag workCompInstanceTag);
    void clearContextAssemblyForWorkPart();
    [[nodiscard]] SafeTag contextWorkComponentTag() const noexcept { return contextWorkCompTag_; }
    void setContextPeersSeeThru(bool seeThru);
    [[nodiscard]] bool isContextPeersSeeThru() const noexcept { return contextPeersSeeThru_; }

    // 3D Component Degrees of Freedom (DOF) Arrows & Examine Geometry Defect Markers
    void setDisplayedComponentDof(const std::optional<ComponentDofInfo>& dofInfo);
    void clearDisplayedComponentDof();
    void setGeometryDefectMarkers(const std::vector<GeometryDefectItem>& defects);
    void clearGeometryDefectMarkers();

    void setThemeMode(ThemeMode mode);

    // Display & Section Controls
    void setRenderStyle(RenderStyleMode style);
    [[nodiscard]] RenderStyleMode renderStyle() const noexcept { return renderStyle_; }
    void setSelectionFilter(SelectionFilterKind filter) noexcept { selectionFilter_ = filter; }
    void setAdaptiveDirectionPicking(bool enabled);
    void setModelSketchRegionPickingAllowed(bool allowed);
    void setEdgeChainIntent(EdgeChainIntent intent) noexcept { edgeChainIntent_ = intent; }
    void setFaceSelectionRule(FaceSelectionRule rule) noexcept { faceSelectionRule_ = rule; }
    [[nodiscard]] FaceSelectionRule faceSelectionRule() const noexcept { return faceSelectionRule_; }
    [[nodiscard]] SelectionFilterKind selectionFilter() const noexcept { return selectionFilter_; }
    [[nodiscard]] EdgeChainIntent edgeChainIntent() const noexcept { return edgeChainIntent_; }
    void setWheelZoomInverted(bool inverted) noexcept { invertWheelZoom_ = inverted; }
    [[nodiscard]] bool isWheelZoomInverted() const noexcept { return invertWheelZoom_; }
    void setTrackpadNavigationMode(bool enabled);
    [[nodiscard]] bool isTrackpadNavigationMode() const noexcept { return trackpadNavigationMode_; }
    void setRotateAboutCursor(bool enabled) noexcept { rotateAboutCursor_ = enabled; }
    [[nodiscard]] bool rotateAboutCursor() const noexcept { return rotateAboutCursor_; }
    void setOrthographicProjection(bool ortho) { orthographic_ = ortho; update(); }
    [[nodiscard]] bool isOrthographicProjection() const noexcept { return orthographic_; }
    void setPointSnapMode(PointSnapMode mode) noexcept { pointSnapMode_ = mode; }
    [[nodiscard]] PointSnapMode pointSnapMode() const noexcept { return pointSnapMode_; }

    void setDynamicSectionEnabled(
        bool enabled,
        const CoordinateSystem& clipPlane = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}});
    [[nodiscard]] bool isDynamicSectionEnabled() const noexcept { return sectionEnabled_; }
    [[nodiscard]] const CoordinateSystem& sectionPlane() const noexcept { return sectionPlane_; }
    void setSectionOffset(double offsetMm);

    // Camera Controls (Standard NX Views + Smooth Fit + F8 Snap Closest Ortho)
    [[nodiscard]] Vec3 cameraForward() const noexcept { return camForward_; }
    [[nodiscard]] Vec3 cameraUp() const noexcept { return camUp_; }
    [[nodiscard]] Vec3 cameraTarget() const noexcept { return camTarget_; }
    [[nodiscard]] double cameraDistance() const noexcept { return camDistance_; }
    [[nodiscard]] double virtualTrackballRadiusPx() const noexcept;
    void rollViewByDegrees(double clockwiseDegrees);
    void fitViewToScene();
    void setTrimetricView();
    void setIsometricView();
    void setWcsVisible(bool visible);
    [[nodiscard]] bool isWcsVisible() const noexcept;
    void setWcsDynamicsActive(bool active);
    [[nodiscard]] bool isWcsDynamicsActive() const noexcept { return wcsDynamicsActive_; }
    [[nodiscard]] CoordinateSystem wcsFrame() const noexcept;
    void setWcsFrame(const CoordinateSystem& csys);
    void alignWcsToSelection();
    void setPreviewCsys(const std::optional<CoordinateSystem>& csys, SafeTag editingDatumTag = kNullTag);
    void clearPreviewCsys();
    [[nodiscard]] const std::optional<CoordinateSystem>& previewCsys() const noexcept { return previewCsys_; }
    void setSketchPlacementPreview(const std::optional<CoordinateSystem>& frame);
    void clearSketchPlacementPreview();
    [[nodiscard]] std::optional<CoordinateSystem> sketchPlacementPreview() const noexcept { return sketchPlacementPreview_; }
    void setSketchPlacementCollector(const QString& key);
    void setPartMoveBodyTag(SafeTag sceneBodyTag);
    [[nodiscard]] SafeTag partMoveBodyTag() const noexcept { return partMoveBodyTag_; }
    [[nodiscard]] const RigidTransform& partMovePreviewTransform() const noexcept { return partMoveDeltaXf_; }
    void resetPartMovePreviewTransform();
    [[nodiscard]] QImage captureHighResImage(int widthPx = 2560, int heightPx = 1440,
                                             bool transparentBackground = false);
    void setStandardView(const Vec3& forwardDir, const Vec3& upDir);
    void snapToClosestOrthographicView(); // F8!

    // SIMPL Live Translucent Preview Body + Interference Red Bodies + Curvature Comb
    void setPreviewBody(const std::optional<BrepBody>& body, bool isSubtractPreview = false);
    void clearPreviewBody();
    void setInterferenceBodies(const std::vector<BrepBody>& redBodies);
    void setCurvatureComb(const std::vector<CurvatureCombTooth>& comb);
    void setHeatmapLegend(const QString& title, const ScalarFieldStats& stats);

    // Interactive X-Form / NURBS Control Pole Cage Editing
    void setNurbsPoleCage(const std::optional<NurbsControlGrid>& grid, SafeTag targetBodyTag = kNullTag, int faceIndex = 1);
    void clearNurbsPoleCage();
    [[nodiscard]] bool hasNurbsPoleCage() const noexcept { return nurbsCage_.has_value(); }
    [[nodiscard]] const std::optional<NurbsControlGrid>& nurbsPoleCage() const noexcept { return nurbsCage_; }

    // 3D Direct Manipulation Arrow Handle + On-Canvas Floating Dimension Box + 3D Measure Overlay
    void setManipulator(const ManipulatorHandle3D& handle);
    void hideManipulator();
    void setMeasurementOverlay(const MeasurementOverlay3D& overlay);
    void clearMeasurementOverlay();
    void setConstructionHighlights(const std::vector<TopoRef>& refs);
    int pinMeasurement(MeasurementOverlay3D ov);
    void unpinMeasurement(int pinId);
    void clearPinnedMeasurements();
    [[nodiscard]] const std::vector<MeasurementOverlay3D>& pinnedMeasurements() const noexcept { return pinnedOverlays_; }
    void markPinnedStale(std::uint64_t currentShapeRevision);
    void setImportProgressState(const ImportProgressViewState& state);
    void clearImportProgressState();
    [[nodiscard]] const ImportProgressViewState& importProgressState() const noexcept { return importProgress_; }

    // Multi-Slot Selection Access (Slot 1 Amber #D97706 vs Slot 2 Bamboo #2F855A) + Assembly 6-DOF Move
    [[nodiscard]] const std::vector<TopoRef>& currentSelection() const noexcept { return selectedRefs_; }
    [[nodiscard]] bool isDispatchingBoxPicks() const noexcept { return dispatchingBoxPicks_; }
    void setCurrentSelection(const std::vector<TopoRef>& refs);
    void setDualSlotHighlights(const std::vector<TopoRef>& slot1Orange, const std::vector<TopoRef>& slot2);
    void clearSelection();
    void setAssemblyMoveComponentTag(SafeTag instanceTag);
    [[nodiscard]] SafeTag assemblyMoveComponentTag() const noexcept { return assyMoveCompTag_; }

    // Interactive In-Viewport 2D Sketch Task Environment
    void enterSketchTask(Sketch* activeSketch, SafeTag sketchFeatureTag);
    void exitSketchTask();
    [[nodiscard]] bool isInSketchTask() const noexcept { return activeSketch_ != nullptr; }
    [[nodiscard]] Sketch* activeSketch() const noexcept { return activeSketch_; }
    void setSketchTool(SketchInteractiveTool tool);
    [[nodiscard]] SketchInteractiveTool sketchTool() const noexcept { return sketchTool_; }
    [[nodiscard]] const SketchSolveReport& lastSketchSolveReport() const noexcept { return lastSolveReport_; }
    void reSolveActiveSketch();
    [[nodiscard]] const std::vector<std::pair<int, bool>>& pickedSketchEntities() const noexcept { return pickedSketchEntities_; }
    void clearPickedSketchEntities();
    void setSketchSliceActive(bool sliceOn);
    [[nodiscard]] bool isSketchSliceActive() const noexcept { return sketchSliceActive_; }
    void setShowOpenEndsDiagnostic(bool show);
    [[nodiscard]] bool showOpenEndsDiagnostic() const noexcept { return showOpenEndsDiag_; }
    void togglePickedSketchConstruction();
    [[nodiscard]] const std::vector<std::pair<SafeTag, int>>& selectedSketchRegions() const noexcept { return selectedSketchRegions_; }
    void clearSelectedSketchRegions();

    // ---- V4.1 HUD contract (implemented by WP2) ----
    void setHudToolbarVisible(bool visible);
    [[nodiscard]] bool isHudToolbarVisible() const noexcept;
    void setCursorPrompt(const QString& prompt);          // dialog step cue mirrored near cursor; "" hides
    void setCursorBadgeEnabled(bool enabled) noexcept;
    [[nodiscard]] QString selectionSummaryText() const;   // "2 个面 · 1 条边"; "" when nothing selected
    [[nodiscard]] QString hoverSummaryText() const;       // "圆柱面 Ø47.00 mm · 拉伸(2)"; "" when no hover
    void setDatumDisplayVisible(bool visible);
    [[nodiscard]] bool isDatumDisplayVisible() const noexcept;
    void setSketchDisplayVisible(bool visible);
    [[nodiscard]] bool isSketchDisplayVisible() const noexcept;
    void rollView90(bool clockwise);
    [[nodiscard]] static Vec3 viewCubeRegionDirection(const QString& face, double u, double v);
    [[nodiscard]] static bool viewCubeLabelVisible(double facing) noexcept { return facing >= 0.30; }

signals:
    void pinnedMeasurementsChanged(int count);
    void vectorArrowDoubleClicked(const QString& vcKey);
    void importCancelRequested();
    void importErrorDetailsRequested(const QString& detailError);
    void nurbsPoleMoved(int uIndex, int vIndex, const Vec3& newWorldPos, const NurbsControlGrid& updatedGrid);
    void middleButtonClicked();
    void trackpadNavigationModeChanged(bool enabled);
    void contextMenuRequestedAt(const QPoint& globalPos, const std::optional<PickHit>& topHit);
    void radialCommandTriggered(const QString& commandId);
    void wcsFrameChanged(const CoordinateSystem& newWcs);
    void partBodyMoveDragged(SafeTag sceneBodyTag, const RigidTransform& deltaTransform);
    void deleteShortcutPressed();
    void entityPicked(const TopoRef& ref, bool multiSelectToggle);
    void boxSelectionCompleted(const std::vector<TopoRef>& refs, bool additive);
    void datumPlanePicked(SafeTag datumFeatureTag, const CoordinateSystem& plane);
    void datumDisplayVisibilityChanged(bool visible);
    void manipulatorDragged(const QString& parameterKey, double newValue);
    void sketchRegionPicked(SafeTag sketchFeatureTag, int regionId, bool additive);
    void sketchModified(const SketchSolveReport& report);
    void sketchConstraintEntitiesPicked(const std::vector<std::pair<int, bool>>& entityIdsAndIsPoint);
    void assemblyComponentMoved(SafeTag instanceTag, const RigidTransform& newTransform);
    void assemblyComponentDoubleClicked(SafeTag instanceTag);
    void datumCsysDoubleClicked(SafeTag datumFeatureTag);
    void cursorWorldCoordinatesChanged(const Vec3& pos);
    void statusPromptRequested(const QString& prompt);
    void selectionClearRequested();   // user clicked ✕ on the selection chip
    void escapeIdle();                // Esc with no viewport-transient operation to cancel

protected:
    bool event(QEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void enterEvent(QEnterEvent* event) override;
    void leaveEvent(QEvent* event) override;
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
    friend class UX_WP2;
    friend class SketchPlacement;
    void repositionHud();
    void syncSelectionChip();
    void syncContextBanner();
    void clearHover();
    void resetCursorBadge();
    void armCursorBadge();
    void updateModelHover(const QPoint& pos);
    bool canShowCursorBadge() const;
    void drawBrandWatermark(QPainter& painter, const QRectF& pinPill);
    void drawCursorBadge(QPainter& painter, const QRectF& snapLabel);
    std::optional<std::uint64_t> hudSignature(qreal dpr) const;
    bool hasVertexHighlights() const;
    void zoomAt(const QPoint& pos, double factor);
    double worldPickRadiusMm() const;
    Vec3 visibleSnapPoint(const BrepBody& body, const PickHit& hit, const RigidTransform& xf,
                          std::string* badge = nullptr) const;
    SketchSnapResult sketchSnapAt(const Vec2& uv, const std::optional<Vec2>& strokeStart) const;
    Ray3D screenToWorldRay(const QPoint& logicalPos) const;
    QPointF worldToScreen(const Vec3& worldPt, bool* inFrontOut = nullptr) const;
    Vec2 screenToSketchUV(const QPoint& logicalPos) const;

    void drawOverlayHudAndSketch(QPainter& painter);
    void drawComponentDofOverlay(QPainter& painter);
    void drawGeometryDefectOverlay(QPainter& painter);
    void drawNurbsPoleCage(QPainter& painter) const;
    int nurbsPoleAt(const QPoint& pos) const;
    void drawViewCubeHud(QPainter& painter);
    void drawWcsTriadHud(QPainter& painter);
    void drawDatumCsysOverlay(QPainter& painter);
    void drawSketchPlacementPreview(QPainter& painter);
    void drawManipulatorOverlay(QPainter& painter);
    void drawMeasurementOverlay(QPainter& painter);
    struct OverlayLayout;
    void drawLegacyMeasurement(QPainter& painter, const MeasurementOverlay3D& ov, OverlayLayout& layout);
    void drawOverlayPrimitives(QPainter& painter, const MeasurementOverlay3D& ov, double alphaScale,
                               OverlayLayout& layout);
    void drawOverlayLabel(QPainter& painter, const MeasurementOverlay3D& ov, QPointF anchor,
                          QPointF offset, QString main, QString sub, QColor accent, bool primary,
                          bool compact, OverlayLayout& layout, QPointF radialDirection = {});
    QString liveArrowAt(QPointF pos) const;
    void drawMeasurementAndImportControls(QPainter& painter);
    void drawImportProgressCard(QPainter& painter, const QRectF& pinPill);
    void requestImportCancel();
    void drawBoxSelectionOverlay(QPainter& painter);
    void drawExplosionTracesAndTriad(QPainter& painter);
    void drawSketchCanvasOverlay(QPainter& painter);
    [[nodiscard]] bool effectiveContextPeersSeeThru() const noexcept;
    void rebuildSectionCapCache(const AssemblyComponent* work, bool seeThruPeers);
    void refreshModelSketchCache();
    bool profileCommandActive() const;
    using RegionKey = std::pair<SafeTag, int>;
    std::optional<RegionKey> modelSketchRegionAt(const QPoint& pos);
    void selectSketchRegion(RegionKey region, bool additive);
    QColor regionColor(RegionKey region) const;
    std::optional<SketchDimension> smartLineDimension(const QPoint& cursor) const;
    int sketchDimensionAt(const QPoint& pos) const;
    bool updateCubeHover(const QPoint& pos);
    bool handleViewCubeClick(const QPoint& pos);
    bool hitTestManipulator(const QPoint& pos) const;
    enum class TriadTarget { Assembly, Part, Wcs };
    std::optional<CoordinateSystem> triadFrame(TriadTarget target) const;
    void drawTriad(QPainter& painter, TriadTarget target);
    int hitTestTriad(const QPoint& pos, TriadTarget target) const;
    void dragTriad(const QPoint& pos, bool smooth);
    enum class PickPurpose { Select, QuickPick, Camera, SketchProjection, Activation };
    enum class SketchPickTarget { None, Plane, Path, Direction, Origin };
    bool pickingDirection() const noexcept;
    SelectionFilterKind effectiveSelectionFilter() const noexcept;
    std::vector<PickHit> hitsAt(const QPoint& pos, PickPurpose purpose = PickPurpose::Select) const;
    RigidTransform partPlacement(SafeTag bodyTag) const;
    TopoRef pickRef(const PickHit& hit, SubshapeKind kind, int index) const;
    std::optional<TopoRef> datumAxisAt(const QPoint& pos, QLineF* projected = nullptr) const;
    bool tryPickDatum(const QPoint& pos, bool toggle, bool axesOnly = false);
    void selectPickedRef(const TopoRef& ref, bool toggle);
    void quickPickHeld();
    [[nodiscard]] Vec3 resolveOrbitPivotAt(const QPoint& pos) const;
    void beginOrbit(const QPoint& pos, bool forceLinearRoll = false);
    void resetCameraDrag();
    void applyOrbitScreenXY(double dxPx, double dyPx, const Vec3& pivotWorld);
    void applyScreenNormalRoll(double clockwiseRadians, const Vec3& pivotWorld);
    void applyPanScreenXY(double dxPx, double dyPx);
    void armTrackpadRollHud(const Vec3& pivot);
    void finishSketchStroke();
    int renderWidth() const { return captureSize_.isValid() ? captureSize_.width() : width(); }
    int renderHeight() const { return captureSize_.isValid() ? captureSize_.height() : height(); }
    void showQuickPickMenu(const QPoint& globalPos, const std::vector<PickHit>& hits, bool multiToggle);

    PartDocument* partDoc_ = nullptr;
    AssemblyDocument* assyDoc_ = nullptr;
    AssemblyDocument* contextAssyDoc_ = nullptr;
    SafeTag contextWorkCompTag_ = kNullTag;
    bool contextPeersSeeThru_ = false;
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    ds::UiPalette hudPalette_ = ds::palette(themeMode_);
    RenderStyleMode renderStyle_ = RenderStyleMode::ShadedWithEdges;
    SelectionFilterKind selectionFilter_ = SelectionFilterKind::NoFilter;
    SketchPickTarget sketchPickTarget_ = SketchPickTarget::None;
    bool adaptiveDirectionPicking_ = false;
    bool modelSketchRegionPickingAllowed_ = true;
    EdgeChainIntent edgeChainIntent_ = EdgeChainIntent::SingleEdge;
    FaceSelectionRule faceSelectionRule_ = FaceSelectionRule::SingleFace;
    PointSnapMode pointSnapMode_ = PointSnapMode::AutoInfer;

    // Camera (Orbit target + distance + orthonormal right/up/forward)
    Vec3 camTarget_{0.0, 0.0, 0.0};
    double camDistance_ = 260.0;
    Vec3 camForward_{-0.57735, 0.57735, -0.57735};
    Vec3 camUp_{0.0, 0.0, 1.0};
    bool orthographic_ = false;
    bool invertWheelZoom_ = false;
    bool rotateAboutCursor_ = true;
#ifdef Q_OS_MACOS
    bool trackpadNavigationMode_ = true;
#else
    bool trackpadNavigationMode_ = false;
#endif
    Vec3 orbitPivotWorld_;
    bool orbitScreenRollMode_ = false;
    bool orbitLinearRollMode_ = false;

    enum class TrackpadScrollMode { None, Orbit, Pan, ScreenRoll, Zoom };
    TrackpadScrollMode trackpadMode_ = TrackpadScrollMode::None;
    Qt::KeyboardModifiers trackpadLatchedMods_ = Qt::NoModifier;
    Vec3 trackpadPivotWorld_;
    bool trackpadRollHudActive_ = false;
    QTimer trackpadRollHudTimer_;

    // Mouse interaction & Rubber-band Box Selection state
    QPoint lastMousePos_;
    Qt::MouseButtons cancelledButtons_;
    QPoint pressMousePos_;
    bool orbiting_ = false;
    bool panning_ = false;
    bool zoomDragging_ = false;
    QPoint mb2PressPos_, rightPressPos_;
    bool rightDragPans_ = false, rightPanning_ = false;
    bool rightPressPending_ = false, radialMenuActive_ = false;
    int radialHoverSector_ = -1;
    QTimer* quickPickHoldTimer_ = nullptr;
    bool consumeLeftRelease_ = false, quickPickOpen_ = false;
    bool draggingManipulator_ = false;
    double manipDragStartVal_ = 0.0;
    bool boxSelecting_ = false;
    bool dispatchingBoxPicks_ = false;
    QPoint boxCurrentPos_;

    // Dynamic Sectioning + Solid Section Cap Meshes
    bool sectionEnabled_ = false;
    CoordinateSystem sectionPlane_{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, -1.0, 0.0}};
    std::vector<RenderMesh> sectionCapMeshes_;
    std::vector<ColorRgba> sectionCapColors_;
    bool sectionCapDirty_ = true;

    // Preview & Analysis Overlays
    bool hasPreview_ = false;
    bool previewIsSubtract_ = false;
    RenderMesh previewMesh_;
    std::vector<RenderMesh> interferenceMeshes_;
    std::vector<CurvatureCombTooth> curvatureComb_;
    std::optional<ComponentDofInfo> displayedDof_;
    std::vector<GeometryDefectItem> defectMarkers_;
    std::optional<NurbsControlGrid> nurbsCage_;
    SafeTag nurbsTargetBodyTag_ = kNullTag;
    int nurbsFaceIndex_ = 1;
    int hoveredPoleIndex_ = -1;
    int draggingPoleIndex_ = -1;
    QString heatmapTitle_;
    ScalarFieldStats heatmapStats_;
    MeasurementOverlay3D measurementOverlay_;
    std::vector<MeasurementOverlay3D> pinnedOverlays_;
    int nextPinId_ = 1, hoveredPinId_ = 0;
    struct PinLabelHit { QRectF rect; int id; QString value; };
    std::vector<PinLabelHit> pinLabelHits_;
    std::vector<std::pair<QLineF, QString>> liveArrowHits_;
    QRectF pinClearRect_;
    ImportProgressViewState importProgress_;
    QWidget* importCard_ = nullptr;
    QRectF importCardRect_, importActionRect_, importDetailsRect_;
    QElapsedTimer importElapsed_, importFinishedElapsed_;
    QTimer importHudTimer_;
    bool suppressImportCompletion_ = false;

    // Selection, Multi-Slot Highlights & Hover
    std::vector<TopoRef> selectedRefs_;
    std::vector<TopoRef> slot1OrangeRefs_;
    std::vector<TopoRef> slot2Refs_;
    std::vector<TopoRef> constructionRefs_;
    std::optional<PickHit> hoverHit_;
    QLineF hoveredDatumAxis_;
    std::string hoverSnapBadge_;

    // 3D Handle + On-Canvas Floating Input + Assembly 6-DOF Move Triad
    ManipulatorHandle3D manipulator_;
    QLineEdit* onCanvasInput_ = nullptr;
    SafeTag assyMoveCompTag_ = kNullTag;
    SafeTag partMoveBodyTag_ = kNullTag;
    RigidTransform partMoveDeltaXf_;
    CoordinateSystem wcs_;
    bool wcsVisible_ = false, wcsDynamicsActive_ = false;
    std::optional<CoordinateSystem> previewCsys_;
    std::optional<CoordinateSystem> sketchPlacementPreview_;
    SafeTag previewCsysEditingTag_ = kNullTag;
    TriadTarget dragTarget_ = TriadTarget::Assembly;
    int triadHandle_ = 0; // 1..3 translate, 4..6 rotate
    CoordinateSystem dragStartFrame_;
    RigidTransform dragStartXf_;

    // Sketch Task State + On-Cursor Dynamic Input Boxes
    Sketch* activeSketch_ = nullptr;
    SafeTag activeSketchFeatTag_ = kNullTag;
    SketchInteractiveTool sketchTool_ = SketchInteractiveTool::SelectAndDrag;
    SketchSolveReport lastSolveReport_;
    SketchSnapResult currentSnap_;
    bool sketchSliceActive_ = false;
    bool showOpenEndsDiag_ = false;
    int pendingSketchCurveId_ = 0;
    std::vector<SketchClosedRegion> activeSketchRegions_;
    std::vector<SketchOpenEndDiagnostic> openSketchEnds_;
    std::vector<RegionKey> selectedSketchRegions_;
    std::optional<RegionKey> hoveredSketchRegion_;
    struct ModelSketchCache {
        std::uint64_t signature = 0;
        CoordinateSystem plane;
        std::vector<SketchClosedRegion> regions;
        std::vector<RenderMesh> regionMeshes;
        RenderMesh curves;
        RenderMesh constructionCurves;
    };
    std::map<SafeTag, ModelSketchCache> modelSketches_;
    std::vector<Vec2> strokePointsUV_;
    int draggingSketchPointId_ = 0;
    int draggingSketchDimId_ = 0;
    std::vector<std::pair<int, bool>> pickedSketchEntities_; // {id, isPoint}
    QLineEdit* dynInput1_ = nullptr;
    QLineEdit* dynInput2_ = nullptr;

    // OpenGL Shaders & Buffers
    std::unique_ptr<QOpenGLShaderProgram> solidShader_;
    std::unique_ptr<QOpenGLShaderProgram> lineShader_;
    std::unique_ptr<QOpenGLShaderProgram> hudShader_;
    struct GpuMeshEntry {
        GLuint solidVbo = 0, solidEbo = 0, sharpEdgeVbo = 0, allEdgeVbo = 0;
        GLuint scalarVbo = 0;
        std::uint64_t scalarRevisionId = 0;
        std::vector<std::uint8_t> scalarValidMask;
        GLsizei sharpVertCount = 0, allVertCount = 0;
        std::unordered_map<int, std::pair<GLint, GLsizei>> edgeSliceByIdx;
        std::uint64_t lastFrame = 0;
        std::size_t bytes = 0;
        std::list<std::uint64_t>::iterator lru;
    };
    std::unordered_map<std::uint64_t, GpuMeshEntry> gpuMeshCache_;
    std::list<std::uint64_t> gpuLru_;
    std::uint64_t gpuFrame_ = 0;
    std::size_t gpuBytes_ = 0;
    GpuMeshEntry& gpuEntry(std::uint64_t revision);
    void trimGpuCache();
    void deleteGpuEntry(const GpuMeshEntry& entry);
    void releaseGlResources();
    QMetaObject::Connection contextDestruction_;
    QImage hudBuffer_;
    std::uint64_t hudRevision_ = 0;
    std::optional<std::uint64_t> uploadedHudSignature_;
    int hudTexW_ = 0, hudTexH_ = 0;
    unsigned int vao_ = 0;
    unsigned int vbo_ = 0;
    unsigned int ebo_ = 0;
    unsigned int screenQuadVbo_ = 0;
    unsigned int hudTex_ = 0;
    bool glReady_ = false;
    QSize captureSize_;
    bool transparentCapture_ = false;

    bool hudToolbarVisible_ = true;
    bool cursorBadgeEnabled_ = true;
    bool datumDisplayVisible_ = true;
    bool sketchDisplayVisible_ = true;
    QString cursorPrompt_;
    QString cursorHoverSummary_;
    HeadsUpViewToolbar* hudToolbar_ = nullptr;
    SelectionChip* selectionChip_ = nullptr;
    InContextBanner* contextBanner_ = nullptr;
    QTimer cursorBadgeTimer_;
    bool cursorBadgeReady_ = false;
    bool capturingImage_ = false;
    std::optional<QPoint> cubeHoverPos_;
    std::map<int, QRectF> sketchDimensionRects_;
};

} // namespace ugnx::ui

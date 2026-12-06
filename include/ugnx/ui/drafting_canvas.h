#pragma once

#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/ui/horizon_theme.h"
#include <QEvent>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPaintEvent>
#include <QPointF>
#include <QResizeEvent>
#include <QString>
#include <QWheelEvent>
#include <QWidget>
#include <optional>

class QTimer;

namespace ugnx::ui {

enum class DraftingInteractiveMode {
    SelectAndMoveView,
    PlaceBaseView,
    PlaceProjectedView,
    PlaceSectionViewAA,
    PlaceDetailView,
    AddSmartDimension,
    AddDiameterDimension,
    AddRadiusDimension,
    AddGdtFrame,
    AddSurfaceRoughness,
    AddLeaderNote,
    AddBalloon,
    AddSymmetryCenterline,
    AddBoltCircleCenterline,
    PlaceHalfSectionView,
    PlaceBreakOutSectionView,
    PlaceBrokenView,
    AddAngularDimension,
    AddChamferDimension,
    AddOrdinateDimension,
    AddHoleThreadCallout,
    AddDatumTriangle,
    AddWeldSymbol,
};

// Dedicated Interactive 2D Paper-Space Engineering Drawing Workbench Canvas
class DraftingCanvas : public QWidget {
    Q_OBJECT
public:
    explicit DraftingCanvas(QWidget* parent = nullptr);

    void setSheet(DrawingSheet* sheet);
    [[nodiscard]] DrawingSheet* sheet() const noexcept { return sheet_; }
    void setSourceDocuments(PartDocument* part, AssemblyDocument* assy = nullptr);
    void setThemeMode(ThemeMode mode);

    void setInteractiveMode(DraftingInteractiveMode mode);
    [[nodiscard]] DraftingInteractiveMode interactiveMode() const noexcept { return mode_; }
    void setPendingBaseOrientation(StandardViewOrientation orient, double scale = 1.0);

    void zoomToFitSheet();
    void openTitleBlockEditorDialog();
    bool deleteSelectedAnnotationOrView();
    void renderSheetToPainter(QPainter& painter, const QRectF& targetPaperRectPx, bool forExport = false) const;

    // ---- V4.1 drafting contract (implemented by WP3) ----
    void zoomToActualSize();                                   // 100% = 3.78 px/mm (96 dpi), keep cursor/center anchored
    void zoomBy(double factor, const QPointF& anchorWidgetPx); // clamp 10% .. 800%
    [[nodiscard]] int zoomPercent() const;                     // round(pxPerMm_/3.78*100)
    void setOrthoAlignLock(bool on);  [[nodiscard]] bool orthoAlignLock() const noexcept;
    void setGridSnap(bool on);        [[nodiscard]] bool gridSnap() const noexcept;
    [[nodiscard]] QString currentPrompt() const;               // last step prompt shown in the top cue pill

signals:
    void sheetModified();
    void statusMessage(const QString& msg);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void leaveEvent(QEvent* event) override;

private:
    class DraftingNavPanel;
    class DraftingActionBar;
    bool event(QEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;
    void resetInteraction();
    QString initialToolPrompt() const;
    void refreshNavigation();
    void positionActionBar();
    void updateViewHover(int index);
    void drawStepCue(QPainter& painter);
    void exitTool();
    Vec2 snapToGrid(Vec2 point) const;
    QRectF viewRectPx(const DraftingView& view) const;
    void postPrompt(const QString& msg);                       // stores lastPrompt_ + emit statusMessage(msg)
    Vec2 widgetToPaperMm(const QPointF& widgetPt) const;
    QPointF paperMmToWidget(const Vec2& paperMm) const;
    int hitTestView(const Vec2& paperMm) const;
    void selectAt(Vec2 paperMm);
    bool editSelectedAnnotation();
    bool showSelectionMenu(Vec2 paperMm, const QPoint& screenPoint);
    ErrorCode projectView(DraftingView& view, const DraftingView* parent = nullptr);

    struct SnapLineHit {
        SafeTag viewId = kNullTag;
        Vec2 p1SheetMm;
        Vec2 p2SheetMm;
        bool isArcOrCircle = false;
        Vec2 centerSheetMm;
        double trueModelLengthOrDia = 0.0;
        bool straightEdge = false;
        Vec2 pickedSheetMm;
        std::optional<std::pair<Vec2, Vec2>> fullEdgeSheetMm;
    };
    std::optional<SnapLineHit> snapViewGeometry(const Vec2& paperMm, double snapTolPaperMm = 4.0) const;

    DrawingSheet* sheet_ = nullptr;
    PartDocument* partDoc_ = nullptr;
    AssemblyDocument* assyDoc_ = nullptr;
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    DraftingInteractiveMode mode_ = DraftingInteractiveMode::SelectAndMoveView;

    StandardViewOrientation pendingOrient_ = StandardViewOrientation::Front;
    double pendingScale_ = 1.0;

    // Paper viewport pan & zoom (px per paper mm)
    bool orthoAlignLock_ = true;
    bool gridSnap_ = false;
    QString lastPrompt_;
    DraftingNavPanel* navPanel_ = nullptr;
    DraftingActionBar* actionBar_ = nullptr;
    QTimer* wheelIdleTimer_ = nullptr;
    QRectF cueExitRect_;
    int hoveredViewIndex_ = -1;
    bool showHoverHint_ = false;
    double pxPerMm_ = 2.6;
    QPointF paperOriginPx_{60.0, 40.0};
    std::optional<QPoint> lastMousePos_;
    bool panningPaper_ = false;
    int draggingViewIndex_ = -1;
    int selectedDimensionIndex_ = -1;
    int selectedSymbolIndex_ = -1;
    int selectedViewIndex_ = -1;
    bool draggingDim_ = false;
    bool draggingSym_ = false;
    std::optional<Vec2> ordinateOriginSheetMm_;
    Vec2 dragOffsetMm_{0.0, 0.0};
    Vec2 currentCursorPaperMm_{150.0, 140.0};
    std::optional<SnapLineHit> hoverGeometry_;
    std::optional<SnapLineHit> firstDimAnchor_;
    std::vector<Vec2> pendingCutLinePtsSheetMm_;
    SafeTag pendingParentViewId_ = kNullTag;
    std::vector<Vec2> pendingBoltHoleCentersLocalMm_;
};

} // namespace ugnx::ui

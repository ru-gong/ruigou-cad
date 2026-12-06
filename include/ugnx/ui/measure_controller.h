#pragma once

#include "ugnx/ui/block_ui_panel.h"
#include "ugnx/ui/measure_widgets.h"
#include "ugnx/ui/viewport_3d.h"
#include <QPointer>

namespace ugnx::ui {

class MainWindow;

class MeasureController final : public QObject {
    Q_OBJECT
public:
    MeasureController(MainWindow* window, BlockUiDialogPanel* panel, Viewport3D* viewport);
    void prepare();
    void begin(const std::vector<TopoRef>& preSelection);
    void end();
    void switchMode(MeasureMode mode);
    void updateMeasure(bool configure = true);
    void apply();
    void resetMode();
    void pinCurrentMeasurement();
    void openSaveExpressionPopup();
    void setThemeMode(ThemeMode theme);
    [[nodiscard]] const MeasurementOverlay3D& currentOverlay() const noexcept { return overlay_; }
    [[nodiscard]] MeasureMode mode() const noexcept { return mode_; }

private:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void buildPanel();
    void configureInputs();
    void syncPicking();
    void selectVisibleBodies();
    void clearInputs(bool allModes);
    void copyResults();
    void updatePinLinks(int count);
    QString primaryKey() const;
    QStringList requiredVectors() const;
    std::optional<ResolvedEntityInput> resolve(const TopoRef& ref) const;
    std::vector<ResolvedEntityInput> entities(const QString& key) const;
    ResolvedVector3D evaluateVector(const QString& key);
    void measureDistance();
    void measureAngle();
    void measureBody();
    void measureFace();
    void measureCurve();
    void measurePoint();
    void table(const QString& key, const QList<QStringList>& rows);
    void readout(const QString& title, double value, const QString& unit, int digits,
                 const QString& secondary, Vec3 anchor, const QString& prefix, ExpressionUnit exprUnit,
                 double canonical, bool approximate = false);

    MainWindow* window_;
    BlockUiDialogPanel* panel_;
    Viewport3D* viewport_;
    MeasureModeSelector* selector_ = nullptr;
    MeasureMode mode_ = MeasureMode::Distance;
    ThemeMode theme_ = ThemeMode::HorizonLight;
    SelectionFilterKind savedFilter_{};
    FaceSelectionRule savedFaceRule_{};
    EdgeChainIntent savedChain_{};
    PointSnapMode savedSnap_{};
    bool active_ = false;
    bool updating_ = false;
    quint64 generation_ = 0;
    QMap<QString, SelectionCollectorWidget*> collectors_;
    QMap<QString, SelectionFilterKind> filters_;
    QMap<QString, DataTableBox*> tables_;
    QMap<QString, bool> rowVisibility_;
    QMap<QString, QStringList> groups_;
    QMap<QString, QList<QPushButton*>> actions_;
    QMap<QString, QPushButton*> links_;
    QMap<QString, ResolvedVector3D> vectors_;
    QPointer<SaveExpressionPopup> popup_;
    MeasurementOverlay3D overlay_;
    QList<MeasureQuantity> quantities_;
    QStringList tsv_;
};

} // namespace ugnx::ui

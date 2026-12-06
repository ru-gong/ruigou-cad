#pragma once

#include "ugnx/core/expression.h"
#include "ugnx/ui/horizon_theme.h"
#include <QFrame>
#include <QStringList>
#include <array>

class QButtonGroup;
class QComboBox;
class QLabel;
class QPushButton;
class QTimer;
class QToolButton;
class QVariantAnimation;

namespace ugnx::ui {

class BlockUiDialogPanel;
class ElidedLabel;
class ExpressionSpinEdit;
class SelectionCollectorWidget;

enum class MeasureMode { Distance = 0, Angle, Body, Face, Curve, Point };

class MeasureModeSelector : public QWidget {
    Q_OBJECT
public:
    explicit MeasureModeSelector(QWidget* parent = nullptr);
    void setMode(MeasureMode mode);
    [[nodiscard]] MeasureMode mode() const { return mode_; }
    void setThemeMode(ThemeMode theme);
signals:
    void modeChanged(MeasureMode mode);
protected:
    void paintEvent(QPaintEvent*) override;
    bool eventFilter(QObject* watched, QEvent* event) override;
private:
    QButtonGroup* buttons_;
    QVariantAnimation* slide_;
    ThemeMode theme_ = ThemeMode::HorizonLight;
    MeasureMode mode_ = MeasureMode::Distance;
    qreal position_ = 0;
};

enum class VectorMethod { Inferred = 0, TwoPoints, PointAndFace, FaceNormal, EdgeOrAxis, CoordAxis, Components };
enum class VcCsys { WCS = 0, ABS };
enum class PointFaceSubMode { FaceNormalAtPoint = 0, PointToFacePerp };

struct VectorResult {
    bool valid = false;
    Vec3 dir{0,0,1};
    Vec3 base{0,0,0};
    bool reversed = false;
    VectorMethod method = VectorMethod::Inferred;
    QString inferredAsZh;
    QString errorZh;
};

class VectorConstructorWidget : public QFrame {
    Q_OBJECT
public:
    VectorConstructorWidget(BlockUiDialogPanel* host, const QString& key, const QString& title, int ownerColorIndex);
    ~VectorConstructorWidget() override;
    void setMethod(VectorMethod method);
    [[nodiscard]] VectorMethod method() const { return result_.method; }
    void setResult(const VectorResult& result);
    [[nodiscard]] const VectorResult& result() const { return result_; }
    void setReversed(bool on);
    void toggleReversed();
    void setExpanded(bool on);
    [[nodiscard]] bool isExpanded() const { return expanded_; }
    void setCsys(VcCsys csys);
    [[nodiscard]] VcCsys csys() const { return csys_; }
    [[nodiscard]] int coordAxisIndex() const;
    [[nodiscard]] PointFaceSubMode pointFaceSubMode() const;
    [[nodiscard]] QStringList subCollectorKeys() const;
    [[nodiscard]] Vec3 componentsIJK() const;
    void setDefaultMethodSettingsKey(const QString& key);
    void setThemeMode(ThemeMode theme);
signals:
    void methodChanged(const QString& key, VectorMethod method);
    void inputsChanged(const QString& key);
    void reversedChanged(const QString& key, bool reversed);
    void expandRequested(const QString& key);
protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
private:
    friend class BlockUiDialogPanel;
    void showEditor(bool expanded);
    void updateVisibility();
    void updateResultDisplay();
    void activateInput();
    void updateAxisLabels();
    BlockUiDialogPanel* host_;
    QString key_, title_, settingsKey_;
    int ownerColorIndex_;
    ThemeMode theme_ = ThemeMode::HorizonLight;
    VectorResult result_;
    VcCsys csys_ = VcCsys::WCS;
    bool expanded_ = false;
    QWidget *editor_, *summary_, *csysStrip_;
    QFrame* summaryStripe_;
    QLabel *methodIcon_, *description_, *readout_, *reversedBadge_, *status_;
    ElidedLabel* summaryText_;
    QToolButton *reverse_, *summaryReverse_, *edit_;
    QButtonGroup *methods_, *axes_, *systems_, *subModes_;
    std::array<QWidget*, 7> pages_{};
    std::array<QList<SelectionCollectorWidget*>, 7> collectors_;
    std::array<ExpressionSpinEdit*, 3> components_{};
    QTimer *advanceTimer_, *flashTimer_;
};

class MeasureReadoutCard : public QFrame {
    Q_OBJECT
public:
    explicit MeasureReadoutCard(QWidget* parent = nullptr);
    void setThemeMode(ThemeMode theme);
    void setTitle(const QString& title);
    void setSlotAccentIndex(int index);
    void setValueText(const QString& numberPart, const QString& unitPart, bool approximate = false);
    void setEmptyState(const QString& hintText);
    void setSecondaryText(const QString& subText, bool isErrorOrWarning = false);
    void setStatusBadge(const QString& badgeText);
    void flashExactTransition();
signals:
    void copiedToClipboard(const QString& text);
protected:
    void paintEvent(QPaintEvent*) override;
    void resizeEvent(QResizeEvent*) override;
    void mouseDoubleClickEvent(QMouseEvent*) override;
private:
    void updateLayout();
    ThemeMode theme_ = ThemeMode::HorizonLight;
    QString title_, number_, unit_, secondary_, emptyHint_, badge_, fadingBadge_;
    bool fadingApproximate_ = false;
    bool approximate_ = false, warning_ = false, wrapUnit_ = false;
    int slotIndex_ = 0, valueSize_ = 18;
    QVariantAnimation* flash_;
};

// The popup validates names and returns canonical constants in one request.
// The document controller owns the undo mark and writes the batch.
struct MeasureQuantity {
    QString label;
    QString namePrefix;
    QString displayValue;  // Formatted value including its display unit.
    double canonicalValue = 0;
    ExpressionUnit unit = ExpressionUnit::Unitless;
};

class SaveExpressionPopup : public QFrame {
    Q_OBJECT
public:
    explicit SaveExpressionPopup(QWidget* parent = nullptr);
    void setQuantities(const ExpressionTable& exprs, const QList<MeasureQuantity>& quantities);
    void setPoint(const ExpressionTable& exprs, const Vec3& point, const QString& namePrefix = QStringLiteral("m_p"));
    void showBelow(QWidget* anchor);
    void setThemeMode(ThemeMode theme);
signals:
    void saveRequested(const std::vector<ExpressionEntry>& constants);
protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
private:
    void configure(const ExpressionTable& exprs, const QList<MeasureQuantity>& quantities, bool pointMode);
    void chooseQuantity();
    bool validate();
    void commit();
    const ExpressionTable* exprs_ = nullptr;
    QList<MeasureQuantity> quantities_;
    bool pointMode_ = false;
    std::array<ExpressionSpinEdit*, 3> names_{};
    std::array<QLabel*, 3> values_{};
    QWidget* quantityRow_;
    QComboBox* quantity_;
    QLabel* error_;
    QPushButton* save_;
};

} // namespace ugnx::ui

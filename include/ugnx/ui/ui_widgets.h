#pragma once
#include "ugnx/core/expression.h"
#include "ugnx/ui/horizon_theme.h"
#include <QAbstractItemModel>
#include <QContextMenuEvent>
#include <QEvent>
#include <QFrame>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QList>
#include <QModelIndex>
#include <QMouseEvent>
#include <QPaintEvent>
#include <QPainter>
#include <QPointer>
#include <QResizeEvent>
#include <QSet>
#include <QStringList>
#include <QStyleOptionViewItem>
#include <QStyledItemDelegate>
#include <QTabWidget>
#include <QTableWidget>
#include <QWheelEvent>
#include <QWidget>
#include <optional>

namespace ugnx::ui {

// QLabel that elides to its width and shows the full text as tooltip when elided.
class ElidedLabel : public QLabel {
    Q_OBJECT
public:
    explicit ElidedLabel(const QString& text = {}, QWidget* parent = nullptr, Qt::TextElideMode mode = Qt::ElideRight);
    void setFullText(const QString& text);
    [[nodiscard]] QString fullText() const { return full_; }
    [[nodiscard]] QSize minimumSizeHint() const override;
    [[nodiscard]] QSize sizeHint() const override;
protected:
    void resizeEvent(QResizeEvent* event) override;
    void changeEvent(QEvent* event) override;
private:
    void refresh();
    QString full_;
    Qt::TextElideMode mode_ = Qt::ElideRight;
};

// Renders "Ctrl+K" as [Ctrl][K], "MB2" as a mouse glyph keycap.
class KeycapLabel : public QWidget {
    Q_OBJECT
public:
    explicit KeycapLabel(const QString& keys, QWidget* parent = nullptr);
    void setKeys(const QString& keys);
    [[nodiscard]] QString keys() const;
    void setThemeMode(ThemeMode mode);
    [[nodiscard]] QSize sizeHint() const override;
protected:
    void paintEvent(QPaintEvent* event) override;
private:
    QStringList parts_;
    ThemeMode mode_ = ThemeMode::HorizonLight;
};

struct StepCueState {
    int stepIndex = 0;       // 1-based; 0 = hidden
    int stepCount = 0;
    QString instruction;     // "选择 目标平面或圆柱面"
    QString nextHint;        // "单选后自动进入下一步"
    bool optional = false;
    bool ready = false;      // all required collectors satisfied
};

class StepCueBanner : public QFrame {
    Q_OBJECT
public:
    explicit StepCueBanner(QWidget* parent = nullptr);
    void setState(const StepCueState& state);
    [[nodiscard]] const StepCueState& state() const noexcept { return state_; }
    void setThemeMode(ThemeMode mode);
protected:
    void paintEvent(QPaintEvent* event) override;
private:
    StepCueState state_;
    ThemeMode mode_ = ThemeMode::HorizonLight;
};

// Numeric/expression field: wheel (focused) / Up-Down / PgUp-PgDn stepping, scrub, live "= value unit" preview.
class ExpressionSpinEdit : public QLineEdit {
    Q_OBJECT
public:
    enum class Mode { Auto, Numeric, Integer, Text };
    explicit ExpressionSpinEdit(QWidget* parent = nullptr);
    void setMode(Mode mode);
    [[nodiscard]] Mode effectiveMode() const;
    void setUnitSuffix(const QString& unit);
    [[nodiscard]] QString unitSuffix() const { return unit_; }
    void setStepSizes(double base, double coarseMultiplier = 10.0, double fineMultiplier = 0.1);
    [[nodiscard]] double baseStep() const noexcept { return baseStep_; }
    void setRange(double minimum, double maximum);
    void setExpressionContext(const ExpressionTable* exprs); // nullptr => pure arithmetic
    [[nodiscard]] std::optional<double> evaluatedValue() const;
    [[nodiscard]] bool isPlainNumber() const;
    bool stepBy(int steps, Qt::KeyboardModifiers modifiers = Qt::NoModifier); // false if not steppable
    void setQuickValues(const QList<double>& values);
    [[nodiscard]] QList<double> quickValues() const { return quickValues_; }
signals:
    void valueStepped(double newValue);
    void evaluationChanged(bool valid, double value, const QString& previewText);
protected:
    void keyPressEvent(QKeyEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    void contextMenuEvent(QContextMenuEvent* event) override;
private:
    friend class BlockUiDialogPanel;
    void refreshEvaluation();
    void updatePreviewMargin();
    void normalizeNumber();
    void resizeEvent(QResizeEvent* event) override;
    int wheelDelta_ = 0;
    QString preview_;
    QString autoDefault_;
    Mode mode_ = Mode::Auto;
    QString unit_;
    double baseStep_ = 1.0, coarse_ = 10.0, fine_ = 0.1;
    double min_ = -1e12, max_ = 1e12;
    const ExpressionTable* exprs_ = nullptr;
    QList<double> quickValues_;
};

// Drag horizontally on a field label to scrub its buddy value (4 px per step).
class ScrubLabel : public QLabel {
    Q_OBJECT
public:
    ScrubLabel(const QString& text, ExpressionSpinEdit* buddy, QWidget* parent = nullptr);
protected:
    bool event(QEvent* event) override;
    void hideEvent(QHideEvent* event) override;
    void changeEvent(QEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
private:
    void cancelScrub();
    void resizeEvent(QResizeEvent* event) override;
    QString fullText_;
    QPointer<ExpressionSpinEdit> buddy_;
    int pressX_ = 0, accumulated_ = 0;
    bool scrubbing_ = false;
    bool dragged_ = false;
};

class DataTableBox : public QTableWidget {
    Q_OBJECT
public:
    explicit DataTableBox(QWidget* parent = nullptr);
    void setColumns(const QStringList& headers, const QList<Qt::Alignment>& alignments = {});
    void setRows(const QList<QStringList>& rows);
    void setColumnRatios(const QList<int>& ratios);
    void setEmphasisRow(int row, bool on);
    void setThemeMode(ThemeMode mode);
    [[nodiscard]] QSize sizeHint() const override;   // fits up to 10 rows
    [[nodiscard]] QSize minimumSizeHint() const override;
private:
    void updateColumnLayout();
    void resizeRatioColumns();
    void resizeEvent(QResizeEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    QList<Qt::Alignment> alignments_;
    QList<int> columnRatios_;
    QSet<int> emphasisRows_;
    QColor accentColor_;
};

// West-side resource tabs: icon on top, CJK characters stacked top-to-bottom (never rotated).
class ResourceTabWidget : public QTabWidget {
    Q_OBJECT
public:
    explicit ResourceTabWidget(QWidget* parent = nullptr);
    void setThemeMode(ThemeMode mode);
};

class NavigatorItemDelegate : public QStyledItemDelegate {
    Q_OBJECT
public:
    enum Role {
        StatusRole = Qt::UserRole + 40,   // int(Status)
        RollbackMarkerRole,               // bool: draw rollback bar under this row
        VisibilityToggleRole,             // bool: column shows clickable eye
        CountBadgeRole,                   // int: folder count badge (-1 = none)
    };
    enum class Status { None, Ok, RolledBack, Suppressed, Error, Visible, Hidden, Sheet, Curve, Warning, WorkPart, Fixed };
    explicit NavigatorItemDelegate(QObject* parent = nullptr);
    void setThemeMode(ThemeMode mode);
    void paint(QPainter* painter, const QStyleOptionViewItem& option, const QModelIndex& index) const override;
    [[nodiscard]] QSize sizeHint(const QStyleOptionViewItem& option, const QModelIndex& index) const override;
    bool editorEvent(QEvent* event, QAbstractItemModel* model, const QStyleOptionViewItem& option,
                     const QModelIndex& index) override;
signals:
    void visibilityToggleClicked(const QModelIndex& index);
private:
    ThemeMode mode_ = ThemeMode::HorizonLight;
};

} // namespace ugnx::ui

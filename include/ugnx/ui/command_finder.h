#pragma once
#include "ugnx/ui/command_registry.h"
#include <QEvent>
#include <QFrame>
#include <QKeyEvent>
#include <QLineEdit>
#include <QList>
#include <QMouseEvent>
#include <QPaintEvent>
#include <QPair>
#include <QPointer>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>
#include <vector>

namespace ugnx::ui {

struct CommandMatch {
    const CommandDef* cmd = nullptr;
    int score = 0;
    QString matchedOn;                       // "名称" / "拼音" / "英文" / "ID" / "快捷键" / "关键词"
    QList<QPair<int, int>> titleHighlights;  // [start, length) ranges in titleZh
    bool availableInWorkbench = true;
};

class CommandSearchEngine {
public:
    static QString pinyinInitials(const QString& text);   // "拉伸" -> "ls"; ASCII passthrough (lowercase)
    static std::vector<CommandMatch> query(const QString& text, AppWorkbench current, int limit = 12);
    static QString modulePath(const CommandDef& cmd, UiLanguage lang); // "建模 › 主页 › 设计特征"
    static AppWorkbench preferredWorkbench(const CommandDef& cmd, AppWorkbench current);
};

class CommandFinderPopup : public QFrame {
    Q_OBJECT
public:
    CommandFinderPopup(QLineEdit* anchorEdit, QWidget* overlayParent);
    void setWorkbench(AppWorkbench wb);
    void setThemeMode(ThemeMode mode);
    void noteCommandUsed(const QString& commandId);       // persisted MRU (QSettings "finder/recent")
    [[nodiscard]] int resultCount() const;
    [[nodiscard]] QString currentCommandId() const;
    void refreshResults();                                 // re-run query from anchor text
signals:
    void commandChosen(const QString& commandId);
    void revealRequested(const QString& commandId);
protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
private:
    void wheelEvent(QWheelEvent* event) override;
    void positionAtAnchor();
    void selectRow(int row);
    int rowAt(QPoint position) const;
    int visibleRows() const;
    void dismiss();
    void activateSelection(bool reveal);

    QPointer<QLineEdit> anchor_;
    QTimer debounce_;
    AppWorkbench workbench_ = AppWorkbench::Modeling;
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    std::vector<CommandMatch> matches_;
    QString resultText_;
    int selected_ = -1;
    int firstRow_ = 0;
};

class ShortcutCheatSheet : public QWidget {
    Q_OBJECT
public:
    explicit ShortcutCheatSheet(QWidget* overlayParent);  // covers parent with scrim, centered card
    void setThemeMode(ThemeMode mode);
    void showOverlay(AppWorkbench wb);
    void hideOverlay();
signals:
    void commandChosen(const QString& commandId);
protected:
    void paintEvent(QPaintEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override; // follow parent resize
private:
    void positionCard();
    void populateCommands(AppWorkbench wb);
    void filterRows(const QString& text);
    void addRow(int column, const QString& key, const QString& description, const QString& id = {});

    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    QFrame* card_;
    QLineEdit* filter_;
    QVBoxLayout* columns_[4]{};
    QPointer<QWidget> previousFocus_;
};

} // namespace ugnx::ui

#pragma once

#include "ugnx/ui/horizon_theme.h"
#include "ugnx/ui/vector_icons.h"
#include <QFrame>
#include <vector>

class QAction;
class QHBoxLayout;
class QMenu;
class QPushButton;
class QToolButton;

namespace ugnx::ui {

class Viewport3D;
enum class RenderStyleMode;

class HeadsUpViewToolbar : public QFrame {
    Q_OBJECT
public:
    explicit HeadsUpViewToolbar(Viewport3D* host);
    void syncState();
    void setThemeMode(ThemeMode mode);
    void reposition(int narrowY = 40);

signals:
    void commandRequested(const QString& commandId);

protected:
    void paintEvent(QPaintEvent*) override;

private:
    QToolButton* addButton(const QString& id, CadIconId icon, const QString& tooltip);
    QAction* addCommand(QMenu* menu, const QString& id);
    void addSeparator();
    Viewport3D* host_;
    QHBoxLayout* row_;
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    QToolButton *finish_, *ortho_, *style_, *section_, *datums_, *sketches_, *wcs_, *overflow_;
    std::vector<std::pair<RenderStyleMode, QAction*>> styles_;
    std::vector<std::pair<QToolButton*, QAction*>> overflowActions_;
    std::vector<QFrame*> separators_;
    int narrowY_ = 40;
};

class SelectionChip : public QFrame {
    Q_OBJECT
public:
    explicit SelectionChip(Viewport3D* host);
    void setSummary(const QString& text, int slot1Count, int slot2Count);
    void setThemeMode(ThemeMode mode);
    void reposition();

signals:
    void clearClicked();

protected:
    void paintEvent(QPaintEvent*) override;

private:
    QString summary_;
    int slot1_ = 0, slot2_ = 0;
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    QToolButton* clear_;
};

class InContextBanner : public QFrame {
    Q_OBJECT
public:
    explicit InContextBanner(Viewport3D* host);
    void setComponentName(const QString& name);
    void setSeeThruChecked(bool checked);
    [[nodiscard]] bool isSeeThruChecked() const noexcept;
    void setThemeMode(ThemeMode mode);
    void reposition(int y, int availableWidth);

signals:
    void returnClicked();
    void seeThruToggled(bool checked);

protected:
    void paintEvent(QPaintEvent*) override;

private:
    QString text_;
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    QPushButton* return_;
    QPushButton* seeThru_ = nullptr;
};

} // namespace ugnx::ui

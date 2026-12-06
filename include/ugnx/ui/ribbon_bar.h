#pragma once
#include "ugnx/ui/command_registry.h"
#include <QResizeEvent>
#include <QTabWidget>
#include <QToolButton>

namespace ugnx::ui {

class RibbonBar : public QTabWidget {
    Q_OBJECT
public:
    explicit RibbonBar(QWidget* parent = nullptr);        // objectName MUST be "UgRibbonTabs"
    void rebuild(AppWorkbench wb, UiLanguage lang, ThemeMode mode);
    bool revealCommand(const QString& commandId, bool flash = true);
    [[nodiscard]] QToolButton* buttonForCommand(const QString& commandId) const;
    [[nodiscard]] int elidedButtonCount() const;           // QA: visible buttons narrower than their sizeHint
    [[nodiscard]] int collapsedGroupCount() const;         // groups currently folded into dropdowns (current page)
    void setThemeMode(ThemeMode mode);
signals:
    void commandTriggered(const QString& commandId);
protected:
    void resizeEvent(QResizeEvent* event) override;
private:
    ThemeMode themeMode_ = ThemeMode::HorizonLight;
};

} // namespace ugnx::ui

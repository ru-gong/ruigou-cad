#pragma once
#include "ugnx/ui/horizon_theme.h"
#include <QDialog>

namespace ugnx::ui {
class AboutDialog : public QDialog {
public:
    explicit AboutDialog(ThemeMode mode, QWidget* parent = nullptr);
};
void showTextReportDialog(QWidget* parent, const QString& title, const QString& text);
}

#pragma once

#include <QColor>
#include <QPalette>
#include <QString>

class QApplication;

namespace ugnx::ui {

enum class ThemeMode {
    HorizonLight, // Authentic Siemens NX Horizon Light Gray-Blue Industrial UI
    HorizonDark,  // Siemens NX Dark Engineering Studio UI
};

enum class UiLanguage {
    ZhCN, // 西门子 UG/NX 官方简体中文术语
    EnUS, // Siemens NX English terminology
};

struct ThemeTokens {
    QColor windowBg;
    QColor ribbonBg;
    QColor ribbonGroupBorder;
    QColor panelBg;
    QColor cardBg;
    QColor inputBg;
    QColor borderSubtle;
    QColor textPrimary;
    QColor textSecondary;
    QColor accentPrimary;       // Siemens Teal-Blue #006487
    QColor accentHover;
    QColor collectorActiveBg;   // NX Selection Intent Orange tint
    QColor collectorActiveBorder; // #E87400
    QColor viewportTopGrad;
    QColor viewportBottomGrad;
    QColor successGreen;
    QColor warningAmber;
    QColor errorRed;
};

class HorizonTheme {
public:
    static ThemeTokens tokens(ThemeMode mode);
    static QString buildStyleSheet(ThemeMode mode);
    static void applyToApplication(QApplication& app, ThemeMode mode);
};

} // namespace ugnx::ui

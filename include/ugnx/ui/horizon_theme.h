#pragma once

#include <QColor>
#include <QPalette>
#include <QString>

class QApplication;

namespace ugnx::ui {

enum class ThemeMode {
    HorizonLight, // Warm white and graphite
    HorizonDark,  // Warm charcoal and champagne
};

enum class UiLanguage {
    ZhCN, // 简体中文工程术语
    EnUS, // English engineering terminology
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
    QColor accentPrimary;       // Primary accent (graphite / champagne)
    QColor accentHover;
    QColor collectorActiveBg;   // Selection slot background
    QColor collectorActiveBorder; // Selection slot border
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

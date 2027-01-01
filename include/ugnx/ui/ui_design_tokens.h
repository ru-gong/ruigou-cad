#pragma once
// RuiGou CAD 4.2 — Minimalist Champagne Design System tokens.
// Header-only. Owned by WP0/coordinator. WP1..WP5 must not edit this file.
#include "ugnx/ui/horizon_theme.h"

#include <QColor>
#include <QFont>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QRectF>
#include <QString>
#include <QStringList>
#include <algorithm>

namespace ugnx::ui::ds {

namespace space {
inline constexpr int xxs = 2, xs = 4, sm = 6, md = 8, lg = 12, xl = 16, xxl = 24, xxxl = 32;
}
namespace radius {
inline constexpr int sm = 3, md = 6, lg = 10;
}
namespace size {
inline constexpr int controlH = 26;
inline constexpr int compactH = 22;
inline constexpr int dialogHeaderH = 34;
inline constexpr int tabH = 30;
inline constexpr int statusH = 24;
inline constexpr int selectionBarH = 30;
inline constexpr int ribbonH = 116;
inline constexpr int ribbonLargeIcon = 28;
inline constexpr int ribbonLargeMinW = 52;
inline constexpr int ribbonLargeMaxW = 78;
inline constexpr int ribbonSmallIcon = 16;
inline constexpr int ribbonSmallH = 21;
inline constexpr int ribbonSmallMaxW = 150;
inline constexpr int hudBarH = 34;
inline constexpr int hudBtn = 28;
inline constexpr int hudIcon = 18;
inline constexpr int keycapH = 18;
}
namespace type {
inline constexpr qreal caption = 8.0, body = 9.0, bodyLarge = 9.5, subtitle = 10.0, title = 12.0, display = 20.0;
}
namespace motion {
inline constexpr int hoverMs = 120, popupMs = 160, flashMs = 900, badgeDelayMs = 300;
}

enum class Tone { Neutral, Accent, Success, Warning, Error, Info, Slot1, Slot2 };

struct UiPalette {
    bool dark = false;
    QColor window, chrome, ribbon, ribbonTabBar, panel, card, input, inputDisabled;
    QColor borderSubtle, borderStrong, divider;
    QColor textPrimary, textSecondary, textTertiary, textDisabled, textOnAccent;
    QColor accent, accentHover, accentPressed, accentSubtle, accentText, focusRing;
    QColor hover, pressed, checked;
    QColor slot1, slot1Bg, slot2, slot2Bg, preselect;
    QColor success, successBg, warning, warningBg, error, errorBg, info, infoBg;
    QColor hudBg, hudBorder, hudText, hudTextDim, hudShadow;
    QColor keycapBg, keycapBorder, keycapText;
    QColor viewportTop, viewportBottom, deskTop, deskBottom;
    QColor axisX, axisY, axisZ;

    [[nodiscard]] QColor tone(Tone t) const {
        switch (t) {
        case Tone::Accent:  return accentText;
        case Tone::Success: return success;
        case Tone::Warning: return warning;
        case Tone::Error:   return error;
        case Tone::Info:    return info;
        case Tone::Slot1:   return slot1;
        case Tone::Slot2:   return slot2;
        case Tone::Neutral: break;
        }
        return textSecondary;
    }
    [[nodiscard]] QColor toneBg(Tone t) const {
        switch (t) {
        case Tone::Accent:  return accentSubtle;
        case Tone::Success: return successBg;
        case Tone::Warning: return warningBg;
        case Tone::Error:   return errorBg;
        case Tone::Info:    return infoBg;
        case Tone::Slot1:   return slot1Bg;
        case Tone::Slot2:   return slot2Bg;
        case Tone::Neutral: break;
        }
        return hudBg;
    }
};

inline UiPalette palette(ThemeMode mode) {
    UiPalette p;
    const auto c = [](const char* hex) { return QColor(QString::fromLatin1(hex)); };
    if (mode == ThemeMode::HorizonDark) {
        p.dark = true;
        p.window = c("#1C1D1B"); p.chrome = c("#181917"); p.ribbon = c("#242523"); p.ribbonTabBar = c("#242523");
        p.panel = c("#242523"); p.card = c("#2A2C29"); p.input = c("#1A1B19"); p.inputDisabled = c("#222321");
        p.borderSubtle = c("#363834"); p.borderStrong = c("#4A4D47"); p.divider = c("#2E302C");
        p.textPrimary = c("#ECEDE9"); p.textSecondary = c("#B3B6B0"); p.textTertiary = c("#878A84");
        p.textDisabled = c("#5E615B"); p.textOnAccent = c("#1B1C1A");
        p.accent = c("#F2CF66"); p.accentHover = c("#F7DA85"); p.accentPressed = c("#E0B13A");
        p.accentSubtle = c("#37332A"); p.accentText = c("#F2CF66"); p.focusRing = c("#F2CF66");
        p.hover = c("#2F312D"); p.pressed = c("#383A35"); p.checked = c("#4A4128");
        p.slot1 = c("#F59E0B"); p.slot1Bg = c("#3A2A12"); p.slot2 = c("#4FB585"); p.slot2Bg = c("#1D3327");
        p.preselect = c("#F2CF66");
        p.success = c("#4FB585"); p.successBg = c("#1D3327"); p.warning = c("#E0A43A"); p.warningBg = c("#3A3019");
        p.error = c("#F08A7E"); p.errorBg = c("#3D2421"); p.info = c("#C9CCC5"); p.infoBg = c("#2C2E2A");
        p.hudBg = QColor(36, 37, 35, 235); p.hudBorder = QColor(255, 255, 255, 26);
        p.hudText = c("#ECEDE9"); p.hudTextDim = c("#A3A69F"); p.hudShadow = QColor(0, 0, 0, 90);
        p.keycapBg = c("#2A2C29"); p.keycapBorder = c("#4A4D47"); p.keycapText = c("#ECEDE9");
        p.viewportTop = c("#161715"); p.viewportBottom = c("#232422");
        p.deskTop = c("#1E1F1D"); p.deskBottom = c("#151614");
        p.axisX = c("#F26D6D"); p.axisY = c("#5CC58A");
    } else {
        p.dark = false;
        p.window = c("#FDFCF9"); p.chrome = c("#F9F8F4"); p.ribbon = c("#FFFFFF"); p.ribbonTabBar = c("#FFFFFF");
        p.panel = c("#FFFFFF"); p.card = c("#FFFFFF"); p.input = c("#FFFFFF"); p.inputDisabled = c("#F5F4EF");
        p.borderSubtle = c("#ECEAE3"); p.borderStrong = c("#D6D2C6"); p.divider = c("#F0EEE8");
        p.textPrimary = c("#1E201D"); p.textSecondary = c("#5F635E"); p.textTertiary = c("#91948E");
        p.textDisabled = c("#B8BAB4"); p.textOnAccent = c("#FFFFFF");
        p.accent = c("#2D302C"); p.accentHover = c("#3A3E39"); p.accentPressed = c("#1E201D");
        p.accentSubtle = c("#FBF4E0"); p.accentText = c("#8C6A0E"); p.focusRing = c("#D4A024");
        p.hover = c("#F5F4EF"); p.pressed = c("#ECEAE3"); p.checked = c("#F8EBC4");
        p.slot1 = c("#D97706"); p.slot1Bg = c("#FEF3E2"); p.slot2 = c("#2F855A"); p.slot2Bg = c("#EAF5EE");
        p.preselect = c("#E3B341");
        p.success = c("#2F855A"); p.successBg = c("#EAF5EE"); p.warning = c("#A16207"); p.warningBg = c("#FDF5E1");
        p.error = c("#C0392B"); p.errorBg = c("#FCEDEA"); p.info = c("#4A4E48"); p.infoBg = c("#F2F1EC");
        p.hudBg = QColor(255, 255, 255, 235); p.hudBorder = QColor(30, 32, 29, 30);
        p.hudText = c("#1E201D"); p.hudTextDim = c("#6B6F69"); p.hudShadow = QColor(30, 32, 29, 32);
        p.keycapBg = c("#FFFFFF"); p.keycapBorder = c("#DCD9D0"); p.keycapText = c("#3A3D38");
        p.viewportTop = c("#F4F2EB"); p.viewportBottom = c("#FDFCF9");
        p.deskTop = c("#EFEDE6"); p.deskBottom = c("#E4E1D8");
        p.axisX = c("#D93636"); p.axisY = c("#2E9A4F");
    }
    p.axisZ = p.warning; // Amber on the viewport triad and coordinate-system icons.
    return p;
}

inline QFont uiFont(qreal pointSize = type::body, int weight = QFont::Normal) {
    QFont f;
#ifdef Q_OS_MACOS
    f.setFamilies({QStringLiteral(".AppleSystemUIFont"), QStringLiteral("PingFang SC"),
                   QStringLiteral("Helvetica Neue"), QStringLiteral("sans-serif")});
#else
    f.setFamilies({QStringLiteral("Segoe UI"), QStringLiteral("Microsoft YaHei UI"),
                   QStringLiteral("PingFang SC"), QStringLiteral("sans-serif")});
#endif
    f.setPointSizeF(pointSize);
    f.setWeight(static_cast<QFont::Weight>(weight));
    f.setStyleStrategy(QFont::PreferAntialias);
    return f;
}

inline QFont numericFont(qreal pointSize = type::body, int weight = QFont::Normal) {
    QFont f = uiFont(pointSize, weight);
#if QT_VERSION >= QT_VERSION_CHECK(6, 7, 0)
    f.setFeature(QFont::Tag("tnum"), 1); // tabular digits (Qt >= 6.7)
#endif
    return f;
}

inline QString css(const QColor& col) {
    if (col.alpha() == 255) return col.name(QColor::HexRgb);
    return QStringLiteral("rgba(%1,%2,%3,%4)").arg(col.red()).arg(col.green()).arg(col.blue())
        .arg(col.alphaF(), 0, 'f', 3);
}

inline QColor mix(const QColor& a, const QColor& b, qreal t) {
    return QColor::fromRgbF(a.redF() + (b.redF() - a.redF()) * t, a.greenF() + (b.greenF() - a.greenF()) * t,
                            a.blueF() + (b.blueF() - a.blueF()) * t, a.alphaF() + (b.alphaF() - a.alphaF()) * t);
}

// Translucent HUD card with soft shadow (viewport / drafting overlays).
inline void drawHudPanel(QPainter& p, const QRectF& r, const UiPalette& pal, qreal rad = radius::md) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(Qt::NoPen);
    p.setBrush(pal.hudShadow);
    p.drawRoundedRect(r.translated(0.0, 1.5), rad, rad);
    p.setBrush(pal.hudBg);
    p.setPen(QPen(pal.hudBorder, 1.0));
    p.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), rad, rad);
    p.restore();
}

// Single-line, never-wrapping status pill. Returns its rect for hit-testing.
inline QRectF drawHudPill(QPainter& p, const QPointF& anchor, Qt::Alignment align, const QString& text,
                          const UiPalette& pal, Tone tone = Tone::Neutral, qreal maxWidth = 520.0) {
    p.save();
    const QFont f = uiFont(type::caption + 0.5, QFont::DemiBold);
    p.setFont(f);
    const QFontMetricsF fm(f);
    const qreal dot = (tone == Tone::Neutral) ? 0.0 : 12.0;
    const qreal h = 24.0;
    const QString shown = fm.elidedText(text, Qt::ElideRight, std::max<qreal>(24.0, maxWidth - 24.0 - dot));
    const qreal w = fm.horizontalAdvance(shown) + 24.0 + dot;
    qreal x = anchor.x();
    qreal y = anchor.y();
    if (align & Qt::AlignRight) x -= w; else if (align & Qt::AlignHCenter) x -= w / 2.0;
    if (align & Qt::AlignBottom) y -= h; else if (align & Qt::AlignVCenter) y -= h / 2.0;
    const QRectF r(x, y, w, h);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(Qt::NoPen);
    p.setBrush(pal.hudShadow);
    p.drawRoundedRect(r.translated(0.0, 1.5), h / 2.0, h / 2.0);
    QColor bg = (tone == Tone::Neutral) ? pal.hudBg : pal.toneBg(tone);
    if (tone != Tone::Neutral) bg.setAlpha(240);
    p.setBrush(bg);
    p.setPen(QPen(tone == Tone::Neutral ? pal.hudBorder : pal.tone(tone), 1.0));
    p.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), h / 2.0, h / 2.0);
    if (dot > 0.0) {
        p.setPen(Qt::NoPen);
        p.setBrush(pal.tone(tone));
        p.drawEllipse(QPointF(r.left() + 15.0, r.center().y()), 3.5, 3.5);
    }
    p.setPen(pal.hudText);
    p.drawText(r.adjusted(12.0 + dot, 0.0, -12.0, 0.0), Qt::AlignVCenter | Qt::AlignLeft, shown);
    p.restore();
    return r;
}

// Keyboard/mouse keycap, e.g. "Esc", "MB2", "Ctrl". Returns consumed width.
inline qreal drawKeycap(QPainter& p, const QPointF& topLeft, const QString& key, const UiPalette& pal) {
    p.save();
    const QFont f = uiFont(type::caption, QFont::DemiBold);
    p.setFont(f);
    const QFontMetricsF fm(f);
    const qreal w = std::max<qreal>(size::keycapH, fm.horizontalAdvance(key) + 10.0);
    const QRectF r(topLeft, QSizeF(w, size::keycapH));
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(QPen(pal.keycapBorder, 1.0));
    p.setBrush(pal.keycapBg);
    p.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), 3.0, 3.0);
    p.setPen(pal.keycapBorder);
    p.drawLine(QPointF(r.left() + 2.0, r.bottom() - 0.5), QPointF(r.right() - 2.0, r.bottom() - 0.5));
    p.setPen(pal.keycapText);
    p.drawText(r, Qt::AlignCenter, key);
    p.restore();
    return w;
}

} // namespace ugnx::ui::ds

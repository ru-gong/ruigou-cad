#pragma once
// UG NX Studio 4.1 — Horizon Design System tokens. Single source of truth for all NEW UI code.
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
        p.window = c("#1B2026"); p.chrome = c("#1F252C"); p.ribbon = c("#232A32"); p.ribbonTabBar = c("#1D2329");
        p.panel = c("#242B33"); p.card = c("#2B333D"); p.input = c("#171C22"); p.inputDisabled = c("#20262D");
        p.borderSubtle = c("#36414F"); p.borderStrong = c("#4C5A6B"); p.divider = c("#2E3742");
        p.textPrimary = c("#E8EEF5"); p.textSecondary = c("#A7B4C3"); p.textTertiary = c("#7F8D9E");
        p.textDisabled = c("#596574"); p.textOnAccent = c("#FFFFFF");
        p.accent = c("#0A7FAE"); p.accentHover = c("#1291C3"); p.accentPressed = c("#08678D");
        p.accentSubtle = c("#133A4C"); p.accentText = c("#4CC3EE"); p.focusRing = c("#38B2E6");
        p.hover = c("#2C3743"); p.pressed = c("#173447"); p.checked = c("#18384A");
        p.slot1 = c("#FF8C1A"); p.slot1Bg = c("#3B2816"); p.slot2 = c("#38A9E0"); p.slot2Bg = c("#12303F");
        p.preselect = c("#5CC8F5");
        p.success = c("#22C55E"); p.successBg = c("#13301F"); p.warning = c("#F59E0B"); p.warningBg = c("#3A2A10");
        p.error = c("#F87171"); p.errorBg = c("#3B1A1C"); p.info = c("#7DD3FC"); p.infoBg = c("#10303F");
        p.hudBg = QColor(24, 30, 38, 230); p.hudBorder = QColor(255, 255, 255, 30);
        p.hudText = c("#E2E8F0"); p.hudTextDim = c("#94A3B8"); p.hudShadow = QColor(0, 0, 0, 90);
        p.keycapBg = c("#2B333D"); p.keycapBorder = c("#4C5A6B"); p.keycapText = c("#E2E8F0");
        p.viewportTop = c("#151C24"); p.viewportBottom = c("#283340");
        p.deskTop = c("#1C2026"); p.deskBottom = c("#13161B");
    } else {
        p.dark = false;
        p.window = c("#E6ECF2"); p.chrome = c("#F3F6F9"); p.ribbon = c("#F7F9FB"); p.ribbonTabBar = c("#E9EEF3");
        p.panel = c("#F4F7FA"); p.card = c("#FFFFFF"); p.input = c("#FFFFFF"); p.inputDisabled = c("#EEF2F6");
        p.borderSubtle = c("#D3DCE6"); p.borderStrong = c("#AEBBCA"); p.divider = c("#E2E8EF");
        p.textPrimary = c("#17212B"); p.textSecondary = c("#4E5D6E"); p.textTertiary = c("#738294");
        p.textDisabled = c("#A3AEBB"); p.textOnAccent = c("#FFFFFF");
        p.accent = c("#006487"); p.accentHover = c("#007EA8"); p.accentPressed = c("#004E6B");
        p.accentSubtle = c("#E1F0F6"); p.accentText = c("#006487"); p.focusRing = c("#1C8FC4");
        p.hover = c("#E3EDF5"); p.pressed = c("#C9DFEC"); p.checked = c("#D6E8F1");
        p.slot1 = c("#E87400"); p.slot1Bg = c("#FFF4E8"); p.slot2 = c("#0284C7"); p.slot2Bg = c("#E6F4FC");
        p.preselect = c("#38BDF8");
        p.success = c("#15803D"); p.successBg = c("#E8F6EC"); p.warning = c("#B45309"); p.warningBg = c("#FFF5E1");
        p.error = c("#C62828"); p.errorBg = c("#FDECEC"); p.info = c("#005878"); p.infoBg = c("#EAF4F9");
        p.hudBg = QColor(255, 255, 255, 230); p.hudBorder = QColor(15, 23, 42, 36);
        p.hudText = c("#1E293B"); p.hudTextDim = c("#5B6B7D"); p.hudShadow = QColor(15, 23, 42, 40);
        p.keycapBg = c("#FFFFFF"); p.keycapBorder = c("#C2CDD9"); p.keycapText = c("#334155");
        p.viewportTop = c("#CAD8E6"); p.viewportBottom = c("#F3F6FA");
        p.deskTop = c("#C9D2DC"); p.deskBottom = c("#B6C0CB");
    }
    return p;
}

inline QFont uiFont(qreal pointSize = type::body, int weight = QFont::Normal) {
    QFont f;
    f.setFamilies({QStringLiteral("Segoe UI"), QStringLiteral("Microsoft YaHei UI")});
    f.setPointSizeF(pointSize);
    f.setWeight(static_cast<QFont::Weight>(weight));
    f.setStyleStrategy(QFont::PreferAntialias);
    return f;
}

inline QFont numericFont(qreal pointSize = type::body, int weight = QFont::Normal) {
    QFont f = uiFont(pointSize, weight);
    f.setFeature(QFont::Tag("tnum"), 1); // tabular digits (Qt >= 6.7)
    return f;
}

inline QString css(const QColor& col) {
    if (col.alpha() == 255) return col.name(QColor::HexRgb);
    return QStringLiteral("rgba(%1,%2,%3,%4)").arg(col.red()).arg(col.green()).arg(col.blue())
        .arg(col.alphaF(), 0, 'f', 3);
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

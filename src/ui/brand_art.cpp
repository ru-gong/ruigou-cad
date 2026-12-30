#include "ugnx/ui/brand_art.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/core/brand_identity.h"
#include <algorithm>

namespace ugnx::ui::BrandArt {
namespace {
QColor withOpacity(QColor color, qreal opacity) {
    color.setAlphaF(color.alphaF() * opacity);
    return color;
}

QBrush faceGradient(QPointF start, QPointF end, QColor light, QColor shade) {
    QLinearGradient gradient(start, end);
    gradient.setColorAt(0, light);
    gradient.setColorAt(1, shade);
    return QBrush(gradient);
}

void addIconSize(QIcon& icon, int px, Style style, bool dark, QColor mono = Qt::white) {
    for (int dpr : {1, 2}) {
        QPixmap pixmap(px * dpr, px * dpr);
        pixmap.setDevicePixelRatio(dpr);
        pixmap.fill(Qt::transparent);
        QPainter painter(&pixmap);
        paintEmblem(painter, QRectF(0, 0, px, px), style, dark, mono);
        painter.end();
        icon.addPixmap(pixmap);
    }
}
} // namespace

void paintEmblemGrid(QPainter& p, qreal physicalSize, Style style, bool dark, QColor mono) {
    if (physicalSize <= 0) return;
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    qreal scale = physicalSize / 32;
    if (style == Style::Tile) {
        p.setBrush(dark ? QColor("#242523") : QColor("#FFFDF7"));
        p.setPen(QPen(dark ? QColor("#4A4D47") : QColor("#E6E1D3"), 1 / scale));
        p.drawRoundedRect(QRectF(2.5, 2.5, 27, 27), 6.5, 6.5);
        p.translate(16, 16);
        p.scale(0.82, 0.82);
        p.translate(-16, -16);
        scale *= 0.82;
    }

    const bool monochrome = style == Style::Mono;
    const QColor wire = monochrome ? mono : QColor(dark ? "#E6BE4E" : "#2D302C");
    const QPointF top(16, 2), upperRight(28, 9), lowerRight(28, 23);
    const QPointF bottom(16, 30), lowerLeft(4, 23), upperLeft(4, 9);
    const QPointF prismTop(16, 9), prismUpperRight(22, 12.5), prismLowerRight(22, 19.5);
    const QPointF prismBottom(16, 23), prismLowerLeft(10, 19.5), prismUpperLeft(10, 12.5);
    const QPointF center(16, 16);

    const bool detailed = physicalSize >= 40;
    const qreal frameWidth = detailed ? 1.1 : (physicalSize < 20 ? 1.0 : 1.25) / scale;
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(wire, frameWidth, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolygon(QPolygonF{top, upperRight, lowerRight, bottom, lowerLeft, upperLeft});

    if (physicalSize >= 20) {
        QPen rays(withOpacity(wire, 0.55), detailed ? 0.65 : 0.8 / scale, Qt::SolidLine, Qt::FlatCap);
        // Qt expresses dash lengths in pen widths. The emblem uses grid units.
        if (detailed) rays.setDashPattern({2.4 / rays.widthF(), 2.0 / rays.widthF()});
        p.setPen(rays);
        const QLineF lines[] = {{top, prismTop}, {upperRight, prismUpperRight}, {upperLeft, prismUpperLeft},
                                {bottom, prismBottom}, {lowerRight, prismLowerRight}, {lowerLeft, prismLowerLeft}};
        p.drawLines(lines, 6);
        p.setPen(Qt::NoPen);
        p.setBrush(wire);
        for (const auto node : {top, lowerRight, lowerLeft}) p.drawEllipse(node, 1.1, 1.1);
    }

    p.setPen(Qt::NoPen);
    p.setBrush(monochrome ? QBrush(mono) : faceGradient({10, 9}, {22, 16},
        QColor(dark ? "#F7DE8E" : "#F2CF66"), QColor(dark ? "#EDCA68" : "#E5BA48")));
    p.drawPolygon(QPolygonF{prismTop, prismUpperRight, center, prismUpperLeft});
    p.setBrush(monochrome ? QBrush(withOpacity(mono, 0.72)) : faceGradient({10, 12.5}, {10, 23},
        QColor(dark ? "#E0B13A" : "#D4A024"), QColor(dark ? "#BF9D42" : "#AA8426")));
    p.drawPolygon(QPolygonF{prismUpperLeft, center, prismBottom, prismLowerLeft});
    p.setBrush(monochrome ? QBrush(withOpacity(mono, 0.45)) : faceGradient({22, 12.5}, {22, 23},
        QColor(dark ? "#787154" : "#4E462A"), QColor(dark ? "#5E615B" : "#2D302C")));
    p.drawPolygon(QPolygonF{center, prismUpperRight, prismLowerRight, prismBottom});
    if (detailed) {
        p.setBrush(monochrome ? mono : QColor("#FFFBEF"));
        p.drawEllipse(center, 0.95, 0.95);
    }
    p.restore();
}

void paintEmblem(QPainter& p, const QRectF& target, Style style, bool dark, QColor mono) {
    p.save();
    p.translate(target.topLeft());
    p.scale(target.width() / 32, target.height() / 32);
    paintEmblemGrid(p, p.deviceTransform().mapRect(QRectF(0, 0, 32, 32)).width(), style, dark, mono);
    p.restore();
}

QIcon monoIcon(QColor color) {
    QIcon icon;
    addIconSize(icon, 12, Style::Mono, false, color);
    return icon;
}

QIcon fullIcon(bool dark, int px) {
    QIcon icon;
    if (px > 0) addIconSize(icon, px, Style::Full, dark);
    return icon;
}

QIcon tileIcon(bool dark) {
    QIcon icon;
    for (int px : {16, 24, 32, 48, 64}) addIconSize(icon, px, Style::Tile, dark);
    return icon;
}

QString capsuleToolTipHtml(bool dark) {
    return QStringLiteral("<b>睿构三维 CAD %1</b><br>RuiGou CAD · © 2026 RuGong Studio<br>"
                          "<span style='color:%2'>单击返回开始门户</span>").arg(brand::version(), dark ? "#878A84" : "#91948E");
}

void stampRenderSignature(QImage& image, ThemeMode mode) {
    if (image.isNull()) return;
    const bool dark = mode == ThemeMode::HorizonDark;
    const qreal s = std::clamp(image.height() / 1080.0, 0.75, 3.0);
    const QString label = QStringLiteral("睿构三维 CAD · RuGong Studio");
    QPainter p(&image);
    p.setRenderHint(QPainter::Antialiasing);
    const qreal dpr = image.devicePixelRatio();
    p.scale(s / dpr, s / dpr);
    QFont font = ds::uiFont(ds::type::body, QFont::DemiBold);
    font.setPixelSize(12);
    // Keep the signature neutral even on devices with LCD subpixel antialiasing.
    font.setStyleStrategy(QFont::StyleStrategy(QFont::PreferAntialias | QFont::NoSubpixelAntialias));
    p.setFont(font);
    const qreal width = 46 + QFontMetricsF(font, &image).horizontalAdvance(label);
    const QRectF plaque(image.width() / s - 20 - width, image.height() / s - 50, width, 30);
    p.setBrush(dark ? QColor(27, 28, 26, 204) : QColor(255, 255, 255, 214));
    p.setPen(QPen(dark ? QColor(255, 255, 255, 30) : QColor(30, 32, 29, 30), 1));
    p.drawRoundedRect(plaque, 7, 7);
    paintEmblem(p, {plaque.left() + 10, plaque.top() + 6, 18, 18}, Style::Full, dark);
    p.setPen(QColor(dark ? "#ECEDE9" : "#1E201D"));
    p.drawText(plaque.adjusted(36, 0, -8, 0), Qt::AlignLeft | Qt::AlignVCenter, label);
    p.end();
    image.setText("Title", QStringLiteral("睿构三维 CAD 渲染图"));
    image.setText("Author", QString::fromUtf8(brand::kAuthorZh));
    image.setText("Copyright", QString::fromUtf8(brand::kCopyrightLine));
    image.setText("Software", QStringLiteral("睿构三维 CAD %1 (RuiGou CAD)").arg(brand::version()));
    image.setText("Description", QStringLiteral("构建指纹 %1").arg(brand::buildId()));
}
}

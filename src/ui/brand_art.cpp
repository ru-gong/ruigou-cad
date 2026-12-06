#include "ugnx/ui/brand_art.h"
#include "ugnx/core/brand_identity.h"
#include <algorithm>

namespace ugnx::ui::BrandArt {
void paintEmblemGrid(QPainter& p, qreal size, Style style, bool dark, QColor mono) {
    p.save();
    p.setRenderHint(QPainter::Antialiasing);
    const bool full = style == Style::Full;
    const QColor ink = full ? QColor(Qt::white) : mono;
    if (full) {
        QLinearGradient seal(16, 2.5, 16, 29.5);
        seal.setColorAt(0, dark ? QColor("#1291C3") : QColor("#0A8BBF"));
        seal.setColorAt(1, dark ? QColor("#08678D") : QColor("#00506E"));
        p.setPen(Qt::NoPen);
        p.setBrush(seal);
        p.drawRoundedRect(QRectF(2.5, 2.5, 27, 27), 6.5, 6.5);
        if (size >= 40) {
            p.setPen(QPen(QColor(255, 255, 255, dark ? 46 : 56), 0.8));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(QRectF(4, 4, 24, 24), 5, 5);
        }
    }
    const QPointF top(16, 6), right(24.66, 11), left(7.34, 11), center(16, 16);
    if (size >= 14) {
        if (full) {
            p.setPen(Qt::NoPen);
            p.setBrush(QColor(255, 255, 255, dark ? 31 : 41));
            p.drawPolygon(QPolygonF{top, right, center, left});
        }
        QColor edge = ink;
        edge.setAlphaF(edge.alphaF() * (full ? (dark ? 0.55 : 0.60) : 0.70));
        p.setPen(QPen(edge, 1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.drawPolyline(QPolygonF{left, center, right});
    }
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(ink, full ? 1.4 : 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.drawPolygon(QPolygonF{top, right, {24.66, 21}, {16, 26}, {7.34, 21}, left});
    p.setPen(QPen(full ? QColor("#FFB04A") : mono, size < 20 ? 2.4 : 2, Qt::SolidLine, Qt::FlatCap));
    p.drawLine(QPointF(11.2, 16), QPointF(20.8, 16));
    p.drawLine(center, QPointF(16, 22.2));
    p.drawLine(QPointF(10.8, 22.2), QPointF(21.2, 22.2));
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
    for (int dpr : {1, 2}) {
        QPixmap pixmap(12 * dpr, 12 * dpr);
        pixmap.setDevicePixelRatio(dpr);
        pixmap.fill(Qt::transparent);
        QPainter p(&pixmap);
        paintEmblem(p, {0, 0, 12, 12}, Style::Mono, false, color);
        p.end();
        icon.addPixmap(pixmap);
    }
    return icon;
}

QString capsuleToolTipHtml(bool dark) {
    return QStringLiteral("<b>汝工三维 CAD 4.2</b><br>RuGong 3D CAD · 自主研发<br>"
                          "著作权人：汝工 · © 2026 保留所有权利<br>"
                          "<span style='color:%1'>单击返回开始门户</span>").arg(dark ? "#7F8D9E" : "#738294");
}

void stampRenderSignature(QImage& image, ThemeMode mode) {
    if (image.isNull()) return;
    const bool dark = mode == ThemeMode::HorizonDark;
    const qreal s = std::clamp(image.height() / 1080.0, 0.75, 3.0);
    const QString label = QStringLiteral("汝工三维 CAD · 设计/版权：汝工");
    QPainter p(&image);
    p.setRenderHint(QPainter::Antialiasing);
    const qreal dpr = image.devicePixelRatio();
    p.scale(s / dpr, s / dpr);
    QFont font(QStringLiteral("Microsoft YaHei UI"));
    font.setPixelSize(12);
    font.setWeight(QFont::DemiBold);
    p.setFont(font);
    const qreal width = 46 + QFontMetricsF(font).horizontalAdvance(label);
    const QRectF plaque(image.width() / s - 20 - width, image.height() / s - 50, width, 30);
    p.setBrush(dark ? QColor(17,22,28,199) : QColor(255,255,255,209));
    p.setPen(QPen(dark ? QColor(255,255,255,36) : QColor(15,23,42,36), 1));
    p.drawRoundedRect(plaque, 7, 7);
    paintEmblem(p, {plaque.left() + 10, plaque.top() + 6, 18, 18}, Style::Full, dark);
    p.setPen(QColor(dark ? "#E8EEF5" : "#17212B"));
    p.drawText(plaque.adjusted(36, 0, -8, 0), Qt::AlignLeft | Qt::AlignVCenter, label);
    p.end();
    image.setText("Title", QStringLiteral("汝工三维 CAD 渲染图"));
    image.setText("Author", QString::fromUtf8(brand::kAuthorZh));
    image.setText("Copyright", QString::fromUtf8(brand::kCopyrightLine));
    image.setText("Software", QStringLiteral("汝工三维 CAD %1 (RuGong 3D CAD)").arg(brand::version()));
    image.setText("Description", QStringLiteral("构建指纹 %1").arg(brand::buildId()));
}
}

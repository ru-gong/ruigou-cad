#pragma once

#include "ugnx/ui/horizon_theme.h"
#include <QIcon>
#include <QPainter>

namespace ugnx::ui::BrandArt {
enum class Style { Full, Mono, Tile };

void paintEmblemGrid(QPainter& painter, qreal physicalSize, Style style, bool dark, QColor mono = Qt::white);
void paintEmblem(QPainter& painter, const QRectF& target, Style style, bool dark, QColor mono = Qt::white);
QIcon monoIcon(QColor color);
QIcon fullIcon(bool dark, int px = 12);
QIcon tileIcon(bool dark);
QString capsuleToolTipHtml(bool dark);
void stampRenderSignature(QImage& image, ThemeMode mode);
}

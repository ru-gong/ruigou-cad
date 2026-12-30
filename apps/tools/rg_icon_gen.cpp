#include "ugnx/ui/brand_art.h"

#include <QBuffer>
#include <QDataStream>
#include <QCoreApplication>
#include <QFile>
#include <QSaveFile>

using namespace ugnx::ui;

int main(int argc, char** argv) {
    if (!qputenv("QT_QPA_PLATFORM", "offscreen")) return 1;
    QCoreApplication app(argc, argv);
    if (app.arguments().size() != 2 || app.arguments()[1].isEmpty()) return 2;
    const QList<int> sizes{12, 16, 18, 20, 24, 32, 40, 44, 48, 64, 256};
    QList<QByteArray> images;
    QByteArray ico;
    QDataStream out(&ico, QIODevice::WriteOnly);
    out.setByteOrder(QDataStream::LittleEndian);
    out << quint16(0) << quint16(1) << quint16(sizes.size());
    quint32 offset = 6 + 16 * sizes.size();
    for (int size : sizes) {
        QImage image(size, size, QImage::Format_ARGB32_Premultiplied);
        if (image.isNull()) return 1;
        image.fill(Qt::transparent);
        QPainter painter(&image);
        if (!painter.isActive()) return 1;
        BrandArt::paintEmblem(painter, QRectF(image.rect()), BrandArt::Style::Tile, false);
        if (!painter.end()) return 1;
        QBuffer buffer(&images.emplaceBack());
        if (!buffer.open(QIODevice::WriteOnly) || !image.save(&buffer, "PNG") || images.back().isEmpty()) return 1;
        const quint32 bytes = images.back().size();
        out << quint8(size % 256) << quint8(size % 256) << quint8(0) << quint8(0)
            << quint16(1) << quint16(32) << bytes << offset;
        offset += bytes;
    }
    if (out.status() != QDataStream::Ok) return 1;
    for (const auto& png : images) ico.append(png);

    // Keep the resource timestamp stable on incremental builds.
    const QString path = app.arguments()[1];
    QFile existing(path);
    if (existing.exists()) {
        if (!existing.open(QIODevice::ReadOnly)) return 1;
        if (existing.size() == ico.size()) {
            const auto bytes = existing.readAll();
            if (existing.error() != QFileDevice::NoError) return 1;
            if (bytes == ico) return 0;
        }
        existing.close();
    }
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(ico) != ico.size()) return 1;
    return file.commit() ? 0 : 1;
}

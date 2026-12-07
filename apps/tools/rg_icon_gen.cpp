#include "ugnx/ui/brand_art.h"

#include <QBuffer>
#include <QDataStream>
#include <QCoreApplication>
#include <QFile>
#include <QSaveFile>

using namespace ugnx::ui;

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QCoreApplication app(argc, argv);
    if (app.arguments().size() != 2) return 2;
    const QList<int> sizes{12, 16, 18, 20, 24, 32, 40, 44, 48, 64, 256};
    QList<QByteArray> images;
    QByteArray ico;
    QDataStream out(&ico, QIODevice::WriteOnly);
    out.setByteOrder(QDataStream::LittleEndian);
    out << quint16(0) << quint16(1) << quint16(sizes.size());
    quint32 offset = 6 + 16 * sizes.size();
    for (int size : sizes) {
        QImage image(size, size, QImage::Format_ARGB32_Premultiplied);
        image.fill(Qt::transparent);
        QPainter painter(&image);
        BrandArt::paintEmblem(painter, QRectF(image.rect()), BrandArt::Style::Tile, false);
        painter.end();
        QBuffer buffer(&images.emplaceBack());
        if (!buffer.open(QIODevice::WriteOnly) || !image.save(&buffer, "PNG")) return 1;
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
    if (existing.open(QIODevice::ReadOnly) && existing.size() == ico.size() && existing.readAll() == ico) return 0;
    existing.close();
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || file.write(ico) != ico.size()) return 1;
    return file.commit() ? 0 : 1;
}

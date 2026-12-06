#include "ugnx/ui/brand_art.h"

#include <QBuffer>
#include <QDataStream>
#include <QCoreApplication>
#include <QSaveFile>

using namespace ugnx::ui;

int main(int argc, char** argv) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QCoreApplication app(argc, argv);
    if (app.arguments().size() != 2) return 2;
    const QList<int> sizes{16, 20, 24, 32, 40, 48, 64, 256};
    QList<QByteArray> images;
    QSaveFile file(app.arguments()[1]);
    if (!file.open(QIODevice::WriteOnly)) return 1;
    QDataStream out(&file);
    out.setByteOrder(QDataStream::LittleEndian);
    out << quint16(0) << quint16(1) << quint16(sizes.size());
    quint32 offset = 6 + 16 * sizes.size();
    for (int size : sizes) {
        QImage image(size, size, QImage::Format_ARGB32_Premultiplied);
        image.fill(Qt::transparent);
        QPainter painter(&image);
        BrandArt::paintEmblem(painter, QRectF(image.rect()), BrandArt::Style::Full, false);
        painter.end();
        QBuffer buffer(&images.emplaceBack());
        if (!buffer.open(QIODevice::WriteOnly) || !image.save(&buffer, "PNG")) return 1;
        const quint32 bytes = images.back().size();
        out << quint8(size % 256) << quint8(size % 256) << quint8(0) << quint8(0)
            << quint16(1) << quint16(32) << bytes << offset;
        offset += bytes;
    }
    for (const auto& png : images)
        if (file.write(png) != png.size()) return 1;
    return out.status() == QDataStream::Ok && file.commit() ? 0 : 1;
}

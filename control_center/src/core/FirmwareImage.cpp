#include "FirmwareImage.h"

#include <QCoreApplication>
#include <QCryptographicHash>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>

namespace {

QString tr(const char *s)
{
    return QCoreApplication::translate("FirmwareImage", s);
}

QString cString(const QByteArray &data, int offset, int len)
{
    if (data.size() < offset + len) return {};
    const QByteArray field = data.mid(offset, len);
    const int nul = field.indexOf('\0');
    return QString::fromLatin1(nul >= 0 ? field.left(nul) : field).trimmed();
}

quint32 le32(const QByteArray &d, int off)
{
    if (d.size() < off + 4) return 0;
    const auto *p = reinterpret_cast<const uchar *>(d.constData() + off);
    return quint32(p[0]) | (quint32(p[1]) << 8) | (quint32(p[2]) << 16) | (quint32(p[3]) << 24);
}

QString chipName(int id)
{
    switch (id) {
    case 0: return QStringLiteral("ESP32");
    case 2: return QStringLiteral("ESP32-S2");
    case 5: return QStringLiteral("ESP32-C3");
    case 9: return QStringLiteral("ESP32-S3");
    case 12: return QStringLiteral("ESP32-C2");
    case 13: return QStringLiteral("ESP32-C6");
    case 16: return QStringLiteral("ESP32-H2");
    default: return QStringLiteral("chip id %1").arg(id);
    }
}

}  // namespace

FirmwareImage FirmwareImage::inspect(const QString &path)
{
    FirmwareImage img;
    img.path = path;
    const QFileInfo fi(path);
    img.size = fi.size();
    img.modified = fi.lastModified();

    QFile f(path);
    if (!f.open(QIODevice::ReadOnly)) {
        img.error = tr("Cannot read the file: %1").arg(f.errorString());
        return img;
    }
    if (img.size > 4 * 1024 * 1024) {
        img.error = tr("The file is %1 MB: far too large for a firmware image.").arg(img.size / 1048576.0, 0, 'f', 1);
        return img;
    }
    const QByteArray data = f.readAll();
    img.sha256 = QCryptographicHash::hash(data, QCryptographicHash::Sha256);

    if (data.size() < 256 || uchar(data.at(0)) != 0xE9) {
        img.error = tr("This is not an ESP32 firmware image (it must start with byte 0xE9). Pick the "
                       "firmware.bin that PlatformIO built, not the .elf or a bootloader.");
        return img;
    }
    img.espImage = true;
    const int chipId = int(uchar(data.at(12))) | (int(uchar(data.at(13))) << 8);
    img.chip = chipName(chipId);
    if (chipId != 0) {
        img.error = tr("This image is built for %1; the robot has an ESP32.").arg(img.chip);
        return img;
    }
    if (le32(data, 32) == 0xABCD5432u) img.idfVersion = cString(data, 144, 32);
    if (img.size > kMaxAppSize) {
        img.error = tr("The image (%1 KB) does not fit the robot's %2 KB update slot.")
                        .arg(img.size / 1024).arg(kMaxAppSize / 1024);
        return img;
    }

    // ARC_FW_VERSION sits in .rodata next to a string that names the project (the boot banner
    // or the /health reply, depending on the build). Take the closest version-looking string.
    img.arcFirmware = data.contains("Project A.R.C.") || data.contains("ARC_GANTRY_SCADA");
    static const QRegularExpression version(QStringLiteral("^(\\d{1,3}\\.\\d{1,3}\\.\\d{1,3})$"));
    int bestDistance = 1 << 30;
    for (qsizetype at = data.indexOf("Project A.R.C."); at >= 0; at = data.indexOf("Project A.R.C.", at + 1)) {
        const qsizetype from = std::max<qsizetype>(0, at - 192);
        const QByteArray window = data.mid(from, at - from);
        qsizetype offset = 0;
        for (const QByteArray &part : window.split('\0')) {
            const QRegularExpressionMatch m = version.match(QString::fromLatin1(part));
            const int distance = int(window.size() - offset);
            if (m.hasMatch() && distance < bestDistance) {
                bestDistance = distance;
                img.arcVersion = m.captured(1);
            }
            offset += part.size() + 1;
        }
    }
    if (!img.arcFirmware) {
        img.warning = tr("This image does not contain the A.R.C. firmware's strings. It may be a different "
                         "program; the robot would no longer be reachable over Wi-Fi.");
    }
    return img;
}

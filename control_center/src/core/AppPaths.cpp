#include "AppPaths.h"

#include <QCoreApplication>
#include <QDir>
#include <QFileInfo>
#include <QStandardPaths>

#include <algorithm>

namespace AppPaths {

QString dataDir()
{
    QString dir = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
    if (dir.isEmpty()) dir = QDir::homePath() + QStringLiteral("/.arc-control-center");
    QDir().mkpath(dir);
    return dir;
}

static QString sub(const QString &name)
{
    const QString d = QDir(dataDir()).filePath(name);
    QDir().mkpath(d);
    return d;
}

QString sessionsDir() { return sub(QStringLiteral("sessions")); }
QString recordingsDir() { return sub(QStringLiteral("recordings")); }
QString journalDir() { return sub(QStringLiteral("journal")); }

QString documentsDir()
{
    const QString d = QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation);
    return d.isEmpty() ? QDir::homePath() : d;
}

QStringList firmwareBuildCandidates()
{
    QStringList roots;
    QDir app(QCoreApplication::applicationDirPath());
    for (int up = 0; up < 6; ++up) {
        roots << app.absolutePath();
        if (!app.cdUp()) break;
    }
    roots << QDir::currentPath();
    QList<QFileInfo> found;
    for (const QString &r : roots) {
        for (const QString &rel : {QStringLiteral(".pio/build/esp32dev/firmware.bin"),
                                   QStringLiteral("firmware/.pio/build/esp32dev/firmware.bin")}) {
            const QFileInfo fi(QDir(r).filePath(rel));
            if (fi.isFile() && std::none_of(found.begin(), found.end(), [&](const QFileInfo &f) {
                    return f.canonicalFilePath() == fi.canonicalFilePath();
                })) {
                found << fi;
            }
        }
    }
    std::sort(found.begin(), found.end(),
              [](const QFileInfo &a, const QFileInfo &b) { return a.lastModified() > b.lastModified(); });
    QStringList out;
    for (const QFileInfo &f : found) out << f.canonicalFilePath();
    return out;
}

}  // namespace AppPaths

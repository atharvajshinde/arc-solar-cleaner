#include "Recording.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>

#include "AppInfo.h"

RecordingWriter::~RecordingWriter()
{
    close();
}

bool RecordingWriter::open(const QString &path, QJsonObject header, QString *error)
{
    close();
    QDir().mkpath(QFileInfo(path).absolutePath());
    m_file.setFileName(path);
    if (!m_file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        if (error) *error = m_file.errorString();
        return false;
    }
    m_bytes = 0;
    m_startedMs = QDateTime::currentMSecsSinceEpoch();
    header.insert(QStringLiteral("type"), QStringLiteral("header"));
    header.insert(QStringLiteral("format"), QStringLiteral("arc-recording"));
    header.insert(QStringLiteral("version"), 1);
    header.insert(QStringLiteral("app"), AppInfo::nameAndVersion());
    if (!header.contains(QStringLiteral("started")))
        header.insert(QStringLiteral("started"), QDateTime::currentDateTime().toString(Qt::ISODateWithMs));
    writeLine(header);
    m_file.flush();
    return true;
}

void RecordingWriter::close()
{
    if (!m_file.isOpen()) return;
    m_file.flush();
    m_file.close();
}

void RecordingWriter::writeLine(const QJsonObject &o)
{
    if (!m_file.isOpen()) return;
    QByteArray line = QJsonDocument(o).toJson(QJsonDocument::Compact);
    line.append('\n');
    m_bytes += m_file.write(line);
    if (++m_unflushed >= 10) {  // about once a second at 10 Hz
        m_file.flush();
        m_unflushed = 0;
    }
}

void RecordingWriter::writeFrame(qint64 tMs, const QJsonObject &frame)
{
    writeLine(QJsonObject{{QStringLiteral("t"), tMs}, {QStringLiteral("f"), frame}});
}

void RecordingWriter::writeCommand(qint64 tMs, const QString &cmd)
{
    writeLine(QJsonObject{{QStringLiteral("t"), tMs}, {QStringLiteral("tx"), cmd}});
}

void RecordingWriter::writeText(qint64 tMs, const QString &line)
{
    writeLine(QJsonObject{{QStringLiteral("t"), tMs}, {QStringLiteral("log"), line}});
}

std::optional<Recording> loadRecording(const QString &path, QString *error)
{
    auto fail = [error](const QString &why) -> std::optional<Recording> {
        if (error) *error = why;
        return std::nullopt;
    };
    QFile f(path);
    if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) return fail(f.errorString());

    Recording rec;
    rec.path = path;
    bool first = true;
    while (!f.atEnd()) {
        const QByteArray line = f.readLine().trimmed();
        if (line.isEmpty()) continue;
        const QJsonDocument doc = QJsonDocument::fromJson(line);
        if (!doc.isObject()) continue;
        const QJsonObject o = doc.object();
        if (first) {
            first = false;
            if (o.value(QLatin1String("format")).toString() != QLatin1String("arc-recording")) {
                return fail(QCoreApplication::translate("Recording", "Not an A.R.C. recording."));
            }
            rec.header = o;
            continue;
        }
        RecordedEntry e;
        e.tMs = qint64(o.value(QLatin1String("t")).toDouble());
        if (o.value(QLatin1String("f")).isObject()) {
            e.kind = RecordedEntry::Kind::Frame;
            e.frame = o.value(QLatin1String("f")).toObject();
            ++rec.frames;
        } else if (o.contains(QLatin1String("tx"))) {
            e.kind = RecordedEntry::Kind::Command;
            e.text = o.value(QLatin1String("tx")).toString();
        } else if (o.contains(QLatin1String("log"))) {
            e.kind = RecordedEntry::Kind::Text;
            e.text = o.value(QLatin1String("log")).toString();
        } else {
            continue;
        }
        if (rec.entries.isEmpty()) rec.firstMs = e.tMs;
        rec.lastMs = std::max(rec.lastMs, e.tMs);
        rec.entries.append(e);
    }
    if (first) return fail(QCoreApplication::translate("Recording", "The file is empty."));
    if (rec.entries.isEmpty()) return fail(QCoreApplication::translate("Recording", "The recording has no frames."));
    return rec;
}

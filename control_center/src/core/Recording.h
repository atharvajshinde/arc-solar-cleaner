#pragma once

// Telemetry recordings: one JSON object per line (JSONL).
//
//   {"type":"header","format":"arc-recording","version":1,"started":"...","robot":"...",...}
//   {"t":1764151200123,"f":{...telemetry or event frame exactly as received...}}
//   {"t":1764151200456,"tx":"START_CLEAN"}
//   {"t":1764151200789,"log":"[ARC] settings saved: ..."}
//
// Frames are stored verbatim, so a replay goes through the same parser as a live link.

#include <QFile>
#include <QJsonObject>
#include <QList>
#include <QString>

#include <optional>

class RecordingWriter
{
public:
    RecordingWriter() = default;
    ~RecordingWriter();
    RecordingWriter(const RecordingWriter &) = delete;
    RecordingWriter &operator=(const RecordingWriter &) = delete;

    bool open(const QString &path, QJsonObject header, QString *error = nullptr);
    void close();
    bool isOpen() const { return m_file.isOpen(); }
    QString path() const { return m_file.fileName(); }
    qint64 bytesWritten() const { return m_bytes; }
    qint64 startedMs() const { return m_startedMs; }

    void writeFrame(qint64 tMs, const QJsonObject &frame);
    void writeCommand(qint64 tMs, const QString &cmd);
    void writeText(qint64 tMs, const QString &line);

private:
    void writeLine(const QJsonObject &o);

    QFile m_file;
    qint64 m_bytes = 0;
    qint64 m_startedMs = 0;
    int m_unflushed = 0;
};

struct RecordedEntry {
    enum class Kind { Frame, Command, Text };
    Kind kind = Kind::Frame;
    qint64 tMs = 0;
    QJsonObject frame;
    QString text;
};

struct Recording {
    QString path;
    QJsonObject header;
    QList<RecordedEntry> entries;
    qint64 firstMs = 0;
    qint64 lastMs = 0;
    int frames = 0;
    qint64 durationMs() const { return lastMs - firstMs; }
};

// Loads a recording. Unreadable lines are skipped (a recording cut short by a
// crash is still useful); an empty or foreign file is an error.
std::optional<Recording> loadRecording(const QString &path, QString *error = nullptr);

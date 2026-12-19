#pragma once

#include <QJsonObject>
#include <QList>
#include <QObject>

#include <deque>

#include "Protocol.h"
#include "Recording.h"
#include "RobotConnection.h"

class RobotModel;

// One cleaning run: from START until the robot is back at rest (or faults, or the link drops).
struct SessionSummary {
    enum class Result { InProgress, Completed, ParkedThermal, ParkedBattery, Stopped, Fault, LinkLost, Ended };

    struct Event {
        qint64 tMs = 0;
        int severity = 0;  // 0 info, 1 good, 2 warning, 3 error
        QString text;
    };

    QString id;
    QString robotName;
    QString profileId;
    QString link;
    QString firmware;
    qint64 startMs = 0;
    qint64 endMs = 0;
    int cycles = 0;
    int legs = 0;
    double distanceMm = 0;     // firmware mm (encoder distance driven)
    double distanceScale = 1;  // calibration at the time
    double strokeMm = 0;       // firmware mm, if measured during the run
    double energyWh = 0;
    double chargeMah = 0;
    double peakCurrentA = 0;
    double minV = 0;
    double startV = 0;
    double endV = 0;
    double maxSkewMm = 0;      // firmware mm, absolute
    int speedSetPct = -1;
    int blowerSetPct = -1;
    int rollerS = 0;
    int faultMask = 0;
    int warnMask = 0;
    int refusals = 0;
    bool joinedInProgress = false;
    Result result = Result::InProgress;
    QString resultDetail;
    QString recordingFile;     // file name next to the summary
    QList<Event> events;

    double durationS() const { return endMs > startMs ? (endMs - startMs) / 1000.0 : 0.0; }
    double averageCurrentA() const;
    double distanceDisplayMm() const { return distanceMm * distanceScale; }
    QString resultTitle() const;
    static QString resultTitle(Result r);

    QJsonObject toJson() const;
    static SessionSummary fromJson(const QJsonObject &o);
};

// Watches the link and writes every cleaning run to the sessions folder: a
// summary (<id>.json) and the full telemetry (<id>.jsonl, replayable). Also
// runs the File > Record option, which records everything while it is on.
class SessionRecorder : public QObject
{
    Q_OBJECT
public:
    SessionRecorder(RobotConnection *link, RobotModel *model, QObject *parent = nullptr);
    ~SessionRecorder() override;

    void setEnabled(bool on) { m_enabled = on; }
    bool isEnabled() const { return m_enabled; }
    void setDirectory(const QString &dir) { m_dir = dir; }
    QString directory() const { return m_dir; }
    void setRobotInfo(const QString &name, const QString &profileId, double distanceScale);

    bool inSession() const { return m_active; }
    const SessionSummary &current() const { return m_s; }
    // Ends a run that is still open (the app is closing).
    void shutdown();

    bool startManualRecording(const QString &dir, QString *error = nullptr);
    void stopManualRecording();
    bool isManualRecording() const { return m_manual.isOpen(); }
    QString manualPath() const { return m_manual.path(); }
    qint64 manualBytes() const { return m_manual.bytesWritten(); }
    qint64 manualStartedMs() const { return m_manual.startedMs(); }

Q_SIGNALS:
    void sessionStarted(const SessionSummary &s);
    void sessionProgress(const SessionSummary &s);
    void sessionFinished(const SessionSummary &s);
    void manualRecordingChanged(bool active);

private:
    void onFrame(const QJsonObject &obj, qint64 tMs);
    void onTelemetry(const Telemetry &t);
    void begin(const Telemetry &t, bool joined);
    void finish(SessionSummary::Result r, const QString &detail, qint64 tMs);
    void addEvent(qint64 tMs, int severity, const QString &text);
    void saveSummary();
    QJsonObject headerFor(const QString &kind) const;

    RobotConnection *m_link;
    RobotModel *m_model;
    bool m_enabled = true;
    QString m_dir;
    QString m_robotName;
    QString m_profileId;
    double m_scale = 1.0;

    bool m_active = false;
    SessionSummary m_s;
    RecordingWriter m_writer;
    RecordingWriter m_manual;
    std::deque<std::pair<qint64, QJsonObject>> m_preroll;

    RobotState m_prevState = RobotState::Unknown;
    Telemetry m_last;
    bool m_hasLast = false;
    bool m_stopRequested = false;
    bool m_sawParking = false;
    bool m_sawReturn = false;
    int m_startDutyS = 0;
    double m_lastPassMm = 0;
    qint64 m_lastProgressMs = 0;
    qint64 m_lastStartMs = 0;
};

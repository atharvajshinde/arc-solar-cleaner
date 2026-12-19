#pragma once

#include <QList>
#include <QObject>
#include <QTimer>

#include "Protocol.h"

class RobotConnection;
class RobotModel;

// The firmware README's first bench test, turned into a checklist that ticks
// itself off from live telemetry. Steps that need a hand (press a switch, push
// the carriage) say exactly what to do and pass the moment the robot sees it.
// Also holds the distance calibration (the firmware's wheel constants are
// placeholders until the drive is measured on the rail).
class Commissioning : public QObject
{
    Q_OBJECT
public:
    enum class Status { Waiting, Passed, Failed, Skipped };

    struct Step {
        QString id;
        QString title;
        QString instruction;
        Status status = Status::Waiting;
        QString result;
        qint64 doneAtMs = 0;
        bool manual = false;   // the operator confirms it
        bool action = false;   // the Control Center runs it on request
    };

    Commissioning(RobotConnection *link, RobotModel *model, QObject *parent = nullptr);

    const QList<Step> &steps() const { return m_steps; }
    int passedCount() const;
    void reset();
    void confirm(const QString &id, bool passed, const QString &note = QString());
    void skip(const QString &id);
    void recheck(const QString &id);

    // Drive test with the wheels lifted off the rail: 20 % speed for 3 s, then STOP.
    bool runDriveTest(QString *error = nullptr);
    bool driveTestRunning() const { return m_driveTest; }

    // Distance calibration: push the carriage a measured distance while it coasts.
    bool beginDistanceMeasurement(QString *error = nullptr);
    void cancelDistanceMeasurement();
    bool measuringDistance() const { return m_measuring; }
    double measuredFirmwareMm() const;
    static double scaleFor(double firmwareMm, double realMm);

    // Recommended TRAVEL_MAX for a stroke (firmware mm): 10 % plus 30 mm margin, rounded up to 10 mm.
    static int recommendedTravelMax(double strokeFirmwareMm);

    QString reportHtml(const QString &robotName) const;

Q_SIGNALS:
    void changed();
    void stepFinished(const Commissioning::Step &step);
    void measurementChanged(double firmwareMm);

private:
    void evaluate(const Telemetry &t);
    Step *step(const QString &id);
    void finishStep(const QString &id, Status s, const QString &result, qint64 tMs);
    void finishDriveTest(bool ok, const QString &result);

    RobotConnection *m_link;
    RobotModel *m_model;
    QList<Step> m_steps;

    qint64 m_firstFrameMs = 0;
    bool m_encArmed = false;
    double m_encBasePass = 0;
    double m_encBaseSkew = 0;

    bool m_driveTest = false;
    qint64 m_driveStartMs = 0;
    int m_driveSpeedBefore = -1;
    bool m_driveSawMotion = false;
    QTimer m_driveTimer;

    bool m_measuring = false;
    double m_measureBase = 0;
    double m_measureNow = 0;
};

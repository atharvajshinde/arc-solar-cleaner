#pragma once

#include <QDateTime>
#include <QObject>
#include <QTimer>

#include "Protocol.h"
#include "RobotConnection.h"

class RobotModel;

// A cleaning job the Control Center runs on the operator's behalf: N full
// passes, optionally at a set time, waiting out the roller's thermal rest
// between them. It only ever sends the commands an operator would.
struct CleaningProgram {
    int cycles = 1;
    bool startAtTime = false;
    QDateTime startAt;
    bool waitForCooldown = true;
    bool applySetpoints = true;
    int speedPct = 100;
    int blowerPct = 100;
};

class ProgramRunner : public QObject
{
    Q_OBJECT
public:
    enum class Phase { Idle, WaitingForStart, Starting, Running, WaitingCooldown, WaitingLink, Finished, Aborted };
    Q_ENUM(Phase)

    struct Estimate {
        double cycleS = 0;   // one pass out and back
        double totalS = 0;   // the whole program, rests included
        int rests = 0;       // thermal rests needed
    };

    ProgramRunner(RobotConnection *link, RobotModel *model, QObject *parent = nullptr);

    bool start(const CleaningProgram &program, QString *error = nullptr);
    void abort(const QString &reason = QString());

    Phase phase() const { return m_phase; }
    bool isActive() const;
    const CleaningProgram &program() const { return m_program; }
    int completedCycles() const { return m_completed; }
    int currentCycle() const { return std::min(m_completed + 1, m_program.cycles); }
    QString statusText() const { return m_status; }
    // When the runner will act next on its own (scheduled start or end of a rest); 0 if not waiting.
    qint64 nextActionAtMs() const;
    qint64 startedAtMs() const { return m_startedMs; }

    // Rough timing from the stroke (firmware mm) and the speed setting.
    static Estimate estimate(const CleaningProgram &p, double strokeFirmwareMm, int dutyUsedS);
    static QString phaseName(Phase p);

Q_SIGNALS:
    void phaseChanged(ProgramRunner::Phase phase);
    void progressChanged();
    void message(const QString &text, int severity);  // 0 info, 1 good, 2 warning, 3 error
    void finished(bool success, const QString &summary);

private:
    void tick();
    void beginCycle();
    void sendStart();
    void setPhase(Phase p, const QString &status);
    void finishProgram(bool success, const QString &summary);
    void onState(RobotState from, RobotState to, qint64 tMs);
    void onRefused(const Refusal &r, qint64 tMs);
    void onCommandSent(const QString &cmd, const QString &origin, qint64 tMs);
    void onLinkStatus(RobotConnection::Status s);

    RobotConnection *m_link;
    RobotModel *m_model;
    CleaningProgram m_program;
    Phase m_phase = Phase::Idle;
    QString m_status;
    QTimer m_timer;
    int m_completed = 0;
    int m_interruptions = 0;   // thermal parks in the current cycle
    bool m_cycleSawParking = false;
    bool m_cycleSawReturn = false;
    bool m_operatorStop = false;
    Phase m_phaseBeforeLink = Phase::Idle;
    qint64 m_startSentMs = 0;
    qint64 m_startedMs = 0;
    qint64 m_nextCycleAtMs = 0;
};

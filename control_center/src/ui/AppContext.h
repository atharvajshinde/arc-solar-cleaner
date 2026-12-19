#pragma once

#include <QObject>

#include "RobotProfile.h"
#include "Theme.h"

class Commissioning;
class EventJournal;
class FirmwareUpdater;
class ProgramRunner;
class QAction;
class RobotConnection;
class RobotModel;
class SessionRecorder;
class SessionStore;
class SimHost;
class TelemetryHistory;

struct AppSettings {
    bool confirmStart = true;        // ask before START (hands near the carriage)
    bool notifications = true;       // desktop notifications for faults and finished runs
    bool recordSessions = true;      // save every cleaning run
    bool inhibitSleep = true;        // keep the computer awake while a run is in progress
    bool connectOnLaunch = true;     // reconnect to the last robot at start-up
    bool showTray = true;

    static AppSettings load();
    void save() const;
};

// The services every page needs, created once by MainWindow.
class AppContext : public QObject
{
    Q_OBJECT
public:
    explicit AppContext(QObject *parent = nullptr);

    RobotConnection *link = nullptr;
    RobotModel *model = nullptr;
    TelemetryHistory *history = nullptr;
    EventJournal *journal = nullptr;
    SessionRecorder *recorder = nullptr;
    SessionStore *sessions = nullptr;
    ProgramRunner *program = nullptr;
    Commissioning *commissioning = nullptr;
    FirmwareUpdater *updater = nullptr;
    SimHost *sim = nullptr;

    // Shared actions (MainWindow keeps their enabled state right).
    QAction *actStart = nullptr;
    QAction *actPause = nullptr;
    QAction *actStop = nullptr;

    AppSettings settings;

    const RobotProfile &profile() const { return m_profile; }
    void setProfile(const RobotProfile &p);
    // Changes the active robot's profile (calibration, geometry) and saves it.
    void updateProfile(const RobotProfile &p);

    // Sends an operator command and reports problems on screen.
    bool send(const QString &cmd, const QString &origin = QStringLiteral("operator"));
    void notify(const QString &text, Theme::Tone tone = Theme::Tone::Info);
    void showPage(const QString &id);

Q_SIGNALS:
    void profileChanged();
    void toast(const QString &text, Theme::Tone tone);
    void pageRequested(const QString &id);

private:
    RobotProfile m_profile;
};

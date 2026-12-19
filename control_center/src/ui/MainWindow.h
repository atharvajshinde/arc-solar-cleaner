#pragma once

#include <QHash>
#include <QMainWindow>
#include <QTimer>

#include "AppContext.h"
#include "Protocol.h"
#include "RobotConnection.h"

class MessageBar;
class Notifier;
class QCheckBox;
class QComboBox;
class QLabel;
class QListWidget;
class QSlider;
class QStackedWidget;
class QSystemTrayIcon;
class QToolButton;
class StatusPill;
struct SessionSummary;

class MainWindow : public QMainWindow
{
    Q_OBJECT
public:
    struct LaunchOptions {
        QString host;        // connect to this address over Wi-Fi
        QString serial;      // or this serial device
        bool simulator = false;
        QString replay;      // or replay this recording
        bool noConnect = false;
        QString page;        // open on this page
    };

    explicit MainWindow(const LaunchOptions &options, QWidget *parent = nullptr);
    ~MainWindow() override;

    AppContext *context() const { return m_ctx; }
    void showPage(const QString &id);

protected:
    void closeEvent(QCloseEvent *event) override;
    void changeEvent(QEvent *event) override;

private:
    void createServices();
    void createActions();
    void createMenus();
    void createToolBar();
    void createCentral();
    void createStatusBar();
    void createTray();
    void wire();
    void restoreLayout();
    void launch(const LaunchOptions &options);

    void populateTargets();
    void onTargetActivated(int index);
    void toggleConnection();
    void connectProfile(const RobotProfile &profile);
    void startSimulatorAndConnect();
    void openReplay(const QString &path);
    void openReplayDialog();
    void disconnectRobot();

    void requestStart();
    void requestPause();
    void requestStop();
    void toggleRecording();
    void openSettings(int tab = 0);
    void showShortcuts();
    void showAbout();

    void updateActions();
    void updateLinkPill();
    void updateStatusBar();
    void updateReplayBar();
    void updateTray();
    void updateSleepInhibit();
    void showToast(const QString &text, Theme::Tone tone);
    void onStateChanged(RobotState from, RobotState to, qint64 tMs);
    void onSessionFinished(const SessionSummary &s);

    AppContext *m_ctx = nullptr;
    Notifier *m_notifier = nullptr;

    QListWidget *m_nav = nullptr;
    QStackedWidget *m_stack = nullptr;
    QHash<QString, int> m_pages;
    QLabel *m_navRobot = nullptr;
    MessageBar *m_bar = nullptr;
    QTimer m_barHide;

    QWidget *m_replayBar = nullptr;
    QToolButton *m_replayPlay = nullptr;
    QSlider *m_replaySlider = nullptr;
    QLabel *m_replayTime = nullptr;
    QComboBox *m_replaySpeed = nullptr;
    QCheckBox *m_replaySkip = nullptr;
    bool m_replayDragging = false;

    QComboBox *m_target = nullptr;
    QAction *m_actConnect = nullptr;
    QAction *m_actRecord = nullptr;
    QAction *m_actSimulator = nullptr;
    QToolButton *m_stopButton = nullptr;
    StatusPill *m_pill = nullptr;

    QLabel *m_sbLink = nullptr;
    QLabel *m_sbFirmware = nullptr;
    QLabel *m_sbRecord = nullptr;
    QLabel *m_sbAwake = nullptr;

    QSystemTrayIcon *m_tray = nullptr;
    QTimer m_uiTimer;
    bool m_quitting = false;
    bool m_simPendingConnect = false;
    RobotState m_lastNotifiedState = RobotState::Unknown;
    RobotState m_trayState = RobotState::Unknown;
    bool m_trayLive = false;
};

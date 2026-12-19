#include "MainWindow.h"

#include <QAction>
#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QDesktopServices>
#include <QFileDialog>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QKeySequence>
#include <QLabel>
#include <QListWidget>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPainter>
#include <QSettings>
#include <QShortcut>
#include <QSlider>
#include <QStackedWidget>
#include <QStatusBar>
#include <QStyle>
#include <QSystemTrayIcon>
#include <QToolBar>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include "AppInfo.h"
#include "AppPaths.h"
#include "Commissioning.h"
#include "EventJournal.h"
#include "FirmwareUpdater.h"
#include "Notifier.h"
#include "ProgramRunner.h"
#include "Recording.h"
#include "ReplayTransport.h"
#include "RobotModel.h"
#include "SerialTransport.h"
#include "SessionRecorder.h"
#include "SessionStore.h"
#include "SimHost.h"
#include "TelemetryHistory.h"
#include "dialogs/SettingsDialog.h"
#include "pages/CommissioningPage.h"
#include "pages/ConsolePage.h"
#include "pages/FirmwarePage.h"
#include "pages/JournalPage.h"
#include "pages/OverviewPage.h"
#include "pages/ProgramPage.h"
#include "pages/SessionsPage.h"
#include "pages/SimulatorPage.h"
#include "pages/TelemetryPage.h"
#include "widgets/MessageBar.h"
#include "widgets/StatusPill.h"

namespace {

enum class TargetKind { Profile, Simulator, Manage };

QVariant targetData(TargetKind kind, const QString &id = QString())
{
    return QVariantMap{{QStringLiteral("kind"), int(kind)}, {QStringLiteral("id"), id}};
}

TargetKind targetKind(const QVariant &v)
{
    return TargetKind(v.toMap().value(QStringLiteral("kind")).toInt());
}

QString targetId(const QVariant &v)
{
    return v.toMap().value(QStringLiteral("id")).toString();
}

QIcon trayIconFor(RobotState s, bool connected)
{
    QPixmap pm = Theme::appIcon().pixmap(64, 64);
    if (!connected) return QIcon(pm);
    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(Qt::white, 3));
    p.setBrush(Theme::stateColor(s));
    p.drawEllipse(QRectF(38, 38, 24, 24));
    return QIcon(pm);
}

}  // namespace

MainWindow::MainWindow(const LaunchOptions &options, QWidget *parent)
    : QMainWindow(parent)
{
    setWindowTitle(AppInfo::displayName());
    setWindowIcon(Theme::appIcon());
    resize(1360, 900);
    setMinimumSize(980, 640);

    createServices();
    createActions();
    createMenus();
    createToolBar();
    createCentral();
    createStatusBar();
    createTray();
    wire();
    restoreLayout();
    updateActions();
    updateLinkPill();
    updateStatusBar();

    m_uiTimer.setInterval(500);
    connect(&m_uiTimer, &QTimer::timeout, this, [this]() {
        updateLinkPill();
        updateStatusBar();
    });
    m_uiTimer.start();

    QTimer::singleShot(0, this, [this, options]() { launch(options); });
}

MainWindow::~MainWindow()
{
    m_ctx->recorder->shutdown();
    m_ctx->link->close();
    m_ctx->sim->stop();
}

// ---------------------------------------------------------------------------
// Construction
// ---------------------------------------------------------------------------
void MainWindow::createServices()
{
    m_ctx = new AppContext(this);
    m_ctx->link = new RobotConnection(m_ctx);
    m_ctx->model = new RobotModel(m_ctx);
    m_ctx->history = new TelemetryHistory(m_ctx);
    m_ctx->model->setHistory(m_ctx->history);
    m_ctx->journal = new EventJournal(m_ctx);
    m_ctx->journal->setLogDirectory(AppPaths::journalDir());
    m_ctx->journal->attach(m_ctx->link, m_ctx->model);
    m_ctx->recorder = new SessionRecorder(m_ctx->link, m_ctx->model, m_ctx);
    m_ctx->recorder->setDirectory(AppPaths::sessionsDir());
    m_ctx->recorder->setEnabled(m_ctx->settings.recordSessions);
    m_ctx->sessions = new SessionStore(m_ctx);
    m_ctx->sessions->setDirectory(AppPaths::sessionsDir());
    m_ctx->program = new ProgramRunner(m_ctx->link, m_ctx->model, m_ctx);
    m_ctx->commissioning = new Commissioning(m_ctx->link, m_ctx->model, m_ctx);
    m_ctx->updater = new FirmwareUpdater(m_ctx);
    m_ctx->sim = new SimHost(m_ctx);
    m_notifier = new Notifier(this);
    m_notifier->setEnabled(m_ctx->settings.notifications);
    m_ctx->setProfile(ProfileStore::find(ProfileStore::lastUsedId()).value_or(ProfileStore::load().first()));
}

void MainWindow::createActions()
{
    m_ctx->actStart = new QAction(Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay),
                                  tr("Start cleaning"), this);
    m_ctx->actStart->setShortcut(QKeySequence(Qt::Key_F5));
    connect(m_ctx->actStart, &QAction::triggered, this, &MainWindow::requestStart);

    m_ctx->actPause = new QAction(Theme::icon(QStringLiteral("media-playback-pause"), QStyle::SP_MediaPause), tr("Pause"), this);
    m_ctx->actPause->setShortcut(QKeySequence(Qt::Key_F6));
    connect(m_ctx->actPause, &QAction::triggered, this, &MainWindow::requestPause);

    m_ctx->actStop = new QAction(Theme::icon(QStringLiteral("process-stop"), QStyle::SP_BrowserStop), tr("STOP"), this);
    // Window-wide, not application-wide: dialogs keep Esc for "close". Every page and widget of the main window
    // sends STOP on Esc (or the Pause/Break key).
    m_ctx->actStop->setShortcuts({QKeySequence(Qt::Key_Escape), QKeySequence(Qt::Key_Pause)});
    m_ctx->actStop->setShortcutContext(Qt::WindowShortcut);
    m_ctx->actStop->setToolTip(tr("Brake now, end the pass and clear recoverable faults (Esc)"));
    connect(m_ctx->actStop, &QAction::triggered, this, &MainWindow::requestStop);
    addAction(m_ctx->actStop);

    m_actConnect = new QAction(Theme::icon(QStringLiteral("network-connect"), QStyle::SP_DialogApplyButton), tr("Connect"), this);
    m_actConnect->setShortcut(QKeySequence(QStringLiteral("Ctrl+K")));
    connect(m_actConnect, &QAction::triggered, this, &MainWindow::toggleConnection);

    m_actRecord = new QAction(Theme::icon(QStringLiteral("media-record"), QStyle::SP_DialogYesButton), tr("Record everything"), this);
    m_actRecord->setCheckable(true);
    m_actRecord->setShortcut(QKeySequence(QStringLiteral("Ctrl+R")));
    m_actRecord->setToolTip(tr("Record the whole link to a file you can replay later. Cleaning runs are saved anyway."));
    connect(m_actRecord, &QAction::triggered, this, &MainWindow::toggleRecording);

    m_actSimulator = new QAction(Theme::iconAny({QStringLiteral("applications-science"), QStringLiteral("computer")},
                                                QStyle::SP_ComputerIcon),
                                 tr("Connect to the simulator"), this);
    connect(m_actSimulator, &QAction::triggered, this, &MainWindow::startSimulatorAndConnect);
}

void MainWindow::createMenus()
{
    QMenu *file = menuBar()->addMenu(tr("&File"));
    QAction *open = file->addAction(Theme::icon(QStringLiteral("document-open"), QStyle::SP_DialogOpenButton),
                                    tr("&Replay a recording…"), this, &MainWindow::openReplayDialog);
    open->setShortcut(QKeySequence::Open);
    file->addAction(m_actRecord);
    file->addAction(Theme::icon(QStringLiteral("folder-open"), QStyle::SP_DirOpenIcon), tr("Open the data folder"), this, []() {
        QDesktopServices::openUrl(QUrl::fromLocalFile(AppPaths::dataDir()));
    });
    file->addSeparator();
    QAction *quit = file->addAction(Theme::icon(QStringLiteral("application-exit"), QStyle::SP_DialogCloseButton), tr("&Quit"),
                                    this, &QWidget::close);
    quit->setShortcut(QKeySequence::Quit);

    QMenu *robot = menuBar()->addMenu(tr("&Robot"));
    robot->addAction(m_ctx->actStart);
    robot->addAction(m_ctx->actPause);
    robot->addAction(m_ctx->actStop);
    robot->addSeparator();
    robot->addAction(m_actConnect);
    robot->addAction(m_actSimulator);
    robot->addAction(Theme::icon(QStringLiteral("view-refresh"), QStyle::SP_BrowserReload), tr("Refresh firmware details"),
                     m_ctx->link, &RobotConnection::refreshHealth);
    robot->addSeparator();
    robot->addAction(Theme::icon(QStringLiteral("configure"), QStyle::SP_FileDialogDetailedView), tr("Robots…"), this,
                     [this]() { openSettings(1); });

    QMenu *view = menuBar()->addMenu(tr("&View"));
    view->setObjectName(QStringLiteral("viewMenu"));
    QAction *full = view->addAction(Theme::icon(QStringLiteral("view-fullscreen"), QStyle::SP_TitleBarMaxButton),
                                    tr("Full screen"), this, [this](bool on) {
                                        on ? showFullScreen() : showNormal();
                                    });
    full->setCheckable(true);
    full->setShortcut(QKeySequence::FullScreen);
    view->addSeparator();

    QMenu *settings = menuBar()->addMenu(tr("&Settings"));
    QAction *conf = settings->addAction(Theme::icon(QStringLiteral("configure"), QStyle::SP_FileDialogDetailedView),
                                        tr("Configure Control Center…"), this, [this]() { openSettings(0); });
    conf->setShortcut(QKeySequence::Preferences);

    QMenu *help = menuBar()->addMenu(tr("&Help"));
    help->addAction(Theme::icon(QStringLiteral("input-keyboard"), QStyle::SP_DialogHelpButton), tr("Keyboard shortcuts"),
                    this, &MainWindow::showShortcuts);
    help->addSeparator();
    help->addAction(Theme::appIcon(), tr("About A.R.C. Control Center"), this, &MainWindow::showAbout);
    help->addAction(tr("About Qt"), qApp, &QApplication::aboutQt);
}

void MainWindow::createToolBar()
{
    QToolBar *tb = addToolBar(tr("Main"));
    tb->setObjectName(QStringLiteral("mainToolbar"));
    tb->setMovable(false);
    tb->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    tb->setIconSize(QSize(22, 22));

    m_target = new QComboBox(tb);
    m_target->setMinimumWidth(300);
    m_target->setSizeAdjustPolicy(QComboBox::AdjustToContents);
    m_target->setToolTip(tr("Which robot to talk to"));
    tb->addWidget(m_target);
    tb->addAction(m_actConnect);
    tb->addSeparator();
    m_pill = new StatusPill(tb);
    tb->addWidget(m_pill);

    auto *spacer = new QWidget(tb);
    spacer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    tb->addWidget(spacer);
    tb->addAction(m_ctx->actStart);
    tb->addAction(m_ctx->actPause);
    tb->addSeparator();

    m_stopButton = new QToolButton(tb);
    // Not setDefaultAction(): that would swap the white glyph for the (red) theme icon.
    m_stopButton->setText(m_ctx->actStop->text());
    m_stopButton->setToolTip(m_ctx->actStop->toolTip());
    m_stopButton->setIcon(Theme::stopGlyph());
    connect(m_stopButton, &QToolButton::clicked, m_ctx->actStop, &QAction::trigger);
    connect(m_ctx->actStop, &QAction::changed, m_stopButton, [this]() { m_stopButton->setEnabled(m_ctx->actStop->isEnabled()); });
    m_stopButton->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_stopButton->setObjectName(QStringLiteral("stopButton"));
    m_stopButton->setMinimumWidth(120);
    m_stopButton->setStyleSheet(Theme::stopButtonStyle(QStringLiteral("QToolButton"), m_stopButton->objectName()));
    tb->addWidget(m_stopButton);
    populateTargets();
    connect(m_target, &QComboBox::activated, this, &MainWindow::onTargetActivated);
}

void MainWindow::createCentral()
{
    auto *central = new QWidget(this);
    auto *row = new QHBoxLayout(central);
    row->setContentsMargins(0, 0, 0, 0);
    row->setSpacing(0);

    // Sidebar
    auto *side = new QWidget(central);
    side->setFixedWidth(210);
    side->setAutoFillBackground(true);
    auto *sideCol = new QVBoxLayout(side);
    sideCol->setContentsMargins(10, 14, 10, 12);
    sideCol->setSpacing(10);
    auto *brand = new QHBoxLayout;
    auto *mark = new QLabel(side);
    mark->setPixmap(Theme::mark(30, Theme::text()));
    auto *name = new QLabel(tr("<b>A.R.C.</b><br><span style='font-size:small'>Control Center</span>"), side);
    brand->addWidget(mark);
    brand->addWidget(name, 1);
    sideCol->addLayout(brand);

    m_nav = new QListWidget(side);
    m_nav->setFrameShape(QFrame::NoFrame);
    m_nav->setIconSize(QSize(20, 20));
    m_nav->setSpacing(1);
    m_nav->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    m_nav->setAttribute(Qt::WA_MacShowFocusRect, false);
    QPalette np = m_nav->palette();
    np.setColor(QPalette::Base, np.color(QPalette::Window));
    m_nav->setPalette(np);
    sideCol->addWidget(m_nav, 1);
    m_navRobot = new QLabel(side);
    m_navRobot->setWordWrap(true);
    QPalette rp = m_navRobot->palette();
    rp.setColor(QPalette::WindowText, Theme::mutedText());
    m_navRobot->setPalette(rp);
    sideCol->addWidget(m_navRobot);
    row->addWidget(side);

    auto *divider = new QFrame(central);
    divider->setFrameShape(QFrame::VLine);
    divider->setFrameShadow(QFrame::Plain);
    QPalette dp = divider->palette();
    dp.setColor(QPalette::WindowText, Theme::frame());
    divider->setPalette(dp);
    row->addWidget(divider);

    auto *main = new QWidget(central);
    auto *col = new QVBoxLayout(main);
    col->setContentsMargins(0, 0, 0, 0);
    col->setSpacing(0);

    m_bar = new MessageBar(main);
    auto *barWrap = new QVBoxLayout;
    barWrap->setContentsMargins(18, 10, 18, 0);
    barWrap->addWidget(m_bar);
    col->addLayout(barWrap);
    m_barHide.setSingleShot(true);
    connect(&m_barHide, &QTimer::timeout, m_bar, &QWidget::hide);

    // Replay controls
    m_replayBar = new QWidget(main);
    auto *rb = new QHBoxLayout(m_replayBar);
    rb->setContentsMargins(18, 10, 18, 0);
    m_replayPlay = new QToolButton(m_replayBar);
    m_replayPlay->setIcon(Theme::icon(QStringLiteral("media-playback-pause"), QStyle::SP_MediaPause));
    m_replayPlay->setToolTip(tr("Play / pause the replay"));
    m_replaySlider = new QSlider(Qt::Horizontal, m_replayBar);
    m_replayTime = new QLabel(m_replayBar);
    m_replayTime->setFont(Theme::monoFont());
    m_replaySpeed = new QComboBox(m_replayBar);
    for (double s : {1.0, 2.0, 5.0, 10.0, 30.0, 100.0}) m_replaySpeed->addItem(tr("%1×").arg(s), s);
    m_replaySkip = new QCheckBox(tr("Skip quiet stretches"), m_replayBar);
    m_replaySkip->setChecked(true);
    auto *closeReplay = new QToolButton(m_replayBar);
    closeReplay->setText(tr("Close replay"));
    closeReplay->setIcon(Theme::icon(QStringLiteral("dialog-close"), QStyle::SP_DialogCloseButton));
    closeReplay->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    rb->addWidget(new QLabel(tr("<b>Replay</b>"), m_replayBar));
    rb->addWidget(m_replayPlay);
    rb->addWidget(m_replaySlider, 1);
    rb->addWidget(m_replayTime);
    rb->addWidget(m_replaySpeed);
    rb->addWidget(m_replaySkip);
    rb->addWidget(closeReplay);
    m_replayBar->hide();
    col->addWidget(m_replayBar);
    connect(m_replayPlay, &QToolButton::clicked, this, [this]() {
        if (ReplayTransport *r = m_ctx->link->replay()) r->isPlaying() ? r->pause() : r->play();
    });
    connect(m_replaySlider, &QSlider::sliderPressed, this, [this]() { m_replayDragging = true; });
    connect(m_replaySlider, &QSlider::sliderReleased, this, [this]() {
        m_replayDragging = false;
        if (ReplayTransport *r = m_ctx->link->replay()) r->seek(qint64(m_replaySlider->value()) * 100);
    });
    connect(m_replaySpeed, &QComboBox::currentIndexChanged, this, [this]() {
        if (ReplayTransport *r = m_ctx->link->replay()) r->setSpeed(m_replaySpeed->currentData().toDouble());
    });
    connect(m_replaySkip, &QCheckBox::toggled, this, [this](bool on) {
        if (ReplayTransport *r = m_ctx->link->replay()) r->setSkipGaps(on);
    });
    connect(closeReplay, &QToolButton::clicked, this, &MainWindow::disconnectRobot);

    m_stack = new QStackedWidget(main);
    col->addWidget(m_stack, 1);
    row->addWidget(main, 1);
    setCentralWidget(central);

    auto *sessions = new SessionsPage(m_ctx, m_stack);
    auto *simPage = new SimulatorPage(m_ctx, m_stack);
    struct PageDef {
        QString id;
        QString title;
        QStringList icons;
        QWidget *widget;
    };
    const QList<PageDef> pages = {
        {QStringLiteral("overview"), tr("Overview"), {QStringLiteral("go-home"), QStringLiteral("user-home")}, new OverviewPage(m_ctx, m_stack)},
        {QStringLiteral("telemetry"), tr("Telemetry"), {QStringLiteral("office-chart-line"), QStringLiteral("view-statistics")}, new TelemetryPage(m_ctx, m_stack)},
        {QStringLiteral("program"), tr("Program"), {QStringLiteral("chronometer"), QStringLiteral("view-calendar")}, new ProgramPage(m_ctx, m_stack)},
        {QStringLiteral("sessions"), tr("Runs"), {QStringLiteral("view-history"), QStringLiteral("document-open-recent")}, sessions},
        {QStringLiteral("journal"), tr("Journal"), {QStringLiteral("view-list-text"), QStringLiteral("text-x-generic")}, new JournalPage(m_ctx, m_stack)},
        {QStringLiteral("console"), tr("Console"), {QStringLiteral("utilities-terminal"), QStringLiteral("terminal")}, new ConsolePage(m_ctx, m_stack)},
        {QStringLiteral("commissioning"), tr("Commissioning"), {QStringLiteral("checkmark"), QStringLiteral("dialog-ok-apply")}, new CommissioningPage(m_ctx, m_stack)},
        {QStringLiteral("firmware"), tr("Firmware"), {QStringLiteral("system-software-update"), QStringLiteral("cpu")}, new FirmwarePage(m_ctx, m_stack)},
        {QStringLiteral("simulator"), tr("Simulator"), {QStringLiteral("applications-science"), QStringLiteral("computer")}, simPage},
    };
    QMenu *viewMenu = menuBar()->findChild<QMenu *>(QStringLiteral("viewMenu"));
    for (int i = 0; i < pages.size(); ++i) {
        const PageDef &p = pages[i];
        m_pages.insert(p.id, m_stack->addWidget(p.widget));
        auto *item = new QListWidgetItem(Theme::iconAny(p.icons, QStyle::SP_FileIcon), p.title, m_nav);
        item->setSizeHint(QSize(180, 34));
        item->setData(Qt::UserRole, p.id);
        if (viewMenu) {
            QAction *a = viewMenu->addAction(item->icon(), p.title, this, [this, id = p.id]() { showPage(id); });
            a->setShortcut(QKeySequence(QStringLiteral("Ctrl+%1").arg(i + 1)));
        }
    }
    connect(m_nav, &QListWidget::currentRowChanged, m_stack, &QStackedWidget::setCurrentIndex);
    m_nav->setCurrentRow(0);
    connect(sessions, &SessionsPage::replayRequested, this, &MainWindow::openReplay);
    connect(simPage, &SimulatorPage::connectRequested, this, &MainWindow::startSimulatorAndConnect);
}

void MainWindow::createStatusBar()
{
    m_sbLink = new QLabel(this);
    m_sbFirmware = new QLabel(this);
    m_sbRecord = new QLabel(this);
    m_sbAwake = new QLabel(this);
    m_sbAwake->setToolTip(tr("The computer is kept awake while the robot is cleaning."));
    statusBar()->addPermanentWidget(m_sbRecord);
    statusBar()->addPermanentWidget(m_sbAwake);
    statusBar()->addPermanentWidget(m_sbFirmware);
    statusBar()->addPermanentWidget(m_sbLink);
}

void MainWindow::createTray()
{
    if (!QSystemTrayIcon::isSystemTrayAvailable()) return;
    m_tray = new QSystemTrayIcon(trayIconFor(RobotState::Unknown, false), this);
    auto *menu = new QMenu(this);
    menu->addAction(tr("Show Control Center"), this, [this]() {
        showNormal();
        raise();
        activateWindow();
    });
    menu->addAction(m_ctx->actStop);
    menu->addSeparator();
    menu->addAction(tr("Quit"), this, &QWidget::close);
    m_tray->setContextMenu(menu);
    connect(m_tray, &QSystemTrayIcon::activated, this, [this](QSystemTrayIcon::ActivationReason r) {
        if (r == QSystemTrayIcon::Trigger) {
            if (isVisible() && !isMinimized() && isActiveWindow()) {
                showMinimized();
            } else {
                showNormal();
                raise();
                activateWindow();
            }
        }
    });
    m_tray->setVisible(m_ctx->settings.showTray);
    m_notifier->setTrayIcon(m_tray);
    updateTray();
}

void MainWindow::wire()
{
    RobotConnection *link = m_ctx->link;
    RobotModel *model = m_ctx->model;
    connect(link, &RobotConnection::telemetryReceived, model, &RobotModel::ingest);
    connect(link, &RobotConnection::historyReset, model, &RobotModel::reset);
    connect(link, &RobotConnection::targetChanged, this, [this]() {
        m_ctx->model->reset();
        const bool replay = m_ctx->link->hasTarget() && m_ctx->link->target().kind == ConnectionTarget::Kind::Replay;
        m_ctx->journal->setReplayMode(replay);
        m_ctx->recorder->setEnabled(m_ctx->settings.recordSessions && !replay);
        updateActions();
        updateReplayBar();
        populateTargets();
    });
    connect(link, &RobotConnection::statusChanged, this, [this](RobotConnection::Status s, const QString &) {
        updateActions();
        updateLinkPill();
        updateTray();
        const RobotModel *m = m_ctx->model;
        if (s == RobotConnection::Status::Reconnecting && m->hasTelemetry() && Protocol::isRunInProgress(m->state()))
            m_notifier->notify(tr("Link to the robot lost"),
                               tr("The robot was %1. It carries on by itself and returns home; the Control Center keeps "
                                  "reconnecting.").arg(Protocol::stateTitle(m->state()).toLower()),
                               Notifier::Urgency::Critical);
    });
    connect(link, &RobotConnection::refused, this, [this](const Refusal &r, qint64) {
        showToast(r.command == QLatin1String("?") ? tr("The robot did not understand a command (%1).").arg(r.reason)
                                                  : tr("The robot refused %1: %2").arg(r.command, r.reason),
                  Theme::Tone::Warning);
    });
    connect(link, &RobotConnection::linkMessage, this, [this](const QString &msg, bool err) {
        if (err) statusBar()->showMessage(msg, 6000);
    });
    connect(link, &RobotConnection::healthUpdated, this, &MainWindow::updateStatusBar);

    connect(model, &RobotModel::telemetryUpdated, this, [this]() {
        updateActions();
        updateTray();
    });
    connect(model, &RobotModel::stateChanged, this, &MainWindow::onStateChanged);
    connect(model, &RobotModel::faultsChanged, this, [this](int raised, int, int, qint64) {
        if (!raised) return;
        QStringList actions;
        for (const Protocol::FlagInfo &f : Protocol::faultFlags()) {
            if (raised & f.bit) actions << f.action;
        }
        m_notifier->notify(tr("Robot fault: %1").arg(Protocol::describeFaults(raised)), actions.join(QLatin1Char(' ')),
                           Notifier::Urgency::Critical);
    });
    connect(model, &RobotModel::warningsChanged, this, [this](int raised, int, int, qint64) {
        if (raised & arc::WARN_LOW_BATTERY)
            m_notifier->notify(tr("Battery low"), tr("The robot parks and will not start again until the pack is charged."));
    });
    connect(model, &RobotModel::strokeLearned, this, [this](double fwMm) {
        RobotProfile p = m_ctx->profile();
        const double real = fwMm * p.distanceScale;
        if (std::fabs(real - p.strokeMm) > 2.0 && !p.isTransient()) {
            p.strokeMm = real;
            ProfileStore::update(p);  // remember it for the next session; geometry is already live
        }
    });

    connect(m_ctx->recorder, &SessionRecorder::sessionStarted, m_ctx->sessions, &SessionStore::upsert);
    connect(m_ctx->recorder, &SessionRecorder::sessionStarted, this, [this]() { m_ctx->model->clearCoverage(); });
    connect(m_ctx->recorder, &SessionRecorder::sessionProgress, m_ctx->sessions, &SessionStore::upsert);
    connect(m_ctx->recorder, &SessionRecorder::sessionFinished, m_ctx->sessions, &SessionStore::upsert);
    connect(m_ctx->recorder, &SessionRecorder::sessionFinished, this, &MainWindow::onSessionFinished);
    connect(m_ctx->recorder, &SessionRecorder::manualRecordingChanged, this, [this](bool on) {
        m_actRecord->setChecked(on);
        updateStatusBar();
    });

    connect(m_ctx->program, &ProgramRunner::message, this, [this](const QString &text, int sev) {
        m_ctx->journal->add(sev == 3 ? JournalEntry::Severity::Error : sev == 2 ? JournalEntry::Severity::Warning
                            : sev == 1 ? JournalEntry::Severity::Good : JournalEntry::Severity::Info,
                            JournalEntry::Category::Program, text);
    });
    connect(m_ctx->program, &ProgramRunner::finished, this, [this](bool ok, const QString &summary) {
        m_notifier->notify(ok ? tr("Cleaning program finished") : tr("Cleaning program stopped"), summary);
        updateSleepInhibit();
    });
    connect(m_ctx->program, &ProgramRunner::phaseChanged, this, &MainWindow::updateSleepInhibit);
    connect(m_ctx->commissioning, &Commissioning::stepFinished, this, [this](const Commissioning::Step &s) {
        m_ctx->journal->add(s.status == Commissioning::Status::Passed ? JournalEntry::Severity::Good
                                                                      : JournalEntry::Severity::Warning,
                            JournalEntry::Category::Note,
                            tr("Commissioning: %1 %2 (%3)")
                                .arg(s.title, s.status == Commissioning::Status::Passed ? tr("passed") : tr("failed"), s.result));
    });
    connect(m_ctx->updater, &FirmwareUpdater::finished, this, [this](bool ok, const QString &msg) {
        m_ctx->journal->add(ok ? JournalEntry::Severity::Good : JournalEntry::Severity::Error, JournalEntry::Category::Firmware, msg);
        m_notifier->notify(ok ? tr("Firmware updated") : tr("Firmware update did not complete"), msg,
                           ok ? Notifier::Urgency::Normal : Notifier::Urgency::Critical);
        showToast(msg, ok ? Theme::Tone::Good : Theme::Tone::Danger);
    });

    connect(m_ctx->sim, &SimHost::started, this, [this](quint16) {
        if (!m_simPendingConnect) return;
        m_simPendingConnect = false;
        connectProfile(ProfileStore::simulatorProfile());
    });
    connect(m_ctx->sim, &SimHost::failed, this, [this](const QString &err) {
        m_simPendingConnect = false;
        showToast(tr("The simulator could not start: %1").arg(err), Theme::Tone::Danger);
    });
    connect(m_ctx->sim, &SimHost::stopped, this, [this]() {
        if (m_ctx->link->hasTarget() && m_ctx->link->target().kind == ConnectionTarget::Kind::Simulator) m_ctx->link->close();
    });

    connect(m_ctx, &AppContext::toast, this, &MainWindow::showToast);
    connect(m_ctx, &AppContext::pageRequested, this, &MainWindow::showPage);
    connect(m_ctx, &AppContext::profileChanged, this, [this]() {
        m_navRobot->setText(QStringLiteral("<b>%1</b><br>%2").arg(m_ctx->profile().name.toHtmlEscaped(),
                                                                 m_ctx->profile().summary().toHtmlEscaped()));
    });
    m_navRobot->setText(QStringLiteral("<b>%1</b><br>%2").arg(m_ctx->profile().name.toHtmlEscaped(),
                                                             m_ctx->profile().summary().toHtmlEscaped()));
}

void MainWindow::restoreLayout()
{
    QSettings s;
    restoreGeometry(s.value(QStringLiteral("window/geometry")).toByteArray());
    restoreState(s.value(QStringLiteral("window/state")).toByteArray());
}

void MainWindow::launch(const LaunchOptions &o)
{
    if (!o.page.isEmpty()) showPage(o.page);
    if (o.simulator) {
        startSimulatorAndConnect();
    } else if (!o.replay.isEmpty()) {
        openReplay(o.replay);
    } else if (!o.host.isEmpty() || !o.serial.isEmpty()) {
        RobotProfile p = m_ctx->profile().isSimulator() ? ProfileStore::load().first() : m_ctx->profile();
        if (!o.host.isEmpty()) {
            p.link = RobotProfile::Link::WiFi;
            p.host = o.host;
        } else {
            p.link = RobotProfile::Link::Serial;
            p.serialDevice = o.serial;
        }
        p.name += tr(" (command line)");
        p.id = QStringLiteral("cli");
        connectProfile(p);
    } else if (!o.noConnect && m_ctx->settings.connectOnLaunch) {
        if (ProfileStore::lastUsedId() == RobotProfile::simulatorId()) startSimulatorAndConnect();
        else connectProfile(m_ctx->profile());
    }
}

// ---------------------------------------------------------------------------
// Connections
// ---------------------------------------------------------------------------
void MainWindow::populateTargets()
{
    const QString current = m_ctx->link->hasTarget() ? m_ctx->link->target().profileId : m_ctx->profile().id;
    QSignalBlocker block(m_target);
    m_target->clear();
    for (const RobotProfile &p : ProfileStore::load()) {
        const QIcon ic = p.link == RobotProfile::Link::Serial
                             ? Theme::iconAny({QStringLiteral("drive-removable-media-usb"), QStringLiteral("usb")}, QStyle::SP_DriveFDIcon)
                             : Theme::iconAny({QStringLiteral("network-wireless"), QStringLiteral("network-wireless-symbolic")},
                                              QStyle::SP_DriveNetIcon);
        m_target->addItem(ic, QStringLiteral("%1 — %2").arg(p.name, p.summary()), targetData(TargetKind::Profile, p.id));
    }
    m_target->addItem(Theme::iconAny({QStringLiteral("applications-science"), QStringLiteral("computer")}, QStyle::SP_ComputerIcon),
                      tr("Simulator — on this computer"), targetData(TargetKind::Simulator, RobotProfile::simulatorId()));
    m_target->insertSeparator(m_target->count());
    m_target->addItem(Theme::icon(QStringLiteral("configure"), QStyle::SP_FileDialogDetailedView), tr("Manage robots…"),
                      targetData(TargetKind::Manage));
    for (int i = 0; i < m_target->count(); ++i) {
        if (targetId(m_target->itemData(i)) == current) {
            m_target->setCurrentIndex(i);
            return;
        }
    }
    if (m_ctx->link->hasTarget()) {
        // Command line or replay: not a saved robot, but it is what we are connected to.
        const ConnectionTarget &t = m_ctx->link->target();
        const QString where = t.kind == ConnectionTarget::Kind::Replay ? QFileInfo(t.file).fileName()
                              : t.kind == ConnectionTarget::Kind::Serial ? t.device : t.host;
        m_target->insertItem(0, Theme::icon(t.kind == ConnectionTarget::Kind::Replay ? QStringLiteral("media-playback-start")
                                                                                     : QStringLiteral("network-connect"),
                                            QStyle::SP_DriveNetIcon),
                             QStringLiteral("%1 — %2 · %3").arg(m_ctx->profile().name, t.kindName(), where),
                             targetData(TargetKind::Profile, t.profileId));
    }
    m_target->setCurrentIndex(0);
}

void MainWindow::onTargetActivated(int index)
{
    const QVariant d = m_target->itemData(index);
    const TargetKind k = targetKind(d);
    if (k == TargetKind::Manage) {
        populateTargets();
        openSettings(1);
        return;
    }
    const bool connected = m_ctx->link->hasTarget();
    if (k == TargetKind::Simulator) {
        if (connected) startSimulatorAndConnect();
        return;
    }
    const auto p = ProfileStore::find(targetId(d));
    if (!p) return;
    if (connected) connectProfile(*p);
    else m_ctx->setProfile(*p);
}

void MainWindow::toggleConnection()
{
    if (m_ctx->link->hasTarget()) {
        disconnectRobot();
        return;
    }
    const QVariant d = m_target->currentData();
    if (targetKind(d) == TargetKind::Simulator) {
        startSimulatorAndConnect();
        return;
    }
    if (const auto p = ProfileStore::find(targetId(d))) connectProfile(*p);
}

void MainWindow::connectProfile(const RobotProfile &profile)
{
    if (m_ctx->program->isActive()) m_ctx->program->abort(tr("Switched to another robot."));
    m_ctx->recorder->shutdown();
    m_ctx->setProfile(profile);
    if (profile.id != QLatin1String("cli")) ProfileStore::setLastUsedId(profile.id);
    ConnectionTarget t = profile.target();
    if (profile.isSimulator()) {
        t.kind = ConnectionTarget::Kind::Simulator;
        t.host = m_ctx->sim->address();
    }
    m_ctx->link->open(t);
    m_ctx->journal->add(JournalEntry::Severity::Info, JournalEntry::Category::Link,
                        tr("Connecting to %1 (%2)").arg(profile.name, profile.summary()));
    if (!profile.isSimulator() && m_ctx->sim->isRunning()) m_ctx->sim->stop();
}

void MainWindow::startSimulatorAndConnect()
{
    if (m_ctx->sim->isRunning()) {
        connectProfile(ProfileStore::simulatorProfile());
        return;
    }
    m_simPendingConnect = true;
    SimServer::Options o;
    o.railM = ProfileStore::simulatorProfile().strokeMm / 1000.0;
    m_ctx->sim->start(o);
    statusBar()->showMessage(tr("Starting the simulator…"), 3000);
}

void MainWindow::openReplayDialog()
{
    const QString start = AppPaths::recordingsDir();
    const QString path = QFileDialog::getOpenFileName(this, tr("Replay a recording"), start,
                                                      tr("A.R.C. recordings (*.jsonl);;All files (*)"));
    if (!path.isEmpty()) openReplay(path);
}

void MainWindow::openReplay(const QString &path)
{
    QString error;
    const auto rec = loadRecording(path, &error);
    if (!rec) {
        QMessageBox::warning(this, tr("Cannot replay"), tr("%1\n\n%2").arg(QFileInfo(path).fileName(), error));
        return;
    }
    if (m_ctx->program->isActive()) m_ctx->program->abort(tr("A recording was opened."));
    m_ctx->recorder->shutdown();
    RobotProfile p;
    p.id = QStringLiteral("replay");
    p.name = rec->header.value(QStringLiteral("robot")).toString(tr("Recording"));
    p.distanceScale = rec->header.value(QStringLiteral("distance_scale")).toDouble(1.0);
    const double stroke = rec->header.value(QStringLiteral("stroke_mm")).toDouble(900);
    p.strokeMm = stroke * p.distanceScale;
    p.railMm = p.strokeMm * 1.1;
    m_ctx->setProfile(p);
    ConnectionTarget t;
    t.kind = ConnectionTarget::Kind::Replay;
    t.file = path;
    t.label = QFileInfo(path).fileName();
    t.profileId = p.id;
    m_ctx->link->open(t);
    if (ReplayTransport *r = m_ctx->link->replay()) {
        r->setSpeed(m_replaySpeed->currentData().toDouble());
        r->setSkipGaps(m_replaySkip->isChecked());
        connect(r, &ReplayTransport::positionChanged, this, &MainWindow::updateReplayBar);
        connect(r, &ReplayTransport::playingChanged, this, &MainWindow::updateReplayBar);
    }
    showPage(QStringLiteral("overview"));
    updateReplayBar();
}

void MainWindow::disconnectRobot()
{
    if (m_ctx->program->isActive()) {
        if (QMessageBox::question(this, tr("Disconnect"), tr("A cleaning program is running. Disconnecting stops the program "
                                                             "(a pass under way carries on to home). Disconnect?"))
            != QMessageBox::Yes)
            return;
    }
    const bool wasSim = m_ctx->link->hasTarget() && m_ctx->link->target().kind == ConnectionTarget::Kind::Simulator;
    m_ctx->recorder->shutdown();
    m_ctx->link->close();
    if (wasSim) m_ctx->sim->stop();
    const auto p = ProfileStore::find(ProfileStore::lastUsedId());
    if (p) m_ctx->setProfile(*p);
}

// ---------------------------------------------------------------------------
// Robot commands
// ---------------------------------------------------------------------------
void MainWindow::requestStart()
{
    const RobotModel *m = m_ctx->model;
    const bool resume = m->state() == RobotState::Paused;
    if (m_ctx->settings.confirmStart && !resume) {
        QMessageBox box(QMessageBox::Question, tr("Start cleaning"),
                        tr("Start a cleaning pass on %1?").arg(m_ctx->profile().name), QMessageBox::Yes | QMessageBox::Cancel,
                        this);
        box.setInformativeText(tr("The carriage drives out to the front end-stop and back with the roller and air knife "
                                  "running. Keep hands clear. Esc stops it."));
        box.setDefaultButton(QMessageBox::Yes);
        auto *dontAsk = new QCheckBox(tr("Don't ask again"), &box);
        box.setCheckBox(dontAsk);
        if (box.exec() != QMessageBox::Yes) return;
        if (dontAsk->isChecked()) {
            m_ctx->settings.confirmStart = false;
            m_ctx->settings.save();
        }
    }
    m_ctx->send(Protocol::Cmd::start());
}

void MainWindow::requestPause()
{
    m_ctx->send(Protocol::Cmd::pause());
}

void MainWindow::requestStop()
{
    if (!m_ctx->link->canCommand()) {
        statusBar()->showMessage(tr("Not connected: Stop could not be sent."), 4000);
        return;
    }
    m_ctx->send(Protocol::Cmd::stop());
    statusBar()->showMessage(tr("STOP sent"), 3000);
}

void MainWindow::toggleRecording()
{
    SessionRecorder *rec = m_ctx->recorder;
    if (rec->isManualRecording()) {
        const QString path = rec->manualPath();
        rec->stopManualRecording();
        showToast(tr("Recording saved: %1").arg(path), Theme::Tone::Good);
        return;
    }
    QString error;
    if (!rec->startManualRecording(AppPaths::recordingsDir(), &error)) {
        m_actRecord->setChecked(false);
        showToast(tr("Could not start recording: %1").arg(error), Theme::Tone::Danger);
    }
}

// ---------------------------------------------------------------------------
// UI state
// ---------------------------------------------------------------------------
void MainWindow::showPage(const QString &id)
{
    const int idx = m_pages.value(id, -1);
    if (idx >= 0) m_nav->setCurrentRow(idx);
}

void MainWindow::updateActions()
{
    const RobotConnection *link = m_ctx->link;
    const RobotModel *m = m_ctx->model;
    const bool can = link->canCommand() && m->hasTelemetry();
    const bool paused = m->state() == RobotState::Paused;
    const QString blocker = m->startBlocker();
    m_ctx->actStart->setText(paused ? tr("Resume") : tr("Start cleaning"));
    m_ctx->actStart->setEnabled(can && blocker.isEmpty());
    m_ctx->actStart->setToolTip(!can ? tr("Connect to a robot first")
                                     : blocker.isEmpty() ? (paused ? tr("Resume the interrupted pass (F5)")
                                                                   : tr("Start a cleaning pass (F5)"))
                                                         : blocker);
    m_ctx->actPause->setEnabled(can && m->canPause());
    m_ctx->actPause->setToolTip(tr("Brake and hold; Start resumes (F6)"));
    m_ctx->actStop->setEnabled(link->canCommand());

    const bool connected = link->hasTarget();
    m_actConnect->setText(connected ? tr("Disconnect") : tr("Connect"));
    m_actConnect->setIcon(connected ? Theme::icon(QStringLiteral("network-disconnect"), QStyle::SP_DialogCancelButton)
                                    : Theme::icon(QStringLiteral("network-connect"), QStyle::SP_DialogApplyButton));
    m_actRecord->setEnabled(connected && link->target().kind != ConnectionTarget::Kind::Replay);
}

void MainWindow::updateLinkPill()
{
    const RobotConnection *link = m_ctx->link;
    const LinkStats &s = link->stats();
    using St = RobotConnection::Status;
    switch (link->status()) {
    case St::Disconnected:
        m_pill->setStatus(tr("Not connected"), Theme::Tone::Muted);
        break;
    case St::Connecting:
        m_pill->setStatus(tr("Connecting…"), Theme::Tone::Info, true);
        break;
    case St::Reconnecting:
        m_pill->setStatus(tr("Link lost · retrying"), Theme::Tone::Danger, true);
        break;
    case St::Stale:
        m_pill->setStatus(tr("No telemetry for %1 s").arg(link->lastFrameAgeMs() / 1000), Theme::Tone::Warning, true);
        break;
    case St::Live: {
        QString text = link->target().kind == ConnectionTarget::Kind::Replay ? tr("Replay") : tr("Live");
        if (link->target().kind != ConnectionTarget::Kind::Replay) text += tr(" · %1 Hz").arg(s.rateHz, 0, 'f', 0);
        if (s.rttMs >= 0) text += tr(" · %1 ms").arg(s.rttMs);
        if (m_ctx->model->hasTelemetry() && m_ctx->model->telemetry().rssi != 0)
            text += tr(" · %1 dBm").arg(m_ctx->model->telemetry().rssi);
        m_pill->setStatus(text, Theme::Tone::Good);
        break;
    }
    }
}

void MainWindow::updateStatusBar()
{
    const RobotConnection *link = m_ctx->link;
    m_sbLink->setText(link->hasTarget() && link->transport()
                          ? QStringLiteral("%1 · %2").arg(link->target().kindName(), link->transport()->endpoint())
                          : tr("No link"));
    if (const auto h = link->health()) {
        m_sbFirmware->setText(tr("Firmware %1%2").arg(h->firmware, h->ota == QLatin1String("trial") ? tr(" (trial)") : QString()));
        m_sbFirmware->show();
    } else {
        m_sbFirmware->hide();
    }
    const SessionRecorder *rec = m_ctx->recorder;
    if (rec->isManualRecording()) {
        m_sbRecord->setText(QStringLiteral("<span style='color:%1'>●</span> %2")
                                .arg(Theme::tone(Theme::Tone::Danger).name(),
                                     tr("REC %1 · %2 KB")
                                         .arg(Theme::formatDurationShort(QDateTime::currentMSecsSinceEpoch() - rec->manualStartedMs()))
                                         .arg(rec->manualBytes() / 1024)));
        m_sbRecord->show();
    } else if (rec->inSession()) {
        m_sbRecord->setText(tr("Saving this run"));
        m_sbRecord->show();
    } else {
        m_sbRecord->hide();
    }
    m_sbAwake->setText(tr("Kept awake"));
    m_sbAwake->setVisible(m_notifier->sleepInhibited());
}

void MainWindow::updateReplayBar()
{
    ReplayTransport *r = m_ctx->link->replay();
    m_replayBar->setVisible(r);
    if (!r) return;
    const qint64 dur = r->durationMs();
    m_replaySlider->setRange(0, int(dur / 100));
    if (!m_replayDragging) {
        QSignalBlocker b(m_replaySlider);
        m_replaySlider->setValue(int(r->positionMs() / 100));
    }
    m_replayTime->setText(QStringLiteral("%1 / %2").arg(Theme::formatDurationShort(r->positionMs()), Theme::formatDurationShort(dur)));
    m_replayPlay->setIcon(r->isPlaying() ? Theme::icon(QStringLiteral("media-playback-pause"), QStyle::SP_MediaPause)
                                         : Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay));
}

void MainWindow::updateTray()
{
    if (!m_tray) return;
    const RobotModel *m = m_ctx->model;
    const bool live = m_ctx->link->hasTarget() && m->hasTelemetry();
    if (live != m_trayLive || m->state() != m_trayState) {
        m_tray->setIcon(trayIconFor(m->state(), live));
        m_trayLive = live;
        m_trayState = m->state();
    }
    m_tray->setToolTip(live ? tr("%1: %2 · %3 V").arg(m_ctx->profile().name, Protocol::stateTitle(m->state()))
                                  .arg(m->telemetry().vBat, 0, 'f', 2)
                            : AppInfo::displayName());
}

void MainWindow::updateSleepInhibit()
{
    const RobotModel *m = m_ctx->model;
    const bool busy = (m->hasTelemetry() && Protocol::isRunInProgress(m->state())) || m_ctx->program->isActive();
    const bool want = busy && m_ctx->settings.inhibitSleep && m_ctx->link->target().kind != ConnectionTarget::Kind::Replay;
    m_notifier->setInhibitSleep(want, tr("The A.R.C. robot is cleaning"));
    updateStatusBar();
}

void MainWindow::showToast(const QString &text, Theme::Tone tone)
{
    if (tone == Theme::Tone::Warning || tone == Theme::Tone::Danger) {
        m_bar->clearActions();
        m_bar->addAction(tr("Journal"), [this]() { showPage(QStringLiteral("journal")); });
        m_bar->showMessage(text, tone);
        m_barHide.start(tone == Theme::Tone::Danger ? 20000 : 10000);
    } else {
        statusBar()->showMessage(text, 6000);
    }
}

void MainWindow::onStateChanged(RobotState from, RobotState to, qint64)
{
    updateSleepInhibit();
    if (from == RobotState::Cooldown && to == RobotState::Idle && !m_ctx->program->isActive())
        m_notifier->notify(tr("Ready to clean again"), tr("The roller has finished its thermal rest."));
    m_lastNotifiedState = to;
}

void MainWindow::onSessionFinished(const SessionSummary &s)
{
    if (m_ctx->program->isActive() && s.result == SessionSummary::Result::Completed) return;  // the program reports
    const Notifier::Urgency u = s.result == SessionSummary::Result::Fault || s.result == SessionSummary::Result::LinkLost
                                    ? Notifier::Urgency::Critical
                                    : Notifier::Urgency::Normal;
    m_notifier->notify(tr("Cleaning run: %1").arg(s.resultTitle()),
                       tr("%1, %2 m driven, %3 Wh. %4")
                           .arg(SessionStore::formatDuration(s.durationS()))
                           .arg(s.distanceDisplayMm() / 1000.0, 0, 'f', 2)
                           .arg(s.energyWh, 0, 'f', 2)
                           .arg(s.resultDetail),
                       u);
}

void MainWindow::openSettings(int tab)
{
    SettingsDialog dlg(m_ctx->settings, this);
    if (auto *tabs = dlg.findChild<QTabWidget *>()) tabs->setCurrentIndex(tab);
    const int result = dlg.exec();
    if (dlg.profilesChanged()) {
        populateTargets();
        if (const auto p = ProfileStore::find(m_ctx->profile().id)) m_ctx->setProfile(*p);
    }
    if (result != QDialog::Accepted) return;
    m_ctx->settings = dlg.settings();
    m_ctx->settings.save();
    m_notifier->setEnabled(m_ctx->settings.notifications);
    const bool replay = m_ctx->link->hasTarget() && m_ctx->link->target().kind == ConnectionTarget::Kind::Replay;
    m_ctx->recorder->setEnabled(m_ctx->settings.recordSessions && !replay);
    if (m_tray) m_tray->setVisible(m_ctx->settings.showTray);
    updateSleepInhibit();
}

void MainWindow::showShortcuts()
{
    QMessageBox::information(this, tr("Keyboard shortcuts"),
                             tr("<table cellpadding='4'>"
                                "<tr><td><b>Esc</b> or <b>Pause</b></td><td>STOP the robot (works from any page)</td></tr>"
                                "<tr><td><b>F5</b></td><td>Start cleaning, or resume</td></tr>"
                                "<tr><td><b>F6</b></td><td>Pause</td></tr>"
                                "<tr><td><b>Ctrl+K</b></td><td>Connect / disconnect</td></tr>"
                                "<tr><td><b>Ctrl+1 … Ctrl+9</b></td><td>Switch page</td></tr>"
                                "<tr><td><b>Ctrl+R</b></td><td>Record everything to a file</td></tr>"
                                "<tr><td><b>Ctrl+O</b></td><td>Replay a recording</td></tr>"
                                "<tr><td><b>F11</b></td><td>Full screen</td></tr>"
                                "</table>"));
}

void MainWindow::showAbout()
{
    QMessageBox box(this);
    box.setWindowTitle(tr("About A.R.C. Control Center"));
    box.setIconPixmap(Theme::appIcon().pixmap(96, 96));
    box.setText(tr("<h3>A.R.C. Control Center %1</h3>"
                   "<p>Operator station for the A.R.C. waterless PV-panel cleaning robot.</p>")
                    .arg(AppInfo::version()));
    box.setInformativeText(tr("<p>Built against robot firmware %1. Qt %2.</p>"
                              "<p>Data folder: %3</p>"
                              "<p>© 2026 Atharva Shinde. All rights reserved. For viewing and testing only: see LICENSE.</p>")
                               .arg(Protocol::builtAgainstFirmware(), QString::fromLatin1(qVersion()),
                                    AppPaths::dataDir().toHtmlEscaped()));
    box.exec();
}

// ---------------------------------------------------------------------------
// Window events
// ---------------------------------------------------------------------------
void MainWindow::closeEvent(QCloseEvent *event)
{
    const RobotModel *m = m_ctx->model;
    const bool running = m_ctx->link->hasTarget() && m->hasTelemetry() && Protocol::isMoving(m->state()) &&
                         m_ctx->link->target().kind == ConnectionTarget::Kind::WiFi;
    if (!m_quitting && (running || m_ctx->program->isActive() || m_ctx->updater->isBusy())) {
        QString why;
        if (m_ctx->updater->isBusy()) why = tr("A firmware update is being watched. The robot finishes it by itself.");
        else if (m_ctx->program->isActive()) why = tr("A cleaning program is running and stops when the Control Center closes. "
                                                      "A pass under way carries on to home.");
        else why = tr("The robot is cleaning. It carries on by itself and returns home.");
        if (QMessageBox::question(this, tr("Quit"), why + QStringLiteral("\n\n") + tr("Quit anyway?")) != QMessageBox::Yes) {
            event->ignore();
            return;
        }
    }
    m_quitting = true;
    QSettings s;
    s.setValue(QStringLiteral("window/geometry"), saveGeometry());
    s.setValue(QStringLiteral("window/state"), saveState());
    if (m_ctx->program->isActive()) m_ctx->program->abort(tr("The Control Center was closed."));
    m_ctx->recorder->shutdown();
    if (m_tray) m_tray->hide();
    event->accept();
}

void MainWindow::changeEvent(QEvent *event)
{
    if (event->type() == QEvent::PaletteChange || event->type() == QEvent::StyleChange) update();
    QMainWindow::changeEvent(event);
}

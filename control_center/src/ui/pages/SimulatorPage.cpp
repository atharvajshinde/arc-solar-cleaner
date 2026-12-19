#include "SimulatorPage.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QVBoxLayout>

#include "AppContext.h"
#include "RobotConnection.h"
#include "SimHost.h"
#include "widgets/Card.h"

SimulatorPage::SimulatorPage(AppContext *ctx, QWidget *parent)
    : QWidget(parent)
    , m_ctx(ctx)
{
    auto *outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    auto *scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    outer->addWidget(scroll);
    auto *content = new QWidget(scroll);
    scroll->setWidget(content);
    auto *col = new QVBoxLayout(content);
    col->setContentsMargins(18, 16, 18, 18);
    col->setSpacing(12);

    auto *introCard = new Card(tr("Simulator"), content);
    m_intro = new QLabel(tr("A virtual robot on this computer. It runs the firmware's own control logic (state machine, "
                            "safety supervisors, thermal rule, battery protection) against the carriage model the "
                            "firmware's unit tests use, and answers on the same WebSocket, /health and /update endpoints as "
                            "the ESP32. Use it to learn the Control Center, rehearse a demo, or see what each fault looks "
                            "like before it happens on the rail."),
                         introCard);
    m_intro->setWordWrap(true);
    introCard->body()->addWidget(m_intro);
    m_startBtn = new QPushButton(Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay),
                                 tr("Start the simulator and connect"), introCard);
    m_startBtn->setMinimumHeight(38);
    introCard->body()->addWidget(m_startBtn, 0, Qt::AlignLeft);
    m_truth = new QLabel(introCard);
    m_truth->setFont(Theme::monoFont());
    m_truth->setTextInteractionFlags(Qt::TextSelectableByMouse);
    introCard->body()->addWidget(m_truth);
    col->addWidget(introCard);

    m_controls = new QWidget(content);
    auto *grid = new QHBoxLayout(m_controls);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setSpacing(12);

    // World
    auto *world = new Card(tr("World"), m_controls);
    auto *wf = new QFormLayout;
    m_warp = new QComboBox(world);
    for (double w : {1.0, 2.0, 5.0, 10.0, 30.0, 60.0}) m_warp->addItem(tr("%1× real time").arg(w), w);
    m_warp->setToolTip(tr("Speeds the robot up: a 15-minute thermal rest takes 30 s at 30×."));
    wf->addRow(tr("Speed"), m_warp);
    auto *battRow = new QHBoxLayout;
    m_battery = new QSlider(Qt::Horizontal, world);
    m_battery->setRange(0, 100);
    m_batteryLabel = new QLabel(world);
    m_batteryLabel->setMinimumWidth(110);
    battRow->addWidget(m_battery, 1);
    battRow->addWidget(m_batteryLabel);
    wf->addRow(tr("Battery charge"), battRow);
    m_drain = new QCheckBox(tr("Drains with use"), world);
    m_drain->setChecked(true);
    wf->addRow(QString(), m_drain);
    m_rail = new QDoubleSpinBox(world);
    m_rail->setRange(0.3, 20.0);
    m_rail->setSingleStep(0.1);
    m_rail->setDecimals(2);
    m_rail->setSuffix(QStringLiteral(" m"));
    m_rail->setValue(1.0);
    wf->addRow(tr("Rail, stop to stop"), m_rail);
    world->body()->addLayout(wf);
    auto *place = new QHBoxLayout;
    auto *home = new QPushButton(tr("Put carriage home"), world);
    auto *mid = new QPushButton(tr("Put it mid-rail"), world);
    place->addWidget(home);
    place->addWidget(mid);
    world->body()->addLayout(place);
    auto *resets = new QHBoxLayout;
    auto *brown = new QPushButton(tr("Brown-out reset"), world);
    brown->setToolTip(tr("The ESP32 restarts as after a supply dip: it boots with UNEXPECTED_RESET latched."));
    auto *power = new QPushButton(tr("Power cycle"), world);
    resets->addWidget(brown);
    resets->addWidget(power);
    world->body()->addLayout(resets);
    auto *budget = new QPushButton(tr("Use up 14 of the roller's 15 minutes"), world);
    budget->setToolTip(tr("Shows the thermal rule: the next pass is cut short, the robot parks and rests."));
    world->body()->addWidget(budget);
    connect(budget, &QPushButton::clicked, this, [this]() {
        m_ctx->sim->setRollerDutyUsed(14 * 60 * 1000);
        m_ctx->notify(tr("Simulator: the roller has 1 minute of its budget left."), Theme::Tone::Info);
    });
    m_updateFails = new QCheckBox(tr("The next firmware update crashes on trial"), world);
    m_updateFails->setToolTip(tr("Shows the automatic roll-back on the Firmware page."));
    world->body()->addWidget(m_updateFails);
    world->body()->addStretch(1);
    grid->addWidget(world, 1);

    // Faults
    auto *faults = new Card(tr("Break something"), m_controls);
    faults->setSubtitle(tr("Each switch is a real failure. Watch which safety supervisor catches it."));
    struct Fault {
        QString label;
        QString tip;
        bool SimFaults::*field;
    };
    const QList<Fault> list = {
        {tr("Left bogie jammed"), tr("Expect DRIVE_STALL within about a second of starting."), &SimFaults::leftJammed},
        {tr("Right bogie jammed"), tr("The left side runs on: RACK_SKEW or DRIVE_STALL."), &SimFaults::rightJammed},
        {tr("Left encoder unplugged"), tr("No counts from the left: skew runs away, then RACK_SKEW."), &SimFaults::leftEncoderDead},
        {tr("Right encoder unplugged"), tr("No counts from the right."), &SimFaults::rightEncoderDead},
        {tr("Left motor wired backwards"), tr("The sides fight each other."), &SimFaults::leftMotorReversed},
        {tr("Front end-stop broken"), tr("The carriage reaches the far end and pushes: the edge current spike turns it."),
         &SimFaults::frontSwitchBroken},
        {tr("Rear end-stop broken"), tr("No home switch: the return ends on the current spike."), &SimFaults::rearSwitchBroken},
        {tr("Front end-stop stuck pressed"), tr("Both switches read pressed at home: LIMIT_CONFLICT."), &SimFaults::frontSwitchStuck},
        {tr("Weak brake (carriage slides)"), tr("Still moving after braking at the far end: DRIVE_STALL."), &SimFaults::brakeWeak},
        {tr("Current sensor fails"), tr("INA219 stops answering: INA219 fault at once."), &SimFaults::currentSensorFails},
    };
    auto *fg = new QGridLayout;
    for (int i = 0; i < list.size(); ++i) {
        auto *cb = new QCheckBox(list[i].label, faults);
        cb->setToolTip(list[i].tip);
        const auto field = list[i].field;
        connect(cb, &QCheckBox::toggled, this, [this, field](bool on) {
            m_faults.*field = on;
            pushFaults();
        });
        m_faultBoxes << cb;
        fg->addWidget(cb, i / 2, i % 2);
    }
    faults->body()->addLayout(fg);
    auto *df = new QFormLayout;
    auto *dragRow = new QHBoxLayout;
    m_drag = new QSlider(Qt::Horizontal, faults);
    m_drag->setRange(20, 100);
    m_drag->setValue(100);
    m_dragLabel = new QLabel(tr("none"), faults);
    m_dragLabel->setMinimumWidth(90);
    dragRow->addWidget(m_drag, 1);
    dragRow->addWidget(m_dragLabel);
    df->addRow(tr("Right side drag"), dragRow);
    auto *loadRow = new QHBoxLayout;
    m_load = new QSlider(Qt::Horizontal, faults);
    m_load->setRange(0, 2500);
    m_load->setSingleStep(50);
    m_load->setPageStep(250);
    m_loadLabel = new QLabel(tr("none"), faults);
    m_loadLabel->setMinimumWidth(90);
    loadRow->addWidget(m_load, 1);
    loadRow->addWidget(m_loadLabel);
    df->addRow(tr("Extra load"), loadRow);
    faults->body()->addLayout(df);
    auto *clearAll = new QPushButton(tr("Fix everything"), faults);
    faults->body()->addWidget(clearAll, 0, Qt::AlignLeft);
    faults->body()->addStretch(1);
    grid->addWidget(faults, 1);
    col->addWidget(m_controls);

    auto *logCard = new Card(tr("Simulated serial log"), content);
    m_log = new QPlainTextEdit(logCard);
    m_log->setReadOnly(true);
    m_log->setMaximumBlockCount(2000);
    m_log->setFont(Theme::monoFont(0.95));
    m_log->setMinimumHeight(160);
    logCard->body()->addWidget(m_log);
    col->addWidget(logCard, 1);

    SimHost *sim = ctx->sim;
    connect(m_startBtn, &QPushButton::clicked, this, [this]() {
        if (m_ctx->sim->isRunning()) {
            m_ctx->sim->stop();
        } else {
            Q_EMIT connectRequested();
        }
    });
    connect(sim, &SimHost::started, this, &SimulatorPage::refreshRunning);
    connect(sim, &SimHost::stopped, this, &SimulatorPage::refreshRunning);
    connect(sim, &SimHost::statusUpdated, this, &SimulatorPage::onStatus);
    connect(sim, &SimHost::logMessage, this, [this](const QString &line) { m_log->appendPlainText(line); });
    connect(m_warp, &QComboBox::currentIndexChanged, this, [this]() { m_ctx->sim->setWarp(m_warp->currentData().toDouble()); });
    connect(m_battery, &QSlider::sliderPressed, this, [this]() { m_batteryDragging = true; });
    connect(m_battery, &QSlider::sliderReleased, this, [this]() {
        m_batteryDragging = false;
        m_ctx->sim->setBatterySoc(m_battery->value() / 100.0);
    });
    connect(m_battery, &QSlider::valueChanged, this, [this](int v) {
        if (m_batteryDragging) m_batteryLabel->setText(tr("%1 %").arg(v));
    });
    connect(m_drain, &QCheckBox::toggled, this, [this](bool on) {
        m_faults.batteryDrains = on;
        pushFaults();
    });
    connect(m_rail, &QDoubleSpinBox::editingFinished, this, [this]() { m_ctx->sim->setRailLength(m_rail->value()); });
    connect(home, &QPushButton::clicked, this, [this]() { m_ctx->sim->placeCarriage(0.0); });
    connect(mid, &QPushButton::clicked, this, [this]() { m_ctx->sim->placeCarriage(m_rail->value() / 2); });
    connect(brown, &QPushButton::clicked, this, [this]() { m_ctx->sim->simulateReset(true); });
    connect(power, &QPushButton::clicked, this, [this]() { m_ctx->sim->simulateReset(false); });
    connect(m_updateFails, &QCheckBox::toggled, this, [this](bool on) { m_ctx->sim->setNextUpdateFails(on); });
    connect(m_drag, &QSlider::valueChanged, this, [this](int v) {
        m_faults.rightDrag = v / 100.0;
        m_dragLabel->setText(v >= 100 ? tr("none") : tr("%1 % slower").arg(100 - v));
        pushFaults();
    });
    connect(m_load, &QSlider::valueChanged, this, [this](int v) {
        m_faults.extraLoadMa = v;
        m_loadLabel->setText(v == 0 ? tr("none") : tr("+%1 mA").arg(v));
        pushFaults();
    });
    connect(clearAll, &QPushButton::clicked, this, [this]() {
        for (QCheckBox *cb : m_faultBoxes) {
            QSignalBlocker b(cb);
            cb->setChecked(false);
        }
        const bool drain = m_faults.batteryDrains;
        m_faults = SimFaults{};
        m_faults.batteryDrains = drain;
        {
            QSignalBlocker b1(m_drag), b2(m_load);
            m_drag->setValue(100);
            m_load->setValue(0);
        }
        m_dragLabel->setText(tr("none"));
        m_loadLabel->setText(tr("none"));
        pushFaults();
    });
    refreshRunning();
}

void SimulatorPage::pushFaults()
{
    m_ctx->sim->setFaults(m_faults);
}

void SimulatorPage::refreshRunning()
{
    const bool on = m_ctx->sim->isRunning();
    m_controls->setEnabled(on);
    m_startBtn->setText(on ? tr("Stop the simulator") : tr("Start the simulator and connect"));
    m_startBtn->setIcon(on ? Theme::icon(QStringLiteral("media-playback-stop"), QStyle::SP_MediaStop)
                           : Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay));
    if (!on) m_truth->setText(tr("Not running."));
    if (on) {
        pushFaults();
        m_ctx->sim->setWarp(m_warp->currentData().toDouble());
    }
}

void SimulatorPage::onStatus(const SimStatus &s)
{
    if (!m_batteryDragging) {
        QSignalBlocker b(m_battery);
        m_battery->setValue(qRound(s.soc * 100));
        m_batteryLabel->setText(tr("%1 % · %2 V").arg(qRound(s.soc * 100)).arg(s.packV, 0, 'f', 2));
    }
    if (!m_rail->hasFocus()) {
        QSignalBlocker b(m_rail);
        m_rail->setValue(s.railM);
    }
    m_truth->setText(tr("Truth: carriage at %1 m of %2 m, %3 m/s, skew %4 mm · %5 · %6 mA · up %7 s · %n client(s) · ws://%8/ws",
                        nullptr, s.clients)
                         .arg(s.carriageM, 0, 'f', 3)
                         .arg(s.railM, 0, 'f', 2)
                         .arg(s.speedMps, 0, 'f', 3)
                         .arg(s.skewM * 1000.0, 0, 'f', 1)
                         .arg(s.state)
                         .arg(s.currentMa, 0, 'f', 0)
                         .arg(s.uptimeMs / 1000)
                         .arg(m_ctx->sim->address()));
}

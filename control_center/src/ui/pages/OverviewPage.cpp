#include "OverviewPage.h"

#include <QAction>
#include <QComboBox>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QScrollArea>
#include <QSlider>
#include <QSpinBox>
#include <QVBoxLayout>

#include <cmath>

#include "AppContext.h"
#include "BatteryEstimator.h"
#include "Commissioning.h"
#include "ProgramRunner.h"
#include "Protocol.h"
#include "ReplayTransport.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "TelemetryHistory.h"
#include "widgets/Card.h"
#include "widgets/GantryView.h"
#include "widgets/MetricTile.h"
#include "widgets/StateBanner.h"
#include "widgets/StripChart.h"

using namespace Protocol::Limits;

namespace {

QLabel *mutedLabel(const QString &text, QWidget *parent)
{
    auto *l = new QLabel(text, parent);
    l->setWordWrap(true);
    QPalette p = l->palette();
    p.setColor(QPalette::WindowText, Theme::mutedText());
    l->setPalette(p);
    return l;
}

QPushButton *bigButton(QAction *action, QWidget *parent)
{
    auto *b = new QPushButton(action->icon(), action->text(), parent);
    b->setMinimumHeight(44);
    b->setIconSize(QSize(22, 22));
    b->setToolTip(action->toolTip());
    QObject::connect(b, &QPushButton::clicked, action, &QAction::trigger);
    QObject::connect(action, &QAction::changed, b, [b, action]() {
        b->setEnabled(action->isEnabled());
        if (b->objectName() != QLatin1String("overviewStop")) b->setIcon(action->icon());
        b->setText(action->text());
        b->setToolTip(action->toolTip());
    });
    b->setEnabled(action->isEnabled());
    return b;
}

}  // namespace

OverviewPage::OverviewPage(AppContext *ctx, QWidget *parent)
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

    m_banner = new StateBanner(content);
    col->addWidget(m_banner);

    m_gantry = new GantryView(content);
    col->addWidget(m_gantry);

    auto *tiles = new QGridLayout;
    tiles->setSpacing(10);
    m_battery = new MetricTile(tr("Battery"), content);
    m_current = new MetricTile(tr("Current"), content);
    m_power = new MetricTile(tr("Power"), content);
    m_speed = new MetricTile(tr("Drive speed"), content);
    m_skew = new MetricTile(tr("Rack skew"), content);
    m_duty = new MetricTile(tr("Roller duty"), content);
    const QList<MetricTile *> all = {m_battery, m_current, m_power, m_speed, m_skew, m_duty};
    for (int i = 0; i < all.size(); ++i) tiles->addWidget(all[i], 0, i);
    col->addLayout(tiles);

    auto *lower = new QHBoxLayout;
    lower->setSpacing(12);
    auto *left = new QVBoxLayout;
    left->setSpacing(12);
    left->addWidget(buildControls());
    left->addWidget(buildSetpoints());
    left->addStretch(1);
    auto *right = new QVBoxLayout;
    right->setSpacing(12);
    right->addWidget(buildAlerts());
    right->addWidget(buildMiniChart(), 1);
    lower->addLayout(left, 5);
    lower->addLayout(right, 6);
    col->addLayout(lower, 1);

    connect(ctx->model, &RobotModel::telemetryUpdated, this, &OverviewPage::refresh);
    connect(ctx->model, &RobotModel::modelReset, this, [this]() {
        m_setpointsInitialised = false;
        refresh();
    });
    connect(ctx->model, &RobotModel::setpointsReported, this, &OverviewPage::onSetpointsReported);
    connect(ctx->model, &RobotModel::geometryChanged, this, &OverviewPage::refresh);
    connect(ctx->model, &RobotModel::strokeLearned, this, &OverviewPage::refreshSetpointReadback);
    connect(ctx->link, &RobotConnection::statusChanged, this, &OverviewPage::refresh);
    connect(ctx->program, &ProgramRunner::progressChanged, this, &OverviewPage::refresh);
    m_clock.setInterval(1000);
    connect(&m_clock, &QTimer::timeout, this, &OverviewPage::refresh);
    m_clock.start();
    refresh();
}

QWidget *OverviewPage::buildControls()
{
    auto *card = new Card(tr("Cycle control"), this);
    auto *row = new QHBoxLayout;
    row->setSpacing(8);
    m_btnStart = bigButton(m_ctx->actStart, card);
    m_btnPause = bigButton(m_ctx->actPause, card);
    m_btnStop = bigButton(m_ctx->actStop, card);
    m_btnStop->setObjectName(QStringLiteral("overviewStop"));
    m_btnStop->setIcon(Theme::stopGlyph());
    m_btnStop->setStyleSheet(Theme::stopButtonStyle(QStringLiteral("QPushButton"), m_btnStop->objectName()));
    QFont bf = m_btnStart->font();
    bf.setBold(true);
    m_btnStart->setFont(bf);
    row->addWidget(m_btnStart, 3);
    row->addWidget(m_btnPause, 2);
    row->addWidget(m_btnStop, 3);
    card->body()->addLayout(row);
    m_blocker = mutedLabel(QString(), card);
    card->body()->addWidget(m_blocker);
    m_programLine = new QLabel(card);
    m_programLine->setWordWrap(true);
    m_programLine->hide();
    card->body()->addWidget(m_programLine);
    return card;
}

QWidget *OverviewPage::buildSetpoints()
{
    auto *card = new Card(tr("Setpoints"), this);
    m_presets = new QComboBox(card);
    m_presets->addItem(tr("Presets…"));
    m_presets->addItem(tr("Bench test: 20 % speed, blower off"), QPoint(20, 0));
    m_presets->addItem(tr("Gentle: 40 % speed, blower 80 %"), QPoint(40, 80));
    m_presets->addItem(tr("Heavy dust: 60 % speed, blower 100 %"), QPoint(60, 100));
    m_presets->addItem(tr("Light dust: 100 % speed, blower 70 %"), QPoint(100, 70));
    m_presets->addItem(tr("Full: 100 % speed, blower 100 %"), QPoint(100, 100));
    card->headerTrailing()->addWidget(m_presets);
    connect(m_presets, &QComboBox::activated, this, [this](int i) {
        const QPoint v = m_presets->itemData(i).toPoint();
        m_presets->setCurrentIndex(0);
        if (i == 0) return;
        m_speedSpin->setValue(v.x());
        m_blowerSpin->setValue(v.y());
        sendSpeed();
        sendBlower();
    });

    auto *grid = new QGridLayout;
    grid->setHorizontalSpacing(10);
    grid->setVerticalSpacing(8);
    grid->setColumnStretch(1, 1);

    m_speedSlider = new QSlider(Qt::Horizontal, card);
    m_speedSlider->setRange(SpeedMinPct, SpeedMaxPct);
    m_speedSpin = new QSpinBox(card);
    m_speedSpin->setRange(SpeedMinPct, SpeedMaxPct);
    m_speedSpin->setSuffix(QStringLiteral(" %"));
    m_speedMps = mutedLabel(QString(), card);
    m_speedMps->setMinimumWidth(80);
    grid->addWidget(new QLabel(tr("Traverse speed"), card), 0, 0);
    grid->addWidget(m_speedSlider, 0, 1);
    grid->addWidget(m_speedSpin, 0, 2);
    grid->addWidget(m_speedMps, 0, 3);

    m_blowerSlider = new QSlider(Qt::Horizontal, card);
    m_blowerSlider->setRange(0, 100);
    m_blowerSpin = new QSpinBox(card);
    m_blowerSpin->setRange(0, 100);
    m_blowerSpin->setSuffix(QStringLiteral(" %"));
    m_blowerSpin->setSpecialValueText(tr("off"));
    if (!HasBlower) {  // proto build: no air knife fitted
        m_blowerSlider->setEnabled(false);
        m_blowerSpin->setEnabled(false);
        m_blowerSpin->setValue(0);
        m_blowerSpin->setToolTip(tr("This robot has no blower (proto build)."));
    }
    grid->addWidget(new QLabel(tr("Air-knife blower"), card), 1, 0);
    grid->addWidget(m_blowerSlider, 1, 1);
    grid->addWidget(m_blowerSpin, 1, 2);

    m_travelSpin = new QSpinBox(card);
    m_travelSpin->setRange(0, TravelMaxLimitMm);
    m_travelSpin->setSingleStep(10);
    m_travelSpin->setSuffix(QStringLiteral(" mm"));
    m_travelSpin->setSpecialValueText(tr("off"));
    m_travelSpin->setToolTip(tr("Longest leg the robot may drive before it faults (a missed end-stop). "
                                "Set it to the stroke plus a margin. Counted in the robot's own encoder millimetres."));
    m_travelApply = new QPushButton(tr("Apply"), card);
    auto *travelRow = new QHBoxLayout;
    travelRow->addWidget(m_travelSpin, 1);
    travelRow->addWidget(m_travelApply);
    grid->addWidget(new QLabel(tr("Travel limit"), card), 2, 0);
    grid->addLayout(travelRow, 2, 1, 1, 2);
    card->body()->addLayout(grid);

    auto *hintRow = new QHBoxLayout;
    m_travelHint = mutedLabel(QString(), card);
    m_travelUse = new QPushButton(tr("Use suggestion"), card);
    m_travelUse->hide();
    hintRow->addWidget(m_travelHint, 1);
    hintRow->addWidget(m_travelUse);
    card->body()->addLayout(hintRow);
    m_readback = mutedLabel(QString(), card);
    card->body()->addWidget(m_readback);

    // Slider and spin box stay in step; the robot gets the value when the operator lets go.
    connect(m_speedSlider, &QSlider::valueChanged, m_speedSpin, &QSpinBox::setValue);
    connect(m_speedSpin, &QSpinBox::valueChanged, m_speedSlider, &QSlider::setValue);
    connect(m_speedSpin, &QSpinBox::valueChanged, this, [this](int v) {
        m_speedMps->setText(tr("%1 m/s").arg(NominalSpeedMps * v / 100.0 * m_ctx->model->distanceScale(), 0, 'f', 3));
        if (!m_speedSlider->isSliderDown()) m_speedDebounce.start();
    });
    connect(m_speedSlider, &QSlider::sliderReleased, this, &OverviewPage::sendSpeed);
    connect(m_blowerSlider, &QSlider::valueChanged, m_blowerSpin, &QSpinBox::setValue);
    connect(m_blowerSpin, &QSpinBox::valueChanged, m_blowerSlider, &QSlider::setValue);
    connect(m_blowerSpin, &QSpinBox::valueChanged, this, [this]() {
        if (!m_blowerSlider->isSliderDown()) m_blowerDebounce.start();
    });
    connect(m_blowerSlider, &QSlider::sliderReleased, this, &OverviewPage::sendBlower);
    m_speedDebounce.setSingleShot(true);
    m_speedDebounce.setInterval(500);
    connect(&m_speedDebounce, &QTimer::timeout, this, &OverviewPage::sendSpeed);
    m_blowerDebounce.setSingleShot(true);
    m_blowerDebounce.setInterval(500);
    connect(&m_blowerDebounce, &QTimer::timeout, this, &OverviewPage::sendBlower);
    connect(m_travelApply, &QPushButton::clicked, this, [this]() { applyTravelLimit(m_travelSpin->value()); });
    connect(m_travelUse, &QPushButton::clicked, this, [this]() {
        const int mm = Commissioning::recommendedTravelMax(m_ctx->model->position().strokeMm());
        m_travelSpin->setValue(mm);
        applyTravelLimit(mm);
    });

    m_speedSpin->blockSignals(true);
    m_speedSpin->setValue(100);
    m_speedSlider->setValue(100);
    m_speedSpin->blockSignals(false);
    m_speedMps->setText(tr("%1 m/s").arg(NominalSpeedMps, 0, 'f', 3));
    m_blowerSpin->blockSignals(true);
    m_blowerSpin->setValue(100);
    m_blowerSlider->setValue(100);
    m_blowerSpin->blockSignals(false);
    return card;
}

QWidget *OverviewPage::buildAlerts()
{
    m_alertsCard = new Card(tr("Faults and warnings"), this);
    m_clearFaults = new QPushButton(Theme::icon(QStringLiteral("edit-clear-all"), QStyle::SP_DialogResetButton),
                                    tr("Clear faults (Stop)"), m_alertsCard);
    m_clearFaults->hide();
    connect(m_clearFaults, &QPushButton::clicked, m_ctx->actStop, &QAction::trigger);
    m_alertsCard->headerTrailing()->addWidget(m_clearFaults);
    m_alertRows = new QVBoxLayout;
    m_alertRows->setSpacing(8);
    m_alertsCard->body()->addLayout(m_alertRows);
    return m_alertsCard;
}

QWidget *OverviewPage::buildMiniChart()
{
    auto *card = new Card(tr("Last minute"), this);
    m_chart = new StripChart(card);
    m_chart->setMinimumHeight(150);
    m_chart->setHistory(m_ctx->history);
    m_chart->setWindowMs(60000);
    m_chart->setShowLegend(false);
    const bool dark = Theme::isDark();
    const QColor amber = dark ? QColor(0xf6, 0x9b, 0x22) : QColor(0xd3, 0x6b, 0x00);
    const QColor blue = dark ? QColor(0x3d, 0xae, 0xe9) : QColor(0x29, 0x80, 0xb9);
    ChartLane current;
    current.title = tr("Current");
    current.unit = QStringLiteral("A");
    current.decimals = 2;
    current.minSpan = 0.5;
    current.fixedMin = 0.0;
    current.series = {{tr("I"), amber, [](const HistorySample &s) { return double(s.iA); }, false}};
    current.thresholds = {{EdgeSpikeMa / 1000.0, tr("edge 2.2 A"), Theme::Tone::Warning},
                          {OvercurrentMa / 1000.0, tr("trip 2.8 A"), Theme::Tone::Danger}};
    ChartLane volts;
    volts.title = tr("Battery");
    volts.unit = QStringLiteral("V");
    volts.decimals = 2;
    volts.minSpan = 0.4;
    volts.series = {{tr("V"), blue, [](const HistorySample &s) { return s.vBat > 5 ? double(s.vBat) : NAN; }, false}};
    volts.thresholds = {{BatteryLowV, tr("park %1 V").arg(BatteryLowV, 0, 'f', 1), Theme::Tone::Warning}};
    m_chart->setLanes({current, volts});
    card->body()->addWidget(m_chart, 1);
    return card;
}

void OverviewPage::sendSpeed()
{
    m_speedDebounce.stop();
    const int v = m_speedSpin->value();
    if (!m_ctx->link->canCommand() || v == m_ctx->model->telemetry().setSpeed) return;
    m_pendingSpeed = v;
    m_ctx->send(Protocol::Cmd::speed(v));
    refreshSetpointReadback();
}

void OverviewPage::sendBlower()
{
    m_blowerDebounce.stop();
    const int v = m_blowerSpin->value();
    if (!HasBlower || !m_ctx->link->canCommand() || v == m_ctx->model->telemetry().setBlower) return;
    m_pendingBlower = v;
    m_ctx->send(Protocol::Cmd::blower(v));
    refreshSetpointReadback();
}

void OverviewPage::applyTravelLimit(int mm)
{
    if (m_ctx->send(Protocol::Cmd::travelMax(mm)))
        m_ctx->notify(mm > 0 ? tr("Travel limit set to %1 mm").arg(mm) : tr("Travel limit switched off"), Theme::Tone::Info);
}

void OverviewPage::onSetpointsReported(int speed, int blower, int travelMax)
{
    // Follow the robot unless the operator is in the middle of changing a value.
    if (speed >= 0 && !m_speedSlider->isSliderDown() && !m_speedSpin->hasFocus() && !m_speedDebounce.isActive()) {
        if (m_pendingSpeed < 0 || m_pendingSpeed == speed || !m_setpointsInitialised) {
            QSignalBlocker b1(m_speedSpin), b2(m_speedSlider);
            m_speedSpin->setValue(speed);
            m_speedSlider->setValue(speed);
            m_speedMps->setText(tr("%1 m/s").arg(NominalSpeedMps * speed / 100.0 * m_ctx->model->distanceScale(), 0, 'f', 3));
            m_pendingSpeed = -1;
        }
    }
    if (blower >= 0 && !m_blowerSlider->isSliderDown() && !m_blowerSpin->hasFocus() && !m_blowerDebounce.isActive()) {
        if (m_pendingBlower < 0 || m_pendingBlower == blower || !m_setpointsInitialised) {
            QSignalBlocker b1(m_blowerSpin), b2(m_blowerSlider);
            m_blowerSpin->setValue(blower);
            m_blowerSlider->setValue(blower);
            m_pendingBlower = -1;
        }
    }
    if (travelMax >= 0 && (!m_travelSpin->hasFocus() || !m_setpointsInitialised)) m_travelSpin->setValue(travelMax);
    m_setpointsInitialised = true;
    refreshSetpointReadback();
}

void OverviewPage::refreshSetpointReadback()
{
    const RobotModel *m = m_ctx->model;
    if (!m->hasTelemetry()) {
        m_readback->setText(tr("The robot's stored setpoints appear here once it is connected."));
        m_travelHint->clear();
        m_travelUse->hide();
        return;
    }
    const Telemetry &t = m->telemetry();
    auto pct = [](int v) { return v < 0 ? tr("not reported") : tr("%1 %").arg(v); };
    QString travel = t.travelMax < 0 ? tr("not reported") : t.travelMax == 0 ? tr("off") : tr("%1 mm").arg(t.travelMax);
    QString pending;
    if (m_pendingSpeed >= 0 || m_pendingBlower >= 0) pending = tr(" · sending…");
    m_readback->setText(tr("Stored on the robot (kept after power-off): speed %1, blower %2, travel limit %3%4")
                            .arg(pct(t.setSpeed), pct(t.setBlower), travel, pending));

    if (m->position().strokeMeasured()) {
        const int rec = Commissioning::recommendedTravelMax(m->position().strokeMm());
        const bool scaled = std::fabs(m->distanceScale() - 1.0) > 0.01;
        m_travelHint->setText(scaled ? tr("Suggested %1 (robot mm) for the measured %2 mm stroke.")
                                           .arg(rec).arg(m->strokeDisplayMm(), 0, 'f', 0)
                                     : tr("Suggested %1 mm for the measured %2 mm stroke.")
                                           .arg(rec).arg(m->strokeDisplayMm(), 0, 'f', 0));
        m_travelUse->setVisible(t.travelMax != rec && m_ctx->link->canCommand());
    } else {
        m_travelHint->setText(tr("A suggested travel limit appears after the first full pass."));
        m_travelUse->hide();
    }
}

void OverviewPage::refreshAlerts()
{
    const RobotModel *m = m_ctx->model;
    const int fault = m->hasTelemetry() ? m->telemetry().fault : 0;
    const int warn = m->hasTelemetry() ? m->telemetry().warn : 0;
    const int key = (fault << 8) | warn | (m->hasTelemetry() ? 0x10000 : 0);
    if (key == m_alertKey) return;
    m_alertKey = key;
    while (QLayoutItem *item = m_alertRows->takeAt(0)) {
        delete item->widget();
        delete item;
    }
    m_clearFaults->setVisible(fault != 0);
    auto addRow = [this](Theme::Tone tone, const QString &title, const QString &detail) {
        auto *l = new QLabel(m_alertsCard);
        l->setWordWrap(true);
        l->setTextFormat(Qt::RichText);
        const QString color = Theme::tone(tone).name();
        l->setText(QStringLiteral("<span style='color:%1;font-weight:600'>●&nbsp;%2</span><br>%3")
                       .arg(color, title.toHtmlEscaped(), detail.toHtmlEscaped()));
        m_alertRows->addWidget(l);
    };
    if (!m->hasTelemetry()) {
        addRow(Theme::Tone::Muted, tr("No data"), tr("Faults and warnings show here while connected."));
        return;
    }
    for (const Protocol::FlagInfo &f : Protocol::faultFlags()) {
        if (fault & f.bit) addRow(Theme::Tone::Danger, f.title, f.detail + QLatin1Char(' ') + f.action);
    }
    for (const Protocol::FlagInfo &f : Protocol::warningFlags()) {
        if (warn & f.bit) addRow(Theme::Tone::Warning, f.title, f.detail + QLatin1Char(' ') + f.action);
    }
    if (!fault && !warn) addRow(Theme::Tone::Good, tr("All clear"), tr("No faults or warnings."));
}

void OverviewPage::refresh()
{
    const RobotModel *m = m_ctx->model;
    const RobotConnection *link = m_ctx->link;
    const bool has = m->hasTelemetry();
    const Telemetry &t = m->telemetry();

    // Banner
    if (!link->hasTarget()) {
        m_banner->setState(RobotState::Unknown, tr("Not connected"),
                           tr("Pick a robot or the built-in simulator in the toolbar, then press Connect."));
        m_banner->setElapsed({});
        m_banner->setChips({});
        m_banner->setStale(false);
    } else if (!has) {
        m_banner->setState(RobotState::Unknown, tr("Connecting…"),
                           link->target().kind == ConnectionTarget::Kind::WiFi
                               ? tr("Join the robot's Wi-Fi network (ARC_GANTRY_SCADA) if this takes more than a few "
                                    "seconds. The Control Center keeps retrying.")
                               : tr("Waiting for the first telemetry frame."));
        m_banner->setElapsed({});
        m_banner->setChips({});
        m_banner->setStale(false);
    } else {
        QStringList chips;
        if (Protocol::isCleaning(t.state)) {
            chips << tr("Roller on");
            if (t.setBlower > 0) chips << tr("Blower %1 %").arg(t.setBlower);
        }
        if (m_ctx->program->isActive())
            chips << tr("Program %1/%2").arg(m_ctx->program->currentCycle()).arg(m_ctx->program->program().cycles);
        if (link->target().kind == ConnectionTarget::Kind::Simulator) chips << tr("Simulator");
        if (link->target().kind == ConnectionTarget::Kind::Replay) chips << tr("Replay");
        QString desc = Protocol::stateDescription(t.state);
        if (t.state == RobotState::EStop && t.fault) desc = tr("Faults: %1. %2").arg(Protocol::describeFaults(t.fault), desc);
        if (t.state == RobotState::Cooldown && t.restS > 0)
            desc += tr(" Ready again at %1.").arg(Theme::formatClock(m->restEndsAtMs()));
        m_banner->setState(t.state, Protocol::stateTitle(t.state), desc);
        m_banner->setChips(chips);
        m_banner->setElapsed(tr("for %1").arg(Theme::formatDurationShort(m->stateDurationMs())));
        const RobotConnection::Status st = link->status();
        if (st == RobotConnection::Status::Reconnecting) {
            m_banner->setStale(true, Protocol::isRunInProgress(t.state)
                                         ? tr("Link lost. The robot carries on by itself and returns home.")
                                         : tr("Link lost, reconnecting."));
        } else if (st == RobotConnection::Status::Stale) {
            m_banner->setStale(true, tr("No telemetry for %1 s.").arg(link->lastFrameAgeMs() / 1000));
        } else {
            m_banner->setStale(false);
        }
    }

    // Rail view
    GantryView::Snapshot g;
    g.connected = has;
    g.known = m->position().known();
    g.fraction = m->position().fraction();
    g.positionMm = m->toDisplayMm(m->position().positionMm());
    g.strokeMm = m->strokeDisplayMm();
    g.strokeMeasured = m->position().strokeMeasured();
    g.state = t.state;
    g.frontPressed = has && t.frontLimit();
    g.rearPressed = has && t.rearLimit();
    g.skewMm = m->toDisplayMm(t.skewMm);
    g.rollerOn = has && Protocol::isCleaning(t.state);
    g.blowerPct = std::max(0, t.setBlower);
    g.direction = m->position().direction();
    g.speedMps = m->measuredSpeedMps();
    g.coverage = m->coverage();
    g.travelLimitFraction = t.travelMax > 0 && m->position().strokeMm() > 0 ? t.travelMax / m->position().strokeMm() : -1;
    m_gantry->setSnapshot(g);

    // Tiles
    if (!has) {
        for (MetricTile *tile : {m_battery, m_current, m_power, m_speed, m_skew, m_duty}) {
            tile->setInactive(true);
            tile->setCaption({});
        }
    } else {
        const BatteryEstimator &b = m->battery();
        if (!b.present()) {
            m_battery->setValue(tr("USB"));
            m_battery->setCaption(tr("No pack: the board runs from USB"));
            m_battery->setTone(Theme::Tone::Warning);
            m_battery->setBar(-1);
        } else {
            m_battery->setValue(QString::number(t.vBat, 'f', 2), QStringLiteral("V"));
            const double mins = b.minutesToLowBattery();
            QString cap = tr("≈ %1 %").arg(qRound(b.socPct()));
            if (mins >= 0 && Protocol::isMoving(t.state)) {
                cap += mins > 120 ? tr(" · over 2 h of driving") : tr(" · ≈ %1 min to park").arg(qRound(mins));
            }
            m_battery->setCaption(cap);
            m_battery->setTone((t.fault & arc::FAULT_UNDERVOLTAGE) ? Theme::Tone::Danger
                               : (t.warn & arc::WARN_LOW_BATTERY) || t.vBat < BatteryStartMinV ? Theme::Tone::Warning
                                                                                               : Theme::Tone::Good);
            m_battery->setBar(b.socPct() / 100.0,
                              {{BatteryEstimator::socFromPackVoltage(BatteryLowV) / 100.0, Theme::Tone::Warning},
                               {BatteryEstimator::socFromPackVoltage(BatteryCriticalV) / 100.0, Theme::Tone::Danger}});
        }

        const double amps = t.iMa / 1000.0;
        m_current->setValue(QString::number(amps, 'f', 2), QStringLiteral("A"));
        m_current->setCaption(tr("edge bump %1 A · trip %2 A").arg(EdgeSpikeMa / 1000.0, 0, 'f', 1)
                                  .arg(OvercurrentMa / 1000.0, 0, 'f', 1));
        m_current->setTone(t.iMa >= OvercurrentMa ? Theme::Tone::Danger
                           : t.iMa >= EdgeSpikeMa ? Theme::Tone::Warning : Theme::Tone::Neutral);
        m_current->setBar(t.iMa / OvercurrentMa, {{EdgeSpikeMa / OvercurrentMa, Theme::Tone::Warning}});

        m_power->setValue(QString::number(t.pW, 'f', 1), QStringLiteral("W"));
        m_power->setCaption(tr("%1 Wh since connecting").arg(m->energyWh(), 0, 'f', 2));
        m_power->setTone(Theme::Tone::Neutral);
        m_power->setBar(-1);

        m_speed->setValue(QString::number(t.speedPct), QStringLiteral("%"));
        m_speed->setCaption(t.setSpeed >= 0 ? tr("%1 m/s · set %2 %").arg(m->measuredSpeedMps(), 0, 'f', 3).arg(t.setSpeed)
                                            : tr("%1 m/s").arg(m->measuredSpeedMps(), 0, 'f', 3));
        m_speed->setTone(Theme::Tone::Neutral);
        m_speed->setBar(t.speedPct / 100.0, t.setSpeed > 0 ? QList<MetricTile::Mark>{{t.setSpeed / 100.0, Theme::Tone::Info}}
                                                           : QList<MetricTile::Mark>{});

        const double skew = std::fabs(t.skewMm);
        m_skew->setValue(QString::number(m->toDisplayMm(t.skewMm), 'f', 1), QStringLiteral("mm"));
        m_skew->setCaption(tr("left minus right · trips at %1").arg(m->toDisplayMm(SkewTripMm), 0, 'f', 0));
        m_skew->setTone((t.fault & arc::FAULT_RACK_SKEW) || skew > 0.8 * SkewTripMm ? Theme::Tone::Danger
                        : skew > 0.5 * SkewTripMm ? Theme::Tone::Warning : Theme::Tone::Neutral);
        m_skew->setBar(skew / SkewTripMm, {{0.5, Theme::Tone::Warning}});

        m_duty->setValue(Theme::formatDurationShort(qint64(t.dutyS) * 1000),
                         tr("of %1").arg(Theme::formatDurationShort(qint64(DutyBudgetS) * 1000)));
        if (t.restS > 0) {
            m_duty->setCaption(tr("resting, %1 left").arg(Theme::formatDurationShort(qint64(t.restS) * 1000)));
            m_duty->setTone(Theme::Tone::Warning);
        } else {
            m_duty->setCaption(tr("refills after %1 min of continuous rest").arg(RestRequiredS / 60));
            m_duty->setTone(t.dutyS > 0.8 * DutyBudgetS ? Theme::Tone::Warning : Theme::Tone::Neutral);
        }
        m_duty->setBar(double(t.dutyS) / DutyBudgetS, {{0.8, Theme::Tone::Warning}});
    }

    // Controls
    if (!has || !link->canCommand()) {
        m_blocker->setText(link->target().kind == ConnectionTarget::Kind::Replay
                               ? tr("Replaying a recording: commands are off.")
                               : tr("Connect to a robot to control it. Esc stops it at any time while connected."));
    } else {
        const QString blocker = m->startBlocker();
        if (t.state == RobotState::Paused) {
            m_blocker->setText((t.warn & arc::WARN_PARK_PENDING) ? tr("Paused. Start drives home (park pending).")
                                                                 : tr("Paused. Start resumes the interrupted pass."));
        } else if (Protocol::isMoving(t.state)) {
            m_blocker->setText(tr("Running. Pause holds the carriage; Stop (Esc) ends the pass and brakes."));
        } else if (blocker.isEmpty()) {
            m_blocker->setText(tr("Ready to clean. Keep hands clear of the carriage."));
        } else {
            m_blocker->setText(tr("Start not available: %1").arg(blocker));
        }
    }
    if (m_ctx->program->isActive()) {
        m_programLine->setText(tr("<b>Program:</b> %1").arg(m_ctx->program->statusText().toHtmlEscaped()));
        m_programLine->show();
    } else {
        m_programLine->hide();
    }

    refreshAlerts();
    if (!m_setpointsInitialised || !has) refreshSetpointReadback();
}

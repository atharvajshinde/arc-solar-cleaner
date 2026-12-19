#include "ProgramPage.h"

#include <QCheckBox>
#include <QDateTimeEdit>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QProgressBar>
#include <QPushButton>
#include <QSettings>
#include <QSpinBox>
#include <QTimer>
#include <QVBoxLayout>

#include "AppContext.h"
#include "ProgramRunner.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "SessionStore.h"
#include "widgets/Card.h"

ProgramPage::ProgramPage(AppContext *ctx, QWidget *parent)
    : QWidget(parent)
    , m_ctx(ctx)
{
    auto *row = new QHBoxLayout(this);
    row->setContentsMargins(18, 16, 18, 18);
    row->setSpacing(12);

    // --- Program form -------------------------------------------------------
    auto *form = new Card(tr("Cleaning program"), this);
    form->setSubtitle(tr("The Control Center starts each pass for you and waits out the roller's %1-minute thermal "
                         "rest when it is needed. Keep this computer connected while it runs.")
                          .arg(Protocol::Limits::RestRequiredS / 60));
    auto *fl = new QFormLayout;
    fl->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_cycles = new QSpinBox(form);
    m_cycles->setRange(1, 99);
    m_cycles->setSuffix(tr(" passes"));
    fl->addRow(tr("Passes (out and back)"), m_cycles);

    auto *whenRow = new QHBoxLayout;
    m_atTime = new QCheckBox(tr("Start at"), form);
    m_when = new QDateTimeEdit(form);
    m_when->setCalendarPopup(true);
    m_when->setDisplayFormat(QStringLiteral("ddd d MMM yyyy  HH:mm"));
    QDateTime next = QDateTime::currentDateTime().addSecs(3600);
    next.setTime(QTime(next.time().hour(), 0));
    m_when->setDateTime(next);
    m_when->setEnabled(false);
    whenRow->addWidget(m_atTime);
    whenRow->addWidget(m_when, 1);
    fl->addRow(tr("When"), whenRow);
    m_waitRest = new QCheckBox(tr("Wait for the roller's thermal rest when needed"), form);
    m_waitRest->setChecked(true);
    fl->addRow(QString(), m_waitRest);
    m_applySet = new QCheckBox(tr("Set speed and blower before each pass"), form);
    m_applySet->setChecked(true);
    fl->addRow(QString(), m_applySet);
    m_speed = new QSpinBox(form);
    m_speed->setRange(Protocol::Limits::SpeedMinPct, Protocol::Limits::SpeedMaxPct);
    m_speed->setSuffix(QStringLiteral(" %"));
    m_speed->setValue(100);
    fl->addRow(tr("Traverse speed"), m_speed);
    m_blower = new QSpinBox(form);
    m_blower->setRange(0, 100);
    m_blower->setSuffix(QStringLiteral(" %"));
    m_blower->setValue(100);
    fl->addRow(tr("Air-knife blower"), m_blower);
    form->body()->addLayout(fl);

    m_estimate = new QLabel(form);
    m_estimate->setWordWrap(true);
    form->body()->addWidget(m_estimate);

    auto *buttons = new QHBoxLayout;
    m_run = new QPushButton(Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay), tr("Run program"), form);
    m_run->setMinimumHeight(38);
    m_abort = new QPushButton(Theme::icon(QStringLiteral("process-stop"), QStyle::SP_BrowserStop), tr("Cancel program"), form);
    m_abort->setMinimumHeight(38);
    m_abort->setToolTip(tr("Stops the program. A pass already under way carries on to home; press Stop to halt the robot."));
    buttons->addWidget(m_run, 1);
    buttons->addWidget(m_abort, 1);
    form->body()->addLayout(buttons);
    form->body()->addStretch(1);
    row->addWidget(form, 5);

    // --- Status -------------------------------------------------------------
    auto *statusCard = new Card(tr("Status"), this);
    m_phase = new QLabel(statusCard);
    m_phase->setFont(Theme::scaledFont(1.35, true));
    m_status = new QLabel(statusCard);
    m_status->setWordWrap(true);
    m_progress = new QProgressBar(statusCard);
    m_progress->setTextVisible(true);
    m_next = new QLabel(statusCard);
    m_next->setWordWrap(true);
    statusCard->body()->addWidget(m_phase);
    statusCard->body()->addWidget(m_status);
    statusCard->body()->addWidget(m_progress);
    statusCard->body()->addWidget(m_next);
    statusCard->body()->addWidget(new QLabel(tr("Program log"), statusCard));
    m_log = new QListWidget(statusCard);
    m_log->setAlternatingRowColors(true);
    statusCard->body()->addWidget(m_log, 1);
    row->addWidget(statusCard, 6);

    QSettings s;
    m_cycles->setValue(s.value(QStringLiteral("program/cycles"), 2).toInt());
    m_waitRest->setChecked(s.value(QStringLiteral("program/waitRest"), true).toBool());
    m_speed->setValue(s.value(QStringLiteral("program/speed"), 100).toInt());
    m_blower->setValue(s.value(QStringLiteral("program/blower"), 100).toInt());

    connect(m_atTime, &QCheckBox::toggled, m_when, &QWidget::setEnabled);
    for (QSpinBox *sb : {m_cycles, m_speed, m_blower}) connect(sb, &QSpinBox::valueChanged, this, &ProgramPage::updateEstimate);
    connect(m_waitRest, &QCheckBox::toggled, this, &ProgramPage::updateEstimate);
    connect(m_applySet, &QCheckBox::toggled, this, [this](bool on) {
        m_speed->setEnabled(on);
        m_blower->setEnabled(on);
        updateEstimate();
    });
    connect(m_run, &QPushButton::clicked, this, &ProgramPage::start);
    connect(m_abort, &QPushButton::clicked, this, [this]() { m_ctx->program->abort(tr("Cancelled from the Program page.")); });
    connect(ctx->program, &ProgramRunner::progressChanged, this, &ProgramPage::updateStatus);
    connect(ctx->program, &ProgramRunner::message, this, [this](const QString &text, int sev) {
        auto *item = new QListWidgetItem(QStringLiteral("%1  %2").arg(Theme::formatClock(QDateTime::currentMSecsSinceEpoch()), text));
        const Theme::Tone tone = sev == 3 ? Theme::Tone::Danger : sev == 2 ? Theme::Tone::Warning
                                 : sev == 1 ? Theme::Tone::Good : Theme::Tone::Neutral;
        if (tone != Theme::Tone::Neutral) item->setForeground(Theme::tone(tone));
        m_log->addItem(item);
        m_log->scrollToBottom();
    });
    connect(ctx->model, &RobotModel::strokeLearned, this, &ProgramPage::updateEstimate);
    connect(ctx->model, &RobotModel::geometryChanged, this, &ProgramPage::updateEstimate);
    connect(ctx->link, &RobotConnection::statusChanged, this, &ProgramPage::updateStatus);
    auto *tick = new QTimer(this);
    tick->setInterval(1000);
    connect(tick, &QTimer::timeout, this, &ProgramPage::updateStatus);
    tick->start();
    updateEstimate();
    updateStatus();
}

CleaningProgram ProgramPage::programFromForm() const
{
    CleaningProgram p;
    p.cycles = m_cycles->value();
    p.startAtTime = m_atTime->isChecked();
    p.startAt = m_when->dateTime();
    p.waitForCooldown = m_waitRest->isChecked();
    p.applySetpoints = m_applySet->isChecked();
    p.speedPct = m_speed->value();
    p.blowerPct = m_blower->value();
    if (!p.applySetpoints && m_ctx->model->hasTelemetry() && m_ctx->model->telemetry().setSpeed > 0)
        p.speedPct = m_ctx->model->telemetry().setSpeed;
    return p;
}

void ProgramPage::updateEstimate()
{
    const RobotModel *m = m_ctx->model;
    const CleaningProgram p = programFromForm();
    const int duty = m->hasTelemetry() ? m->telemetry().dutyS : 0;
    const ProgramRunner::Estimate e = ProgramRunner::estimate(p, m->position().strokeMm(), duty);
    if (e.cycleS <= 0) {
        m_estimate->setText(tr("Connect to estimate how long the program takes."));
        return;
    }
    QString text = tr("<b>About %1</b> in total: each pass takes about %2")
                       .arg(SessionStore::formatDuration(e.totalS), SessionStore::formatDuration(e.cycleS));
    if (!m->position().strokeMeasured()) text += tr(" (stroke not measured yet, so this is rough)");
    text += QStringLiteral(". ");
    if (e.rests > 0) {
        text += tr("Includes %n thermal rest(s) of %1 minutes.", nullptr, e.rests).arg(Protocol::Limits::RestRequiredS / 60);
        if (!p.waitForCooldown) text += tr(" <span style='color:%1'>Without waiting for the rest, the program will stop early.</span>")
                                            .arg(Theme::tone(Theme::Tone::Warning).name());
    } else {
        text += tr("Fits within the roller's %1-minute budget.").arg(Protocol::Limits::DutyBudgetS / 60);
    }
    m_estimate->setText(text);
}

void ProgramPage::start()
{
    const CleaningProgram p = programFromForm();
    QSettings s;
    s.setValue(QStringLiteral("program/cycles"), p.cycles);
    s.setValue(QStringLiteral("program/waitRest"), p.waitForCooldown);
    s.setValue(QStringLiteral("program/speed"), m_speed->value());
    s.setValue(QStringLiteral("program/blower"), m_blower->value());
    QString error;
    if (!m_ctx->program->start(p, &error)) {
        m_ctx->notify(tr("Program not started: %1").arg(error), Theme::Tone::Warning);
        return;
    }
    m_log->clear();
}

void ProgramPage::updateStatus()
{
    const ProgramRunner *pr = m_ctx->program;
    const bool active = pr->isActive();
    m_run->setEnabled(!active && m_ctx->link->canCommand());
    m_abort->setEnabled(active);
    for (QWidget *w : std::initializer_list<QWidget *>{m_cycles, m_atTime, m_waitRest, m_applySet}) w->setEnabled(!active);
    m_when->setEnabled(!active && m_atTime->isChecked());
    m_speed->setEnabled(!active && m_applySet->isChecked());
    m_blower->setEnabled(!active && m_applySet->isChecked());

    m_phase->setText(ProgramRunner::phaseName(pr->phase()));
    QPalette pal = m_phase->palette();
    const ProgramRunner::Phase ph = pr->phase();
    pal.setColor(QPalette::WindowText, ph == ProgramRunner::Phase::Finished ? Theme::tone(Theme::Tone::Good)
                                       : ph == ProgramRunner::Phase::Aborted ? Theme::tone(Theme::Tone::Warning)
                                       : active ? Theme::tone(Theme::Tone::Info) : Theme::text());
    m_phase->setPalette(pal);
    m_status->setText(pr->statusText().isEmpty() ? tr("Set the program on the left and press Run.") : pr->statusText());
    const int total = std::max(1, pr->program().cycles);
    m_progress->setRange(0, total);
    m_progress->setValue(std::min(total, pr->completedCycles()));
    m_progress->setFormat(tr("%1 of %2 passes").arg(pr->completedCycles()).arg(total));
    m_progress->setVisible(ph != ProgramRunner::Phase::Idle);

    const qint64 at = pr->nextActionAtMs();
    if (active && at > 0) {
        const qint64 left = at - QDateTime::currentMSecsSinceEpoch();
        m_next->setText(ph == ProgramRunner::Phase::WaitingForStart
                            ? tr("First pass in %1 (at %2).").arg(SessionStore::formatDuration(left / 1000.0), Theme::formatClock(at))
                            : tr("Next pass in about %1 (at %2), when the roller has rested.")
                                  .arg(SessionStore::formatDuration(left / 1000.0), Theme::formatClock(at)));
        m_next->show();
    } else {
        m_next->hide();
    }
}

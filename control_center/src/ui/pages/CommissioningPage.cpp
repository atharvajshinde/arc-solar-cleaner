#include "CommissioningPage.h"

#include <QDesktopServices>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPushButton>
#include <QScrollArea>
#include <QUrl>
#include <QVBoxLayout>

#include <cmath>

#include "AppContext.h"
#include "AppPaths.h"
#include "Commissioning.h"
#include "ReportBuilder.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "widgets/Card.h"

namespace {

// Round status mark: ring (waiting), tick (passed), cross (failed), dash (skipped).
class StatusMark : public QWidget
{
public:
    StatusMark(Commissioning::Status s, QWidget *parent)
        : QWidget(parent)
        , m_s(s)
    {
        setFixedSize(26, 26);
    }

protected:
    void paintEvent(QPaintEvent *) override
    {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const QRectF r(3, 3, 20, 20);
        QColor c = Theme::mutedText();
        if (m_s == Commissioning::Status::Passed) c = Theme::tone(Theme::Tone::Good);
        if (m_s == Commissioning::Status::Failed) c = Theme::tone(Theme::Tone::Danger);
        if (m_s == Commissioning::Status::Waiting) {
            p.setPen(QPen(c, 2));
            p.setBrush(Qt::NoBrush);
            p.drawEllipse(r);
            return;
        }
        p.setPen(Qt::NoPen);
        p.setBrush(c);
        p.drawEllipse(r);
        p.setPen(QPen(Qt::white, 2.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        if (m_s == Commissioning::Status::Passed) {
            p.drawPolyline(QPolygonF{QPointF(8.5, 13.5), QPointF(11.8, 16.8), QPointF(17.8, 9.8)});
        } else if (m_s == Commissioning::Status::Failed) {
            p.drawLine(QPointF(9.5, 9.5), QPointF(16.5, 16.5));
            p.drawLine(QPointF(16.5, 9.5), QPointF(9.5, 16.5));
        } else {
            p.drawLine(QPointF(9, 13), QPointF(17, 13));
        }
    }

private:
    Commissioning::Status m_s;
};

QLabel *muted(const QString &t, QWidget *parent)
{
    auto *l = new QLabel(t, parent);
    l->setWordWrap(true);
    QPalette p = l->palette();
    p.setColor(QPalette::WindowText, Theme::mutedText());
    l->setPalette(p);
    return l;
}

}  // namespace

CommissioningPage::CommissioningPage(AppContext *ctx, QWidget *parent)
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
    auto *row = new QHBoxLayout(content);
    row->setContentsMargins(18, 16, 18, 18);
    row->setSpacing(12);
    row->addWidget(buildChecklist(), 6);
    auto *right = new QVBoxLayout;
    right->setSpacing(12);
    right->addWidget(buildCalibration());
    right->addWidget(buildTravel());
    right->addStretch(1);
    row->addLayout(right, 5);

    connect(ctx->commissioning, &Commissioning::changed, this, &CommissioningPage::rebuildSteps);
    connect(ctx->commissioning, &Commissioning::measurementChanged, this, &CommissioningPage::refreshCalibration);
    connect(ctx->model, &RobotModel::strokeLearned, this, &CommissioningPage::refreshCalibration);
    connect(ctx->model, &RobotModel::geometryChanged, this, &CommissioningPage::refreshCalibration);
    connect(ctx->model, &RobotModel::strokeLearned, this, &CommissioningPage::refreshTravel);
    connect(ctx->model, &RobotModel::setpointsReported, this, &CommissioningPage::refreshTravel);
    connect(ctx->link, &RobotConnection::statusChanged, this, &CommissioningPage::rebuildSteps);
    rebuildSteps();
    refreshCalibration();
    refreshTravel();
}

QWidget *CommissioningPage::buildChecklist()
{
    auto *card = new Card(tr("First bench test"), this);
    card->setSubtitle(tr("Work through these with the robot on the bench. Each check ticks itself off as soon as the "
                         "robot reports it. Nothing here moves the robot except the drive test."));
    auto *exportBtn = new QPushButton(Theme::icon(QStringLiteral("application-pdf"), QStyle::SP_DialogSaveButton),
                                      tr("Save record…"), card);
    exportBtn->setToolTip(tr("Save a dated PDF of the results, for your records or a buyer."));
    auto *reset = new QPushButton(Theme::icon(QStringLiteral("view-refresh"), QStyle::SP_BrowserReload), tr("Start over"), card);
    card->headerTrailing()->addWidget(reset);
    card->headerTrailing()->addWidget(exportBtn);
    connect(exportBtn, &QPushButton::clicked, this, &CommissioningPage::exportRecord);
    connect(reset, &QPushButton::clicked, m_ctx->commissioning, &Commissioning::reset);
    m_progress = new QLabel(card);
    card->body()->addWidget(m_progress);
    m_steps = new QVBoxLayout;
    m_steps->setSpacing(4);
    card->body()->addLayout(m_steps);
    card->body()->addStretch(1);
    return card;
}

void CommissioningPage::rebuildSteps()
{
    while (QLayoutItem *item = m_steps->takeAt(0)) {
        delete item->widget();
        delete item;
    }
    Commissioning *c = m_ctx->commissioning;
    const QList<Commissioning::Step> &steps = c->steps();
    m_progress->setText(tr("<b>%1 of %2</b> checks passed").arg(c->passedCount()).arg(steps.size()));
    bool firstOpenSeen = false;
    for (const Commissioning::Step &s : steps) {
        auto *w = new QFrame(this);
        const bool open = s.status == Commissioning::Status::Waiting || s.status == Commissioning::Status::Failed;
        const bool current = open && !firstOpenSeen;
        if (open) firstOpenSeen = true;
        if (current) {
            w->setAutoFillBackground(true);
            QPalette pal = w->palette();
            pal.setColor(QPalette::Window, Theme::toneBackground(Theme::Tone::Info));
            w->setPalette(pal);
        }
        auto *h = new QHBoxLayout(w);
        h->setContentsMargins(8, 8, 8, 8);
        h->setSpacing(10);
        h->addWidget(new StatusMark(s.status, w), 0, Qt::AlignTop);
        auto *text = new QVBoxLayout;
        text->setSpacing(2);
        auto *title = new QLabel(QStringLiteral("<b>%1</b>").arg(s.title.toHtmlEscaped()), w);
        text->addWidget(title);
        if (open || s.status == Commissioning::Status::Skipped) text->addWidget(muted(s.instruction, w));
        if (!s.result.isEmpty()) {
            auto *res = new QLabel(s.result, w);
            res->setWordWrap(true);
            QPalette rp = res->palette();
            rp.setColor(QPalette::WindowText, s.status == Commissioning::Status::Passed ? Theme::tone(Theme::Tone::Good)
                                              : s.status == Commissioning::Status::Failed ? Theme::tone(Theme::Tone::Danger)
                                                                                          : Theme::mutedText());
            res->setPalette(rp);
            text->addWidget(res);
        }
        text->addStretch(1);
        h->addLayout(text, 1);

        auto *btns = new QVBoxLayout;
        btns->setSpacing(4);
        if (s.id == QLatin1String("drive") && open) {
            auto *b = new QPushButton(Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay),
                                      c->driveTestRunning() ? tr("Running…") : tr("Run drive test"), w);
            b->setEnabled(!c->driveTestRunning() && m_ctx->link->canCommand());
            connect(b, &QPushButton::clicked, this, [this]() {
                if (QMessageBox::warning(this, tr("Drive test"),
                                         tr("Lift both drive wheels off the rail and keep hands away from the roller.\n\n"
                                            "The robot drives forward at 20 % for 3 seconds with the roller and blower "
                                            "running, then stops."),
                                         QMessageBox::Ok | QMessageBox::Cancel) != QMessageBox::Ok)
                    return;
                QString err;
                if (!m_ctx->commissioning->runDriveTest(&err)) m_ctx->notify(err, Theme::Tone::Warning);
            });
            btns->addWidget(b);
        }
        if (s.manual && open) {
            auto *ok = new QPushButton(tr("Mark as done"), w);
            connect(ok, &QPushButton::clicked, this, [this, id = s.id]() { m_ctx->commissioning->confirm(id, true); });
            btns->addWidget(ok);
            if (s.id == QLatin1String("ota")) {
                auto *go = new QPushButton(tr("Open Firmware page"), w);
                connect(go, &QPushButton::clicked, this, [this]() { m_ctx->showPage(QStringLiteral("firmware")); });
                btns->addWidget(go);
            }
        }
        if (!open || s.status == Commissioning::Status::Failed) {
            auto *again = new QPushButton(tr("Check again"), w);
            connect(again, &QPushButton::clicked, this, [this, id = s.id]() { m_ctx->commissioning->recheck(id); });
            btns->addWidget(again);
        } else if (!s.action) {
            auto *skip = new QPushButton(tr("Skip"), w);
            skip->setFlat(true);
            connect(skip, &QPushButton::clicked, this, [this, id = s.id]() { m_ctx->commissioning->skip(id); });
            btns->addWidget(skip);
        }
        btns->addStretch(1);
        h->addLayout(btns);
        m_steps->addWidget(w);
    }
}

QWidget *CommissioningPage::buildCalibration()
{
    auto *card = new Card(tr("Distance calibration"), this);
    card->setSubtitle(tr("Makes every distance on screen true to the tape measure. The firmware's wheel constants are "
                         "placeholders until this is measured on the real rail."));
    auto *g = new QGridLayout;
    g->setColumnStretch(1, 1);

    auto *m1 = new QLabel(tr("<b>Push and measure</b> (robot idle, motors coasting)"), card);
    g->addWidget(m1, 0, 0, 1, 3);
    g->addWidget(muted(tr("1. Mark the carriage's place on the rail with tape. 2. Press Start. 3. Push the carriage away "
                          "from home a measured distance, 300–500 mm. 4. Enter that distance and save."), card), 1, 0, 1, 3);
    m_measureBtn = new QPushButton(tr("Start"), card);
    m_measured = new QLabel(card);
    m_measured->setFont(Theme::monoFont());
    g->addWidget(m_measureBtn, 2, 0);
    g->addWidget(m_measured, 2, 1, 1, 2);
    m_realDistance = new QDoubleSpinBox(card);
    m_realDistance->setRange(10, 20000);
    m_realDistance->setDecimals(0);
    m_realDistance->setSuffix(tr(" mm on the tape"));
    m_realDistance->setValue(500);
    m_saveMeasured = new QPushButton(tr("Save"), card);
    g->addWidget(new QLabel(tr("Real distance"), card), 3, 0);
    g->addWidget(m_realDistance, 3, 1);
    g->addWidget(m_saveMeasured, 3, 2);

    auto *m2 = new QLabel(tr("<b>From a full pass</b>"), card);
    g->addWidget(m2, 4, 0, 1, 3);
    m_strokeInfo = muted(QString(), card);
    g->addWidget(m_strokeInfo, 5, 0, 1, 3);
    m_realStroke = new QDoubleSpinBox(card);
    m_realStroke->setRange(50, 50000);
    m_realStroke->setDecimals(0);
    m_realStroke->setSuffix(tr(" mm between the stops"));
    m_realStroke->setValue(1000);
    m_saveStroke = new QPushButton(tr("Save"), card);
    g->addWidget(new QLabel(tr("Real stroke"), card), 6, 0);
    g->addWidget(m_realStroke, 6, 1);
    g->addWidget(m_saveStroke, 6, 2);
    card->body()->addLayout(g);

    m_scaleInfo = new QLabel(card);
    m_scaleInfo->setWordWrap(true);
    card->body()->addWidget(m_scaleInfo);
    m_firmwareHint = muted(QString(), card);
    m_firmwareHint->setTextInteractionFlags(Qt::TextSelectableByMouse);
    card->body()->addWidget(m_firmwareHint);
    auto *resetScale = new QPushButton(tr("Reset to 1.000"), card);
    card->headerTrailing()->addWidget(resetScale);

    connect(m_measureBtn, &QPushButton::clicked, this, [this]() {
        Commissioning *c = m_ctx->commissioning;
        if (c->measuringDistance()) {
            c->cancelDistanceMeasurement();
        } else {
            QString err;
            if (!c->beginDistanceMeasurement(&err)) m_ctx->notify(err, Theme::Tone::Warning);
        }
        refreshCalibration();
    });
    connect(m_saveMeasured, &QPushButton::clicked, this, [this]() {
        const double fw = m_ctx->commissioning->measuredFirmwareMm();
        const double s = Commissioning::scaleFor(fw, m_realDistance->value());
        if (s <= 0) {
            m_ctx->notify(tr("Push the carriage first: the robot has counted no distance yet."), Theme::Tone::Warning);
            return;
        }
        m_ctx->commissioning->cancelDistanceMeasurement();
        saveScale(s, tr("pushed %1 mm, robot counted %2 mm").arg(m_realDistance->value(), 0, 'f', 0).arg(std::fabs(fw), 0, 'f', 1));
    });
    connect(m_saveStroke, &QPushButton::clicked, this, [this]() {
        const double fw = m_ctx->model->position().strokeMm();
        if (!m_ctx->model->position().strokeMeasured()) {
            m_ctx->notify(tr("Run one full pass first so the robot measures its stroke."), Theme::Tone::Warning);
            return;
        }
        saveScale(Commissioning::scaleFor(fw, m_realStroke->value()),
                  tr("stroke %1 mm on the tape, %2 mm counted").arg(m_realStroke->value(), 0, 'f', 0).arg(fw, 0, 'f', 1));
    });
    connect(resetScale, &QPushButton::clicked, this, [this]() { saveScale(1.0, tr("reset")); });
    return card;
}

void CommissioningPage::saveScale(double scale, const QString &how)
{
    if (scale < 0.05 || scale > 50) {
        m_ctx->notify(tr("A factor of %1 is implausible: measure again.").arg(scale, 0, 'f', 3), Theme::Tone::Warning);
        return;
    }
    RobotProfile p = m_ctx->profile();
    // Keep the configured stroke in real mm consistent with the new factor.
    if (m_ctx->model->position().strokeMeasured()) p.strokeMm = m_ctx->model->position().strokeMm() * scale;
    p.distanceScale = scale;
    m_ctx->updateProfile(p);
    m_ctx->notify(tr("Distance calibration saved for %1: × %2 (%3)").arg(p.name).arg(scale, 0, 'f', 3).arg(how),
                  Theme::Tone::Good);
    refreshCalibration();
}

void CommissioningPage::refreshCalibration()
{
    Commissioning *c = m_ctx->commissioning;
    const RobotModel *m = m_ctx->model;
    m_measureBtn->setText(c->measuringDistance() ? tr("Cancel") : tr("Start"));
    if (c->measuringDistance()) {
        const double fw = c->measuredFirmwareMm();
        m_measured->setText(tr("Robot counted %1 mm").arg(fw, 0, 'f', 1));
    } else {
        m_measured->setText(m->hasTelemetry() ? tr("Press Start, then push") : tr("Connect first"));
    }
    m_saveMeasured->setEnabled(c->measuringDistance());
    if (m->position().strokeMeasured()) {
        m_strokeInfo->setText(tr("The robot counted %1 mm from end-stop to end-stop on its last full pass. Measure the "
                                 "real travel between the two stop positions and enter it.")
                                  .arg(m->position().strokeMm(), 0, 'f', 1));
        m_saveStroke->setEnabled(true);
    } else {
        m_strokeInfo->setText(tr("After one full pass the robot's own count of the stroke appears here."));
        m_saveStroke->setEnabled(false);
    }

    const double s = m->distanceScale();
    const bool calibrated = std::fabs(s - 1.0) > 0.0005;
    m_scaleInfo->setText(calibrated ? tr("<b>Calibrated:</b> 1 mm counted by the robot = %1 mm on the rail.").arg(s, 0, 'f', 3)
                                    : tr("<b>Not calibrated:</b> distances are the firmware's own estimate."));
    if (calibrated) {
        // Robot mm x s = real mm, so the real counts per metre are the robot's divided by s.
        const double cpm = arc::cfg::COUNTS_PER_METER / s;
        m_firmwareHint->setText(
            tr("Until the robot is told, its own speed, skew trip and travel limit still use its old scale. To fix "
               "that at the source, type <b>CAL_CPM:%1</b> on the robot's USB serial console (it is saved in the "
               "robot's flash; built-in value %2 counts/m), or build the firmware with -DARC_COUNTS_PER_METER=%1. "
               "Then reset this factor to 1. If the robot already had a stored value, scale that one instead.")
                .arg(cpm, 0, 'f', 0).arg(arc::cfg::COUNTS_PER_METER, 0, 'f', 0));
        m_firmwareHint->show();
    } else {
        m_firmwareHint->hide();
    }
}

QWidget *CommissioningPage::buildTravel()
{
    auto *card = new Card(tr("Travel limit"), this);
    card->setSubtitle(tr("If an end-stop is ever missed, the robot faults after this many millimetres in one leg "
                         "instead of driving off the rail. Off by default."));
    m_travelInfo = new QLabel(card);
    m_travelInfo->setWordWrap(true);
    card->body()->addWidget(m_travelInfo);
    m_travelApply = new QPushButton(Theme::icon(QStringLiteral("dialog-ok-apply"), QStyle::SP_DialogApplyButton),
                                    tr("Set the suggested limit"), card);
    card->body()->addWidget(m_travelApply, 0, Qt::AlignLeft);
    connect(m_travelApply, &QPushButton::clicked, this, [this]() {
        const int mm = Commissioning::recommendedTravelMax(m_ctx->model->position().strokeMm());
        if (m_ctx->send(Protocol::Cmd::travelMax(mm))) m_ctx->notify(tr("Travel limit set to %1 mm").arg(mm), Theme::Tone::Good);
    });
    return card;
}

void CommissioningPage::refreshTravel()
{
    const RobotModel *m = m_ctx->model;
    if (!m->hasTelemetry()) {
        m_travelInfo->setText(tr("Connect to the robot to see its travel limit."));
        m_travelApply->setEnabled(false);
        return;
    }
    const int cur = m->telemetry().travelMax;
    const QString now = cur < 0 ? tr("not reported") : cur == 0 ? tr("<b>off</b>") : tr("<b>%1 mm</b>").arg(cur);
    if (!m->position().strokeMeasured()) {
        m_travelInfo->setText(tr("Currently %1. Run one full pass so the robot measures its stroke; a limit with a safe "
                                 "margin is then suggested here.").arg(now));
        m_travelApply->setEnabled(false);
        return;
    }
    const int rec = Commissioning::recommendedTravelMax(m->position().strokeMm());
    m_travelInfo->setText(tr("Currently %1. Measured stroke %2 mm (robot count), so the suggested limit is <b>%3 mm</b> "
                             "(stroke + 10 % + 30 mm).").arg(now).arg(m->position().strokeMm(), 0, 'f', 0).arg(rec));
    m_travelApply->setEnabled(m_ctx->link->canCommand() && cur != rec);
}

void CommissioningPage::exportRecord()
{
    const QString def = AppPaths::documentsDir() + QStringLiteral("/arc-commissioning-%1.pdf")
                                                       .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd-HHmm")));
    const QString path = QFileDialog::getSaveFileName(this, tr("Save commissioning record"), def, tr("PDF documents (*.pdf)"));
    if (path.isEmpty()) return;
    QString html = m_ctx->commissioning->reportHtml(m_ctx->profile().name);
    const double s = m_ctx->model->distanceScale();
    html += tr("<h2>Calibration</h2><p>Distance factor: %1 (real mm per robot mm).</p>").arg(s, 0, 'f', 4);
    if (const auto h = m_ctx->link->health())
        html += tr("<p>Firmware %1, last reset: %2.</p>").arg(h->firmware, Protocol::resetReasonText(h->resetReason));
    QString err;
    if (ReportBuilder::writeHtmlPdf(path, tr("A.R.C. commissioning record"), html, &err)) {
        m_ctx->notify(tr("Record saved: %1").arg(path), Theme::Tone::Good);
        QDesktopServices::openUrl(QUrl::fromLocalFile(path));
    } else {
        QMessageBox::warning(this, tr("Save failed"), err);
    }
}

#include "TelemetryPage.h"

#include <QButtonGroup>
#include <QCheckBox>
#include <QDateTime>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QTextStream>
#include <QToolButton>
#include <QVBoxLayout>

#include <cmath>

#include "AppContext.h"
#include "AppPaths.h"
#include "RobotModel.h"
#include "TelemetryHistory.h"
#include "widgets/Card.h"

using namespace Protocol::Limits;

QList<ChartLane> TelemetryPage::standardLanes(const double *scale)
{
    const bool dark = Theme::isDark();
    const QColor blue = dark ? QColor(0x3d, 0xae, 0xe9) : QColor(0x29, 0x80, 0xb9);
    const QColor amber = dark ? QColor(0xf6, 0x9b, 0x22) : QColor(0xd3, 0x6b, 0x00);
    const QColor green = dark ? QColor(0x2e, 0xcc, 0x71) : QColor(0x1e, 0x9e, 0x52);
    const QColor violet = dark ? QColor(0xb3, 0x7f, 0xe0) : QColor(0x8e, 0x44, 0xad);
    const QColor teal = dark ? QColor(0x1a, 0xbc, 0x9c) : QColor(0x16, 0xa0, 0x85);
    const QColor red = dark ? QColor(0xf0, 0x55, 0x60) : QColor(0xc0, 0x39, 0x2b);

    ChartLane v;
    v.title = QObject::tr("Battery");
    v.unit = QStringLiteral("V");
    v.decimals = 2;
    v.minSpan = 0.5;
    v.thresholdsInRange = true;
    v.series = {{QObject::tr("V"), blue, [](const HistorySample &s) { return s.vBat > 5 ? double(s.vBat) : NAN; }, false}};
    v.thresholds = {{BatteryStartMinV, QObject::tr("start min %1 V").arg(BatteryStartMinV, 0, 'f', 1), Theme::Tone::Muted},
                    {BatteryLowV, QObject::tr("park %1 V").arg(BatteryLowV, 0, 'f', 1), Theme::Tone::Warning},
                    {BatteryCriticalV, QObject::tr("critical %1 V").arg(BatteryCriticalV, 0, 'f', 1), Theme::Tone::Danger}};

    ChartLane i;
    i.title = QObject::tr("Current");
    i.unit = QStringLiteral("A");
    i.decimals = 2;
    i.minSpan = 0.5;
    i.fixedMin = 0.0;
    i.thresholdsInRange = true;
    i.series = {{QObject::tr("I"), amber, [](const HistorySample &s) { return double(s.iA); }, false}};
    i.thresholds = {{EdgeSpikeMa / 1000.0, QObject::tr("edge bump %1 A").arg(EdgeSpikeMa / 1000.0, 0, 'f', 1), Theme::Tone::Warning},
                    {OvercurrentMa / 1000.0, QObject::tr("trip %1 A").arg(OvercurrentMa / 1000.0, 0, 'f', 1), Theme::Tone::Danger}};

    ChartLane p;
    p.title = QObject::tr("Power");
    p.unit = QStringLiteral("W");
    p.decimals = 1;
    p.minSpan = 4;
    p.fixedMin = 0.0;
    p.series = {{QObject::tr("P"), green, [](const HistorySample &s) { return double(s.pW); }, false}};

    ChartLane sp;
    sp.title = QObject::tr("Drive speed");
    sp.unit = QStringLiteral("%");
    sp.decimals = 0;
    sp.fixedMin = 0.0;
    sp.fixedMax = 105.0;
    sp.series = {{QObject::tr("speed"), violet, [](const HistorySample &s) { return double(s.speedPct); }, false}};

    ChartLane sk;
    sk.title = QObject::tr("Rack skew, left minus right");
    sk.unit = QStringLiteral("mm");
    sk.decimals = 1;
    sk.minSpan = 4;
    sk.series = {{QObject::tr("skew"), red, [scale](const HistorySample &s) { return double(s.skewMm) * *scale; }, false}};
    const double trip = SkewTripMm * *scale;  // the firmware trips at 15 of its own millimetres
    sk.thresholds = {{trip, QObject::tr("trip +%1").arg(trip, 0, 'f', 0), Theme::Tone::Danger},
                     {-trip, QObject::tr("trip −%1").arg(trip, 0, 'f', 0), Theme::Tone::Danger}};

    ChartLane pos;
    pos.title = QObject::tr("Position from home");
    pos.unit = QStringLiteral("mm");
    pos.decimals = 0;
    pos.minSpan = 50;
    pos.weight = 1.2;
    pos.series = {{QObject::tr("pos"), teal, [scale](const HistorySample &s) { return double(s.posMm) * *scale; }, false}};
    return {v, i, p, sp, sk, pos};
}

TelemetryPage::TelemetryPage(AppContext *ctx, QWidget *parent)
    : QWidget(parent)
    , m_ctx(ctx)
{
    auto *col = new QVBoxLayout(this);
    col->setContentsMargins(18, 16, 18, 18);
    col->setSpacing(10);

    auto *bar = new QHBoxLayout;
    bar->setSpacing(6);
    bar->addWidget(new QLabel(tr("Show"), this));
    m_windows = new QButtonGroup(this);
    const QList<QPair<QString, qint64>> windows = {{tr("30 s"), 30000},  {tr("1 min"), 60000},    {tr("5 min"), 300000},
                                                   {tr("15 min"), 900000}, {tr("1 h"), 3600000}, {tr("All"), 0}};
    for (const auto &[label, ms] : windows) {
        auto *b = new QToolButton(this);
        b->setText(label);
        b->setCheckable(true);
        b->setAutoRaise(true);
        b->setProperty("windowMs", ms);
        m_windows->addButton(b);
        bar->addWidget(b);
        if (ms == 300000) b->setChecked(true);
    }
    connect(m_windows, &QButtonGroup::buttonClicked, this, [this](QAbstractButton *b) {
        m_chart->setWindowMs(b->property("windowMs").toLongLong());
    });
    bar->addSpacing(8);
    m_live = new QToolButton(this);
    m_live->setText(tr("Live"));
    m_live->setIcon(Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay));
    m_live->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    m_live->setCheckable(true);
    m_live->setChecked(true);
    m_live->setToolTip(tr("Follow the newest data. Drag the chart to look back; double-click to return."));
    bar->addWidget(m_live);
    bar->addStretch(1);
    auto *csv = new QToolButton(this);
    csv->setText(tr("Export CSV…"));
    csv->setIcon(Theme::icon(QStringLiteral("document-export"), QStyle::SP_DialogSaveButton));
    csv->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    connect(csv, &QToolButton::clicked, this, &TelemetryPage::exportCsv);
    bar->addWidget(csv);
    auto *png = new QToolButton(this);
    png->setText(tr("Save image…"));
    png->setIcon(Theme::icon(QStringLiteral("image-x-generic"), QStyle::SP_DialogSaveButton));
    png->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    connect(png, &QToolButton::clicked, this, &TelemetryPage::savePng);
    bar->addWidget(png);
    auto *clear = new QToolButton(this);
    clear->setText(tr("Clear"));
    clear->setIcon(Theme::icon(QStringLiteral("edit-clear-history"), QStyle::SP_DialogResetButton));
    clear->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    connect(clear, &QToolButton::clicked, ctx->history, &TelemetryHistory::clear);
    bar->addWidget(clear);
    col->addLayout(bar);

    auto *lanesRow = new QHBoxLayout;
    lanesRow->setSpacing(14);
    m_chart = new StripChart(this);
    m_scale = ctx->model->distanceScale();
    m_chart->setLanes(standardLanes(&m_scale));
    m_chart->setHistory(ctx->history);
    m_chart->setWindowMs(300000);
    for (int li = 0; li < m_chart->lanes().size(); ++li) {
        auto *cb = new QCheckBox(m_chart->lanes()[li].title, this);
        cb->setChecked(true);
        connect(cb, &QCheckBox::toggled, this, [this, li](bool on) { m_chart->setLaneVisible(li, on); });
        lanesRow->addWidget(cb);
        m_laneToggles << cb;
    }
    auto *bands = new QCheckBox(tr("State shading"), this);
    bands->setChecked(true);
    connect(bands, &QCheckBox::toggled, m_chart, &StripChart::setShowStateBands);
    lanesRow->addStretch(1);
    lanesRow->addWidget(bands);
    col->addLayout(lanesRow);

    auto *card = new Card(QString(), this);
    card->body()->addWidget(m_chart, 1);
    col->addWidget(card, 1);

    m_summary = new QLabel(this);
    QPalette sp = m_summary->palette();
    sp.setColor(QPalette::WindowText, Theme::mutedText());
    m_summary->setPalette(sp);
    col->addWidget(m_summary);

    connect(m_live, &QToolButton::toggled, m_chart, &StripChart::setLive);
    connect(m_chart, &StripChart::liveChanged, m_live, [this](bool on) {
        QSignalBlocker b(m_live);
        m_live->setChecked(on);
    });
    connect(m_chart, &StripChart::windowChanged, this, [this](qint64 ms) {
        for (QAbstractButton *b : m_windows->buttons()) {
            QSignalBlocker blk(b);
            b->setChecked(b->property("windowMs").toLongLong() == ms);
        }
    });
    connect(ctx->model, &RobotModel::geometryChanged, this, [this]() {
        m_scale = m_ctx->model->distanceScale();
        QList<ChartLane> lanes = standardLanes(&m_scale);
        for (int i = 0; i < lanes.size() && i < m_chart->lanes().size(); ++i) lanes[i].visible = m_chart->lanes()[i].visible;
        m_chart->setLanes(lanes);
    });
    connect(ctx->history, &TelemetryHistory::appended, this, &TelemetryPage::updateSummary);
    connect(ctx->history, &TelemetryHistory::cleared, this, &TelemetryPage::updateSummary);
    updateSummary();
}

void TelemetryPage::updateSummary()
{
    const TelemetryHistory *h = m_ctx->history;
    if (!isVisible() && !h->isEmpty() && h->size() % 10) return;
    if (h->isEmpty()) {
        m_summary->setText(tr("Charts fill in while connected. Up to six hours are kept in memory; every cleaning run "
                              "is also saved on the Sessions page."));
        return;
    }
    m_summary->setText(tr("%n sample(s) from %1 to %2 · scroll to zoom, drag to look back, hover for values",
                          nullptr, h->size())
                           .arg(Theme::formatClock(h->firstTime()), Theme::formatClock(h->lastTime())));
}

void TelemetryPage::exportCsv()
{
    const TelemetryHistory *h = m_ctx->history;
    if (h->isEmpty()) {
        m_ctx->notify(tr("There is no telemetry to export yet."), Theme::Tone::Warning);
        return;
    }
    const QString def = AppPaths::documentsDir() + QStringLiteral("/arc-telemetry-%1.csv")
                                                       .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd-HHmmss")));
    const QString path = QFileDialog::getSaveFileName(this, tr("Export telemetry"), def, tr("CSV files (*.csv)"));
    if (path.isEmpty()) return;
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        QMessageBox::warning(this, tr("Export failed"), f.errorString());
        return;
    }
    QTextStream out(&f);
    const double scale = m_ctx->model->distanceScale();
    out << "time_iso,time_ms,state,v_bat,i_a,p_w,speed_pct,skew_mm,position_mm,lim,fault,warn\n";
    for (int i = 0; i < h->size(); ++i) {
        const HistorySample &s = h->at(i);
        out << QDateTime::fromMSecsSinceEpoch(s.t).toString(Qt::ISODateWithMs) << ',' << s.t << ','
            << Protocol::stateKey(s.state) << ',' << QString::number(s.vBat, 'f', 2) << ',' << QString::number(s.iA, 'f', 3)
            << ',' << QString::number(s.pW, 'f', 2) << ',' << QString::number(s.speedPct, 'f', 0) << ','
            << QString::number(s.skewMm * scale, 'f', 1) << ','
            << (std::isfinite(s.posMm) ? QString::number(s.posMm * scale, 'f', 1) : QString()) << ',' << int(s.limits)
            << ',' << int(s.fault) << ',' << int(s.warn) << '\n';
    }
    m_ctx->notify(tr("Exported %n sample(s) to %1", nullptr, h->size()).arg(path), Theme::Tone::Good);
}

void TelemetryPage::savePng()
{
    const QString def = AppPaths::documentsDir() + QStringLiteral("/arc-charts-%1.png")
                                                       .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd-HHmmss")));
    const QString path = QFileDialog::getSaveFileName(this, tr("Save chart image"), def, tr("PNG images (*.png)"));
    if (path.isEmpty()) return;
    const auto [t0, t1] = m_chart->timeRange();
    const QImage img = StripChart::renderImage(QSize(1600, 1000), 2.0, *m_ctx->history, m_chart->lanes(), t0, t1, font());
    if (img.save(path)) m_ctx->notify(tr("Saved %1").arg(path), Theme::Tone::Good);
    else QMessageBox::warning(this, tr("Save failed"), tr("Could not write %1").arg(path));
}

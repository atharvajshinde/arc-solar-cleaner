#include "SessionsPage.h"

#include <QDateTime>
#include <QDesktopServices>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSplitter>
#include <QStyledItemDelegate>
#include <QTableView>
#include <QTextBrowser>
#include <QUrl>
#include <QVBoxLayout>

#include "AppContext.h"
#include "AppPaths.h"
#include "Recording.h"
#include "ReportBuilder.h"
#include "SessionRecorder.h"
#include "SessionStore.h"
#include "TelemetryHistory.h"
#include "pages/TelemetryPage.h"
#include "widgets/Card.h"
#include "widgets/StripChart.h"

namespace {

// Colours the Result column.
class ResultDelegate : public QStyledItemDelegate
{
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    void initStyleOption(QStyleOptionViewItem *opt, const QModelIndex &index) const override
    {
        QStyledItemDelegate::initStyleOption(opt, index);
        if (index.column() != SessionStore::ResultColumn) return;
        const auto r = SessionSummary::Result(index.data(SessionStore::ResultRole).toInt());
        Theme::Tone tone = Theme::Tone::Warning;
        if (r == SessionSummary::Result::Completed) tone = Theme::Tone::Good;
        if (r == SessionSummary::Result::Fault || r == SessionSummary::Result::LinkLost) tone = Theme::Tone::Danger;
        if (r == SessionSummary::Result::InProgress) tone = Theme::Tone::Info;
        opt->palette.setColor(QPalette::Text, Theme::tone(tone));
        opt->font.setBold(true);
    }
};

}  // namespace

SessionsPage::SessionsPage(AppContext *ctx, QWidget *parent)
    : QWidget(parent)
    , m_ctx(ctx)
{
    auto *col = new QVBoxLayout(this);
    col->setContentsMargins(18, 16, 18, 18);
    col->setSpacing(10);

    auto *top = new QHBoxLayout;
    m_totals = new QLabel(this);
    m_totals->setWordWrap(true);
    top->addWidget(m_totals, 1);
    m_folder = new QPushButton(Theme::icon(QStringLiteral("folder-open"), QStyle::SP_DirOpenIcon), tr("Open folder"), this);
    top->addWidget(m_folder);
    col->addLayout(top);

    auto *split = new QSplitter(Qt::Vertical, this);
    split->setChildrenCollapsible(false);
    m_table = new QTableView(split);
    m_table->setModel(ctx->sessions);
    m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_table->setSelectionMode(QAbstractItemView::SingleSelection);
    m_table->setAlternatingRowColors(true);
    m_table->setSortingEnabled(false);
    m_table->verticalHeader()->hide();
    m_table->horizontalHeader()->setStretchLastSection(true);
    m_table->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    m_table->setItemDelegate(new ResultDelegate(m_table));
    m_table->setShowGrid(false);
    m_table->setWordWrap(false);

    auto *detailCard = new Card(tr("Run"), split);
    auto *detailRow = new QHBoxLayout;
    m_detail = new QTextBrowser(detailCard);
    m_detail->setOpenLinks(false);
    m_detail->setMinimumWidth(320);
    m_history = new TelemetryHistory(this, 2000000);
    m_chart = new StripChart(detailCard);
    m_chart->setHistory(m_history);
    m_chart->setWindowMs(0);
    m_chart->setEmptyText(tr("Select a run to see its telemetry"));
    m_chart->setLanes(TelemetryPage::standardLanes(&m_scale));
    detailRow->addWidget(m_detail, 2);
    detailRow->addWidget(m_chart, 3);
    detailCard->body()->addLayout(detailRow, 1);
    auto *buttons = new QHBoxLayout;
    buttons->addStretch(1);
    m_replay = new QPushButton(Theme::icon(QStringLiteral("media-playback-start"), QStyle::SP_MediaPlay), tr("Replay"), detailCard);
    m_replay->setToolTip(tr("Play the run back through every page, as if it were live."));
    m_pdf = new QPushButton(Theme::icon(QStringLiteral("application-pdf"), QStyle::SP_DialogSaveButton), tr("Export PDF report…"), detailCard);
    m_delete = new QPushButton(Theme::icon(QStringLiteral("edit-delete"), QStyle::SP_TrashIcon), tr("Delete"), detailCard);
    buttons->addWidget(m_replay);
    buttons->addWidget(m_pdf);
    buttons->addWidget(m_delete);
    detailCard->body()->addLayout(buttons);
    split->addWidget(m_table);
    split->addWidget(detailCard);
    split->setStretchFactor(0, 2);
    split->setStretchFactor(1, 3);
    col->addWidget(split, 1);

    connect(m_table->selectionModel(), &QItemSelectionModel::currentRowChanged, this, &SessionsPage::showSelected);
    connect(ctx->sessions, &QAbstractItemModel::modelReset, this, &SessionsPage::updateTotals);
    connect(ctx->sessions, &QAbstractItemModel::rowsInserted, this, &SessionsPage::updateTotals);
    connect(ctx->sessions, &QAbstractItemModel::rowsRemoved, this, &SessionsPage::updateTotals);
    connect(ctx->sessions, &QAbstractItemModel::dataChanged, this, [this]() {
        updateTotals();
        const SessionSummary *s = selected();
        if (!s || s->id != m_shownId) return;
        // The run on screen is still being written: reload its telemetry when it ends, and now and then before.
        const bool ended = s->result != SessionSummary::Result::InProgress;
        if (ended || m_reloadClock.elapsed() > 5000) showSelected();
        else m_detail->setHtml(ReportBuilder::sessionHtml(*s, false, true));
    });
    connect(m_pdf, &QPushButton::clicked, this, &SessionsPage::exportPdf);
    connect(m_delete, &QPushButton::clicked, this, &SessionsPage::deleteSelected);
    connect(m_replay, &QPushButton::clicked, this, [this]() {
        if (const SessionSummary *s = selected()) Q_EMIT replayRequested(m_ctx->sessions->recordingPath(*s));
    });
    connect(m_folder, &QPushButton::clicked, this, [this]() {
        QDesktopServices::openUrl(QUrl::fromLocalFile(m_ctx->sessions->directory()));
    });
    connect(ctx->sessions, &QAbstractItemModel::rowsInserted, this, [this](const QModelIndex &, int first) {
        if (first == 0 && (!m_table->currentIndex().isValid() || m_table->currentIndex().row() <= 1)) m_table->selectRow(0);
    });
    updateTotals();
    if (ctx->sessions->count() > 0) m_table->selectRow(0);
    showSelected();
}

const SessionSummary *SessionsPage::selected() const
{
    const QModelIndex i = m_table->currentIndex();
    if (!i.isValid() || i.row() >= m_ctx->sessions->count()) return nullptr;
    return &m_ctx->sessions->at(i.row());
}

void SessionsPage::updateTotals()
{
    const SessionStore::Totals t = m_ctx->sessions->totals();
    if (t.runs == 0) {
        m_totals->setText(tr("<b>No cleaning runs yet.</b> Every run is saved here automatically (summary and full "
                             "telemetry), ready to replay or export as a PDF report."));
        return;
    }
    m_totals->setText(tr("<b>%n run(s)</b>, %1 completed · %2 of cleaning · %3 m driven · %4 Wh", nullptr, t.runs)
                          .arg(t.completed)
                          .arg(SessionStore::formatDuration(t.hours * 3600))
                          .arg(t.distanceM, 0, 'f', 1)
                          .arg(t.energyWh, 0, 'f', 1));
}

void SessionsPage::showSelected()
{
    const SessionSummary *s = selected();
    m_pdf->setEnabled(s);
    m_delete->setEnabled(s && s->id != m_ctx->recorder->current().id);
    const QString path = s ? m_ctx->sessions->recordingPath(*s) : QString();
    m_replay->setEnabled(s && QFile::exists(path));
    if (!s) {
        m_shownId.clear();
        m_detail->setHtml(tr("<p>Select a run above.</p>"));
        m_history->clear();
        return;
    }
    m_shownId = s->id;
    m_reloadClock.restart();
    m_scale = s->distanceScale;
    m_detail->setHtml(ReportBuilder::sessionHtml(*s, false, true));
    QString error;
    if (const auto rec = loadRecording(path, &error)) {
        m_history->loadRecording(*rec, s->strokeMm > 0 ? s->strokeMm : 900);
    } else {
        m_history->clear();
        m_chart->setEmptyText(tr("No telemetry for this run (%1)").arg(error));
    }
    m_chart->setLanes(TelemetryPage::standardLanes(&m_scale));
}

void SessionsPage::exportPdf()
{
    const SessionSummary *s = selected();
    if (!s) return;
    const QString def = AppPaths::documentsDir() + QStringLiteral("/arc-run-%1.pdf").arg(s->id);
    const QString path = QFileDialog::getSaveFileName(this, tr("Export run report"), def, tr("PDF documents (*.pdf)"));
    if (path.isEmpty()) return;
    const auto rec = loadRecording(m_ctx->sessions->recordingPath(*s));
    QString error;
    if (ReportBuilder::writeSessionPdf(path, *s, rec ? &*rec : nullptr, &error)) {
        m_ctx->notify(tr("Report saved: %1").arg(path), Theme::Tone::Good);
        QDesktopServices::openUrl(QUrl::fromLocalFile(path));
    } else {
        QMessageBox::warning(this, tr("Export failed"), error);
    }
}

void SessionsPage::deleteSelected()
{
    const SessionSummary *s = selected();
    if (!s) return;
    const QString id = s->id;
    if (QMessageBox::question(this, tr("Delete run"),
                              tr("Delete the run from %1 and its telemetry? This cannot be undone.")
                                  .arg(QDateTime::fromMSecsSinceEpoch(s->startMs).toString(QStringLiteral("d MMM yyyy HH:mm"))))
        != QMessageBox::Yes)
        return;
    QString error;
    if (!m_ctx->sessions->remove(id, &error)) QMessageBox::warning(this, tr("Delete failed"), error);
    showSelected();
}

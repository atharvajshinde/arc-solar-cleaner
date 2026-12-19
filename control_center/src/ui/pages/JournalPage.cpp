#include "JournalPage.h"

#include <QComboBox>
#include <QDateTime>
#include <QDesktopServices>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLineEdit>
#include <QMessageBox>
#include <QPushButton>
#include <QScrollBar>
#include <QSortFilterProxyModel>
#include <QTableView>
#include <QUrl>
#include <QVBoxLayout>

#include "AppContext.h"
#include "AppPaths.h"
#include "EventJournal.h"
#include "Theme.h"

// Filters by kind and text, and adds icons and colours by severity.
class JournalFilter : public QSortFilterProxyModel
{
public:
    enum class Kind { All, Problems, Commands, Robot, Link };
    using QSortFilterProxyModel::QSortFilterProxyModel;

    void setKind(Kind k)
    {
#if QT_VERSION >= QT_VERSION_CHECK(6, 10, 0)
        beginFilterChange();
        m_kind = k;
        endFilterChange(QSortFilterProxyModel::Direction::Rows);
#else
        m_kind = k;
        invalidateFilter();
#endif
    }

    QVariant data(const QModelIndex &index, int role) const override
    {
        const auto sev = JournalEntry::Severity(QSortFilterProxyModel::data(index, EventJournal::SeverityRole).toInt());
        if (role == Qt::DecorationRole && index.column() == EventJournal::CategoryColumn) {
            switch (sev) {
            case JournalEntry::Severity::Error: return Theme::icon(QStringLiteral("data-error"), QStyle::SP_MessageBoxCritical);
            case JournalEntry::Severity::Warning: return Theme::icon(QStringLiteral("data-warning"), QStyle::SP_MessageBoxWarning);
            case JournalEntry::Severity::Good: return Theme::icon(QStringLiteral("data-success"), QStyle::SP_DialogApplyButton);
            case JournalEntry::Severity::Info: return Theme::icon(QStringLiteral("data-information"), QStyle::SP_MessageBoxInformation);
            }
        }
        if (role == Qt::ForegroundRole && index.column() == EventJournal::MessageColumn) {
            if (sev == JournalEntry::Severity::Error) return Theme::tone(Theme::Tone::Danger);
            if (sev == JournalEntry::Severity::Warning) return Theme::tone(Theme::Tone::Warning);
        }
        if (role == Qt::ForegroundRole && index.column() == EventJournal::TimeColumn) return Theme::mutedText();
        return QSortFilterProxyModel::data(index, role);
    }

protected:
    bool filterAcceptsRow(int row, const QModelIndex &parent) const override
    {
        const QModelIndex idx = sourceModel()->index(row, 0, parent);
        const auto sev = JournalEntry::Severity(idx.data(EventJournal::SeverityRole).toInt());
        const auto cat = JournalEntry::Category(idx.data(EventJournal::CategoryRole).toInt());
        using C = JournalEntry::Category;
        switch (m_kind) {
        case Kind::Problems:
            if (sev != JournalEntry::Severity::Error && sev != JournalEntry::Severity::Warning) return false;
            break;
        case Kind::Commands:
            if (cat != C::Command && cat != C::Refusal && cat != C::Program) return false;
            break;
        case Kind::Robot:
            if (cat != C::State && cat != C::Fault && cat != C::Warning && cat != C::Session && cat != C::Firmware) return false;
            break;
        case Kind::Link:
            if (cat != C::Link) return false;
            break;
        case Kind::All:
            break;
        }
        const QString needle = filterRegularExpression().pattern();
        if (needle.isEmpty()) return true;
        const QString msg = sourceModel()->index(row, EventJournal::MessageColumn, parent).data().toString();
        const QString catName = sourceModel()->index(row, EventJournal::CategoryColumn, parent).data().toString();
        return msg.contains(needle, Qt::CaseInsensitive) || catName.contains(needle, Qt::CaseInsensitive);
    }

private:
    Kind m_kind = Kind::All;
};

JournalPage::JournalPage(AppContext *ctx, QWidget *parent)
    : QWidget(parent)
    , m_ctx(ctx)
{
    auto *col = new QVBoxLayout(this);
    col->setContentsMargins(18, 16, 18, 18);
    col->setSpacing(10);

    auto *bar = new QHBoxLayout;
    m_kind = new QComboBox(this);
    m_kind->addItem(tr("Everything"), int(JournalFilter::Kind::All));
    m_kind->addItem(tr("Faults, warnings and refusals"), int(JournalFilter::Kind::Problems));
    m_kind->addItem(tr("Commands"), int(JournalFilter::Kind::Commands));
    m_kind->addItem(tr("Robot state"), int(JournalFilter::Kind::Robot));
    m_kind->addItem(tr("Link"), int(JournalFilter::Kind::Link));
    m_search = new QLineEdit(this);
    m_search->setPlaceholderText(tr("Search the journal"));
    m_search->setClearButtonEnabled(true);
    auto *exportBtn = new QPushButton(Theme::icon(QStringLiteral("document-export"), QStyle::SP_DialogSaveButton), tr("Export…"), this);
    auto *folder = new QPushButton(Theme::icon(QStringLiteral("folder-open"), QStyle::SP_DirOpenIcon), tr("Log files"), this);
    folder->setToolTip(tr("The journal is also written to a daily log file."));
    auto *clear = new QPushButton(Theme::icon(QStringLiteral("edit-clear-history"), QStyle::SP_DialogResetButton), tr("Clear"), this);
    bar->addWidget(m_kind);
    bar->addWidget(m_search, 1);
    bar->addWidget(exportBtn);
    bar->addWidget(folder);
    bar->addWidget(clear);
    col->addLayout(bar);

    m_filter = new JournalFilter(this);
    m_filter->setSourceModel(ctx->journal);
    m_table = new QTableView(this);
    m_table->setModel(m_filter);
    m_table->verticalHeader()->hide();
    m_table->horizontalHeader()->setStretchLastSection(true);
    m_table->horizontalHeader()->setSectionResizeMode(EventJournal::TimeColumn, QHeaderView::ResizeToContents);
    m_table->horizontalHeader()->setSectionResizeMode(EventJournal::CategoryColumn, QHeaderView::ResizeToContents);
    m_table->setSelectionBehavior(QAbstractItemView::SelectRows);
    m_table->setAlternatingRowColors(true);
    m_table->setShowGrid(false);
    m_table->setWordWrap(false);
    m_table->setFont(font());
    m_table->verticalHeader()->setDefaultSectionSize(fontMetrics().height() + 8);
    col->addWidget(m_table, 1);

    connect(m_kind, &QComboBox::currentIndexChanged, this, [this]() {
        m_filter->setKind(JournalFilter::Kind(m_kind->currentData().toInt()));
    });
    connect(m_search, &QLineEdit::textChanged, this, [this](const QString &t) {
        m_filter->setFilterRegularExpression(QRegularExpression(QRegularExpression::escape(t)));
    });
    connect(m_table->verticalScrollBar(), &QScrollBar::valueChanged, this, [this](int v) {
        m_follow = v >= m_table->verticalScrollBar()->maximum() - 2;
    });
    connect(m_filter, &QAbstractItemModel::rowsInserted, this, [this]() {
        if (m_follow) m_table->scrollToBottom();
    });
    connect(exportBtn, &QPushButton::clicked, this, [this]() {
        const QString def = AppPaths::documentsDir() + QStringLiteral("/arc-journal-%1.csv")
                                                           .arg(QDateTime::currentDateTime().toString(QStringLiteral("yyyyMMdd-HHmmss")));
        const QString path = QFileDialog::getSaveFileName(this, tr("Export journal"), def, tr("CSV files (*.csv)"));
        if (path.isEmpty()) return;
        QString error;
        if (m_ctx->journal->exportCsv(path, &error)) m_ctx->notify(tr("Journal exported to %1").arg(path), Theme::Tone::Good);
        else QMessageBox::warning(this, tr("Export failed"), error);
    });
    connect(folder, &QPushButton::clicked, this, []() { QDesktopServices::openUrl(QUrl::fromLocalFile(AppPaths::journalDir())); });
    connect(clear, &QPushButton::clicked, ctx->journal, &EventJournal::clear);
}

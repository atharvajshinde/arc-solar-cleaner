#include "EventJournal.h"

#include <QDateTime>
#include <cmath>
#include <QDir>
#include <QTextStream>

#include "Protocol.h"
#include "RobotConnection.h"
#include "RobotModel.h"

namespace {
constexpr int kMaxEntries = 20000;
}

EventJournal::EventJournal(QObject *parent)
    : QAbstractTableModel(parent)
{
}

EventJournal::~EventJournal()
{
    if (m_log.isOpen()) m_log.close();
}

QString EventJournal::categoryName(JournalEntry::Category c)
{
    switch (c) {
    case JournalEntry::Category::State: return tr("State");
    case JournalEntry::Category::Fault: return tr("Fault");
    case JournalEntry::Category::Warning: return tr("Warning");
    case JournalEntry::Category::Command: return tr("Command");
    case JournalEntry::Category::Refusal: return tr("Refused");
    case JournalEntry::Category::Link: return tr("Link");
    case JournalEntry::Category::Program: return tr("Program");
    case JournalEntry::Category::Session: return tr("Session");
    case JournalEntry::Category::Firmware: return tr("Firmware");
    case JournalEntry::Category::Note: return tr("Note");
    }
    return {};
}

QString EventJournal::severityName(JournalEntry::Severity s)
{
    switch (s) {
    case JournalEntry::Severity::Info: return tr("info");
    case JournalEntry::Severity::Good: return tr("ok");
    case JournalEntry::Severity::Warning: return tr("warning");
    case JournalEntry::Severity::Error: return tr("error");
    }
    return {};
}

void EventJournal::setLogDirectory(const QString &dir)
{
    m_logDir = dir;
    if (m_log.isOpen()) m_log.close();
    m_logDay.clear();
}

void EventJournal::writeToLog(const JournalEntry &e)
{
    if (m_logDir.isEmpty() || m_replay) return;
    const QDateTime dt = QDateTime::fromMSecsSinceEpoch(e.tMs);
    const QString day = dt.toString(QStringLiteral("yyyyMMdd"));
    if (day != m_logDay || !m_log.isOpen()) {
        if (m_log.isOpen()) m_log.close();
        QDir().mkpath(m_logDir);
        m_log.setFileName(QDir(m_logDir).filePath(QStringLiteral("journal-%1.log").arg(day)));
        if (!m_log.open(QIODevice::Append | QIODevice::Text)) return;
        m_logDay = day;
    }
    QTextStream out(&m_log);
    out << dt.toString(Qt::ISODateWithMs) << '\t' << severityName(e.severity) << '\t' << categoryName(e.category)
        << '\t' << e.message << '\n';
    out.flush();
}

void EventJournal::add(JournalEntry::Severity sev, JournalEntry::Category cat, const QString &message, qint64 tMs)
{
    JournalEntry e;
    e.tMs = tMs > 0 ? tMs : QDateTime::currentMSecsSinceEpoch();
    e.severity = sev;
    e.category = cat;
    e.message = message;
    if (m_entries.size() >= kMaxEntries) {
        beginRemoveRows({}, 0, 999);
        m_entries.remove(0, 1000);
        endRemoveRows();
    }
    beginInsertRows({}, int(m_entries.size()), int(m_entries.size()));
    m_entries.append(e);
    endInsertRows();
    writeToLog(e);
    Q_EMIT entryAdded(e);
}

void EventJournal::clear()
{
    beginResetModel();
    m_entries.clear();
    endResetModel();
}

bool EventJournal::exportCsv(const QString &path, QString *error) const
{
    QFile f(path);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        if (error) *error = f.errorString();
        return false;
    }
    QTextStream out(&f);
    out << "time,severity,category,message\n";
    for (const JournalEntry &e : m_entries) {
        QString msg = e.message;
        msg.replace(QLatin1Char('"'), QStringLiteral("\"\""));
        out << QDateTime::fromMSecsSinceEpoch(e.tMs).toString(Qt::ISODateWithMs) << ',' << severityName(e.severity)
            << ',' << categoryName(e.category) << ",\"" << msg << "\"\n";
    }
    return true;
}

int EventJournal::rowCount(const QModelIndex &parent) const
{
    return parent.isValid() ? 0 : int(m_entries.size());
}

int EventJournal::columnCount(const QModelIndex &parent) const
{
    return parent.isValid() ? 0 : ColumnCount;
}

QVariant EventJournal::data(const QModelIndex &index, int role) const
{
    if (!index.isValid() || index.row() >= m_entries.size()) return {};
    const JournalEntry &e = m_entries.at(index.row());
    switch (role) {
    case Qt::DisplayRole:
        switch (index.column()) {
        case TimeColumn: return QDateTime::fromMSecsSinceEpoch(e.tMs).toString(QStringLiteral("HH:mm:ss.zzz"));
        case CategoryColumn: return categoryName(e.category);
        case MessageColumn: return e.message;
        }
        break;
    case Qt::ToolTipRole:
        return QStringLiteral("%1\n%2").arg(QDateTime::fromMSecsSinceEpoch(e.tMs).toString(Qt::ISODateWithMs),
                                            e.message);
    case SeverityRole: return int(e.severity);
    case CategoryRole: return int(e.category);
    case TimestampRole: return e.tMs;
    }
    return {};
}

QVariant EventJournal::headerData(int section, Qt::Orientation o, int role) const
{
    if (o != Qt::Horizontal || role != Qt::DisplayRole) return {};
    switch (section) {
    case TimeColumn: return tr("Time");
    case CategoryColumn: return tr("Type");
    case MessageColumn: return tr("Event");
    }
    return {};
}

void EventJournal::attach(RobotConnection *link, RobotModel *model)
{
    using Sev = JournalEntry::Severity;
    using Cat = JournalEntry::Category;

    connect(model, &RobotModel::stateChanged, this, [this](RobotState from, RobotState to, qint64 t) {
        const Sev sev = to == RobotState::EStop ? Sev::Error
                        : (to == RobotState::Parking || to == RobotState::Cooldown) ? Sev::Warning
                                                                                     : Sev::Info;
        if (from == RobotState::Unknown) {
            add(sev, Cat::State, tr("Robot reports %1").arg(Protocol::stateTitle(to)), t);
        } else {
            add(sev, Cat::State, tr("%1 → %2").arg(Protocol::stateTitle(from), Protocol::stateTitle(to)), t);
        }
    });
    connect(model, &RobotModel::faultsChanged, this, [this](int raised, int cleared, int, qint64 t) {
        for (const Protocol::FlagInfo &f : Protocol::faultFlags()) {
            if (raised & f.bit) add(Sev::Error, Cat::Fault, tr("%1: %2 %3").arg(f.title, f.detail, f.action), t);
            if (cleared & f.bit) add(Sev::Good, Cat::Fault, tr("%1 cleared").arg(f.title), t);
        }
    });
    connect(model, &RobotModel::warningsChanged, this, [this](int raised, int cleared, int, qint64 t) {
        for (const Protocol::FlagInfo &f : Protocol::warningFlags()) {
            if (raised & f.bit) add(Sev::Warning, Cat::Warning, tr("%1: %2").arg(f.title, f.action), t);
            if (cleared & f.bit) add(Sev::Info, Cat::Warning, tr("%1 no longer active").arg(f.title), t);
        }
    });
    connect(model, &RobotModel::strokeLearned, this, [this, model](double mm) {
        // Logged the first time and when it changes by more than 2 %, not on every pass.
        if (m_lastStrokeMm > 0 && std::fabs(mm - m_lastStrokeMm) <= 0.02 * m_lastStrokeMm) return;
        m_lastStrokeMm = mm;
        add(Sev::Info, Cat::Session,
            tr("Stroke measured: %1 mm end-stop to end-stop").arg(model->toDisplayMm(mm), 0, 'f', 0));
    });
    connect(model, &RobotModel::modelReset, this, [this]() { m_lastStrokeMm = 0; });
    connect(link, &RobotConnection::commandSent, this, [this](const QString &cmd, const QString &origin, qint64 t) {
        add(Sev::Info, Cat::Command, origin == QLatin1String("operator") ? tr("Sent %1").arg(cmd)
                                                                         : tr("Sent %1 (%2)").arg(cmd, origin), t);
    });
    connect(link, &RobotConnection::refused, this, [this](const Refusal &r, qint64 t) {
        add(Sev::Warning, Cat::Refusal, r.command == QLatin1String("?")
                                            ? tr("Robot did not understand a command (%1)").arg(r.reason)
                                            : tr("Robot refused %1: %2").arg(r.command, r.reason), t);
    });
    connect(link, &RobotConnection::linkMessage, this, [this](const QString &msg, bool err) {
        add(err ? Sev::Warning : Sev::Info, Cat::Link, msg);
    });
    connect(link, &RobotConnection::statusChanged, this, [this, link](RobotConnection::Status s, const QString &) {
        if (s == RobotConnection::Status::Live)
            add(Sev::Good, Cat::Link, tr("Telemetry flowing from %1").arg(link->transport() ? link->transport()->endpoint()
                                                                                             : QString()));
        else if (s == RobotConnection::Status::Stale)
            add(Sev::Warning, Cat::Link, tr("Telemetry stopped (link open, no frames)"));
    });
    connect(link, &RobotConnection::targetChanged, this, [this]() { m_lastHealthKey.clear(); });
    connect(link, &RobotConnection::healthUpdated, this, [this](const RobotHealth &h) {
        const QString key = h.firmware + h.resetReason + h.ota;
        if (key == m_lastHealthKey) return;
        m_lastHealthKey = key;
        const Sev sev = h.ota == QLatin1String("rolled_back") || Protocol::resetWasUnexpected(h.resetReason)
                            ? Sev::Warning
                            : Sev::Info;
        add(sev, Cat::Firmware, tr("Firmware %1, last reset: %2. %3")
                                    .arg(h.firmware, Protocol::resetReasonText(h.resetReason),
                                         Protocol::otaStateText(h.ota)), h.tMs);
    });
}

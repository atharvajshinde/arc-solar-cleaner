#include "SessionStore.h"

#include <QDateTime>
#include <QDir>
#include <QFile>
#include <QJsonDocument>

#include <algorithm>

SessionStore::SessionStore(QObject *parent)
    : QAbstractTableModel(parent)
{
}

void SessionStore::setDirectory(const QString &dir)
{
    m_dir = dir;
    reload();
}

void SessionStore::reload()
{
    beginResetModel();
    m_rows.clear();
    const QDir d(m_dir);
    for (const QString &name : d.entryList({QStringLiteral("*.json")}, QDir::Files)) {
        QFile f(d.filePath(name));
        if (!f.open(QIODevice::ReadOnly)) continue;
        const QJsonDocument doc = QJsonDocument::fromJson(f.readAll());
        if (!doc.isObject() || doc.object().value(QLatin1String("format")).toString() != QLatin1String("arc-session"))
            continue;
        m_rows.append(SessionSummary::fromJson(doc.object()));
    }
    std::sort(m_rows.begin(), m_rows.end(),
              [](const SessionSummary &a, const SessionSummary &b) { return a.startMs > b.startMs; });
    endResetModel();
}

void SessionStore::upsert(const SessionSummary &s)
{
    const int i = indexOf(s.id);
    if (i >= 0) {
        m_rows[i] = s;
        Q_EMIT dataChanged(index(i, 0), index(i, ColumnCount - 1));
        return;
    }
    int pos = 0;
    while (pos < m_rows.size() && m_rows.at(pos).startMs > s.startMs) ++pos;
    beginInsertRows({}, pos, pos);
    m_rows.insert(pos, s);
    endInsertRows();
}

bool SessionStore::remove(const QString &id, QString *error)
{
    const int i = indexOf(id);
    if (i < 0) return false;
    const SessionSummary s = m_rows.at(i);
    const QDir d(m_dir);
    if (!QFile::remove(d.filePath(s.id + QStringLiteral(".json")))) {
        if (error) *error = tr("Could not delete the run summary.");
        return false;
    }
    if (!s.recordingFile.isEmpty()) QFile::remove(d.filePath(s.recordingFile));
    beginRemoveRows({}, i, i);
    m_rows.removeAt(i);
    endRemoveRows();
    return true;
}

int SessionStore::indexOf(const QString &id) const
{
    for (int i = 0; i < m_rows.size(); ++i) {
        if (m_rows.at(i).id == id) return i;
    }
    return -1;
}

QString SessionStore::recordingPath(const SessionSummary &s) const
{
    return s.recordingFile.isEmpty() ? QString() : QDir(m_dir).filePath(s.recordingFile);
}

SessionStore::Totals SessionStore::totals() const
{
    Totals t;
    for (const SessionSummary &s : m_rows) {
        ++t.runs;
        if (s.result == SessionSummary::Result::Completed) ++t.completed;
        t.hours += s.durationS() / 3600.0;
        t.distanceM += s.distanceDisplayMm() / 1000.0;
        t.energyWh += s.energyWh;
    }
    return t;
}

QString SessionStore::formatDuration(double seconds)
{
    const qint64 s = qint64(std::llround(std::max(0.0, seconds)));
    if (s >= 3600) return QStringLiteral("%1 h %2 min").arg(s / 3600).arg((s % 3600) / 60, 2, 10, QLatin1Char('0'));
    if (s >= 60) return QStringLiteral("%1 min %2 s").arg(s / 60).arg(s % 60, 2, 10, QLatin1Char('0'));
    return QStringLiteral("%1 s").arg(s);
}

int SessionStore::rowCount(const QModelIndex &parent) const
{
    return parent.isValid() ? 0 : int(m_rows.size());
}

int SessionStore::columnCount(const QModelIndex &parent) const
{
    return parent.isValid() ? 0 : ColumnCount;
}

QVariant SessionStore::data(const QModelIndex &index, int role) const
{
    if (!index.isValid() || index.row() >= m_rows.size()) return {};
    const SessionSummary &s = m_rows.at(index.row());
    if (role == ResultRole) return int(s.result);
    if (role == IdRole) return s.id;
    if (role == Qt::TextAlignmentRole) {
        return index.column() >= DurationColumn && index.column() <= PeakCurrentColumn
                   ? QVariant(Qt::AlignRight | Qt::AlignVCenter)
                   : QVariant(Qt::AlignLeft | Qt::AlignVCenter);
    }
    if (role == Qt::ToolTipRole && index.column() == ResultColumn) return s.resultDetail;
    if (role != Qt::DisplayRole) return {};
    switch (index.column()) {
    case StartedColumn: return QDateTime::fromMSecsSinceEpoch(s.startMs).toString(QStringLiteral("ddd d MMM yyyy  HH:mm"));
    case RobotColumn: return s.robotName;
    case DurationColumn: return formatDuration(s.durationS());
    case DistanceColumn: return QStringLiteral("%1 m").arg(s.distanceDisplayMm() / 1000.0, 0, 'f', 2);
    case EnergyColumn: return QStringLiteral("%1 Wh").arg(s.energyWh, 0, 'f', 2);
    case MinVoltageColumn: return s.minV > 0 ? QStringLiteral("%1 V").arg(s.minV, 0, 'f', 2) : QStringLiteral("–");
    case PeakCurrentColumn: return QStringLiteral("%1 A").arg(s.peakCurrentA, 0, 'f', 2);
    case ResultColumn: return s.resultTitle();
    }
    return {};
}

QVariant SessionStore::headerData(int section, Qt::Orientation o, int role) const
{
    if (o != Qt::Horizontal || role != Qt::DisplayRole) return {};
    switch (section) {
    case StartedColumn: return tr("Started");
    case RobotColumn: return tr("Robot");
    case DurationColumn: return tr("Duration");
    case DistanceColumn: return tr("Distance");
    case EnergyColumn: return tr("Energy");
    case MinVoltageColumn: return tr("Lowest battery");
    case PeakCurrentColumn: return tr("Peak current");
    case ResultColumn: return tr("Result");
    }
    return {};
}

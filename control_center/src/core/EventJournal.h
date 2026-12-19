#pragma once

#include <QAbstractTableModel>
#include <QFile>
#include <QList>

class RobotConnection;
class RobotModel;

struct JournalEntry {
    enum class Severity { Info, Good, Warning, Error };
    enum class Category { State, Fault, Warning, Command, Refusal, Link, Program, Session, Firmware, Note };
    qint64 tMs = 0;
    Severity severity = Severity::Info;
    Category category = Category::Note;
    QString message;
};

// Everything that happened, in order: state changes, faults, commands, refusals,
// link events. Shown on the Journal page and appended to a daily log file.
class EventJournal : public QAbstractTableModel
{
    Q_OBJECT
public:
    enum Column { TimeColumn, CategoryColumn, MessageColumn, ColumnCount };
    enum Role { SeverityRole = Qt::UserRole + 1, CategoryRole, TimestampRole };

    explicit EventJournal(QObject *parent = nullptr);
    ~EventJournal() override;

    // Feeds the journal from a connection and its model.
    void attach(RobotConnection *link, RobotModel *model);
    void setLogDirectory(const QString &dir);

    void add(JournalEntry::Severity sev, JournalEntry::Category cat, const QString &message, qint64 tMs = 0);
    void clear();
    const QList<JournalEntry> &entries() const { return m_entries; }
    bool exportCsv(const QString &path, QString *error = nullptr) const;
    // Set while replaying: entries then carry the recorded time and skip the log file.
    void setReplayMode(bool replay) { m_replay = replay; }

    static QString categoryName(JournalEntry::Category c);
    static QString severityName(JournalEntry::Severity s);

    int rowCount(const QModelIndex &parent = {}) const override;
    int columnCount(const QModelIndex &parent = {}) const override;
    QVariant data(const QModelIndex &index, int role) const override;
    QVariant headerData(int section, Qt::Orientation o, int role) const override;

Q_SIGNALS:
    void entryAdded(const JournalEntry &e);

private:
    void writeToLog(const JournalEntry &e);

    QList<JournalEntry> m_entries;
    QString m_logDir;
    QFile m_log;
    QString m_logDay;
    bool m_replay = false;
    QString m_lastHealthKey;
    double m_lastStrokeMm = 0;
};

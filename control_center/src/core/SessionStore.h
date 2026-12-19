#pragma once

#include <QAbstractTableModel>
#include <QList>

#include "SessionRecorder.h"

// The cleaning runs saved on this computer, newest first.
class SessionStore : public QAbstractTableModel
{
    Q_OBJECT
public:
    enum Column { StartedColumn, RobotColumn, DurationColumn, DistanceColumn, EnergyColumn, MinVoltageColumn,
                  PeakCurrentColumn, ResultColumn, ColumnCount };
    enum Role { ResultRole = Qt::UserRole + 1, IdRole };

    explicit SessionStore(QObject *parent = nullptr);

    void setDirectory(const QString &dir);
    QString directory() const { return m_dir; }
    void reload();
    // Adds or refreshes one run without rescanning the folder.
    void upsert(const SessionSummary &s);
    bool remove(const QString &id, QString *error = nullptr);

    int count() const { return int(m_rows.size()); }
    const SessionSummary &at(int row) const { return m_rows.at(row); }
    int indexOf(const QString &id) const;
    QString recordingPath(const SessionSummary &s) const;

    struct Totals {
        int runs = 0;
        int completed = 0;
        double hours = 0;
        double distanceM = 0;
        double energyWh = 0;
    };
    Totals totals() const;

    static QString formatDuration(double seconds);

    int rowCount(const QModelIndex &parent = {}) const override;
    int columnCount(const QModelIndex &parent = {}) const override;
    QVariant data(const QModelIndex &index, int role) const override;
    QVariant headerData(int section, Qt::Orientation o, int role) const override;

private:
    QString m_dir;
    QList<SessionSummary> m_rows;
};

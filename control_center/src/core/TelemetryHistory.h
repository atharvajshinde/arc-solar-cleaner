#pragma once

#include <QList>
#include <QObject>

#include <cmath>
#include <deque>

#include "Protocol.h"

struct Recording;

struct HistorySample {
    qint64 t = 0;
    float vBat = 0;
    float iA = 0;
    float pW = 0;
    float speedPct = 0;
    float skewMm = 0;     // firmware mm
    float posMm = NAN;    // firmware mm from home, NaN while unknown
    RobotState state = RobotState::Unknown;
    quint8 fault = 0;
    quint8 warn = 0;
    quint8 limits = 0;
};

struct StateSpan {
    qint64 start = 0;
    qint64 end = 0;
    RobotState state = RobotState::Unknown;
};

// Time series of everything the charts and reports show. Six hours at 10 Hz by default.
class TelemetryHistory : public QObject
{
    Q_OBJECT
public:
    explicit TelemetryHistory(QObject *parent = nullptr, int capacity = 6 * 3600 * 10);

    void append(const HistorySample &s);
    void clear();

    bool isEmpty() const { return m_samples.empty(); }
    int size() const { return int(m_samples.size()); }
    const HistorySample &at(int i) const { return m_samples[size_t(i)]; }
    qint64 firstTime() const { return isEmpty() ? 0 : m_samples.front().t; }
    qint64 lastTime() const { return isEmpty() ? 0 : m_samples.back().t; }

    int lowerBound(qint64 t) const;  // first index with time >= t
    int nearest(qint64 t) const;     // index closest to t, -1 when empty
    QList<StateSpan> spans(qint64 t0, qint64 t1) const;

    // Rebuilds a history from a recording (positions re-derived from pass_mm).
    void loadRecording(const Recording &rec, double strokeMm);

Q_SIGNALS:
    void appended();
    void cleared();

private:
    std::deque<HistorySample> m_samples;
    int m_capacity;
};

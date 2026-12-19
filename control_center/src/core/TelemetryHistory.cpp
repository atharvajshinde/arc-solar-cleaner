#include "TelemetryHistory.h"

#include <algorithm>

#include "PositionTracker.h"
#include "Recording.h"

TelemetryHistory::TelemetryHistory(QObject *parent, int capacity)
    : QObject(parent)
    , m_capacity(std::max(100, capacity))
{
}

void TelemetryHistory::append(const HistorySample &s)
{
    if (!m_samples.empty() && s.t < m_samples.back().t) return;  // never go back in time
    m_samples.push_back(s);
    while (int(m_samples.size()) > m_capacity) m_samples.pop_front();
    Q_EMIT appended();
}

void TelemetryHistory::clear()
{
    m_samples.clear();
    Q_EMIT cleared();
}

int TelemetryHistory::lowerBound(qint64 t) const
{
    const auto it = std::lower_bound(m_samples.begin(), m_samples.end(), t,
                                     [](const HistorySample &s, qint64 v) { return s.t < v; });
    return int(it - m_samples.begin());
}

int TelemetryHistory::nearest(qint64 t) const
{
    if (m_samples.empty()) return -1;
    const int i = lowerBound(t);
    if (i <= 0) return 0;
    if (i >= size()) return size() - 1;
    return (t - at(i - 1).t) <= (at(i).t - t) ? i - 1 : i;
}

QList<StateSpan> TelemetryHistory::spans(qint64 t0, qint64 t1) const
{
    QList<StateSpan> out;
    if (m_samples.empty()) return out;
    int i = std::max(0, lowerBound(t0) - 1);
    for (; i < size(); ++i) {
        const HistorySample &s = at(i);
        if (s.t > t1) break;
        if (!out.isEmpty() && out.back().state == s.state && s.t - out.back().end < 1500) {
            out.back().end = s.t;
        } else {
            if (!out.isEmpty() && s.t - out.back().end < 1500) out.back().end = s.t;
            out.append({s.t, s.t, s.state});
        }
    }
    return out;
}

void TelemetryHistory::loadRecording(const Recording &rec, double strokeMm)
{
    m_samples.clear();
    PositionTracker tracker;
    tracker.reset(strokeMm);
    for (const RecordedEntry &e : rec.entries) {
        if (e.kind != RecordedEntry::Kind::Frame) continue;
        const auto t = Protocol::parseTelemetry(e.frame, e.tMs);
        if (!t) continue;
        tracker.update(*t);
        HistorySample s;
        s.t = t->tMs;
        s.vBat = float(t->vBat);
        s.iA = float(t->iMa / 1000.0);
        s.pW = float(t->pW);
        s.speedPct = float(t->speedPct);
        s.skewMm = float(t->skewMm);
        s.posMm = tracker.known() ? float(tracker.positionMm()) : NAN;
        s.state = t->state;
        s.fault = quint8(t->fault);
        s.warn = quint8(t->warn);
        s.limits = quint8(t->limits);
        if (m_samples.empty() || s.t >= m_samples.back().t) m_samples.push_back(s);
    }
    while (int(m_samples.size()) > m_capacity) m_samples.pop_front();
    Q_EMIT cleared();
    Q_EMIT appended();
}

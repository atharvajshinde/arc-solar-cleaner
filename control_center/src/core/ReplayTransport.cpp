#include "ReplayTransport.h"

#include <QFileInfo>

namespace {
constexpr qint64 kGapSkipMs = 3000;  // quiet stretches longer than this are skipped
}

ReplayTransport::ReplayTransport(const QString &path, QObject *parent)
    : Transport(parent)
    , m_path(path)
{
    m_timer.setInterval(20);
    m_timer.setTimerType(Qt::PreciseTimer);
    connect(&m_timer, &QTimer::timeout, this, &ReplayTransport::tick);
}

QString ReplayTransport::endpoint() const
{
    return QFileInfo(m_path).fileName();
}

void ReplayTransport::open()
{
    QString error;
    m_rec = loadRecording(m_path, &error);
    if (!m_rec) {
        Q_EMIT errorOccurred(error);
        Q_EMIT closed(error);
        return;
    }
    m_next = 0;
    m_pos = 0;
    Q_EMIT opened();
    Q_EMIT positionChanged(0, durationMs());
    play();
}

void ReplayTransport::close()
{
    if (!m_rec) return;
    m_timer.stop();
    m_playing = false;
    m_rec.reset();
    Q_EMIT closed(tr("Replay closed"));
}

void ReplayTransport::restartClock()
{
    m_clockBase = m_pos;
    m_clock.restart();
}

void ReplayTransport::play()
{
    if (!m_rec || m_playing) return;
    if (m_pos >= durationMs()) seek(0);
    m_playing = true;
    restartClock();
    m_timer.start();
    Q_EMIT playingChanged(true);
}

void ReplayTransport::pause()
{
    if (!m_playing) return;
    m_playing = false;
    m_timer.stop();
    Q_EMIT playingChanged(false);
}

void ReplayTransport::setSpeed(double factor)
{
    m_speed = std::clamp(factor, 0.1, 100.0);
    restartClock();
}

void ReplayTransport::seek(qint64 posMs)
{
    if (!m_rec) return;
    posMs = std::clamp<qint64>(posMs, 0, durationMs());
    if (posMs < m_pos) {
        m_next = 0;
        m_pos = 0;
        Q_EMIT historyReset();
    }
    emitUpTo(posMs);
    m_pos = posMs;
    restartClock();
    Q_EMIT positionChanged(m_pos, durationMs());
}

void ReplayTransport::tick()
{
    if (!m_rec) return;
    qint64 target = m_clockBase + qint64(double(m_clock.elapsed()) * m_speed);
    if (m_skipGaps && m_next < m_rec->entries.size()) {
        const qint64 nextPos = m_rec->entries.at(m_next).tMs - m_rec->firstMs;
        if (nextPos - m_pos > kGapSkipMs && target < nextPos) {
            m_pos = nextPos - 50;
            restartClock();
            target = m_pos;
        }
    }
    emitUpTo(target);
    m_pos = std::min(target, durationMs());
    Q_EMIT positionChanged(m_pos, durationMs());
    if (m_next >= m_rec->entries.size()) {
        pause();
        Q_EMIT finished();
    }
}

void ReplayTransport::emitUpTo(qint64 posMs)
{
    const qint64 limit = m_rec->firstMs + posMs;
    while (m_next < m_rec->entries.size() && m_rec->entries.at(m_next).tMs <= limit) {
        const RecordedEntry &e = m_rec->entries.at(m_next++);
        switch (e.kind) {
        case RecordedEntry::Kind::Frame:
            Q_EMIT jsonReceived(e.frame, e.tMs, 0);
            break;
        case RecordedEntry::Kind::Command:
            Q_EMIT textReceived(QStringLiteral("TX >> ") + e.text, e.tMs);
            break;
        case RecordedEntry::Kind::Text:
            Q_EMIT textReceived(e.text, e.tMs);
            break;
        }
    }
}

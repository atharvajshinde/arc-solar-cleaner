#pragma once

#include "Recording.h"
#include "Transport.h"

#include <QElapsedTimer>
#include <QTimer>

#include <optional>

// Plays a recording back through the normal pipeline, at its original pace or
// faster. Long quiet stretches (a thermal rest, a robot left idle) can be skipped.
class ReplayTransport : public Transport
{
    Q_OBJECT
public:
    explicit ReplayTransport(const QString &path, QObject *parent = nullptr);

    Kind kind() const override { return Kind::Replay; }
    void open() override;
    void close() override;
    bool isOpen() const override { return m_rec.has_value(); }
    bool sendCommand(const QString &) override { return false; }
    bool canSendCommands() const override { return false; }
    QString endpoint() const override;
    int staleAfterMs() const override { return 24 * 3600 * 1000; }

    const Recording *recording() const { return m_rec ? &*m_rec : nullptr; }
    qint64 positionMs() const { return m_pos; }
    qint64 durationMs() const { return m_rec ? m_rec->durationMs() : 0; }
    bool isPlaying() const { return m_playing; }
    double speed() const { return m_speed; }
    bool skipsGaps() const { return m_skipGaps; }

    void play();
    void pause();
    void setSpeed(double factor);
    void setSkipGaps(bool skip) { m_skipGaps = skip; }
    void seek(qint64 posMs);

Q_SIGNALS:
    void positionChanged(qint64 posMs, qint64 durationMs);
    void playingChanged(bool playing);
    void finished();

private:
    void tick();
    void emitUpTo(qint64 posMs);
    void restartClock();

    QString m_path;
    std::optional<Recording> m_rec;
    int m_next = 0;
    qint64 m_pos = 0;
    qint64 m_clockBase = 0;
    QElapsedTimer m_clock;
    QTimer m_timer;
    double m_speed = 1.0;
    bool m_playing = false;
    bool m_skipGaps = true;
};

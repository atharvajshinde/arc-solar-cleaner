#pragma once

#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QObject>
#include <QPointer>
#include <QTimer>

#include <optional>

#include "Protocol.h"
#include "Transport.h"

class ReplayTransport;

struct ConnectionTarget {
    enum class Kind { WiFi, Serial, Simulator, Replay };
    Kind kind = Kind::WiFi;
    QString host;       // WiFi and Simulator: "192.168.4.1" or "127.0.0.1:8765"
    QString device;     // Serial: /dev/ttyUSB0
    QString file;       // Replay: recording path
    QString label;      // what the operator picked
    QString profileId;  // robot profile that holds geometry and calibration

    bool hasHttp() const { return kind == Kind::WiFi || kind == Kind::Simulator; }
    QString httpBase() const { return QStringLiteral("http://%1").arg(host); }
    QString kindName() const;
};

struct LinkStats {
    qint64 openedAtMs = 0;
    quint64 frames = 0;
    quint64 bytes = 0;
    double rateHz = 0;
    int rttMs = -1;
    qint64 lastFrameMs = 0;
    int gaps = 0;           // telemetry gaps longer than half a second
    qint64 maxGapMs = 0;
    int reconnects = 0;
    int refusals = 0;
    int commandsSent = 0;
};

// Owns the active transport. Reconnects on its own, notices when telemetry
// stops while the socket stays open ("stale"), polls /health on Wi-Fi, and
// turns raw frames into Telemetry, Refusal and log events.
class RobotConnection : public QObject
{
    Q_OBJECT
public:
    enum class Status { Disconnected, Connecting, Live, Stale, Reconnecting };
    Q_ENUM(Status)

    explicit RobotConnection(QObject *parent = nullptr);
    ~RobotConnection() override;

    void open(const ConnectionTarget &target);
    void close();

    // Sends a command if the link can carry one. origin names who asked
    // ("operator", "program", "commissioning", ...) for the journal.
    bool send(const QString &cmd, const QString &origin = QStringLiteral("operator"));

    Status status() const { return m_status; }
    QString statusText() const;
    bool isOpen() const;
    bool isLive() const { return m_status == Status::Live; }
    bool canCommand() const;
    bool hasTarget() const { return m_hasTarget; }
    const ConnectionTarget &target() const { return m_target; }
    Transport *transport() const { return m_transport; }
    ReplayTransport *replay() const;
    const LinkStats &stats() const { return m_stats; }
    qint64 lastFrameAgeMs() const;

    bool supportsHttp() const { return m_hasTarget && m_target.hasHttp(); }
    std::optional<RobotHealth> health() const { return m_health; }
    void refreshHealth();

Q_SIGNALS:
    void statusChanged(RobotConnection::Status status, const QString &message);
    void targetChanged();
    void telemetryReceived(const Telemetry &t);
    void frameReceived(const QJsonObject &obj, qint64 tMs);
    void refused(const Refusal &r, qint64 tMs);
    void textReceived(const QString &line, qint64 tMs);
    void commandSent(const QString &cmd, const QString &origin, qint64 tMs);
    void linkMessage(const QString &message, bool isError);
    void healthUpdated(const RobotHealth &h);
    void healthFailed(const QString &error);
    void statsChanged();
    void historyReset();

private:
    void setStatus(Status s, const QString &message);
    void attach(Transport *t);
    void onOpened();
    void onClosed(const QString &reason);
    void onJson(const QJsonObject &obj, qint64 tMs, int bytes);
    void scheduleReconnect();
    void checkStale();

    ConnectionTarget m_target;
    bool m_hasTarget = false;
    bool m_wantOpen = false;
    QPointer<Transport> m_transport;
    Status m_status = Status::Disconnected;
    LinkStats m_stats;
    std::optional<RobotHealth> m_health;

    QTimer m_reconnectTimer;
    QTimer m_staleTimer;
    QTimer m_rateTimer;
    QTimer m_healthTimer;
    quint64 m_framesAtLastRate = 0;
    bool m_healthPending = false;
    QNetworkAccessManager m_http;
};

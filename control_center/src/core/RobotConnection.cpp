#include "RobotConnection.h"

#include <QDateTime>
#include <QJsonDocument>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QUrl>

#include "ReplayTransport.h"
#include "SerialTransport.h"
#include "WebSocketTransport.h"

namespace {
constexpr int kReconnectMs = 2000;
constexpr int kHealthPeriodMs = 5000;
constexpr qint64 kGapMs = 500;

qint64 nowMs()
{
    return QDateTime::currentMSecsSinceEpoch();
}
}  // namespace

QString ConnectionTarget::kindName() const
{
    switch (kind) {
    case Kind::WiFi: return QObject::tr("Wi-Fi");
    case Kind::Serial: return QObject::tr("USB serial");
    case Kind::Simulator: return QObject::tr("Simulator");
    case Kind::Replay: return QObject::tr("Replay");
    }
    return {};
}

RobotConnection::RobotConnection(QObject *parent)
    : QObject(parent)
{
    m_reconnectTimer.setSingleShot(true);
    connect(&m_reconnectTimer, &QTimer::timeout, this, [this]() {
        if (m_wantOpen && m_transport && !m_transport->isOpen()) {
            ++m_stats.reconnects;
            m_transport->open();
        }
    });

    m_staleTimer.setInterval(200);
    connect(&m_staleTimer, &QTimer::timeout, this, &RobotConnection::checkStale);

    m_rateTimer.setInterval(1000);
    connect(&m_rateTimer, &QTimer::timeout, this, [this]() {
        m_stats.rateHz = double(m_stats.frames - m_framesAtLastRate);
        m_framesAtLastRate = m_stats.frames;
        Q_EMIT statsChanged();
    });

    m_healthTimer.setInterval(kHealthPeriodMs);
    connect(&m_healthTimer, &QTimer::timeout, this, &RobotConnection::refreshHealth);
}

RobotConnection::~RobotConnection()
{
    m_wantOpen = false;
    if (m_transport) {
        m_transport->disconnect(this);
        m_transport->close();
        delete m_transport;
    }
}

QString RobotConnection::statusText() const
{
    switch (m_status) {
    case Status::Disconnected: return tr("Disconnected");
    case Status::Connecting: return tr("Connecting");
    case Status::Live: return tr("Live");
    case Status::Stale: return tr("No telemetry");
    case Status::Reconnecting: return tr("Reconnecting");
    }
    return {};
}

bool RobotConnection::isOpen() const
{
    return m_transport && m_transport->isOpen();
}

bool RobotConnection::canCommand() const
{
    return isOpen() && m_transport->canSendCommands();
}

ReplayTransport *RobotConnection::replay() const
{
    return qobject_cast<ReplayTransport *>(m_transport.data());
}

qint64 RobotConnection::lastFrameAgeMs() const
{
    return m_stats.lastFrameMs > 0 ? nowMs() - m_stats.lastFrameMs : -1;
}

void RobotConnection::setStatus(Status s, const QString &message)
{
    if (s == m_status && message.isEmpty()) return;
    m_status = s;
    Q_EMIT statusChanged(s, message.isEmpty() ? statusText() : message);
}

void RobotConnection::open(const ConnectionTarget &target)
{
    close();
    m_target = target;
    m_hasTarget = true;
    m_wantOpen = true;
    m_stats = LinkStats{};
    m_framesAtLastRate = 0;
    m_health.reset();

    Transport *t = nullptr;
    switch (target.kind) {
    case ConnectionTarget::Kind::WiFi:
    case ConnectionTarget::Kind::Simulator:
        t = new WebSocketTransport(target.host, this);
        break;
    case ConnectionTarget::Kind::Serial:
        t = new SerialTransport(target.device, 200, this);
        break;
    case ConnectionTarget::Kind::Replay:
        t = new ReplayTransport(target.file, this);
        break;
    }
    attach(t);
    Q_EMIT targetChanged();
    setStatus(Status::Connecting, tr("Connecting to %1…").arg(t->endpoint()));
    m_rateTimer.start();
    m_staleTimer.start();
    t->open();
}

void RobotConnection::close()
{
    m_wantOpen = false;
    m_reconnectTimer.stop();
    m_healthTimer.stop();
    m_staleTimer.stop();
    m_rateTimer.stop();
    if (m_transport) {
        Transport *t = m_transport;
        m_transport = nullptr;
        t->disconnect(this);
        t->close();
        t->deleteLater();
        Q_EMIT linkMessage(tr("Disconnected from %1").arg(t->endpoint()), false);
    }
    const bool had = m_hasTarget;
    m_hasTarget = false;
    m_health.reset();
    if (had) Q_EMIT targetChanged();
    setStatus(Status::Disconnected, tr("Disconnected"));
}

void RobotConnection::attach(Transport *t)
{
    m_transport = t;
    connect(t, &Transport::opened, this, &RobotConnection::onOpened);
    connect(t, &Transport::closed, this, &RobotConnection::onClosed);
    connect(t, &Transport::errorOccurred, this, [this](const QString &msg) { Q_EMIT linkMessage(msg, true); });
    connect(t, &Transport::jsonReceived, this, &RobotConnection::onJson);
    connect(t, &Transport::textReceived, this, &RobotConnection::textReceived);
    connect(t, &Transport::roundTripMeasured, this, [this](int ms) {
        m_stats.rttMs = ms;
        Q_EMIT statsChanged();
    });
    connect(t, &Transport::historyReset, this, [this]() {
        m_stats.lastFrameMs = 0;
        Q_EMIT historyReset();
    });
}

void RobotConnection::onOpened()
{
    m_stats.openedAtMs = nowMs();
    Q_EMIT linkMessage(tr("Link open: %1").arg(m_transport->endpoint()), false);
    setStatus(Status::Connecting, tr("Connected to %1, waiting for telemetry…").arg(m_transport->endpoint()));
    if (supportsHttp()) {
        refreshHealth();
        m_healthTimer.start();
    }
}

void RobotConnection::onClosed(const QString &reason)
{
    m_healthTimer.stop();
    if (!m_wantOpen) return;
    if (m_target.kind == ConnectionTarget::Kind::Replay) {
        setStatus(Status::Disconnected, reason);
        return;
    }
    const bool wasLive = m_status == Status::Live || m_status == Status::Stale;
    if (wasLive) Q_EMIT linkMessage(tr("Link lost: %1. Retrying every %2 s.").arg(reason).arg(kReconnectMs / 1000), true);
    setStatus(Status::Reconnecting, tr("%1 — retrying every %2 s").arg(reason).arg(kReconnectMs / 1000));
    scheduleReconnect();
}

void RobotConnection::scheduleReconnect()
{
    if (m_wantOpen && !m_reconnectTimer.isActive()) m_reconnectTimer.start(kReconnectMs);
}

void RobotConnection::checkStale()
{
    if (!isOpen() || m_status == Status::Reconnecting) return;
    const qint64 age = lastFrameAgeMs();
    if (m_status == Status::Live && m_transport && age > m_transport->staleAfterMs()) {
        setStatus(Status::Stale, tr("No telemetry for %1 s").arg(QString::number(age / 1000.0, 'f', 1)));
    } else if (m_status == Status::Stale && age > 0 && age % 1000 < 200) {
        setStatus(Status::Stale, tr("No telemetry for %1 s").arg(age / 1000));
    }
}

void RobotConnection::onJson(const QJsonObject &obj, qint64 tMs, int bytes)
{
    m_stats.bytes += quint64(std::max(0, bytes));
    Q_EMIT frameReceived(obj, tMs);

    if (const auto r = Protocol::parseRefusal(obj)) {
        ++m_stats.refusals;
        Q_EMIT refused(*r, tMs);
        return;
    }
    const auto t = Protocol::parseTelemetry(obj, tMs);
    if (!t) {
        Q_EMIT textReceived(QString::fromUtf8(QJsonDocument(obj).toJson(QJsonDocument::Compact)), tMs);
        return;
    }
    if (m_stats.lastFrameMs > 0) {
        const qint64 gap = tMs - m_stats.lastFrameMs;
        if (gap > kGapMs) ++m_stats.gaps;
        m_stats.maxGapMs = std::max(m_stats.maxGapMs, gap);
    }
    ++m_stats.frames;
    m_stats.lastFrameMs = m_target.kind == ConnectionTarget::Kind::Replay ? nowMs() : tMs;
    if (m_status != Status::Live) {
        const QString what = m_target.kind == ConnectionTarget::Kind::Replay ? tr("Replaying %1").arg(m_transport->endpoint())
                                                                             : tr("Live: %1").arg(m_transport->endpoint());
        setStatus(Status::Live, what);
    }
    Q_EMIT telemetryReceived(*t);
}

bool RobotConnection::send(const QString &cmd, const QString &origin)
{
    const QString c = cmd.trimmed();
    if (c.isEmpty()) return false;
    if (!canCommand()) {
        Q_EMIT linkMessage(tr("Not sent (no link): %1").arg(c), true);
        return false;
    }
    if (!m_transport->sendCommand(c)) {
        Q_EMIT linkMessage(tr("Could not send: %1").arg(c), true);
        return false;
    }
    ++m_stats.commandsSent;
    Q_EMIT commandSent(c, origin, nowMs());
    return true;
}

void RobotConnection::refreshHealth()
{
    if (!supportsHttp() || m_healthPending) return;
    QNetworkRequest req(QUrl(m_target.httpBase() + QStringLiteral("/health")));
    req.setTransferTimeout(2500);
    req.setAttribute(QNetworkRequest::CacheLoadControlAttribute, QNetworkRequest::AlwaysNetwork);
    m_healthPending = true;
    QNetworkReply *reply = m_http.get(req);
    const QString base = m_target.httpBase();
    connect(reply, &QNetworkReply::finished, this, [this, reply, base]() {
        reply->deleteLater();
        m_healthPending = false;
        if (!m_hasTarget || base != m_target.httpBase()) return;
        if (reply->error() != QNetworkReply::NoError) {
            Q_EMIT healthFailed(reply->errorString());
            return;
        }
        const QJsonDocument doc = QJsonDocument::fromJson(reply->readAll());
        const auto h = Protocol::parseHealth(doc.object(), nowMs());
        if (!h) {
            Q_EMIT healthFailed(tr("Unexpected /health reply"));
            return;
        }
        m_health = *h;
        Q_EMIT healthUpdated(*h);
    });
}

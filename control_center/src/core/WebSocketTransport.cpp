#include "WebSocketTransport.h"

#include <QDateTime>
#include <QJsonDocument>
#include <QUrl>

WebSocketTransport::WebSocketTransport(const QString &host, QObject *parent)
    : Transport(parent)
    , m_host(host.trimmed())
{
    connect(&m_socket, &QWebSocket::connected, this, [this]() {
        m_pingTimer.start();
        Q_EMIT opened();
    });
    connect(&m_socket, &QWebSocket::disconnected, this, [this]() {
        m_pingTimer.stop();
        const QString why = m_closing ? tr("Closed") : (m_socket.closeReason().isEmpty() ? tr("Connection closed")
                                                                                         : m_socket.closeReason());
        Q_EMIT closed(why);
    });
    connect(&m_socket, &QWebSocket::errorOccurred, this, [this](QAbstractSocket::SocketError) {
        if (!m_closing) Q_EMIT errorOccurred(m_socket.errorString());
    });
    connect(&m_socket, &QWebSocket::textMessageReceived, this, &WebSocketTransport::onText);
    connect(&m_socket, &QWebSocket::pong, this, [this](quint64 elapsedMs, const QByteArray &) {
        Q_EMIT roundTripMeasured(int(elapsedMs));
    });

    m_pingTimer.setInterval(2000);
    connect(&m_pingTimer, &QTimer::timeout, this, [this]() {
        if (m_socket.state() == QAbstractSocket::ConnectedState) m_socket.ping();
    });
}

QString WebSocketTransport::endpoint() const
{
    return QStringLiteral("ws://%1/ws").arg(m_host);
}

void WebSocketTransport::open()
{
    m_closing = false;
    m_socket.abort();
    m_socket.open(QUrl(endpoint()));
}

void WebSocketTransport::close()
{
    m_closing = true;
    m_pingTimer.stop();
    if (m_socket.state() == QAbstractSocket::UnconnectedState) return;
    m_socket.close();
}

bool WebSocketTransport::isOpen() const
{
    return m_socket.state() == QAbstractSocket::ConnectedState;
}

bool WebSocketTransport::sendCommand(const QString &cmd)
{
    if (!isOpen()) return false;
    return m_socket.sendTextMessage(cmd) > 0;
}

void WebSocketTransport::onText(const QString &msg)
{
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    const QByteArray bytes = msg.toUtf8();
    QJsonParseError err;
    const QJsonDocument doc = QJsonDocument::fromJson(bytes, &err);
    if (err.error == QJsonParseError::NoError && doc.isObject()) {
        Q_EMIT jsonReceived(doc.object(), now, int(bytes.size()));
    } else {
        Q_EMIT textReceived(msg, now);
    }
}

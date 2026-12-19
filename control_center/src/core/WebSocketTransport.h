#pragma once

#include "Transport.h"

#include <QTimer>
#include <QWebSocket>

// ws://<host>/ws on the robot's SoftAP (ARC_GANTRY_SCADA) or the simulator.
// Pings every 2 s; the ESP32's AsyncWebSocket answers, which gives the round trip.
class WebSocketTransport : public Transport
{
    Q_OBJECT
public:
    explicit WebSocketTransport(const QString &host, QObject *parent = nullptr);

    Kind kind() const override { return Kind::WebSocket; }
    void open() override;
    void close() override;
    bool isOpen() const override;
    bool sendCommand(const QString &cmd) override;
    QString endpoint() const override;

    QString host() const { return m_host; }

private:
    void onText(const QString &msg);

    QString m_host;
    QWebSocket m_socket;
    QTimer m_pingTimer;
    bool m_closing = false;
};

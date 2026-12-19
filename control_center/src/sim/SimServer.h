#pragma once

#include <QElapsedTimer>
#include <QHash>
#include <QHostAddress>
#include <QList>
#include <QMetaType>
#include <QObject>
#include <QPointer>

#include "SimRobot.h"

class QTcpServer;
class QTcpSocket;
class QTimer;
class QWebSocket;
class QWebSocketServer;

struct SimStatus {
    double carriageM = 0;      // mean bogie position, m from home
    double skewM = 0;          // true left minus right
    double speedMps = 0;
    double railM = 1.0;
    double packV = 0;
    double soc = 0;
    double currentMa = 0;
    QString state;
    int faults = 0;
    int clients = 0;
    double warp = 1.0;
    quint64 uptimeMs = 0;
    QString ota;               // ok | trial | rolled_back
    bool frontPressed = false;
    bool rearPressed = false;
    SimFaults injected;
};
Q_DECLARE_METATYPE(SimStatus)

// The simulated robot on the network: the same endpoints as the ESP32 firmware
// (ws://<addr>/ws, GET /health, GET+POST /update) on one TCP port, so the
// Control Center, a browser or a script cannot tell it from the real thing
// (except for "sim":true in /health).
class SimServer : public QObject
{
    Q_OBJECT
public:
    struct Options {
        QHostAddress bind = QHostAddress::LocalHost;
        quint16 port = 0;          // 0 = any free port
        double railM = 1.0;
        double warp = 1.0;
        QString otaUser = QStringLiteral("arc");
        QString otaPassword = QStringLiteral("ARC_Control_2026");
    };

    explicit SimServer(QObject *parent = nullptr);
    ~SimServer() override;

    quint16 port() const { return m_port; }
    QString errorString() const { return m_error; }
    const SimRobot &robot() const { return m_robot; }
    SimStatus status() const;

public Q_SLOTS:
    bool start(const SimServer::Options &options);
    void stop();
    void setFaults(const SimFaults &faults);
    void setBatterySoc(double soc);
    void setWarp(double factor);
    void setRailLength(double m);
    void placeCarriage(double xM);
    // brownout: an unexpected reset (FAULT_UNEXPECTED_RESET). Otherwise a power cycle.
    void simulateReset(bool brownout);
    void setNextUpdateFails(bool fails) { m_nextUpdateFails = fails; }
    void setRollerDutyUsed(quint32 ms) { m_robot.setRollerDutyUsed(ms); }

Q_SIGNALS:
    void started(quint16 port);
    void statusUpdated(const SimStatus &status);
    void logMessage(const QString &line);

private:
    struct HttpRequest {
        QByteArray method;
        QByteArray path;
        QHash<QByteArray, QByteArray> headers;  // lower-case names
        QByteArray body;
    };

    void onNewTcpConnection();
    void onTcpReadyRead(QTcpSocket *socket);
    void handleHttp(QTcpSocket *socket, const HttpRequest &req);
    void reply(QTcpSocket *socket, int status, const QByteArray &type, const QByteArray &body,
               const QByteArray &extraHeaders = {});
    bool authorized(const HttpRequest &req) const;
    void handleUpload(QTcpSocket *socket, const HttpRequest &req);
    void onWebSocket();
    void broadcast(const QByteArray &text);
    void tick();
    void sendTelemetry();
    void restartIntoUpdate();
    void dropClients();
    void log(const QString &line);

    SimRobot m_robot;
    Options m_opts;
    QTcpServer *m_tcp = nullptr;
    QWebSocketServer *m_ws = nullptr;
    QList<QWebSocket *> m_clients;
    QHash<QTcpSocket *, QByteArray> m_pending;
    QTimer *m_tick = nullptr;
    QTimer *m_telemetry = nullptr;
    QTimer *m_statusTimer = nullptr;
    QElapsedTimer m_clock;
    qint64 m_simulatedMs = 0;   // sim time already stepped, in real-time milliseconds x warp
    double m_stepDebt = 0;
    quint16 m_port = 0;
    QString m_error;
    double m_warp = 1.0;

    // Firmware update emulation (ota_policy.h rules)
    enum class Ota { Normal, Trial, RolledBack };
    Ota m_ota = Ota::Normal;
    bool m_operatorSeen = false;
    bool m_nextUpdateFails = false;
    bool m_trialWillFail = false;
    bool m_restartPending = false;
    QString m_lastState;
};

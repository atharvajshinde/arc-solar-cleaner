#pragma once

#include <QObject>
#include <QPointer>
#include <QThread>

#include "SimServer.h"

// Runs a SimServer on its own thread, so the simulated 100 Hz control loop keeps
// its pace while the GUI is busy (dialogs, big redraws).
class SimHost : public QObject
{
    Q_OBJECT
public:
    explicit SimHost(QObject *parent = nullptr);
    ~SimHost() override;

    void start(const SimServer::Options &options);
    void stop();
    bool isRunning() const { return m_port != 0; }
    quint16 port() const { return m_port; }
    QString address() const { return QStringLiteral("127.0.0.1:%1").arg(m_port); }
    const SimStatus &lastStatus() const { return m_status; }

    void setFaults(const SimFaults &f);
    void setBatterySoc(double soc);
    void setWarp(double factor);
    void setRailLength(double m);
    void placeCarriage(double xM);
    void simulateReset(bool brownout);
    void setNextUpdateFails(bool fails);
    void setRollerDutyUsed(quint32 ms);

Q_SIGNALS:
    void started(quint16 port);
    void failed(const QString &error);
    void stopped();
    void statusUpdated(const SimStatus &status);
    void logMessage(const QString &line);

private:
    QThread m_thread;
    QPointer<SimServer> m_server;
    quint16 m_port = 0;
    SimStatus m_status;
};

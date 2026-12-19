#include "SimHost.h"

SimHost::SimHost(QObject *parent)
    : QObject(parent)
{
    qRegisterMetaType<SimStatus>();
    qRegisterMetaType<SimFaults>();
    m_thread.setObjectName(QStringLiteral("arc-sim"));
}

SimHost::~SimHost()
{
    stop();
}

void SimHost::start(const SimServer::Options &options)
{
    if (m_server) return;
    if (!m_thread.isRunning()) m_thread.start();
    auto *server = new SimServer;
    server->moveToThread(&m_thread);
    m_server = server;
    connect(&m_thread, &QThread::finished, server, &QObject::deleteLater);
    connect(server, &SimServer::started, this, [this](quint16 port) {
        m_port = port;
        Q_EMIT started(port);
    });
    connect(server, &SimServer::statusUpdated, this, [this](const SimStatus &s) {
        m_status = s;
        Q_EMIT statusUpdated(s);
    });
    connect(server, &SimServer::logMessage, this, &SimHost::logMessage);
    QMetaObject::invokeMethod(server, [this, server, options]() {
        if (!server->start(options)) {
            const QString err = server->errorString();
            QMetaObject::invokeMethod(this, [this, err]() { Q_EMIT failed(err); }, Qt::QueuedConnection);
        }
    }, Qt::QueuedConnection);
}

void SimHost::stop()
{
    if (!m_server && !m_thread.isRunning()) return;
    if (m_server) {
        SimServer *server = m_server;
        QMetaObject::invokeMethod(server, [server]() {
            server->stop();
            server->deleteLater();
        }, Qt::BlockingQueuedConnection);
        m_server = nullptr;
    }
    m_thread.quit();
    m_thread.wait();
    const bool was = m_port != 0;
    m_port = 0;
    if (was) Q_EMIT stopped();
}

void SimHost::setFaults(const SimFaults &f)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, f]() { if (s) s->setFaults(f); }, Qt::QueuedConnection);
}

void SimHost::setBatterySoc(double soc)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, soc]() { if (s) s->setBatterySoc(soc); }, Qt::QueuedConnection);
}

void SimHost::setWarp(double factor)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, factor]() { if (s) s->setWarp(factor); }, Qt::QueuedConnection);
}

void SimHost::setRailLength(double m)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, m]() { if (s) s->setRailLength(m); }, Qt::QueuedConnection);
}

void SimHost::placeCarriage(double xM)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, xM]() { if (s) s->placeCarriage(xM); }, Qt::QueuedConnection);
}

void SimHost::simulateReset(bool brownout)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, brownout]() { if (s) s->simulateReset(brownout); }, Qt::QueuedConnection);
}

void SimHost::setNextUpdateFails(bool fails)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, fails]() { if (s) s->setNextUpdateFails(fails); }, Qt::QueuedConnection);
}

void SimHost::setRollerDutyUsed(quint32 ms)
{
    if (m_server) QMetaObject::invokeMethod(m_server, [s = m_server, ms]() { if (s) s->setRollerDutyUsed(ms); }, Qt::QueuedConnection);
}

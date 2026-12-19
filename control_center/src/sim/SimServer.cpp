#include "SimServer.h"

#include <QJsonDocument>
#include <QJsonObject>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTimer>
#include <QWebSocket>
#include <QWebSocketServer>

#include <cmath>

#include "ota_policy.h"

namespace {
constexpr int kMaxHeaderBytes = 16 * 1024;
constexpr int kMaxBodyBytes = 4 * 1024 * 1024;
}  // namespace

SimServer::SimServer(QObject *parent)
    : QObject(parent)
{
    qRegisterMetaType<SimStatus>();
    qRegisterMetaType<SimFaults>();
}

SimServer::~SimServer()
{
    stop();
}

bool SimServer::start(const Options &options)
{
    stop();
    m_opts = options;
    m_tcp = new QTcpServer(this);
    if (!m_tcp->listen(options.bind, options.port)) {
        m_error = m_tcp->errorString();
        delete m_tcp;
        m_tcp = nullptr;
        return false;
    }
    m_port = m_tcp->serverPort();
    connect(m_tcp, &QTcpServer::newConnection, this, &SimServer::onNewTcpConnection);

    m_ws = new QWebSocketServer(QStringLiteral("A.R.C. simulator"), QWebSocketServer::NonSecureMode, this);
    connect(m_ws, &QWebSocketServer::newConnection, this, &SimServer::onWebSocket);

    m_robot.setRailLength(options.railM);
    m_warp = std::clamp(options.warp, 0.1, 100.0);

    m_tick = new QTimer(this);
    m_tick->setTimerType(Qt::PreciseTimer);
    m_tick->setInterval(10);
    connect(m_tick, &QTimer::timeout, this, &SimServer::tick);
    m_telemetry = new QTimer(this);
    m_telemetry->setInterval(100);  // 10 Hz, like the firmware's network task
    connect(m_telemetry, &QTimer::timeout, this, &SimServer::sendTelemetry);
    m_statusTimer = new QTimer(this);
    m_statusTimer->setInterval(200);
    connect(m_statusTimer, &QTimer::timeout, this, [this]() {
        if (m_ota == Ota::Trial) {
            if (m_trialWillFail && m_robot.uptimeMs() > 4000) {
                log(QStringLiteral("[OTA] the new firmware crashed; the bootloader went back to the previous one"));
                m_trialWillFail = false;
                dropClients();
                m_robot.boot(SimRobot::Boot::Panic);
                m_ota = Ota::RolledBack;
            } else {
                switch (arc::ota::trialStep(uint32_t(m_robot.uptimeMs()), true, m_operatorSeen, m_robot.controller().atRest())) {
                case arc::ota::Trial::KEEP:
                    m_ota = Ota::Normal;
                    log(QStringLiteral("[OTA] firmware %1 kept: it runs and the robot can be reached").arg(QStringLiteral(ARC_FW_VERSION)));
                    break;
                case arc::ota::Trial::ROLL_BACK:
                    log(QStringLiteral("[OTA] new firmware not confirmed within 10 min: going back to the previous one"));
                    dropClients();
                    m_robot.boot(SimRobot::Boot::Software);
                    m_ota = Ota::RolledBack;
                    break;
                case arc::ota::Trial::WAIT:
                    break;
                }
            }
        }
        Q_EMIT statusUpdated(status());
    });

    m_clock.start();
    m_simulatedMs = 0;
    m_stepDebt = 0;
    m_tick->start();
    m_telemetry->start();
    m_statusTimer->start();
    log(QStringLiteral("[ARC] Project A.R.C. gantry controller (simulated), firmware %1, reset reason %2")
            .arg(QStringLiteral(ARC_FW_VERSION), m_robot.resetReasonKey()));
    log(QStringLiteral("[LINK] ws://%1:%2/ws").arg(options.bind.toString()).arg(m_port));
    Q_EMIT started(m_port);
    return true;
}

void SimServer::stop()
{
    if (!m_tcp) return;
    dropClients();
    for (auto it = m_pending.begin(); it != m_pending.end(); ++it) it.key()->abort();
    m_pending.clear();
    delete m_tick;
    m_tick = nullptr;
    delete m_telemetry;
    m_telemetry = nullptr;
    delete m_statusTimer;
    m_statusTimer = nullptr;
    m_ws->close();
    delete m_ws;
    m_ws = nullptr;
    m_tcp->close();
    delete m_tcp;
    m_tcp = nullptr;
    m_port = 0;
}

SimStatus SimServer::status() const
{
    const sim::GantrySim &p = m_robot.plant();
    const arc::TelemetrySnapshot &t = m_robot.controller().telemetry();
    SimStatus s;
    s.carriageM = p.meanX();
    s.skewM = p.left.x - p.right.x;
    s.speedMps = 0.5 * (p.left.v + p.right.v);
    s.railM = p.railLen;
    s.packV = m_robot.busVoltage();
    s.soc = m_robot.batterySoc();
    s.currentMa = p.lastCurrentMa;
    s.state = QString::fromLatin1(arc::stateName(t.state));
    s.faults = t.faultMask;
    s.clients = int(m_clients.size());
    s.warp = m_warp;
    s.uptimeMs = m_robot.uptimeMs();
    s.ota = m_ota == Ota::Trial ? QStringLiteral("trial")
            : m_ota == Ota::RolledBack ? QStringLiteral("rolled_back") : QStringLiteral("ok");
    s.frontPressed = t.limits & 0x01;
    s.rearPressed = t.limits & 0x02;
    s.injected = m_robot.faults();
    return s;
}

void SimServer::log(const QString &line)
{
    Q_EMIT logMessage(line);
}

void SimServer::setFaults(const SimFaults &faults)
{
    m_robot.setFaults(faults);
}

void SimServer::setBatterySoc(double soc)
{
    m_robot.setBatterySoc(soc);
}

void SimServer::setWarp(double factor)
{
    m_warp = std::clamp(factor, 0.1, 100.0);
}

void SimServer::setRailLength(double m)
{
    m_robot.setRailLength(m);
}

void SimServer::placeCarriage(double xM)
{
    m_robot.placeCarriage(xM);
}

void SimServer::simulateReset(bool brownout)
{
    dropClients();
    m_robot.boot(brownout ? SimRobot::Boot::Brownout : SimRobot::Boot::PowerOn);
    if (!brownout) m_ota = Ota::Normal;
    log(brownout ? QStringLiteral("[ARC] brown-out reset: booted with UNEXPECTED_RESET latched")
                 : QStringLiteral("[ARC] power cycled"));
}

// ---------------------------------------------------------------------------
// Control loop and telemetry
// ---------------------------------------------------------------------------
void SimServer::tick()
{
    const qint64 realMs = m_clock.elapsed();
    const double due = double(realMs - m_simulatedMs) * m_warp / double(arc::cfg::LOOP_PERIOD_MS) + m_stepDebt;
    m_simulatedMs = realMs;
    int steps = int(std::floor(due));
    m_stepDebt = due - steps;
    steps = std::min(steps, 5000);  // after a stall, don't try to catch up minutes at once
    for (int i = 0; i < steps; ++i) m_robot.step();

    const QString state = QString::fromLatin1(arc::stateName(m_robot.controller().state()));
    if (state != m_lastState) {
        const arc::TelemetrySnapshot &t = m_robot.controller().telemetry();
        log(QStringLiteral("[ARC] %1 ms  %2  faults=0x%3  warn=0x%4  V=%5")
                .arg(m_robot.uptimeMs(), 8)
                .arg(state, -16)
                .arg(t.faultMask, 2, 16, QLatin1Char('0'))
                .arg(t.warnMask, 2, 16, QLatin1Char('0'))
                .arg(double(t.v_bat), 0, 'f', 2));
        m_lastState = state;
    }
}

void SimServer::sendTelemetry()
{
    if (m_clients.isEmpty()) return;
    broadcast(m_robot.telemetryJson(0));
}

void SimServer::broadcast(const QByteArray &text)
{
    const QString msg = QString::fromUtf8(text);
    for (QWebSocket *ws : std::as_const(m_clients)) ws->sendTextMessage(msg);
}

void SimServer::dropClients()
{
    const QList<QWebSocket *> clients = m_clients;
    m_clients.clear();
    for (QWebSocket *ws : clients) {
        ws->disconnect(this);
        ws->abort();  // an ESP32 restart drops TCP without a close frame
        ws->deleteLater();
    }
}

void SimServer::onWebSocket()
{
    while (m_ws && m_ws->hasPendingConnections()) {
        QWebSocket *ws = m_ws->nextPendingConnection();
        m_clients << ws;
        m_operatorSeen = true;
        log(QStringLiteral("[LINK] client connected from %1").arg(ws->peerAddress().toString()));
        connect(ws, &QWebSocket::textMessageReceived, this, [this](const QString &text) {
            const SimRobot::Reply r = m_robot.command(text.toUtf8());
            if (r.accepted) return;
            const QJsonObject ev{{QStringLiteral("event"), QStringLiteral("rejected")},
                                 {QStringLiteral("cmd"), r.command},
                                 {QStringLiteral("reason"), r.reason}};
            if (r.command != QLatin1String("?")) log(QStringLiteral("[ARC] %1 refused: %2").arg(r.command, r.reason));
            broadcast(QJsonDocument(ev).toJson(QJsonDocument::Compact));
        });
        connect(ws, &QWebSocket::disconnected, this, [this, ws]() {
            m_clients.removeAll(ws);
            log(QStringLiteral("[LINK] client disconnected"));
            ws->deleteLater();
        });
    }
}

// ---------------------------------------------------------------------------
// HTTP: /health and /update, and the WebSocket upgrade on /ws
// ---------------------------------------------------------------------------
void SimServer::onNewTcpConnection()
{
    while (m_tcp && m_tcp->hasPendingConnections()) {
        QTcpSocket *s = m_tcp->nextPendingConnection();
        m_pending.insert(s, {});
        connect(s, &QTcpSocket::readyRead, this, [this, s]() { onTcpReadyRead(s); });
        connect(s, &QTcpSocket::disconnected, this, [this, s]() {
            m_pending.remove(s);
            s->deleteLater();
        });
    }
}

void SimServer::onTcpReadyRead(QTcpSocket *socket)
{
    const QByteArray data = socket->peek(socket->bytesAvailable());
    const qsizetype headerEnd = data.indexOf("\r\n\r\n");
    if (headerEnd < 0) {
        if (data.size() > kMaxHeaderBytes) socket->abort();
        return;
    }
    HttpRequest req;
    const QList<QByteArray> lines = data.left(headerEnd).split('\n');
    const QList<QByteArray> requestLine = lines.value(0).trimmed().split(' ');
    req.method = requestLine.value(0);
    req.path = requestLine.value(1).split('?').value(0);
    for (int i = 1; i < lines.size(); ++i) {
        const QByteArray line = lines.at(i).trimmed();
        const qsizetype colon = line.indexOf(':');
        if (colon > 0) req.headers.insert(line.left(colon).trimmed().toLower(), line.mid(colon + 1).trimmed());
    }

    if (req.headers.value("upgrade").toLower().contains("websocket")) {
        if (req.path != "/ws") {
            socket->readAll();
            reply(socket, 404, "text/plain", "Not found");
            return;
        }
        m_pending.remove(socket);
        socket->disconnect(this);
        m_ws->handleConnection(socket);  // the handshake bytes are still unread
        return;
    }

    const qint64 length = req.headers.value("content-length").toLongLong();
    if (length > kMaxBodyBytes) {
        socket->readAll();
        reply(socket, 413, "text/plain", "Payload too large");
        return;
    }
    if (data.size() < headerEnd + 4 + length) return;  // wait for the rest of the body
    const QByteArray all = socket->read(headerEnd + 4 + length);
    req.body = all.mid(headerEnd + 4);
    handleHttp(socket, req);
}

void SimServer::reply(QTcpSocket *socket, int status, const QByteArray &type, const QByteArray &body,
                      const QByteArray &extraHeaders)
{
    const char *text = status == 200   ? "OK"
                       : status == 400 ? "Bad Request"
                       : status == 401 ? "Unauthorized"
                       : status == 404 ? "Not Found"
                       : status == 409 ? "Conflict"
                       : status == 413 ? "Payload Too Large"
                                       : "Error";
    QByteArray out = "HTTP/1.1 " + QByteArray::number(status) + ' ' + text + "\r\n";
    out += "Content-Type: " + type + "\r\n";
    out += "Content-Length: " + QByteArray::number(body.size()) + "\r\n";
    out += "Cache-Control: no-store\r\nConnection: close\r\n";
    out += extraHeaders;
    out += "\r\n";
    out += body;
    socket->write(out);
    socket->disconnectFromHost();
}

bool SimServer::authorized(const HttpRequest &req) const
{
    const QByteArray auth = req.headers.value("authorization");
    if (!auth.startsWith("Basic ")) return false;
    const QByteArray expected = (m_opts.otaUser + QLatin1Char(':') + m_opts.otaPassword).toUtf8();
    return QByteArray::fromBase64(auth.mid(6).trimmed()) == expected;
}

void SimServer::handleHttp(QTcpSocket *socket, const HttpRequest &req)
{
    static const QByteArray kAuthHeader = "WWW-Authenticate: Basic realm=\"A.R.C. firmware update\"\r\n";
    if (req.path == "/health" && req.method == "GET") {
        m_operatorSeen = true;
        const arc::TelemetrySnapshot &t = m_robot.controller().telemetry();
        const QJsonObject o{
            {QStringLiteral("status"), QStringLiteral("ok")},
            {QStringLiteral("target"), QStringLiteral("Project A.R.C.")},
            {QStringLiteral("fw"), QStringLiteral(ARC_FW_VERSION)},
            {QStringLiteral("uptime_s"), qint64(m_robot.uptimeMs() / 1000)},
            {QStringLiteral("reset"), m_robot.resetReasonKey()},
            {QStringLiteral("state"), QString::fromLatin1(arc::stateName(t.state))},
            {QStringLiteral("fault"), int(t.faultMask)},
            {QStringLiteral("warn"), int(t.warnMask)},
            {QStringLiteral("clients"), int(m_clients.size())},
            {QStringLiteral("ota"), status().ota},
            {QStringLiteral("sim"), true},
        };
        reply(socket, 200, "application/json", QJsonDocument(o).toJson(QJsonDocument::Compact));
        return;
    }
    if (req.path == "/update" && req.method == "GET") {
        m_operatorSeen = true;
        if (!authorized(req)) {
            reply(socket, 401, "text/plain", "Unauthorized", kAuthHeader);
            return;
        }
        reply(socket, 200, "text/html",
              "<!doctype html><title>A.R.C. simulator</title><p>Simulated robot. Use the Control Center's "
              "Firmware page to test an update.</p>");
        return;
    }
    if (req.path == "/update" && req.method == "POST") {
        handleUpload(socket, req);
        return;
    }
    // Fault injection for the presentation's safety demo: the same switches as the Control Center's
    // Simulator page. Only from this machine; a real robot has no such input.
    if (req.path == "/sim/faults" && req.method == "POST") {
        if (!socket->peerAddress().isLoopback()) {
            reply(socket, 404, "text/plain", "Not found");
            return;
        }
        QJsonParseError err{};
        const QJsonDocument doc = QJsonDocument::fromJson(req.body.isEmpty() ? QByteArray("{}") : req.body, &err);
        if (err.error != QJsonParseError::NoError || !doc.isObject()) {
            reply(socket, 400, "text/plain", "Expected a JSON object");
            return;
        }
        const QJsonObject o = doc.object();
        SimFaults f;
        const auto flag = [&o](const char *k, bool &v) { if (o.contains(QLatin1String(k))) v = o.value(QLatin1String(k)).toBool(); };
        flag("leftJammed", f.leftJammed);
        flag("rightJammed", f.rightJammed);
        flag("leftEncoderDead", f.leftEncoderDead);
        flag("rightEncoderDead", f.rightEncoderDead);
        flag("frontSwitchBroken", f.frontSwitchBroken);
        flag("rearSwitchBroken", f.rearSwitchBroken);
        flag("currentSensorFails", f.currentSensorFails);
        if (o.contains(QLatin1String("rightDrag"))) f.rightDrag = o.value(QLatin1String("rightDrag")).toDouble(1.0);
        setFaults(f);
        reply(socket, 200, "application/json", "{\"ok\":true}");
        return;
    }
    reply(socket, 404, "text/plain", "Not found");
}

void SimServer::handleUpload(QTcpSocket *socket, const HttpRequest &req)
{
    static const QByteArray kAuthHeader = "WWW-Authenticate: Basic realm=\"A.R.C. firmware update\"\r\n";
    m_operatorSeen = true;
    if (!authorized(req)) {
        log(QStringLiteral("[OTA] update refused: wrong password"));
        reply(socket, 401, "text/plain", "Unauthorized", kAuthHeader);
        return;
    }
    const arc::GantryController &c = m_robot.controller();
    if (const char *why = arc::ota::uploadBlocker(c.state(), c.atRest(), m_restartPending)) {
        log(QStringLiteral("[OTA] update refused: %1").arg(QString::fromLatin1(why)));
        reply(socket, 409, "text/plain", why);
        return;
    }
    // multipart/form-data; boundary=...
    const QByteArray type = req.headers.value("content-type");
    const qsizetype b = type.indexOf("boundary=");
    QByteArray file;
    if (b >= 0) {
        QByteArray boundary = type.mid(b + 9).trimmed();
        if (boundary.startsWith('"')) boundary = boundary.mid(1, boundary.size() - 2);
        const QByteArray delim = "--" + boundary;
        const qsizetype partStart = req.body.indexOf(delim);
        const qsizetype headersEnd = partStart >= 0 ? req.body.indexOf("\r\n\r\n", partStart) : -1;
        if (headersEnd >= 0) {
            const qsizetype dataStart = headersEnd + 4;
            const qsizetype dataEnd = req.body.indexOf("\r\n" + delim, dataStart);
            file = req.body.mid(dataStart, dataEnd >= 0 ? dataEnd - dataStart : -1);
        }
    }
    if (file.isEmpty()) {
        reply(socket, 400, "text/plain", "no firmware file in the upload");
        return;
    }
    if (uchar(file.at(0)) != 0xE9) {
        log(QStringLiteral("[OTA] update refused: Wrong Magic Byte"));
        reply(socket, 409, "text/plain", "Wrong Magic Byte");
        return;
    }
    log(QStringLiteral("[OTA] new firmware written (%1 bytes)").arg(file.size()));
    m_robot.setOtaBusy(true);
    m_restartPending = true;
    m_trialWillFail = m_nextUpdateFails;
    reply(socket, 200, "text/plain", "OK: restarting into the new firmware");
    QTimer::singleShot(1500, this, &SimServer::restartIntoUpdate);
}

void SimServer::restartIntoUpdate()
{
    m_restartPending = false;
    log(QStringLiteral("[OTA] restarting into the new firmware"));
    dropClients();
    m_robot.boot(SimRobot::Boot::Software);
    m_ota = Ota::Trial;
    m_operatorSeen = false;
    log(QStringLiteral("[OTA] new firmware on trial: kept once it has run 20 s and a client connects"));
}

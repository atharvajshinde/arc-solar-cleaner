#pragma once

// One way of talking to the robot: Wi-Fi WebSocket, USB serial console, or a
// recording being replayed. RobotConnection owns one at a time and handles
// reconnects; everything above it sees the same frames whichever is in use.

#include <QJsonObject>
#include <QObject>
#include <QString>

class Transport : public QObject
{
    Q_OBJECT
public:
    enum class Kind { WebSocket, Serial, Replay };

    using QObject::QObject;
    ~Transport() override = default;

    virtual Kind kind() const = 0;
    virtual void open() = 0;
    virtual void close() = 0;
    virtual bool isOpen() const = 0;
    // Sends one command line. Returns false if it could not be sent.
    virtual bool sendCommand(const QString &cmd) = 0;
    virtual bool canSendCommands() const { return true; }
    // Human-readable endpoint, e.g. "ws://192.168.4.1/ws" or "/dev/ttyUSB0".
    virtual QString endpoint() const = 0;
    // Seconds between telemetry frames that still count as "live".
    virtual int staleAfterMs() const { return 600; }

Q_SIGNALS:
    void opened();
    void closed(const QString &reason);
    void errorOccurred(const QString &message);
    // A JSON object from the robot (telemetry or an event). tMs is the time it
    // was received, or the recorded time when replaying.
    void jsonReceived(const QJsonObject &obj, qint64 tMs, int bytes);
    // Anything else the robot printed (serial log lines, non-JSON frames).
    void textReceived(const QString &line, qint64 tMs);
    void roundTripMeasured(int ms);
    // The timeline jumped backwards (replay seek): derived history must be cleared.
    void historyReset();
};

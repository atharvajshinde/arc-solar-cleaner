#pragma once

#include "Transport.h"

#include <QByteArray>
#include <QJsonObject>
#include <QList>
#include <QTimer>

class QSocketNotifier;

// The firmware's USB serial console (115200 8N1), for bench work before the
// board goes into the sealed tray. The firmware only prints telemetry when asked,
// so this polls STATUS a few times a second. DTR and RTS are held low so opening
// the port does not reset the ESP32 through the DevKit's auto-reset circuit.
// Linux: termios on /dev/ttyUSB0 etc. Windows: the Win32 COM API on COM3 etc.
class SerialTransport : public Transport
{
    Q_OBJECT
public:
    struct PortInfo {
        QString path;    // /dev/ttyUSB0, or COM3 on Windows
        QString label;   // "Silicon Labs CP2102 (ttyUSB0)", or "COM3 (Silicon Labs CP210x)"
    };
    static QList<PortInfo> availablePorts();

    struct Line {
        enum class Kind { Json, Refusal, Log };
        Kind kind = Kind::Log;
        QJsonObject json;   // Json, or a synthesized {"event":"rejected",...} for Refusal
        QString text;
    };
    // Sorts one line the firmware printed into telemetry, a refusal or plain log.
    static Line classifyLine(const QString &line);

    explicit SerialTransport(const QString &device, int pollMs = 200, QObject *parent = nullptr);
    ~SerialTransport() override;

    Kind kind() const override { return Kind::Serial; }
    void open() override;
    void close() override;
    bool isOpen() const override;
    bool sendCommand(const QString &cmd) override;
    QString endpoint() const override { return m_device; }
    int staleAfterMs() const override { return 1500; }

private:
    void onReadable();
    void onWritable();
    void processRx();
    void writeRaw(const QByteArray &bytes);
    void shutdown(const QString &reason, bool error);
    void closeDevice();
    QString openErrorText(unsigned long err) const;

    QString m_device;
#ifdef Q_OS_WIN
    void *m_handle = nullptr;    // HANDLE of the open COM port
    QTimer m_io;                 // Windows has no readiness notifier for COM ports: read every 20 ms
#else
    int m_fd = -1;
    QSocketNotifier *m_readNotifier = nullptr;
    QSocketNotifier *m_writeNotifier = nullptr;
#endif
    QByteArray m_rx;
    QByteArray m_tx;
    QTimer m_poll;
};

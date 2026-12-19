#include "SerialTransport.h"

#include <QDateTime>
#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>
#include <QRegularExpression>

#include <algorithm>

#ifdef Q_OS_WIN
#include <windows.h>
#else
#include <QSocketNotifier>

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <grp.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>
#endif

// ============================================================================ port list
#ifdef Q_OS_WIN

namespace {

// \Device\Silabser0 -> "Silicon Labs CP210x" (the driver names Windows lists in SERIALCOMM).
QString driverLabel(QString dev)
{
    dev.remove(QStringLiteral("\\Device\\"));
    static const QList<QPair<QString, QString>> known = {
        {QStringLiteral("Silabser"), QStringLiteral("Silicon Labs CP210x")},
        {QStringLiteral("VCP"), QStringLiteral("FTDI")},
        {QStringLiteral("wchusbser"), QStringLiteral("WCH CH340")},
        {QStringLiteral("CH341SER"), QStringLiteral("WCH CH340")},
        {QStringLiteral("USBSER"), QStringLiteral("USB serial")},
    };
    for (const auto &k : known)
        if (dev.startsWith(k.first, Qt::CaseInsensitive)) return k.second;
    return dev;
}

int comNumber(const QString &port) { return port.mid(3).toInt(); }

}  // namespace

QList<SerialTransport::PortInfo> SerialTransport::availablePorts()
{
    QList<PortInfo> ports;
    HKEY key = nullptr;
    if (RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"HARDWARE\\DEVICEMAP\\SERIALCOMM", 0, KEY_READ, &key) != ERROR_SUCCESS)
        return ports;
    for (DWORD i = 0;; ++i) {
        wchar_t name[256];
        wchar_t data[64];
        DWORD nameLen = 256, dataLen = sizeof(data), type = 0;
        const LONG r = RegEnumValueW(key, i, name, &nameLen, nullptr, &type, reinterpret_cast<BYTE *>(data), &dataLen);
        if (r == ERROR_NO_MORE_ITEMS) break;
        if (r != ERROR_SUCCESS || type != REG_SZ) continue;
        const QString port = QString::fromWCharArray(data, int(dataLen / sizeof(wchar_t))).remove(QChar(0)).trimmed();
        if (port.isEmpty()) continue;
        ports.append({port, QStringLiteral("%1 (%2)").arg(port, driverLabel(QString::fromWCharArray(name, int(nameLen))))});
    }
    RegCloseKey(key);
    std::sort(ports.begin(), ports.end(), [](const PortInfo &a, const PortInfo &b) { return comNumber(a.path) < comNumber(b.path); });
    return ports;
}

#else

namespace {

QString prettyByIdName(QString name)
{
    // usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0
    if (name.startsWith(QLatin1String("usb-"))) name = name.mid(4);
    name.remove(QRegularExpression(QStringLiteral("-if\\d+(-port\\d+)?$")));
    const int serial = name.lastIndexOf(QLatin1Char('_'));
    if (serial > 0 && name.mid(serial + 1).size() >= 4) name = name.left(serial);
    name.replace(QLatin1Char('_'), QLatin1Char(' '));
    return name.trimmed();
}

}  // namespace

QList<SerialTransport::PortInfo> SerialTransport::availablePorts()
{
    QList<PortInfo> ports;
    QStringList seen;
    const QDir byId(QStringLiteral("/dev/serial/by-id"));
    for (const QFileInfo &fi : byId.entryInfoList(QDir::System | QDir::Files | QDir::NoDotAndDotDot, QDir::Name)) {
        const QString target = fi.canonicalFilePath();
        if (target.isEmpty() || seen.contains(target)) continue;
        seen << target;
        ports.append({target, QStringLiteral("%1 (%2)").arg(prettyByIdName(fi.fileName()), QFileInfo(target).fileName())});
    }
    const QDir dev(QStringLiteral("/dev"));
    const QStringList patterns = {QStringLiteral("ttyUSB*"), QStringLiteral("ttyACM*")};
    for (const QFileInfo &fi : dev.entryInfoList(patterns, QDir::System, QDir::Name)) {
        const QString path = fi.absoluteFilePath();
        if (seen.contains(path)) continue;
        seen << path;
        ports.append({path, fi.fileName()});
    }
    return ports;
}

#endif

// ============================================================================ line parsing (all platforms)
SerialTransport::Line SerialTransport::classifyLine(const QString &raw)
{
    Line out;
    const QString line = raw.trimmed();
    out.text = line;
    if (line.startsWith(QLatin1Char('{'))) {
        QJsonParseError err;
        const QJsonDocument doc = QJsonDocument::fromJson(line.toUtf8(), &err);
        if (err.error == QJsonParseError::NoError && doc.isObject()) {
            out.kind = Line::Kind::Json;
            out.json = doc.object();
            return out;
        }
    }
    // "[ARC] START_CLEAN refused: battery low: charge the pack"
    static const QRegularExpression refused(QStringLiteral("^\\[ARC\\] ([A-Z_]+) refused: (.+)$"));
    // "[ARC] unknown command or bad value: 'XYZ' (type HELP)"
    static const QRegularExpression unknown(QStringLiteral("^\\[ARC\\] unknown command or bad value"));
    QRegularExpressionMatch m = refused.match(line);
    if (m.hasMatch()) {
        out.kind = Line::Kind::Refusal;
        out.json = QJsonObject{{QStringLiteral("event"), QStringLiteral("rejected")},
                               {QStringLiteral("cmd"), m.captured(1)},
                               {QStringLiteral("reason"), m.captured(2).trimmed()}};
        return out;
    }
    if (unknown.match(line).hasMatch()) {
        out.kind = Line::Kind::Refusal;
        out.json = QJsonObject{{QStringLiteral("event"), QStringLiteral("rejected")},
                               {QStringLiteral("cmd"), QStringLiteral("?")},
                               {QStringLiteral("reason"), QStringLiteral("unknown command or bad value")}};
        return out;
    }
    return out;
}

// ============================================================================ common
SerialTransport::SerialTransport(const QString &device, int pollMs, QObject *parent)
    : Transport(parent)
    , m_device(device)
{
    m_poll.setInterval(std::max(100, pollMs));
    connect(&m_poll, &QTimer::timeout, this, [this]() { writeRaw(QByteArrayLiteral("STATUS\n")); });
#ifdef Q_OS_WIN
    m_io.setInterval(20);
    connect(&m_io, &QTimer::timeout, this, [this]() {
        onReadable();
        if (isOpen() && !m_tx.isEmpty()) onWritable();
    });
#endif
}

SerialTransport::~SerialTransport()
{
    closeDevice();
}

void SerialTransport::close()
{
    if (!isOpen()) return;
    shutdown(tr("Closed"), false);
}

void SerialTransport::shutdown(const QString &reason, bool error)
{
    m_poll.stop();
    closeDevice();
    if (error) Q_EMIT errorOccurred(reason);
    Q_EMIT closed(reason);
}

bool SerialTransport::sendCommand(const QString &cmd)
{
    if (!isOpen()) return false;
    writeRaw(cmd.trimmed().toUtf8() + '\n');
    return true;
}

void SerialTransport::writeRaw(const QByteArray &bytes)
{
    if (!isOpen()) return;
    // A command should never wait behind a queue of STATUS polls.
    if (bytes != QByteArrayLiteral("STATUS\n") || m_tx.size() < 64) m_tx.append(bytes);
    onWritable();
}

void SerialTransport::processRx()
{
    if (m_rx.size() > 64 * 1024) m_rx = m_rx.right(4096);  // garbage without newlines (wrong baud rate)

    qsizetype nl;
    while ((nl = m_rx.indexOf('\n')) >= 0) {
        QByteArray lineBytes = m_rx.left(nl);
        m_rx.remove(0, nl + 1);
        if (lineBytes.endsWith('\r')) lineBytes.chop(1);
        if (lineBytes.trimmed().isEmpty()) continue;
        const QString text = QString::fromUtf8(lineBytes);
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        const Line line = classifyLine(text);
        if (line.kind == Line::Kind::Log) {
            Q_EMIT textReceived(line.text, now);
        } else {
            if (line.kind == Line::Kind::Refusal) Q_EMIT textReceived(line.text, now);
            Q_EMIT jsonReceived(line.json, now, int(lineBytes.size()));
        }
    }
}

#ifdef Q_OS_WIN
// ============================================================================ Windows (Win32 COM API)
bool SerialTransport::isOpen() const { return m_handle != nullptr; }

void SerialTransport::closeDevice()
{
    m_io.stop();
    if (m_handle) CloseHandle(static_cast<HANDLE>(m_handle));
    m_handle = nullptr;
}

QString SerialTransport::openErrorText(unsigned long err) const
{
    if (err == ERROR_ACCESS_DENIED || err == ERROR_SHARING_VIOLATION)
        return tr("%1 is in use by another program (close any serial monitor, e.g. the Arduino IDE or PlatformIO's).")
            .arg(m_device);
    if (err == ERROR_FILE_NOT_FOUND || err == ERROR_PATH_NOT_FOUND)
        return tr("%1 is not plugged in, or its USB driver is missing (the ESP32 DevKitC uses the Silicon Labs "
                  "CP210x driver).").arg(m_device);
    wchar_t *msg = nullptr;
    FormatMessageW(FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS, nullptr,
                   DWORD(err), 0, reinterpret_cast<LPWSTR>(&msg), 0, nullptr);
    const QString text = msg ? QString::fromWCharArray(msg).trimmed() : QString::number(err);
    if (msg) LocalFree(msg);
    return tr("Cannot open %1: %2").arg(m_device, text);
}

void SerialTransport::open()
{
    if (m_handle) return;
    const QString path = m_device.startsWith(QLatin1String("\\\\.\\")) ? m_device : QStringLiteral("\\\\.\\") + m_device;
    HANDLE h = CreateFileW(reinterpret_cast<LPCWSTR>(path.utf16()), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                           OPEN_EXISTING, 0, nullptr);
    if (h == INVALID_HANDLE_VALUE) {
        const QString why = openErrorText(GetLastError());
        Q_EMIT errorOccurred(why);
        Q_EMIT closed(why);
        return;
    }
    DCB dcb {};
    dcb.DCBlength = sizeof(dcb);
    if (!GetCommState(h, &dcb)) {
        const QString why = tr("%1 is not a serial port.").arg(m_device);
        CloseHandle(h);
        Q_EMIT errorOccurred(why);
        Q_EMIT closed(why);
        return;
    }
    dcb.BaudRate = CBR_115200;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fNull = FALSE;
    dcb.fAbortOnError = FALSE;
    // DTR and RTS off: with either on, the DevKit's auto-reset circuit holds the ESP32 in reset or boot mode.
    dcb.fDtrControl = DTR_CONTROL_DISABLE;
    dcb.fRtsControl = RTS_CONTROL_DISABLE;
    SetCommState(h, &dcb);
    COMMTIMEOUTS to {};
    to.ReadIntervalTimeout = MAXDWORD;      // with the two below at 0: ReadFile returns at once with what is there
    to.ReadTotalTimeoutMultiplier = 0;
    to.ReadTotalTimeoutConstant = 0;
    to.WriteTotalTimeoutMultiplier = 0;
    to.WriteTotalTimeoutConstant = 200;     // a stuck adapter must not freeze the window
    SetCommTimeouts(h, &to);
    EscapeCommFunction(h, CLRDTR);
    EscapeCommFunction(h, CLRRTS);
    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);

    m_handle = h;
    m_rx.clear();
    m_tx.clear();
    m_io.start();
    m_poll.start();
    Q_EMIT opened();
    writeRaw(QByteArrayLiteral("\nSTATUS\n"));
}

void SerialTransport::onWritable()
{
    while (m_handle && !m_tx.isEmpty()) {
        DWORD n = 0;
        if (!WriteFile(static_cast<HANDLE>(m_handle), m_tx.constData(), DWORD(m_tx.size()), &n, nullptr)) {
            shutdown(tr("%1 was unplugged.").arg(m_device), true);
            return;
        }
        if (n == 0) break;   // write timeout: the rest goes on the next tick
        m_tx.remove(0, int(n));
    }
}

void SerialTransport::onReadable()
{
    char buf[1024];
    while (m_handle) {
        DWORD n = 0;
        if (!ReadFile(static_cast<HANDLE>(m_handle), buf, sizeof(buf), &n, nullptr)) {
            shutdown(tr("%1 was unplugged.").arg(m_device), true);   // the adapter is gone
            return;
        }
        if (n == 0) break;
        m_rx.append(buf, int(n));
        if (n < sizeof(buf)) break;
    }
    processRx();
}

#else
// ============================================================================ Linux and other Unix (termios)
bool SerialTransport::isOpen() const { return m_fd >= 0; }

void SerialTransport::closeDevice()
{
    delete m_readNotifier;
    m_readNotifier = nullptr;
    delete m_writeNotifier;
    m_writeNotifier = nullptr;
    if (m_fd >= 0) ::close(m_fd);
    m_fd = -1;
}

QString SerialTransport::openErrorText(unsigned long errUl) const
{
    const int err = int(errUl);
    if (err == EACCES || err == EPERM) {
        QString group = QStringLiteral("uucp");
        struct stat st {};
        if (::stat(m_device.toLocal8Bit().constData(), &st) == 0) {
            if (const struct group *g = ::getgrgid(st.st_gid)) group = QString::fromLocal8Bit(g->gr_name);
        }
        return tr("No permission to open %1. Add yourself to the '%2' group (sudo usermod -aG %2 $USER), "
                  "then log out and back in.").arg(m_device, group);
    }
    if (err == EBUSY) return tr("%1 is in use by another program (close any serial monitor).").arg(m_device);
    if (err == ENOENT || err == ENODEV || err == ENXIO) return tr("%1 is not plugged in.").arg(m_device);
    return tr("Cannot open %1: %2").arg(m_device, QString::fromLocal8Bit(std::strerror(err)));
}

void SerialTransport::open()
{
    if (m_fd >= 0) return;
    const int fd = ::open(m_device.toLocal8Bit().constData(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        const QString why = openErrorText(static_cast<unsigned long>(errno));
        Q_EMIT errorOccurred(why);
        Q_EMIT closed(why);
        return;
    }
    termios tio {};
    if (::tcgetattr(fd, &tio) != 0) {
        const QString why = tr("%1 is not a serial port.").arg(m_device);
        ::close(fd);
        Q_EMIT errorOccurred(why);
        Q_EMIT closed(why);
        return;
    }
    ::cfmakeraw(&tio);
    ::cfsetispeed(&tio, B115200);
    ::cfsetospeed(&tio, B115200);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~(CRTSCTS | HUPCL | CSTOPB | PARENB | CSIZE);
    tio.c_cflag |= CS8;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    ::tcsetattr(fd, TCSANOW, &tio);
    // One call for both lines: clearing them separately briefly asserts EN-low on the DevKit.
    int lines = TIOCM_DTR | TIOCM_RTS;
    ::ioctl(fd, TIOCMBIC, &lines);
    ::tcflush(fd, TCIOFLUSH);

    m_fd = fd;
    m_rx.clear();
    m_tx.clear();
    m_readNotifier = new QSocketNotifier(fd, QSocketNotifier::Read, this);
    connect(m_readNotifier, &QSocketNotifier::activated, this, &SerialTransport::onReadable);
    m_writeNotifier = new QSocketNotifier(fd, QSocketNotifier::Write, this);
    m_writeNotifier->setEnabled(false);
    connect(m_writeNotifier, &QSocketNotifier::activated, this, &SerialTransport::onWritable);
    m_poll.start();
    Q_EMIT opened();
    writeRaw(QByteArrayLiteral("\nSTATUS\n"));
}

void SerialTransport::onWritable()
{
    while (m_fd >= 0 && !m_tx.isEmpty()) {
        const ssize_t n = ::write(m_fd, m_tx.constData(), size_t(m_tx.size()));
        if (n > 0) {
            m_tx.remove(0, int(n));
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) break;
        shutdown(tr("%1 was unplugged.").arg(m_device), true);
        return;
    }
    if (m_writeNotifier) m_writeNotifier->setEnabled(!m_tx.isEmpty());
}

void SerialTransport::onReadable()
{
    char buf[1024];
    for (;;) {
        const ssize_t n = ::read(m_fd, buf, sizeof(buf));
        if (n > 0) {
            m_rx.append(buf, int(n));
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) break;
        // 0 bytes from a readable tty, or EIO: the adapter is gone.
        shutdown(tr("%1 was unplugged.").arg(m_device), true);
        return;
    }
    processRx();
}

#endif

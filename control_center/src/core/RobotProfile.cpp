#include "RobotProfile.h"

#include <QCoreApplication>
#include <QSettings>
#include <QUuid>

#include "SerialTransport.h"

namespace {
QString tr(const char *s)
{
    return QCoreApplication::translate("RobotProfile", s);
}
}  // namespace

ConnectionTarget RobotProfile::target() const
{
    ConnectionTarget t;
    t.profileId = id;
    t.label = name;
    if (link == Link::Serial) {
        t.kind = ConnectionTarget::Kind::Serial;
        t.device = serialDevice;
        if (t.device.isEmpty()) {
            const auto ports = SerialTransport::availablePorts();
#ifdef Q_OS_WIN
            t.device = ports.isEmpty() ? QStringLiteral("COM3") : ports.first().path;
#else
            t.device = ports.isEmpty() ? QStringLiteral("/dev/ttyUSB0") : ports.first().path;
#endif
        }
    } else {
        t.kind = ConnectionTarget::Kind::WiFi;
        t.host = host.trimmed().isEmpty() ? QStringLiteral("192.168.4.1") : host.trimmed();
    }
    return t;
}

QString RobotProfile::summary() const
{
    if (isSimulator()) return tr("Simulator on this computer");
    if (id == QLatin1String("replay")) return tr("Replaying a recording");
    if (link == Link::Serial) return tr("USB · %1").arg(serialDevice.isEmpty() ? tr("first port found") : serialDevice);
    return tr("Wi-Fi · %1").arg(host);
}

namespace ProfileStore {

RobotProfile defaultProfile()
{
    RobotProfile p;
    p.id = QStringLiteral("default");
    p.name = tr("A.R.C. robot");
    return p;
}

RobotProfile simulatorProfile()
{
    RobotProfile p;
    p.id = RobotProfile::simulatorId();
    p.name = tr("Simulator");
    p.host = QStringLiteral("127.0.0.1");
    p.railMm = 1100;
    p.strokeMm = 1000;  // the simulated rail: rear end-stop at 0, front at 1.0 m
    p.distanceScale = 1.0;
    p.batteryMah = 3000;
    return p;
}

QList<RobotProfile> load()
{
    QSettings s;
    QList<RobotProfile> out;
    const int n = s.beginReadArray(QStringLiteral("profiles"));
    for (int i = 0; i < n; ++i) {
        s.setArrayIndex(i);
        RobotProfile p;
        p.id = s.value(QStringLiteral("id")).toString();
        if (p.id.isEmpty() || p.isTransient()) continue;
        p.name = s.value(QStringLiteral("name"), tr("A.R.C. robot")).toString();
        p.link = s.value(QStringLiteral("link")).toString() == QLatin1String("serial") ? RobotProfile::Link::Serial
                                                                                      : RobotProfile::Link::WiFi;
        p.host = s.value(QStringLiteral("host"), p.host).toString();
        p.serialDevice = s.value(QStringLiteral("serialDevice")).toString();
        p.railMm = s.value(QStringLiteral("railMm"), p.railMm).toDouble();
        p.strokeMm = s.value(QStringLiteral("strokeMm"), p.strokeMm).toDouble();
        p.distanceScale = s.value(QStringLiteral("distanceScale"), 1.0).toDouble();
        p.batteryMah = s.value(QStringLiteral("batteryMah"), p.batteryMah).toInt();
        p.notes = s.value(QStringLiteral("notes")).toString();
        out << p;
    }
    s.endArray();
    if (out.isEmpty()) {
        RobotProfile p = defaultProfile();
        // Carry over the robot address and rail geometry from Control Center 2.x.
        QSettings old(QStringLiteral("ProjectARC"), QStringLiteral("Project A.R.C. Control Center"));
        p.host = old.value(QStringLiteral("link/host"), p.host).toString();
        p.strokeMm = old.value(QStringLiteral("track/strokeMm"), p.strokeMm).toDouble();
        p.railMm = old.value(QStringLiteral("track/railMm"), p.railMm).toDouble();
        if (p.host.trimmed().isEmpty()) p.host = QStringLiteral("192.168.4.1");
        out << p;
    }
    return out;
}

void save(const QList<RobotProfile> &profiles)
{
    QSettings s;
    s.remove(QStringLiteral("profiles"));
    s.beginWriteArray(QStringLiteral("profiles"));
    int i = 0;
    for (const RobotProfile &p : profiles) {
        if (p.isTransient()) continue;
        s.setArrayIndex(i++);
        s.setValue(QStringLiteral("id"), p.id.isEmpty() ? QUuid::createUuid().toString(QUuid::WithoutBraces) : p.id);
        s.setValue(QStringLiteral("name"), p.name);
        s.setValue(QStringLiteral("link"), p.link == RobotProfile::Link::Serial ? QStringLiteral("serial")
                                                                                : QStringLiteral("wifi"));
        s.setValue(QStringLiteral("host"), p.host);
        s.setValue(QStringLiteral("serialDevice"), p.serialDevice);
        s.setValue(QStringLiteral("railMm"), p.railMm);
        s.setValue(QStringLiteral("strokeMm"), p.strokeMm);
        s.setValue(QStringLiteral("distanceScale"), p.distanceScale);
        s.setValue(QStringLiteral("batteryMah"), p.batteryMah);
        s.setValue(QStringLiteral("notes"), p.notes);
    }
    s.endArray();
}

std::optional<RobotProfile> find(const QString &id)
{
    if (id == RobotProfile::simulatorId()) return simulatorProfile();
    for (const RobotProfile &p : load()) {
        if (p.id == id) return p;
    }
    return std::nullopt;
}

void update(const RobotProfile &p)
{
    if (p.isTransient()) return;
    QList<RobotProfile> all = load();
    bool found = false;
    for (RobotProfile &q : all) {
        if (q.id == p.id) {
            q = p;
            found = true;
        }
    }
    if (!found) all << p;
    save(all);
}

QString lastUsedId()
{
    return QSettings().value(QStringLiteral("link/lastProfile"), QStringLiteral("default")).toString();
}

void setLastUsedId(const QString &id)
{
    QSettings().setValue(QStringLiteral("link/lastProfile"), id);
}

}  // namespace ProfileStore

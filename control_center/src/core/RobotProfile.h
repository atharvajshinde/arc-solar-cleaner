#pragma once

#include <QList>
#include <QString>

#include "RobotConnection.h"

// One physical robot: how to reach it and how its rail is set up. Several can be
// kept (a bench unit on USB, a field unit on Wi-Fi, ...).
struct RobotProfile {
    enum class Link { WiFi, Serial };

    QString id;
    QString name;
    Link link = Link::WiFi;
    QString host = QStringLiteral("192.168.4.1");
    QString serialDevice;            // empty: the first USB serial port found
    double railMm = 1000;            // rail length
    double strokeMm = 900;           // end-stop to end-stop (re-measured on every full pass)
    double distanceScale = 1.0;      // real mm per firmware mm, from the calibration wizard
    int batteryMah = 3000;           // pack capacity (3S1P product, 2S proto)
    QString notes;

    bool isSimulator() const { return id == simulatorId(); }
    // Built for one session (command line, replay, simulator): never saved.
    bool isTransient() const { return isSimulator() || id == QLatin1String("cli") || id == QLatin1String("replay"); }
    ConnectionTarget target() const;
    QString summary() const;         // "Wi-Fi · 192.168.4.1"

    static QString simulatorId() { return QStringLiteral("simulator"); }
};

namespace ProfileStore {
QList<RobotProfile> load();          // always returns at least the default robot
void save(const QList<RobotProfile> &profiles);
RobotProfile defaultProfile();
RobotProfile simulatorProfile();     // built in, not stored
std::optional<RobotProfile> find(const QString &id);
void update(const RobotProfile &p);  // add or replace by id
QString lastUsedId();
void setLastUsedId(const QString &id);
}  // namespace ProfileStore

#include "AppContext.h"

#include <QSettings>

#include "RobotConnection.h"
#include "RobotModel.h"
#include "SessionRecorder.h"

AppSettings AppSettings::load()
{
    QSettings s;
    AppSettings a;
    a.confirmStart = s.value(QStringLiteral("ui/confirmStart"), a.confirmStart).toBool();
    a.notifications = s.value(QStringLiteral("ui/notifications"), a.notifications).toBool();
    a.recordSessions = s.value(QStringLiteral("data/recordSessions"), a.recordSessions).toBool();
    a.inhibitSleep = s.value(QStringLiteral("ui/inhibitSleep"), a.inhibitSleep).toBool();
    a.connectOnLaunch = s.value(QStringLiteral("link/connectOnLaunch"), a.connectOnLaunch).toBool();
    a.showTray = s.value(QStringLiteral("ui/showTray"), a.showTray).toBool();
    return a;
}

void AppSettings::save() const
{
    QSettings s;
    s.setValue(QStringLiteral("ui/confirmStart"), confirmStart);
    s.setValue(QStringLiteral("ui/notifications"), notifications);
    s.setValue(QStringLiteral("data/recordSessions"), recordSessions);
    s.setValue(QStringLiteral("ui/inhibitSleep"), inhibitSleep);
    s.setValue(QStringLiteral("link/connectOnLaunch"), connectOnLaunch);
    s.setValue(QStringLiteral("ui/showTray"), showTray);
}

AppContext::AppContext(QObject *parent)
    : QObject(parent)
{
    settings = AppSettings::load();
}

void AppContext::setProfile(const RobotProfile &p)
{
    m_profile = p;
    if (model) model->setGeometry(p.railMm, p.strokeMm, p.distanceScale, p.batteryMah);
    if (recorder) recorder->setRobotInfo(p.name, p.id, p.distanceScale);
    Q_EMIT profileChanged();
}

void AppContext::updateProfile(const RobotProfile &p)
{
    if (!p.isTransient()) ProfileStore::update(p);
    setProfile(p);
}

bool AppContext::send(const QString &cmd, const QString &origin)
{
    if (!link || !link->canCommand()) {
        notify(tr("Not connected to a robot that can take commands."), Theme::Tone::Warning);
        return false;
    }
    return link->send(cmd, origin);
}

void AppContext::notify(const QString &text, Theme::Tone tone)
{
    Q_EMIT toast(text, tone);
}

void AppContext::showPage(const QString &id)
{
    Q_EMIT pageRequested(id);
}

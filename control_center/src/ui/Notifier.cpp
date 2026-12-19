#include "Notifier.h"

#include <QSystemTrayIcon>
#include <QVariantMap>

#ifdef ARC_HAVE_DBUS
#include <QDBusConnection>
#include <QDBusInterface>
#include <QDBusReply>
#endif
#ifdef Q_OS_WIN
#include <windows.h>
#endif

#include "AppInfo.h"

Notifier::Notifier(QObject *parent)
    : QObject(parent)
{
}

Notifier::~Notifier()
{
    setInhibitSleep(false, QString());
}

void Notifier::notify(const QString &title, const QString &body, Urgency urgency)
{
    if (!m_enabled) return;
#ifdef ARC_HAVE_DBUS
    QDBusInterface iface(QStringLiteral("org.freedesktop.Notifications"), QStringLiteral("/org/freedesktop/Notifications"),
                         QStringLiteral("org.freedesktop.Notifications"), QDBusConnection::sessionBus());
    if (iface.isValid()) {
        QVariantMap hints;
        hints.insert(QStringLiteral("urgency"), QVariant::fromValue<uchar>(uchar(urgency)));
        hints.insert(QStringLiteral("desktop-entry"), AppInfo::appId());
        const QDBusReply<uint> reply = iface.call(QStringLiteral("Notify"), AppInfo::displayName(), m_lastId,
                                                  QStringLiteral("arc-control-center"), title, body, QStringList(), hints,
                                                  urgency == Urgency::Critical ? 0 : 8000);
        if (reply.isValid()) {
            m_lastId = 0;  // a new bubble per event
            return;
        }
    }
#endif
    if (m_tray && QSystemTrayIcon::supportsMessages()) {
        m_tray->showMessage(title, body,
                            urgency == Urgency::Critical ? QSystemTrayIcon::Critical : QSystemTrayIcon::Information, 8000);
    }
}

void Notifier::setInhibitSleep(bool inhibit, const QString &reason)
{
#ifdef Q_OS_WIN
    Q_UNUSED(reason);
    // Called on the GUI thread, which lives as long as the app: the request holds until it is cleared here.
    if (inhibit != m_awakeHeld) {
        SetThreadExecutionState(inhibit ? (ES_CONTINUOUS | ES_SYSTEM_REQUIRED | ES_DISPLAY_REQUIRED) : ES_CONTINUOUS);
        m_awakeHeld = inhibit;
    }
#elif defined(ARC_HAVE_DBUS)
    QDBusConnection bus = QDBusConnection::sessionBus();
    if (!bus.isConnected()) return;
    if (inhibit) {
        if (!m_powerCookie) {
            QDBusInterface pm(QStringLiteral("org.freedesktop.PowerManagement"),
                              QStringLiteral("/org/freedesktop/PowerManagement/Inhibit"),
                              QStringLiteral("org.freedesktop.PowerManagement.Inhibit"), bus);
            if (pm.isValid()) {
                const QDBusReply<uint> r = pm.call(QStringLiteral("Inhibit"), AppInfo::displayName(), reason);
                if (r.isValid()) m_powerCookie = r.value();
            }
        }
        if (!m_screenCookie) {
            QDBusInterface ss(QStringLiteral("org.freedesktop.ScreenSaver"), QStringLiteral("/org/freedesktop/ScreenSaver"),
                              QStringLiteral("org.freedesktop.ScreenSaver"), bus);
            if (ss.isValid()) {
                const QDBusReply<uint> r = ss.call(QStringLiteral("Inhibit"), AppInfo::displayName(), reason);
                if (r.isValid()) m_screenCookie = r.value();
            }
        }
        return;
    }
    if (m_powerCookie) {
        QDBusInterface pm(QStringLiteral("org.freedesktop.PowerManagement"),
                          QStringLiteral("/org/freedesktop/PowerManagement/Inhibit"),
                          QStringLiteral("org.freedesktop.PowerManagement.Inhibit"), bus);
        pm.call(QStringLiteral("UnInhibit"), m_powerCookie);
        m_powerCookie = 0;
    }
    if (m_screenCookie) {
        QDBusInterface ss(QStringLiteral("org.freedesktop.ScreenSaver"), QStringLiteral("/org/freedesktop/ScreenSaver"),
                          QStringLiteral("org.freedesktop.ScreenSaver"), bus);
        ss.call(QStringLiteral("UnInhibit"), m_screenCookie);
        m_screenCookie = 0;
    }
#else
    Q_UNUSED(inhibit);
    Q_UNUSED(reason);
#endif
}

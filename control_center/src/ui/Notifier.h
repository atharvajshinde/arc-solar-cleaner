#pragma once

#include <QObject>
#include <QPointer>

#include <QSystemTrayIcon>

// Desktop integration: notifications and keeping the computer awake while the robot cleans.
// Linux: over D-Bus (org.freedesktop.Notifications, falling back to the tray icon;
// org.freedesktop.PowerManagement.Inhibit and ScreenSaver).
// Windows: tray-icon notifications and SetThreadExecutionState (system and display stay on).
class Notifier : public QObject
{
    Q_OBJECT
public:
    enum class Urgency { Low, Normal, Critical };

    explicit Notifier(QObject *parent = nullptr);
    ~Notifier() override;

    void setEnabled(bool on) { m_enabled = on; }
    void setTrayIcon(QSystemTrayIcon *tray) { m_tray = tray; }
    void notify(const QString &title, const QString &body, Urgency urgency = Urgency::Normal);

    void setInhibitSleep(bool inhibit, const QString &reason);
    bool sleepInhibited() const { return m_powerCookie || m_screenCookie || m_awakeHeld; }

private:
    bool m_enabled = true;
    QPointer<QSystemTrayIcon> m_tray;
    uint m_powerCookie = 0;
    uint m_screenCookie = 0;
    uint m_lastId = 0;
    bool m_awakeHeld = false;   // Windows: SetThreadExecutionState is in force
};

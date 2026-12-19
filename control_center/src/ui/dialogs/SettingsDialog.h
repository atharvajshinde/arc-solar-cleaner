#pragma once

#include <QDialog>

#include "AppContext.h"

class QCheckBox;
class QListWidget;
class QPushButton;

// Configure the Control Center: behaviour, and the list of robots.
class SettingsDialog : public QDialog
{
    Q_OBJECT
public:
    explicit SettingsDialog(const AppSettings &settings, QWidget *parent = nullptr);

    AppSettings settings() const;
    bool profilesChanged() const { return m_profilesChanged; }

private:
    void reloadProfiles();

    QCheckBox *m_confirm = nullptr;
    QCheckBox *m_notify = nullptr;
    QCheckBox *m_record = nullptr;
    QCheckBox *m_inhibit = nullptr;
    QCheckBox *m_autoConnect = nullptr;
    QCheckBox *m_tray = nullptr;
    QListWidget *m_profiles = nullptr;
    QPushButton *m_edit = nullptr;
    QPushButton *m_remove = nullptr;
    bool m_profilesChanged = false;
};

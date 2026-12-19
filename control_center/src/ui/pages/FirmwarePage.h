#pragma once

#include <QWidget>

#include "FirmwareImage.h"

class AppContext;
class QComboBox;
class QLabel;
class QLineEdit;
class QProgressBar;
class QPushButton;

// The robot's firmware: what it runs, how it last restarted, and updating it
// over Wi-Fi with the firmware's own trial-and-roll-back safety net. Also the
// link's health in numbers.
class FirmwarePage : public QWidget
{
    Q_OBJECT
public:
    explicit FirmwarePage(AppContext *ctx, QWidget *parent = nullptr);

private:
    QWidget *buildHealth();
    QWidget *buildUpdate();
    QWidget *buildDiagnostics();
    void refreshHealth();
    void refreshDiagnostics();
    void inspectFile(const QString &path);
    void refreshUpdateEnabled();
    void startUpdate();
    QString diagnosticsText() const;

    AppContext *m_ctx;
    QLabel *m_fw = nullptr;
    QLabel *m_built = nullptr;
    QLabel *m_uptime = nullptr;
    QLabel *m_reset = nullptr;
    QLabel *m_ota = nullptr;
    QLabel *m_clients = nullptr;
    QLabel *m_checked = nullptr;
    QLabel *m_healthNote = nullptr;

    QComboBox *m_builds = nullptr;
    QLineEdit *m_path = nullptr;
    QLabel *m_fileInfo = nullptr;
    QLineEdit *m_password = nullptr;
    QPushButton *m_upload = nullptr;
    QProgressBar *m_progress = nullptr;
    QLabel *m_phase = nullptr;
    FirmwareImage m_image;

    QLabel *m_diag = nullptr;
};

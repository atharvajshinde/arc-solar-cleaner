#pragma once

#include <QElapsedTimer>
#include <QNetworkAccessManager>
#include <QObject>
#include <QPointer>
#include <QTimer>

#include "FirmwareImage.h"
#include "Protocol.h"

class QNetworkReply;

// Wi-Fi firmware update, the same exchange as the robot's own /update page:
// upload the .bin (HTTP Basic auth, user "arc"), wait for the restart, then
// watch /health while the new firmware runs on trial until the robot either
// keeps it or rolls back to the previous one by itself.
class FirmwareUpdater : public QObject
{
    Q_OBJECT
public:
    enum class Phase { Idle, Uploading, Restarting, Trial, Kept, RolledBack, Failed };
    Q_ENUM(Phase)

    static constexpr int kGiveUpMs = 11 * 60 * 1000;  // the firmware rolls back after 10 min unconfirmed

    explicit FirmwareUpdater(QObject *parent = nullptr);

    bool start(const QString &httpBase, const FirmwareImage &image, const QString &user, const QString &password,
               const std::optional<RobotHealth> &before, QString *error = nullptr);
    void cancel();

    Phase phase() const { return m_phase; }
    bool isBusy() const { return m_phase == Phase::Uploading || m_phase == Phase::Restarting || m_phase == Phase::Trial; }
    QString message() const { return m_message; }
    static QString phaseName(Phase p);

Q_SIGNALS:
    void phaseChanged(FirmwareUpdater::Phase phase, const QString &message);
    void uploadProgress(qint64 sent, qint64 total);
    void finished(bool ok, const QString &message);

private:
    void setPhase(Phase p, const QString &message);
    void done(Phase p, const QString &message);
    void onUploadFinished();
    void pollHealth();

    QNetworkAccessManager m_http;
    QPointer<QNetworkReply> m_reply;
    QTimer m_poll;
    QElapsedTimer m_since;
    QString m_base;
    Phase m_phase = Phase::Idle;
    QString m_message;
    QString m_fwBefore;
    qint64 m_uptimeBefore = -1;
    qint64 m_total = 0;
    qint64 m_sent = 0;
    bool m_restartSeen = false;
    bool m_healthPending = false;
};

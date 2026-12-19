#include "FirmwareUpdater.h"

#include <QFile>
#include <QHttpMultiPart>
#include <QJsonDocument>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QUrl>

FirmwareUpdater::FirmwareUpdater(QObject *parent)
    : QObject(parent)
{
    m_poll.setInterval(2000);
    connect(&m_poll, &QTimer::timeout, this, &FirmwareUpdater::pollHealth);
}

QString FirmwareUpdater::phaseName(Phase p)
{
    switch (p) {
    case Phase::Idle: return tr("Ready");
    case Phase::Uploading: return tr("Uploading");
    case Phase::Restarting: return tr("Restarting");
    case Phase::Trial: return tr("On trial");
    case Phase::Kept: return tr("Updated");
    case Phase::RolledBack: return tr("Rolled back");
    case Phase::Failed: return tr("Failed");
    }
    return {};
}

void FirmwareUpdater::setPhase(Phase p, const QString &message)
{
    m_phase = p;
    m_message = message;
    Q_EMIT phaseChanged(p, message);
}

void FirmwareUpdater::done(Phase p, const QString &message)
{
    m_poll.stop();
    setPhase(p, message);
    Q_EMIT finished(p == Phase::Kept, message);
}

bool FirmwareUpdater::start(const QString &httpBase, const FirmwareImage &image, const QString &user,
                            const QString &password, const std::optional<RobotHealth> &before, QString *error)
{
    if (isBusy()) {
        if (error) *error = tr("An update is already running.");
        return false;
    }
    if (!image.uploadable()) {
        if (error) *error = image.error;
        return false;
    }
    auto *file = new QFile(image.path);
    if (!file->open(QIODevice::ReadOnly)) {
        if (error) *error = file->errorString();
        delete file;
        return false;
    }
    m_base = httpBase;
    m_fwBefore = before ? before->firmware : QString();
    m_uptimeBefore = before ? before->uptimeS : -1;
    m_restartSeen = false;
    m_total = image.size;
    m_sent = 0;

    auto *multi = new QHttpMultiPart(QHttpMultiPart::FormDataType);
    QHttpPart part;
    part.setHeader(QNetworkRequest::ContentDispositionHeader,
                   QStringLiteral("form-data; name=\"firmware\"; filename=\"firmware.bin\""));
    part.setHeader(QNetworkRequest::ContentTypeHeader, QStringLiteral("application/octet-stream"));
    part.setBodyDevice(file);
    file->setParent(multi);
    multi->append(part);

    QNetworkRequest req(QUrl(httpBase + QStringLiteral("/update")));
    req.setRawHeader("Authorization", "Basic " + QStringLiteral("%1:%2").arg(user, password).toUtf8().toBase64());
    req.setTransferTimeout(120000);
    m_reply = m_http.post(req, multi);
    multi->setParent(m_reply);
    connect(m_reply, &QNetworkReply::uploadProgress, this, [this](qint64 sent, qint64 total) {
        m_sent = sent;
        if (total > 0) m_total = total;
        Q_EMIT uploadProgress(sent, total > 0 ? total : m_total);
    });
    connect(m_reply, &QNetworkReply::finished, this, &FirmwareUpdater::onUploadFinished);
    m_since.start();
    setPhase(Phase::Uploading, tr("Sending %1 KB to the robot…").arg(image.size / 1024));
    return true;
}

void FirmwareUpdater::cancel()
{
    if (m_reply && m_phase == Phase::Uploading) {
        m_reply->abort();
        return;
    }
    if (isBusy()) done(Phase::Failed, tr("Stopped watching the update. The robot finishes it by itself."));
}

void FirmwareUpdater::onUploadFinished()
{
    QNetworkReply *reply = m_reply;
    if (!reply) return;
    reply->deleteLater();
    m_reply = nullptr;
    const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    const QString body = QString::fromUtf8(reply->readAll()).trimmed();

    if (reply->error() == QNetworkReply::OperationCanceledError) {
        done(Phase::Failed, tr("Upload cancelled. The robot keeps its current firmware."));
        return;
    }
    if (status == 200) {
        m_since.restart();
        setPhase(Phase::Restarting, tr("Firmware written. The robot is restarting into it…"));
        m_poll.start();
        return;
    }
    if (status == 401) {
        done(Phase::Failed, tr("Wrong update password. The robot keeps its current firmware."));
        return;
    }
    if (status == 409 || status == 400) {
        done(Phase::Failed, tr("The robot refused the update: %1").arg(body.isEmpty() ? tr("no reason given") : body));
        return;
    }
    // The ESP32 restarts 1.5 s after it answers; if the connection dropped after
    // every byte was sent, the restart is the likely reason.
    if (m_total > 0 && m_sent >= m_total && reply->error() != QNetworkReply::NoError) {
        m_since.restart();
        setPhase(Phase::Restarting, tr("Upload complete, the connection closed. Waiting for the robot…"));
        m_poll.start();
        return;
    }
    done(Phase::Failed, status > 0 ? tr("The robot answered HTTP %1: %2").arg(status).arg(body)
                                   : tr("Upload failed: %1").arg(reply->errorString()));
}

void FirmwareUpdater::pollHealth()
{
    if (m_since.elapsed() > kGiveUpMs) {
        done(Phase::Failed, tr("The robot has not answered for 11 minutes. If the new firmware failed, it went "
                               "back to the previous one by itself; check /health once the robot is reachable."));
        return;
    }
    if (m_healthPending) return;
    QNetworkRequest req(QUrl(m_base + QStringLiteral("/health")));
    req.setTransferTimeout(1800);
    m_healthPending = true;
    QNetworkReply *reply = m_http.get(req);
    connect(reply, &QNetworkReply::finished, this, [this, reply]() {
        reply->deleteLater();
        m_healthPending = false;
        if (!isBusy()) return;
        if (reply->error() != QNetworkReply::NoError) {
            m_restartSeen = true;  // it went away: the restart is happening
            if (m_phase == Phase::Restarting)
                setPhase(Phase::Restarting, tr("Restarting… (%1 s)").arg(m_since.elapsed() / 1000));
            return;
        }
        const auto h = Protocol::parseHealth(QJsonDocument::fromJson(reply->readAll()).object(), 0);
        if (!h) return;
        const bool restarted = m_restartSeen || (m_uptimeBefore >= 0 && h->uptimeS < m_uptimeBefore) ||
                               (m_uptimeBefore < 0 && h->uptimeS < 60);
        if (!restarted) {
            setPhase(Phase::Restarting, tr("Waiting for the restart… (%1 s)").arg(m_since.elapsed() / 1000));
            return;
        }
        m_restartSeen = true;
        if (h->ota == QLatin1String("trial")) {
            setPhase(Phase::Trial, tr("Firmware %1 is running on trial (%2 s). It is kept once it has run 20 s and "
                                      "a client has connected.").arg(h->firmware).arg(h->uptimeS));
        } else if (h->ota == QLatin1String("rolled_back")) {
            done(Phase::RolledBack, tr("The new firmware failed its trial, so the robot went back to %1.")
                                        .arg(h->firmware));
        } else {
            const QString was = m_fwBefore.isEmpty() || m_fwBefore == h->firmware
                                    ? QString()
                                    : tr(" (was %1)").arg(m_fwBefore);
            done(Phase::Kept, tr("Firmware %1%2 is running and has been kept.").arg(h->firmware, was));
        }
    });
}

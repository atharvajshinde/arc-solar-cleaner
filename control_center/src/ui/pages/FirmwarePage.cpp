#include "FirmwarePage.h"

#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QDateTime>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QProgressBar>
#include <QPushButton>
#include <QScrollArea>
#include <QSettings>
#include <QTimer>
#include <QVBoxLayout>

#include "AppContext.h"
#include "AppInfo.h"
#include "AppPaths.h"
#include "FirmwareUpdater.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "SessionStore.h"
#include "widgets/Card.h"

namespace {
constexpr char kDefaultPassword[] = "ARC_Control_2026";

QLabel *valueLabel(QWidget *parent)
{
    auto *l = new QLabel(QStringLiteral("–"), parent);
    l->setTextInteractionFlags(Qt::TextSelectableByMouse);
    l->setWordWrap(true);
    return l;
}

void setTone(QLabel *l, Theme::Tone t)
{
    QPalette p = l->palette();
    p.setColor(QPalette::WindowText, t == Theme::Tone::Neutral ? Theme::text() : Theme::tone(t));
    l->setPalette(p);
}
}  // namespace

FirmwarePage::FirmwarePage(AppContext *ctx, QWidget *parent)
    : QWidget(parent)
    , m_ctx(ctx)
{
    auto *outer = new QVBoxLayout(this);
    outer->setContentsMargins(0, 0, 0, 0);
    auto *scroll = new QScrollArea(this);
    scroll->setWidgetResizable(true);
    scroll->setFrameShape(QFrame::NoFrame);
    outer->addWidget(scroll);
    auto *content = new QWidget(scroll);
    scroll->setWidget(content);
    auto *row = new QHBoxLayout(content);
    row->setContentsMargins(18, 16, 18, 18);
    row->setSpacing(12);
    auto *left = new QVBoxLayout;
    left->setSpacing(12);
    left->addWidget(buildHealth());
    left->addWidget(buildDiagnostics());
    left->addStretch(1);
    row->addLayout(left, 4);
    auto *right = new QVBoxLayout;
    right->addWidget(buildUpdate());
    right->addStretch(1);
    row->addLayout(right, 5);

    connect(ctx->link, &RobotConnection::healthUpdated, this, &FirmwarePage::refreshHealth);
    connect(ctx->link, &RobotConnection::healthFailed, this, &FirmwarePage::refreshHealth);
    connect(ctx->link, &RobotConnection::targetChanged, this, &FirmwarePage::refreshHealth);
    connect(ctx->link, &RobotConnection::statusChanged, this, &FirmwarePage::refreshUpdateEnabled);
    connect(ctx->model, &RobotModel::stateChanged, this, &FirmwarePage::refreshUpdateEnabled);
    connect(ctx->link, &RobotConnection::statsChanged, this, &FirmwarePage::refreshDiagnostics);
    connect(ctx->updater, &FirmwareUpdater::uploadProgress, this, [this](qint64 sent, qint64 total) {
        m_progress->setRange(0, 1000);
        m_progress->setValue(total > 0 ? int(1000 * sent / total) : 0);
        m_progress->setFormat(tr("%1 of %2 KB").arg(sent / 1024).arg(total / 1024));
    });
    connect(ctx->updater, &FirmwareUpdater::phaseChanged, this, [this](FirmwareUpdater::Phase ph, const QString &msg) {
        m_phase->setText(QStringLiteral("<b>%1.</b> %2").arg(FirmwareUpdater::phaseName(ph), msg.toHtmlEscaped()));
        setTone(m_phase, ph == FirmwareUpdater::Phase::Kept ? Theme::Tone::Good
                         : ph == FirmwareUpdater::Phase::Failed || ph == FirmwareUpdater::Phase::RolledBack ? Theme::Tone::Danger
                                                                                                         : Theme::Tone::Info);
        if (ph == FirmwareUpdater::Phase::Restarting || ph == FirmwareUpdater::Phase::Trial) {
            m_progress->setRange(0, 0);  // busy
        } else if (!m_ctx->updater->isBusy()) {
            m_progress->setRange(0, 1);
            m_progress->setValue(ph == FirmwareUpdater::Phase::Kept ? 1 : 0);
            m_progress->setFormat(FirmwareUpdater::phaseName(ph));
        }
        m_ctx->link->refreshHealth();
        refreshUpdateEnabled();
    });
    auto *clock = new QTimer(this);
    clock->setInterval(1000);
    connect(clock, &QTimer::timeout, this, &FirmwarePage::refreshHealth);
    clock->start();
    refreshHealth();
    refreshDiagnostics();
}

QWidget *FirmwarePage::buildHealth()
{
    auto *card = new Card(tr("Robot firmware"), this);
    auto *refresh = new QPushButton(Theme::icon(QStringLiteral("view-refresh"), QStyle::SP_BrowserReload), tr("Refresh"), card);
    connect(refresh, &QPushButton::clicked, m_ctx->link, &RobotConnection::refreshHealth);
    card->headerTrailing()->addWidget(refresh);
    auto *f = new QFormLayout;
    m_fw = valueLabel(card);
    m_built = valueLabel(card);
    m_uptime = valueLabel(card);
    m_reset = valueLabel(card);
    m_ota = valueLabel(card);
    m_clients = valueLabel(card);
    m_checked = valueLabel(card);
    f->addRow(tr("Running"), m_fw);
    f->addRow(tr("This app knows"), m_built);
    f->addRow(tr("Up for"), m_uptime);
    f->addRow(tr("Last restart"), m_reset);
    f->addRow(tr("Update state"), m_ota);
    f->addRow(tr("Clients"), m_clients);
    f->addRow(tr("Checked"), m_checked);
    card->body()->addLayout(f);
    m_healthNote = new QLabel(card);
    m_healthNote->setWordWrap(true);
    card->body()->addWidget(m_healthNote);
    m_built->setText(tr("firmware %1 (limits and simulator built from these sources)").arg(Protocol::builtAgainstFirmware()));
    return card;
}

void FirmwarePage::refreshHealth()
{
    const RobotConnection *link = m_ctx->link;
    const auto h = link->health();
    if (!link->hasTarget() || !link->supportsHttp()) {
        for (QLabel *l : {m_fw, m_uptime, m_reset, m_ota, m_clients, m_checked}) l->setText(QStringLiteral("–"));
        m_healthNote->setText(link->hasTarget() ? tr("Firmware details come from the robot's /health page, which is only "
                                                     "reachable over Wi-Fi.")
                                                : tr("Connect to a robot over Wi-Fi to read its firmware details."));
        return;
    }
    if (!h) {
        m_healthNote->setText(tr("Asking the robot…"));
        return;
    }
    m_healthNote->clear();
    m_fw->setText(h->simulator ? tr("%1 (simulator)").arg(h->firmware) : h->firmware);
    const int cmp = Protocol::compareVersions(h->firmware, Protocol::builtAgainstFirmware());
    setTone(m_fw, cmp < 0 ? Theme::Tone::Warning : Theme::Tone::Neutral);
    if (cmp < 0) m_healthNote->setText(tr("The robot runs older firmware than this Control Center was built with."));
    const qint64 up = h->uptimeS + (QDateTime::currentMSecsSinceEpoch() - h->tMs) / 1000;
    m_uptime->setText(SessionStore::formatDuration(double(up)));
    m_reset->setText(Protocol::resetReasonText(h->resetReason));
    setTone(m_reset, Protocol::resetWasUnexpected(h->resetReason) ? Theme::Tone::Warning : Theme::Tone::Neutral);
    m_ota->setText(Protocol::otaStateText(h->ota));
    setTone(m_ota, h->ota == QLatin1String("rolled_back") ? Theme::Tone::Danger
                   : h->ota == QLatin1String("trial") ? Theme::Tone::Info : Theme::Tone::Neutral);
    m_clients->setText(tr("%n connected", nullptr, h->clients));
    m_checked->setText(Theme::formatAgo(QDateTime::currentMSecsSinceEpoch() - h->tMs));
}

QWidget *FirmwarePage::buildUpdate()
{
    auto *card = new Card(tr("Update over Wi-Fi"), this);
    card->setSubtitle(tr("The robot must be stopped. The new firmware runs on trial: the robot keeps it once it has run "
                         "20 s and this Control Center reconnects, and goes back to the old one by itself if it fails."));
    auto *f = new QFormLayout;
    f->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    m_builds = new QComboBox(card);
    m_builds->addItem(tr("Choose a file…"));
    for (const QString &p : AppPaths::firmwareBuildCandidates())
        m_builds->addItem(tr("PlatformIO build, %1").arg(QFileInfo(p).lastModified().toString(QStringLiteral("d MMM HH:mm"))), p);
    f->addRow(tr("Firmware"), m_builds);
    auto *pathRow = new QHBoxLayout;
    m_path = new QLineEdit(card);
    m_path->setPlaceholderText(tr(".pio/build/esp32dev/firmware.bin"));
    auto *browse = new QPushButton(Theme::icon(QStringLiteral("document-open"), QStyle::SP_DialogOpenButton), tr("Browse…"), card);
    pathRow->addWidget(m_path, 1);
    pathRow->addWidget(browse);
    f->addRow(QString(), pathRow);
    m_fileInfo = new QLabel(card);
    m_fileInfo->setWordWrap(true);
    m_fileInfo->setTextInteractionFlags(Qt::TextSelectableByMouse);
    f->addRow(QString(), m_fileInfo);
    m_password = new QLineEdit(card);
    m_password->setEchoMode(QLineEdit::Password);
    m_password->setText(QSettings().value(QStringLiteral("ota/password"), QString::fromLatin1(kDefaultPassword)).toString());
    m_password->setToolTip(tr("User \"arc\". The default is the robot's Wi-Fi password, unless the firmware was built with "
                              "-DARC_OTA_PASS."));
    f->addRow(tr("Update password"), m_password);
    card->body()->addLayout(f);

    m_upload = new QPushButton(Theme::icon(QStringLiteral("cloud-upload"), QStyle::SP_ArrowUp), tr("Upload and update"), card);
    m_upload->setMinimumHeight(38);
    card->body()->addWidget(m_upload);
    m_progress = new QProgressBar(card);
    m_progress->setRange(0, 1);
    m_progress->setValue(0);
    m_progress->setFormat(tr("Ready"));
    m_progress->setTextVisible(true);
    card->body()->addWidget(m_progress);
    m_phase = new QLabel(card);
    m_phase->setWordWrap(true);
    card->body()->addWidget(m_phase);

    connect(m_builds, &QComboBox::activated, this, [this](int i) {
        if (i > 0) m_path->setText(m_builds->itemData(i).toString());
    });
    connect(browse, &QPushButton::clicked, this, [this]() {
        const QString start = m_path->text().isEmpty() ? QDir::homePath() : QFileInfo(m_path->text()).absolutePath();
        const QString p = QFileDialog::getOpenFileName(this, tr("Choose firmware"), start, tr("Firmware images (*.bin)"));
        if (!p.isEmpty()) m_path->setText(p);
    });
    connect(m_path, &QLineEdit::textChanged, this, &FirmwarePage::inspectFile);
    connect(m_upload, &QPushButton::clicked, this, &FirmwarePage::startUpdate);
    if (m_builds->count() > 1) {
        m_builds->setCurrentIndex(1);
        m_path->setText(m_builds->itemData(1).toString());
    } else {
        inspectFile(QString());
    }
    return card;
}

void FirmwarePage::inspectFile(const QString &path)
{
    if (path.trimmed().isEmpty()) {
        m_image = FirmwareImage{};
        m_image.error = tr("No file chosen.");
        m_fileInfo->setText(tr("Build the firmware with <code>pio run</code>; the file appears in the list above."));
        refreshUpdateEnabled();
        return;
    }
    m_image = FirmwareImage::inspect(path.trimmed());
    QString info;
    if (m_image.espImage) {
        info = tr("%1 KB · built %2 · %3 · SHA-256 %4…")
                   .arg(m_image.size / 1024)
                   .arg(Theme::formatAgo(m_image.modified.msecsTo(QDateTime::currentDateTime())))
                   .arg(m_image.chip)
                   .arg(QString::fromLatin1(m_image.sha256.toHex().left(12)));
        if (m_image.arcFirmware)
            info += QStringLiteral("<br>") + (m_image.arcVersion.isEmpty() ? tr("A.R.C. firmware")
                                                                            : tr("A.R.C. firmware %1").arg(m_image.arcVersion));
    }
    if (!m_image.error.isEmpty()) {
        info += (info.isEmpty() ? QString() : QStringLiteral("<br>")) +
                QStringLiteral("<span style='color:%1'>%2</span>").arg(Theme::tone(Theme::Tone::Danger).name(), m_image.error.toHtmlEscaped());
    } else if (!m_image.warning.isEmpty()) {
        info += QStringLiteral("<br><span style='color:%1'>%2</span>").arg(Theme::tone(Theme::Tone::Warning).name(),
                                                                          m_image.warning.toHtmlEscaped());
    }
    m_fileInfo->setText(info);
    refreshUpdateEnabled();
}

void FirmwarePage::refreshUpdateEnabled()
{
    const RobotConnection *link = m_ctx->link;
    const RobotModel *m = m_ctx->model;
    QString why;
    if (m_ctx->updater->isBusy()) why = tr("An update is running.");
    else if (!link->hasTarget() || !link->supportsHttp()) why = tr("Connect to the robot over Wi-Fi.");
    else if (!m->hasTelemetry()) why = tr("Waiting for the robot.");
    else if (m->state() == RobotState::Paused) why = tr("The robot is paused mid-pass: press Stop first.");
    else if (!m->atRest()) why = tr("The robot is moving: press Stop and wait until it has stopped.");
    else if (!m_image.uploadable()) why = m_image.error;
    m_upload->setEnabled(why.isEmpty());
    m_upload->setToolTip(why);
    if (!m_ctx->updater->isBusy() && m_ctx->updater->phase() == FirmwareUpdater::Phase::Idle) {
        m_phase->setText(why.isEmpty() ? tr("Ready. The robot is stopped and the file looks right.") : why);
        setTone(m_phase, why.isEmpty() ? Theme::Tone::Good : Theme::Tone::Muted);
    }
}

void FirmwarePage::startUpdate()
{
    const QString pw = m_password->text();
    const QString msg = tr("Upload %1 (%2 KB) to %3?\n\nThe robot restarts into the new firmware. Do not switch it off "
                           "until this page says the firmware was kept.")
                            .arg(QFileInfo(m_image.path).fileName()).arg(m_image.size / 1024).arg(m_ctx->profile().name);
    if (QMessageBox::question(this, tr("Update firmware"), msg) != QMessageBox::Yes) return;
    QSettings().setValue(QStringLiteral("ota/password"), pw);
    QString err;
    if (!m_ctx->updater->start(m_ctx->link->target().httpBase(), m_image, QStringLiteral("arc"), pw, m_ctx->link->health(), &err))
        QMessageBox::warning(this, tr("Update not started"), err);
}

QWidget *FirmwarePage::buildDiagnostics()
{
    auto *card = new Card(tr("Link diagnostics"), this);
    auto *copy = new QPushButton(Theme::icon(QStringLiteral("edit-copy"), QStyle::SP_FileIcon), tr("Copy report"), card);
    copy->setToolTip(tr("Copies versions, link numbers and the robot's state, for a support message."));
    connect(copy, &QPushButton::clicked, this, [this]() {
        QApplication::clipboard()->setText(diagnosticsText());
        m_ctx->notify(tr("Diagnostics copied to the clipboard."), Theme::Tone::Good);
    });
    card->headerTrailing()->addWidget(copy);
    m_diag = new QLabel(card);
    m_diag->setFont(Theme::monoFont(0.95));
    m_diag->setTextInteractionFlags(Qt::TextSelectableByMouse);
    card->body()->addWidget(m_diag);
    return card;
}

QString FirmwarePage::diagnosticsText() const
{
    const RobotConnection *link = m_ctx->link;
    const LinkStats &s = link->stats();
    QStringList out;
    out << QStringLiteral("%1, Qt %2").arg(AppInfo::nameAndVersion(), QString::fromLatin1(qVersion()));
    out << tr("Robot profile:   %1 (%2)").arg(m_ctx->profile().name, m_ctx->profile().summary());
    out << tr("Link:            %1, %2").arg(link->hasTarget() ? link->target().kindName() : tr("none"), link->statusText());
    if (link->transport()) out << tr("Endpoint:        %1").arg(link->transport()->endpoint());
    out << tr("Frames:          %1 (%2 Hz now)").arg(s.frames).arg(s.rateHz, 0, 'f', 0);
    out << tr("Round trip:      %1").arg(s.rttMs >= 0 ? tr("%1 ms").arg(s.rttMs) : tr("not measured"));
    out << tr("Gaps > 0.5 s:    %1 (longest %2 s)").arg(s.gaps).arg(s.maxGapMs / 1000.0, 0, 'f', 1);
    out << tr("Reconnects:      %1").arg(s.reconnects);
    out << tr("Commands sent:   %1, refused %2").arg(s.commandsSent).arg(s.refusals);
    out << tr("Received:        %1 KB").arg(s.bytes / 1024);
    if (const auto h = link->health())
        out << tr("Firmware:        %1, up %2 s, reset %3, ota %4").arg(h->firmware).arg(h->uptimeS).arg(h->resetReason, h->ota);
    if (m_ctx->model->hasTelemetry()) {
        const Telemetry &t = m_ctx->model->telemetry();
        out << tr("State:           %1, faults %2, warnings %3").arg(t.stateKey).arg(t.fault).arg(t.warn);
        out << tr("Battery:         %1 V, %2 mA").arg(t.vBat, 0, 'f', 2).arg(t.iMa, 0, 'f', 0);
    }
    return out.join(QLatin1Char('\n'));
}

void FirmwarePage::refreshDiagnostics()
{
    if (!isVisible() && !m_diag->text().isEmpty()) return;
    const LinkStats &s = m_ctx->link->stats();
    m_diag->setText(tr("Frames      %1  (%2 Hz)\nRound trip  %3\nGaps        %4 over 0.5 s, longest %5 s\nReconnects  %6\n"
                       "Commands    %7 sent, %8 refused\nReceived    %9 KB")
                        .arg(s.frames).arg(s.rateHz, 0, 'f', 0)
                        .arg(s.rttMs >= 0 ? tr("%1 ms").arg(s.rttMs) : tr("–"))
                        .arg(s.gaps).arg(s.maxGapMs / 1000.0, 0, 'f', 1).arg(s.reconnects)
                        .arg(s.commandsSent).arg(s.refusals).arg(s.bytes / 1024));
}

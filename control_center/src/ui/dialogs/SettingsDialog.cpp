#include "SettingsDialog.h"

#include <QCheckBox>
#include <QDesktopServices>
#include <QDialogButtonBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QTabWidget>
#include <QUrl>
#include <QVBoxLayout>

#include "AppPaths.h"
#include "ProfileDialog.h"
#include "RobotProfile.h"

SettingsDialog::SettingsDialog(const AppSettings &s, QWidget *parent)
    : QDialog(parent)
{
    setWindowTitle(tr("Configure Control Center"));
    resize(560, 460);
    auto *col = new QVBoxLayout(this);
    auto *tabs = new QTabWidget(this);

    auto *general = new QWidget(tabs);
    auto *g = new QVBoxLayout(general);
    m_confirm = new QCheckBox(tr("Ask before starting a clean (keeps hands clear of the carriage)"), general);
    m_confirm->setChecked(s.confirmStart);
    m_notify = new QCheckBox(tr("Desktop notifications for faults, finished runs and lost links"), general);
    m_notify->setChecked(s.notifications);
    m_record = new QCheckBox(tr("Save every cleaning run (summary and full telemetry)"), general);
    m_record->setChecked(s.recordSessions);
    m_inhibit = new QCheckBox(tr("Keep the computer awake while the robot is cleaning"), general);
    m_inhibit->setChecked(s.inhibitSleep);
    m_autoConnect = new QCheckBox(tr("Reconnect to the last robot when the Control Center starts"), general);
    m_autoConnect->setChecked(s.connectOnLaunch);
    m_tray = new QCheckBox(tr("Show the robot's state in the system tray"), general);
    m_tray->setChecked(s.showTray);
    for (QCheckBox *c : {m_confirm, m_notify, m_record, m_inhibit, m_autoConnect, m_tray}) g->addWidget(c);
    g->addSpacing(12);
    auto *data = new QLabel(tr("Runs, recordings and the journal are kept in <a href='data'>%1</a>.")
                                .arg(AppPaths::dataDir().toHtmlEscaped()), general);
    data->setWordWrap(true);
    connect(data, &QLabel::linkActivated, this, []() { QDesktopServices::openUrl(QUrl::fromLocalFile(AppPaths::dataDir())); });
    g->addWidget(data);
    g->addStretch(1);
    tabs->addTab(general, tr("General"));

    auto *robots = new QWidget(tabs);
    auto *r = new QVBoxLayout(robots);
    r->addWidget(new QLabel(tr("Robots this Control Center knows. Each keeps its own address, rail and calibration."), robots));
    m_profiles = new QListWidget(robots);
    r->addWidget(m_profiles, 1);
    auto *btns = new QHBoxLayout;
    auto *add = new QPushButton(tr("Add…"), robots);
    m_edit = new QPushButton(tr("Edit…"), robots);
    m_remove = new QPushButton(tr("Remove"), robots);
    btns->addWidget(add);
    btns->addWidget(m_edit);
    btns->addWidget(m_remove);
    btns->addStretch(1);
    r->addLayout(btns);
    tabs->addTab(robots, tr("Robots"));
    col->addWidget(tabs, 1);

    auto *box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(box, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(box, &QDialogButtonBox::rejected, this, &QDialog::reject);
    col->addWidget(box);

    connect(add, &QPushButton::clicked, this, [this]() {
        RobotProfile p;
        p.name = tr("A.R.C. robot %1").arg(ProfileStore::load().size() + 1);
        ProfileDialog dlg(p, this);
        if (dlg.exec() != QDialog::Accepted) return;
        ProfileStore::update(dlg.profile());
        m_profilesChanged = true;
        reloadProfiles();
    });
    auto editCurrent = [this]() {
        auto *item = m_profiles->currentItem();
        if (!item) return;
        const auto p = ProfileStore::find(item->data(Qt::UserRole).toString());
        if (!p) return;
        ProfileDialog dlg(*p, this);
        if (dlg.exec() != QDialog::Accepted) return;
        ProfileStore::update(dlg.profile());
        m_profilesChanged = true;
        reloadProfiles();
    };
    connect(m_edit, &QPushButton::clicked, this, editCurrent);
    connect(m_profiles, &QListWidget::itemDoubleClicked, this, editCurrent);
    connect(m_remove, &QPushButton::clicked, this, [this]() {
        auto *item = m_profiles->currentItem();
        if (!item) return;
        QList<RobotProfile> all = ProfileStore::load();
        if (all.size() <= 1) {
            QMessageBox::information(this, tr("Remove robot"), tr("Keep at least one robot."));
            return;
        }
        const QString id = item->data(Qt::UserRole).toString();
        if (QMessageBox::question(this, tr("Remove robot"), tr("Remove \"%1\"? Its saved runs stay.").arg(item->text()))
            != QMessageBox::Yes)
            return;
        all.erase(std::remove_if(all.begin(), all.end(), [&](const RobotProfile &p) { return p.id == id; }), all.end());
        ProfileStore::save(all);
        m_profilesChanged = true;
        reloadProfiles();
    });
    connect(m_profiles, &QListWidget::currentRowChanged, this, [this](int row) {
        m_edit->setEnabled(row >= 0);
        m_remove->setEnabled(row >= 0);
    });
    reloadProfiles();
}

void SettingsDialog::reloadProfiles()
{
    m_profiles->clear();
    for (const RobotProfile &p : ProfileStore::load()) {
        auto *item = new QListWidgetItem(QStringLiteral("%1\n%2").arg(p.name, p.summary()), m_profiles);
        item->setData(Qt::UserRole, p.id);
    }
    m_profiles->setCurrentRow(0);
}

AppSettings SettingsDialog::settings() const
{
    AppSettings s;
    s.confirmStart = m_confirm->isChecked();
    s.notifications = m_notify->isChecked();
    s.recordSessions = m_record->isChecked();
    s.inhibitSleep = m_inhibit->isChecked();
    s.connectOnLaunch = m_autoConnect->isChecked();
    s.showTray = m_tray->isChecked();
    return s;
}

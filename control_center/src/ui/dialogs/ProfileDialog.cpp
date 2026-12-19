#include "ProfileDialog.h"

#include "arc_config.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSpinBox>
#include <QStackedWidget>
#include <QUuid>
#include <QVBoxLayout>

#include "SerialTransport.h"

ProfileDialog::ProfileDialog(const RobotProfile &profile, QWidget *parent)
    : QDialog(parent)
    , m_p(profile)
{
    setWindowTitle(profile.id.isEmpty() ? tr("Add robot") : tr("Edit robot"));
    auto *col = new QVBoxLayout(this);
    auto *f = new QFormLayout;
    f->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);

    m_name = new QLineEdit(profile.name, this);
    m_name->setPlaceholderText(tr("For example: Bench unit, Site 1 east row"));
    f->addRow(tr("Name"), m_name);

    m_link = new QComboBox(this);
    m_link->addItem(tr("Wi-Fi (the robot's ARC_GANTRY_SCADA network)"));
    m_link->addItem(tr("USB serial cable (bench)"));
    f->addRow(tr("Connect over"), m_link);

    m_linkPages = new QStackedWidget(this);
    auto *wifi = new QWidget(m_linkPages);
    auto *wf = new QFormLayout(wifi);
    wf->setContentsMargins(0, 0, 0, 0);
    m_host = new QLineEdit(profile.host, wifi);
    m_host->setPlaceholderText(QStringLiteral("192.168.4.1"));
    m_host->setToolTip(tr("The robot's own access point is always 192.168.4.1. Add :port for a simulator elsewhere."));
    wf->addRow(tr("Address"), m_host);
    auto *usb = new QWidget(m_linkPages);
    auto *uf = new QFormLayout(usb);
    uf->setContentsMargins(0, 0, 0, 0);
    m_device = new QComboBox(usb);
    m_device->setEditable(true);
    m_device->addItem(tr("First USB serial port found"), QString());
    for (const SerialTransport::PortInfo &p : SerialTransport::availablePorts()) m_device->addItem(p.label, p.path);
    if (!profile.serialDevice.isEmpty()) {
        const int i = m_device->findData(profile.serialDevice);
        if (i >= 0) m_device->setCurrentIndex(i);
        else m_device->setEditText(profile.serialDevice);
    }
    uf->addRow(tr("Port"), m_device);
    m_linkPages->addWidget(wifi);
    m_linkPages->addWidget(usb);
    f->addRow(QString(), m_linkPages);
    connect(m_link, &QComboBox::currentIndexChanged, m_linkPages, &QStackedWidget::setCurrentIndex);
    m_link->setCurrentIndex(profile.link == RobotProfile::Link::Serial ? 1 : 0);

    m_rail = new QDoubleSpinBox(this);
    m_rail->setRange(100, 100000);
    m_rail->setDecimals(0);
    m_rail->setSuffix(QStringLiteral(" mm"));
    m_rail->setValue(profile.railMm);
    f->addRow(tr("Rail length"), m_rail);
    m_stroke = new QDoubleSpinBox(this);
    m_stroke->setRange(50, 100000);
    m_stroke->setDecimals(0);
    m_stroke->setSuffix(QStringLiteral(" mm"));
    m_stroke->setValue(profile.strokeMm);
    m_stroke->setToolTip(tr("End-stop to end-stop. The robot re-measures it on every full pass."));
    f->addRow(tr("Stroke"), m_stroke);
    m_scale = new QDoubleSpinBox(this);
    m_scale->setRange(0.05, 50);
    m_scale->setDecimals(4);
    m_scale->setSingleStep(0.01);
    m_scale->setValue(profile.distanceScale);
    m_scale->setToolTip(tr("Real millimetres per millimetre the firmware counts. Measure it on the Commissioning page."));
    f->addRow(tr("Distance calibration"), m_scale);
    m_battery = new QSpinBox(this);
    m_battery->setRange(500, 20000);
    m_battery->setSingleStep(100);
    m_battery->setSuffix(QStringLiteral(" mAh"));
    m_battery->setValue(profile.batteryMah);
    f->addRow(tr("Battery capacity (%1S1P)").arg(arc::cfg::BATT_CELLS), m_battery);
    m_notes = new QPlainTextEdit(profile.notes, this);
    m_notes->setPlaceholderText(tr("Site, serial number, anything worth remembering"));
    m_notes->setMaximumHeight(80);
    f->addRow(tr("Notes"), m_notes);
    col->addLayout(f);

    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(m_name, &QLineEdit::textChanged, this, [buttons](const QString &t) {
        buttons->button(QDialogButtonBox::Ok)->setEnabled(!t.trimmed().isEmpty());
    });
    col->addWidget(buttons);
}

RobotProfile ProfileDialog::profile() const
{
    RobotProfile p = m_p;
    if (p.id.isEmpty()) p.id = QUuid::createUuid().toString(QUuid::WithoutBraces);
    p.name = m_name->text().trimmed();
    p.link = m_link->currentIndex() == 1 ? RobotProfile::Link::Serial : RobotProfile::Link::WiFi;
    p.host = m_host->text().trimmed().isEmpty() ? QStringLiteral("192.168.4.1") : m_host->text().trimmed();
    const int i = m_device->currentIndex();
    p.serialDevice = (i >= 0 && m_device->itemText(i) == m_device->currentText()) ? m_device->itemData(i).toString()
                                                                                 : m_device->currentText().trimmed();
    p.railMm = m_rail->value();
    p.strokeMm = m_stroke->value();
    p.distanceScale = m_scale->value();
    p.batteryMah = m_battery->value();
    p.notes = m_notes->toPlainText();
    return p;
}

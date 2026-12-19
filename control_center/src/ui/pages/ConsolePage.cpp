#include "ConsolePage.h"

#include <QCheckBox>
#include <QCompleter>
#include <QDateTime>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QJsonDocument>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSplitter>
#include <QTreeWidget>
#include <QVBoxLayout>

#include "AppContext.h"
#include "Protocol.h"
#include "RobotConnection.h"
#include "Theme.h"
#include "widgets/Card.h"

namespace {

struct FieldInfo {
    const char *key;
    const char *meaning;
};

// What each telemetry field means (firmware README, "Telemetry").
constexpr FieldInfo kFields[] = {
    {"state", "State machine state"},
    {"v_bat", "Battery voltage, V (battery side of the shunt)"},
    {"i_mA", "Current drawn by the whole robot, mA"},
    {"p_w", "Power, W"},
    {"speed", "Measured drive speed, % of the nominal speed"},
    {"pass_mm", "Encoder distance since this leg started or resumed, mm"},
    {"skew_mm", "Left minus right bogie since START, mm (trips at 15)"},
    {"lim", "End-stops: 1 = front, 2 = rear (home), 3 = both"},
    {"fault", "Latched faults (bit mask)"},
    {"warn", "Warnings (bit mask)"},
    {"duty_s", "Roller seconds used of the 900 s budget"},
    {"rest_s", "Rest seconds still required"},
    {"set_speed", "Stored speed setpoint, %"},
    {"set_blower", "Stored blower setpoint, %"},
    {"travel_max", "Travel limit, mm (0 = off)"},
    {"rssi", "Wi-Fi signal, dBm (0 = SoftAP, not reported)"},
};

}  // namespace

ConsolePage::ConsolePage(AppContext *ctx, QWidget *parent)
    : QWidget(parent)
    , m_ctx(ctx)
{
    auto *col = new QVBoxLayout(this);
    col->setContentsMargins(18, 16, 18, 18);
    col->setSpacing(10);

    auto *split = new QSplitter(Qt::Horizontal, this);
    split->setChildrenCollapsible(false);

    auto *left = new Card(tr("Link console"), split);
    auto *opts = new QHBoxLayout;
    m_showLog = new QCheckBox(tr("Robot log lines"), left);
    m_showLog->setChecked(true);
    m_showFrames = new QCheckBox(tr("Telemetry frames (1 per second)"), left);
    auto *clear = new QPushButton(Theme::icon(QStringLiteral("edit-clear"), QStyle::SP_DialogResetButton), tr("Clear"), left);
    opts->addWidget(m_showLog);
    opts->addWidget(m_showFrames);
    opts->addStretch(1);
    opts->addWidget(clear);
    left->body()->addLayout(opts);

    m_out = new QPlainTextEdit(left);
    m_out->setReadOnly(true);
    m_out->setMaximumBlockCount(5000);
    m_out->setFont(Theme::monoFont());
    m_out->setLineWrapMode(QPlainTextEdit::WidgetWidth);
    left->body()->addWidget(m_out, 1);

    auto *inRow = new QHBoxLayout;
    m_input = new QLineEdit(left);
    m_input->setFont(Theme::monoFont());
    m_input->setPlaceholderText(tr("START_CLEAN · PAUSE · STOP · SPEED_SET:60 · BLOWER_PWM:80 · TRAVEL_MAX:1200"));
    auto *completer = new QCompleter(Protocol::commandCompletions(), m_input);
    completer->setCaseSensitivity(Qt::CaseInsensitive);
    m_input->setCompleter(completer);
    m_input->installEventFilter(this);
    m_send = new QPushButton(Theme::icon(QStringLiteral("document-send"), QStyle::SP_ArrowForward), tr("Send"), left);
    inRow->addWidget(m_input, 1);
    inRow->addWidget(m_send);
    left->body()->addLayout(inRow);
    m_check = new QLabel(left);
    m_check->setWordWrap(true);
    left->body()->addWidget(m_check);

    auto *right = new Card(tr("Latest frame"), split);
    right->setSubtitle(tr("The newest telemetry, field by field."));
    m_inspector = new QTreeWidget(right);
    m_inspector->setColumnCount(3);
    m_inspector->setHeaderLabels({tr("Field"), tr("Value"), tr("Meaning")});
    m_inspector->setRootIsDecorated(false);
    m_inspector->setAlternatingRowColors(true);
    m_inspector->header()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    m_inspector->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    m_inspector->setFont(font());
    for (const FieldInfo &f : kFields) {
        auto *item = new QTreeWidgetItem(m_inspector, {QString::fromLatin1(f.key), QStringLiteral("–"), tr(f.meaning)});
        item->setFont(0, Theme::monoFont());
        item->setFont(1, Theme::monoFont());
    }
    right->body()->addWidget(m_inspector, 1);

    split->addWidget(left);
    split->addWidget(right);
    split->setStretchFactor(0, 3);
    split->setStretchFactor(1, 2);
    col->addWidget(split, 1);

    connect(clear, &QPushButton::clicked, m_out, &QPlainTextEdit::clear);
    connect(m_send, &QPushButton::clicked, this, &ConsolePage::sendTyped);
    connect(m_input, &QLineEdit::returnPressed, this, &ConsolePage::sendTyped);
    connect(m_input, &QLineEdit::textChanged, this, &ConsolePage::validate);

    RobotConnection *link = ctx->link;
    connect(link, &RobotConnection::commandSent, this, [this](const QString &cmd, const QString &origin, qint64) {
        append(origin == QLatin1String("operator") ? QStringLiteral("TX ▸ %1").arg(cmd)
                                                   : QStringLiteral("TX ▸ %1   (%2)").arg(cmd, origin),
               Theme::tone(Theme::Tone::Info), true);
    });
    connect(link, &RobotConnection::refused, this, [this](const Refusal &r, qint64) {
        append(r.command == QLatin1String("?") ? QStringLiteral("RX ◂ not understood: %1").arg(r.reason)
                                               : QStringLiteral("RX ◂ refused %1: %2").arg(r.command, r.reason),
               Theme::tone(Theme::Tone::Warning), true);
    });
    connect(link, &RobotConnection::textReceived, this, [this](const QString &line, qint64) {
        if (!m_showLog->isChecked()) return;
        const bool err = line.contains(QLatin1String("refused")) || line.contains(QLatin1String("fault"), Qt::CaseInsensitive);
        append(line, err ? Theme::tone(Theme::Tone::Warning) : Theme::mutedText());
    });
    connect(link, &RobotConnection::linkMessage, this, [this](const QString &msg, bool isError) {
        append(QStringLiteral("── %1").arg(msg), isError ? Theme::tone(Theme::Tone::Danger) : Theme::mutedText());
    });
    connect(link, &RobotConnection::frameReceived, this, [this](const QJsonObject &o, qint64 t) {
        if (o.contains(QLatin1String("event"))) return;
        m_lastFrame = o;
        m_frameDirty = true;
        if (m_showFrames->isChecked() && t - m_lastFrameShown >= 1000) {
            m_lastFrameShown = t;
            append(QStringLiteral("RX ◂ ") + QString::fromUtf8(QJsonDocument(o).toJson(QJsonDocument::Compact)), Theme::mutedText());
        }
    });
    connect(link, &RobotConnection::targetChanged, this, &ConsolePage::validate);
    connect(link, &RobotConnection::statusChanged, this, &ConsolePage::validate);
    m_inspectTimer.setInterval(250);
    connect(&m_inspectTimer, &QTimer::timeout, this, &ConsolePage::updateInspector);
    m_inspectTimer.start();
    validate();
    append(tr("Commands typed here go straight to the robot. Esc stops it from anywhere in the window."), Theme::mutedText());
}

void ConsolePage::append(const QString &text, const QColor &color, bool bold)
{
    const QString time = QDateTime::currentDateTime().toString(QStringLiteral("HH:mm:ss.zzz"));
    QString html = QStringLiteral("<span style='color:%1'>%2</span>  ").arg(Theme::mutedText().name(), time);
    QString body = text.toHtmlEscaped();
    if (bold) body = QStringLiteral("<b>%1</b>").arg(body);
    if (color.isValid()) body = QStringLiteral("<span style='color:%1'>%2</span>").arg(color.name(), body);
    m_out->appendHtml(html + body);
}

void ConsolePage::validate()
{
    const QString text = m_input->text();
    const bool serial = m_ctx->link->hasTarget() && m_ctx->link->target().kind == ConnectionTarget::Kind::Serial;
    if (text.trimmed().isEmpty()) {
        m_check->setText(serial ? tr("Over USB, STATUS and HELP also work.") : QString());
        m_send->setEnabled(false);
        return;
    }
    const Protocol::CommandCheck c = Protocol::checkCommand(text);
    QPalette pal = m_check->palette();
    if (!c.ok) {
        pal.setColor(QPalette::WindowText, Theme::tone(Theme::Tone::Danger));
        m_check->setText(tr("The robot would refuse this: %1").arg(c.error));
    } else if (c.serialOnly && !serial) {
        pal.setColor(QPalette::WindowText, Theme::tone(Theme::Tone::Warning));
        m_check->setText(tr("%1 only works over the USB serial console.").arg(c.name));
    } else if (!c.note.isEmpty()) {
        pal.setColor(QPalette::WindowText, Theme::tone(Theme::Tone::Warning));
        m_check->setText(tr("Sends %1. %2").arg(c.normalized, c.note));
    } else {
        pal.setColor(QPalette::WindowText, Theme::mutedText());
        m_check->setText(tr("Sends %1").arg(c.normalized));
    }
    m_check->setPalette(pal);
    m_send->setEnabled(m_ctx->link->canCommand() && c.ok && (!c.serialOnly || serial));
}

void ConsolePage::sendTyped()
{
    const QString text = m_input->text().trimmed();
    if (text.isEmpty() || !m_send->isEnabled()) return;
    const Protocol::CommandCheck c = Protocol::checkCommand(text);
    // Send what the operator typed (so JSON forms are tested as typed); the check only guards against typos.
    if (m_ctx->send(text.startsWith(QLatin1Char('{')) ? text : c.normalized)) {
        m_historyLines.removeAll(text);
        m_historyLines.append(text);
        while (m_historyLines.size() > 100) m_historyLines.removeFirst();
        m_historyPos = -1;
        m_input->clear();
    }
}

bool ConsolePage::eventFilter(QObject *watched, QEvent *event)
{
    if (watched == m_input && event->type() == QEvent::KeyPress && !m_historyLines.isEmpty()) {
        auto *ke = static_cast<QKeyEvent *>(event);
        if (ke->key() == Qt::Key_Up || ke->key() == Qt::Key_Down) {
            if (m_input->completer() && m_input->completer()->popup()->isVisible()) return false;
            if (ke->key() == Qt::Key_Up)
                m_historyPos = m_historyPos < 0 ? int(m_historyLines.size()) - 1 : std::max(0, m_historyPos - 1);
            else
                m_historyPos = m_historyPos < 0 ? -1 : m_historyPos + 1;
            if (m_historyPos >= m_historyLines.size()) m_historyPos = -1;
            m_input->setText(m_historyPos >= 0 ? m_historyLines.at(m_historyPos) : QString());
            return true;
        }
    }
    return QWidget::eventFilter(watched, event);
}

void ConsolePage::updateInspector()
{
    if (!m_frameDirty || !isVisible()) return;
    m_frameDirty = false;
    for (int i = 0; i < m_inspector->topLevelItemCount(); ++i) {
        QTreeWidgetItem *item = m_inspector->topLevelItem(i);
        const QString key = item->text(0);
        const QJsonValue v = m_lastFrame.value(key);
        QString text;
        if (v.isUndefined()) {
            text = tr("(not sent)");
        } else if (v.isString()) {
            text = v.toString();
        } else if (key == QLatin1String("fault")) {
            text = QStringLiteral("%1  %2").arg(v.toInt()).arg(Protocol::describeFaults(v.toInt()));
        } else if (key == QLatin1String("warn")) {
            text = QStringLiteral("%1  %2").arg(v.toInt()).arg(Protocol::describeWarnings(v.toInt()));
        } else {
            text = QString::number(v.toDouble(), 'g', 8);
        }
        item->setText(1, text);
    }
}

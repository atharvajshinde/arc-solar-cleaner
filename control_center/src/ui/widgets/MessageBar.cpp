#include "MessageBar.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QToolButton>

MessageBar::MessageBar(QWidget *parent)
    : QFrame(parent)
{
    auto *row = new QHBoxLayout(this);
    row->setContentsMargins(12, 8, 8, 8);
    row->setSpacing(10);
    m_icon = new QLabel(this);
    m_icon->setFixedSize(20, 20);
    row->addWidget(m_icon, 0, Qt::AlignTop);
    m_text = new QLabel(this);
    m_text->setWordWrap(true);
    m_text->setTextInteractionFlags(Qt::TextSelectableByMouse | Qt::LinksAccessibleByMouse);
    m_text->setOpenExternalLinks(false);
    row->addWidget(m_text, 1);
    m_actions = new QHBoxLayout;
    m_actions->setSpacing(6);
    row->addLayout(m_actions);
    m_close = new QToolButton(this);
    m_close->setAutoRaise(true);
    m_close->setIcon(Theme::icon(QStringLiteral("dialog-close"), QStyle::SP_TitleBarCloseButton));
    m_close->setToolTip(tr("Close"));
    connect(m_close, &QToolButton::clicked, this, [this]() {
        hide();
        Q_EMIT closed();
    });
    row->addWidget(m_close, 0, Qt::AlignTop);
    hide();
}

void MessageBar::showMessage(const QString &text, Theme::Tone tone, bool closable)
{
    m_tone = tone;
    m_text->setText(text);
    QString iconName;
    QStyle::StandardPixmap fb = QStyle::SP_MessageBoxInformation;
    switch (tone) {
    case Theme::Tone::Danger: iconName = QStringLiteral("dialog-error"); fb = QStyle::SP_MessageBoxCritical; break;
    case Theme::Tone::Warning: iconName = QStringLiteral("dialog-warning"); fb = QStyle::SP_MessageBoxWarning; break;
    case Theme::Tone::Good: iconName = QStringLiteral("dialog-positive"); break;
    default: iconName = QStringLiteral("dialog-information"); break;
    }
    m_icon->setPixmap(Theme::icon(iconName, fb).pixmap(20, 20));
    m_close->setVisible(closable);
    QPalette pal = m_text->palette();
    pal.setColor(QPalette::WindowText, Theme::text());
    m_text->setPalette(pal);
    show();
    update();
}

void MessageBar::clearActions()
{
    while (QLayoutItem *item = m_actions->takeAt(0)) {
        delete item->widget();
        delete item;
    }
}

QToolButton *MessageBar::addAction(const QString &text, const std::function<void()> &onClick)
{
    auto *b = new QToolButton(this);
    b->setText(text);
    b->setToolButtonStyle(Qt::ToolButtonTextOnly);
    connect(b, &QToolButton::clicked, this, [onClick]() { onClick(); });
    m_actions->addWidget(b);
    return b;
}

QString MessageBar::text() const
{
    return m_text->text();
}

void MessageBar::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QColor c = Theme::tone(m_tone);
    p.setPen(QPen(Theme::mix(Theme::frame(), c, 0.7), 1));
    p.setBrush(Theme::toneBackground(m_tone));
    p.drawRoundedRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5), 6, 6);
}

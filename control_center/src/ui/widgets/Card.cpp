#include "Card.h"

#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QVBoxLayout>

#include "Theme.h"

Card::Card(const QString &title, QWidget *parent)
    : QFrame(parent)
{
    setFrameShape(QFrame::NoFrame);
    auto *outer = new QVBoxLayout(this);
    outer->setContentsMargins(16, 12, 16, 14);
    outer->setSpacing(8);

    auto *header = new QHBoxLayout;
    header->setSpacing(8);
    auto *titles = new QVBoxLayout;
    titles->setSpacing(0);
    m_title = new QLabel(title, this);
    m_title->setFont(Theme::scaledFont(1.0, true));
    m_subtitle = new QLabel(this);
    m_subtitle->setWordWrap(true);
    m_subtitle->hide();
    QPalette sp = m_subtitle->palette();
    sp.setColor(QPalette::WindowText, Theme::mutedText());
    m_subtitle->setPalette(sp);
    titles->addWidget(m_title);
    titles->addWidget(m_subtitle);
    header->addLayout(titles, 1);
    m_trailing = new QHBoxLayout;
    m_trailing->setSpacing(6);
    header->addLayout(m_trailing);
    outer->addLayout(header);
    m_title->setVisible(!title.isEmpty());

    m_body = new QVBoxLayout;
    m_body->setSpacing(8);
    outer->addLayout(m_body, 1);
}

void Card::setTitle(const QString &title)
{
    m_title->setText(title);
    m_title->setVisible(!title.isEmpty());
}

void Card::setSubtitle(const QString &subtitle)
{
    m_subtitle->setText(subtitle);
    m_subtitle->setVisible(!subtitle.isEmpty());
}

void Card::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(QPen(Theme::frame(), 1));
    p.setBrush(Theme::surface());
    p.drawRoundedRect(QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5), 8, 8);
}

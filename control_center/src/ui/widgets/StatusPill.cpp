#include "StatusPill.h"

#include <QPainter>
#include <QTimerEvent>

#include <cmath>

StatusPill::StatusPill(QWidget *parent)
    : QWidget(parent)
{
    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
}

void StatusPill::setStatus(const QString &text, Theme::Tone tone, bool pulse)
{
    const bool resize = text.size() != m_text.size();
    m_text = text;
    m_tone = tone;
    setToolTip(text);
    setAccessibleName(text);
    if (pulse != m_pulse) {
        m_pulse = pulse;
        if (pulse && !m_timer) m_timer = startTimer(60);
        if (!pulse && m_timer) {
            killTimer(m_timer);
            m_timer = 0;
        }
    }
    if (resize) updateGeometry();
    update();
}

QSize StatusPill::sizeHint() const
{
    const QFontMetrics fm(font());
    return {fm.horizontalAdvance(m_text) + 36, fm.height() + 10};
}

void StatusPill::timerEvent(QTimerEvent *event)
{
    if (event->timerId() == m_timer) {
        m_phase = (m_phase + 1) % 30;
        update();
    }
}

void StatusPill::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 1.5, -0.5, -1.5);
    const QColor c = Theme::tone(m_tone);
    p.setPen(QPen(Theme::mix(Theme::frame(), c, 0.4), 1));
    p.setBrush(Theme::mix(Theme::surface(), c, 0.08));
    p.drawRoundedRect(r, r.height() / 2, r.height() / 2);
    const qreal dotR = 4.0;
    const QPointF dot(r.left() + 13, r.center().y());
    if (m_pulse) {
        const double t = m_phase / 30.0;
        p.setPen(Qt::NoPen);
        p.setBrush(Theme::alpha(c, int(120 * (1 - t))));
        p.drawEllipse(dot, dotR + 6 * t, dotR + 6 * t);
    }
    p.setPen(Qt::NoPen);
    p.setBrush(c);
    p.drawEllipse(dot, dotR, dotR);
    p.setPen(Theme::text());
    p.drawText(QRectF(r.left() + 24, r.top(), r.width() - 30, r.height()), Qt::AlignLeft | Qt::AlignVCenter, m_text);
}

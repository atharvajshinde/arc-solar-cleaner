#include "MetricTile.h"

#include <QFontMetrics>
#include <QPainter>

MetricTile::MetricTile(const QString &title, QWidget *parent)
    : QWidget(parent)
    , m_title(title)
{
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    setAccessibleName(title);
}

void MetricTile::setValue(const QString &value, const QString &unit)
{
    if (value == m_value && unit == m_unit && !m_inactive) return;
    m_value = value;
    m_unit = unit;
    m_inactive = false;
    setAccessibleDescription(value + QLatin1Char(' ') + unit);
    update();
}

void MetricTile::setCaption(const QString &caption)
{
    if (caption == m_caption) return;
    m_caption = caption;
    setToolTip(caption);
    update();
}

void MetricTile::setTone(Theme::Tone tone)
{
    if (tone == m_tone) return;
    m_tone = tone;
    update();
}

void MetricTile::setBar(double fraction, const QList<Mark> &marks)
{
    m_bar = fraction < 0 ? -1 : std::clamp(fraction, 0.0, 1.0);
    m_marks = marks;
    update();
}

void MetricTile::setInactive(bool inactive)
{
    if (inactive == m_inactive) return;
    m_inactive = inactive;
    if (inactive) {
        m_value = QStringLiteral("–");
        m_unit.clear();
        m_bar = -1;
    }
    update();
}

QSize MetricTile::sizeHint() const
{
    const QFontMetrics fm(font());
    return {std::max(150, fm.horizontalAdvance(m_title) + 32), fm.height() * 5 + 18};
}

QSize MetricTile::minimumSizeHint() const
{
    const QFontMetrics fm(font());
    return {120, fm.height() * 5 + 18};
}

void MetricTile::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QColor accent = m_inactive ? Theme::mutedText()
                          : m_tone == Theme::Tone::Neutral ? Theme::text() : Theme::tone(m_tone);

    p.setPen(QPen(Theme::frame(), 1));
    p.setBrush(m_inactive || m_tone == Theme::Tone::Neutral || m_tone == Theme::Tone::Good ? Theme::surface()
                                                                                          : Theme::mix(Theme::surface(), accent, 0.07));
    p.drawRoundedRect(r, 8, 8);

    const int pad = 12;
    QFont titleFont = font();
    titleFont.setPointSizeF(font().pointSizeF() * 0.86);
    const QFontMetrics ftm(titleFont);
    p.setFont(titleFont);
    p.setPen(Theme::mutedText());
    const QRectF titleRect(r.left() + pad, r.top() + 8, r.width() - 2 * pad, ftm.height());
    p.drawText(titleRect, Qt::AlignLeft | Qt::AlignVCenter, ftm.elidedText(m_title.toUpper(), Qt::ElideRight, int(titleRect.width())));

    QFont valueFont = font();
    valueFont.setPointSizeF(font().pointSizeF() * 1.75);
    valueFont.setWeight(QFont::DemiBold);
    const QFontMetrics vfm(valueFont);
    const qreal valueY = titleRect.bottom() + 4;
    p.setFont(valueFont);
    p.setPen(accent);
    const int vw = vfm.horizontalAdvance(m_value);
    p.drawText(QRectF(r.left() + pad, valueY, r.width() - 2 * pad, vfm.height()), Qt::AlignLeft | Qt::AlignVCenter, m_value);
    if (!m_unit.isEmpty()) {
        QFont unitFont = font();
        p.setFont(unitFont);
        p.setPen(Theme::mutedText());
        p.drawText(QRectF(r.left() + pad + vw + 5, valueY, r.width(), vfm.height() - vfm.descent() + 1),
                   Qt::AlignLeft | Qt::AlignBottom, m_unit);
    }

    qreal y = valueY + vfm.height() + 2;
    if (m_bar >= 0) {
        const QRectF bar(r.left() + pad, y + 2, r.width() - 2 * pad, 5);
        p.setPen(Qt::NoPen);
        p.setBrush(Theme::alpha(Theme::frame(), 200));
        p.drawRoundedRect(bar, 2.5, 2.5);
        p.setBrush(accent);
        p.drawRoundedRect(QRectF(bar.left(), bar.top(), std::max(5.0, bar.width() * m_bar), bar.height()), 2.5, 2.5);
        for (const Mark &m : m_marks) {
            const qreal x = bar.left() + bar.width() * std::clamp(m.fraction, 0.0, 1.0);
            p.setPen(QPen(Theme::tone(m.tone), 2));
            p.drawLine(QPointF(x, bar.top() - 3), QPointF(x, bar.bottom() + 3));
        }
        y = bar.bottom() + 5;
    }
    if (!m_caption.isEmpty()) {
        QFont capFont = font();
        capFont.setPointSizeF(font().pointSizeF() * 0.86);
        const QFontMetrics cfm(capFont);
        p.setFont(capFont);
        p.setPen(Theme::mutedText());
        const QRectF capRect(r.left() + pad, y, r.width() - 2 * pad, r.bottom() - y - 4);
        p.drawText(capRect, Qt::AlignLeft | Qt::AlignVCenter, cfm.elidedText(m_caption, Qt::ElideRight, int(capRect.width())));
    }
}

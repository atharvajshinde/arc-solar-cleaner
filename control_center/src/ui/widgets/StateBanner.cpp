#include "StateBanner.h"

#include <QPainter>
#include <QPainterPath>
#include <QTextLayout>

#include "Theme.h"

StateBanner::StateBanner(QWidget *parent)
    : QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    setAccessibleName(tr("Robot state"));
    m_title = tr("Not connected");
    m_description = tr("Pick a robot or the simulator in the toolbar and press Connect.");
}

void StateBanner::setState(RobotState state, const QString &title, const QString &description)
{
    if (state == m_state && title == m_title && description == m_description) return;
    m_state = state;
    m_title = title;
    m_description = description;
    setAccessibleDescription(title + QStringLiteral(". ") + description);
    update();
}

void StateBanner::setElapsed(const QString &text)
{
    if (text == m_elapsed) return;
    m_elapsed = text;
    update();
}

void StateBanner::setChips(const QStringList &chips)
{
    if (chips == m_chips) return;
    m_chips = chips;
    update();
}

void StateBanner::setStale(bool stale, const QString &why)
{
    if (stale == m_stale && why == m_staleWhy) return;
    m_stale = stale;
    m_staleWhy = why;
    update();
}

QSize StateBanner::sizeHint() const
{
    const QFontMetrics fm(font());
    return {800, int(fm.height() * 3.6) + 26};
}

QSize StateBanner::minimumSizeHint() const
{
    return {400, sizeHint().height()};
}

void StateBanner::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const QColor accent = m_stale ? Theme::mutedText() : Theme::stateColor(m_state);

    QPainterPath shape;
    shape.addRoundedRect(r, 10, 10);
    p.fillPath(shape, Theme::mix(Theme::surface(), accent, Theme::isDark() ? 0.16 : 0.09));
    p.setPen(QPen(Theme::mix(Theme::frame(), accent, 0.45), 1));
    p.drawPath(shape);
    p.save();
    p.setClipPath(shape);
    p.fillRect(QRectF(r.left(), r.top(), 6, r.height()), accent);
    p.restore();

    const qreal left = r.left() + 24;
    const qreal right = r.right() - 18;

    // Elapsed time, top right.
    QFont small = font();
    const QFontMetrics sfm(small);
    qreal titleRight = right;
    if (!m_elapsed.isEmpty()) {
        p.setFont(small);
        p.setPen(Theme::mutedText());
        const int w = sfm.horizontalAdvance(m_elapsed);
        p.drawText(QRectF(right - w, r.top() + 14, w, sfm.height()), Qt::AlignRight | Qt::AlignVCenter, m_elapsed);
        titleRight = right - w - 16;
    }

    QFont titleFont = font();
    titleFont.setPointSizeF(font().pointSizeF() * 1.7);
    titleFont.setWeight(QFont::Bold);
    const QFontMetrics tfm(titleFont);
    p.setFont(titleFont);
    p.setPen(m_stale ? Theme::mutedText() : Theme::text());
    const QRectF titleRect(left, r.top() + 10, titleRight - left, tfm.height());
    p.drawText(titleRect, Qt::AlignLeft | Qt::AlignVCenter, tfm.elidedText(m_title, Qt::ElideRight, int(titleRect.width())));

    // Chips after the title.
    qreal cx = left + std::min<qreal>(tfm.horizontalAdvance(m_title), titleRect.width()) + 14;
    QFont chipFont = font();
    chipFont.setPointSizeF(font().pointSizeF() * 0.88);
    chipFont.setWeight(QFont::DemiBold);
    const QFontMetrics cfm(chipFont);
    p.setFont(chipFont);
    for (const QString &chip : m_chips) {
        const qreal w = cfm.horizontalAdvance(chip) + 16;
        if (cx + w > titleRight) break;
        const QRectF cr(cx, titleRect.center().y() - cfm.height() / 2.0 - 2, w, cfm.height() + 4);
        p.setPen(Qt::NoPen);
        p.setBrush(Theme::alpha(accent, Theme::isDark() ? 70 : 38));
        p.drawRoundedRect(cr, cr.height() / 2, cr.height() / 2);
        p.setPen(Theme::mix(accent, Theme::text(), 0.35));
        p.drawText(cr, Qt::AlignCenter, chip);
        cx += w + 6;
    }

    // Description, wrapped to two lines.
    QString desc = m_stale && !m_staleWhy.isEmpty() ? m_staleWhy + QStringLiteral(" ") + m_description : m_description;
    p.setFont(font());
    p.setPen(Theme::mutedText());
    const QRectF descRect(left, titleRect.bottom() + 4, right - left, r.bottom() - titleRect.bottom() - 10);
    p.drawText(descRect, Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap, desc);
}

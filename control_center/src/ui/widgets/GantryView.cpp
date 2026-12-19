#include "GantryView.h"

#include <QPainter>
#include <QPainterPath>
#include <QTimerEvent>

#include <cmath>

#include "Theme.h"

namespace {
constexpr double kSkewPxPerMm = 3.0;
constexpr double kSkewMaxPx = 18.0;

double niceStep(double range, int targetTicks)
{
    const double raw = range / std::max(1, targetTicks);
    const double mag = std::pow(10.0, std::floor(std::log10(std::max(raw, 1e-9))));
    for (double m : {1.0, 2.0, 2.5, 5.0, 10.0}) {
        if (raw <= m * mag) return m * mag;
    }
    return 10 * mag;
}
}  // namespace

GantryView::GantryView(QWidget *parent)
    : QWidget(parent)
{
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    setAccessibleName(tr("Carriage position on the rail"));
    m_clock.start();
}

QSize GantryView::sizeHint() const
{
    return {760, m_compact ? 170 : 196};
}

QSize GantryView::minimumSizeHint() const
{
    return {420, m_compact ? 150 : 176};
}

void GantryView::setCompact(bool compact)
{
    m_compact = compact;
    updateGeometry();
}

void GantryView::setSnapshot(const Snapshot &s)
{
    const bool jump = !m_s.connected && s.connected;
    m_s = s;
    if (jump || !s.connected) m_shown = s.fraction;
    setAccessibleDescription(s.known ? tr("%1 mm from home").arg(s.positionMm, 0, 'f', 0) : tr("Position unknown"));
    ensureAnimating();
    update();
}

void GantryView::ensureAnimating()
{
    const bool needed = std::fabs(m_s.fraction - m_shown) > 0.0005 || m_s.rollerOn;
    if (needed && !m_timer) {
        m_timer = startTimer(16, Qt::PreciseTimer);
        m_clock.restart();
    } else if (!needed && m_timer) {
        killTimer(m_timer);
        m_timer = 0;
    }
}

void GantryView::timerEvent(QTimerEvent *event)
{
    if (event->timerId() != m_timer) return;
    const double dt = std::clamp(m_clock.restart() / 1000.0, 0.0, 0.1);
    m_shown += (m_s.fraction - m_shown) * (1.0 - std::exp(-dt / 0.12));
    if (std::fabs(m_s.fraction - m_shown) < 0.0005) m_shown = m_s.fraction;
    if (m_s.rollerOn) m_rollerPhase = std::fmod(m_rollerPhase + dt * 40.0, 12.0);
    ensureAnimating();
    update();
}

void GantryView::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF r = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
    const bool dark = Theme::isDark();

    // Card
    p.setPen(QPen(Theme::frame(), 1));
    p.setBrush(Theme::surface());
    p.drawRoundedRect(r, 8, 8);

    QFont small = font();
    small.setPointSizeF(font().pointSizeF() * 0.86);
    const QFontMetrics sfm(small);
    QFont bold = font();
    bold.setWeight(QFont::DemiBold);
    const QFontMetrics bfm(bold);

    const double x0 = r.left() + 70;
    const double x1 = r.right() - 70;
    const double railTop = r.top() + 22 + sfm.height() + bfm.height();
    const double railBot = r.bottom() - 14 - 2 * sfm.height();
    const double span = x1 - x0;

    // Header
    p.setFont(small);
    p.setPen(Theme::mutedText());
    p.drawText(QRectF(r.left() + 14, r.top() + 8, 300, sfm.height()), Qt::AlignLeft | Qt::AlignVCenter,
               tr("RAIL · PLAN VIEW"));
    QString strokeText;
    if (m_s.strokeMm > 0) {
        strokeText = m_s.strokeMeasured ? tr("Stroke %1 mm, measured").arg(m_s.strokeMm, 0, 'f', 0)
                                        : tr("Stroke %1 mm, measured after the first full pass").arg(m_s.strokeMm, 0, 'f', 0);
    }
    p.drawText(QRectF(r.right() - 420, r.top() + 8, 406, sfm.height()), Qt::AlignRight | Qt::AlignVCenter, strokeText);

    // Panel glass with a cell grid, then dust where the roller has not been this run
    const QRectF glass(x0 - 4, railTop + 12, span + 8, railBot - railTop - 24);
    QLinearGradient g(glass.topLeft(), glass.bottomLeft());
    g.setColorAt(0, dark ? QColor(0x1d, 0x34, 0x4f) : QColor(0x2b, 0x4c, 0x72));
    g.setColorAt(1, dark ? QColor(0x15, 0x27, 0x3c) : QColor(0x1f, 0x3a, 0x5a));
    p.setPen(Qt::NoPen);
    p.setBrush(g);
    p.drawRoundedRect(glass, 3, 3);
    p.setPen(QPen(QColor(255, 255, 255, dark ? 22 : 30), 1));
    const int cols = std::max(6, int(span / 70));
    for (int i = 1; i < cols; ++i) {
        const double x = glass.left() + glass.width() * i / cols;
        p.drawLine(QPointF(x, glass.top() + 2), QPointF(x, glass.bottom() - 2));
    }
    for (int j = 1; j < 3; ++j) {
        const double y = glass.top() + glass.height() * j / 3;
        p.drawLine(QPointF(glass.left() + 2, y), QPointF(glass.right() - 2, y));
    }
    if (m_s.connected && !m_s.coverage.isEmpty()) {
        // Merge equal neighbours and snap to pixels so the bins don't show seams.
        const int bins = int(m_s.coverage.size());
        const QColor dust(0xc9, 0xa8, 0x6a);
        auto alphaFor = [](int passes) { return passes == 0 ? 70 : passes == 1 ? 22 : 0; };
        p.save();
        p.setRenderHint(QPainter::Antialiasing, false);
        int i = 0;
        while (i < bins) {
            const int a = alphaFor(m_s.coverage.at(i));
            int j = i + 1;
            while (j < bins && alphaFor(m_s.coverage.at(j)) == a) ++j;
            if (a > 0) {
                const int left = int(std::round(x0 + span * i / bins));
                const int right = int(std::round(x0 + span * j / bins));
                p.fillRect(QRect(left, int(glass.top()), right - left, int(glass.height())), Theme::alpha(dust, a));
            }
            i = j;
        }
        p.restore();
    }

    // Travel limit
    if (m_s.travelLimitFraction > 0 && m_s.travelLimitFraction < 1.12) {
        const double x = x0 + span * m_s.travelLimitFraction;
        p.setPen(QPen(Theme::tone(Theme::Tone::Danger), 1.5, Qt::DashLine));
        p.drawLine(QPointF(x, railTop + 6), QPointF(x, railBot - 6));
        p.setFont(small);
        p.setPen(Theme::tone(Theme::Tone::Danger));
        p.drawText(QRectF(x - 60, railBot - 6 - sfm.height(), 56, sfm.height()), Qt::AlignRight | Qt::AlignVCenter,
                   tr("limit"));
    }

    // Rails
    for (double y : {railTop, railBot}) {
        p.setPen(QPen(Theme::mix(Theme::frame(), Theme::text(), 0.25), 9, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(x0 - 36, y), QPointF(x1 + 36, y));
        p.setPen(QPen(Theme::mix(Theme::surface(), Theme::frame(), 0.3), 2, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(x0 - 32, y), QPointF(x1 + 32, y));
    }

    // End-stops (on the left rail, top of the picture)
    auto endStop = [&](double x, bool pressed, const QString &label, bool home) {
        const QRectF box(home ? x - 22 : x + 10, railTop - 12, 12, 24);
        if (pressed) {
            p.setPen(Qt::NoPen);
            p.setBrush(Theme::alpha(Theme::tone(Theme::Tone::Good), 70));
            p.drawRoundedRect(box.adjusted(-5, -5, 5, 5), 6, 6);
        }
        p.setPen(QPen(pressed ? Theme::tone(Theme::Tone::Good) : Theme::mutedText(), 1.5));
        p.setBrush(pressed ? Theme::tone(Theme::Tone::Good) : Theme::surface());
        p.drawRoundedRect(box, 3, 3);
        p.setFont(small);
        p.setPen(pressed ? Theme::tone(Theme::Tone::Good) : Theme::mutedText());
        const QRectF lr(home ? r.left() + 4 : x + 2, railBot + 10, home ? x - r.left() - 2 : r.right() - x - 6,
                        sfm.height() * 2);
        p.drawText(lr, (home ? Qt::AlignRight : Qt::AlignLeft) | Qt::AlignTop,
                   label + QLatin1Char('\n') + (pressed ? tr("pressed") : tr("open")));
    };
    endStop(x0, m_s.rearPressed, tr("HOME"), true);
    endStop(x1, m_s.frontPressed, tr("FRONT"), false);

    // Scale
    if (m_s.strokeMm > 0) {
        p.setFont(small);
        p.setPen(Theme::mutedText());
        const double step = niceStep(m_s.strokeMm, std::max(2, int(span / 110)));
        for (double mm = 0; mm <= m_s.strokeMm + 0.5; mm += step) {
            const double x = x0 + span * mm / m_s.strokeMm;
            p.drawLine(QPointF(x, railBot + 6), QPointF(x, railBot + 10));
            if (mm > 0 && x1 - x > 40)
                p.drawText(QRectF(x - 40, railBot + 10, 80, sfm.height()), Qt::AlignHCenter | Qt::AlignTop,
                           QStringLiteral("%1").arg(mm, 0, 'f', 0));
        }
    }

    if (!m_s.connected) {
        p.setFont(bold);
        p.setPen(Theme::alpha(QColor(Qt::white), 200));
        p.drawText(glass, Qt::AlignCenter, tr("No robot connected"));
        return;
    }

    // Carriage
    const double cx = x0 + span * std::clamp(m_shown, -0.02, 1.02);
    const double dx = std::clamp(m_s.skewMm * kSkewPxPerMm, -kSkewMaxPx, kSkewMaxPx) / 2.0;
    const bool neutral = m_s.state == RobotState::Idle || m_s.state == RobotState::Unknown;
    const QColor accent = neutral ? Theme::mix(Theme::text(), Theme::surface(), 0.2) : Theme::stateColor(m_s.state);
    p.setOpacity(m_s.known ? 1.0 : 0.5);

    const double drumOff = 13;
    const QPointF topEnd(cx + dx, railTop), botEnd(cx - dx, railBot);
    // Air knife: a soft jet on the trailing side of the drum.
    if (m_s.rollerOn && m_s.blowerPct > 0) {
        const double side = m_s.direction >= 0 ? -1 : 1;
        QPolygonF jet;
        jet << QPointF(topEnd.x() + side * 4, railTop + 14) << QPointF(topEnd.x() + side * 24, railTop + 14)
            << QPointF(botEnd.x() + side * 24, railBot - 14) << QPointF(botEnd.x() + side * 4, railBot - 14);
        QLinearGradient jg(QPointF(cx + side * 4, 0), QPointF(cx + side * 24, 0));
        jg.setColorAt(0, QColor(160, 220, 255, int(1.4 * m_s.blowerPct)));
        jg.setColorAt(1, QColor(160, 220, 255, 0));
        p.setPen(Qt::NoPen);
        p.setBrush(jg);
        p.drawPolygon(jet);
    }
    // Roller drum, ahead of the beam (toward the front end-stop)
    QPolygonF drum;
    drum << QPointF(topEnd.x() + drumOff - 5, railTop + 13) << QPointF(topEnd.x() + drumOff + 5, railTop + 13)
         << QPointF(botEnd.x() + drumOff + 5, railBot - 13) << QPointF(botEnd.x() + drumOff - 5, railBot - 13);
    p.setPen(QPen(Theme::mix(Theme::text(), Theme::surface(), 0.35), 1));
    p.setBrush(dark ? QColor(0x4a, 0x4f, 0x55) : QColor(0x5d, 0x63, 0x6a));
    p.drawPolygon(drum);
    if (m_s.rollerOn) {
        p.save();
        QPainterPath clip;
        clip.addPolygon(drum);
        p.setClipPath(clip);
        p.setPen(QPen(QColor(255, 255, 255, 90), 2));
        for (double y = railTop + 13 - 12 + m_rollerPhase; y < railBot; y += 12) {
            p.drawLine(QPointF(cx + drumOff - 8, y), QPointF(cx + drumOff + 8, y + 6));
        }
        p.restore();
    }
    // Crossbeam
    p.setPen(QPen(accent, 8, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(topEnd, botEnd);
    // Bogies on both rails
    for (const QPointF &c : {topEnd, botEnd}) {
        const QRectF bogie(c.x() - 16, c.y() - 12, 32, 24);
        p.setPen(QPen(accent, 2));
        p.setBrush(Theme::mix(Theme::surface(), accent, neutral ? 0.08 : 0.25));
        p.drawRoundedRect(bogie, 5, 5);
    }
    // Direction chevrons
    if (m_s.direction != 0 && Protocol::isLeg(m_s.state)) {
        const double dir = m_s.direction;
        const double my = (railTop + railBot) / 2;
        for (int i = 0; i < 3; ++i) {
            const double x = cx + dir * (32 + i * 11);
            p.setPen(QPen(Theme::alpha(QColor(Qt::white), 220 - i * 60), 2.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            p.setBrush(Qt::NoBrush);
            QPolygonF chev;
            chev << QPointF(x - dir * 5, my - 7) << QPointF(x + dir * 2, my) << QPointF(x - dir * 5, my + 7);
            p.drawPolyline(chev);
        }
    }
    p.setOpacity(1.0);

    // Position label above the left bogie
    p.setFont(bold);
    const QString pos = m_s.known ? tr("%1 mm").arg(m_s.positionMm, 0, 'f', 0) : tr("position unknown");
    QString sub;
    if (Protocol::isLeg(m_s.state) && m_s.speedMps > 0.001) sub = tr("%1 m/s").arg(m_s.speedMps, 0, 'f', 3);
    if (std::fabs(m_s.skewMm) >= 0.5) sub += (sub.isEmpty() ? QString() : QStringLiteral(" · ")) +
                                              tr("skew %1 mm").arg(m_s.skewMm, 0, 'f', 1);
    const double labelW = std::max(bfm.horizontalAdvance(pos), sfm.horizontalAdvance(sub)) + 12;
    double lx = std::clamp(topEnd.x() - labelW / 2, r.left() + 6, r.right() - labelW - 6);
    const double ly = railTop - 15 - bfm.height();
    p.setPen(m_s.known ? Theme::text() : Theme::mutedText());
    p.drawText(QRectF(lx, ly, labelW, bfm.height()), Qt::AlignCenter, pos);
    if (!sub.isEmpty()) {
        p.setFont(small);
        const double sy = (railTop + railBot) / 2 - sfm.height() / 2;
        const double sx = m_s.direction < 0 ? cx + 30 : cx - 30 - sfm.horizontalAdvance(sub);
        const double clamped = std::clamp(sx, x0 + 4, x1 - sfm.horizontalAdvance(sub) - 4);
        p.setPen(QColor(255, 255, 255, 200));
        p.drawText(QRectF(clamped, sy, sfm.horizontalAdvance(sub) + 2, sfm.height()), Qt::AlignLeft | Qt::AlignVCenter, sub);
    }
}

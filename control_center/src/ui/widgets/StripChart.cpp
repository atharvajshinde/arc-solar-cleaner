#include "StripChart.h"

#include <QDateTime>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QWheelEvent>

#include <cmath>
#include <limits>

namespace {

constexpr double kAxisW = 58;
constexpr double kRightPad = 10;
constexpr double kTopPad = 4;
constexpr double kLaneGap = 8;
constexpr qint64 kGapBreakMs = 1500;   // a longer gap in telemetry breaks the trace

QColor bandColor(RobotState s, bool darkUi)
{
    switch (s) {
    case RobotState::Advance: return darkUi ? QColor(0x3d, 0xae, 0xe9) : QColor(0x29, 0x80, 0xb9);
    case RobotState::Reversal: return darkUi ? QColor(0xb3, 0x7f, 0xe0) : QColor(0x8e, 0x44, 0xad);
    case RobotState::Return: return darkUi ? QColor(0x1a, 0xbc, 0x9c) : QColor(0x16, 0xa0, 0x85);
    case RobotState::Paused: return darkUi ? QColor(0xfd, 0xbc, 0x4b) : QColor(0xc9, 0x8b, 0x00);
    case RobotState::EStop: return darkUi ? QColor(0xf0, 0x55, 0x60) : QColor(0xda, 0x44, 0x53);
    case RobotState::Parking: return darkUi ? QColor(0xf6, 0x9b, 0x22) : QColor(0xd3, 0x6b, 0x00);
    case RobotState::Cooldown: return darkUi ? QColor(0xe6, 0x7e, 0x22) : QColor(0xc0, 0x5a, 0x00);
    default: return {};
    }
}

QColor toneColor(Theme::Tone t, bool darkUi)
{
    switch (t) {
    case Theme::Tone::Danger: return darkUi ? QColor(0xf0, 0x55, 0x60) : QColor(0xda, 0x44, 0x53);
    case Theme::Tone::Warning: return darkUi ? QColor(0xf6, 0x9b, 0x22) : QColor(0xd3, 0x6b, 0x00);
    case Theme::Tone::Good: return darkUi ? QColor(0x2e, 0xcc, 0x71) : QColor(0x1e, 0x9e, 0x52);
    case Theme::Tone::Info: return darkUi ? QColor(0x3d, 0xae, 0xe9) : QColor(0x29, 0x80, 0xb9);
    default: return darkUi ? QColor(0xaa, 0xaa, 0xaa) : QColor(0x77, 0x77, 0x77);
    }
}

double niceStep(double span, int ticks)
{
    const double raw = span / std::max(1, ticks);
    const double mag = std::pow(10.0, std::floor(std::log10(std::max(raw, 1e-12))));
    for (double m : {1.0, 2.0, 2.5, 5.0, 10.0}) {
        if (raw <= m * mag + 1e-12) return m * mag;
    }
    return 10 * mag;
}

qint64 niceTimeStep(qint64 spanMs, double widthPx)
{
    static const qint64 steps[] = {1000,   2000,   5000,    10000,   15000,   30000,    60000,    120000,
                                   300000, 600000, 900000, 1800000, 3600000, 7200000, 21600000};
    const int maxTicks = std::max(2, int(widthPx / 90));
    for (qint64 s : steps) {
        if (spanMs / s <= maxTicks) return s;
    }
    return 21600000;
}

QString fmtValue(double v, int decimals)
{
    if (!std::isfinite(v)) return QStringLiteral("–");
    return QString::number(v, 'f', decimals);
}

}  // namespace

StripChart::Colors StripChart::Colors::fromTheme()
{
    Colors c;
    c.text = Theme::text();
    c.muted = Theme::mutedText();
    c.frame = Theme::frame();
    c.plot = Theme::sunken();
    c.background = Theme::surface();
    c.darkUi = Theme::isDark();
    return c;
}

StripChart::Colors StripChart::Colors::paper()
{
    Colors c;
    c.text = QColor(0x23, 0x26, 0x29);
    c.muted = QColor(0x6e, 0x75, 0x7c);
    c.frame = QColor(0xd0, 0xd4, 0xd8);
    c.plot = QColor(0xfa, 0xfb, 0xfc);
    c.background = Qt::white;
    c.darkUi = false;
    return c;
}

StripChart::StripChart(QWidget *parent)
    : QWidget(parent)
{
    setMouseTracking(true);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    m_emptyText = tr("No telemetry yet");
    setAccessibleName(tr("Telemetry chart"));
}

QSize StripChart::sizeHint() const
{
    return {800, 420};
}

QSize StripChart::minimumSizeHint() const
{
    return {360, 160};
}

void StripChart::setHistory(const TelemetryHistory *history)
{
    if (m_history) disconnect(m_history, nullptr, this, nullptr);
    m_history = history;
    if (history) {
        connect(history, &TelemetryHistory::appended, this, [this]() {
            if (m_live || m_hoverT >= 0) update();
        });
        connect(history, &TelemetryHistory::cleared, this, [this]() {
            m_live = true;
            update();
        });
    }
    update();
}

void StripChart::setLanes(const QList<ChartLane> &lanes)
{
    m_lanes = lanes;
    update();
}

void StripChart::setLaneVisible(int lane, bool visible)
{
    if (lane < 0 || lane >= m_lanes.size()) return;
    m_lanes[lane].visible = visible;
    update();
}

void StripChart::setWindowMs(qint64 ms)
{
    ms = ms <= 0 ? 0 : std::clamp<qint64>(ms, 5000, 24LL * 3600 * 1000);
    if (ms == m_windowMs) return;
    m_windowMs = ms;
    Q_EMIT windowChanged(ms);
    update();
}

void StripChart::setLive(bool live)
{
    if (live == m_live) return;
    m_live = live;
    if (!live && m_history) m_endT = timeRange().second;
    Q_EMIT liveChanged(live);
    update();
}

void StripChart::setShowStateBands(bool on)
{
    m_bands = on;
    update();
}

std::pair<qint64, qint64> StripChart::timeRange() const
{
    if (!m_history || m_history->isEmpty()) {
        const qint64 now = QDateTime::currentMSecsSinceEpoch();
        return {now - (m_windowMs > 0 ? m_windowMs : 60000), now};
    }
    if (m_windowMs == 0) {
        const qint64 a = m_history->firstTime(), b = m_history->lastTime();
        return {a, std::max(b, a + 5000)};
    }
    if (m_live && m_history->lastTime() - m_history->firstTime() < m_windowMs) {
        // Not a full window of data yet: grow from the left edge instead of hugging the right.
        return {m_history->firstTime(), m_history->firstTime() + m_windowMs};
    }
    const qint64 end = m_live ? m_history->lastTime() : m_endT;
    return {end - m_windowMs, end};
}

double StripChart::msPerPixel() const
{
    const auto [t0, t1] = timeRange();
    const double w = std::max(10.0, width() - kAxisW - kRightPad);
    return double(t1 - t0) / w;
}

void StripChart::paintEvent(QPaintEvent *)
{
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    RenderOptions o;
    const auto [t0, t1] = timeRange();
    o.t0 = t0;
    o.t1 = t1;
    o.hoverT = m_hoverT;
    o.stateBands = m_bands;
    o.stateLegend = m_legend;
    o.colors = Colors::fromTheme();
    p.fillRect(rect(), o.colors.background);
    if (!m_emptyHistory) m_emptyHistory = new TelemetryHistory(const_cast<StripChart *>(this), 100);
    render(p, QRectF(rect()), m_history ? *m_history : *m_emptyHistory, m_lanes, o, font(), m_emptyText);
    if (!m_live && m_windowMs > 0) {
        QFont f = font();
        f.setPointSizeF(f.pointSizeF() * 0.86);
        p.setFont(f);
        const QString hint = tr("Paused · double-click for live");
        const QFontMetrics fm(f);
        const QRectF box(width() - kRightPad - fm.horizontalAdvance(hint) - 16, kTopPad + 2, fm.horizontalAdvance(hint) + 12,
                         fm.height() + 4);
        p.setPen(Qt::NoPen);
        p.setBrush(Theme::alpha(Theme::tone(Theme::Tone::Warning), 50));
        p.drawRoundedRect(box, 4, 4);
        p.setPen(Theme::text());
        p.drawText(box, Qt::AlignCenter, hint);
    }
}

void StripChart::render(QPainter &p, const QRectF &area, const TelemetryHistory &h, const QList<ChartLane> &lanes,
                        const RenderOptions &o, const QFont &font, const QString &emptyText)
{
    const Colors &c = o.colors;
    QFont small = font;
    small.setPointSizeF(font.pointSizeF() * 0.84);
    const QFontMetrics sfm(small);
    QFont titleFont = font;
    titleFont.setPointSizeF(font.pointSizeF() * 0.9);
    titleFont.setWeight(QFont::DemiBold);
    const QFontMetrics tfm(titleFont);

    if (h.isEmpty()) {
        p.setFont(font);
        p.setPen(c.muted);
        p.drawText(area, Qt::AlignCenter, emptyText);
        return;
    }

    QList<int> visible;
    double totalWeight = 0;
    for (int i = 0; i < lanes.size(); ++i) {
        if (lanes[i].visible) {
            visible << i;
            totalWeight += lanes[i].weight;
        }
    }
    const double legendH = o.stateLegend ? sfm.height() + 6 : 0;
    const double axisH = sfm.height() + 8;
    const QRectF plotArea(area.left() + kAxisW, area.top() + kTopPad, area.width() - kAxisW - kRightPad,
                          area.height() - kTopPad - axisH - legendH);
    if (plotArea.width() < 20 || plotArea.height() < 20) return;
    const qint64 t0 = o.t0, t1 = std::max(o.t1, o.t0 + 1);
    auto xOf = [&](qint64 t) { return plotArea.left() + plotArea.width() * double(t - t0) / double(t1 - t0); };

    const int i0 = std::max(0, h.lowerBound(t0) - 1);
    const int i1 = std::min(h.size(), h.lowerBound(t1) + 1);
    const int hoverIdx = o.hoverT >= 0 ? h.nearest(o.hoverT) : -1;
    const QList<StateSpan> spans = o.stateBands ? h.spans(t0, t1) : QList<StateSpan>();

    double y = plotArea.top();
    const double laneSpace = plotArea.height() - kLaneGap * std::max(0, int(visible.size()) - 1);
    for (int li : visible) {
        const ChartLane &lane = lanes[li];
        const double laneH = laneSpace * lane.weight / std::max(0.001, totalWeight);
        const QRectF pr(plotArea.left(), y, plotArea.width(), laneH);
        y += laneH + kLaneGap;

        p.setPen(Qt::NoPen);
        p.setBrush(c.plot);
        p.drawRect(pr);
        p.save();
        p.setClipRect(pr);
        for (const StateSpan &s : spans) {
            const QColor bc = bandColor(s.state, c.darkUi);
            if (!bc.isValid()) continue;
            const double a = std::max(pr.left(), xOf(s.start)), b = std::min(pr.right(), xOf(s.end));
            if (b > a) p.fillRect(QRectF(a, pr.top(), b - a, pr.height()), Theme::alpha(bc, c.darkUi ? 34 : 26));
        }
        p.restore();

        // Y range from the visible data.
        double lo = std::numeric_limits<double>::infinity(), hi = -lo;
        for (int i = i0; i < i1; ++i) {
            const HistorySample &s = h.at(i);
            for (const ChartSeries &sr : lane.series) {
                const double v = sr.value(s);
                if (!std::isfinite(v)) continue;
                lo = std::min(lo, v);
                hi = std::max(hi, v);
            }
        }
        if (lane.thresholdsInRange) {
            for (const ChartThreshold &t : lane.thresholds) {
                lo = std::min(lo, t.value);
                hi = std::max(hi, t.value);
            }
        }
        if (!std::isfinite(lo)) {
            lo = 0;
            hi = lane.minSpan;
        }
        if (lane.fixedMin) lo = *lane.fixedMin;
        if (lane.fixedMax) hi = *lane.fixedMax;
        if (hi - lo < lane.minSpan) {
            const double mid = (hi + lo) / 2;
            lo = mid - lane.minSpan / 2;
            hi = mid + lane.minSpan / 2;
            if (lane.fixedMin && lo < *lane.fixedMin) {
                hi += *lane.fixedMin - lo;
                lo = *lane.fixedMin;
            }
        }
        const double pad = (hi - lo) * 0.08;
        if (!lane.fixedMin) lo -= pad;
        if (!lane.fixedMax) hi += pad;
        const QRectF dataRect = pr.adjusted(0, tfm.height() + 6, 0, -3);  // keep traces clear of the title row
        auto yOf = [&](double v) { return dataRect.bottom() - dataRect.height() * (v - lo) / (hi - lo); };

        // Grid and labels
        const double step = niceStep(hi - lo, std::max(2, int(dataRect.height() / 30)));
        p.setFont(small);
        const int labelDecimals = step < 0.1 ? 2 : step < 1 ? 1 : 0;
        for (double v = std::ceil(lo / step) * step; v <= hi + 1e-9; v += step) {
            const double gy = yOf(v);
            if (gy < dataRect.top() - 1 || gy > pr.bottom() - 2) continue;
            p.setPen(QPen(Theme::alpha(c.frame, 160), 1, Qt::DotLine));
            p.drawLine(QPointF(pr.left(), gy), QPointF(pr.right(), gy));
            p.setPen(c.muted);
            p.drawText(QRectF(area.left(), gy - sfm.height() / 2.0, kAxisW - 6, sfm.height()), Qt::AlignRight | Qt::AlignVCenter,
                       QString::number(v, 'f', labelDecimals));
        }
        p.save();
        p.setClipRect(pr);
        double lastLabelY = -1e9;
        QList<ChartThreshold> sorted = lane.thresholds;
        std::sort(sorted.begin(), sorted.end(), [](const ChartThreshold &a, const ChartThreshold &b) { return a.value > b.value; });
        for (const ChartThreshold &t : sorted) {
            const double ty = yOf(t.value);
            if (ty < pr.top() || ty > pr.bottom()) continue;
            const QColor tc = toneColor(t.tone, c.darkUi);
            p.setPen(QPen(tc, 1.2, Qt::DashLine));
            p.drawLine(QPointF(pr.left(), ty), QPointF(pr.right(), ty));
            // Label above the line, or below it near the top; skip it if it would sit on the previous one.
            double ly = ty - sfm.height() - 1;
            if (ly < dataRect.top() - 2 || ly < lastLabelY + sfm.height()) ly = ty + 1;  // below the line instead
            if (ly < lastLabelY + sfm.height() || ly + sfm.height() > pr.bottom()) continue;
            lastLabelY = ly;
            p.setPen(tc);
            const int tw = sfm.horizontalAdvance(t.label);
            p.drawText(QRectF(pr.right() - tw - 6, ly, tw + 4, sfm.height()), Qt::AlignRight | Qt::AlignVCenter, t.label);
        }
        p.restore();

        // Traces, decimated to min/max per pixel column when dense.
        p.save();
        p.setClipRect(pr.adjusted(-1, -1, 1, 1));
        const bool dense = (i1 - i0) > pr.width() * 2;
        for (const ChartSeries &sr : lane.series) {
            QPen pen(sr.color, 1.7);
            if (sr.dashed) pen.setStyle(Qt::DashLine);
            pen.setJoinStyle(Qt::RoundJoin);
            p.setPen(pen);
            p.setBrush(Qt::NoBrush);
            QPolygonF run;
            qint64 lastT = 0;
            auto flush = [&]() {
                if (run.size() >= 2) p.drawPolyline(run);
                else if (run.size() == 1) p.drawPoint(run.front());
                run.clear();
            };
            if (!dense) {
                for (int i = i0; i < i1; ++i) {
                    const HistorySample &s = h.at(i);
                    const double v = sr.value(s);
                    if (!std::isfinite(v) || (lastT && s.t - lastT > kGapBreakMs)) flush();
                    lastT = s.t;
                    if (std::isfinite(v)) run << QPointF(xOf(s.t), yOf(v));
                }
            } else {
                int col = -1;
                double cmin = 0, cmax = 0, cfirst = 0, clast = 0;
                bool have = false;
                auto emitCol = [&]() {
                    if (!have) return;
                    const double x = pr.left() + col + 0.5;
                    run << QPointF(x, yOf(cfirst));
                    if (cmin != cmax) run << QPointF(x, yOf(cmin)) << QPointF(x, yOf(cmax));
                    run << QPointF(x, yOf(clast));
                    have = false;
                };
                for (int i = i0; i < i1; ++i) {
                    const HistorySample &s = h.at(i);
                    const double v = sr.value(s);
                    if (lastT && s.t - lastT > kGapBreakMs) {
                        emitCol();
                        flush();
                    }
                    lastT = s.t;
                    if (!std::isfinite(v)) {
                        emitCol();
                        flush();
                        continue;
                    }
                    const int c2 = int(xOf(s.t) - pr.left());
                    if (c2 != col) {
                        emitCol();
                        col = c2;
                        cmin = cmax = cfirst = clast = v;
                        have = true;
                    } else {
                        cmin = std::min(cmin, v);
                        cmax = std::max(cmax, v);
                        clast = v;
                    }
                }
                emitCol();
            }
            flush();
        }
        p.restore();

        p.setPen(QPen(c.frame, 1));
        p.setBrush(Qt::NoBrush);
        p.drawRect(pr);

        // Title and readouts (hovered sample, else the latest one)
        p.setFont(titleFont);
        p.setPen(c.text);
        const QString title = lane.unit.isEmpty() ? lane.title : QStringLiteral("%1 (%2)").arg(lane.title, lane.unit);
        const int titleW = tfm.horizontalAdvance(title);
        p.drawText(QRectF(pr.left() + 8, pr.top() + 3, titleW + 2, tfm.height()), Qt::AlignLeft | Qt::AlignVCenter, title);
        // Value at the hovered sample, else the newest one in view, right after the title.
        const int ri = hoverIdx >= 0 ? hoverIdx : (i1 > i0 ? i1 - 1 : -1);
        if (ri >= 0 && ri < h.size()) {
            double rx = pr.left() + 8 + titleW + 14;
            for (const ChartSeries &sr : lane.series) {
                const QString val = fmtValue(sr.value(h.at(ri)), lane.decimals);
                const QString txt = lane.series.size() > 1 ? QStringLiteral("%1 %2").arg(sr.name, val) : val;
                const int tw = tfm.horizontalAdvance(txt);
                p.setPen(sr.color);
                p.drawText(QRectF(rx, pr.top() + 3, tw + 2, tfm.height()), Qt::AlignLeft | Qt::AlignVCenter, txt);
                rx += tw + 14;
            }
        }
    }

    // Time axis
    p.setFont(small);
    const qint64 tStep = niceTimeStep(t1 - t0, plotArea.width());
    const qint64 offset = QDateTime::fromMSecsSinceEpoch(t0).offsetFromUtc() * 1000LL;
    const QString fmt = tStep >= 60000 ? QStringLiteral("HH:mm") : QStringLiteral("HH:mm:ss");
    const double axisY = plotArea.bottom() + 2;
    for (qint64 t = ((t0 + offset) / tStep + 1) * tStep - offset; t < t1; t += tStep) {
        const double x = xOf(t);
        p.setPen(QPen(c.frame, 1));
        p.drawLine(QPointF(x, axisY), QPointF(x, axisY + 4));
        p.setPen(c.muted);
        p.drawText(QRectF(x - 40, axisY + 4, 80, sfm.height()), Qt::AlignHCenter | Qt::AlignTop,
                   QDateTime::fromMSecsSinceEpoch(t).toString(fmt));
    }

    // Hover line
    if (hoverIdx >= 0 && hoverIdx < h.size()) {
        const double hx = xOf(h.at(hoverIdx).t);
        if (hx >= plotArea.left() && hx <= plotArea.right()) {
            p.setPen(QPen(Theme::alpha(c.text, 140), 1));
            p.drawLine(QPointF(hx, plotArea.top()), QPointF(hx, plotArea.bottom()));
            const QString when = QDateTime::fromMSecsSinceEpoch(h.at(hoverIdx).t).toString(QStringLiteral("HH:mm:ss.z"))
                                 + QStringLiteral("  ") + Protocol::stateTitle(h.at(hoverIdx).state);
            const int tw = sfm.horizontalAdvance(when) + 10;
            const double bx = std::clamp(hx - tw / 2.0, plotArea.left(), plotArea.right() - tw);
            const QRectF box(bx, axisY + 2, tw, sfm.height() + 2);
            p.setPen(Qt::NoPen);
            p.setBrush(c.text);
            p.drawRoundedRect(box, 3, 3);
            p.setPen(c.background);
            p.drawText(box, Qt::AlignCenter, when);
        }
    }

    // State legend
    if (o.stateLegend) {
        double lx = plotArea.left();
        const double ly = area.bottom() - legendH + 3;
        for (RobotState s : {RobotState::Advance, RobotState::Reversal, RobotState::Return, RobotState::Paused,
                             RobotState::Parking, RobotState::Cooldown, RobotState::EStop}) {
            const QString name = Protocol::stateTitle(s);
            p.setPen(Qt::NoPen);
            p.setBrush(Theme::alpha(bandColor(s, c.darkUi), 120));
            p.drawRoundedRect(QRectF(lx, ly + 2, 10, sfm.height() - 4), 2, 2);
            p.setPen(c.muted);
            const int tw = sfm.horizontalAdvance(name);
            p.drawText(QRectF(lx + 14, ly, tw + 2, sfm.height()), Qt::AlignLeft | Qt::AlignVCenter, name);
            lx += tw + 30;
            if (lx > area.right() - 60) break;
        }
    }

}

QImage StripChart::renderImage(const QSize &size, qreal dpr, const TelemetryHistory &history,
                               const QList<ChartLane> &lanes, qint64 t0, qint64 t1, const QFont &font)
{
    QImage img(size * dpr, QImage::Format_ARGB32_Premultiplied);
    img.setDevicePixelRatio(dpr);
    img.fill(Qt::white);
    QPainter p(&img);
    p.setRenderHint(QPainter::Antialiasing);
    RenderOptions o;
    o.t0 = t0;
    o.t1 = t1;
    o.colors = Colors::paper();
    render(p, QRectF(QPointF(0, 0), QSizeF(size)), history, lanes, o, font);
    return img;
}

void StripChart::mouseMoveEvent(QMouseEvent *e)
{
    if (!m_interactive) return;
    const auto [t0, t1] = timeRange();
    if (m_dragging && m_windowMs > 0) {
        const double dx = e->position().x() - m_dragStart.x();
        m_endT = m_dragEndT - qint64(dx * msPerPixel());
        if (m_history && !m_history->isEmpty()) {
            m_endT = std::clamp(m_endT, m_history->firstTime() + m_windowMs / 4, m_history->lastTime());
        }
        update();
        return;
    }
    const double x = e->position().x();
    if (x < kAxisW || x > width() - kRightPad) {
        m_hoverT = -1;
    } else {
        m_hoverT = t0 + qint64((x - kAxisW) * msPerPixel());
    }
    update();
    (void)t1;
}

void StripChart::mousePressEvent(QMouseEvent *e)
{
    if (!m_interactive || e->button() != Qt::LeftButton || m_windowMs == 0) return;
    m_dragging = true;
    m_dragStart = e->position();
    if (m_live) {
        m_endT = timeRange().second;
        m_live = false;
        Q_EMIT liveChanged(false);
    }
    m_dragEndT = m_endT;
    setCursor(Qt::ClosedHandCursor);
}

void StripChart::mouseReleaseEvent(QMouseEvent *)
{
    m_dragging = false;
    unsetCursor();
}

void StripChart::mouseDoubleClickEvent(QMouseEvent *)
{
    if (!m_interactive) return;
    setLive(true);
}

void StripChart::wheelEvent(QWheelEvent *e)
{
    if (!m_interactive) return;
    const int delta = e->angleDelta().y();
    if (delta == 0) return;
    const qint64 base = m_windowMs > 0 ? m_windowMs
                                       : (m_history && !m_history->isEmpty() ? m_history->lastTime() - m_history->firstTime()
                                                                              : 60000);
    setWindowMs(qint64(base * (delta > 0 ? 0.8 : 1.25)));
    e->accept();
}

void StripChart::leaveEvent(QEvent *)
{
    m_hoverT = -1;
    update();
}

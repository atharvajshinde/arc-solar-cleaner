#pragma once

#include <QColor>
#include <QImage>
#include <QList>
#include <QWidget>

#include <functional>
#include <optional>

#include "TelemetryHistory.h"
#include "Theme.h"

struct ChartSeries {
    QString name;
    QColor color;
    std::function<double(const HistorySample &)> value;  // NaN = no value at this sample
    bool dashed = false;
};

struct ChartThreshold {
    double value = 0;
    QString label;
    Theme::Tone tone = Theme::Tone::Warning;
};

struct ChartLane {
    QString title;
    QString unit;
    int decimals = 1;
    QList<ChartSeries> series;
    QList<ChartThreshold> thresholds;
    bool thresholdsInRange = false;   // stretch the axis so the limits are always visible
    std::optional<double> fixedMin;
    std::optional<double> fixedMax;
    double minSpan = 1.0;
    bool visible = true;
    double weight = 1.0;
};

// Stacked strip charts on one time axis, with the robot's state shaded behind
// the traces. Scroll to zoom, drag to look back, double-click to return to live.
// The same painter renders the charts in PDF reports.
class StripChart : public QWidget
{
    Q_OBJECT
public:
    struct Colors {
        QColor text, muted, frame, plot, background;
        bool darkUi = false;
        static Colors fromTheme();
        static Colors paper();
    };
    struct RenderOptions {
        qint64 t0 = 0;
        qint64 t1 = 0;
        qint64 hoverT = -1;
        bool stateBands = true;
        bool stateLegend = true;
        Colors colors;
    };

    explicit StripChart(QWidget *parent = nullptr);

    void setHistory(const TelemetryHistory *history);
    void setLanes(const QList<ChartLane> &lanes);
    const QList<ChartLane> &lanes() const { return m_lanes; }
    void setLaneVisible(int lane, bool visible);

    void setWindowMs(qint64 ms);   // 0 = everything recorded
    qint64 windowMs() const { return m_windowMs; }
    void setLive(bool live);
    bool isLive() const { return m_live; }
    void setShowStateBands(bool on);
    void setShowLegend(bool on) { m_legend = on; update(); }
    void setEmptyText(const QString &text) { m_emptyText = text; }
    void setInteractive(bool on) { m_interactive = on; }

    // Time span on screen.
    std::pair<qint64, qint64> timeRange() const;

    static void render(QPainter &p, const QRectF &area, const TelemetryHistory &history, const QList<ChartLane> &lanes,
                       const RenderOptions &options, const QFont &font, const QString &emptyText = QString());
    static QImage renderImage(const QSize &size, qreal dpr, const TelemetryHistory &history,
                              const QList<ChartLane> &lanes, qint64 t0, qint64 t1, const QFont &font);

    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

Q_SIGNALS:
    void liveChanged(bool live);
    void windowChanged(qint64 ms);

protected:
    void paintEvent(QPaintEvent *event) override;
    void mouseMoveEvent(QMouseEvent *event) override;
    void mousePressEvent(QMouseEvent *event) override;
    void mouseReleaseEvent(QMouseEvent *event) override;
    void mouseDoubleClickEvent(QMouseEvent *event) override;
    void wheelEvent(QWheelEvent *event) override;
    void leaveEvent(QEvent *event) override;

private:
    double msPerPixel() const;

    const TelemetryHistory *m_history = nullptr;
    QList<ChartLane> m_lanes;
    qint64 m_windowMs = 60000;
    bool m_live = true;
    qint64 m_endT = 0;      // right edge while not live
    qint64 m_hoverT = -1;
    bool m_dragging = false;
    QPointF m_dragStart;
    qint64 m_dragEndT = 0;
    bool m_bands = true;
    bool m_legend = true;
    bool m_interactive = true;
    QString m_emptyText;
    TelemetryHistory *m_emptyHistory = nullptr;
};

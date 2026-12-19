#pragma once

#include <QElapsedTimer>
#include <QVector>
#include <QWidget>

#include "Protocol.h"

// Plan view of the rig: both rails, the panel between them, the end-stops and
// the carriage (bogies, crossbeam, roller, air knife), drawn where the encoders
// say it is. Skew is exaggerated so a few millimetres show. The panel darkens
// where the roller has passed during this run.
class GantryView : public QWidget
{
    Q_OBJECT
public:
    struct Snapshot {
        bool connected = false;
        bool known = false;          // position referenced to the home end-stop
        double fraction = 0;         // 0 at home, 1 at the far end-stop
        double positionMm = 0;       // display mm
        double strokeMm = 0;         // display mm
        bool strokeMeasured = false;
        RobotState state = RobotState::Unknown;
        bool frontPressed = false;
        bool rearPressed = false;
        double skewMm = 0;           // display mm, left minus right
        bool rollerOn = false;
        int blowerPct = 0;
        int direction = 0;
        double speedMps = 0;
        QVector<quint8> coverage;
        double travelLimitFraction = -1;  // TRAVEL_MAX as a fraction of the stroke, < 0 = off
    };

    explicit GantryView(QWidget *parent = nullptr);

    void setSnapshot(const Snapshot &s);
    void setCompact(bool compact);

    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

protected:
    void paintEvent(QPaintEvent *event) override;
    void timerEvent(QTimerEvent *event) override;

private:
    void ensureAnimating();

    Snapshot m_s;
    double m_shown = 0;      // eased carriage fraction
    double m_rollerPhase = 0;
    int m_timer = 0;
    bool m_compact = false;
    QElapsedTimer m_clock;
};

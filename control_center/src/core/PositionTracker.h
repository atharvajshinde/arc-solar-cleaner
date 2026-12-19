#pragma once

#include "Protocol.h"

// Where the carriage is on the rail, from the firmware's per-leg encoder distance.
//
// The firmware restarts pass_mm at zero whenever a leg starts (START, a resume
// from PAUSE, the turn at the far end, and a switch from RETURN_SWEEP to
// PARKING). Between legs it keeps counting, so a carriage pushed by hand while
// coasting still moves on the map. Each leg is stitched onto the position held
// when it began. The rear end-stop is the home datum (0 mm); until it has been
// seen the position is relative and flagged as not known.
//
// All distances are in firmware millimetres (what the encoders report). The
// model applies the per-robot calibration factor for display.
class PositionTracker
{
public:
    struct Update {
        bool strokeLearned = false;
        double strokeMm = 0;
    };

    void reset(double configuredStrokeMm);
    Update update(const Telemetry &t);

    double positionMm() const { return m_pos; }
    bool known() const { return m_known; }
    double strokeMm() const { return m_stroke; }
    bool strokeMeasured() const { return m_learned; }
    void setStrokeMm(double mm, bool measured);
    // +1 toward the front end-stop, -1 toward home, 0 not driving.
    int direction() const { return m_direction; }
    double fraction() const;  // 0 at home, 1 at the far end-stop

private:
    static bool entersLeg(RobotState s);

    RobotState m_prev = RobotState::Unknown;
    double m_pos = 0;
    double m_base = 0;
    double m_stroke = 450;
    bool m_known = false;
    bool m_learned = false;
    bool m_returnFromFarEnd = false;  // the current RETURN leg began at the far end
    bool m_rearWasPressed = false;
    int m_direction = 0;
};

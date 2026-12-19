#include "PositionTracker.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr double kMinStrokeMm = 50.0;  // shorter "passes" are bumps, not the rail
}

void PositionTracker::reset(double configuredStrokeMm)
{
    *this = PositionTracker();
    m_stroke = std::max(kMinStrokeMm, configuredStrokeMm);
}

void PositionTracker::setStrokeMm(double mm, bool measured)
{
    m_stroke = std::max(kMinStrokeMm, mm);
    m_learned = measured;
}

bool PositionTracker::entersLeg(RobotState s)
{
    return s == RobotState::Advance || s == RobotState::Return || s == RobotState::Parking;
}

double PositionTracker::fraction() const
{
    return m_stroke > 0 ? std::clamp(m_pos / m_stroke, 0.0, 1.0) : 0.0;
}

PositionTracker::Update PositionTracker::update(const Telemetry &t)
{
    Update out;
    const RobotState now = t.state;
    const RobotState prev = m_prev;

    if (now != prev) {
        if (entersLeg(now) && prev != RobotState::Unknown) {
            // pass_mm restarted at zero for this leg: keep the position it started from.
            m_base = m_pos;
        }
        // A missed frame can skip the short EDGE_REVERSAL state: Advance -> Return is a turn at the far end too.
        if (now == RobotState::Return)
            m_returnFromFarEnd = prev == RobotState::Reversal || (prev == RobotState::Advance && t.warn == 0);
        if (now != RobotState::Return && now != RobotState::Idle && now != RobotState::Cooldown) {
            if (now != RobotState::Paused) m_returnFromFarEnd = false;
        }
    }
    if (prev == RobotState::Unknown) m_base = -t.passMm;  // first frame: relative until home is seen

    m_pos = m_base + t.passMm;

    if (now != prev && now == RobotState::Reversal && prev == RobotState::Advance && t.warn == 0 && m_known &&
        m_pos > kMinStrokeMm) {
        // Turned at the far end (end-stop or edge bumper), not for a park request.
        m_stroke = m_pos;
        m_learned = true;
        out.strokeLearned = true;
        out.strokeMm = m_stroke;
    }

    const bool rear = t.rearLimit();
    if (rear) {
        if (!m_rearWasPressed && m_returnFromFarEnd && (prev == RobotState::Return || now == RobotState::Return ||
                                                         now == RobotState::Idle || now == RobotState::Cooldown)) {
            // A full return leg from the far end: its length is the stroke too.
            const double leg = std::fabs(t.passMm);
            if (leg > kMinStrokeMm && !out.strokeLearned) {
                m_stroke = leg;
                m_learned = true;
                out.strokeLearned = true;
                out.strokeMm = leg;
            }
            m_returnFromFarEnd = false;
        }
        m_base = -t.passMm;  // home datum
        m_pos = 0;
        m_known = true;
    }
    m_rearWasPressed = rear;

    switch (now) {
    case RobotState::Advance: m_direction = +1; break;
    case RobotState::Return:
    case RobotState::Parking: m_direction = -1; break;
    default: m_direction = 0; break;
    }
    m_prev = now;
    return out;
}

#include "SimBattery.h"

#include "arc_config.h"

#include <algorithm>
#include <array>

namespace {
struct Point {
    double soc;
    double v;
};
// Same 18650 NMC rest curve as BatteryEstimator, as (state of charge, cell volts).
constexpr std::array<Point, 21> kCurve = {{
    {0.00, 3.00}, {0.02, 3.30}, {0.05, 3.50}, {0.08, 3.60}, {0.11, 3.65}, {0.15, 3.69}, {0.19, 3.71},
    {0.24, 3.73}, {0.29, 3.75}, {0.34, 3.77}, {0.39, 3.79}, {0.44, 3.81}, {0.50, 3.84}, {0.56, 3.87},
    {0.63, 3.91}, {0.69, 3.95}, {0.75, 3.99}, {0.81, 4.03}, {0.88, 4.08}, {0.94, 4.13}, {1.00, 4.20},
}};
}  // namespace

double SimBattery::cellVoltage(double soc)
{
    soc = std::clamp(soc, 0.0, 1.0);
    for (size_t i = 1; i < kCurve.size(); ++i) {
        if (soc <= kCurve[i].soc) {
            const Point a = kCurve[i - 1], b = kCurve[i];
            return a.v + (b.v - a.v) * (soc - a.soc) / (b.soc - a.soc);
        }
    }
    return kCurve.back().v;
}

void SimBattery::setSoc(double soc)
{
    m_soc = std::clamp(soc, 0.0, 1.0);
}

double SimBattery::restVoltage() const
{
    return arc::cfg::BATT_CELLS * cellVoltage(m_soc);
}

void SimBattery::drain(double currentMa, double dtS)
{
    if (currentMa <= 0 || dtS <= 0) return;
    m_soc = std::max(0.0, m_soc - currentMa * dtS / 3600.0 / m_capacityMah);
}

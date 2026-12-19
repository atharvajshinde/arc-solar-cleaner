#include "BatteryEstimator.h"

#include "Protocol.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace {

struct CurvePoint {
    double v;
    double soc;
};

// Rest voltage per cell vs state of charge, 18650 NMC at room temperature.
constexpr std::array<CurvePoint, 21> kCurve = {{
    {3.00, 0},  {3.30, 2},  {3.50, 5},  {3.60, 8},  {3.65, 11}, {3.69, 15}, {3.71, 19},
    {3.73, 24}, {3.75, 29}, {3.77, 34}, {3.79, 39}, {3.81, 44}, {3.84, 50}, {3.87, 56},
    {3.91, 63}, {3.95, 69}, {3.99, 75}, {4.03, 81}, {4.08, 88}, {4.13, 94}, {4.20, 100},
}};

constexpr double kSocTauS = 20.0;
constexpr double kPowerTauS = 60.0;

}  // namespace

double BatteryEstimator::socFromCellVoltage(double cellV)
{
    if (!(cellV > kCurve.front().v)) return 0;
    if (cellV >= kCurve.back().v) return 100;
    for (size_t i = 1; i < kCurve.size(); ++i) {
        if (cellV <= kCurve[i].v) {
            const CurvePoint a = kCurve[i - 1], b = kCurve[i];
            return a.soc + (b.soc - a.soc) * (cellV - a.v) / (b.v - a.v);
        }
    }
    return 100;
}

void BatteryEstimator::reset()
{
    const int cap = m_capacityMah;
    *this = BatteryEstimator();
    m_capacityMah = cap;
}

void BatteryEstimator::update(double vBat, double iMa, double pW, qint64 tMs)
{
    m_present = vBat >= Protocol::Limits::NoBatteryV;
    if (!m_present) {
        m_valid = true;
        m_soc = 0;
        m_ocv = vBat;
        m_lastMs = tMs;
        return;
    }
    const double ocv = vBat + std::max(0.0, iMa) * 0.001 * kPackResistanceOhm;
    const double soc = socFromPackVoltage(ocv);
    if (!m_valid || m_lastMs == 0) {
        m_ocv = ocv;
        m_soc = soc;
        m_avgW = std::max(0.0, pW);
    } else {
        const double dt = std::clamp((tMs - m_lastMs) / 1000.0, 0.0, 5.0);
        const double a = dt / (kSocTauS + dt);
        m_ocv += a * (ocv - m_ocv);
        m_soc += a * (soc - m_soc);
        const double b = dt / (kPowerTauS + dt);
        m_avgW += b * (std::max(0.0, pW) - m_avgW);
    }
    m_valid = true;
    m_lastMs = tMs;
}

double BatteryEstimator::minutesToLowBattery() const
{
    if (!m_valid || !m_present || m_avgW < 0.5) return -1;
    const double lowSoc = socFromPackVoltage(Protocol::Limits::BatteryLowV);
    const double usable = std::max(0.0, m_soc - lowSoc) / 100.0;
    const double wh = usable * m_capacityMah / 1000.0 * kNominalPackV;
    return wh / m_avgW * 60.0;
}

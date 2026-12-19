#pragma once

#include <QtGlobal>

#include "arc_config.h"

// State of charge of the Li-ion pack (3S1P product, 2S proto), estimated from its voltage.
//
// The voltage sags under load, so the measured current times the pack's
// internal resistance is added back before the rest-voltage curve is read. The
// result is smoothed: it is an estimate for the operator, not a fuel gauge.
class BatteryEstimator
{
public:
    static constexpr int kCells = arc::cfg::BATT_CELLS;
    static constexpr double kPackResistanceOhm = 0.05 * kCells;  // ~40 mOhm per cell + wiring + fuse (0.15 for 3S)
    static constexpr double kNominalPackV = arc::cfg::BATT_NOMINAL_V;

    void reset();
    void setCapacityMah(int mAh) { m_capacityMah = qMax(100, mAh); }
    int capacityMah() const { return m_capacityMah; }

    void update(double vBat, double iMa, double pW, qint64 tMs);

    bool valid() const { return m_valid; }
    bool present() const { return m_present; }  // a pack is fitted (not USB power)
    double socPct() const { return m_soc; }
    double restVoltage() const { return m_ocv; }
    double averagePowerW() const { return m_avgW; }
    // Minutes until the firmware's low-battery park (3.5 V/cell), at the recent average draw.
    // Negative when it can't be estimated (no load, no pack).
    double minutesToLowBattery() const;

    // Rest voltage of one cell (V) to state of charge (%), typical NMC 18650.
    static double socFromCellVoltage(double cellV);
    static double socFromPackVoltage(double packV) { return socFromCellVoltage(packV / kCells); }

private:
    bool m_valid = false;
    bool m_present = false;
    double m_soc = 0;
    double m_ocv = 0;
    double m_avgW = 0;
    qint64 m_lastMs = 0;
    int m_capacityMah = 3000;
};

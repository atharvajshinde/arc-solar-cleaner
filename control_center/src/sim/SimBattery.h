#pragma once

// Li-ion pack for the simulator (cells from arc_config.h: 3S product, 2S proto): rest voltage from state of charge, drained
// by the current the plant model draws.
class SimBattery
{
public:
    void setCapacityMah(double mAh) { m_capacityMah = mAh > 100 ? mAh : 100; }
    void setSoc(double soc);
    double soc() const { return m_soc; }
    double restVoltage() const;  // pack, V
    void drain(double currentMa, double dtS);

    static double cellVoltage(double soc);  // inverse of the Control Center's estimate curve

private:
    double m_soc = 0.9;
    double m_capacityMah = 3000;
};

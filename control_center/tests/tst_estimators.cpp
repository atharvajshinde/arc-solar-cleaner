// Position stitching, battery estimate, program timing and commissioning maths.

#include <QtTest>

#include "BatteryEstimator.h"
#include "Commissioning.h"
#include "PositionTracker.h"
#include "ProgramRunner.h"

namespace {

Telemetry frame(RobotState s, double passMm, int limits = 0, int warn = 0)
{
    Telemetry t;
    t.state = s;
    t.passMm = passMm;
    t.limits = limits;
    t.warn = warn;
    return t;
}

}  // namespace

class TestEstimators : public QObject
{
    Q_OBJECT

private Q_SLOTS:
    void fullCycleFromHome()
    {
        PositionTracker p;
        p.reset(450);
        p.update(frame(RobotState::Idle, -3.0, 0x02));  // parked against the rear end-stop
        QVERIFY(p.known());
        QCOMPARE(p.positionMm(), 0.0);

        p.update(frame(RobotState::Advance, 0.5));
        p.update(frame(RobotState::Advance, 400));
        QCOMPARE(p.positionMm(), 400.0);
        QCOMPARE(p.direction(), +1);
        const auto learned = p.update(frame(RobotState::Reversal, 612, 0x01));
        QVERIFY(learned.strokeLearned);
        QCOMPARE(p.strokeMm(), 612.0);
        QCOMPARE(p.fraction(), 1.0);

        p.update(frame(RobotState::Return, -0.2));  // pass_mm restarts for the new leg
        QCOMPARE(p.positionMm(), 611.8);
        p.update(frame(RobotState::Return, -300));
        QCOMPARE(p.positionMm(), 312.0);
        QCOMPARE(p.direction(), -1);
        p.update(frame(RobotState::Idle, -610, 0x02));
        QCOMPARE(p.positionMm(), 0.0);
    }

    void pauseAndResumeKeepsPosition()
    {
        PositionTracker p;
        p.reset(1000);
        p.update(frame(RobotState::Idle, 0, 0x02));
        p.update(frame(RobotState::Advance, 0));
        p.update(frame(RobotState::Advance, 300));
        p.update(frame(RobotState::Paused, 301));
        QCOMPARE(p.positionMm(), 301.0);
        p.update(frame(RobotState::Advance, 0.0));  // resume: pass_mm restarts
        QCOMPARE(p.positionMm(), 301.0);
        p.update(frame(RobotState::Advance, 100));
        QCOMPARE(p.positionMm(), 401.0);
    }

    void parkRequestDoesNotTeachStroke()
    {
        PositionTracker p;
        p.reset(1000);
        p.update(frame(RobotState::Idle, 0, 0x02));
        p.update(frame(RobotState::Advance, 0));
        p.update(frame(RobotState::Advance, 300));
        const auto u = p.update(frame(RobotState::Reversal, 305, 0, arc::WARN_THERMAL_REST));
        QVERIFY(!u.strokeLearned);
        QVERIFY(!p.strokeMeasured());
    }

    void pushedByHandWhileCoasting()
    {
        PositionTracker p;
        p.reset(1000);
        p.update(frame(RobotState::Idle, -5, 0x02));
        p.update(frame(RobotState::Idle, 95));
        QCOMPARE(p.positionMm(), 100.0);
    }

    void unknownUntilHome()
    {
        PositionTracker p;
        p.reset(1000);
        p.update(frame(RobotState::Return, -200));  // connected mid-run
        QVERIFY(!p.known());
        const auto u = p.update(frame(RobotState::Idle, -700, 0x02));
        QVERIFY(p.known());
        QVERIFY(!u.strokeLearned);  // this return leg did not start at the far end
    }

    void batteryCurve()
    {
        QCOMPARE(BatteryEstimator::socFromCellVoltage(4.2), 100.0);
        QCOMPARE(BatteryEstimator::socFromCellVoltage(3.0), 0.0);
        double last = -1;
        for (double v = 3.0; v <= 4.2; v += 0.01) {
            const double soc = BatteryEstimator::socFromCellVoltage(v);
            QVERIFY(soc >= last);
            last = soc;
        }
        const double mid = BatteryEstimator::socFromPackVoltage(3.8 * BatteryEstimator::kCells);  // around 40 %
        QVERIFY2(mid > 35 && mid < 55, qPrintable(QString::number(mid)));
    }

    void batteryCompensatesForSag()
    {
        BatteryEstimator a, b;
        const double v = 3.8 * BatteryEstimator::kCells;
        a.update(v, 0, 0, 1000);
        b.update(v - 1.5 * BatteryEstimator::kPackResistanceOhm, 1500, 17, 1000);
        QVERIFY(std::abs(a.socPct() - b.socPct()) < 0.5);
        QVERIFY(a.present());

        BatteryEstimator usb;
        usb.update(4.9, 120, 0.6, 0);
        QVERIFY(!usb.present());
        QCOMPARE(usb.minutesToLowBattery(), -1.0);
    }

    void runtimeEstimate()
    {
        BatteryEstimator e;
        e.setCapacityMah(3000);
        const double v = 4.0 * BatteryEstimator::kCells;  // 12.0 V (3S) or 8.0 V (2S)
        for (int i = 0; i < 600; ++i) e.update(v, 1500, 1.5 * v, qint64(i) * 100);
        const double minutes = e.minutesToLowBattery();
        QVERIFY2(minutes > 30 && minutes < 150, qPrintable(QString::number(minutes)));
    }

    void programEstimate()
    {
        CleaningProgram p;
        p.cycles = 3;
        p.speedPct = 100;
        // 1.5 m at the nominal speed (0.040 m/s: 37.5 s a leg), plus 1 s for the reversal.
        const double cycle = 2 * 1.5 / Protocol::Limits::NominalSpeedMps + 1.0;
        const auto e = ProgramRunner::estimate(p, 1500, 0);
        QVERIFY(std::abs(e.cycleS - cycle) < 0.01);
        QCOMPARE(e.rests, 0);
        QVERIFY(e.totalS > 3 * cycle);

        const auto tight = ProgramRunner::estimate(p, 1500, Protocol::Limits::DutyBudgetS - 10);  // 10 s of budget left
        QCOMPARE(tight.rests, 1);
        QVERIFY(tight.totalS > Protocol::Limits::RestRequiredS);
    }

    void commissioningMaths()
    {
        QCOMPARE(Commissioning::recommendedTravelMax(1000), 1130);
        QCOMPARE(Commissioning::recommendedTravelMax(612), 710);
        QCOMPARE(Commissioning::scaleFor(45.2, 500), 500 / 45.2);
        QCOMPARE(Commissioning::scaleFor(-45.2, 500), 500 / 45.2);
        QCOMPARE(Commissioning::scaleFor(0.2, 500), 0.0);
    }
};

QTEST_GUILESS_MAIN(TestEstimators)
#include "tst_estimators.moc"

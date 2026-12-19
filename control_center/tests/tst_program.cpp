// Cleaning programs against the simulator, including the thermal rest in the middle.

#include <QSignalSpy>
#include <QtTest>

#include "ProgramRunner.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "SimServer.h"

class TestProgram : public QObject
{
    Q_OBJECT

    struct Rig {
        SimServer sim;
        RobotConnection link;
        RobotModel model;
        ProgramRunner runner{&link, &model};

        explicit Rig(double warp)
        {
            SimServer::Options o;
            o.warp = warp;
            o.railM = 0.6;
            if (!sim.start(o)) qFatal("simulator did not start");
            model.setGeometry(700, 600, 1.0, 3000);
            QObject::connect(&link, &RobotConnection::telemetryReceived, &model, &RobotModel::ingest);
            ConnectionTarget t;
            t.kind = ConnectionTarget::Kind::Simulator;
            t.host = QStringLiteral("127.0.0.1:%1").arg(sim.port());
            link.open(t);
        }
    };

private Q_SLOTS:
    void runsThreePasses()
    {
        Rig r(8.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        QSignalSpy done(&r.runner, &ProgramRunner::finished);
        CleaningProgram p;
        p.cycles = 3;
        p.speedPct = 80;
        p.blowerPct = 60;
        QString err;
        QVERIFY2(r.runner.start(p, &err), qPrintable(err));
        QVERIFY(r.runner.isActive());
        QTRY_COMPARE_WITH_TIMEOUT(done.size(), 1, 30000);
        QVERIFY2(done.first().at(0).toBool(), qPrintable(done.first().at(1).toString()));
        QCOMPARE(r.runner.completedCycles(), 3);
        QCOMPARE(r.runner.phase(), ProgramRunner::Phase::Finished);
        QCOMPARE(r.model.telemetry().setSpeed, 80);  // applied before the passes
        QCOMPARE(r.model.telemetry().setBlower, Protocol::Limits::HasBlower ? 60 : 0);  // proto: no blower
    }

    void waitsOutTheThermalRestAndRepeatsTheCutPass()
    {
        Rig r(60.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        // 5 s of roller budget left: the first pass is cut short by the thermal rule.
        r.sim.setRollerDutyUsed(895 * 1000);
        QSignalSpy done(&r.runner, &ProgramRunner::finished);
        QSignalSpy phases(&r.runner, &ProgramRunner::phaseChanged);
        CleaningProgram p;
        p.cycles = 2;
        p.waitForCooldown = true;
        QString err;
        QVERIFY2(r.runner.start(p, &err), qPrintable(err));
        QTRY_COMPARE_WITH_TIMEOUT(done.size(), 1, 60000);
        QVERIFY2(done.first().at(0).toBool(), qPrintable(done.first().at(1).toString()));
        QCOMPARE(r.runner.completedCycles(), 2);
        bool waited = false;
        for (const auto &args : phases) waited |= args.first().value<ProgramRunner::Phase>() == ProgramRunner::Phase::WaitingCooldown;
        QVERIFY(waited);
    }

    void refusesWhenTheRobotCannotStart()
    {
        Rig r(1.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        SimFaults f;
        f.currentSensorFails = true;
        r.sim.setFaults(f);
        QTRY_VERIFY_WITH_TIMEOUT(r.model.telemetry().fault != 0, 3000);
        CleaningProgram p;
        QString err;
        QVERIFY(!r.runner.start(p, &err));
        QVERIFY(err.contains(QLatin1String("fault")));
    }

    void operatorStopEndsTheProgram()
    {
        Rig r(2.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        QSignalSpy done(&r.runner, &ProgramRunner::finished);
        CleaningProgram p;
        p.cycles = 5;
        QVERIFY(r.runner.start(p));
        QTRY_COMPARE_WITH_TIMEOUT(r.model.state(), RobotState::Advance, 3000);
        r.link.send(Protocol::Cmd::stop(), QStringLiteral("operator"));
        QTRY_COMPARE_WITH_TIMEOUT(done.size(), 1, 5000);
        QVERIFY(!done.first().at(0).toBool());
        QCOMPARE(r.runner.phase(), ProgramRunner::Phase::Aborted);
    }
};

QTEST_GUILESS_MAIN(TestProgram)
#include "tst_program.moc"

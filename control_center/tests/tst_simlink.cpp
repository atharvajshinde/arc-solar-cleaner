// End to end: the simulator (firmware logic) on a local port, the Control
// Center's WebSocket link, model, journal and run recorder on top.

#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>

#include "EventJournal.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "SessionRecorder.h"
#include "SessionStore.h"
#include "SimServer.h"
#include "TelemetryHistory.h"

class TestSimLink : public QObject
{
    Q_OBJECT

    struct Rig {
        SimServer sim;
        RobotConnection link;
        RobotModel model;
        TelemetryHistory history;
        EventJournal journal;
        SessionRecorder recorder{&link, &model};
        QTemporaryDir dir;

        explicit Rig(double warp)
        {
            SimServer::Options o;
            o.warp = warp;
            o.railM = 1.0;
            if (!sim.start(o)) qFatal("simulator did not start: %s", qPrintable(sim.errorString()));
            model.setHistory(&history);
            model.setGeometry(1100, 1000, 1.0, 3000);
            journal.attach(&link, &model);
            recorder.setDirectory(dir.path());
            recorder.setRobotInfo(QStringLiteral("Test rig"), QStringLiteral("test"), 1.0);
            QObject::connect(&link, &RobotConnection::telemetryReceived, &model, &RobotModel::ingest);
            ConnectionTarget t;
            t.kind = ConnectionTarget::Kind::Simulator;
            t.host = QStringLiteral("127.0.0.1:%1").arg(sim.port());
            link.open(t);
        }
    };

private Q_SLOTS:
    void connectsAndReadsHealth()
    {
        Rig r(1.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.health().has_value(), 5000);
        QCOMPARE(r.link.health()->firmware, QStringLiteral(ARC_FW_VERSION));
        QVERIFY(r.link.health()->simulator);
        QCOMPARE(r.model.state(), RobotState::Idle);
        QVERIFY(r.model.telemetry().rearLimit());
        QVERIFY(r.model.position().known());
        QVERIFY(r.model.startBlocker().isEmpty());
        QTRY_VERIFY_WITH_TIMEOUT(r.link.stats().rateHz >= 8, 3000);
    }

    void fullCycleIsRecordedAsACompletedRun()
    {
        Rig r(4.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        QSignalSpy finished(&r.recorder, &SessionRecorder::sessionFinished);
        QVERIFY(r.link.send(Protocol::Cmd::start()));
        QTRY_COMPARE_WITH_TIMEOUT(r.model.state(), RobotState::Advance, 3000);
        QTRY_COMPARE_WITH_TIMEOUT(finished.size(), 1, 15000);
        const auto s = finished.first().first().value<SessionSummary>();
        QCOMPARE(s.result, SessionSummary::Result::Completed);
        QCOMPARE(s.cycles, 1);
        QVERIFY2(s.distanceMm > 1850 && s.distanceMm < 2150, qPrintable(QString::number(s.distanceMm)));
        QVERIFY(s.energyWh > 0);
        QVERIFY(s.peakCurrentA > 0.5);
        QVERIFY(r.model.position().strokeMeasured());
        QVERIFY2(std::abs(r.model.position().strokeMm() - 1000) < 80, qPrintable(QString::number(r.model.position().strokeMm())));
        QCOMPARE(r.model.state(), RobotState::Idle);

        // Saved, and readable by the Runs page.
        SessionStore store;
        store.setDirectory(r.dir.path());
        QCOMPARE(store.count(), 1);
        QCOMPARE(store.at(0).result, SessionSummary::Result::Completed);
        const auto rec = loadRecording(store.recordingPath(store.at(0)));
        QVERIFY(rec.has_value());
        QVERIFY(rec->frames > 10);
    }

    void refusalsComeBackWithTheFirmwaresReason()
    {
        Rig r(1.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        QSignalSpy refused(&r.link, &RobotConnection::refused);
        r.link.send(Protocol::Cmd::pause());  // not valid while idle
        QTRY_COMPARE_WITH_TIMEOUT(refused.size(), 1, 3000);
        auto ref = refused.takeFirst().first().value<Refusal>();
        QCOMPARE(ref.command, QStringLiteral("PAUSE"));
        QCOMPARE(ref.reason, QStringLiteral("not valid in the current state"));

        r.link.send(QStringLiteral("SPEED_SET:fast"));
        QTRY_COMPARE_WITH_TIMEOUT(refused.size(), 1, 3000);
        ref = refused.takeFirst().first().value<Refusal>();
        QCOMPARE(ref.command, QStringLiteral("?"));

        r.sim.setBatterySoc(0.08);  // about 3.55 V a cell under load: below the 3.6 V/cell start minimum
        // The firmware filters the voltage over 2 s; wait until it agrees, as the model's prediction does.
        QTRY_VERIFY_WITH_TIMEOUT(r.model.telemetry().warn & arc::WARN_LOW_BATTERY, 10000);
        QVERIFY(!r.model.startBlocker().isEmpty());
        r.link.send(Protocol::Cmd::start());
        QTRY_COMPARE_WITH_TIMEOUT(refused.size(), 1, 3000);
        ref = refused.takeFirst().first().value<Refusal>();
        QCOMPARE(ref.command, QStringLiteral("START_CLEAN"));
        QVERIFY2(ref.reason.contains(QLatin1String("battery")), qPrintable(ref.reason));
    }

    void setpointsAreStoredAndReported()
    {
        Rig r(1.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        r.link.send(Protocol::Cmd::speed(40));
        r.link.send(Protocol::Cmd::blower(70));
        r.link.send(Protocol::Cmd::travelMax(1130));
        QTRY_COMPARE_WITH_TIMEOUT(r.model.telemetry().setSpeed, 40, 3000);
        // The proto build has no blower: the robot refuses the setpoint and reports 0.
        QTRY_COMPARE_WITH_TIMEOUT(r.model.telemetry().setBlower, Protocol::Limits::HasBlower ? 70 : 0, 3000);
        QTRY_COMPARE_WITH_TIMEOUT(r.model.telemetry().travelMax, 1130, 3000);
    }

    void jammedBogieTripsDriveStallAndEndsTheRunAsAFault()
    {
        Rig r(4.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        SimFaults f;
        f.leftJammed = true;
        r.sim.setFaults(f);
        QSignalSpy finished(&r.recorder, &SessionRecorder::sessionFinished);
        r.link.send(Protocol::Cmd::start());
        QTRY_COMPARE_WITH_TIMEOUT(r.model.state(), RobotState::EStop, 5000);
        QVERIFY(r.model.telemetry().fault != 0);
        QTRY_COMPARE_WITH_TIMEOUT(finished.size(), 1, 3000);
        QCOMPARE(finished.first().first().value<SessionSummary>().result, SessionSummary::Result::Fault);
        QVERIFY(!r.model.startBlocker().isEmpty());

        // Fix it, STOP clears the fault, the robot can start again.
        r.sim.setFaults(SimFaults{});
        r.link.send(Protocol::Cmd::stop());
        QTRY_COMPARE_WITH_TIMEOUT(r.model.telemetry().fault, 0, 3000);
        QTRY_VERIFY_WITH_TIMEOUT(r.model.startBlocker().isEmpty(), 3000);
        bool sawFault = false;
        for (const JournalEntry &e : r.journal.entries()) sawFault |= e.category == JournalEntry::Category::Fault;
        QVERIFY(sawFault);
    }

    void brownoutLatchesUnexpectedResetAndTheLinkReconnects()
    {
        Rig r(1.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        QSignalSpy status(&r.link, &RobotConnection::statusChanged);
        r.sim.simulateReset(true);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.status() == RobotConnection::Status::Reconnecting, 3000);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 8000);
        QTRY_VERIFY_WITH_TIMEOUT(r.model.telemetry().fault & arc::FAULT_UNEXPECTED_RESET, 3000);
        QCOMPARE(r.model.state(), RobotState::EStop);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.health() && r.link.health()->resetReason == QLatin1String("BROWNOUT"), 8000);
        QVERIFY(r.link.stats().reconnects >= 1);
    }

    void pauseAndResume()
    {
        Rig r(2.0);
        QTRY_VERIFY_WITH_TIMEOUT(r.link.isLive(), 5000);
        r.link.send(Protocol::Cmd::start());
        QTRY_COMPARE_WITH_TIMEOUT(r.model.state(), RobotState::Advance, 3000);
        QTest::qWait(600);
        r.link.send(Protocol::Cmd::pause());
        QTRY_COMPARE_WITH_TIMEOUT(r.model.state(), RobotState::Paused, 3000);
        const double held = r.model.position().positionMm();
        QVERIFY(held > 50);
        QVERIFY(r.model.startBlocker().isEmpty());  // START resumes
        QTest::qWait(500);
        QVERIFY(std::abs(r.model.position().positionMm() - held) < 5);
        r.link.send(Protocol::Cmd::start());
        QTRY_COMPARE_WITH_TIMEOUT(r.model.state(), RobotState::Advance, 3000);
        QTRY_VERIFY_WITH_TIMEOUT(r.model.position().positionMm() > held + 50, 3000);
        r.link.send(Protocol::Cmd::stop());
        QTRY_COMPARE_WITH_TIMEOUT(r.model.state(), RobotState::Idle, 3000);
    }
};

QTEST_GUILESS_MAIN(TestSimLink)
#include "tst_simlink.moc"

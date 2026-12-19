// Wi-Fi firmware update, end to end against the simulator's /update and /health.

#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>

#include "FirmwareUpdater.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "SimServer.h"

namespace {

QString fakeFirmware(const QTemporaryDir &dir, bool espMagic = true)
{
    QByteArray img(200 * 1024, '\x5a');
    img[0] = espMagic ? char(0xE9) : char(0x7f);
    img[12] = 0;
    img[13] = 0;
    const QByteArray banner = QByteArray("9.9.9") + '\0' + "\n[ARC] Project A.R.C. gantry controller, firmware %s";
    img.replace(5000, banner.size(), banner);
    QFile f(dir.filePath(QStringLiteral("firmware.bin")));
    if (f.open(QIODevice::WriteOnly)) f.write(img);
    return f.fileName();
}

}  // namespace

class TestFirmwareUpdate : public QObject
{
    Q_OBJECT

    struct Rig {
        SimServer sim;
        QString base;
        explicit Rig(double warp = 20.0)
        {
            SimServer::Options o;
            o.warp = warp;
            if (!sim.start(o)) qFatal("simulator did not start");
            base = QStringLiteral("http://127.0.0.1:%1").arg(sim.port());
        }
    };

private Q_SLOTS:
    void initTestCase()
    {
        qRegisterMetaType<FirmwareUpdater::Phase>();
    }

    void updateIsKeptAfterTheTrial()
    {
        Rig r;
        QTemporaryDir dir;
        const FirmwareImage img = FirmwareImage::inspect(fakeFirmware(dir));
        QVERIFY2(img.uploadable(), qPrintable(img.error));
        FirmwareUpdater u;
        QSignalSpy done(&u, &FirmwareUpdater::finished);
        QSignalSpy phases(&u, &FirmwareUpdater::phaseChanged);
        QString err;
        QVERIFY2(u.start(r.base, img, QStringLiteral("arc"), QStringLiteral("ARC_Control_2026"), std::nullopt, &err), qPrintable(err));
        QTRY_COMPARE_WITH_TIMEOUT(done.size(), 1, 30000);
        QVERIFY2(done.first().at(0).toBool(), qPrintable(done.first().at(1).toString()));
        QCOMPARE(u.phase(), FirmwareUpdater::Phase::Kept);
        bool sawRestart = false;
        for (const auto &args : phases) sawRestart |= args.first().value<FirmwareUpdater::Phase>() == FirmwareUpdater::Phase::Restarting;
        QVERIFY(sawRestart);
        QCOMPARE(r.sim.robot().resetReasonKey(), QStringLiteral("SOFTWARE"));
    }

    void wrongPasswordIsRefused()
    {
        Rig r;
        QTemporaryDir dir;
        FirmwareUpdater u;
        QSignalSpy done(&u, &FirmwareUpdater::finished);
        QVERIFY(u.start(r.base, FirmwareImage::inspect(fakeFirmware(dir)), QStringLiteral("arc"), QStringLiteral("guess"),
                        std::nullopt));
        QTRY_COMPARE_WITH_TIMEOUT(done.size(), 1, 10000);
        QVERIFY(!done.first().at(0).toBool());
        QVERIFY(done.first().at(1).toString().contains(QLatin1String("password")));
        QCOMPARE(r.sim.robot().resetReasonKey(), QStringLiteral("POWERON"));  // nothing happened
    }

    void refusedWhileTheRobotMoves()
    {
        Rig r(1.0);
        RobotConnection link;
        RobotModel model;
        QObject::connect(&link, &RobotConnection::telemetryReceived, &model, &RobotModel::ingest);
        ConnectionTarget t;
        t.kind = ConnectionTarget::Kind::Simulator;
        t.host = QStringLiteral("127.0.0.1:%1").arg(r.sim.port());
        link.open(t);
        QTRY_VERIFY_WITH_TIMEOUT(link.isLive(), 5000);
        link.send(Protocol::Cmd::start());
        QTRY_COMPARE_WITH_TIMEOUT(model.state(), RobotState::Advance, 3000);

        QTemporaryDir dir;
        FirmwareUpdater u;
        QSignalSpy done(&u, &FirmwareUpdater::finished);
        QVERIFY(u.start(r.base, FirmwareImage::inspect(fakeFirmware(dir)), QStringLiteral("arc"),
                        QStringLiteral("ARC_Control_2026"), std::nullopt));
        QTRY_COMPARE_WITH_TIMEOUT(done.size(), 1, 10000);
        QVERIFY(!done.first().at(0).toBool());
        QVERIFY2(done.first().at(1).toString().contains(QLatin1String("moving")), qPrintable(done.first().at(1).toString()));
        link.send(Protocol::Cmd::stop());
    }

    void aCrashOnTrialRollsBack()
    {
        Rig r;
        r.sim.setNextUpdateFails(true);
        QTemporaryDir dir;
        FirmwareUpdater u;
        QSignalSpy done(&u, &FirmwareUpdater::finished);
        QVERIFY(u.start(r.base, FirmwareImage::inspect(fakeFirmware(dir)), QStringLiteral("arc"),
                        QStringLiteral("ARC_Control_2026"), std::nullopt));
        QTRY_COMPARE_WITH_TIMEOUT(done.size(), 1, 30000);
        QVERIFY(!done.first().at(0).toBool());
        QCOMPARE(u.phase(), FirmwareUpdater::Phase::RolledBack);
    }

    void notAnImageIsCaughtBeforeUpload()
    {
        QTemporaryDir dir;
        const FirmwareImage img = FirmwareImage::inspect(fakeFirmware(dir, false));
        QVERIFY(!img.uploadable());
        FirmwareUpdater u;
        QString err;
        QVERIFY(!u.start(QStringLiteral("http://127.0.0.1:9"), img, QStringLiteral("arc"), QStringLiteral("x"), std::nullopt, &err));
        QVERIFY(!err.isEmpty());
    }
};

QTEST_GUILESS_MAIN(TestFirmwareUpdate)
#include "tst_firmwareupdate.moc"

// What the Control Center reads from and sends to the robot.

#include <QJsonDocument>
#include <QTemporaryDir>
#include <QtTest>

#include "AppPaths.h"
#include "FirmwareImage.h"
#include "Protocol.h"
#include "SerialTransport.h"

class TestProtocol : public QObject
{
    Q_OBJECT

private Q_SLOTS:
    void telemetryFromFirmwareReadme()
    {
        // The example frame in firmware/README.md
        const QByteArray json = R"({"v_bat":11.62,"i_mA":840,"p_w":9.76,"state":"ADVANCE_CLEANING","speed":98,"rssi":-61,
            "fault":0,"pass_mm":212.4,"skew_mm":0.4,"lim":0,"warn":0,"duty_s":312,"rest_s":0,
            "set_speed":100,"set_blower":100,"travel_max":0})";
        const auto t = Protocol::parseTelemetry(QJsonDocument::fromJson(json).object(), 1234);
        QVERIFY(t.has_value());
        QCOMPARE(t->tMs, 1234);
        QCOMPARE(t->state, RobotState::Advance);
        QCOMPARE(t->vBat, 11.62);
        QCOMPARE(t->iMa, 840.0);
        QCOMPARE(t->speedPct, 98);
        QCOMPARE(t->rssi, -61);
        QCOMPARE(t->passMm, 212.4);
        QCOMPARE(t->skewMm, 0.4);
        QCOMPARE(t->dutyS, 312);
        QCOMPARE(t->setSpeed, 100);
        QCOMPARE(t->travelMax, 0);
        QVERIFY(!t->frontLimit());
    }

    void telemetryFromOldFirmwareHasNoSetpoints()
    {
        const auto t = Protocol::parseTelemetry(QJsonObject{{QStringLiteral("state"), QStringLiteral("IDLE")}}, 0);
        QVERIFY(t.has_value());
        QCOMPARE(t->setSpeed, -1);
        QCOMPARE(t->travelMax, -1);
    }

    void eventsAreNotTelemetry()
    {
        const QJsonObject ev{{QStringLiteral("event"), QStringLiteral("rejected")},
                             {QStringLiteral("cmd"), QStringLiteral("START_CLEAN")},
                             {QStringLiteral("reason"), QStringLiteral("battery low: charge the pack")}};
        QVERIFY(!Protocol::parseTelemetry(ev, 0).has_value());
        const auto r = Protocol::parseRefusal(ev);
        QVERIFY(r.has_value());
        QCOMPARE(r->command, QStringLiteral("START_CLEAN"));
        QCOMPARE(r->reason, QStringLiteral("battery low: charge the pack"));
    }

    void everyFirmwareStateHasAName()
    {
        for (arc::GantryState s : {arc::GantryState::IDLE, arc::GantryState::ADVANCE_CLEANING, arc::GantryState::EDGE_REVERSAL,
                                   arc::GantryState::RETURN_SWEEP, arc::GantryState::PAUSED, arc::GantryState::EMERGENCY_STOP,
                                   arc::GantryState::PARKING, arc::GantryState::COOLDOWN}) {
            Q_UNUSED(s);
        }
        const QStringList keys = {"IDLE", "ADVANCE_CLEANING", "EDGE_REVERSAL", "RETURN_SWEEP", "PAUSED", "EMERGENCY_STOP",
                                  "PARKING", "COOLDOWN"};
        for (const QString &k : keys) {
            const RobotState s = Protocol::stateFromKey(k);
            QVERIFY2(s != RobotState::Unknown, qPrintable(k));
            QCOMPARE(Protocol::stateKey(s), k);
            QVERIFY(!Protocol::stateTitle(s).isEmpty());
        }
        QCOMPARE(Protocol::stateFromKey(QStringLiteral("SOMETHING_NEW")), RobotState::Unknown);
    }

    void faultTableMatchesFirmwareBits()
    {
        QCOMPARE(Protocol::faultFlags().size(), 8);
        int all = 0;
        for (const auto &f : Protocol::faultFlags()) all |= f.bit;
        QCOMPARE(all, 0xFF);
        QCOMPARE(Protocol::describeFaults(0), QStringLiteral("None"));
        QCOMPARE(Protocol::describeFaults(arc::FAULT_RACK_SKEW | arc::FAULT_OVERCURRENT), QStringLiteral("Overcurrent, Rack skew"));
        QCOMPARE(Protocol::warningTitles(arc::WARN_THERMAL_REST), QStringList{QStringLiteral("Thermal rest")});
    }

    void limitsComeFromFirmwareConfig()
    {
        QCOMPARE(Protocol::Limits::SkewTripMm, 15.0);
        QCOMPARE(Protocol::Limits::DutyBudgetS, 900);
        QCOMPARE(Protocol::Limits::SpeedMinPct, 10);
        QCOMPARE(Protocol::builtAgainstFirmware(), QStringLiteral(ARC_FW_VERSION));
    }

    void commandCheckMirrorsFirmwareParser_data()
    {
        QTest::addColumn<QString>("text");
        QTest::addColumn<bool>("ok");
        QTest::addColumn<QString>("normalized");
        QTest::newRow("start") << "START_CLEAN" << true << "START_CLEAN";
        QTest::newRow("lower case") << "start_clean" << true << "START_CLEAN";
        QTest::newRow("spaces") << "  STOP  " << true << "STOP";
        QTest::newRow("speed") << "SPEED_SET:60" << true << "SPEED_SET:60";
        QTest::newRow("spaced colon") << "SPEED_SET : 60" << true << "SPEED_SET:60";
        QTest::newRow("decimal") << "BLOWER_PWM:42.5" << true << "BLOWER_PWM:42.5";
        QTest::newRow("json") << R"({"cmd":"SPEED_SET","value":85})" << true << "SPEED_SET:85";
        QTest::newRow("json string value") << R"({"cmd":"TRAVEL_MAX","value":"1200"})" << true << "TRAVEL_MAX:1200";
        QTest::newRow("json value on stop") << R"({"cmd":"STOP","value":0})" << true << "STOP";
        QTest::newRow("missing value") << "SPEED_SET" << false << "";
        QTest::newRow("value on start") << "START_CLEAN:1" << false << "";
        QTest::newRow("not a number") << "SPEED_SET:fast" << false << "";
        QTest::newRow("trailing junk") << "SPEED_SET:60x" << false << "";
        QTest::newRow("unknown") << "GO_FASTER" << false << "";
        QTest::newRow("empty") << "   " << false << "";
        QTest::newRow("json no cmd") << R"({"value":3})" << false << "";
        QTest::newRow("status over ws json") << R"({"cmd":"STATUS"})" << false << "";
    }

    void commandCheckMirrorsFirmwareParser()
    {
        QFETCH(QString, text);
        QFETCH(bool, ok);
        QFETCH(QString, normalized);
        const Protocol::CommandCheck c = Protocol::checkCommand(text);
        QCOMPARE(c.ok, ok);
        if (ok) QCOMPARE(c.normalized, normalized);
        else QVERIFY(!c.error.isEmpty());
    }

    void commandNotes()
    {
        QVERIFY(!Protocol::checkCommand(QStringLiteral("SPEED_SET:5")).note.isEmpty());
        QVERIFY(Protocol::checkCommand(QStringLiteral("SPEED_SET:50")).note.isEmpty());
        QVERIFY(Protocol::checkCommand(QStringLiteral("STATUS")).serialOnly);
    }

    void versions()
    {
        QCOMPARE(Protocol::compareVersions(QStringLiteral("2.1.0"), QStringLiteral("2.1.0")), 0);
        QCOMPARE(Protocol::compareVersions(QStringLiteral("2.0.9"), QStringLiteral("2.1.0")), -1);
        QCOMPARE(Protocol::compareVersions(QStringLiteral("2.10.0"), QStringLiteral("2.9.1")), 1);
        QCOMPARE(Protocol::compareVersions(QStringLiteral("2.1"), QStringLiteral("2.1.0")), 0);
        QCOMPARE(Protocol::compareVersions(QStringLiteral("2.1.0-sim"), QStringLiteral("2.1.0")), 0);
    }

    void health()
    {
        const QByteArray json = R"({"status":"ok","target":"Project A.R.C.","fw":"2.1.0","uptime_s":42,"reset":"BROWNOUT",
            "state":"IDLE","fault":128,"warn":0,"clients":1,"ota":"trial"})";
        const auto h = Protocol::parseHealth(QJsonDocument::fromJson(json).object(), 5);
        QVERIFY(h.has_value());
        QCOMPARE(h->firmware, QStringLiteral("2.1.0"));
        QCOMPARE(h->uptimeS, 42);
        QVERIFY(Protocol::resetWasUnexpected(h->resetReason));
        QVERIFY(!Protocol::resetWasUnexpected(QStringLiteral("SOFTWARE")));
        QCOMPARE(h->ota, QStringLiteral("trial"));
        QVERIFY(!h->simulator);
    }

    void serialLines()
    {
        using L = SerialTransport::Line;
        const L json = SerialTransport::classifyLine(QStringLiteral(R"({"state":"IDLE","v_bat":12.1})"));
        QCOMPARE(json.kind, L::Kind::Json);
        QCOMPARE(json.json.value(QStringLiteral("state")).toString(), QStringLiteral("IDLE"));

        const L refused = SerialTransport::classifyLine(QStringLiteral("[ARC] START_CLEAN refused: thermal rest: roller must cool for 15 min\r"));
        QCOMPARE(refused.kind, L::Kind::Refusal);
        QCOMPARE(refused.json.value(QStringLiteral("cmd")).toString(), QStringLiteral("START_CLEAN"));
        QCOMPARE(refused.json.value(QStringLiteral("reason")).toString(), QStringLiteral("thermal rest: roller must cool for 15 min"));

        const L unknown = SerialTransport::classifyLine(QStringLiteral("[ARC] unknown command or bad value: 'XYZ' (type HELP)"));
        QCOMPARE(unknown.kind, L::Kind::Refusal);
        QCOMPARE(unknown.json.value(QStringLiteral("cmd")).toString(), QStringLiteral("?"));

        QCOMPARE(SerialTransport::classifyLine(QStringLiteral("[ARC] settings saved: speed=60%")).kind, L::Kind::Log);
        QCOMPARE(SerialTransport::classifyLine(QStringLiteral("{broken json")).kind, L::Kind::Log);
    }

    void firmwareImageChecks()
    {
        QTemporaryDir dir;
        QVERIFY(dir.isValid());
        auto write = [&](const QString &name, const QByteArray &bytes) {
            QFile f(dir.filePath(name));
            if (f.open(QIODevice::WriteOnly)) f.write(bytes);
            return f.fileName();
        };
        // Not an ESP32 image at all.
        const FirmwareImage elf = FirmwareImage::inspect(write(QStringLiteral("a.elf"), QByteArray("\x7f" "ELF") + QByteArray(512, 0)));
        QVERIFY(!elf.uploadable());

        // A minimal ESP32 image header with the boot banner inside.
        QByteArray img(4096, '\0');
        img[0] = char(0xE9);
        img[12] = 0;  // chip id: ESP32
        img[13] = 0;
        const QByteArray banner = QByteArray("2.3.4") + '\0' + "\n[ARC] Project A.R.C. gantry controller, firmware %s";
        img.replace(1000, banner.size(), banner);
        const FirmwareImage ok = FirmwareImage::inspect(write(QStringLiteral("firmware.bin"), img));
        QVERIFY2(ok.uploadable(), qPrintable(ok.error));
        QVERIFY(ok.arcFirmware);
        QCOMPARE(ok.arcVersion, QStringLiteral("2.3.4"));
        QCOMPARE(ok.chip, QStringLiteral("ESP32"));

        // Built for another chip.
        img[12] = 9;
        QVERIFY(!FirmwareImage::inspect(write(QStringLiteral("s3.bin"), img)).uploadable());

        // Too big for the OTA slot.
        QByteArray big(int(FirmwareImage::kMaxAppSize) + 10, '\0');
        big[0] = char(0xE9);
        QVERIFY(!FirmwareImage::inspect(write(QStringLiteral("big.bin"), big)).uploadable());

        // The real build, when this checkout has one.
        for (const QString &path : AppPaths::firmwareBuildCandidates()) {
            const FirmwareImage real = FirmwareImage::inspect(path);
            QVERIFY2(real.uploadable(), qPrintable(path + QStringLiteral(": ") + real.error));
            QVERIFY(real.arcFirmware);
            QVERIFY(!real.arcVersion.isEmpty());
        }
    }
};

QTEST_GUILESS_MAIN(TestProtocol)
#include "tst_protocol.moc"

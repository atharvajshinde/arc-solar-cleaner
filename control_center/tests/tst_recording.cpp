// Recordings: written, read back, replayed in order, and turned into chart history.

#include <QSignalSpy>
#include <QTemporaryDir>
#include <QtTest>

#include "Recording.h"
#include "ReplayTransport.h"
#include "TelemetryHistory.h"

namespace {

QJsonObject telemetry(const char *state, double pass, int lim = 0)
{
    return QJsonObject{{QStringLiteral("state"), QString::fromLatin1(state)}, {QStringLiteral("v_bat"), 12.0},
                       {QStringLiteral("i_mA"), 800}, {QStringLiteral("p_w"), 9.6}, {QStringLiteral("pass_mm"), pass},
                       {QStringLiteral("lim"), lim}};
}

QString writeSample(const QString &path)
{
    RecordingWriter w;
    QString err;
    if (!w.open(path, QJsonObject{{QStringLiteral("robot"), QStringLiteral("Test rig")}}, &err)) return err;
    const qint64 t0 = 1764150000000;
    w.writeFrame(t0, telemetry("IDLE", 0, 2));
    w.writeCommand(t0 + 50, QStringLiteral("START_CLEAN"));
    w.writeFrame(t0 + 100, telemetry("ADVANCE_CLEANING", 0));
    w.writeFrame(t0 + 200, telemetry("ADVANCE_CLEANING", 15));
    w.writeText(t0 + 250, QStringLiteral("[ARC] a log line"));
    w.writeFrame(t0 + 6000, telemetry("ADVANCE_CLEANING", 900));  // after a quiet gap
    w.writeFrame(t0 + 6100, telemetry("EDGE_REVERSAL", 905, 1));
    w.close();
    return {};
}

}  // namespace

class TestRecording : public QObject
{
    Q_OBJECT

private Q_SLOTS:
    void roundTrip()
    {
        QTemporaryDir dir;
        const QString path = dir.filePath(QStringLiteral("r.jsonl"));
        QCOMPARE(writeSample(path), QString());
        QString err;
        const auto rec = loadRecording(path, &err);
        QVERIFY2(rec.has_value(), qPrintable(err));
        QCOMPARE(rec->header.value(QStringLiteral("robot")).toString(), QStringLiteral("Test rig"));
        QCOMPARE(rec->header.value(QStringLiteral("format")).toString(), QStringLiteral("arc-recording"));
        QCOMPARE(rec->frames, 5);
        QCOMPARE(rec->entries.size(), 7);
        QCOMPARE(rec->durationMs(), 6100);
        QCOMPARE(rec->entries.at(1).kind, RecordedEntry::Kind::Command);
        QCOMPARE(rec->entries.at(1).text, QStringLiteral("START_CLEAN"));
    }

    void rejectsForeignFiles()
    {
        QTemporaryDir dir;
        QFile f(dir.filePath(QStringLiteral("x.jsonl")));
        QVERIFY(f.open(QIODevice::WriteOnly));
        f.write("{\"hello\":1}\n");
        f.close();
        QString err;
        QVERIFY(!loadRecording(f.fileName(), &err).has_value());
        QVERIFY(!err.isEmpty());
        QVERIFY(!loadRecording(dir.filePath(QStringLiteral("missing.jsonl")), &err).has_value());
    }

    void historyFromRecording()
    {
        QTemporaryDir dir;
        const QString path = dir.filePath(QStringLiteral("r.jsonl"));
        writeSample(path);
        const auto rec = loadRecording(path);
        TelemetryHistory h;
        h.loadRecording(*rec, 1000);
        QCOMPARE(h.size(), 5);
        QCOMPARE(h.at(0).state, RobotState::Idle);
        QCOMPARE(h.at(3).posMm, 900.0f);  // home seen first, so the position is known
        const QList<StateSpan> spans = h.spans(h.firstTime(), h.lastTime());
        QVERIFY(spans.size() >= 3);
        QCOMPARE(spans.first().state, RobotState::Idle);
        QCOMPARE(h.nearest(h.firstTime() + 160), 2);
    }

    void replayEmitsInOrderAndSkipsGaps()
    {
        QTemporaryDir dir;
        const QString path = dir.filePath(QStringLiteral("r.jsonl"));
        writeSample(path);
        ReplayTransport r(path);
        QSignalSpy frames(&r, &Transport::jsonReceived);
        QSignalSpy texts(&r, &Transport::textReceived);
        QSignalSpy done(&r, &ReplayTransport::finished);
        r.setSpeed(4);
        r.open();
        QVERIFY(r.isOpen());
        QVERIFY(!r.canSendCommands());
        // 6.1 s of recording at 4x with the 5.8 s gap skipped: well under 2 s.
        QVERIFY(done.wait(2500));
        QCOMPARE(frames.size(), 5);
        QCOMPARE(texts.size(), 2);
        qint64 last = 0;
        for (const auto &args : frames) {
            const qint64 t = args.at(1).toLongLong();
            QVERIFY(t >= last);
            last = t;
        }
        QCOMPARE(frames.last().at(0).toJsonObject().value(QStringLiteral("state")).toString(), QStringLiteral("EDGE_REVERSAL"));
    }

    void seekBackResetsHistory()
    {
        QTemporaryDir dir;
        const QString path = dir.filePath(QStringLiteral("r.jsonl"));
        writeSample(path);
        ReplayTransport r(path);
        r.open();
        r.pause();
        QSignalSpy reset(&r, &Transport::historyReset);
        QSignalSpy frames(&r, &Transport::jsonReceived);
        r.seek(6100);
        QCOMPARE(reset.size(), 0);
        QCOMPARE(frames.size(), 5);
        r.seek(150);
        QCOMPARE(reset.size(), 1);
        QCOMPARE(frames.size(), 7);  // replayed again from the start up to 150 ms
    }
};

QTEST_GUILESS_MAIN(TestRecording)
#include "tst_recording.moc"

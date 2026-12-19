// GUI smoke test: the real main window against the built-in simulator, every
// page drawn with live data, a cleaning run driven from the toolbar actions and
// its PDF report written.

#include <QAction>
#include <QSettings>
#include <QSignalSpy>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QtTest>

#include "AppContext.h"
#include "Commissioning.h"
#include "MainWindow.h"
#include "Recording.h"
#include "ReportBuilder.h"
#include "RobotConnection.h"
#include "RobotModel.h"
#include "SessionRecorder.h"
#include "SessionStore.h"
#include "SimHost.h"

namespace {

const QStringList kPages = {QStringLiteral("overview"),  QStringLiteral("telemetry"), QStringLiteral("program"),
                            QStringLiteral("sessions"),  QStringLiteral("journal"),   QStringLiteral("console"),
                            QStringLiteral("commissioning"), QStringLiteral("firmware"), QStringLiteral("simulator")};

bool isPdf(const QString &path, qint64 minBytes)
{
    QFile f(path);
    return f.open(QIODevice::ReadOnly) && f.size() >= minBytes && f.read(5) == "%PDF-";
}

}  // namespace

class TestUi : public QObject
{
    Q_OBJECT

private Q_SLOTS:
    void initTestCase()
    {
        QStandardPaths::setTestModeEnabled(true);  // keeps settings and runs away from the real ones
        QCoreApplication::setOrganizationName(QStringLiteral("ProjectARC-test"));
        QCoreApplication::setApplicationName(QStringLiteral("arc-control-center-test"));
        QDir(QStandardPaths::writableLocation(QStandardPaths::AppDataLocation)).removeRecursively();
        QSettings s;
        s.clear();
        // No desktop side effects from a test run.
        s.setValue(QStringLiteral("ui/notifications"), false);
        s.setValue(QStringLiteral("ui/inhibitSleep"), false);
        s.setValue(QStringLiteral("ui/showTray"), false);
        s.setValue(QStringLiteral("ui/confirmStart"), false);
    }

    void cleaningRunFromTheToolbar()
    {
        MainWindow::LaunchOptions o;
        o.simulator = true;
        MainWindow w(o);
        w.resize(1280, 860);
        w.show();
        AppContext *ctx = w.context();
        QVERIFY(!ctx->settings.confirmStart);
        QTRY_VERIFY_WITH_TIMEOUT(ctx->link->isLive(), 10000);
        QCOMPARE(ctx->link->target().kind, ConnectionTarget::Kind::Simulator);
        ctx->sim->setWarp(6);
        QTRY_VERIFY_WITH_TIMEOUT(ctx->actStart->isEnabled(), 5000);
        QVERIFY(!ctx->actPause->isEnabled());
        QVERIFY(ctx->actStop->isEnabled());

        for (const QString &page : kPages) {
            w.showPage(page);
            QVERIFY(!w.grab().isNull());
        }

        QSignalSpy finished(ctx->recorder, &SessionRecorder::sessionFinished);
        ctx->actStart->trigger();
        QTRY_COMPARE_WITH_TIMEOUT(ctx->model->state(), RobotState::Advance, 5000);
        QTRY_VERIFY_WITH_TIMEOUT(ctx->actPause->isEnabled(), 2000);
        QTRY_COMPARE_WITH_TIMEOUT(finished.size(), 1, 30000);
        const SessionSummary s = finished.first().first().value<SessionSummary>();
        QCOMPARE(s.result, SessionSummary::Result::Completed);
        QCOMPARE(ctx->sessions->count(), 1);
        QVERIFY(ctx->model->position().strokeMeasured());

        // Every page again, now with a run's worth of data.
        for (const QString &page : kPages) {
            w.showPage(page);
            QVERIFY(!w.grab().isNull());
        }

        // The PDF report for that run.
        QTemporaryDir dir;
        const auto rec = loadRecording(ctx->sessions->recordingPath(s));
        QVERIFY(rec.has_value());
        const QString pdf = dir.filePath(QStringLiteral("run.pdf"));
        QString err;
        QVERIFY2(ReportBuilder::writeSessionPdf(pdf, s, &*rec, &err), qPrintable(err));
        QVERIFY(isPdf(pdf, 20000));

        // Pause, resume and stop from the actions the toolbar and Esc use.
        ctx->actStart->trigger();
        QTRY_COMPARE_WITH_TIMEOUT(ctx->model->state(), RobotState::Advance, 5000);
        ctx->actPause->trigger();
        QTRY_COMPARE_WITH_TIMEOUT(ctx->model->state(), RobotState::Paused, 3000);
        QTRY_COMPARE_WITH_TIMEOUT(ctx->actStart->text(), QStringLiteral("Resume"), 2000);
        ctx->actStop->trigger();
        QTRY_COMPARE_WITH_TIMEOUT(ctx->model->state(), RobotState::Idle, 3000);
        w.close();
    }

    void commissioningRecordPdf()
    {
        RobotConnection link;
        RobotModel model;
        Commissioning c(&link, &model);
        c.confirm(QStringLiteral("ota"), true);
        QTemporaryDir dir;
        const QString pdf = dir.filePath(QStringLiteral("commissioning.pdf"));
        QString err;
        QVERIFY2(ReportBuilder::writeHtmlPdf(pdf, QStringLiteral("A.R.C. commissioning record"),
                                             c.reportHtml(QStringLiteral("Bench unit")), &err),
                 qPrintable(err));
        QVERIFY(isPdf(pdf, 2000));
    }
};

QTEST_MAIN(TestUi)
#include "tst_ui.moc"

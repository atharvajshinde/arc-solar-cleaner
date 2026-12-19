// A.R.C. Control Center: Qt 6 operator station for the A.R.C. PV-cleaning robot.

#include <QApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QIcon>
#include <QStyleFactory>
#include <QTimer>

#include "AppInfo.h"
#include "MainWindow.h"
#include "Theme.h"

int main(int argc, char *argv[])
{
    if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "wayland;xcb");

    QApplication app(argc, argv);
    QApplication::setOrganizationName(QStringLiteral("ProjectARC"));
    QApplication::setOrganizationDomain(QStringLiteral("projectarc.local"));
    QApplication::setApplicationName(QStringLiteral("arc-control-center"));
    QApplication::setApplicationDisplayName(AppInfo::displayName());
    QApplication::setApplicationVersion(AppInfo::version());
    QApplication::setDesktopFileName(AppInfo::appId());
    QApplication::setWindowIcon(Theme::appIcon());

    QCommandLineParser cli;
    cli.setApplicationDescription(QStringLiteral("Operator station for the A.R.C. PV-panel cleaning robot."));
    cli.addHelpOption();
    cli.addVersionOption();
    const QCommandLineOption hostOpt(QStringLiteral("host"), QStringLiteral("Connect over Wi-Fi to this address (host[:port])."),
                                     QStringLiteral("address"));
    const QCommandLineOption serialOpt(QStringLiteral("serial"), QStringLiteral("Connect over this USB serial device."),
                                       QStringLiteral("device"));
    const QCommandLineOption simOpt(QStringLiteral("sim"), QStringLiteral("Start the built-in simulator and connect to it."));
    const QCommandLineOption replayOpt(QStringLiteral("replay"), QStringLiteral("Replay a recording (.jsonl)."),
                                       QStringLiteral("file"));
    const QCommandLineOption noConnectOpt(QStringLiteral("no-connect"), QStringLiteral("Do not connect at start-up."));
    const QCommandLineOption pageOpt(QStringLiteral("page"),
                                     QStringLiteral("Open on a page: overview, telemetry, program, sessions, journal, "
                                                    "console, commissioning, firmware, simulator."),
                                     QStringLiteral("page"));
    QCommandLineOption shotOpt(QStringLiteral("screenshot"), QStringLiteral("Save a picture of the window and quit."),
                               QStringLiteral("file.png"));
    shotOpt.setFlags(QCommandLineOption::HiddenFromHelp);
    QCommandLineOption shotDelayOpt(QStringLiteral("screenshot-delay"), QStringLiteral("Milliseconds before the picture."),
                                    QStringLiteral("ms"), QStringLiteral("4000"));
    shotDelayOpt.setFlags(QCommandLineOption::HiddenFromHelp);
    QCommandLineOption sizeOpt(QStringLiteral("size"), QStringLiteral("Window size, WxH."), QStringLiteral("WxH"));
    sizeOpt.setFlags(QCommandLineOption::HiddenFromHelp);
    QCommandLineOption darkOpt(QStringLiteral("dark-preview"), QStringLiteral("Breeze Dark colours (for checking the UI)."));
    darkOpt.setFlags(QCommandLineOption::HiddenFromHelp);
    cli.addOptions({hostOpt, serialOpt, simOpt, replayOpt, noConnectOpt, pageOpt, shotOpt, shotDelayOpt, sizeOpt, darkOpt});
    cli.addPositionalArgument(QStringLiteral("recording"), QStringLiteral("A recording to replay (optional)."), QStringLiteral("[file]"));
    cli.process(app);

    // Breeze where it is installed, so the custom widgets match the desktop.
    if (QStyleFactory::keys().contains(QStringLiteral("Breeze"), Qt::CaseInsensitive) &&
        QApplication::platformName() != QLatin1String("offscreen")) {
        QApplication::setStyle(QStyleFactory::create(QStringLiteral("Breeze")));
    }
    if (cli.isSet(darkOpt)) {
        // Breeze Dark's main colours.
        QPalette p;
        const QColor window(0x20, 0x23, 0x26), base(0x14, 0x16, 0x18), text(0xfc, 0xfc, 0xfc), button(0x29, 0x2c, 0x30);
        p.setColor(QPalette::Window, window);
        p.setColor(QPalette::WindowText, text);
        p.setColor(QPalette::Base, base);
        p.setColor(QPalette::AlternateBase, QColor(0x1d, 0x1f, 0x22));
        p.setColor(QPalette::Text, text);
        p.setColor(QPalette::Button, button);
        p.setColor(QPalette::ButtonText, text);
        p.setColor(QPalette::Highlight, QColor(0x3d, 0xae, 0xe9));
        p.setColor(QPalette::HighlightedText, text);
        p.setColor(QPalette::ToolTipBase, window);
        p.setColor(QPalette::ToolTipText, text);
        p.setColor(QPalette::PlaceholderText, QColor(0xa1, 0xa9, 0xb1));
        p.setColor(QPalette::Mid, QColor(0x4d, 0x53, 0x59));
        p.setColor(QPalette::Disabled, QPalette::WindowText, QColor(0x6e, 0x74, 0x7a));
        p.setColor(QPalette::Disabled, QPalette::Text, QColor(0x6e, 0x74, 0x7a));
        p.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(0x6e, 0x74, 0x7a));
        QApplication::setPalette(p);
    }
    Theme::ensureIconTheme();

    MainWindow::LaunchOptions o;
    o.host = cli.value(hostOpt);
    o.serial = cli.value(serialOpt);
    o.simulator = cli.isSet(simOpt);
    o.replay = cli.value(replayOpt);
    if (o.replay.isEmpty() && !cli.positionalArguments().isEmpty()) o.replay = cli.positionalArguments().first();
    o.noConnect = cli.isSet(noConnectOpt);
    o.page = cli.value(pageOpt);

    MainWindow window(o);
    if (cli.isSet(sizeOpt)) {
        const QStringList wh = cli.value(sizeOpt).split(QLatin1Char('x'));
        if (wh.size() == 2) window.resize(wh[0].toInt(), wh[1].toInt());
    }
    window.show();

    if (cli.isSet(shotOpt)) {
        // A path ending in '/' captures every page into that folder (documentation, visual checks).
        const QString path = cli.value(shotOpt);
        QTimer::singleShot(cli.value(shotDelayOpt).toInt(), &window, [&window, path]() {
            if (!path.endsWith(QLatin1Char('/'))) {
                window.grab().save(path);
                window.close();
                QCoreApplication::quit();
                return;
            }
            QDir().mkpath(path);
            const QStringList pages = {QStringLiteral("overview"), QStringLiteral("telemetry"), QStringLiteral("program"),
                                       QStringLiteral("sessions"), QStringLiteral("journal"), QStringLiteral("console"),
                                       QStringLiteral("commissioning"), QStringLiteral("firmware"), QStringLiteral("simulator")};
            for (int i = 0; i < pages.size(); ++i) {
                QTimer::singleShot(i * 700, &window, [&window, path, page = pages[i], last = i + 1 == pages.size()]() {
                    window.showPage(page);
                    QTimer::singleShot(350, &window, [&window, path, page, last]() {
                        window.grab().save(path + page + QStringLiteral(".png"));
                        if (last) {
                            window.close();
                            QCoreApplication::quit();
                        }
                    });
                });
            }
        });
    }
    return app.exec();
}

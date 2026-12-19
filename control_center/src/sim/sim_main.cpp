// arc-robot-sim: a virtual A.R.C. robot on the network.
//
// Runs the firmware's own GantryController against the carriage model and serves
// the same endpoints as the ESP32 (ws://<addr>:<port>/ws, /health, /update).
//
//   arc-robot-sim                        # 127.0.0.1:8765
//   arc-robot-sim --bind 0.0.0.0 --port 8080 --rail 1.5 --warp 10
//   arc-control-center --host 127.0.0.1:8765

#include <QCommandLineParser>
#include <QCoreApplication>
#include <QTextStream>

#include <csignal>

#include "AppInfo.h"
#include "SimServer.h"

int main(int argc, char *argv[])
{
    QCoreApplication app(argc, argv);
    QCoreApplication::setApplicationName(QStringLiteral("arc-robot-sim"));
    QCoreApplication::setApplicationVersion(AppInfo::version());

    QCommandLineParser cli;
    cli.setApplicationDescription(QStringLiteral("Simulated A.R.C. robot (firmware %1 logic).").arg(QStringLiteral(ARC_FW_VERSION)));
    cli.addHelpOption();
    cli.addVersionOption();
    const QCommandLineOption bindOpt(QStringLiteral("bind"), QStringLiteral("Address to listen on."), QStringLiteral("addr"),
                                     QStringLiteral("127.0.0.1"));
    const QCommandLineOption portOpt(QStringLiteral("port"), QStringLiteral("TCP port."), QStringLiteral("port"),
                                     QStringLiteral("8765"));
    const QCommandLineOption railOpt(QStringLiteral("rail"), QStringLiteral("Rail length between the end-stops, m."),
                                     QStringLiteral("m"), QStringLiteral("1.0"));
    const QCommandLineOption warpOpt(QStringLiteral("warp"), QStringLiteral("Run the robot this many times faster than real time."),
                                     QStringLiteral("x"), QStringLiteral("1"));
    const QCommandLineOption socOpt(QStringLiteral("battery"), QStringLiteral("Starting state of charge, 0–100 %."),
                                    QStringLiteral("pct"), QStringLiteral("88"));
    const QCommandLineOption quietOpt(QStringLiteral("quiet"), QStringLiteral("Do not print the robot's log."));
    cli.addOptions({bindOpt, portOpt, railOpt, warpOpt, socOpt, quietOpt});
    cli.process(app);

    SimServer::Options o;
    o.bind = QHostAddress(cli.value(bindOpt));
    o.port = quint16(cli.value(portOpt).toUInt());
    o.railM = cli.value(railOpt).toDouble();
    o.warp = cli.value(warpOpt).toDouble();

    SimServer server;
    QTextStream out(stdout);
    if (!cli.isSet(quietOpt)) {
        QObject::connect(&server, &SimServer::logMessage, &server, [&out](const QString &line) {
            out << line << Qt::endl;
        });
    }
    server.setBatterySoc(cli.value(socOpt).toDouble() / 100.0);
    if (!server.start(o)) {
        QTextStream(stderr) << "arc-robot-sim: cannot listen on " << cli.value(bindOpt) << ':' << o.port << ": "
                            << server.errorString() << Qt::endl;
        return 1;
    }
    std::signal(SIGINT, [](int) { QCoreApplication::quit(); });
    std::signal(SIGTERM, [](int) { QCoreApplication::quit(); });
    return app.exec();
}

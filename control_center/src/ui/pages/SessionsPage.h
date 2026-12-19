#pragma once

#include <QElapsedTimer>
#include <QWidget>

#include <memory>

class AppContext;
class QLabel;
class QPushButton;
class QTableView;
class QTextBrowser;
class StripChart;
class TelemetryHistory;
struct SessionSummary;

// Every cleaning run saved on this computer: what happened, charts, PDF report, replay.
class SessionsPage : public QWidget
{
    Q_OBJECT
public:
    explicit SessionsPage(AppContext *ctx, QWidget *parent = nullptr);

Q_SIGNALS:
    void replayRequested(const QString &recordingPath);

private:
    void showSelected();
    void exportPdf();
    void deleteSelected();
    void updateTotals();
    const SessionSummary *selected() const;

    AppContext *m_ctx;
    QTableView *m_table = nullptr;
    QLabel *m_totals = nullptr;
    QTextBrowser *m_detail = nullptr;
    StripChart *m_chart = nullptr;
    TelemetryHistory *m_history = nullptr;
    QPushButton *m_pdf = nullptr;
    QPushButton *m_replay = nullptr;
    QPushButton *m_delete = nullptr;
    QPushButton *m_folder = nullptr;
    double m_scale = 1.0;
    QString m_shownId;
    QElapsedTimer m_reloadClock;
};

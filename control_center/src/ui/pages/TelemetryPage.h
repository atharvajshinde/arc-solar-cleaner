#pragma once

#include <QList>
#include <QWidget>

#include "widgets/StripChart.h"

class AppContext;
class QButtonGroup;
class QCheckBox;
class QLabel;
class QToolButton;

// Full charts of everything the robot reports, with its state shaded behind.
class TelemetryPage : public QWidget
{
    Q_OBJECT
public:
    explicit TelemetryPage(AppContext *ctx, QWidget *parent = nullptr);

    // The lanes used here and in reports. scale converts firmware mm to real mm.
    static QList<ChartLane> standardLanes(const double *scale);

private:
    void exportCsv();
    void savePng();
    void updateSummary();

    AppContext *m_ctx;
    StripChart *m_chart = nullptr;
    QButtonGroup *m_windows = nullptr;
    QToolButton *m_live = nullptr;
    QLabel *m_summary = nullptr;
    QList<QCheckBox *> m_laneToggles;
    double m_scale = 1.0;
};

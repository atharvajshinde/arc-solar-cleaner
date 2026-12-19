#pragma once

#include <QTimer>
#include <QWidget>

class AppContext;
class Card;
class GantryView;
class MetricTile;
class QComboBox;
class QLabel;
class QPushButton;
class QSlider;
class QSpinBox;
class QVBoxLayout;
class StateBanner;
class StripChart;
struct Telemetry;

// Everything needed to run the robot, on one screen.
class OverviewPage : public QWidget
{
    Q_OBJECT
public:
    explicit OverviewPage(AppContext *ctx, QWidget *parent = nullptr);

private:
    QWidget *buildControls();
    QWidget *buildSetpoints();
    QWidget *buildAlerts();
    QWidget *buildMiniChart();

    void refresh();
    void refreshAlerts();
    void refreshSetpointReadback();
    void onSetpointsReported(int speed, int blower, int travelMax);
    void sendSpeed();
    void sendBlower();
    void applyTravelLimit(int mm);

    AppContext *m_ctx;
    StateBanner *m_banner = nullptr;
    GantryView *m_gantry = nullptr;
    MetricTile *m_battery = nullptr;
    MetricTile *m_current = nullptr;
    MetricTile *m_power = nullptr;
    MetricTile *m_speed = nullptr;
    MetricTile *m_skew = nullptr;
    MetricTile *m_duty = nullptr;

    QPushButton *m_btnStart = nullptr;
    QPushButton *m_btnPause = nullptr;
    QPushButton *m_btnStop = nullptr;
    QLabel *m_blocker = nullptr;
    QLabel *m_programLine = nullptr;

    QSlider *m_speedSlider = nullptr;
    QSpinBox *m_speedSpin = nullptr;
    QLabel *m_speedMps = nullptr;
    QSlider *m_blowerSlider = nullptr;
    QSpinBox *m_blowerSpin = nullptr;
    QSpinBox *m_travelSpin = nullptr;
    QPushButton *m_travelApply = nullptr;
    QLabel *m_travelHint = nullptr;
    QPushButton *m_travelUse = nullptr;
    QLabel *m_readback = nullptr;
    QComboBox *m_presets = nullptr;
    QTimer m_speedDebounce;
    QTimer m_blowerDebounce;
    bool m_setpointsInitialised = false;
    int m_pendingSpeed = -1;
    int m_pendingBlower = -1;

    Card *m_alertsCard = nullptr;
    QVBoxLayout *m_alertRows = nullptr;
    QPushButton *m_clearFaults = nullptr;
    int m_alertKey = -1;

    StripChart *m_chart = nullptr;
    QTimer m_clock;
};

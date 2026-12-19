#pragma once

#include <QWidget>

#include "SimRobot.h"

class AppContext;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QPlainTextEdit;
class QPushButton;
class QSlider;
struct SimStatus;

// The built-in simulator: start it, break things on purpose, watch how the
// robot (the real firmware logic) and the Control Center react.
class SimulatorPage : public QWidget
{
    Q_OBJECT
public:
    explicit SimulatorPage(AppContext *ctx, QWidget *parent = nullptr);

Q_SIGNALS:
    void connectRequested();

private:
    void pushFaults();
    void onStatus(const SimStatus &s);
    void refreshRunning();

    AppContext *m_ctx;
    QLabel *m_intro = nullptr;
    QPushButton *m_startBtn = nullptr;
    QWidget *m_controls = nullptr;
    QLabel *m_truth = nullptr;
    QComboBox *m_warp = nullptr;
    QSlider *m_battery = nullptr;
    QLabel *m_batteryLabel = nullptr;
    QCheckBox *m_drain = nullptr;
    QDoubleSpinBox *m_rail = nullptr;
    QList<QCheckBox *> m_faultBoxes;
    QSlider *m_drag = nullptr;
    QLabel *m_dragLabel = nullptr;
    QSlider *m_load = nullptr;
    QLabel *m_loadLabel = nullptr;
    QCheckBox *m_updateFails = nullptr;
    QPlainTextEdit *m_log = nullptr;
    SimFaults m_faults;
    bool m_batteryDragging = false;
};

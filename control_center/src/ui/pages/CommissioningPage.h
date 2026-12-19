#pragma once

#include <QWidget>

class AppContext;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QVBoxLayout;

// Bench bring-up: the checklist that ticks itself off, distance calibration and
// the travel-limit helper.
class CommissioningPage : public QWidget
{
    Q_OBJECT
public:
    explicit CommissioningPage(AppContext *ctx, QWidget *parent = nullptr);

private:
    QWidget *buildChecklist();
    QWidget *buildCalibration();
    QWidget *buildTravel();
    void rebuildSteps();
    void refreshCalibration();
    void refreshTravel();
    void exportRecord();
    void saveScale(double scale, const QString &how);

    AppContext *m_ctx;
    QVBoxLayout *m_steps = nullptr;
    QLabel *m_progress = nullptr;

    QPushButton *m_measureBtn = nullptr;
    QLabel *m_measured = nullptr;
    QDoubleSpinBox *m_realDistance = nullptr;
    QPushButton *m_saveMeasured = nullptr;
    QLabel *m_strokeInfo = nullptr;
    QDoubleSpinBox *m_realStroke = nullptr;
    QPushButton *m_saveStroke = nullptr;
    QLabel *m_scaleInfo = nullptr;
    QLabel *m_firmwareHint = nullptr;

    QLabel *m_travelInfo = nullptr;
    QPushButton *m_travelApply = nullptr;
};

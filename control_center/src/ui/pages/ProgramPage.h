#pragma once

#include <QWidget>

class AppContext;
class QCheckBox;
class QDateTimeEdit;
class QLabel;
class QListWidget;
class QProgressBar;
class QPushButton;
class QSpinBox;
struct CleaningProgram;

// Multi-pass cleaning jobs: "clean three times at 06:00, waiting out the
// roller's thermal rest in between".
class ProgramPage : public QWidget
{
    Q_OBJECT
public:
    explicit ProgramPage(AppContext *ctx, QWidget *parent = nullptr);

private:
    CleaningProgram programFromForm() const;
    void updateEstimate();
    void updateStatus();
    void start();

    AppContext *m_ctx;
    QSpinBox *m_cycles = nullptr;
    QCheckBox *m_atTime = nullptr;
    QDateTimeEdit *m_when = nullptr;
    QCheckBox *m_waitRest = nullptr;
    QCheckBox *m_applySet = nullptr;
    QSpinBox *m_speed = nullptr;
    QSpinBox *m_blower = nullptr;
    QLabel *m_estimate = nullptr;
    QPushButton *m_run = nullptr;
    QPushButton *m_abort = nullptr;
    QLabel *m_phase = nullptr;
    QLabel *m_status = nullptr;
    QProgressBar *m_progress = nullptr;
    QLabel *m_next = nullptr;
    QListWidget *m_log = nullptr;
};

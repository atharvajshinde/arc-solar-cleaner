#pragma once

#include <QDialog>

#include "RobotProfile.h"

class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QPlainTextEdit;
class QSpinBox;
class QStackedWidget;

// Edits one robot: name, how to reach it, rail geometry and calibration.
class ProfileDialog : public QDialog
{
    Q_OBJECT
public:
    explicit ProfileDialog(const RobotProfile &profile, QWidget *parent = nullptr);
    RobotProfile profile() const;

private:
    RobotProfile m_p;
    QLineEdit *m_name = nullptr;
    QComboBox *m_link = nullptr;
    QStackedWidget *m_linkPages = nullptr;
    QLineEdit *m_host = nullptr;
    QComboBox *m_device = nullptr;
    QDoubleSpinBox *m_rail = nullptr;
    QDoubleSpinBox *m_stroke = nullptr;
    QDoubleSpinBox *m_scale = nullptr;
    QSpinBox *m_battery = nullptr;
    QPlainTextEdit *m_notes = nullptr;
};

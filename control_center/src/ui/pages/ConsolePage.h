#pragma once

#include <QJsonObject>
#include <QStringList>
#include <QTimer>
#include <QWidget>

class AppContext;
class QCheckBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QTreeWidget;

// The raw link: commands typed by hand (checked against the firmware's own
// parser rules before they are sent), the robot's replies and log lines, and an
// inspector for the latest telemetry frame.
class ConsolePage : public QWidget
{
    Q_OBJECT
public:
    explicit ConsolePage(AppContext *ctx, QWidget *parent = nullptr);

protected:
    bool eventFilter(QObject *watched, QEvent *event) override;

private:
    void append(const QString &text, const QColor &color = QColor(), bool bold = false);
    void sendTyped();
    void validate();
    void updateInspector();

    AppContext *m_ctx;
    QPlainTextEdit *m_out = nullptr;
    QLineEdit *m_input = nullptr;
    QLabel *m_check = nullptr;
    QPushButton *m_send = nullptr;
    QCheckBox *m_showFrames = nullptr;
    QCheckBox *m_showLog = nullptr;
    QTreeWidget *m_inspector = nullptr;
    QStringList m_historyLines;
    int m_historyPos = -1;
    QJsonObject m_lastFrame;
    qint64 m_lastFrameShown = 0;
    QTimer m_inspectTimer;
    bool m_frameDirty = false;
};

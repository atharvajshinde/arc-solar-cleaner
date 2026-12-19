#pragma once

#include <QWidget>

#include "Theme.h"

// A rounded status chip with a coloured dot: "● Live · 10 Hz · 12 ms".
class StatusPill : public QWidget
{
    Q_OBJECT
public:
    explicit StatusPill(QWidget *parent = nullptr);

    void setStatus(const QString &text, Theme::Tone tone, bool pulse = false);
    QSize sizeHint() const override;

protected:
    void paintEvent(QPaintEvent *event) override;
    void timerEvent(QTimerEvent *event) override;

private:
    QString m_text;
    Theme::Tone m_tone = Theme::Tone::Muted;
    bool m_pulse = false;
    int m_timer = 0;
    int m_phase = 0;
};

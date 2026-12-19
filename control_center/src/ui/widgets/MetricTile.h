#pragma once

#include <QList>
#include <QWidget>

#include "Theme.h"

// One live number with its label, unit, a short caption and an optional bar
// that shows where the value sits against the robot's limits.
class MetricTile : public QWidget
{
    Q_OBJECT
public:
    struct Mark {
        double fraction;    // 0..1 along the bar
        Theme::Tone tone;
    };

    explicit MetricTile(const QString &title, QWidget *parent = nullptr);

    void setValue(const QString &value, const QString &unit = QString());
    void setCaption(const QString &caption);
    void setTone(Theme::Tone tone);
    // fraction < 0 hides the bar.
    void setBar(double fraction, const QList<Mark> &marks = {});
    void setInactive(bool inactive);

    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QString m_title;
    QString m_value = QStringLiteral("–");
    QString m_unit;
    QString m_caption;
    Theme::Tone m_tone = Theme::Tone::Neutral;
    double m_bar = -1;
    QList<Mark> m_marks;
    bool m_inactive = true;
};

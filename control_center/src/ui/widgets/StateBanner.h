#pragma once

#include <QStringList>
#include <QWidget>

#include "Protocol.h"

// The big "what is the robot doing" strip at the top of the Overview.
class StateBanner : public QWidget
{
    Q_OBJECT
public:
    explicit StateBanner(QWidget *parent = nullptr);

    void setState(RobotState state, const QString &title, const QString &description);
    void setElapsed(const QString &text);
    void setChips(const QStringList &chips);
    void setStale(bool stale, const QString &why = QString());

    QSize sizeHint() const override;
    QSize minimumSizeHint() const override;

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    RobotState m_state = RobotState::Unknown;
    QString m_title;
    QString m_description;
    QString m_elapsed;
    QStringList m_chips;
    bool m_stale = false;
    QString m_staleWhy;
};

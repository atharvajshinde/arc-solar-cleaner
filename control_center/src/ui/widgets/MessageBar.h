#pragma once

#include <QFrame>

#include <functional>

#include "Theme.h"

class QHBoxLayout;
class QLabel;
class QToolButton;

// An inline notice in the style of KDE's KMessageWidget: coloured, with an
// icon, wrapped text, optional action buttons and a close button.
class MessageBar : public QFrame
{
    Q_OBJECT
public:
    explicit MessageBar(QWidget *parent = nullptr);

    void showMessage(const QString &text, Theme::Tone tone, bool closable = true);
    void clearActions();
    QToolButton *addAction(const QString &text, const std::function<void()> &onClick);
    QString text() const;
    Theme::Tone tone() const { return m_tone; }

Q_SIGNALS:
    void closed();

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QLabel *m_icon = nullptr;
    QLabel *m_text = nullptr;
    QHBoxLayout *m_actions = nullptr;
    QToolButton *m_close = nullptr;
    Theme::Tone m_tone = Theme::Tone::Info;
};

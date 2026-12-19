#pragma once

#include <QFrame>

class QBoxLayout;
class QHBoxLayout;
class QLabel;
class QVBoxLayout;

// A titled panel with a soft border, the building block of every page.
class Card : public QFrame
{
    Q_OBJECT
public:
    explicit Card(const QString &title = QString(), QWidget *parent = nullptr);

    void setTitle(const QString &title);
    void setSubtitle(const QString &subtitle);
    QVBoxLayout *body() const { return m_body; }
    // Widgets placed at the right end of the title row (buttons, chips).
    QHBoxLayout *headerTrailing() const { return m_trailing; }

protected:
    void paintEvent(QPaintEvent *event) override;

private:
    QLabel *m_title = nullptr;
    QLabel *m_subtitle = nullptr;
    QVBoxLayout *m_body = nullptr;
    QHBoxLayout *m_trailing = nullptr;
};

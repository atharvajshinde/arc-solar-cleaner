#pragma once

#include <QWidget>

class AppContext;
class JournalFilter;
class QComboBox;
class QLineEdit;
class QTableView;

// Everything that happened, filterable and searchable.
class JournalPage : public QWidget
{
    Q_OBJECT
public:
    explicit JournalPage(AppContext *ctx, QWidget *parent = nullptr);

private:
    AppContext *m_ctx;
    QTableView *m_table = nullptr;
    JournalFilter *m_filter = nullptr;
    QComboBox *m_kind = nullptr;
    QLineEdit *m_search = nullptr;
    bool m_follow = true;
};

#pragma once
#include <QPair>
#include <QVector>
#include <QWidget>

class QAction;
class QHBoxLayout;
class QStackedWidget;
class QTabBar;

// One tab's strip: captioned sections separated by thin vertical lines.
class ToolstripPage : public QWidget {
    Q_OBJECT
public:
    explicit ToolstripPage(QWidget* parent = nullptr);
    void beginSection(const QString& caption);
    void addButton(QAction* action);  // large button: 24 px icon above the text
    // small labelled controls, stacked. Returns the form, so that a whole form (labels too) can be hidden.
    QWidget* addForm(const QVector<QPair<QString, QWidget*>>& rows);

private:
    QHBoxLayout* pageLayout_;
    QHBoxLayout* content_ = nullptr;
};

// MATLAB style toolstrip: row of tabs, the selected tab shows a 90 px strip.
class Toolstrip : public QWidget {
    Q_OBJECT
public:
    explicit Toolstrip(QWidget* parent = nullptr);
    ToolstripPage* addTab(const QString& name);
    bool setCurrentTab(const QString& name);  // case-insensitive

private:
    QTabBar* bar_;
    QStackedWidget* stack_;
};

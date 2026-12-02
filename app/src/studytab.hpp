#pragma once
#include "study.hpp"

#include <QWidget>

// One centre tab for a study: first line (what it ran on), stacked plots, read-out table, and for a
// bench campaign or a shadow run the report text and the per-signal table.
class StudyTab : public QWidget {
    Q_OBJECT
public:
    explicit StudyTab(const StudyResult& r, QWidget* parent = nullptr);
    const StudyResult& result() const { return result_; }
    const QVector<PlotWidget*>& plots() const { return plots_; }

private:
    StudyResult result_;
    QVector<PlotWidget*> plots_;
};

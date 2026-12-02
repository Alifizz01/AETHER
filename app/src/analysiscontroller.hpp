#pragma once
#include "study.hpp"

#include <QObject>

class Studio;

// The ANALYSIS toolstrip tab: every button runs one study and opens or refreshes its centre tab.
// Studies run synchronously on the GUI thread with the wait cursor on.
class AnalysisController : public QObject {
    Q_OBJECT
public:
    explicit AnalysisController(Studio& studio);

    // name: operating-point, chain-sweep, motor-map, inverter-map, capacity, load-types, mission, bench-campaign.
    // False for another name or a failed study (the reason is in the Diagnostic Viewer).
    bool run(const QString& name);
    // Re-runs the open studies that depend on the loaded vehicle; closes one that cannot run any more.
    void refreshOpen();
    bool hasReport() const { return report_.ok && !report_.report.isEmpty(); }
    const StudyResult& lastReport() const { return report_; }
    static QStringList names();

private:
    StudyResult compute(const QString& name) const;
    void showReport();

    Studio& studio_;
    StudyResult report_;  // the last bench campaign
};

#pragma once
#include "session.hpp"
#include "study.hpp"

#include <QElapsedTimer>
#include <QObject>
#include <QSet>
#include <memory>

class AnalysisController;
class ForceDiagram;
class HardwareController;
class MainWindow;
class PlotWidget;

// Wires the main window to the live session: block diagram, Model Browser, Property Inspector, scopes,
// centre tabs, status bar and Diagnostic Viewer all show what the VehicleModel reports, nothing else.
class Studio : public QObject {
    Q_OBJECT
public:
    explicit Studio(MainWindow& win, QObject* parent = nullptr);
    ~Studio() override;

    Session& session() { return session_; }
    MainWindow& window() { return win_; }
    ForceDiagram* forceDiagram() const { return forces_; }
    PlotWidget* curvePlot() const { return curve_; }
    PlotWidget* pathPlot() const { return path_; }
    QString currentNode() const { return node_; }
    QString specName() const { return specName_; }
    int sampleCount() const { return samples_; }  // scope samples received since the start

    // What the toolstrip does. False with the reason in the Diagnostic Viewer.
    bool setVehicle(VehicleType t, int rotors);
    bool openMission(const QString& path);
    bool saveMission(const QString& path);
    bool setControl(const QString& key, double value);  // the same path as an inspector edit
    bool editSpec(const QString& block, const QString& key, double value);
    void showNode(const QString& id);
    void refresh(bool forceInspector = false);  // all views from the last record
    void log(int severity, const QString& text);  // Diagnostic Viewer, DiagnosticViewer::Severity

    // Opens the centre tab of a study, or replaces it when it is open. A failed study (ok == false) is
    // reported in the Diagnostic Viewer, closes its tab and returns false.
    bool showStudy(const StudyResult& r, bool activate = true);
    // `--study` names: operating-point, chain-sweep, motor-map, inverter-map, capacity, load-types, mission,
    // bench-campaign, shadow-run (on the virtual bench).
    bool openStudy(const QString& name);
    AnalysisController* analysis() const { return analysis_.get(); }
    HardwareController* hardware() const { return hardware_.get(); }

private:
    void rebuildViews();
    void rebuildTabs();
    void fixCloseButtons();
    void updateWarnings();
    void updateCentre();
    void onParam(const QString& key, double value);
    void onRunChanged(Session::Run r);
    void chooseVehicleFromToolstrip();
    void openMissionDialog();
    void saveMissionDialog();

    MainWindow& win_;
    Session session_;
    ForceDiagram* forces_;
    PlotWidget *curve_, *path_;
    QString node_ = "vehicle", specName_;
    QSet<QString> activeWarnings_;
    QElapsedTimer liveClock_;
    double lastSampleT_ = -1;
    int samples_ = 0;
    bool building_ = false;
    int quietTabs_ = 0;  // > 0 while the code itself moves tabs: that is not the user switching
    std::unique_ptr<AnalysisController> analysis_;
    std::unique_ptr<HardwareController> hardware_;
};

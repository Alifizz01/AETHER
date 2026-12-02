#pragma once
#include "diagnosticviewer.hpp"
#include "vehiclemodel.hpp"

#include <QElapsedTimer>
#include <QObject>
#include <QTimer>
#include <memory>
#include <nlohmann/json.hpp>

// Owns the current live simulation (one VehicleModel), its vehicle spec, the run state and the speed.
// The timer runs on the GUI thread and does ONE step per tick.
class Session : public QObject {
    Q_OBJECT
public:
    enum class Run { Ready, Running, Paused };

    explicit Session(QObject* parent = nullptr);

    VehicleModel* model() const { return model_.get(); }
    const nlohmann::json& spec() const { return spec_; }
    VehicleType vehicleType() const { return type_; }
    int rotors() const { return rotors_; }
    Run run() const { return run_; }
    double speed() const { return speed_; }

    // Builds the demo spec of the type (from the missions folder). False with the reason in `error`;
    // the model that was running stays.
    bool selectVehicle(VehicleType t, int rotors, QString* error = nullptr);
    // Builds the current type from another spec. Same failure rule.
    bool loadSpecFile(const QString& path, QString* error = nullptr);
    bool applySpec(const nlohmann::json& spec, QString* error = nullptr);
    bool saveSpecFile(const QString& path, QString* error = nullptr) const;
    // Edits one number of the spec and rebuilds. Controls are kept, the pack is full again.
    bool editSpec(const QString& block, const QString& key, double value, QString* error = nullptr);
    bool setControl(const QString& key, double value);

    void start();     // Run. The VTOL on the ground is launched first.
    void pause();
    void stepOnce();  // one step of 0.1 s times the speed
    void reset();     // full pack, clock to zero, controls kept
    void launch();    // VTOL: launch and run
    void setSpeed(double factor);
    // No timer: `seconds` of simulated time in fixed steps of dt through advance(), ends early when the flight ends.
    // Leaves the run Paused. The VTOL is launched first. For screenshots and tests.
    void runFor(double seconds, double dt = 0.1);

    // The body of a timer tick (also used by the self-test and the screenshot mode): one step of dt
    // simulated seconds. An exception of the sim pauses the run and goes to the Diagnostic Viewer.
    void advance(double dt);
    void tickFromTimer();  // dt from the wall clock: clamp(wall time since the last tick, 0.02 s, 0.2 s) * speed

signals:
    void ticked();               // a step was made (or tried)
    void runChanged(Session::Run);
    void modelRebuilt();         // a new model object: views rebuild
    void modelReset();           // same model, back to zero
    void message(int severity, const QString& text);  // DiagnosticViewer::Severity

private:
    bool build(VehicleType t, int rotors, const nlohmann::json& spec, bool keepControls, QString* error);
    void setRun(Run r);
    void report(int severity, const QString& text) { emit message(severity, text); }

    std::unique_ptr<VehicleModel> model_;
    nlohmann::json spec_;
    VehicleType type_ = VehicleType::Multirotor;
    int rotors_ = 4;
    Run run_ = Run::Ready;
    double speed_ = 1.0;
    QTimer timer_;
    QElapsedTimer wall_;
    QString lastEndKey_;
};

#include "session.hpp"

#include "paramtable.hpp"
#include "paths.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>

using nlohmann::json;

namespace {
json readJson(const QString& path)
{
    std::ifstream in{std::filesystem::path(path.toStdWString())};
    if (!in) throw std::runtime_error("cannot open " + path.toStdString());
    return json::parse(in);
}
}  // namespace

Session::Session(QObject* parent) : QObject(parent)
{
    timer_.setInterval(50);
    connect(&timer_, &QTimer::timeout, this, &Session::tickFromTimer);
}

bool Session::build(VehicleType t, int rotors, const json& spec, bool keepControls, QString* error)
{
    try {
        std::unique_ptr<VehicleModel> m = makeModel(t, spec, rotors);
        if (keepControls && model_ && t == type_) {
            const QMap<QString, double> old = model_->controlValues();
            for (auto it = old.begin(); it != old.end(); ++it) m->setControl(it.key(), it.value());
        }
        m->setSpeedControl(speed_);
        const bool wasRunning = run_ == Run::Running;
        model_ = std::move(m);
        spec_ = spec;
        type_ = t;
        rotors_ = rotors;
        lastEndKey_.clear();
        if (wasRunning && model_->canLaunch()) model_->launch();
        emit modelRebuilt();  // the views first, then the run state
        if (!wasRunning) setRun(Run::Ready);
        return true;
    } catch (const std::exception& e) {
        if (error) *error = QString::fromUtf8(e.what());
        return false;
    }
}

bool Session::selectVehicle(VehicleType t, int rotors, QString* error)
{
    try {
        return build(t, rotors, readJson(paths::demoSpecPath(t)), false, error);
    } catch (const std::exception& e) {
        if (error) *error = QString::fromUtf8(e.what());
        return false;
    }
}

bool Session::applySpec(const json& spec, QString* error) { return build(type_, rotors_, spec, true, error); }

bool Session::loadSpecFile(const QString& path, QString* error)
{
    try {
        return build(type_, rotors_, readJson(path), false, error);  // a new file brings its own calibration values
    } catch (const std::exception& e) {
        if (error) *error = QString::fromUtf8(e.what());
        return false;
    }
}

bool Session::saveSpecFile(const QString& path, QString* error) const
{
    std::ofstream out{std::filesystem::path(path.toStdWString())};
    if (!out) {
        if (error) *error = "cannot write " + path;
        return false;
    }
    out << spec_.dump(2) << "\n";
    return true;
}

bool Session::editSpec(const QString& block, const QString& key, double value, QString* error)
{
    json edited = spec_;
    try {
        paramtable::applyToSpec(edited, block, key, value);
    } catch (const std::exception& e) {
        if (error) *error = QString::fromUtf8(e.what());
        return false;
    }
    return build(type_, rotors_, edited, true, error);
}

bool Session::setControl(const QString& key, double value) { return model_->setControl(key, value); }

void Session::setRun(Run r)
{
    run_ = r;
    if (r == Run::Running) {
        wall_.restart();
        timer_.start();
    } else {
        timer_.stop();
    }
    emit runChanged(r);
}

void Session::start()
{
    if (run_ == Run::Running) return;
    if (model_->canLaunch() && model_->onGround()) {
        model_->launch();
        report(DiagnosticViewer::Info, "VTOL launched");
    }
    setRun(Run::Running);
}

void Session::pause()
{
    if (run_ == Run::Running) setRun(Run::Paused);
}

void Session::stepOnce()
{
    if (run_ == Run::Running) return;
    if (model_->canLaunch() && model_->onGround()) {
        model_->launch();
        report(DiagnosticViewer::Info, "VTOL launched");
    }
    setRun(Run::Paused);
    advance(0.1 * speed_);
}

void Session::reset()
{
    model_->reset();
    lastEndKey_.clear();
    setRun(Run::Ready);
    emit modelReset();
}

void Session::launch()
{
    if (model_->canLaunch()) start();
}

void Session::setSpeed(double factor)
{
    speed_ = factor;
    if (model_) model_->setSpeedControl(factor);
}

void Session::runFor(double seconds, double dt)
{
    if (model_->canLaunch() && model_->onGround()) model_->launch();
    setRun(Run::Paused);
    const long n = std::lround(seconds / dt);
    for (long i = 0; i < n; ++i) {
        advance(dt);
        if (model_->endState() != EndState::Flying) break;
    }
}

// ponytail: the simulation steps on the GUI thread, one step per 50 ms tick; move it to a worker thread if a step ever needs more than about 15 ms
void Session::tickFromTimer()
{
    const double wall = wall_.nsecsElapsed() * 1e-9;
    wall_.restart();
    advance(std::clamp(wall, 0.02, 0.2) * speed_);
}

void Session::advance(double dt)
{
    try {
        model_->step(dt);
    } catch (const std::exception& e) {
        pause();
        report(DiagnosticViewer::Error, QString("Simulation error: ") + e.what());
        emit ticked();
        return;
    }
    const EndState es = model_->endState();
    if (es == EndState::Flying) {
        lastEndKey_.clear();
    } else {
        const QString key = model_->status() + "|" + model_->reason();
        if (key != lastEndKey_) {  // once per end, not on every tick
            lastEndKey_ = key;
            const QString why = model_->reason().isEmpty() ? QString() : ": " + model_->reason();
            if (es == EndState::Failed)
                report(DiagnosticViewer::Error, "Flight ended, " + model_->status() + why);
            else
                report(DiagnosticViewer::Info, "Mission complete, " + model_->status());
        }
        pause();
    }
    emit ticked();
}

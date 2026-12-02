#pragma once
#include "study.hpp"

#include <atomic>

namespace aether {
struct BenchInterface;
}

// The calibration knobs and limits of a shadow run: ShadowOptions of the hardware layer plus the source
// resistance of the lab supply the model runs on (config A).
struct ShadowSettings {
    double dt = 0.5;          // s per tick
    double uBus = 24.0;       // V told to the bench
    double iLimit = 30.0;     // A, a measured current above this stops the run
    double maxStep = 0.1;     // largest throttle increase per tick
    double dutyGain = 1.0;    // ESC throttle-to-duty map, 1.0 = straight through
    double rSource = 0.065;   // ohm, supply plus leads plus connectors (the default of shadow_demo)
    bool drain = false;       // discharge the model's pack: not used with a supply, kept as in ShadowOptions
};

struct SignalGrade {
    QString signal, unit;
    int n = 0, nFail = 0;
    double bias = 0, scatter = 0, worst = 0;  // signal units
    QString worstPoint;
    bool systematic = false;
};

struct ShadowOutcome {
    bool stopped = false;  // Stop was pressed: the rows logged so far are in the vectors below
    double stopT = 0;      // s, time of the tick that did not run, when stopped
    QString reason;        // why the run ended ("done", a fault flag, over-current, "stopped by the user at ...") or the error text
    QString error;         // not empty when the run ended with an exception
    int ticks = 0;         // ticks started, also for a stopped run
    QVector<double> t, throttle, realU, simU, realI, simI, realRpm, simRpm;
    QVector<SignalGrade> grades;
    QString verdict;
    int nRows = 0, nPass = 0, nFail = 0;
};

// Plays shadow_demo_profile() into the bench through shadow_run() with the model alongside, grades.
// realTime: the wait callback sleeps dt per tick (a real bench). Either way it checks `stop` once per tick
// through ShadowOptions::should_stop (and cuts its pacing sleep short): shadow_run ends the run through its normal
// exit, commands throttle 0 and returns the rows so far. Never throws.
ShadowOutcome runShadow(aether::BenchInterface& bench, const ShadowSettings& settings, bool realTime, const std::atomic<bool>& stop);

// The tab for a finished (or stopped) run. `benchName` says what the real series came from.
StudyResult shadowStudy(const ShadowOutcome& outcome, const QString& benchName, bool virtualBench);

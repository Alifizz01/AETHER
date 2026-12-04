#pragma once
#include "study.hpp"

#include <atomic>
#include <functional>
#include "aether/interface.hpp"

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
    // Real benches only: the demo throttle profile is scaled so that its peak equals this. The bridge holds the output at
    // its own hard maximum (duty_max, 0.30 by default), so a profile above it would stop at the first tick above.
    double ceiling = 0.25;    // duty
    // Test hooks, empty in the program: the self-test drives a simulated bridge with a simulated clock.
    std::function<void(int)> armSleepMs;   // waits of the arming loop; empty = really sleep
    std::function<void(int)> paceSleepMs;  // waits between the ticks of a real bench run; empty = really sleep
    bool keepAlive = true;                 // false: no keep-alive frames (a test that must see the bridge time out)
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
    bool noTemperature = false;    // the bench answered the no-sensor temperature (BR_TEMP_NONE_C)
    bool speedNotCompared = false; // the bridge reported speed 0 under load (back-EMF constant not set): left out of the grade
    bool bridgeStop = false;  // the bridge reported a non-zero status word and the run stopped on it
    unsigned benchStatus = 0; // that status word
    QString statusNames;      // decoded, "over-current, not armed"
    QString hint;             // what to do about it, for the Diagnostic Viewer, may be empty
    double ceiling = 0;       // > 0: the demo profile was scaled to this peak throttle (real bench)
    bool real = false;        // played into a real bench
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
// Real bench (TCP or serial) timing. The bridge disarms after 500 ms without a command (cmd_timeout_ms of its configuration), so the
// command is repeated every 100 ms, well under that. The bench monitor polls every 200 ms for the same reason.
constexpr int kKeepAliveMs = 100;
// The bridge arms on a duty 0 command and holds the output at 0 for arm_hold_ms (1000 ms by default) before it follows a higher
// duty. Sending duty 0 for this long after the first status 0 covers that default with a margin. simplification: if the bridge is
// configured with a longer hold, the first tick is answered with NOT_ARMED and the run stops with that message.
constexpr int kArmHoldMs = 1200;
constexpr int kArmTimeoutMs = 3000;  // no status 0 within this long: the bridge does not arm

// The arming procedure one step at a time, so that a caller that must stay responsive (the jog) can run it from a timer.
// Every step sends duty 0, reads the answer and decides: Armed once the status has been 0 and the hold time has passed,
// Failed when the status does not reach 0 within kArmTimeoutMs or turns non-zero after it had been 0, else Pending.
class ArmingSteps {
public:
    enum Result { Pending, Armed, Failed };
    Result step(aether::BenchInterface& bench, double uBus, QString* why, unsigned* status, aether::Telemetry* tlm = nullptr);

private:
    int t_ = 0;  // milliseconds counted from the steps themselves (one step = kKeepAliveMs)
    int zeroSince_ = -1;
};

// Sends duty 0 every kKeepAliveMs until the bridge has answered status 0 and the hold time has passed. False with the reason
// (decoded status) in `why` when the status does not reach 0 within kArmTimeoutMs, or turns non-zero again during the hold.
// Throws what the bench throws (a lost link).
bool armBench(aether::BenchInterface& bench, const ShadowSettings& settings, const std::atomic<bool>& stop, QString* why, unsigned* status);

ShadowOutcome runShadow(aether::BenchInterface& bench, const ShadowSettings& settings, bool realTime, const std::atomic<bool>& stop);

// The tab for a finished (or stopped) run. `benchName` says what the real series came from.
StudyResult shadowStudy(const ShadowOutcome& outcome, const QString& benchName, bool virtualBench);

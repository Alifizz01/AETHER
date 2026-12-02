// Sweeps and checks for a Motor. Port of aether/analysis/motor_analyser.py. Returns data only.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "aether/motor.hpp"

namespace aether {

// One point of a sweep: the inputs plus everything Motor::operating_point returned.
// ok = false is Python's {"rpm", "u_terminal", "error"} entry (the model raised std::invalid_argument,
// which Motor::operating_point never does today): the MotorPoint fields are then all 0.
struct MotorSweepPoint : MotorPoint {
    double rpm = 0.0;           // shaft speed asked for (rpm)
    double u_terminal = 0.0;    // terminal voltage asked for (V)
    bool ok = true;
    std::string error;          // the exception text when ok is false
};

struct PowerBalanceEntry {
    double rpm = 0.0;                   // rpm
    double u_terminal = 0.0;            // V
    double power_balance_error = 0.0;   // W: P_in - (P_out + P_copper + P_noload). Must be ~0.
};

class Motor_analyser {
public:
    explicit Motor_analyser(const Motor& motor) : motor_(motor) {}

    // Every (rpm, u_terminal) pair, rpm in the outer loop.
    std::vector<MotorSweepPoint> sweep(const std::vector<double>& rpm_range,
                                       const std::vector<double>& u_terminal_range) const;

    // Invariant: the electrical input is the shaft power plus every loss. A failed point has no
    // numbers: it is skipped, not scored 0.
    std::vector<PowerBalanceEntry> power_balance_error(const std::vector<MotorSweepPoint>& points) const;

    // The point with the highest efficiency (eta > 0 and strictly larger than all before), or none.
    std::optional<MotorSweepPoint> peak_efficiency(const std::vector<MotorSweepPoint>& points) const;

private:
    const Motor& motor_;
};

}  // namespace aether

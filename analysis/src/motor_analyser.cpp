#include "aether/motor_analyser.hpp"

#include <stdexcept>

namespace aether {

std::vector<MotorSweepPoint> Motor_analyser::sweep(const std::vector<double>& rpm_range,
                                                   const std::vector<double>& u_terminal_range) const {
    std::vector<MotorSweepPoint> results;
    for (double rpm : rpm_range) {
        for (double u_terminal : u_terminal_range) {
            MotorSweepPoint p{};
            p.rpm = rpm;
            p.u_terminal = u_terminal;
            try {
                static_cast<MotorPoint&>(p) = motor_.operating_point(rpm, u_terminal);
            } catch (const std::invalid_argument& e) {      // Python: except ValueError
                p.ok = false;
                p.error = e.what();
            }
            results.push_back(p);
        }
    }
    return results;
}

std::vector<PowerBalanceEntry> Motor_analyser::power_balance_error(const std::vector<MotorSweepPoint>& points) const {
    std::vector<PowerBalanceEntry> errors;
    for (const auto& p : points) {
        if (!p.ok) continue;      // a failed point has no numbers. skip it, do not score it 0.
        errors.push_back({p.rpm, p.u_terminal, p.P_in - (p.P_out + p.P_copper + p.P_noload)});
    }
    return errors;
}

std::optional<MotorSweepPoint> Motor_analyser::peak_efficiency(const std::vector<MotorSweepPoint>& points) const {
    double max_eta = 0.0;
    std::optional<MotorSweepPoint> best;
    for (const auto& p : points) {
        const double eta = p.ok ? p.eta : 0.0;
        if (eta > max_eta) {
            max_eta = eta;
            best = p;
        }
    }
    return best;
}

}  // namespace aether

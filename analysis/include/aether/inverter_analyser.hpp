// Sweeps and checks for an Inverter. Port of aether/analysis/inverter_analyser.py. Returns data only.
#pragma once

#include <optional>
#include <vector>

#include "aether/inverter.hpp"

namespace aether {

// One point of a sweep: the inputs plus everything Inverter::operating_point returned.
struct InverterSweepPoint : InverterPoint {
    double u_dc = 0.0;      // bus voltage asked for (V)
    double duty = 0.0;      // 0..1
};

// Where the heat goes, summed over a sweep.
struct LossSplit {
    double p_conduction = 0.0;      // W, summed over the points
    double p_switching = 0.0;       // W, summed over the points
    double conduction_share = 0.0;  // p_conduction / (p_conduction + p_switching), 0 if the total is 0
};

class InverterAnalyser {
public:
    explicit InverterAnalyser(const Inverter& inverter) : inverter_(inverter) {}

    // Every combination of bus voltage, duty and phase current (u_dc outermost, i_ac innermost).
    // Python accepts a scalar or an iterable for each argument; here pass a vector, {48.0} for a
    // scalar. Throws std::invalid_argument if a duty is outside 0..1.
    std::vector<InverterSweepPoint> sweep(const std::vector<double>& u_dc, const std::vector<double>& duty_range,
                                          const std::vector<double>& i_ac_range) const;

    // Invariant: the DC side supplies the AC side plus every loss. The worst absolute error in
    // watts (0 for no points). Must be ~0.
    double power_balance_error(const std::vector<InverterSweepPoint>& points) const;

    // The point with the highest efficiency among those with eta > 0, or none.
    std::optional<InverterSweepPoint> peak_efficiency(const std::vector<InverterSweepPoint>& points) const;

    LossSplit loss_split(const std::vector<InverterSweepPoint>& points) const;

    // Only the points the hardware is actually allowed to reach (no over_current, no over_voltage).
    std::vector<InverterSweepPoint> within_limits(const std::vector<InverterSweepPoint>& points) const;

private:
    const Inverter& inverter_;
};

}  // namespace aether

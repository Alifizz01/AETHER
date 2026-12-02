#include "aether/inverter_analyser.hpp"

#include <cmath>

namespace aether {

std::vector<InverterSweepPoint> InverterAnalyser::sweep(const std::vector<double>& u_dc,
                                                        const std::vector<double>& duty_range,
                                                        const std::vector<double>& i_ac_range) const {
    std::vector<InverterSweepPoint> points;
    for (double u : u_dc)
        for (double duty : duty_range)
            for (double i_ac : i_ac_range) {
                InverterSweepPoint p{};
                static_cast<InverterPoint&>(p) = inverter_.operating_point(u, duty, i_ac);
                p.u_dc = u;
                p.duty = duty;
                points.push_back(p);
            }
    return points;
}

double InverterAnalyser::power_balance_error(const std::vector<InverterSweepPoint>& points) const {
    if (points.empty()) return 0.0;
    double worst = std::fabs(points.front().p_dc - (points.front().p_ac + points.front().p_loss));
    for (const auto& p : points) {
        const double e = std::fabs(p.p_dc - (p.p_ac + p.p_loss));
        if (e > worst) worst = e;
    }
    return worst;
}

std::optional<InverterSweepPoint> InverterAnalyser::peak_efficiency(const std::vector<InverterSweepPoint>& points) const {
    std::optional<InverterSweepPoint> best;
    for (const auto& p : points)
        if (p.eta > 0.0 && (!best || p.eta > best->eta)) best = p;      // the first of equal values wins, like max()
    return best;
}

LossSplit InverterAnalyser::loss_split(const std::vector<InverterSweepPoint>& points) const {
    double cond = 0.0, sw = 0.0;
    for (const auto& p : points) {
        cond += p.p_conduction;
        sw += p.p_switching;
    }
    const double total = cond + sw;
    return {cond, sw, total > 0.0 ? cond / total : 0.0};
}

std::vector<InverterSweepPoint> InverterAnalyser::within_limits(const std::vector<InverterSweepPoint>& points) const {
    std::vector<InverterSweepPoint> out;
    for (const auto& p : points)
        if (!(p.over_current || p.over_voltage)) out.push_back(p);
    return out;
}

}  // namespace aether

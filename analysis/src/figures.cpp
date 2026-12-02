#include "aether/figures.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "aether/pyformat.hpp"

namespace aether {

std::unique_ptr<PowertrainRig> build_powertrain(double soc, double c_q) {
    const Cell_simple cell("LiPo", 3.0, 0.020, 4.2, 3.3, 30.0, 0.1, soc);
    const Inverter inv("ESC", 60.0, 30.0, 0.005, 2, 16000.0, 5e-5, 25.0, 40.0);
    const Motor mot("drone motor", 0.0106, 0.060, 0.8, 7, 60.0, 30.0);
    const Propeller prop("10x4.5", 10.0, 4.5, 0.10, c_q);
    return std::make_unique<PowertrainRig>(cell, 6, 2, 0.005, inv, mot, prop);
}

// ------------------------------------------------------------------ figure 1
OperatingPointFigure operating_point_figure() {
    const auto rig = build_powertrain();
    const Powertrain& pt = rig->powertrain;
    OperatingPointFigure f;
    f.title = "One duty in, one operating point out";
    f.x_label = "speed / rpm";
    f.y_label = "torque / Nm";

    for (int r = 0; r < 17000; r += 100) {
        f.rpm.push_back(r);
        f.prop_torque.push_back(rig->propeller.torque(r));
    }
    const double duties[3] = {0.4, 0.7, 1.0};
    const double shades[3] = {0.45, 0.7, 1.0};
    for (int k = 0; k < 3; ++k) {
        MotorLine line;
        line.duty = duties[k];
        line.shade = shades[k];
        for (double r : f.rpm) {
            const double t = pt.solve(duties[k], r).torque;
            if (t < -0.02) break;
            line.rpm.push_back(r);
            line.torque.push_back(t);
        }
        const Point sol = pt.solve_loaded(duties[k]);
        line.settle_rpm = sol.rpm;
        line.settle_torque_nm = sol.torque;
        line.settle_thrust_n = sol.thrust;
        line.annotation = "duty " + fmt_f(duties[k], 1) + "\n" + fmt_f(sol.rpm, 0) + " rpm\n" + fmt_f(sol.thrust, 1) + " N";
        f.motor_lines.push_back(std::move(line));
    }
    return f;
}

// ------------------------------------------------------------------ figure 2
ChainSweepFigure chain_sweep_figure() {
    const auto rig = build_powertrain();
    ChainSweepFigure f;
    f.title = "6S2P LiPo -> ESC -> 900 Kv motor -> 10x4.5 propeller";
    for (int d = 5; d <= 100; d += 5) {
        const double duty = d / 100.0;
        const Point p = rig->powertrain.solve_loaded(duty);
        f.duty.push_back(duty);
        f.rpm.push_back(p.rpm);
        f.thrust_n.push_back(p.thrust);
        f.i_dc_a.push_back(p.i_dc);
        f.u_dc_v.push_back(p.u_dc);
        f.eta_total_pct.push_back(p.eta_total * 100);
    }
    f.peak_index = static_cast<std::size_t>(std::max_element(f.eta_total_pct.begin(), f.eta_total_pct.end()) - f.eta_total_pct.begin());
    f.peak_eta_pct = f.eta_total_pct[f.peak_index];
    f.peak_duty = f.duty[f.peak_index];
    f.peak_label = "peak " + fmt_f(f.peak_eta_pct, 1) + " % at duty " + fmt_f(f.peak_duty, 2);
    return f;
}

// ------------------------------------------------------------------ figure 3
ValidationFigure validation_figure() {
    const auto rig = build_powertrain();
    ValidationFigure f;
    f.title = "What a Phase 3 correlation looks like. The measured series here is synthetic: there is no bench yet.";
    f.duty = {0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9};
    // a plausible defect: winding resistance rises with temperature, the model holds it constant,
    // so measured current runs high and the gap grows with load.
    const double wobble[8] = {+0.02, -0.03, +0.01, -0.02, +0.03, -0.01, +0.02, -0.02};
    double sum = 0.0;
    for (std::size_t k = 0; k < f.duty.size(); ++k) {
        const double d = f.duty[k];
        const double ip = rig->powertrain.solve_loaded(d).i_dc;
        const double im = ip * (1 + 0.02 + 0.06 * d + wobble[k]);
        f.i_pred_a.push_back(ip);
        f.i_meas_a.push_back(im);
        f.band_lo_a.push_back(ip * 0.90);
        f.band_hi_a.push_back(ip * 1.10);
        const double e = (im - ip) / ip * 100;
        f.error_pct.push_back(e);
        f.outside_band.push_back(std::fabs(e) > 10);
        f.point_labels.push_back("P" + std::to_string(k + 1));
        sum += e;
    }
    f.mean_error_pct = sum / static_cast<double>(f.error_pct.size());
    f.mean_label = "mean " + fmt_f(f.mean_error_pct, 1, true) + " %";
    f.suspects = "suspects from spec_1.json:\nR_phase, inverter loss model";
    return f;
}

// ------------------------------------------------------------------ cells of the two demos
namespace {

// NMC table from GAIA, soc as a fraction (both demo scripts use this same table)
const std::vector<double> SOC_PTS = {0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
const std::vector<double> OCV_PTS = {2.50, 3.00, 3.30, 3.50, 3.65, 3.75, 3.85, 3.95, 4.05, 4.15, 4.20};

Cell_advanced make_cell(double capacity_ah) {
    return Cell_advanced("NMC", capacity_ah, 0.020, SOC_PTS, OCV_PTS, 30.0);
}

// Discharge until empty, logging time, soc and terminal voltage.
DischargeCurve discharge_run(double capacity_ah, double current, double dt) {
    Cell_advanced cell = make_cell(capacity_ah);
    DischargeCurve c;
    c.capacity_ah = capacity_ah;
    c.t_min.push_back(0.0);
    c.soc_pct.push_back(cell.soc * 100);
    c.u_term_v.push_back(cell.terminal_voltage(current));
    while (!cell.is_empty()) {
        cell.discharge(current, dt);
        c.t_min.push_back(c.t_min.back() + dt / 60.0);      // minutes
        c.soc_pct.push_back(cell.soc * 100);
        c.u_term_v.push_back(cell.terminal_voltage(current));
    }
    c.runtime_min = c.t_min.back();
    c.annotation = fmt_f(capacity_ah, 0) + " Ah / " + fmt_f(current, 0) + " A\n= " + fmt_f(c.runtime_min, 0) + " min";
    return c;
}

}  // namespace

// ------------------------------------------------------------------ capacity demo
CapacityDemo capacity_demo(double current_a, double dt_s) {
    if (!(current_a > 0.0) || !(dt_s > 0.0)) throw std::invalid_argument("current_a and dt_s must be > 0");
    CapacityDemo d;
    d.current_a = current_a;
    d.dt_s = dt_s;
    d.small_cell = discharge_run(1.0, current_a, dt_s);
    d.big_cell = discharge_run(3.0, current_a, dt_s);
    d.runtime_ratio = d.big_cell.runtime_min / d.small_cell.runtime_min;
    const double max_s = *std::max_element(d.small_cell.u_term_v.begin(), d.small_cell.u_term_v.end());
    const double max_b = *std::max_element(d.big_cell.u_term_v.begin(), d.big_cell.u_term_v.end());
    d.checks_pass = std::fabs(d.small_cell.runtime_min - 1.0 / current_a * 60) < 0.1 &&
                    std::fabs(d.big_cell.runtime_min - 3.0 / current_a * 60) < 0.1 &&
                    std::fabs(d.runtime_ratio - 3.0) < 0.01 && std::fabs(max_b - max_s) < 1e-9;
    return d;
}

// ------------------------------------------------------------------ load types demo
namespace {

// Resistor: the cell and the load form one series circuit.
double i_constant_resistance(const Cell_simple& cell, double r_load) { return cell.u_ocv() / (r_load + cell.r_internal); }

// Solve U_ocv*I - I^2*r = P for the physical (smaller) root. No real root (returns false) means the
// cell can no longer deliver that power at any current: a genuine collapse, not a numerical failure.
bool i_constant_power(const Cell_simple& cell, double p_load, double& i) {
    const double a = cell.r_internal, b = -cell.u_ocv(), c = p_load;
    const double disc = b * b - 4 * a * c;
    if (disc < 0) return false;
    i = (-b - std::sqrt(disc)) / (2 * a);
    return true;
}

LoadRun load_run(const std::string& label, const std::string& mode, double setpoint, double dt) {
    Cell_advanced cell = make_cell(3.0);
    LoadRun r;
    r.label = label;
    r.mode = mode;
    r.setpoint = setpoint;
    double t = 0.0;
    while (!cell.is_empty()) {
        double i = 0.0;
        if (mode == "CR") {
            i = i_constant_resistance(cell, setpoint);
        } else if (mode == "CC") {
            i = setpoint;
        } else if (!i_constant_power(cell, setpoint, i)) {
            break;                      // cell can no longer hold the power
        }
        r.t_min.push_back(t);
        r.u_v.push_back(cell.terminal_voltage(i));
        r.i_a.push_back(i);
        cell.discharge(i, dt);
        t += dt / 60.0;
    }
    r.runtime_min = r.t_min.empty() ? 0.0 : r.t_min.back();
    r.legend = label + "  (" + fmt_f(r.runtime_min, 1) + " min)";
    return r;
}

}  // namespace

LoadTypesDemo load_types_demo(double i_start_a, double dt_s) {
    if (!(i_start_a > 0.0) || !(dt_s > 0.0)) throw std::invalid_argument("i_start_a and dt_s must be > 0");
    const Cell_advanced ref = make_cell(3.0);
    LoadTypesDemo d;
    d.i_start_a = i_start_a;
    d.dt_s = dt_s;
    // all three start at the same current, so the setpoints follow from that
    d.r_load_ohm = ref.u_ocv() / i_start_a - ref.r_internal;
    d.p_load_w = ref.terminal_voltage(i_start_a) * i_start_a;
    d.runs.push_back(load_run("constant resistance", "CR", d.r_load_ohm, dt_s));
    d.runs.push_back(load_run("constant current", "CC", i_start_a, dt_s));
    d.runs.push_back(load_run("constant power", "CP", d.p_load_w, dt_s));

    const LoadRun& cr = d.runs[0];
    const LoadRun& cc = d.runs[1];
    const LoadRun& cp = d.runs[2];
    d.checks_pass = !cr.i_a.empty() && !cp.i_a.empty() && std::fabs(cr.i_a.front() - i_start_a) < 1e-6 &&
                    std::fabs(cp.i_a.front() - i_start_a) < 1e-6 && cr.i_a.back() < cr.i_a.front() &&
                    cp.i_a.back() > cp.i_a.front() && cr.runtime_min > cc.runtime_min && cc.runtime_min > cp.runtime_min;
    return d;
}

}  // namespace aether

#include "aether/powertrain.hpp"

#include <cmath>
#include <cstdio>
#include <string>

#include "aether/numeric.hpp"

namespace aether {

namespace {
// Python's f"{x:.3g}" / f"{x:.4g}"
std::string g3(double x) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.3g", x);
    return buf;
}
std::string g4(double x) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.4g", x);
    return buf;
}
}  // namespace

Point Powertrain::solve(double duty, double rpm, double tol, int max_iter, double relaxation) const {
    // damped first; a stiff source (high pack resistance, e.g. several rotors on one pack) makes
    // each correction overshoot by more than it recovers; a smaller step always gets inside the
    // basin. The first attempt is unchanged, so every case that converged before converges
    // identically.
    const double tries[4] = {relaxation, relaxation / 2, relaxation / 5, relaxation / 20};
    NotConverged last("");
    for (double r : tries) {
        try {
            return solve_fixed_point(duty, rpm, tol, r == relaxation ? max_iter : 4 * max_iter, r);
        } catch (const NotConverged& e) {
            last = e;
        }
    }
    throw last;
}

Point Powertrain::solve_fixed_point(double duty, double rpm, double tol, int max_iter,
                                    double relaxation) const {
    double i_dc = 0.0;
    InverterPoint inv{};
    for (int iteration = 1; iteration <= max_iter; ++iteration) {
        const double u_dc = pack->terminal_voltage(i_dc);
        const double u_ac = inverter->ac_voltage(u_dc, duty);
        const MotorPoint mot = motor->operating_point(rpm, u_ac);
        inv = inverter->operating_point(u_dc, duty, mot.I);

        if (std::fabs(i_dc - inv.i_dc) < tol) {
            // collect the converged result. bookkeeping only, no new physics
            Point p;
            const double p_pack_loss = pack->p_loss(inv.i_dc);
            const double p_pack_in = inv.p_dc + p_pack_loss;
            p.duty = duty;
            p.rpm = rpm;
            p.iterations = iteration;
            p.u_dc = u_dc;
            p.i_dc = inv.i_dc;
            p.u_ac = inv.u_ac;
            p.i_ac = mot.I;
            p.torque = mot.torque;
            p.omega = mot.omega;
            p.p_mech = mot.P_out;
            p.p_pack_in = p_pack_in;
            p.p_pack_loss = p_pack_loss;
            p.p_inverter_loss = inv.p_loss;
            p.p_motor_loss = mot.P_copper + mot.P_noload;
            p.eta_inverter = inv.eta;
            p.eta_motor = mot.eta;
            p.eta_total = p_pack_in > 0 ? mot.P_out / p_pack_in : 0.0;
            p.motor_over_current = mot.over_current;
            p.inverter_over_current = inv.over_current;
            return p;
        }
        i_dc = relaxation * inv.i_dc + (1 - relaxation) * i_dc;
    }
    throw NotConverged("duty=" + std::to_string(duty) + ", rpm=" + std::to_string(rpm) +
                       ": i_dc still moving by " + g3(std::fabs(inv.i_dc - i_dc)) + " A after " +
                       std::to_string(max_iter) + " passes");
}

double Powertrain::power_balance_error(const Point& point) const {
    return point.p_pack_in - (point.p_mech + point.p_pack_loss + point.p_inverter_loss +
                              point.p_motor_loss);
}

void Powertrain::require_propeller() const {
    if (propeller == nullptr)
        throw std::invalid_argument("no propeller attached: the mechanical loop cannot close");
}

double Powertrain::torque_residual(double duty, double rpm, double rho) const {
    require_propeller();
    const Point point = solve(duty, rpm);
    return point.torque - propeller->torque(rpm, rho);
}

// Upper bracket: the speed where back-EMF swallows the whole bus. Uses the unsagged pack
// voltage, so it always overshoots the true crossing. Overshooting is what makes it a valid
// bracket.
double Powertrain::no_load_rpm(double duty) const {
    const double u_ac = inverter->ac_voltage(pack->terminal_voltage(0.0), duty);
    return (u_ac / motor->k_e) * 60.0 / (2.0 * PI);
}

// At rpm = 0 the motor makes stall torque and the propeller eats nothing, so the residual is
// positive. At no-load rpm the motor makes nothing and the propeller still eats, so it is
// negative. The crossing is trapped between the two ends and cannot escape.
Point Powertrain::solve_loaded(double duty, double rho, double tol_rpm, int max_iter) const {
    require_propeller();
    double lo = 0.0, hi = no_load_rpm(duty);
    double mid = lo;

    bool broke = false;
    for (int k = 0; k < max_iter; ++k) {
        mid = 0.5 * (lo + hi);
        if (hi - lo < tol_rpm) { broke = true; break; }
        if (torque_residual(duty, mid, rho) > 0.0)
            lo = mid;          // motor still winning, the answer is higher
        else
            hi = mid;
    }
    if (!broke)
        throw NotConverged("duty=" + std::to_string(duty) + ": rpm bracket still " + g3(hi - lo) +
                           " wide after " + std::to_string(max_iter) + " halvings");

    return with_propeller(solve(duty, mid), rho);
}

// add the mechanical side to an electrical result. bookkeeping only
Point Powertrain::with_propeller(Point point, double rho) const {
    const LoadPoint prop = propeller->operating_point(point.rpm, rho);
    point.rho = rho;
    point.thrust = prop.thrust;
    point.prop_torque = prop.torque;
    point.prop_power = prop.power;
    point.tip_speed = prop.tip_speed;
    point.figure_of_merit = prop.figure_of_merit;
    point.over_tip_speed = prop.over_tip_speed;
    point.torque_residual = point.torque - prop.torque;
    if (prop.has_forward_flight) {
        point.has_forward_flight = true;
        point.advance_ratio = prop.advance_ratio;
        point.j_in_data = prop.j_in_data;
        point.eta_prop = prop.eta_prop;
    }
    return point;
}

double Powertrain::shaft_power_error(const Point& point) const {
    return point.p_mech - point.prop_power;
}

// Thrust rises monotonically with duty, so the same guessing game as solve_loaded works.
double Powertrain::duty_for_thrust(double thrust, double rho, double tol, int max_iter) const {
    require_propeller();
    if (thrust <= 0.0) return 0.0;

    const double ceiling = solve_loaded(1.0, rho).thrust;
    if (thrust > ceiling)
        throw ThrustUnreachable(g4(thrust) + " N demanded, " + g4(ceiling) +
                                " N available at full duty");

    double lo = 0.0, hi = 1.0;
    for (int k = 0; k < max_iter; ++k) {
        const double mid = 0.5 * (lo + hi);
        if (hi - lo < tol) return mid;
        if (solve_loaded(mid, rho).thrust < thrust)
            lo = mid;
        else
            hi = mid;
    }
    throw NotConverged("thrust=" + std::to_string(thrust) + ": duty bracket still " + g3(hi - lo) +
                       " wide after " + std::to_string(max_iter) + " halvings");
}

// T_rotor = (total_mass * g) / n_rotors
double Powertrain::hover_thrust_for_mass(double total_mass_kg, int n_rotors, double g) const {
    return (total_mass_kg * g) / n_rotors;
}

Point Powertrain::hover_power_for_mass(double total_mass_kg, int n_rotors, double rho,
                                       double g) const {
    const double thrust_req = hover_thrust_for_mass(total_mass_kg, n_rotors, g);
    const double duty = duty_for_thrust(thrust_req, rho);
    Point point = solve_loaded(duty, rho);
    point.thrust_demanded = thrust_req;
    point.hover_mass_share_kg = total_mass_kg / n_rotors;
    return point;
}

BatteryWeightPenalty Powertrain::battery_weight_penalty(double dry_mass_kg, int n_rotors,
                                                        double rho, double packaging_factor,
                                                        double g) const {
    const double pack_m = pack->mass_kg(packaging_factor);
    const double m_total = dry_mass_kg + pack_m;

    const Point with_batt = hover_power_for_mass(m_total, n_rotors, rho, g);
    const Point dry = hover_power_for_mass(dry_mass_kg, n_rotors, rho, g);

    const double delta_p_dc = with_batt.i_dc * with_batt.u_dc - dry.i_dc * dry.u_dc;
    BatteryWeightPenalty b;
    b.dry_mass_kg = dry_mass_kg;
    b.battery_mass_kg = pack_m;
    b.total_mass_kg = m_total;
    b.battery_mass_fraction = pack_m / m_total;
    b.delta_thrust_per_rotor_n = with_batt.thrust - dry.thrust;
    b.delta_p_dc_per_rotor_w = delta_p_dc;
    b.delta_p_pack_loss_w = with_batt.p_pack_loss - dry.p_pack_loss;
    b.delta_p_motor_loss_w = with_batt.p_motor_loss - dry.p_motor_loss;
    b.delta_p_inverter_loss_w = with_batt.p_inverter_loss - dry.p_inverter_loss;
    b.total_vehicle_delta_power_w = delta_p_dc * n_rotors;
    b.hover_point_with_battery = with_batt;
    b.hover_point_dry = dry;
    return b;
}

}  // namespace aether

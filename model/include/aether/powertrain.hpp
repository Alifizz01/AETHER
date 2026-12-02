// Pack -> inverter -> motor -> propeller, solved so they all agree.
// Port of aether/model/powertrain.py.
#pragma once

#include <stdexcept>

#include "aether/inverter.hpp"
#include "aether/loads.hpp"
#include "aether/motor.hpp"
#include "aether/pack.hpp"

namespace aether {

// The solver ran out of iterations.
struct NotConverged : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// Even full duty cannot produce the demanded thrust.
struct ThrustUnreachable : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// The dict of Powertrain.solve / solve_loaded / hover_power_for_mass in one struct. Fields a
// call does not fill stay 0 / false (loaded, forward-flight and hover fields).
struct Point {
    // --- solve() ---
    double duty = 0.0;
    double rpm = 0.0;
    int iterations = 0;

    double u_dc = 0.0;
    double i_dc = 0.0;
    double u_ac = 0.0;
    double i_ac = 0.0;

    double torque = 0.0;
    double omega = 0.0;
    double p_mech = 0.0;

    double p_pack_in = 0.0;
    double p_pack_loss = 0.0;
    double p_inverter_loss = 0.0;
    double p_motor_loss = 0.0;

    double eta_inverter = 0.0;
    double eta_motor = 0.0;
    double eta_total = 0.0;

    bool motor_over_current = false;
    bool inverter_over_current = false;

    // --- solve_loaded(): the mechanical side ---
    double rho = 0.0;
    double thrust = 0.0;
    double prop_torque = 0.0;
    double prop_power = 0.0;
    double tip_speed = 0.0;
    double figure_of_merit = 0.0;
    bool over_tip_speed = false;
    double torque_residual = 0.0;
    // forward flight, only when the load is a PropellerTable
    bool has_forward_flight = false;
    double advance_ratio = 0.0;
    bool j_in_data = false;
    double eta_prop = 0.0;

    // --- hover_power_for_mass() ---
    double thrust_demanded = 0.0;
    double hover_mass_share_kg = 0.0;
};

struct BatteryWeightPenalty {
    double dry_mass_kg;
    double battery_mass_kg;
    double total_mass_kg;
    double battery_mass_fraction;
    double delta_thrust_per_rotor_n;
    double delta_p_dc_per_rotor_w;
    double delta_p_pack_loss_w;
    double delta_p_motor_loss_w;
    double delta_p_inverter_loss_w;
    double total_vehicle_delta_power_w;
    Point hover_point_with_battery;
    Point hover_point_dry;
};

// Holds non-owning pointers, like the Python object references: the caller keeps pack,
// inverter, motor and load alive, and may swap pack or propeller later (pt.pack = &supply).
struct Powertrain {
    PowerSource* pack;
    Inverter* inverter;
    Motor* motor;
    Load* propeller;     // nullptr: solve() works, anything mechanical throws std::invalid_argument

    Powertrain(PowerSource& pack, Inverter& inverter, Motor& motor, Load* propeller = nullptr)
        : pack(&pack), inverter(&inverter), motor(&motor), propeller(propeller) {}

    // Electrical operating point at this duty and shaft speed (fixed point on i_dc). If the
    // damped iteration does not settle it is retried with stronger damping (relaxation / 2,
    // / 5, / 20, each with 4 * max_iter). Throws NotConverged, or std::invalid_argument if
    // duty is outside 0..1.
    Point solve(double duty, double rpm, double tol = 1e-9, int max_iter = 200,
                double relaxation = 0.5) const;

    // P_pack_in - (P_mech + every loss). Zero when the bookkeeping closes.
    double power_balance_error(const Point& point) const;

    // Leftover torque at this rpm. Positive means the shaft is still speeding up.
    double torque_residual(double duty, double rpm, double rho = RHO_SEA_LEVEL) const;

    // The rpm where motor torque equals load torque. Bisection. Throws NotConverged.
    Point solve_loaded(double duty, double rho = RHO_SEA_LEVEL, double tol_rpm = 1e-6,
                       int max_iter = 200) const;

    // The motor's output and the propeller's input are the same watts.
    double shaft_power_error(const Point& point) const;

    // Invert the whole chain, bisection on duty. Throws ThrustUnreachable, NotConverged.
    double duty_for_thrust(double thrust, double rho = RHO_SEA_LEVEL, double tol = 1e-9,
                           int max_iter = 200) const;

    // -------------------------------------------------------- mass and sizing
    double hover_thrust_for_mass(double total_mass_kg, int n_rotors = 4, double g = 9.81) const;
    Point hover_power_for_mass(double total_mass_kg, int n_rotors = 4, double rho = RHO_SEA_LEVEL,
                               double g = 9.81) const;
    BatteryWeightPenalty battery_weight_penalty(double dry_mass_kg, int n_rotors = 4,
                                                double rho = RHO_SEA_LEVEL,
                                                double packaging_factor = 1.10,
                                                double g = 9.81) const;

private:
    Point solve_fixed_point(double duty, double rpm, double tol, int max_iter,
                            double relaxation) const;
    void require_propeller() const;
    double no_load_rpm(double duty) const;
    Point with_propeller(Point point, double rho) const;
};

}  // namespace aether

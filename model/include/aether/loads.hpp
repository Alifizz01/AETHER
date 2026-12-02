// Bench loads: what sits on the motor shaft when there is no propeller.
// Port of aether/model/loads.py, plus the Load contract that Propeller and PropellerTable share.
//
//     torque(rpm, rho)            Nm the load takes off the motor shaft
//     operating_point(rpm, rho)   thrust, torque, power (and the optional extras below)
//
// Powertrain::solve_loaded only ever calls those two, so a Brake can replace the propeller and
// the whole chain (pack, inverter, motor) solves unchanged. A fan load needs no class: it is a
// Propeller with the fan's c_q (torque ~ rpm^2).
#pragma once

#include <string>

namespace aether {

inline constexpr double RHO_SEA_LEVEL = 1.225;   // kg/m^3, the default air density everywhere

// The dict of operating_point(). Fields a load does not have stay at the defaults that
// Powertrain uses in Python (prop.get("tip_speed", 0.0) and so on).
struct LoadPoint {
    double rpm = 0.0;
    double rho = RHO_SEA_LEVEL;
    double thrust = 0.0;
    double torque = 0.0;
    double power = 0.0;
    double tip_speed = 0.0;
    double figure_of_merit = 0.0;
    bool over_tip_speed = false;
    // forward flight, only PropellerTable fills these (has_forward_flight = true)
    bool has_forward_flight = false;
    double advance_ratio = 0.0;
    bool j_in_data = false;
    double eta_prop = 0.0;
};

struct Load {
    virtual ~Load() = default;
    virtual double torque(double rpm, double rho = RHO_SEA_LEVEL) const = 0;
    virtual LoadPoint operating_point(double rpm, double rho = RHO_SEA_LEVEL) const = 0;
};

// Bench brake: T = t_friction + k_visc * omega. An eddy-current or a generator-into-resistor
// brake is close to linear in speed. k_visc is the knob: set it from one measured (rpm, torque)
// point. Throws std::invalid_argument if a coefficient is negative.
struct Brake : Load {
    std::string name;
    double k_visc;
    double t_friction;

    Brake(std::string name, double k_visc, double t_friction = 0.0);

    double torque(double rpm, double rho = RHO_SEA_LEVEL) const override;
    LoadPoint operating_point(double rpm, double rho = RHO_SEA_LEVEL) const override;
};

}  // namespace aether

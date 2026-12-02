// A propeller, on the standard non-dimensional coefficient model. Port of aether/model/propeller.py.
//
//     n = rpm / 60                        revolutions per SECOND
//     thrust = c_t * rho * n^2 * D^4      N
//     torque = c_q * rho * n^2 * D^5      Nm
//     power  = 2*pi*n*torque ~ n^3        W
//
// c_t and c_q are calibration knobs, not constants of nature: UIUC database, the manufacturer,
// or your own bench. For the powertrain this class is the LOAD LINE (torque ~ rpm^2).
//
// simplification: STATIC coefficients, advance ratio J = 0. Valid for hover and for a clamped
// bench test. In forward flight J = V/(n*D) rises and c_t falls, so the cruise leg of a mission
// needs c_t(J) and c_q(J) as tables (see PropellerTable).
#pragma once

#include <string>

#include "aether/loads.hpp"

namespace aether {

inline constexpr double INCH_TO_M = 0.0254;

struct Propeller : Load {
    // --- geometry. converted once, stored in metres ---
    std::string name;
    double diameter_in;     // as sold, e.g. 10 for a "10x4.5"
    double pitch_in;
    double diameter;        // m
    double pitch;           // m

    // --- calibration knobs: measure these or look them up per propeller ---
    double c_t;             // thrust coefficient, dimensionless
    double c_q;             // torque coefficient, dimensionless

    // roughly Mach 0.7 at sea level. above it the blade tip loses efficiency and gets loud.
    double tip_speed_max;   // m/s

    Propeller(std::string name, double diameter_in, double pitch_in, double c_t, double c_q,
              double tip_speed_max = 240.0);

    double disk_area() const;                                        // m^2
    double thrust(double rpm, double rho = RHO_SEA_LEVEL) const;
    double torque(double rpm, double rho = RHO_SEA_LEVEL) const override;   // the load line
    double power(double rpm, double rho = RHO_SEA_LEVEL) const;
    double rpm_for_thrust(double thrust, double rho = RHO_SEA_LEVEL) const;   // closed form
    double tip_speed(double rpm) const;                              // m/s
    bool over_tip_speed(double rpm) const;                           // reports, does not throw
    // ideal momentum-theory power over actual power, 0 to 1. Computed, never assigned.
    double figure_of_merit(double rpm, double rho = RHO_SEA_LEVEL) const;
    LoadPoint operating_point(double rpm, double rho = RHO_SEA_LEVEL) const override;
};

}  // namespace aether

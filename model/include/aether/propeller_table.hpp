// A propeller from MEASURED tables, valid in forward flight. Port of aether/model/propeller_table.py.
//
//     J = V / (n * D)                          advance ratio
//     thrust = CT(J) * rho * n^2 * D^4
//     torque = CP(J) / (2*pi) * rho * n^2 * D^5
//
// CT(J) and CP(J) come from wind-tunnel files (UIUC format, data/props/uiuc). Same contract as
// Propeller (Load), so Powertrain solves it unchanged. Airspeed is a property of the flight,
// not of the call, so it is set on the object: v_air.
//
// simplification: one CT(J), CP(J) curve per propeller, built from the highest-rpm table at
//   each J (closest to flight Reynolds number), lower-rpm tables only where the faster runs stop
//   (the tunnel could not go faster). Reynolds effects between tables are a few percent of CT;
//   they are the knob ct_scale / cp_scale.
// simplification: past the last measured J the curve is extended linearly, only so the rpm
//   solver stays bracketed. A point there is flagged j_in_data = false.
#pragma once

#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "aether/loads.hpp"

namespace aether {

struct CurvePoint {
    double j;
    double ct;
    double cp;
};

// [(J, CT, CP)] sorted by J, from a static file and tunnel files. Throws std::runtime_error
// if a file cannot be read or has a malformed number.
std::vector<CurvePoint> build_curve(const std::filesystem::path& static_file,
                                    const std::vector<std::filesystem::path>& tunnel_files);

struct PropellerTable : Load {
    std::string name;
    double diameter_in;
    double pitch_in;
    double diameter;                 // m
    std::vector<CurvePoint> curve;
    double j_max;
    double tip_speed_max;            // m/s
    double ct_scale;                 // calibration knob
    double cp_scale;                 // calibration knob
    double v_air = 0.0;              // m/s, set by the flight

    // data_dir_override empty: the folder is data_dir() / "props" / "uiuc"
    PropellerTable(std::string name, double diameter_in, double pitch_in,
                   const std::string& static_file, const std::vector<std::string>& tunnel_files,
                   double tip_speed_max = 240.0, double ct_scale = 1.0, double cp_scale = 1.0,
                   const std::string& data_dir_override = "");

    // CT, CP at advance ratio j. Linear in between, linear past the end.
    std::pair<double, double> coefficients(double j) const;   // (CT, CP)
    double advance_ratio(double rpm) const;       // +infinity at rpm <= 0
    double thrust(double rpm, double rho = RHO_SEA_LEVEL) const;
    double torque(double rpm, double rho = RHO_SEA_LEVEL) const override;
    double power(double rpm, double rho = RHO_SEA_LEVEL) const;
    double tip_speed(double rpm) const;           // helical: rotation and flight speed together
    bool over_tip_speed(double rpm) const;
    // propulsive efficiency T*V / P, the forward-flight figure of merit
    double efficiency(double rpm, double rho = RHO_SEA_LEVEL) const;
    LoadPoint operating_point(double rpm, double rho = RHO_SEA_LEVEL) const override;
};

}  // namespace aether

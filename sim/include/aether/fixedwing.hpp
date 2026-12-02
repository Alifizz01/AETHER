// Live cruise of an electric fixed-wing aircraft. Port of aether/sim/fixedwing.py.
//
// Same contract as LiveFlight (reset, set_controls, step, status, last, history).
// The pilot chooses an AIRSPEED; the wing decides how much thrust that costs; the chain
// finds the duty. Duty is still an answer, not an input.
//
//     dynamic pressure   q   = 0.5 * rho * V^2
//     lift = weight      CL  = W*cos(gamma) / (q * S)          gamma = climb angle
//     drag polar         CD  = cd0 + CL^2 / (pi * e * AR)       parasite + induced
//                        D   = q * S * CD
//     thrust needed      T   = D + W*sin(gamma)
//     angle of attack    alpha = CL / a + alpha_L0,   a = 2*pi / (1 + 2 / (e * AR))  per rad
//     stall              CL > cl_max
//
// Induced drag falls as 1/V^2, parasite drag rises as V^2. Their sum has a minimum, and
// that is why an aeroplane has a best speed: sweep_power() draws that curve.
//
// simplification: steady, wings level, no wind gradient. Thrust line along the flight path.
// simplification: lift-curve slope from the finite-wing formula with a thin-airfoil 2*pi.
//   alpha only drives the drawing and the warning, never the power.
// simplification: cd0, oswald_e and cl_max are the calibration knobs (glide test or polar).
#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/flight.hpp"
#include "aether/mission.hpp"
#include "aether/powertrain.hpp"

namespace aether {

// Forces on the airframe at one airspeed: the dict of cruise().
struct Aero {
    double q_pa = 0.0;               // Pa, dynamic pressure
    double cl = 0.0;
    double cd = 0.0;
    double l_over_d = 0.0;
    double weight_n = 0.0;           // N
    double lift_n = 0.0;             // N, W*cos(gamma)
    double drag_n = 0.0;             // N
    double drag_parasite_n = 0.0;    // N
    double drag_induced_n = 0.0;     // N
    double thrust_needed_n = 0.0;    // N, D + W*sin(gamma)
    double gamma_deg = 0.0;          // deg, climb angle
    double alpha_deg = 0.0;          // deg, angle of attack
    bool stall = false;              // CL > cl_max
    double aspect_ratio = 0.0;
    double v_stall_ms = 0.0;         // m/s
};

// af: the airframe block (cd0 and oswald_e are what the caller wants used, the live classes
// pass the control values). Throws std::domain_error at v = 0 (Python: ZeroDivisionError).
Aero cruise(double mass_kg, double v, double rho, const Airframe& af, double climb_ms = 0.0);

// DEFAULT_CONTROLS of fixedwing.py
struct CruiseControls {
    double airspeed_ms = 13.0;   // m/s, what the pilot holds
    double climb_ms = 0.0;       // m/s, vertical speed, + up
    double payload_kg = 0.0;     // kg
    double headwind_ms = 0.0;    // m/s, changes ground speed and range, not the airspeed physics
    double altitude_m = 0.0;     // m
    double temp_c = 15.0;        // degC
    double cd0 = 0.035;          // calibration knob, overwritten from the mission's airframe block by LiveCruise
    double oswald_e = 0.8;       // calibration knob, same
    double speed = 1.0;          // simulated seconds per wall-clock second (read by the caller, not by step())
};
inline const CruiseControls DEFAULT_CRUISE_CONTROLS{};

struct CruiseWarnings {
    bool near_stall = false;             // "near stall (below 1.2x stall speed)"
    bool prop_outside_j_range = false;   // "propeller outside measured J range"
    bool motor_over_current = false;     // "motor over-current"
    bool esc_over_current = false;       // "ESC over-current"
    bool pack_over_current = false;      // "pack over-current"
    bool tip_speed = false;              // "propeller tip speed"
    bool flying_backwards = false;       // "flying backwards over the ground"
};

// LiveCruise.last. When the aircraft CANNOT HOLD, Python builds the record from the previous
// record plus the new aero numbers, t, airspeed_ms and warnings = [reason]; the same is done
// here. Fields Python would not have at all (no previous record) are 0 here.
struct CruiseRecord : Aero {
    double t = 0.0;                  // s
    double rho = 0.0;                // kg/m^3
    double airspeed_ms = 0.0;        // m/s
    double ground_speed_ms = 0.0;    // m/s, V*cos(gamma) - headwind
    double duty = 0.0;               // 0..1
    double rpm = 0.0;                // rpm
    double thrust_n = 0.0;           // N, delivered by the propeller
    double advance_ratio = 0.0;      // J
    bool j_in_data = false;          // J inside the measured table
    double eta_prop = 0.0;           // T*V/P of the propeller
    double tip_speed = 0.0;          // m/s
    double u_dc = 0.0;               // V
    double i_pack = 0.0;             // A
    double i_phase = 0.0;            // A, motor phase current
    double soc = 0.0;                // 0..1
    double cell_temp_c = 0.0;        // degC
    double p_pack_in = 0.0;          // W
    double p_pack_loss = 0.0;        // W
    double p_esc_loss = 0.0;         // W
    double p_motor_loss = 0.0;       // W
    double p_shaft = 0.0;            // W
    double p_useful = 0.0;           // W, thrust_needed * airspeed
    double eta_total = 0.0;          // 0..1, pack to shaft
    double eta_overall = 0.0;        // 0..1, p_useful / p_pack_in
    // simplification: at the present consumption, same caveat as the multirotor endurance
    double endurance_left_s = 0.0;   // s
    std::optional<double> range_left_km;   // km, nullopt (Python None) when the ground speed is <= 0
    double distance_km = 0.0;        // km flown so far
    double mass_kg = 0.0;            // kg
    CruiseWarnings warn;
    std::string hold_reason;         // non-empty only in the CANNOT HOLD record: then warnings() == {hold_reason}
    std::vector<std::string> warnings() const;
};

// One row of LiveCruise.history
struct CruiseHistoryRow {
    double t, soc, u_dc, i_pack, airspeed_ms, duty, alpha_deg, p_pack_in;   // s, 0..1, V, A, m/s, 0..1, deg, W
};

struct SweepPoint {
    double v;                          // m/s
    std::optional<double> p_pack_in;   // W, nullopt (Python None) where the chain cannot hold that speed
    double p_drag;                     // W, drag * v
};
struct Sweep {
    double v_stall_ms = 0.0;           // m/s
    std::vector<SweepPoint> points;
};

// Aero plus chain at one airspeed (LiveCruise.solve_at). point is set when the aircraft can
// hold it, else reason says why (the same strings as Python).
struct SolveAt {
    Aero aero;
    std::optional<Point> point;
    std::string reason;
};

class LiveCruise {
public:
    static constexpr const char* kind = "fixed_wing";

    // spec: parsed vehicle JSON like aether/missions/fixedwing_demo.json (cell, pack, inverter,
    // motor, propeller_table, airframe). history: rows kept (0 = unlimited).
    explicit LiveCruise(const nlohmann::json& spec, std::size_t history = 600);

    CruiseControls controls;
    std::size_t history_len;

    double t = 0.0;                 // s
    double distance_m = 0.0;        // m flown over the ground
    double full_wh = 0.0;           // Wh, open-circuit energy of the full pack
    std::string status;             // "CRUISING", "CANNOT HOLD" or "LANDED"
    std::string reason;
    std::optional<CruiseRecord> last;
    std::deque<CruiseHistoryRow> history;

    void reset();
    void set_controls(const CruiseControls& c) { controls = c; }
    // the airframe block with cd0 and oswald_e taken from the controls
    Airframe airframe() const;
    double total_mass() const;      // kg

    SolveAt solve_at(double v, double rho, double climb_ms = 0.0);
    // Pack power vs airspeed, 1.05x to 2.5x stall: the aeroplane's best-speed chart.
    Sweep sweep_power(int n = 20);
    // Advance dt seconds at the commanded airspeed. Returns the new record, or the previous one
    // (nullptr if none) when landed. When it cannot hold, status is "CANNOT HOLD", the clock
    // still runs and the returned record carries the reason as its only warning.
    // Throws std::domain_error when the chain draws 0 W (idle descent, thrust 0): Python's step()
    // divides by that power and raises ZeroDivisionError, ported as it is.
    const CruiseRecord* step(double dt);

    Pack& pack() { return *vehicle_->pack; }
    const Pack& pack() const { return *vehicle_->pack; }
    Powertrain& pt() { return *pt_; }
    PropellerTable& prop() { return *vehicle_->propeller_table; }
    VehicleSummary vehicle_summary() const;

private:
    nlohmann::json spec_;
    Airframe af_spec_;
    std::unique_ptr<Vehicle> vehicle_;
    std::unique_ptr<Powertrain> pt_;
};

}  // namespace aether

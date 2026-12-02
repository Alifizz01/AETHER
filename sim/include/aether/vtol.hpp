// A quadplane flying a whole mission: four lift rotors and one cruise motor on ONE pack.
// Port of aether/sim/vtol.py.
//
//     GROUND -> CLIMB -> TRANSITION -> CRUISE -> BACK-TRANSITION -> DESCENT -> LANDED
//
//     hover phases     the four lift rotors carry the weight (the multirotor chain, RotorShare)
//     cruise           the wing carries the weight, the cruise prop beats drag (the fixed-wing chain)
//     transition       both at once. The wing flies at a set lift coefficient CL_t, so its lift
//                      grows with speed:  L = q * S * CL_t,  rotors carry  W - L.
//                      The controller holds an acceleration a, so the cruise prop must give
//                      T = D + m * a.  It ends when the wing alone can carry W at a safe speed.
//     back-transition  cruise motor off. The controller holds a deceleration; drag gives part of the
//                      braking force, the lift rotors tilt with the airframe and give the rest:
//                      F_b = m * a_dec - D,  rotor thrust = sqrt((W - L)^2 + F_b^2).
//                      (ArduPilot's quadplane code also flies its transitions to rate targets.)
//
// Both chains draw from the same pack at the same instant during transition, so each one sees the
// other's current (RotorShare::i_other) and the bus sags by the total. Solved by a short fixed point.
//
// The point of the model: hover is power-hungry, cruise is cheap. Energy is booked per phase, so the
// mission report shows where the battery actually went.
//
// simplification: climb and descent are flown at hover thrust (T = W). The extra climb power, W*vz
//   in the ideal case, is not in the chain because the static propeller has no axial-inflow data.
//   It is reported separately as p_climb_ideal so its size is visible.
// simplification: lift rotors in edgewise flow during transition are treated as in hover; their
//   drag in cruise is the cd0_lift_system knob (booms plus stopped props).
// simplification: transition and cruise at constant altitude, no wind gradient, no pitch dynamics.
#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/fixedwing.hpp"
#include "aether/flight.hpp"
#include "aether/mission.hpp"
#include "aether/powertrain.hpp"
#include "aether/shared_pack.hpp"

namespace aether {

// vtol.PHASES. Python holds the phase as a string; phase_name() gives it back exactly.
enum class FlightPhase { Ground, Climb, Transition, Cruise, BackTransition, Descent, Landed };
// "GROUND", "CLIMB", "TRANSITION", "CRUISE", "BACK-TRANSITION", "DESCENT", "LANDED"
const char* phase_name(FlightPhase p);

// DEFAULT_CONTROLS of vtol.py
struct VtolControls {
    double altitude_m = 40.0;           // m, cruise altitude above the pad
    double cruise_speed_ms = 15.0;      // m/s
    double cruise_km = 2.0;             // km flown in cruise
    double climb_ms = 2.0;              // m/s
    double descent_ms = 1.5;            // m/s
    double transition_cl = 0.7;         // knob: wing lift coefficient held while speeding up
    double transition_accel_ms2 = 1.5;  // m/s^2, knob: forward acceleration the controller holds
    double back_decel_ms2 = 1.5;        // m/s^2, knob: deceleration held in the back-transition
    double payload_kg = 0.0;            // kg
    double headwind_ms = 0.0;           // m/s
    double temp_c = 15.0;               // degC
    double speed = 1.0;                 // simulated seconds per wall-clock second (read by the caller, not by step())
};
inline const VtolControls DEFAULT_VTOL_CONTROLS{};

// energy_wh / seconds dicts of the Python record and of LiveVTOL: one number per flown phase
// (CLIMB, TRANSITION, CRUISE, BACK-TRANSITION, DESCENT), in that order.
struct PhaseTotals {
    double climb = 0.0, transition = 0.0, cruise = 0.0, back_transition = 0.0, descent = 0.0;
    double& operator[](FlightPhase p);   // throws std::out_of_range for Ground and Landed
    double sum() const { return climb + transition + cruise + back_transition + descent; }
};

struct VtolWarnings {
    bool pack_over_current = false;            // "pack over-current"
    bool lift_motor_over_current = false;      // "lift motor over-current"
    bool cruise_motor_over_current = false;    // "cruise motor over-current"
    bool cruise_prop_outside_j = false;        // "cruise prop outside measured J range"
};

// LiveVTOL.last
struct VtolRecord {
    double t = 0.0;                  // s
    FlightPhase phase = FlightPhase::Ground;   // the phase this step was flown in
    double altitude_m = 0.0;         // m
    double airspeed_ms = 0.0;        // m/s
    double accel_ms2 = 0.0;          // m/s^2
    double cruise_done_km = 0.0;     // km flown in cruise so far
    double rho = 0.0;                // kg/m^3
    double mass_kg = 0.0;            // kg
    double weight_n = 0.0;           // N
    double wing_lift_n = 0.0;        // N
    double rotor_lift_n = 0.0;       // N the lift rotors have to carry
    double rotor_thrust_n = 0.0;     // N, 4 lift rotors together, as delivered
    double drag_n = 0.0;             // N
    std::optional<double> alpha_deg; // deg, nullopt (Python None) in CLIMB and DESCENT
    double duty_lift = 0.0;          // 0..1
    double rpm_lift = 0.0;           // rpm
    double duty_fwd = 0.0;           // 0..1
    double rpm_fwd = 0.0;            // rpm
    double thrust_fwd_n = 0.0;       // N
    double i_lift = 0.0;             // A, four lift rotors together
    double i_fwd = 0.0;              // A, cruise motor
    double i_pack = 0.0;             // A
    double u_dc = 0.0;               // V
    double soc = 0.0;                // 0..1
    double p_lift = 0.0;             // W
    double p_fwd = 0.0;              // W
    double p_pack_in = 0.0;          // W
    double p_climb_ideal = 0.0;      // W, W*vz, only in CLIMB (see the simplification above)
    PhaseTotals energy_wh;           // Wh booked so far, per phase
    PhaseTotals seconds;             // s flown so far, per phase
    VtolWarnings warn;
    std::vector<std::string> warnings() const;
};

// One row of LiveVTOL.history
struct VtolHistoryRow {
    double t, soc, u_dc, i_pack, p_lift, p_fwd, altitude_m, airspeed_ms;   // s, 0..1, V, A, W, W, m, m/s
};

class LiveVTOL {
public:
    static constexpr const char* kind = "vtol";

    // spec: parsed vehicle JSON like aether/missions/vtol_demo.json (cell, pack, inverter, motor,
    // propeller, propeller_table, airframe). history: rows kept (0 = unlimited).
    explicit LiveVTOL(const nlohmann::json& spec, std::size_t history = 900);

    VtolControls controls;
    std::size_t history_len;

    double t = 0.0;                 // s
    FlightPhase phase = FlightPhase::Ground;
    std::string status;             // phase name, or "FAILED" (then phase is Landed)
    std::string reason;             // why it failed, "" otherwise
    double alt = 0.0;               // m above the pad
    double v = 0.0;                 // m/s, airspeed
    double x = 0.0;                 // m, ground distance flown in cruise
    PhaseTotals energy;             // Wh per phase
    PhaseTotals seconds;            // s per phase
    std::optional<VtolRecord> last;
    std::deque<VtolHistoryRow> history;

    // Full pack, GROUND, everything zero. Controls are kept.
    void reset();
    // From GROUND: start CLIMB. From LANDED: reset first, then CLIMB. Any other phase: nothing.
    void launch();
    void set_controls(const VtolControls& c) { controls = c; }
    double mass() const;            // kg: dry + payload + pack
    // the airframe block with cd0 = cd0 + cd0_lift_system (the drag of booms and stopped rotors)
    const Airframe& airframe() const { return af_; }

    // Advance by up to dt seconds. Transitions are sub-stepped (0.25 s, other phases 5 s) and a
    // call returns after one transition sub-step so a live view can follow the manoeuvre.
    // Returns the last record, nullptr before the first step. Failures (thrust unreachable,
    // solver not converged) set status "FAILED", the reason and phase Landed; they do not throw.
    const VtolRecord* step(double dt);

    Pack& pack() { return *vehicle_->pack; }
    const Pack& pack() const { return *vehicle_->pack; }
    PropellerTable& prop() { return *vehicle_->propeller_table; }
    VehicleSummary vehicle_summary() const;

private:
    // Lift rotors at a total thrust, cruise prop at a thrust, same pack. Fixed point on currents.
    std::pair<std::optional<Point>, std::optional<Point>> solve(double rotor_thrust_total,
                                                                double fwd_thrust, double rho);
    double substep(double dt);

    nlohmann::json spec_;
    Airframe af_spec_;              // the spec's airframe block as written
    Airframe af_;                   // the same with cd0 + cd0_lift_system
    std::unique_ptr<Vehicle> vehicle_;
    std::unique_ptr<RotorShare> lift_bus_, cruise_bus_;
    std::unique_ptr<Powertrain> lift_, fwd_;
};

}  // namespace aether

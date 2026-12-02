// Live flight of a multirotor holding position in wind. Port of aether/sim/flight.py.
//
// Physics added on top of the AETHER chain, kept deliberately small:
//
//   air density   rho = p / (R * T),  p from the ISA troposphere formula at the given altitude,
//                 T the given ambient temperature (not the ISA lapse), R = 287.05 J/(kg K)
//
//   station keeping in wind (steady, no climb):
//                 drag  D = 0.5 * rho * CdA * v_wind^2          horizontal, with the wind
//                 weight W = m * g                              vertical
//                 the airframe tilts into the wind until the thrust vector cancels both:
//                 total thrust T = sqrt(W^2 + D^2),  tilt theta = atan(D / W)
//                 per rotor  T / n_rotors
//
// simplification: no translational lift. Real rotors in a crosswind gain some efficiency, so
//   the thrust and power here are conservative (slightly too high) in wind.
// simplification: CdA does not change with tilt. Calibration knob: cda_m2, measure it or fit it
//   from a logged tilt angle (theta = atan(D / W) gives CdA directly).
// simplification: all rotors share thrust equally (see RotorShare).
//
// The gust profile is a fixed sum of sines, so a run is reproducible: same settings, same flight.
#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "aether/mission.hpp"
#include "aether/powertrain.hpp"
#include "aether/shared_pack.hpp"

namespace aether {

inline constexpr double G = 9.81;        // m/s^2
inline constexpr double R_AIR = 287.05;  // J/(kg K)

// kg/m^3 at altitude_m (m) and ambient temp_c (degC)
double air_density(double altitude_m = 0.0, double temp_c = 15.0);

struct StationKeeping {
    double weight_n = 0.0;               // N
    double drag_n = 0.0;                 // N
    double total_thrust_n = 0.0;         // N, all rotors
    double thrust_per_rotor_n = 0.0;     // N
    double tilt_deg = 0.0;               // deg
};
StationKeeping station_keeping(double mass_kg, double wind_ms, double rho, double cda_m2,
                               int n_rotors = 4, double g = G);

// Wind speed (m/s) at time t (s): the mean, modulated by up to +-intensity (0..1) of itself.
double gust(double t, double mean_ms, double intensity);

enum class WindFrom { Left, Right };   // Python: the strings "left" / "right"

// DEFAULT_CONTROLS of flight.py: the member initialisers are the Python defaults.
struct FlightControls {
    double dry_mass_kg = 0.55;   // kg, airframe, motors, ESCs, electronics: everything except pack and payload
    double payload_kg = 0.0;     // kg
    double wind_ms = 0.0;        // m/s, mean wind
    WindFrom wind_from = WindFrom::Left;   // which side the wind comes from (side view)
    double gust = 0.0;           // 0..1
    double altitude_m = 0.0;     // m
    double temp_c = 15.0;        // degC
    double cda_m2 = 0.03;        // m^2, calibration knob: drag area of the airframe (Cd times frontal area)
    double speed = 1.0;          // simulated seconds per wall-clock second (read by the caller, not by step())
};
inline const FlightControls DEFAULT_FLIGHT_CONTROLS{};

// Why the record has warnings. warnings() gives the Python list of strings, in Python's order.
struct FlightWarnings {
    bool motor_over_current = false;   // "motor over-current"
    bool esc_over_current = false;     // "ESC over-current"
    bool pack_over_current = false;    // "pack over-current"
    bool tip_speed = false;            // "propeller tip speed"
    bool low_headroom = false;         // "low thrust headroom (<1.3x)"
};

// LiveFlight.last: every key of the Python record. Quantities of the whole aircraft are summed
// over the rotors; the *_per_rotor_* and chain values (duty, rpm, u_dc, ...) are one rotor's.
struct FlightRecord : StationKeeping {
    double t = 0.0;                          // s
    double rho = 0.0;                        // kg/m^3
    double wind_ms = 0.0;                    // m/s, wind now (gust applied)
    double duty = 0.0;                       // 0..1
    double rpm = 0.0;                        // rpm
    double thrust_per_rotor_actual_n = 0.0;  // N
    double ceiling_per_rotor_n = 0.0;        // N at full throttle
    double headroom = 0.0;                   // ceiling / needed, +inf if nothing is needed
    double u_dc = 0.0;                       // V, bus voltage under load
    double i_pack = 0.0;                     // A, whole pack
    double i_phase = 0.0;                    // A, phase current of one motor
    double soc = 0.0;                        // 0..1
    double cell_temp_c = 0.0;                // degC
    double p_pack_in = 0.0;                  // W, all rotors
    double p_pack_loss = 0.0;                // W
    double p_esc_loss = 0.0;                 // W
    double p_motor_loss = 0.0;               // W
    double p_shaft = 0.0;                    // W
    double eta_total = 0.0;                  // 0..1, pack to shaft
    double tip_speed = 0.0;                  // m/s
    double figure_of_merit = 0.0;            // 0..1
    // simplification: endurance at the present current; sag growth near empty makes it optimistic late on
    double endurance_left_s = 0.0;           // s, +inf at zero current
    double mass_kg = 0.0;                    // kg, whole aircraft
    FlightWarnings warn;
    std::vector<std::string> warnings() const;
};

// One row of LiveFlight.history
struct FlightHistoryRow {
    double t, soc, u_dc, i_pack, tilt_deg, duty, wind_ms, p_pack_in;   // s, 0..1, V, A, deg, 0..1, m/s, W
};

// Steps a multirotor through time under the current controls. Every number comes from the
// AETHER chain: this class only decides what thrust is needed and keeps the clock.
class LiveFlight {
public:
    // spec: parsed vehicle JSON like aether/missions/mission_demo.json (cell, pack, inverter,
    // motor, propeller). Throws if a block is missing. history: rows kept (0 = unlimited, as
    // Python's history[-0:] does).
    explicit LiveFlight(const nlohmann::json& spec, int n_rotors = 4, std::size_t history = 600);

    FlightControls controls;
    int n;                          // rotors
    std::size_t history_len;

    double t = 0.0;                 // s
    std::string status;             // "FLYING" or "LANDED"
    std::string reason;             // why it landed, "" while flying
    std::optional<FlightRecord> last;
    std::deque<FlightHistoryRow> history;

    // Full pack, clock to zero, history empty. Controls are kept.
    void reset();
    void set_controls(const FlightControls& c) { controls = c; }
    double total_mass() const;      // kg: dry + payload + pack

    // Advance dt seconds. Returns the new record, or the previous one (nullptr if none) when it
    // is not flying or just landed.
    const FlightRecord* step(double dt);

    Pack& pack() { return *vehicle_->pack; }
    const Pack& pack() const { return *vehicle_->pack; }
    Powertrain& pt() { return *pt_; }
    VehicleSummary vehicle_summary() const;

private:
    nlohmann::json spec_;
    std::unique_ptr<Vehicle> vehicle_;
    std::unique_ptr<RotorShare> share_;
    std::unique_ptr<Powertrain> pt_;
};

}  // namespace aether

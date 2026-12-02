// VTOL quadplane flying a mission: LiveVTOL of the sim layer.
// Two powertrains on ONE pack: four lift rotors (the propeller block) and one cruise motor on the measured
// propeller table. Both use the same motor and inverter spec, so those blocks share their spec parameters.
// LiveVTOL has no BMS, so there is no BMS block.
#include "vehiclemodel.hpp"

#include "aether/vtol.hpp"

#include <cmath>

using nlohmann::json;
using vm::fmt;
using vm::named;

#define V(field) (r ? r->field : vm::nan())

namespace {
using aether::FlightPhase;
using aether::VtolControls;
using aether::VtolRecord;

constexpr double kRowCruise = 0, kRowLift = 152;

QString phaseText(FlightPhase p)
{
    const QString s = QString::fromLatin1(aether::phase_name(p));
    return s.left(1) + s.mid(1).toLower();  // "BACK-TRANSITION" as "Back-transition"
}

class Vtol : public VehicleModel {
public:
    explicit Vtol(const json& spec) : sim_(spec, 60)
    {
        Layout& L = layout_;
        L.nodes = {{"vehicle", "Vehicle", ""},
                   {"pack", "Pack", "vehicle"},
                   {"cell", "Cell", "pack"},
                   {"inv_lift", "ESC x4 (lift)", "vehicle"},
                   {"motor_lift", "Motor x4 (lift)", "vehicle"},
                   {"prop_lift", "Propeller x4 (lift)", "vehicle"},
                   {"inv_cruise", "ESC (cruise)", "vehicle"},
                   {"motor_cruise", "Motor (cruise)", "vehicle"},
                   {"prop_cruise", "Propeller (cruise)", "vehicle"},
                   {"airframe", "Airframe", "vehicle"},
                   {"environment", "Environment", ""}};
        // Cruise chain on the top row, lift chain and pack on the bottom row. The airframe sits on the top row,
        // the environment above it.
        L.blocks = {vm::block("pack", "Pack", BlockKind::Battery, 0, kRowLift),
                    vm::block("inv_cruise", "ESC", BlockKind::Inverter, 1, kRowCruise),
                    vm::block("motor_cruise", "Motor", BlockKind::Motor, 2, kRowCruise),
                    vm::block("prop_cruise", "Propeller", BlockKind::Propeller, 3, kRowCruise),
                    vm::block("airframe", "Airframe", BlockKind::Airframe, 4, kRowCruise),
                    vm::block("environment", "Environment", BlockKind::Environment, 4, -124),
                    vm::block("inv_lift", "ESC x4", BlockKind::Inverter, 1, kRowLift),
                    vm::block("motor_lift", "Motor x4", BlockKind::Motor, 2, kRowLift),
                    vm::block("prop_lift", "Propeller x4", BlockKind::Propeller, 3, kRowLift)};
        // The order sets the ports: the environment takes the upper input of the airframe, the lift
        // feedback is added before the pack wire so that it takes the upper input of the lift ESC.
        L.wires = {{"w_pack_esc_c", "pack", "inv_cruise"},
                   {"w_esc_motor_c", "inv_cruise", "motor_cruise"},
                   {"w_motor_prop_c", "motor_cruise", "prop_cruise"},
                   {"w_env_air", "environment", "airframe"},
                   {"w_prop_air_c", "prop_cruise", "airframe"},
                   {"w_air_esc_l", "airframe", "inv_lift"},
                   {"w_air_esc_c", "airframe", "inv_cruise"},
                   {"w_pack_esc_l", "pack", "inv_lift"},
                   {"w_esc_motor_l", "inv_lift", "motor_lift"},
                   {"w_motor_prop_l", "motor_lift", "prop_lift"},
                   {"w_prop_air_l", "prop_lift", "airframe"}};
        L.scopes = {{"Bus voltage", "V", {"u_dc"}},
                    {"Currents", "A", {"i_pack", "i_lift", "i_fwd"}},
                    {"Power flow", "W", {"p_pack_in", "p_lift", "p_fwd"}},
                    {"Forces", "N", {"weight_n", "rotor_thrust_n", "wing_lift_n", "thrust_fwd_n", "drag_n"}}};

        ctl_.add("altitude_m", "vehicle", "Mission", "Cruise altitude", "m", 5, 500, 0, &VtolControls::altitude_m);
        ctl_.add("cruise_speed_ms", "vehicle", "Mission", "Cruise speed", "m/s", 5, 40, 1, &VtolControls::cruise_speed_ms);
        ctl_.add("cruise_km", "vehicle", "Mission", "Cruise distance", "km", 0.1, 50, 2, &VtolControls::cruise_km);
        ctl_.add("climb_ms", "vehicle", "Mission", "Climb rate", "m/s", 0.5, 10, 1, &VtolControls::climb_ms);
        ctl_.add("descent_ms", "vehicle", "Mission", "Descent rate", "m/s", 0.5, 10, 1, &VtolControls::descent_ms);
        ctl_.add("transition_cl", "vehicle", "Transition (calibration)", "Wing CL, transition", "", 0.2, 1.2, 2,
                 &VtolControls::transition_cl);
        ctl_.add("transition_accel_ms2", "vehicle", "Transition (calibration)", "Forward acceleration", "m/s2", 0.2, 5, 2,
                 &VtolControls::transition_accel_ms2);
        ctl_.add("back_decel_ms2", "vehicle", "Transition (calibration)", "Brake decel.", "m/s2", 0.2, 5, 2,
                 &VtolControls::back_decel_ms2);
        ctl_.add("payload_kg", "airframe", "Controls", "Payload", "kg", 0, 20, 3, &VtolControls::payload_kg);
        ctl_.add("headwind_ms", "environment", "Controls", "Headwind", "m/s", -10, 30, 1, &VtolControls::headwind_ms);
        ctl_.add("temp_c", "environment", "Controls", "Air temperature", "degC", -40, 60, 0, &VtolControls::temp_c);
    }

    VehicleType type() const override { return VehicleType::Vtol; }
    const Layout& layout() const override { return layout_; }
    void reset() override
    {
        sim_.reset();
        px_.clear();
        py_.clear();
        lastPathT_ = -1;
        transitionM_ = 0;
    }
    bool canLaunch() const override { return true; }
    bool onGround() const override { return sim_.phase == FlightPhase::Ground; }
    void launch() override { sim_.launch(); }
    void step(double dt) override
    {
        sim_.step(dt);
        if (sim_.last && sim_.last->t > lastPathT_) {  // one path point per new record
            const VtolRecord& r = *sim_.last;
            // simplification: the sim books ground distance in cruise only (x). The distance of the two transitions
            // is added here as airspeed times time, with no wind, so that the path shows them.
            if (lastPathT_ >= 0 && (r.phase == FlightPhase::Transition || r.phase == FlightPhase::BackTransition))
                transitionM_ += r.airspeed_ms * (r.t - lastPathT_);
            lastPathT_ = r.t;
            px_.push_back(sim_.x + transitionM_);
            py_.push_back(sim_.alt);
        }
    }
    bool hasRecord() const override { return sim_.last.has_value(); }
    double time() const override { return sim_.t; }
    double recordTime() const override { return sim_.last ? sim_.last->t : 0.0; }
    double soc() const override { return sim_.pack().soc(); }
    double enduranceS() const override { return vm::nan(); }  // the record has no endurance field
    QString status() const override { return QString::fromStdString(sim_.status); }
    QString reason() const override { return QString::fromStdString(sim_.reason); }
    EndState endState() const override
    {
        if (sim_.status == "FAILED") return EndState::Failed;
        return sim_.phase == FlightPhase::Landed ? EndState::Finished : EndState::Flying;
    }
    QString title() const override { return QString::fromStdString(sim_.vehicle_summary().title); }

    QMap<QString, QString> wireLabels() const override
    {
        const VtolRecord* r = rec();
        return {{"w_pack_esc_c", named("u_dc", V(u_dc), 1, "V") + "\n" + named("i_fwd", V(i_fwd), 1, "A")},
                {"w_pack_esc_l", named("i_lift", V(i_lift), 1, "A")},
                {"w_esc_motor_c", named("duty_fwd", V(duty_fwd) * 100, 0, "%")},
                {"w_esc_motor_l", named("duty_lift", V(duty_lift) * 100, 0, "%")},
                {"w_motor_prop_c", named("n", V(rpm_fwd), 0, "rpm") + "\n" + named("p_fwd", V(p_fwd), 0, "W")},
                {"w_motor_prop_l", named("n", V(rpm_lift), 0, "rpm") + "\n" + named("p_lift", V(p_lift), 0, "W")},
                {"w_prop_air_c", named("thrust_fwd_n", V(thrust_fwd_n), 2, "N")},
                {"w_prop_air_l", named("thrust (x4)", V(rotor_thrust_n), 1, "N")},
                {"w_env_air", named("rho", V(rho), 3, "kg/m3")},
                {"w_air_esc_l", named("rotor_thrust_n", V(rotor_thrust_n), 1, "N") + " demanded"},
                {"w_air_esc_c", named("thrust_fwd_n", V(thrust_fwd_n), 2, "N") + " demanded"}};
    }

    QMap<QString, QString> badges() const override
    {
        const VtolRecord* r = rec();
        return {{"pack", named("SOC", soc() * 100, 1, "%")},
                {"inv_cruise", named("duty", V(duty_fwd) * 100, 0, "%")},
                {"inv_lift", named("duty", V(duty_lift) * 100, 0, "%")},
                {"motor_cruise", fmt(V(rpm_fwd), 0, "rpm")},
                {"motor_lift", fmt(V(rpm_lift), 0, "rpm")},
                {"prop_cruise", fmt(V(thrust_fwd_n), 2, "N")},
                {"prop_lift", fmt(V(rotor_thrust_n), 1, "N")},
                {"airframe", phaseText(sim_.phase)},
                {"environment", fmt(sim_.controls.headwind_ms, 1, "m/s")}};
    }

    QVector<Warning> warnings() const override
    {
        QVector<Warning> w;
        if (const VtolRecord* r = rec()) {
            if (r->warn.pack_over_current) w.push_back({"pack over-current", "pack"});
            if (r->warn.lift_motor_over_current) w.push_back({"lift motor over-current", "motor_lift"});
            if (r->warn.cruise_motor_over_current) w.push_back({"cruise motor over-current", "motor_cruise"});
            if (r->warn.cruise_prop_outside_j) w.push_back({"cruise prop outside measured J range", "prop_cruise"});
        }
        return w;
    }

    QVector<Sample> samples() const override
    {
        QVector<Sample> s;
        const VtolRecord* r = rec();
        if (!r) return s;
        return {{0, "u_dc", r->u_dc},
                {1, "i_pack", r->i_pack},
                {1, "i_lift", r->i_lift},
                {1, "i_fwd", r->i_fwd},
                {2, "p_pack_in", r->p_pack_in},
                {2, "p_lift", r->p_lift},
                {2, "p_fwd", r->p_fwd},
                {3, "weight_n", r->weight_n},
                {3, "rotor_thrust_n", r->rotor_thrust_n},
                {3, "wing_lift_n", r->wing_lift_n},
                {3, "thrust_fwd_n", r->thrust_fwd_n},
                {3, "drag_n", r->drag_n}};
    }

    Sketch sketch() const override
    {
        const VtolRecord* r = rec();
        Sketch s;
        s.body = Sketch::Aircraft;
        s.hasWind = true;
        s.windName = "Headwind";
        s.windMs = sim_.controls.headwind_ms;
        s.windToRight = sim_.controls.headwind_ms < 0;
        if (!r) {
            s.arrows = {{"Weight", 0, -sim_.mass() * aether::G, 0}};
            s.caption = "VTOL, on the ground";
            return s;
        }
        s.pitchDeg = r->alpha_deg ? *r->alpha_deg : 0.0;
        // The rotors carry rotor_lift_n; thrust beyond that is the braking part of the back-transition
        // (rotor_thrust^2 = lift^2 + brake^2, see the header of the sim layer).
        const double lift = r->rotor_thrust_n > 1e-6 ? r->rotor_lift_n : 0.0;
        const double brake = std::sqrt(std::max(0.0, r->rotor_thrust_n * r->rotor_thrust_n - lift * lift));
        s.arrows = {{"Weight", 0, -r->weight_n, 0, 0},
                    {"Drag", -r->drag_n, 0, 1, 0},
                    {"Rotor thrust", -brake, lift, 2, -40},
                    {"Wing lift", 0, r->wing_lift_n, 3, 14},
                    {"Cruise thrust", r->thrust_fwd_n, 0, 5, 0}};
        s.caption = QString("VTOL, %1, angle of attack %2").arg(phaseText(r->phase)).arg(
            r->alpha_deg ? QString::number(*r->alpha_deg, 'f', 1) + " deg" : QString("not defined"));
        return s;
    }

    bool path(PathData& out) override
    {
        out.x = px_;
        out.y = py_;
        out.hasNow = !px_.isEmpty();
        if (out.hasNow) {
            out.nowX = px_.last();
            out.nowY = py_.last();
        }
        return true;
    }

    QString nodeTitle(const QString& node) const override
    {
        static const QMap<QString, QString> t = {{"pack", "Pack"},
                                                  {"cell", "Cell"},
                                                  {"inv_lift", "ESC x4 (lift)"},
                                                  {"motor_lift", "Motor x4 (lift)"},
                                                  {"prop_lift", "Propeller x4 (lift)"},
                                                  {"inv_cruise", "ESC (cruise)"},
                                                  {"motor_cruise", "Motor (cruise)"},
                                                  {"prop_cruise", "Propeller (cruise, measured table)"},
                                                  {"airframe", "Airframe"},
                                                  {"environment", "Environment"}};
        return node == "vehicle" ? "Vehicle: VTOL quadplane" : t.value(node, node);
    }

    QVector<QPair<QString, QString>> specBlocks(const QString& node) const override
    {
        if (node == "pack") return {{"pack", "Pack (spec)"}};
        if (node == "cell") return {{"cell", "Cell (spec)"}};
        if (node == "inv_lift" || node == "inv_cruise") return {{"inverter", "ESC (spec, shared by both chains)"}};
        if (node == "motor_lift" || node == "motor_cruise") return {{"motor", "Motor (spec, shared by both chains)"}};
        if (node == "prop_lift") return {{"propeller", "Lift propeller (spec)"}};
        if (node == "prop_cruise") return {{"propeller_table", "Cruise propeller (spec)"}};
        if (node == "airframe") return {{"airframe", "Airframe (spec)"}};
        return {};
    }

    QVector<Param> controls(const QString& node) const override { return ctl_.params(sim_.controls, node); }
    bool setControl(const QString& key, double v) override { return ctl_.set(sim_.controls, key, v); }
    QMap<QString, double> controlValues() const override { return ctl_.values(sim_.controls); }
    void setSpeedControl(double f) override { sim_.controls.speed = f; }

    QVector<Param> live(const QString& node) const override
    {
        const VtolRecord* r = rec();
        using vm::liveParam;
        QVector<Param> p;
        if (node == "vehicle") {
            p = {liveParam("soc", "State of charge", "%", soc() * 100, 1),
                 liveParam("altitude_m", "Altitude", "m", V(altitude_m), 1),
                 liveParam("airspeed_ms", "Airspeed", "m/s", V(airspeed_ms), 1),
                 liveParam("accel_ms2", "Acceleration", "m/s2", V(accel_ms2), 2),
                 liveParam("cruise_done_km", "Cruise flown", "km", V(cruise_done_km), 3),
                 liveParam("p_pack_in", "Pack power", "W", V(p_pack_in), 0),
                 liveParam("energy_climb", "Energy in climb", "Wh", sim_.energy.climb, 2),
                 liveParam("energy_transition", "Energy in transition", "Wh", sim_.energy.transition, 2),
                 liveParam("energy_cruise", "Energy in cruise", "Wh", sim_.energy.cruise, 2),
                 liveParam("energy_back", "Energy, back-trans.", "Wh", sim_.energy.back_transition, 2),
                 liveParam("energy_descent", "Energy in descent", "Wh", sim_.energy.descent, 2)};
        } else if (node == "pack") {
            p = {liveParam("u_dc", "Bus voltage (load)", "V", V(u_dc), 2),
                 liveParam("i_pack", "Pack current", "A", V(i_pack), 2),
                 liveParam("p_pack_in", "Pack power", "W", V(p_pack_in), 0),
                 liveParam("soc", "State of charge", "%", soc() * 100, 1)};
        } else if (node == "cell") {
            p = {liveParam("soc", "State of charge", "%", soc() * 100, 1)};
        } else if (node == "inv_lift") {
            p = {liveParam("duty_lift", "Duty (throttle)", "%", V(duty_lift) * 100, 1),
                 liveParam("i_lift", "Current, four rotors", "A", V(i_lift), 2)};
        } else if (node == "inv_cruise") {
            p = {liveParam("duty_fwd", "Duty (throttle)", "%", V(duty_fwd) * 100, 1),
                 liveParam("i_fwd", "Current", "A", V(i_fwd), 2)};
        } else if (node == "motor_lift") {
            p = {liveParam("rpm_lift", "Speed", "rpm", V(rpm_lift), 0),
                 liveParam("p_lift", "Power, four rotors", "W", V(p_lift), 0)};
        } else if (node == "motor_cruise") {
            p = {liveParam("rpm_fwd", "Speed", "rpm", V(rpm_fwd), 0),
                 liveParam("p_fwd", "Pack power", "W", V(p_fwd), 0)};
        } else if (node == "prop_lift") {
            p = {liveParam("rpm_lift", "Speed", "rpm", V(rpm_lift), 0),
                 liveParam("rotor_thrust_n", "Thrust, four rotors", "N", V(rotor_thrust_n), 2),
                 liveParam("rotor_lift_n", "Rotor lift needed", "N", V(rotor_lift_n), 2)};
        } else if (node == "prop_cruise") {
            p = {liveParam("rpm_fwd", "Speed", "rpm", V(rpm_fwd), 0),
                 liveParam("thrust_fwd_n", "Thrust", "N", V(thrust_fwd_n), 2)};
        } else if (node == "airframe") {
            p = {liveParam("mass_kg", "All-up mass", "kg", mass(), 3),
                 liveParam("weight_n", "Weight", "N", V(weight_n), 2),
                 liveParam("wing_lift_n", "Wing lift", "N", V(wing_lift_n), 2),
                 liveParam("drag_n", "Drag", "N", V(drag_n), 2),
                 liveParam("alpha_deg", "Angle of attack", "deg", r && r->alpha_deg ? *r->alpha_deg : vm::nan(), 1),
                 liveParam("p_climb_ideal", "Climb power W*vz", "W", V(p_climb_ideal), 0)};
        } else if (node == "environment") {
            p = {liveParam("rho", "Air density", "kg/m3", V(rho), 3)};
        }
        return p;
    }

private:
    const VtolRecord* rec() const { return sim_.last ? &*sim_.last : nullptr; }
    double mass() const { return sim_.last ? sim_.last->mass_kg : sim_.mass(); }  // known at build time

    aether::LiveVTOL sim_;
    Layout layout_;
    ControlTable<VtolControls> ctl_;
    QVector<double> px_, py_;
    double lastPathT_ = -1, transitionM_ = 0;
};
}  // namespace

std::unique_ptr<VehicleModel> makeVtol(const json& spec) { return std::make_unique<Vtol>(spec); }

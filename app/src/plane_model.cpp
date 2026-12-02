// Fixed wing in cruise: LiveCruise of the sim layer.
// Blocks: Pack (with its Cell), ESC (the inverter), Motor, Propeller (measured table), Airframe.
// LiveCruise has no BMS, so there is no BMS block.
#include "vehiclemodel.hpp"

#include "bestspeeds.hpp"

#include "aether/fixedwing.hpp"

#include <cmath>

using nlohmann::json;
using vm::fmt;
using vm::named;

// V: a field of the chain (needs a record the chain really produced), A: a field of the aerodynamics (also real in a
// CANNOT HOLD record, because the airframe is evaluated before the chain is asked).
#define V(field) (r ? r->field : vm::nan())
#define A(field) (a ? a->field : vm::nan())

namespace {
using aether::CruiseControls;
using aether::CruiseRecord;

class Plane : public VehicleModel {
public:
    explicit Plane(const json& spec) : sim_(spec, 60)
    {
        Layout& L = layout_;
        L.nodes = {{"vehicle", "Vehicle", ""},          {"pack", "Pack", "vehicle"},
                   {"cell", "Cell", "pack"},            {"inverter", "ESC", "vehicle"},
                   {"motor", "Motor", "vehicle"},       {"propeller", "Propeller", "vehicle"},
                   {"airframe", "Airframe", "vehicle"}, {"environment", "Environment", ""}};
        L.blocks = {vm::block("pack", "Pack", BlockKind::Battery, 0, 0),
                    vm::block("inverter", "ESC", BlockKind::Inverter, 1, 0),
                    vm::block("motor", "Motor", BlockKind::Motor, 2, 0),
                    vm::block("propeller", "Propeller", BlockKind::Propeller, 3, 0),
                    vm::block("airframe", "Airframe", BlockKind::Airframe, 4, 0),
                    vm::block("environment", "Environment", BlockKind::Environment, 4, -130)};
        L.wires = {{"w_pack_esc", "pack", "inverter"},     {"w_esc_motor", "inverter", "motor"},
                   {"w_motor_prop", "motor", "propeller"}, {"w_env_air", "environment", "airframe"},
                   {"w_prop_air", "propeller", "airframe"}, {"w_air_esc", "airframe", "inverter"}};
        L.scopes = {{"Bus voltage", "V", {"u_dc"}},
                    {"Currents", "A", {"i_pack", "i_phase"}},
                    {"Power flow", "W", {"p_pack_in", "p_shaft", "p_motor_loss", "p_esc_loss", "p_pack_loss"}},
                    {"Speed", "m/s", {"airspeed_ms", "ground_speed_ms", "v_stall_ms"}}};

        const QString g = "Controls";
        ctl_.add("airspeed_ms", "vehicle", "Flight", "Airspeed", "m/s", 1, 60, 1, &CruiseControls::airspeed_ms);
        ctl_.add("climb_ms", "vehicle", "Flight", "Climb rate", "m/s", -10, 10, 1, &CruiseControls::climb_ms);
        ctl_.add("payload_kg", "airframe", g, "Payload", "kg", 0, 20, 3, &CruiseControls::payload_kg);
        ctl_.add("cd0", "airframe", g, "cd0 (calibration)", "", 0.001, 0.5, 4, &CruiseControls::cd0);
        ctl_.add("oswald_e", "airframe", g, "Oswald e (calib.)", "", 0.3, 1, 2,
                 &CruiseControls::oswald_e);
        ctl_.add("headwind_ms", "environment", g, "Headwind", "m/s", -10, 30, 1, &CruiseControls::headwind_ms);
        ctl_.add("altitude_m", "environment", g, "Altitude", "m", 0, 6000, 0, &CruiseControls::altitude_m);
        ctl_.add("temp_c", "environment", g, "Air temperature", "degC", -40, 60, 0, &CruiseControls::temp_c);
    }

    VehicleType type() const override { return VehicleType::Plane; }
    const Layout& layout() const override { return layout_; }
    void reset() override
    {
        sim_.reset();
        hadGood_ = false;
        curveKey_.clear();  // a full pack changes the curve
    }
    void step(double dt) override
    {
        sim_.step(dt);
        hadGood_ = hadGood_ || (sim_.last && sim_.last->hold_reason.empty());
    }
    bool hasRecord() const override { return sim_.last.has_value(); }
    double time() const override { return sim_.t; }
    double recordTime() const override { return sim_.last ? sim_.last->t : 0.0; }
    double soc() const override { return sim_.pack().soc(); }
    double enduranceS() const override
    {
        const CruiseRecord* r = chain();
        return r && std::isfinite(r->endurance_left_s) ? r->endurance_left_s : vm::nan();
    }
    QString status() const override { return QString::fromStdString(sim_.status); }
    QString reason() const override { return QString::fromStdString(sim_.reason); }
    EndState endState() const override { return sim_.status == "CRUISING" ? EndState::Flying : EndState::Failed; }
    QString title() const override { return QString::fromStdString(sim_.vehicle_summary().title); }
    QStringList controlledSpecKeys() const override { return {"airframe|cd0", "airframe|oswald_e"}; }

    QMap<QString, QString> wireLabels() const override
    {
        const CruiseRecord* r = chain();
        const CruiseRecord* a = rec();
        return {{"w_pack_esc", named("u_dc", V(u_dc), 1, "V") + "\n" + named("i_pack", V(i_pack), 1, "A")},
                {"w_esc_motor", named("duty", V(duty) * 100, 0, "%") + "\n" + named("i_phase", V(i_phase), 1, "A")},
                {"w_motor_prop", named("n", V(rpm), 0, "rpm") + "\n" + named("p_shaft", V(p_shaft), 0, "W")},
                {"w_prop_air", named("thrust", V(thrust_n), 2, "N") + "\n" + named("eta_prop", V(eta_prop) * 100, 0, "%")},
                {"w_env_air", named("rho", rho(), 3, "kg/m3")},
                {"w_air_esc", named("thrust_needed_n", A(thrust_needed_n), 2, "N") + " demanded"}};
    }

    QMap<QString, QString> badges() const override
    {
        const CruiseRecord* r = chain();
        return {{"pack", named("SOC", soc() * 100, 1, "%")},
                {"inverter", named("duty", V(duty) * 100, 0, "%")},
                {"motor", fmt(V(rpm), 0, "rpm")},
                {"propeller", fmt(V(thrust_n), 2, "N")},
                {"airframe", fmt(mass(), 2, "kg")},
                {"environment", fmt(sim_.controls.headwind_ms, 1, "m/s")}};
    }

    QVector<Warning> warnings() const override
    {
        QVector<Warning> w;
        const CruiseRecord* r = rec();
        if (!r) return w;
        if (!r->hold_reason.empty()) {  // CANNOT HOLD: the record carries the reason as its only warning
            w.push_back({QString::fromStdString(r->hold_reason), "airframe"});
            return w;
        }
        if (r->warn.near_stall) w.push_back({"near stall (below 1.2x stall speed)", "airframe"});
        if (r->warn.prop_outside_j_range) w.push_back({"propeller outside measured J range", "propeller"});
        if (r->warn.motor_over_current) w.push_back({"motor over-current", "motor"});
        if (r->warn.esc_over_current) w.push_back({"ESC over-current", "inverter"});
        if (r->warn.pack_over_current) w.push_back({"pack over-current", "pack"});
        if (r->warn.tip_speed) w.push_back({"propeller tip speed", "propeller"});
        if (r->warn.flying_backwards) w.push_back({"flying backwards over the ground", "airframe"});
        return w;
    }

    QVector<Sample> samples() const override
    {
        QVector<Sample> s;
        const CruiseRecord* r = rec();
        if (!r || !r->hold_reason.empty()) return s;  // the held record repeats old chain values
        s = {{0, "u_dc", r->u_dc},
             {1, "i_pack", r->i_pack},
             {1, "i_phase", r->i_phase},
             {2, "p_pack_in", r->p_pack_in},
             {2, "p_shaft", r->p_shaft},
             {2, "p_motor_loss", r->p_motor_loss},
             {2, "p_esc_loss", r->p_esc_loss},
             {2, "p_pack_loss", r->p_pack_loss},
             {3, "airspeed_ms", r->airspeed_ms},
             {3, "ground_speed_ms", r->ground_speed_ms},
             {3, "v_stall_ms", r->v_stall_ms}};
        return s;
    }

    Sketch sketch() const override
    {
        const CruiseRecord* r = rec();
        aether::Aero a;
        double thrust;
        if (r) {
            a = *r;
            thrust = r->hold_reason.empty() ? r->thrust_n : r->thrust_needed_n;
        } else {
            const CruiseControls& c = sim_.controls;
            a = aether::cruise(sim_.total_mass(), std::max(1.0, c.airspeed_ms), aether::air_density(c.altitude_m, c.temp_c),
                               sim_.airframe(), c.climb_ms);
            thrust = a.thrust_needed_n;
        }
        const double g = a.gamma_deg * M_PI / 180.0;
        const double cg = std::cos(g), sg = std::sin(g);
        Sketch s;
        s.body = Sketch::Aircraft;
        s.pitchDeg = a.gamma_deg + a.alpha_deg;
        // simplification: the thrust line is along the flight path, as in the sim
        s.arrows = {{"Weight", 0, -a.weight_n, 0},
                    {"Drag", -cg * a.drag_n, -sg * a.drag_n, 1},
                    {"Thrust", cg * thrust, sg * thrust, 2},
                    {"Lift", -sg * a.lift_n, cg * a.lift_n, 3}};
        s.hasWind = true;
        s.windName = "Headwind";
        s.windMs = sim_.controls.headwind_ms;
        s.windToRight = sim_.controls.headwind_ms < 0;  // a headwind moves against the flight direction
        s.caption = QString("Fixed wing, angle of attack %1 deg, climb angle %2 deg")
                        .arg(a.alpha_deg, 0, 'f', 1)
                        .arg(a.gamma_deg, 0, 'f', 1);
        return s;
    }

    bool curve(CurveData& out) override
    {
        const CruiseControls& c = sim_.controls;
        // The curve moves with these controls only (the headwind moves the best-range mark, not the curve, but a
        // new sweep is cheap). simplification: it is computed at the pack state of the moment it is recomputed
        // (the bus sags a little as the pack empties).
        const QVector<double> key = {c.payload_kg, c.altitude_m, c.temp_c, c.climb_ms, c.cd0, c.oswald_e, c.headwind_ms};
        const bool changed = key != curveKey_;
        if (changed) {
            curveKey_ = key;
            out = CurveData();
            best_ = BestSpeeds();
            try {
                // 20 points from 1.05 to 2.5 x stall: the default of sweep_power(), as the old UI used it
                const aether::Sweep sw = sim_.sweep_power(20);
                best_ = bestSpeeds(sw, c.headwind_ms);
                out.vStall = sw.v_stall_ms;
                for (const aether::SweepPoint& p : sw.points) {
                    out.v.push_back(p.v);
                    out.pPack.push_back(p.p_pack_in ? *p.p_pack_in : vm::nan());
                    out.pDrag.push_back(p.p_drag);
                }
            } catch (const std::exception&) {
                out = CurveData();  // the sweep failed: the plot stays empty, the tick reports nothing new
            }
            out.hasBest = best_.ok;
            out.vBestEndurance = best_.vEndurance;
            out.pBestEndurance = best_.pEndurance;
            out.vBestRange = best_.vRange;
            out.pBestRange = best_.pRange;
            cached_ = out;
        }
        out = cached_;
        const CruiseRecord* r = rec();
        out.hasOp = r && r->hold_reason.empty();
        if (out.hasOp) {
            out.opV = r->airspeed_ms;
            out.opP = r->p_pack_in;
        }
        return changed;
    }

    QString nodeTitle(const QString& node) const override
    {
        static const QMap<QString, QString> t = {{"pack", "Pack"},         {"cell", "Cell"},
                                                  {"inverter", "ESC (inverter)"}, {"motor", "Motor"},
                                                  {"propeller", "Propeller (measured table)"},
                                                  {"airframe", "Airframe"}, {"environment", "Environment"}};
        return node == "vehicle" ? "Vehicle: fixed wing" : t.value(node, node);
    }

    QVector<QPair<QString, QString>> specBlocks(const QString& node) const override
    {
        if (node == "pack") return {{"pack", "Pack (spec)"}};
        if (node == "cell") return {{"cell", "Cell (spec)"}};
        if (node == "inverter") return {{"inverter", "ESC (spec)"}};
        if (node == "motor") return {{"motor", "Motor (spec)"}};
        if (node == "propeller") return {{"propeller_table", "Propeller (spec)"}};
        if (node == "airframe") return {{"airframe", "Airframe (spec)"}};
        return {};
    }

    QVector<Param> controls(const QString& node) const override { return ctl_.params(sim_.controls, node); }
    bool setControl(const QString& key, double v) override { return ctl_.set(sim_.controls, key, v); }
    QMap<QString, double> controlValues() const override { return ctl_.values(sim_.controls); }
    void setSpeedControl(double f) override { sim_.controls.speed = f; }

    QVector<Param> live(const QString& node) const override
    {
        const CruiseRecord* r = chain();
        const CruiseRecord* a = rec();
        using vm::liveParam;
        QVector<Param> p;
        if (node == "vehicle") {
            p = {liveParam("soc", "State of charge", "%", soc() * 100, 1),
                 liveParam("eta_overall", "Eff. pack to thrust", "%", V(eta_overall) * 100, 1),
                 liveParam("mass_kg", "All-up mass", "kg", mass(), 3),
                 liveParam("ground_speed_ms", "Ground speed", "m/s", V(ground_speed_ms), 1),
                 liveParam("distance_km", "Distance flown", "km", V(distance_km), 3),
                 liveParam("endurance_left_s", "Endurance left", "s", V(endurance_left_s), 0),
                 liveParam("range_left_km", "Range left", "km",
                           r && r->range_left_km ? *r->range_left_km : vm::nan(), 2),
                 liveParam("v_best_endurance", "Best-endurance speed", "m/s", best_.ok ? best_.vEndurance : vm::nan(), 2),
                 liveParam("p_best_endurance", "Best-endurance power", "W", best_.ok ? best_.pEndurance : vm::nan(), 0),
                 liveParam("v_best_range", "Best-range speed", "m/s", best_.ok ? best_.vRange : vm::nan(), 2),
                 liveParam("p_best_range", "Best-range power", "W", best_.ok ? best_.pRange : vm::nan(), 0)};
        } else if (node == "pack") {
            p = {liveParam("u_dc", "Bus voltage (load)", "V", V(u_dc), 2),
                 liveParam("i_pack", "Pack current", "A", V(i_pack), 2),
                 liveParam("p_pack_in", "Pack power", "W", V(p_pack_in), 1),
                 liveParam("p_pack_loss", "Pack loss", "W", V(p_pack_loss), 1),
                 liveParam("soc", "State of charge", "%", soc() * 100, 1),
                 liveParam("cell_temp_c", "Cell temperature", "degC", V(cell_temp_c), 1)};
        } else if (node == "cell") {
            p = {liveParam("soc", "State of charge", "%", soc() * 100, 1),
                 liveParam("cell_temp_c", "Cell temperature", "degC", V(cell_temp_c), 1)};
        } else if (node == "inverter") {
            p = {liveParam("duty", "Duty (throttle)", "%", V(duty) * 100, 1),
                 liveParam("i_phase", "Phase current", "A", V(i_phase), 2),
                 liveParam("p_esc_loss", "ESC loss", "W", V(p_esc_loss), 1)};
        } else if (node == "motor") {
            p = {liveParam("i_phase", "Phase current", "A", V(i_phase), 2),
                 liveParam("rpm", "Speed", "rpm", V(rpm), 0),
                 liveParam("p_shaft", "Shaft power", "W", V(p_shaft), 1),
                 liveParam("p_motor_loss", "Motor loss", "W", V(p_motor_loss), 1),
                 liveParam("eta_total", "Eff. pack to shaft", "%", V(eta_total) * 100, 1)};
        } else if (node == "propeller") {
            p = {liveParam("rpm", "Speed", "rpm", V(rpm), 0),
                 liveParam("thrust_n", "Thrust", "N", V(thrust_n), 2),
                 liveParam("advance_ratio", "Advance ratio J", "", V(advance_ratio), 3),
                 liveParam("eta_prop", "Propeller efficiency", "%", V(eta_prop) * 100, 1),
                 liveParam("tip_speed", "Tip speed", "m/s", V(tip_speed), 1)};
        } else if (node == "airframe") {
            p = {liveParam("mass_kg", "All-up mass", "kg", mass(), 3),
                 liveParam("weight_n", "Weight", "N", A(weight_n), 2),
                 liveParam("lift_n", "Lift", "N", A(lift_n), 2),
                 liveParam("drag_n", "Drag", "N", A(drag_n), 2),
                 liveParam("drag_parasite_n", "Parasite drag", "N", A(drag_parasite_n), 2),
                 liveParam("drag_induced_n", "Induced drag", "N", A(drag_induced_n), 2),
                 liveParam("thrust_needed_n", "Thrust needed", "N", A(thrust_needed_n), 2),
                 liveParam("cl", "Lift coefficient CL", "", A(cl), 3),
                 liveParam("l_over_d", "Lift to drag", "", A(l_over_d), 1),
                 liveParam("alpha_deg", "Angle of attack", "deg", A(alpha_deg), 1),
                 liveParam("gamma_deg", "Climb angle", "deg", A(gamma_deg), 1),
                 liveParam("v_stall_ms", "Stall speed", "m/s", A(v_stall_ms), 1)};
        } else if (node == "environment") {
            p = {liveParam("rho", "Air density", "kg/m3", rho(), 3),
                 liveParam("q_pa", "Dynamic pressure", "Pa", A(q_pa), 1)};
        }
        return p;
    }

private:
    const CruiseRecord* rec() const { return sim_.last ? &*sim_.last : nullptr; }
    // A CANNOT HOLD record built without an earlier good one has 0 in every chain field: no data, shown as "--".
    const CruiseRecord* chain() const
    {
        const CruiseRecord* r = rec();
        return r && (r->hold_reason.empty() || hadGood_) ? r : nullptr;
    }
    double mass() const { return sim_.total_mass(); }  // known from the controls and the model, record or not
    double rho() const { return aether::air_density(sim_.controls.altitude_m, sim_.controls.temp_c); }  // same

    aether::LiveCruise sim_;
    Layout layout_;
    ControlTable<CruiseControls> ctl_;
    QVector<double> curveKey_;
    bool hadGood_ = false;  // a record with chain values exists (a later CANNOT HOLD copies it)
    CurveData cached_;
    BestSpeeds best_;  // of the last sweep, for the inspector
};
}  // namespace

std::unique_ptr<VehicleModel> makePlane(const json& spec) { return std::make_unique<Plane>(spec); }

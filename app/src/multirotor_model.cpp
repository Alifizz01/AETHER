// Multirotor holding position in wind: LiveFlight of the sim layer.
// Blocks are the objects LiveFlight really builds and uses: Pack (with its Cell), ESC (the inverter),
// Motor, Propeller. All rotors are identical and share the load equally (RotorShare), so the chain is
// drawn once with the rotor count in the name. LiveFlight has no BMS, so there is no BMS block.
#include "vehiclemodel.hpp"

#include "aether/flight.hpp"

#include <cmath>

using nlohmann::json;
using vm::fmt;
using vm::named;

#define V(field) (r ? r->field : vm::nan())

namespace {
using aether::FlightControls;
using aether::FlightRecord;

class Multirotor : public VehicleModel {
public:
    Multirotor(const json& spec, int rotors) : sim_(spec, rotors, 60), n_(rotors)
    {
        const QString x = QString(" x%1").arg(n_);
        Layout& L = layout_;
        L.nodes = {{"vehicle", "Vehicle", ""},         {"pack", "Pack", "vehicle"},
                   {"cell", "Cell", "pack"},           {"inverter", "ESC" + x, "vehicle"},
                   {"motor", "Motor" + x, "vehicle"},  {"propeller", "Propeller" + x, "vehicle"},
                   {"airframe", "Airframe", "vehicle"}, {"environment", "Environment", ""}};
        L.blocks = {vm::block("pack", "Pack", BlockKind::Battery, 0, 0),
                    vm::block("inverter", "ESC" + x, BlockKind::Inverter, 1, 0),
                    vm::block("motor", "Motor" + x, BlockKind::Motor, 2, 0),
                    vm::block("propeller", "Propeller" + x, BlockKind::Propeller, 3, 0),
                    vm::block("airframe", "Airframe", BlockKind::Airframe, 4, 0),
                    vm::block("environment", "Environment", BlockKind::Environment, 4, -130)};
        // the environment comes before the propeller so that it takes the upper input of the airframe
        L.wires = {{"w_pack_esc", "pack", "inverter"},     {"w_esc_motor", "inverter", "motor"},
                   {"w_motor_prop", "motor", "propeller"}, {"w_env_air", "environment", "airframe"},
                   {"w_prop_air", "propeller", "airframe"}, {"w_air_esc", "airframe", "inverter"}};
        L.scopes = {{"Bus voltage", "V", {"u_dc"}},
                    {"Currents", "A", {"i_pack", "i_phase"}},
                    {"Power flow", "W", {"p_pack_in", "p_shaft", "p_motor_loss", "p_esc_loss", "p_pack_loss"}},
                    {"Thrust per rotor", "N", {"thrust_per_rotor_n", "thrust_per_rotor_actual_n", "ceiling_per_rotor_n"}}};

        const QString g = "Controls";
        ctl_.add("dry_mass_kg", "airframe", g, "Dry mass", "kg", 0.05, 50, 3, &FlightControls::dry_mass_kg);
        ctl_.add("payload_kg", "airframe", g, "Payload", "kg", 0, 50, 3, &FlightControls::payload_kg);
        ctl_.add("cda_m2", "airframe", g, "Drag area CdA", "m2", 0.0001, 2, 4, &FlightControls::cda_m2);
        ctl_.add("wind_ms", "environment", g, "Mean wind", "m/s", 0, 40, 1, &FlightControls::wind_ms);
        ctl_.add("wind_from", "environment", g, "Wind from 0 L, 1 R", "", 0, 1, 0,
                 [](const FlightControls& c) { return c.wind_from == aether::WindFrom::Right ? 1.0 : 0.0; },
                 [](FlightControls& c, double v) { c.wind_from = v >= 0.5 ? aether::WindFrom::Right : aether::WindFrom::Left; });
        ctl_.add("gust", "environment", g, "Gust intensity", "", 0, 1, 2, &FlightControls::gust);
        ctl_.add("altitude_m", "environment", g, "Altitude", "m", 0, 6000, 0, &FlightControls::altitude_m);
        ctl_.add("temp_c", "environment", g, "Air temperature", "degC", -40, 60, 0, &FlightControls::temp_c);
    }

    VehicleType type() const override { return VehicleType::Multirotor; }
    const Layout& layout() const override { return layout_; }
    void reset() override { sim_.reset(); }
    void step(double dt) override { sim_.step(dt); }
    bool hasRecord() const override { return sim_.last.has_value(); }
    double time() const override { return sim_.t; }
    double recordTime() const override { return sim_.last ? sim_.last->t : 0.0; }
    double soc() const override { return sim_.pack().soc(); }
    double enduranceS() const override
    {
        return sim_.last && std::isfinite(sim_.last->endurance_left_s) ? sim_.last->endurance_left_s : vm::nan();
    }
    QString status() const override { return QString::fromStdString(sim_.status); }
    QString reason() const override { return QString::fromStdString(sim_.reason); }
    EndState endState() const override { return sim_.status == "LANDED" ? EndState::Failed : EndState::Flying; }
    QString title() const override { return QString::fromStdString(sim_.vehicle_summary().title); }

    QMap<QString, QString> wireLabels() const override
    {
        const FlightRecord* r = rec();
        const double duty = V(duty) * 100;
        return {{"w_pack_esc", named("u_dc", V(u_dc), 1, "V") + "\n" + named("i_pack", V(i_pack), 1, "A")},
                {"w_esc_motor", named("duty", duty, 0, "%") + "\n" + named("i_phase", V(i_phase), 1, "A")},
                {"w_motor_prop", named("n", V(rpm), 0, "rpm") + "\n" + named("p_shaft", V(p_shaft), 0, "W")},
                {"w_prop_air", named("thrust", V(thrust_per_rotor_actual_n), 2, "N") + "\n" +
                                   named("tip_speed", V(tip_speed), 0, "m/s")},
                {"w_env_air", named("rho", V(rho), 3, "kg/m3")},
                {"w_air_esc", named("thrust_per_rotor_n", V(thrust_per_rotor_n), 2, "N") + " demanded"}};
    }

    QMap<QString, QString> badges() const override
    {
        const FlightRecord* r = rec();
        return {{"pack", named("SOC", soc() * 100, 1, "%")},
                {"inverter", named("duty", V(duty) * 100, 0, "%")},
                {"motor", fmt(V(rpm), 0, "rpm")},
                {"propeller", fmt(V(thrust_per_rotor_actual_n), 2, "N")},
                {"airframe", fmt(mass(), 2, "kg")},
                {"environment", fmt(V(wind_ms), 1, "m/s")}};
    }

    QVector<Warning> warnings() const override
    {
        QVector<Warning> w;
        if (const FlightRecord* r = rec()) {
            if (r->warn.motor_over_current) w.push_back({"motor over-current", "motor"});
            if (r->warn.esc_over_current) w.push_back({"ESC over-current", "inverter"});
            if (r->warn.pack_over_current) w.push_back({"pack over-current", "pack"});
            if (r->warn.tip_speed) w.push_back({"propeller tip speed", "propeller"});
            if (r->warn.low_headroom) w.push_back({"low thrust headroom (<1.3x)", "airframe"});
        }
        return w;
    }

    QVector<Sample> samples() const override
    {
        QVector<Sample> s;
        const FlightRecord* r = rec();
        if (!r) return s;
        s = {{0, "u_dc", r->u_dc},
             {1, "i_pack", r->i_pack},
             {1, "i_phase", r->i_phase},
             {2, "p_pack_in", r->p_pack_in},
             {2, "p_shaft", r->p_shaft},
             {2, "p_motor_loss", r->p_motor_loss},
             {2, "p_esc_loss", r->p_esc_loss},
             {2, "p_pack_loss", r->p_pack_loss},
             {3, "thrust_per_rotor_n", r->thrust_per_rotor_n},
             {3, "thrust_per_rotor_actual_n", r->thrust_per_rotor_actual_n},
             {3, "ceiling_per_rotor_n", r->ceiling_per_rotor_n}};
        return s;
    }

    Sketch sketch() const override
    {
        const FlightRecord* r = rec();
        const FlightControls& c = sim_.controls;
        aether::StationKeeping sk;
        double wind = c.wind_ms;
        if (r) {
            sk = *r;
            wind = r->wind_ms;
        } else {
            sk = aether::station_keeping(sim_.total_mass(), aether::gust(0, c.wind_ms, c.gust),
                                         aether::air_density(c.altitude_m, c.temp_c), c.cda_m2, n_);
        }
        const double sgn = c.wind_from == aether::WindFrom::Left ? 1.0 : -1.0;  // the air moves to the right
        Sketch s;
        s.body = Sketch::Multirotor;
        s.pitchDeg = sgn * sk.tilt_deg;  // thrust leans into the wind
        s.arrows = {{"Weight", 0, -sk.weight_n, 0},
                    {"Drag", sgn * sk.drag_n, 0, 1},
                    {"Thrust", -sgn * sk.drag_n, sk.total_thrust_n, 2}};
        s.hasWind = true;
        s.windMs = wind;
        s.windToRight = sgn > 0;
        s.caption = QString("Multirotor, %1 rotors, tilt %2 deg").arg(n_).arg(sk.tilt_deg, 0, 'f', 1);
        return s;
    }

    QString nodeTitle(const QString& node) const override
    {
        static const QMap<QString, QString> t = {{"pack", "Pack"},      {"cell", "Cell"},
                                                  {"inverter", "ESC (inverter)"}, {"motor", "Motor"},
                                                  {"propeller", "Propeller"},     {"airframe", "Airframe"},
                                                  {"environment", "Environment"}};
        if (node == "vehicle") return QString("Vehicle: multirotor, %1 rotors").arg(n_);
        return t.value(node, node);
    }

    QVector<QPair<QString, QString>> specBlocks(const QString& node) const override
    {
        if (node == "pack") return {{"pack", "Pack (spec)"}};
        if (node == "cell") return {{"cell", "Cell (spec)"}};
        if (node == "inverter") return {{"inverter", "ESC (spec)"}};
        if (node == "motor") return {{"motor", "Motor (spec)"}};
        if (node == "propeller") return {{"propeller", "Propeller (spec)"}};
        return {};
    }

    QVector<Param> controls(const QString& node) const override { return ctl_.params(sim_.controls, node); }
    bool setControl(const QString& key, double v) override { return ctl_.set(sim_.controls, key, v); }
    QMap<QString, double> controlValues() const override { return ctl_.values(sim_.controls); }
    void setSpeedControl(double f) override { sim_.controls.speed = f; }

    QVector<Param> live(const QString& node) const override
    {
        const FlightRecord* r = rec();
        using vm::liveParam;
        QVector<Param> p;
        if (node == "vehicle") {
            p = {liveParam("soc", "State of charge", "%", soc() * 100, 1),
                 liveParam("eta_total", "Eff. pack to shaft", "%", V(eta_total) * 100, 1),
                 liveParam("mass_kg", "All-up mass", "kg", mass(), 3),
                 liveParam("endurance_left_s", "Endurance left", "s", V(endurance_left_s), 0)};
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
                 liveParam("p_esc_loss", "ESC loss, total", "W", V(p_esc_loss), 1)};
        } else if (node == "motor") {
            p = {liveParam("i_phase", "Phase current", "A", V(i_phase), 2),
                 liveParam("rpm", "Speed", "rpm", V(rpm), 0),
                 liveParam("p_shaft", "Shaft power, total", "W", V(p_shaft), 1),
                 liveParam("p_motor_loss", "Motor loss, total", "W", V(p_motor_loss), 1),
                 liveParam("eta_total", "Eff. pack to shaft", "%", V(eta_total) * 100, 1)};
        } else if (node == "propeller") {
            p = {liveParam("rpm", "Speed", "rpm", V(rpm), 0),
                 liveParam("thrust_per_rotor_actual_n", "Thrust per rotor", "N", V(thrust_per_rotor_actual_n), 2),
                 liveParam("tip_speed", "Tip speed", "m/s", V(tip_speed), 1),
                 liveParam("figure_of_merit", "Figure of merit", "", V(figure_of_merit), 3)};
        } else if (node == "airframe") {
            p = {liveParam("mass_kg", "All-up mass", "kg", mass(), 3),
                 liveParam("weight_n", "Weight", "N", V(weight_n), 2),
                 liveParam("drag_n", "Drag", "N", V(drag_n), 2),
                 liveParam("tilt_deg", "Tilt", "deg", V(tilt_deg), 1),
                 liveParam("thrust_per_rotor_n", "Thrust needed/rotor", "N", V(thrust_per_rotor_n), 2),
                 liveParam("ceiling_per_rotor_n", "Thrust, full throttle", "N", V(ceiling_per_rotor_n), 2),
                 liveParam("headroom", "Thrust headroom", "x", V(headroom), 2)};
        } else if (node == "environment") {
            p = {liveParam("wind_ms", "Wind now (gusts)", "m/s", V(wind_ms), 2),
                 liveParam("rho", "Air density", "kg/m3", V(rho), 3)};
        }
        return p;
    }

private:
    const FlightRecord* rec() const { return sim_.last ? &*sim_.last : nullptr; }
    double mass() const { return sim_.last ? sim_.last->mass_kg : sim_.total_mass(); }  // known at build time

    aether::LiveFlight sim_;
    int n_;
    Layout layout_;
    ControlTable<FlightControls> ctl_;
};
}  // namespace

std::unique_ptr<VehicleModel> makeMultirotor(const json& spec, int rotors)
{
    return std::make_unique<Multirotor>(spec, rotors);
}

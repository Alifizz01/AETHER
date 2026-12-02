// Motor map and inverter map: the analysers of the analysis layer on the motor and inverter of the loaded vehicle spec.
#include "studies.hpp"

#include "aether/inverter_analyser.hpp"
#include "aether/motor_analyser.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

namespace studies {
namespace {
const double kPi = 3.14159265358979323846;
const double kNaN = std::nan("");

// The constructor defaults of the model for a key the spec leaves out. The required keys throw (json::at).
aether::Motor motorFromSpec(const nlohmann::json& s)
{
    const nlohmann::json& m = s.at("motor");
    return aether::Motor(m.value("name", std::string("motor")), m.at("k_e"), m.at("R_phase"), m.at("i_no_load"), m.at("pole_pairs"),
                         m.at("i_max"), m.at("v_max"), m.value("r_thermal", 0.5));
}

aether::Inverter inverterFromSpec(const nlohmann::json& s)
{
    const nlohmann::json& i = s.at("inverter");
    return aether::Inverter(i.value("name", std::string("inverter")), i.at("i_max"), i.at("u_max"), i.value("r_ds_on", 0.010),
                            i.value("n_conducting", 2), i.value("f_sw", 10000.0), i.value("e_sw", 1.0e-4), i.value("u_sw_ref", 48.0),
                            i.value("i_sw_ref", 40.0));
}

// " (title)" when the spec has a title, else nothing
QString titleSuffix(const nlohmann::json& s)
{
    const std::string t = s.value("_meta", nlohmann::json::object()).value("title", std::string());
    return t.empty() ? QString() : " (" + QString::fromStdString(t) + ")";
}
}  // namespace

StudyResult motorMap(const nlohmann::json& spec)
{
    try {
        const aether::Motor motor = motorFromSpec(spec);
        const aether::Motor_analyser an(motor);
        const double rpm0 = motor.v_max / motor.k_e * 60.0 / (2 * kPi);  // no-load speed at v_max
        std::vector<double> rpm, volts;
        for (double r = 0; r <= rpm0; r += 250.0) rpm.push_back(r);
        for (double f : {0.25, 0.5, 0.75, 1.0}) volts.push_back(f * motor.v_max);
        const auto pts = an.sweep(rpm, volts);

        StudyResult r;
        r.name = kMotorMap;
        r.followsVehicle = true;
        r.note = QString("Loaded vehicle spec%1: motor %2 (k_e %3 V s/rad, R_phase %4 ohm, v_max %5 V). Points with torque at or below 0 Nm are not drawn.")
                     .arg(titleSuffix(spec), QString::fromStdString(motor.name))
                     .arg(motor.k_e, 0, 'g', 4).arg(motor.R_phase, 0, 'g', 4).arg(motor.v_max, 0, 'f', 1);
        const char* titles[4] = {"Shaft torque (Nm)", "Shaft power (W)", "Motor efficiency (%)", "Phase current (A)"};
        StudyPlot plots[4];
        for (int k = 0; k < 4; ++k) {
            plots[k].title = titles[k];
            plots[k].xTitle = "Shaft speed (rpm)";
            plots[k].xLo = 0;
            plots[k].xHi = rpm0;
        }
        std::size_t over = 0;
        for (std::size_t vi = 0; vi < volts.size(); ++vi) {
            StudySeries s[4];
            for (int k = 0; k < 4; ++k) s[k].name = QString("u_terminal %1 V").arg(volts[vi], 0, 'f', 1);
            for (std::size_t ri = 0; ri < rpm.size(); ++ri) {
                const aether::MotorSweepPoint& p = pts[ri * volts.size() + vi];  // rpm outer, voltage inner
                const bool drawn = p.ok && p.torque > 0;
                const double vals[4] = {p.torque, p.P_out, p.eta * 100.0, p.I};
                for (int k = 0; k < 4; ++k) {
                    s[k].x.push_back(rpm[ri]);
                    s[k].y.push_back(drawn ? vals[k] : kNaN);
                }
                over += p.over_current;
            }
            for (int k = 0; k < 4; ++k) plots[k].series.push_back(s[k]);
        }
        for (int k = 0; k < 4; ++k) r.plots.push_back(plots[k]);

        r.readout.header = {"Quantity", "Value", "Where"};
        if (const auto best = an.peak_efficiency(pts))
            r.readout.rows.push_back({"Peak efficiency", num(best->eta * 100, 1, "%"),
                                      QString("at %1 rpm, %2 V, %3 A").arg(best->rpm, 0, 'f', 0).arg(best->u_terminal, 0, 'f', 1).arg(best->I, 0, 'f', 1)});
        double worst = 0;
        for (const auto& e : an.power_balance_error(pts)) worst = std::max(worst, std::fabs(e.power_balance_error));
        r.readout.rows.push_back({"Largest power balance error", QString::number(worst, 'e', 2) + " W", QString("over %1 points").arg(pts.size())});
        r.readout.rows.push_back({"No-load speed at v_max", num(rpm0, 0, "rpm"), num(motor.v_max, 1, "V")});
        r.readout.rows.push_back({"Points over the current limit", QString::number(over), QString("limit %1 A, of %2 points").arg(motor.i_max, 0, 'f', 0).arg(pts.size())});
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kMotorMap, QString("needs a motor block with k_e, R_phase, i_no_load, pole_pairs, i_max, v_max: ") + e.what());
    }
}

StudyResult inverterMap(const nlohmann::json& spec)
{
    try {
        const aether::Inverter inv = inverterFromSpec(spec);
        const nlohmann::json& cell = spec.at("cell");
        const nlohmann::json& pack = spec.at("pack");
        // simplification: nominal bus = open-circuit voltage at 50 % SOC of the linear OCV model, no sag
        const double u_dc = pack.at("n_series").get<double>() * (cell.at("u_full").get<double>() + cell.at("u_empty").get<double>()) / 2;
        const aether::InverterAnalyser an(inv);
        std::vector<double> duties = {0.2, 0.4, 0.6, 0.8, 1.0}, amps;
        for (double a = 0; a <= inv.i_max; a += 1.0) amps.push_back(a);
        const auto pts = an.sweep({u_dc}, duties, amps);

        StudyResult r;
        r.name = kInverterMap;
        r.followsVehicle = true;
        r.note = QString("Loaded vehicle spec%1: inverter %2 (%3 A, %4 kHz) on a %5 V bus (pack open-circuit voltage at 50 % SOC).")
                     .arg(titleSuffix(spec), QString::fromStdString(inv.name)).arg(inv.i_max, 0, 'f', 0).arg(inv.f_sw / 1000, 0, 'g', 3).arg(u_dc, 0, 'f', 1);
        StudyPlot eta, loss;
        eta.title = "Inverter efficiency (%)";
        eta.xTitle = "Phase current (A)";
        loss.title = "Inverter loss, independent of duty in this model (W)";
        loss.xTitle = "Phase current (A)";
        for (std::size_t di = 0; di < duties.size(); ++di) {
            StudySeries s;
            s.name = QString("duty %1").arg(duties[di], 0, 'f', 1);
            for (std::size_t ai = 0; ai < amps.size(); ++ai) {
                const aether::InverterSweepPoint& p = pts[di * amps.size() + ai];  // duty outer, current inner
                s.x.push_back(amps[ai]);
                s.y.push_back(p.eta > 0 ? p.eta * 100 : kNaN);  // eta is 0 at zero current: not drawn
            }
            eta.series.push_back(s);
        }
        StudySeries cond, sw, tot;
        cond.name = "p_conduction";
        sw.name = "p_switching";
        tot.name = "p_loss";
        const std::size_t last = duties.size() - 1;
        for (std::size_t ai = 0; ai < amps.size(); ++ai) {
            const aether::InverterSweepPoint& p = pts[last * amps.size() + ai];
            for (StudySeries* s : {&cond, &sw, &tot}) s->x.push_back(amps[ai]);
            cond.y.push_back(p.p_conduction);
            sw.y.push_back(p.p_switching);
            tot.y.push_back(p.p_loss);
        }
        loss.series = {cond, sw, tot};
        r.plots = {eta, loss};

        r.readout.header = {"Quantity", "Value", "Where"};
        if (const auto best = an.peak_efficiency(pts))
            r.readout.rows.push_back({"Peak efficiency", num(best->eta * 100, 2, "%"), QString("at duty %1, %2 A").arg(best->duty, 0, 'f', 1).arg(best->i_ac, 0, 'f', 0)});
        r.readout.rows.push_back({"Largest power balance error", QString::number(an.power_balance_error(pts), 'e', 2) + " W", QString("over %1 points").arg(pts.size())});
        const aether::LossSplit ls = an.loss_split(pts);
        r.readout.rows.push_back({"Loss split over the sweep", num(ls.conduction_share * 100, 1, "% conduction"), num(100 - ls.conduction_share * 100, 1, "% switching")});
        r.readout.rows.push_back({"Points within limits", QString::number(an.within_limits(pts).size()), QString("of %1 points").arg(pts.size())});
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kInverterMap, QString("needs inverter, cell and pack blocks: ") + e.what());
    }
}
}  // namespace studies

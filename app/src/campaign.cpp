// Bench campaign study: SPEC-1, config B, against the in-process virtual bench (bench_sil_demo of the analysis layer).
#include "paths.hpp"
#include "studies.hpp"

#include "aether/bench_demos.hpp"
#include "aether/emulator.hpp"

#include <exception>
#include <map>

namespace studies {
namespace {
struct Sig {
    const char* key;
    const char* title;
    const char* unit;
};
}  // namespace

StudyResult benchCampaign()
{
    try {
        const aether::Spec spec = aether::load_spec((paths::missionsDir() + "/spec_1.json").toStdString());
        aether::VirtualBench bench;
        bench.connect();
        const aether::BenchSilResult res = aether::bench_sil_demo(bench, spec, "B");
        bench.disconnect();

        StudyResult r;
        r.name = kBenchCampaign;
        r.note = QString("SPEC-1, config B (pack), %1 points, predictions frozen before the bench ran. Prediction: nominal model of the layer, not the loaded vehicle.")
                     .arg(res.measurements.size());
        r.caution = "Measured series: virtual bench (emulator with deliberately offset parameters), not hardware data.";

        QVector<double> duty;
        for (const auto& m : res.measurements) duty.push_back(m.duty);
        const Sig sigs[3] = {{"i_dc", "Pack current (A)", "A"}, {"rpm", "Shaft speed (rpm)", "rpm"}, {"u_bus", "Bus voltage (V)", "V"}};
        for (const Sig& sg : sigs) {
            StudyPlot p;
            p.title = sg.title;
            p.xTitle = "Duty (-)";
            StudySeries pred, meas;
            pred.name = QString("%1 predicted").arg(sg.key);
            meas.name = QString("%1 measured").arg(sg.key);
            meas.style = SeriesStyle::LineAndMarkers;
            pred.x = meas.x = duty;
            for (std::size_t i = 0; i < res.predictions.size(); ++i) {
                const auto& pr = res.predictions[i];
                const auto& me = res.measurements[i];
                const QString k = sg.key;
                pred.y.push_back(k == "i_dc" ? pr.i_dc : k == "rpm" ? pr.rpm : pr.u_bus);
                meas.y.push_back(k == "i_dc" ? me.i_dc : k == "rpm" ? me.rpm : me.u_bus);
            }
            p.series = {pred, meas};
            r.plots.push_back(p);
        }

        const aether::Summary& s = res.summary;
        r.readout.header = {"Quantity", "Value"};
        r.readout.rows = {{"Spec", QString::fromStdString(spec.id)},
                          {"Overall verdict", QString::fromStdString(s.verdict)},
                          {"Rows checked", QString::number(s.n_rows)},
                          {"PASS / FAIL / missing", QString("%1 / %2 / %3").arg(s.n_pass).arg(s.n_fail).arg(s.n_missing)}};
        std::map<std::string, std::string> unit;
        for (const auto& q : spec.requirements) unit[q.signal] = q.unit;
        r.perSignal.title = "Bias against scatter per signal";
        r.perSignal.header = {"Signal", "Rows", "Bias", "Scatter", "Worst", "Verdict"};
        for (const auto& b : s.by_signal) {
            const QString u = QString::fromStdString(unit[b.signal]);
            r.perSignal.rows.push_back({QString::fromStdString(b.signal), QString::number(b.n), num(b.mean_error, 3, u), num(b.spread, 3, u),
                                      num(b.worst_error, 3, u) + " at " + QString::fromStdString(b.worst_point),
                                      QString(b.systematic ? "systematic" : "scatter") + (b.n_fail ? QString(", %1 FAIL").arg(b.n_fail) : QString())});
        }
        r.report = QString::fromStdString(res.report);
        return r;
    } catch (const std::exception& e) {
        return failedStudy(kBenchCampaign, e.what());
    }
}
}  // namespace studies

"""Write tests/golden/analysis.json: inputs and outputs of the Python analysis layer for the C++ port.

Run from the repo root:   python tests/golden/dump_analysis.py

Same contract as dump_model.py and dump_hardware.py: every expected value comes from running
aether/analysis (nothing hand computed), each case stores the inputs and what Python returned or the
exception NAME it raised, non-finite floats are the strings "inf", "-inf", "nan", bytes are hex.

The figure and demo scripts mix compute with plotting and printing. The Python files are not edited:
this script CALLS the compute functions they already have (build_powertrain, make_nominal_powertrain,
run_bench_campaign, capacity_demo.make / run, load_types_demo.make / run / i_constant_*, shadow_run,
grade) and RE-RUNS the compute lines of the functions that also draw (operating_point_figure,
chain_sweep_figure, validation_figure, capacity_demo.build, load_types_demo.build, bench_sil_demo.main,
shadow_demo.main). Those re-run lines are copies and are marked "copy of".

VirtualBench noise is switched off as in dump_hardware.py (the C++ generator differs from Python's).
"""
import itertools
import json
import math
import random
import socket
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "archive" / "python"))

from aether.analysis import bench_sil_demo, capacity_demo, load_types_demo, readme_figures, shadow_demo, validate   # noqa: E402
from aether.analysis.inverter_analyser import InverterAnalyser                         # noqa: E402
from aether.analysis.motor_analyser import Motor_analyser                              # noqa: E402
from aether.hardware import SocketBenchClient, SocketBenchServer, VirtualBench         # noqa: E402
from aether.hardware.shadow import SIGNALS, grade, shadow_run                          # noqa: E402
from aether.model.inverter import Inverter                                             # noqa: E402
from aether.model.motor import Motor                                                   # noqa: E402
from aether.model.supply import Supply                                                 # noqa: E402

OUT = Path(__file__).with_name("analysis.json")
MISSIONS = ROOT / "missions"
INF = float("inf")
NAN = float("nan")


# ------------------------------------------------------------------ helpers
def enc(x):
    """Make a result JSON-safe. Non-finite floats become strings."""
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        x = float(x)
        if math.isnan(x):
            return "nan"
        if math.isinf(x):
            return "inf" if x > 0 else "-inf"
        return x
    if isinstance(x, dict):
        return {k: enc(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [enc(v) for v in x]
    if x is None or isinstance(x, str):
        return x
    raise TypeError(f"cannot encode {type(x)}")


def run(fn, *a, **k):
    """{"ok": result} or {"raises": exception class name}."""
    try:
        r = fn(*a, **k)
    except Exception as e:
        return {"raises": type(e).__name__}
    return {"ok": enc(r)}


class ZeroRng:
    def gauss(self, mu, sigma):
        return 0.0


def quiet_bench(**kw):
    b = VirtualBench(noise_i_dc_std=0.0, noise_rpm_std=0.0, noise_v_std=0.0, **kw)
    b._rng = ZeroRng()
    return b


# ------------------------------------------------------------------ models built by the scripts
def point_summary(p):
    return {k: p[k] for k in ("duty", "rpm", "thrust", "torque", "i_dc", "u_dc", "p_pack_in", "p_mech", "eta_total")}


def sec_builders():
    out = {"readme": [], "nominal": []}
    for soc, c_q in ((1.0, 0.0075), (0.5, 0.0075), (0.2, 0.0075), (1.0, 0.0050), (1.0, 0.0150), (0.0, 0.0075), (0.7, 0.0100)):
        pt = readme_figures.build_powertrain(soc=soc, c_q=c_q)
        pts = [run(lambda d=d: point_summary(pt.solve_loaded(d))) for d in (0.0, 0.1, 0.35, 0.6, 1.0)]
        out["readme"].append({"soc": soc, "c_q": c_q, "points": pts,
                              "pack": enc({"u_ocv": pt.pack.u_ocv(), "r_internal": pt.pack.r_internal(),
                                           "mass_kg": pt.pack.mass_kg()})})
    pt = bench_sil_demo.make_nominal_powertrain()
    out["nominal"] = {"points": [run(lambda d=d: point_summary(pt.solve_loaded(d))) for d in (0.0, 0.2, 0.5, 0.9, 1.0)],
                      "pack": enc({"u_ocv": pt.pack.u_ocv(), "r_internal": pt.pack.r_internal(), "mass_kg": pt.pack.mass_kg()})}
    return out


# ------------------------------------------------------------------ figures (copy of the compute lines)
def sec_figures():
    F = {}
    # copy of readme_figures.operating_point_figure, plotting removed
    pt = readme_figures.build_powertrain()
    rpm = [r for r in range(0, 17000, 100)]
    prop_t = [pt.propeller.torque(r) for r in rpm]
    lines = []
    for duty, shade in ((0.4, 0.45), (0.7, 0.7), (1.0, 1.0)):
        mt, rr = [], []
        for r in rpm:
            t = pt.solve(duty, r)["torque"]
            if t < -0.02:
                break
            rr.append(r)
            mt.append(t)
        sol = pt.solve_loaded(duty)
        lines.append({"duty": duty, "shade": shade, "rpm": rr, "torque": mt, "settle_rpm": sol["rpm"],
                      "settle_torque_nm": sol["torque"], "settle_thrust_n": sol["thrust"],
                      "annotation": f"duty {duty:.1f}\n{sol['rpm']:.0f} rpm\n{sol['thrust']:.1f} N"})
    F["operating_point"] = enc({"rpm": rpm, "prop_torque": prop_t, "motor_lines": lines})

    # copy of readme_figures.chain_sweep_figure
    pt = readme_figures.build_powertrain()
    duties = [d / 100 for d in range(5, 101, 5)]
    pts = [pt.solve_loaded(d) for d in duties]
    eff = [p["eta_total"] * 100 for p in pts]
    k = eff.index(max(eff))
    F["chain_sweep"] = enc({"duty": duties, "rpm": [p["rpm"] for p in pts], "thrust_n": [p["thrust"] for p in pts],
                            "i_dc_a": [p["i_dc"] for p in pts], "u_dc_v": [p["u_dc"] for p in pts],
                            "eta_total_pct": eff, "peak_index": k, "peak_eta_pct": eff[k], "peak_duty": duties[k],
                            "peak_label": f"peak {eff[k]:.1f} % at duty {duties[k]:.2f}"})

    # copy of readme_figures.validation_figure
    pt = readme_figures.build_powertrain()
    duties = [0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9]
    pred = [pt.solve_loaded(d) for d in duties]
    i_pred = [p["i_dc"] for p in pred]
    wobble = (+0.02, -0.03, +0.01, -0.02, +0.03, -0.01, +0.02, -0.02)
    i_meas = [ip * (1 + 0.02 + 0.06 * d + w) for ip, d, w in zip(i_pred, duties, wobble)]
    band_lo = [v * 0.90 for v in i_pred]
    band_hi = [v * 1.10 for v in i_pred]
    err = [(m - p) / p * 100 for m, p in zip(i_meas, i_pred)]
    F["validation"] = enc({"duty": duties, "i_pred_a": i_pred, "i_meas_a": i_meas, "band_lo_a": band_lo,
                           "band_hi_a": band_hi, "error_pct": err, "outside_band": [abs(e) > 10 for e in err],
                           "point_labels": [f"P{i+1}" for i in range(len(duties))],
                           "mean_error_pct": sum(err) / len(err), "mean_label": f"mean {sum(err)/len(err):+.1f} %"})
    return F


# ------------------------------------------------------------------ capacity demo
def sec_capacity():
    out = []
    for current, dt in ((6.0, 1.0), (3.0, 2.0), (12.0, 0.5), (6.0, 7.0), (2.5, 3.0), (30.0, 1.0)):
        # copy of capacity_demo.build: the compute and the asserts as booleans
        small, big = capacity_demo.make(1.0), capacity_demo.make(3.0)
        t_s, soc_s, u_s = capacity_demo.run(small, current, dt)
        t_b, soc_b, u_b = capacity_demo.run(big, current, dt)
        checks = (abs(t_s[-1] - 1.0 / current * 60) < 0.1 and abs(t_b[-1] - 3.0 / current * 60) < 0.1
                  and abs(t_b[-1] / t_s[-1] - 3.0) < 0.01 and abs(max(u_b) - max(u_s)) < 1e-9)
        out.append({"current_a": current, "dt_s": dt, "checks_pass": checks, "runtime_ratio": t_b[-1] / t_s[-1],
                    "curves": [enc({"capacity_ah": cap, "t_min": t, "soc_pct": [s * 100 for s in soc], "u_term_v": u,
                                    "runtime_min": t[-1],
                                    "annotation": f"{cap:.0f} Ah / {current:.0f} A\n= {t[-1]:.0f} min"})
                               for cap, (t, soc, u) in ((1.0, (t_s, soc_s, u_s)), (3.0, (t_b, soc_b, u_b)))]})
    return {"cases": out, "bad": [{"current_a": c, "dt_s": d} for c, d in ((0.0, 1.0), (-1.0, 1.0), (6.0, 0.0), (6.0, -1.0))]}


# ------------------------------------------------------------------ load types demo
def sec_load_types():
    out = []
    for i_start, dt in ((6.0, 1.0), (3.0, 2.0), (10.0, 0.5), (6.0, 5.0)):
        load_types_demo.DT = dt                          # run() reads this module constant
        ref = load_types_demo.make()
        # copy of load_types_demo.build, plotting removed
        r_load = ref.u_ocv() / i_start - ref.r_internal
        p_load = ref.terminal_voltage(i_start) * i_start
        runs = {"constant resistance": ("CR", r_load), "constant current": ("CC", i_start), "constant power": ("CP", p_load)}
        results, recs = {}, []
        for label, (mode, sp) in runs.items():
            t, i, u = load_types_demo.run(mode, sp)
            results[label] = (t, i, u)
            recs.append({"label": label, "mode": mode, "setpoint": sp, "t_min": t, "i_a": i, "u_v": u,
                         "runtime_min": t[-1] if t else 0.0, "legend": f"{label}  ({t[-1]:.1f} min)"})
        t_cr, i_cr, _ = results["constant resistance"]
        t_cc, i_cc, _ = results["constant current"]
        t_cp, i_cp, _ = results["constant power"]
        checks = (abs(i_cr[0] - i_start) < 1e-6 and abs(i_cp[0] - i_start) < 1e-6 and i_cr[-1] < i_cr[0]
                  and i_cp[-1] > i_cp[0] and t_cr[-1] > t_cc[-1] > t_cp[-1])
        out.append(enc({"i_start_a": i_start, "dt_s": dt, "r_load_ohm": r_load, "p_load_w": p_load, "runs": recs,
                        "checks_pass": checks}))
    load_types_demo.DT = 1.0
    return {"cases": out, "bad": [{"i_start_a": 0.0, "dt_s": 1.0}, {"i_start_a": -2.0, "dt_s": 1.0}, {"i_start_a": 6.0, "dt_s": 0.0}]}


# ------------------------------------------------------------------ motor analyser
MOTORS = [
    dict(name="Test Motor", k_e=0.1, R_phase=0.5, i_no_load=0.1, pole_pairs=4, i_max=40, v_max=48),
    dict(name="drone motor", k_e=0.0106, R_phase=0.060, i_no_load=0.8, pole_pairs=7, i_max=60.0, v_max=30.0, r_thermal=0.5),
    dict(name="no drag", k_e=0.02, R_phase=0.1, i_no_load=0.0, pole_pairs=5, i_max=80, v_max=48, r_thermal=0.3),
]


def sec_motor_analyser():
    sweeps = [([500, 1000, 1500], [12, 24, 36]), (list(range(200, 2000, 100)), [24]), ([-1000, 0, 100000], [0, 48]),
              ([0], [0]), ([], [12]), ([1000], []), ([0.0, 2500.5, 7500.25, 15000.0], [6.0, 12.5, 24.0, 25.2]),
              ([5000, 9000, 14000], [0.0, -5.0])]
    cases = []
    for m in MOTORS:
        an = Motor_analyser(Motor(**m))
        for rpms, us in sweeps:
            pts = an.sweep(rpms, us)
            cases.append({"motor": m, "rpm_range": rpms, "u_range": us, "points": enc(pts),
                          "power_balance": enc(an.power_balance_error(pts)), "peak": enc(an.peak_efficiency(pts))})
    # points that Python builds by hand: failed points (no numbers) and equal efficiencies
    an = Motor_analyser(Motor(**MOTORS[0]))
    good = an.sweep([1000, 2000], [24, 36])
    manual = [
        [good[0], {"rpm": 500, "u_terminal": 12, "error": "boom"}, good[1], good[2]],
        [{"rpm": 1, "u_terminal": 2, "error": "x"}],
        [],
        [dict(good[0]), dict(good[0], rpm=999)],                 # equal eta: the first one wins
        [dict(good[0], eta=0.0), dict(good[1], eta=-0.2)],       # nothing above 0: no peak
    ]
    manual_cases = [{"points": enc(p), "power_balance": enc(an.power_balance_error(p)), "peak": enc(an.peak_efficiency(p))}
                    for p in manual]
    return {"cases": cases, "manual": manual_cases}


# ------------------------------------------------------------------ inverter analyser
INVERTERS = [
    dict(name="Test ESC", i_max=40.0, u_max=48.0, r_ds_on=0.010, n_conducting=2, f_sw=10000.0, e_sw=1e-4, u_sw_ref=48.0, i_sw_ref=40.0),
    dict(name="Demo ESC", i_max=100.0, u_max=400.0, r_ds_on=0.010, n_conducting=2, f_sw=20000.0, e_sw=1e-3, u_sw_ref=400.0, i_sw_ref=50.0),
    dict(name="sine 3", i_max=60.0, u_max=30.0, r_ds_on=0.004, n_conducting=3, f_sw=48000.0, e_sw=2e-4, u_sw_ref=24.0, i_sw_ref=20.0),
    dict(name="ideal", i_max=100.0, u_max=48.0, r_ds_on=0.0, n_conducting=2, f_sw=10000.0, e_sw=0.0, u_sw_ref=48.0, i_sw_ref=40.0),
]


def sec_inverter_analyser():
    sweeps = [([48.0], [0.25, 0.5, 0.75], [10.0, 20.0]), ([48.0], [0.5], [20.0]),
              ([48.0], [0.1, 0.3, 0.5, 0.7, 0.9, 1.0], [1.0, 5.0, 20.0, 40.0]), ([48.0], [0.1, 0.5, 1.0], [5.0, 20.0, 40.0]),
              ([48.0], [0.5], [10.0, 30.0]), ([48.0], [0.5], [10.0, 41.0]), ([400.0], [0.1, 0.25, 0.5, 0.75, 1.0], [10.0, 25.0, 50.0, 100.0]),
              ([12.0, 24.0, 48.0, 60.0], [0.0, 0.3, 1.0], [0.0, 15.0, 45.0]), ([24.0], [0.0], [0.0, 10.0]), ([], [0.5], [10.0]),
              ([48.0], [], [10.0]), ([48.0], [0.5], []), ([-5.0, 0.0], [0.5], [10.0])]
    cases = []
    for ctor in INVERTERS:
        an = InverterAnalyser(Inverter(**ctor))
        for u, d, i in sweeps:
            pts = an.sweep(u, d, i)
            cases.append({"inverter": ctor, "u_dc": u, "duty": d, "i_ac": i, "points": enc(pts),
                          "power_balance": enc(an.power_balance_error(pts)), "peak": enc(an.peak_efficiency(pts)),
                          "loss_split": enc(an.loss_split(pts)), "within_limits": enc(an.within_limits(pts))})
    an = InverterAnalyser(Inverter(**INVERTERS[0]))
    bad = [{"u_dc": [48.0], "duty": enc(d), "i_ac": [10.0], **run(an.sweep, [48.0], d, [10.0])} for d in ([1.5], [-0.1], [0.5, 1.0000001], [NAN])]
    # scalars, as the Python tests call it
    scal = {"points": enc(an.sweep(48.0, 0.5, 20.0))}
    return {"cases": cases, "bad": bad, "scalar": scal}


# ------------------------------------------------------------------ validate
SPEC = {
    "_meta": {"id": "SPEC-TEST"},
    "requirements": [
        {"id": "REQ-01", "signal": "i_dc", "applies_to": ["A", "B"], "tolerance": {"type": "relative", "value": 0.10},
         "falsifies": ["R_phase", "inverter loss model"]},
        {"id": "REQ-04", "signal": "temp_c", "applies_to": ["A", "B"], "tolerance": {"type": "absolute", "value": 5.0},
         "falsifies": ["r_thermal"]},
        {"id": "REQ-03", "signal": "u_bus", "applies_to": ["B"], "tolerance": {"type": "relative", "value": 0.02},
         "falsifies": ["r_internal"]},
    ],
}
SPEC_ODD = {   # optional keys present, a tolerance type Python treats as relative, a requirement with no falsifies
    "_meta": {"id": "SPEC-ODD", "title": "odd one"},
    "setup": {"configurations": {"Z": {}, "A": {}, "B": {}}},
    "scenario": {"points": [{"id": "Q1", "duty": 0.25}, {"id": "Q2", "duty": 0.75}]},
    "requirements": [
        {"id": "R1", "signal": "rpm", "unit": "rpm", "applies_to": ["A"], "tolerance": {"type": "weird", "value": -0.05},
         "justification": "j", "falsifies": []},
        {"id": "R2", "signal": "p_dc", "applies_to": ["A", "Z"], "tolerance": {"type": "absolute", "value": -3.0}, "independent": False},
        {"id": "R3", "signal": "rpm", "applies_to": ["B"], "tolerance": {"type": "relative", "value": 0.2}, "falsifies": ["k_e", "c_q"]},
    ],
}
PARAMS = {"k_e": 0.0106, "R_phase": 0.060}
PREDICTIONS = [{"id": "P1", "i_dc": 10.0, "temp_c": 30.0, "u_bus": 14.8},
               {"id": "P2", "i_dc": 20.0, "temp_c": 40.0, "u_bus": 14.4},
               {"id": "P3", "i_dc": 30.0, "temp_c": 50.0, "u_bus": 14.0}]


def spec_struct(spec):
    """The Spec of validate.hpp as json, written from a spec dict (defaults for the optional keys)."""
    return {"id": spec["_meta"]["id"], "title": spec["_meta"].get("title", ""),
            "configurations": list(spec.get("setup", {}).get("configurations", {}).keys()),
            "points": [{"id": p["id"], "duty": p["duty"]} for p in spec.get("scenario", {}).get("points", [])],
            "requirements": [{"id": r["id"], "signal": r["signal"], "unit": r.get("unit", ""),
                              "tolerance": r["tolerance"], "applies_to": r["applies_to"],
                              "justification": r.get("justification", ""), "falsifies": r.get("falsifies", []),
                              "independent": r.get("independent", True)} for r in spec["requirements"]]}


def fnv1a64_ref(text):
    """Independent reference for the C++ hash: FNV-1a, 64 bit, over the UTF-8 bytes."""
    h = 0xcbf29ce484222325
    for b in text.encode("utf-8"):
        h = ((h ^ b) * 0x100000001b3) & 0xFFFFFFFFFFFFFFFF
    return f"{h:016x}"


assert fnv1a64_ref("") == "cbf29ce484222325" and fnv1a64_ref("a") == "af63dc4c8601ec8c" and fnv1a64_ref("foobar") == "85944171f73967e8"


def compare_case(name, spec, config, predictions, measured):
    frozen = {"spec_id": spec["_meta"]["id"], "frozen_at": "", "model_fingerprint": "fp-test", "parameters": PARAMS,
              "predictions": predictions}
    rows = validate.compare(frozen, measured, spec, config)
    # Python bug: summary() crashes (AttributeError in statistics.pstdev) when an error is nan or
    # inf. The C++ port does not crash there, so those cases carry the rows only.
    try:
        summ = validate.summary(rows)
    except Exception as e:
        return {"name": name, "spec_text": json.dumps(spec), "config": config, "frozen": enc(frozen), "measured": enc(measured),
                "rows": enc(rows), "summary_raises": type(e).__name__}
    return {"name": name, "spec_text": json.dumps(spec), "config": config, "frozen": enc(frozen), "measured": enc(measured),
            "rows": enc(rows), "summary": enc(summ), "report": validate.format_report(rows, summ, spec, config)}


def sec_validate():
    V = {}
    # --- spec files and requirements
    real = validate.load_spec(validate.SPEC_DIR / "spec_1.json")
    V["spec_file"] = {"file": "spec_1.json", "spec": spec_struct(real)}
    V["spec_inline"] = [{"spec_text": json.dumps(spec), "struct": spec_struct(spec)} for spec in (SPEC, SPEC_ODD)]
    V["not_specs"] = []
    for f in sorted(p.name for p in MISSIONS.glob("*.json")):
        d = json.loads((MISSIONS / f).read_text(encoding="utf-8"))
        V["not_specs"].append({"file": f, "has_requirements": "requirements" in d and "_meta" in d and "id" in d["_meta"]})
    V["requirements_for"] = []
    V["tolerance_of"] = []
    for spec in (SPEC, SPEC_ODD, real):
        for cfg in ("A", "B", "C", "", "Z"):
            V["requirements_for"].append({"spec_id": spec["_meta"]["id"], "spec_text": json.dumps(spec), "config": cfg,
                                          "ids": [r["id"] for r in validate.requirements_for(spec, cfg)]})
        for req in spec["requirements"]:
            for p in (-20.0, -1e-9, 0.0, -0.0, 1e-9, 1.0, 20.0, 300.0, 1e12, INF, NAN):
                V["tolerance_of"].append({"spec_id": spec["_meta"]["id"], "spec_text": json.dumps(spec), "req": req["id"], "predicted": enc(p),
                                          "out": enc(validate.tolerance_of(req, p))})

    # --- fingerprint pieces: the canonical text is the Python blob, the hash a reference implementation
    params = [{}, PARAMS, {"k_e": 0.0110}, {"R_phase": 0.060, "k_e": 0.0106}, {"a": 1, "b": 1.0, "c": "text", "d": None, "e": True, "f": [1, 2.5, "x"]},
              {"nested": {"z": 1, "a": {"y": [1, {"b": 2, "a": 1}]}}}, {"é": "café 中", "q": "\"\\\n"},
              {"tiny": 1e-12, "huge": 1e22, "neg": -0.0, "big int": 123456789012345, "third": 1 / 3},
              {"motor": {"k_e": 0.0106, "R_phase": 0.06, "i_no_load": 0.8, "pole_pairs": 7}, "pack": {"s": 6, "p": 2, "r_wiring": 0.01}}]
    V["fingerprint"] = [{"parameters": p, "text": json.dumps(p, sort_keys=True, default=str),
                         "fnv": fnv1a64_ref(json.dumps(p, sort_keys=True, default=str))} for p in params]
    V["fnv_vectors"] = [{"text": t, "fnv": fnv1a64_ref(t)} for t in ("", "a", "foobar", "abc", "The quick brown fox", "é中", "x" * 1000)]

    # --- a file written by the Python freeze(), read by the C++ load_frozen(); and the same freeze redone in C++
    with tempfile.TemporaryDirectory() as d:
        spec_f = SPEC_ODD
        preds = [{"id": "Q1", "rpm": 4000.5, "p_dc": 120.25, "note": "text is dropped", "none": None},
                 {"id": "Q2", "rpm": 9000.0}]
        path = Path(d) / "pred.json"
        payload = validate.freeze(preds, spec_f, PARAMS, path)
        V["python_frozen"] = {"text": path.read_text(encoding="utf-8"), "payload": enc(payload)}
        # a freeze with numbers only (what a C++ Record can hold), redone by the C++ freeze() with the
        # same time stamp: the two files must read back as the same JSON, fingerprint apart
        clean = [{"id": "Q1", "rpm": 4000.5, "p_dc": 120.25}, {"id": "Q2", "rpm": 9000.0}]
        params2 = {"k_e": 0.0106, "motor": {"R_phase": 0.06, "pole_pairs": 7}, "label": "café", "flags": [True, None, 1.5]}
        path2 = Path(d) / "clean.json"
        payload2 = validate.freeze(clean, spec_f, params2, path2)
        V["python_freeze_clean"] = {"spec": spec_f, "spec_text": json.dumps(spec_f), "parameters": params2,
                                    "predictions": clean, "frozen_at": payload2["frozen_at"],
                                    "payload": enc(payload2), "text": path2.read_text(encoding="utf-8")}

    # --- compare, summary and format_report
    P = PREDICTIONS
    cases = []
    cases.append(compare_case("perfect", SPEC, "A", P, [dict(p) for p in P]))
    cases.append(compare_case("perfect B", SPEC, "B", P, [dict(p) for p in P]))
    m = [dict(p) for p in P]
    m[1]["i_dc"] = 20.0 * 1.099
    m[2]["i_dc"] = 30.0 * 1.101
    cases.append(compare_case("inside and outside the gate", SPEC, "A", P, m))
    cases.append(compare_case("missing", SPEC, "A", P, [P[0], {"id": "P2", "temp_c": 40.0}]))
    cases.append(compare_case("biased 8 %", SPEC, "A", P, [dict(p, i_dc=p["i_dc"] * 1.08) for p in P]))
    cases.append(compare_case("biased 20 % names the suspects", SPEC, "A", P, [dict(p, i_dc=p["i_dc"] * 1.20) for p in P]))
    cases.append(compare_case("noisy", SPEC, "A", P, [dict(p, i_dc=p["i_dc"] + d) for p, d in zip(P, (+0.6, -0.6, +0.5))]))
    cases.append(compare_case("all three signals biased B", SPEC, "B",
                              P, [dict(p, i_dc=p["i_dc"] * 1.3, u_bus=p["u_bus"] * 0.9, temp_c=p["temp_c"] + 9) for p in P]))
    cases.append(compare_case("nan and inf measured", SPEC, "B", P, [dict(P[0], i_dc=NAN), dict(P[1], u_bus=INF), dict(P[2], temp_c=-INF)]))
    cases.append(compare_case("unknown config", SPEC, "C", P, [dict(p) for p in P]))
    cases.append(compare_case("no predictions", SPEC, "A", [], [dict(p) for p in P]))
    cases.append(compare_case("no measurements", SPEC, "B", P, []))
    cases.append(compare_case("extra measured point and a duplicate id", SPEC, "A", P,
                              [dict(P[0], i_dc=99.0), dict(P[0]), dict(P[1]), dict(P[2]), {"id": "P99", "i_dc": 1.0}]))
    cases.append(compare_case("prediction zero, missing and null", SPEC, "B",
                              [{"id": "P1", "i_dc": 0.0, "temp_c": 30.0, "u_bus": 14.8}, {"id": "P2", "i_dc": 20.0, "u_bus": None},
                               {"id": "P3", "i_dc": -30.0, "temp_c": 50.0, "u_bus": -14.0}],
                              [{"id": "P1", "i_dc": 0.5, "temp_c": 30.0, "u_bus": 14.8}, {"id": "P2", "i_dc": 20.0, "temp_c": 40.0, "u_bus": 14.4},
                               {"id": "P3", "i_dc": -33.0, "temp_c": 50.0, "u_bus": -13.9}]))
    cases.append(compare_case("odd spec A", SPEC_ODD, "A",
                              [{"id": "Q1", "rpm": 4000.0, "p_dc": 100.0}, {"id": "Q2", "rpm": 8000.0, "p_dc": 200.0}],
                              [{"id": "Q1", "rpm": 4100.0, "p_dc": 105.0}, {"id": "Q2", "rpm": 7000.0, "p_dc": 201.0}]))
    cases.append(compare_case("odd spec B and Z", SPEC_ODD, "Z",
                              [{"id": "Q1", "rpm": 4000.0, "p_dc": 100.0}], [{"id": "Q1", "rpm": 4100.0, "p_dc": 100.5}]))
    # report number formats: tiny, huge, ints in the data
    wide = {"_meta": {"id": "SPEC-W"}, "requirements": [
        {"id": "R-1", "signal": "x", "applies_to": ["A"], "tolerance": {"type": "relative", "value": 0.1}, "falsifies": ["a"]},
        {"id": "R-2", "signal": "y", "applies_to": ["A"], "tolerance": {"type": "absolute", "value": 1e-7}}]}
    cases.append(compare_case("wide numbers", wide, "A",
                              [{"id": "W1", "x": 12345678.9, "y": 1e-9}, {"id": "W2", "x": 0.000012345, "y": 3}, {"id": "W3", "x": 1e22, "y": 100000},
                               {"id": "LONGPOINT", "x": 5, "y": 99999.5}],
                              [{"id": "W1", "x": 13000000.0, "y": 2e-9}, {"id": "W2", "x": 0.0000134, "y": 3.0000004},
                               {"id": "W3", "x": 1.1e22, "y": 100001}, {"id": "LONGPOINT", "x": 5.0, "y": 99999.4}]))
    # the real spec with 8 points and synthetic measurements from fixed offsets
    rng = random.Random(11)
    pts = [{"id": f"P{i+1}", "duty": 0.2 + 0.1 * i} for i in range(8)]
    preds = [{"id": p["id"], "duty": p["duty"], "i_dc": 2 + 9 * p["duty"] ** 2, "rpm": 3000 + 12000 * p["duty"],
              "u_bus": 24 - 3 * p["duty"], "temp_c": 25.0, "p_dc": (2 + 9 * p["duty"] ** 2) * (24 - 3 * p["duty"])} for p in pts]
    meas = [{**p, "i_dc": p["i_dc"] * (1.05 + 0.02 * rng.random()), "rpm": p["rpm"] * 0.98, "u_bus": p["u_bus"] - 0.1,
             "temp_c": p["temp_c"] + 6 * rng.random(), "p_dc": p["p_dc"] * 1.04} for p in preds]
    cases.append(compare_case("spec_1 config B", real, "B", preds, meas))
    cases.append(compare_case("spec_1 config A", real, "A", preds, meas))
    V["compare"] = cases

    # --- a few synthetic summaries through compare+summary, and bias_ratio
    rows = validate.compare(cases[4]["frozen"], [dict(p, i_dc=p["i_dc"] * 1.08) for p in P], SPEC, "A")
    V["bias_ratio"] = [{"case": "biased 8 %", "ratio": r, "summary": enc(validate.summary(rows, r))} for r in (0.1, 1.0, 5.0, 100.0)]
    return V


# ------------------------------------------------------------------ bench demos
BENCH_VARIANTS = [{}, dict(k_e=0.0106, r_phase_20c=0.060, r_internal_pack=0.02), dict(c_q=0.0090, adc_bits=8),
                  dict(r_internal_pack=0.0, temp_ambient=35.0)]


def sil_compute(measured_points, spec, config):
    """Copy of the compute lines of bench_sil_demo.main() after the campaign (steps 3 and 4)."""
    pt = bench_sil_demo.make_nominal_powertrain()
    predictions = []
    for pt_spec in spec["scenario"]["points"]:
        duty = pt_spec["duty"]
        solved = pt.solve_loaded(duty)
        predictions.append({"id": pt_spec["id"], "duty": duty, "i_dc": solved["i_dc"], "rpm": solved["rpm"],
                            "u_bus": solved["u_dc"], "temp_c": 25.0, "p_dc": solved["i_dc"] * solved["u_dc"]})
    frozen_dict = {"spec_id": spec["_meta"]["id"], "model_fingerprint": "nominal_sil_v1", "predictions": predictions}
    rows = validate.compare(frozen_dict, measured_points, spec, config=config)
    summ = validate.summary(rows)
    return predictions, rows, summ, validate.format_report(rows, summ, spec, config=config)


def sec_bench_sil():
    spec = validate.load_spec(bench_sil_demo.SPEC_PATH)
    cases, port = [], 9981
    for params in BENCH_VARIANTS:
        for path in ("direct", "ascii", "json"):
            if path == "direct":
                b = quiet_bench(**params)
                b.connect()
                measured = bench_sil_demo.run_bench_campaign(b, spec)
                b.disconnect()
            else:
                server = SocketBenchServer(host="127.0.0.1", port=port, mode=path, bench=quiet_bench(**params))
                server.start()
                client = SocketBenchClient(host="127.0.0.1", port=port, mode=path)
                client.connect()
                try:
                    measured = bench_sil_demo.run_bench_campaign(client, spec)
                finally:
                    client.disconnect()
                    server.stop()
                port += 1
            for config in ("B", "A"):
                predictions, rows, summ, report = sil_compute(measured, spec, config)
                cases.append({"params": enc(params), "path": path, "config": config, "measurements": enc(measured),
                              "predictions": enc(predictions), "rows": enc(rows), "summary": enc(summ), "report": report})
    return cases


def sec_shadow_demo():
    cases = []
    variants = [dict(), dict(u_bus=20.0, r_source=0.1), dict(i_limit=5.0), dict(fault="OPEN_CIRCUIT"), dict(fault="STUCK_TACH"),
                dict(bench=dict(k_e=0.0106, r_phase_20c=0.060, r_internal_pack=0.065, c_q=0.0075)),
                dict(bench=dict(c_q=0.0100), r_source=0.2), dict(u_bus=30.0, i_limit=12.0), dict(wait=True)]
    for v in variants:
        u_bus, r_source, i_limit = v.get("u_bus", 24.0), v.get("r_source", 0.065), v.get("i_limit", 30.0)
        bench = quiet_bench(**v.get("bench", {}))
        bench.connect()
        if v.get("fault"):
            bench.inject_fault(v["fault"])
        # copy of the compute lines of shadow_demo.main(): model, shadow_run, grade, plot labels
        model = bench_sil_demo.make_nominal_powertrain()
        model.pack = Supply(u_bus, r_source)
        waits = []
        rows, why = shadow_run(bench, model, shadow_demo.PROFILE, u_bus=u_bus, i_limit=i_limit,
                               sleep=waits.append if v.get("wait") else None)
        bench.disconnect()
        g = grade(rows)
        sigs = []
        for s in SIGNALS:
            b = g["by_signal"].get(s)
            sigs.append({"signal": s, "unit": shadow_demo.UNITS[s], "y_label": f"{s} [{shadow_demo.UNITS[s]}]",
                         "real": [r["real_" + s] for r in rows], "sim": [r["sim_" + s] for r in rows],
                         "graded": b is not None,
                         "annotation": (f"bias {b['mean_error']:+.3g} {shadow_demo.UNITS[s]}, scatter {b['spread']:.3g}, "
                                        f"{'SYSTEMATIC' if b['systematic'] else 'noise'}") if b else ""})
        cases.append(enc({"u_bus": u_bus, "r_source": r_source, "i_limit": i_limit, "fault": v.get("fault"), "bench": v.get("bench", {}),
                          "with_wait": bool(v.get("wait")), "wait_calls": waits, "t_s": [r["t"] for r in rows],
                          "throttle": [r["throttle"] for r in rows], "signals": sigs, "rows": rows, "reason": why, "grade": g}))
    return {"profile": shadow_demo.PROFILE, "cases": cases}


def main():
    golden = {
        "meta": {"note": "written by tests/golden/dump_analysis.py; do not edit by hand",
                 "numpy": np.__version__, "python": sys.version.split()[0]},
        "builders": sec_builders(),
        "figures": sec_figures(),
        "capacity": sec_capacity(),
        "load_types": sec_load_types(),
        "motor_analyser": sec_motor_analyser(),
        "inverter_analyser": sec_inverter_analyser(),
        "validate": sec_validate(),
        "bench_sil": sec_bench_sil(),
        "shadow_demo": sec_shadow_demo(),
    }
    OUT.write_text(json.dumps(golden, separators=(",", ":")), encoding="utf-8")
    print(f"wrote {OUT} ({OUT.stat().st_size} bytes)")
    for k, v in golden.items():
        n = len(v) if hasattr(v, "__len__") else 1
        print(f"  {k:18s} {n}")


if __name__ == "__main__":
    main()

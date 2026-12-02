"""Write tests/golden/model.json: inputs and outputs of the Python model for the C++ port.

Run from the repo root:   python tests/golden/dump_model.py

Every ported module gets a section. Each case stores the inputs and what the Python
package returned (or the exception NAME it raised), so tests/cpp/test_model.cpp can rebuild
the same objects, call the C++ and compare number by number. Nothing here is hand-computed:
every expected value comes from running aether/model.

Non-finite floats are written as the strings "inf", "-inf", "nan" (JSON has no such numbers).
"""
import inspect
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "archive" / "python"))

from aether.model.bms import BMS, CoulombCounter                       # noqa: E402
from aether.model.cell import Cell_advanced, Cell_simple               # noqa: E402
from aether.model.inverter import Inverter                             # noqa: E402
from aether.model.loads import Brake                                   # noqa: E402
from aether.model.motor import Motor                                   # noqa: E402
from aether.model.pack import Pack                                     # noqa: E402
from aether.model.powertrain import Powertrain                         # noqa: E402
from aether.model.propeller import Propeller                           # noqa: E402
from aether.model.propeller_table import PropellerTable, build_curve, DATA   # noqa: E402
from aether.model.shared_pack import RotorShare                        # noqa: E402
from aether.model.supply import Supply                                 # noqa: E402

OUT = Path(__file__).with_name("model.json")
DATA_DIR = ROOT / "data"
MISSIONS = ROOT / "missions"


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
    if isinstance(x, np.ndarray):
        return [enc(v) for v in x.tolist()]
    if x is None or isinstance(x, str):
        return x
    raise TypeError(f"cannot encode {type(x)}")


def run(fn, *a, **k):
    """{"ok": result} or {"raises": exception class name}."""
    try:
        r = fn(*a, **k)
    except Exception as e:                      # the name is the contract, see test_model.cpp
        return {"raises": type(e).__name__}
    return {"ok": enc(r)}


def builds(ctor, *a, **k):
    """Call a constructor, keep only whether it raised (the object itself is not data)."""
    ctor(*a, **k)


def sig_defaults(cls):
    return {n: p.default for n, p in inspect.signature(cls.__init__).parameters.items()
            if p.default is not inspect.Parameter.empty}


# ------------------------------------------------------------------ shared parameter sets
CELL_LIPO = dict(chemistry="LiPo", capacity_ah=3.0, r_internal=0.020, u_full=4.2, u_empty=3.3,
                 i_max=30.0, r_thermal=0.1, soc=1.0, mass_kg=0.05)
CELL_NMC = dict(chemistry="NMC", capacity_ah=3.0, r_internal=0.020, u_full=4.2, u_empty=3.0,
                i_max=35.0, r_thermal=0.2, soc=1.0, mass_kg=0.05)
INV_ESC = dict(name="ESC", i_max=60.0, u_max=30.0, r_ds_on=0.005, n_conducting=2, f_sw=16000.0,
               e_sw=5e-5, u_sw_ref=25.0, i_sw_ref=40.0)
INV_SPEC = dict(name="Test Inverter", i_max=45, u_max=30.0, r_ds_on=0.004, n_conducting=2,
                f_sw=20000, e_sw=5e-5, u_sw_ref=26.0, i_sw_ref=40.0)
MOT_DRONE = dict(name="drone motor", k_e=0.0106, R_phase=0.060, i_no_load=0.8, pole_pairs=7,
                 i_max=60.0, v_max=30.0, r_thermal=0.5)
MOT_SPEC = dict(name="Test Motor", k_e=0.0106, R_phase=0.05, i_no_load=0.8, pole_pairs=7,
                i_max=35, v_max=26.0, r_thermal=0.5)
PROP_104 = dict(name="10x4.5", diameter_in=10.0, pitch_in=4.5, c_t=0.10, c_q=0.0075,
                tip_speed_max=240.0)
TABLE_KW = dict(name="APC SF 10x7 (UIUC)", diameter_in=10, pitch_in=7,
                static_file="apcsf_10x7_static_kt0827.txt",
                tunnel_files=["apcsf_10x7_kt0828_3008.txt", "apcsf_10x7_kt0830_3999.txt",
                              "apcsf_10x7_kt0831_5003.txt", "apcsf_10x7_kt0833_6006.txt"],
                tip_speed_max=240.0, ct_scale=1.0, cp_scale=1.0)

OCV = json.loads((DATA_DIR / "ocv_tables.json").read_text())
SOC_PTS = OCV["soc_points"]


def make_cell(c):
    if "soc_points" in c:
        kw = {k: v for k, v in c.items() if k != "ocv_chemistry"}
        return Cell_advanced(**kw)
    return Cell_simple(**c)


def adv(chem, **over):
    d = dict(chemistry=chem, capacity_ah=3.0, r_internal=0.020, soc_points=SOC_PTS,
             ocv_points=OCV["chemistries"][chem]["ocv"], i_max=30.0, r_thermal=0.1, soc=1.0,
             mass_kg=0.05, ocv_chemistry=chem)
    d.update(over)
    return d


# ------------------------------------------------------------------ sections
def sec_defaults():
    """Attributes after constructing with the required arguments only."""
    cell = Cell_simple("X", 3.0, 0.02, 4.2, 3.3, 30.0)
    cella = Cell_advanced("X", 3.0, 0.02, [0.0, 1.0], [3.0, 4.2], 30.0)
    pack = Pack(cell)
    mot = Motor("m", 0.0106, 0.05, 0.8, 7, 35, 26)
    inv = Inverter("e", 45, 30)
    prop = Propeller("p", 10, 4.5, 0.1, 0.0075)
    tab = PropellerTable("t", 10, 7, TABLE_KW["static_file"], TABLE_KW["tunnel_files"])
    br = Brake("b", 1e-4)
    rs = RotorShare(pack, 2)
    sup = Supply(24.0)
    bms = BMS(pack, 50.0, 15.0)
    return {
        "Cell_simple": enc({k: getattr(cell, k) for k in ("r_thermal", "soc", "mass_kg")}),
        "Cell_advanced": enc({k: getattr(cella, k) for k in ("r_thermal", "soc", "mass_kg")}),
        "Pack": enc({"series": pack.series, "parallel": pack.parallel, "r_wiring": pack.r_wiring}),
        "Motor": enc({k: getattr(mot, k) for k in ("r_thermal", "k_t", "broken_flag")}),
        "Inverter": enc({k: getattr(inv, k) for k in
                         ("r_ds_on", "n_conducting", "f_sw", "e_sw", "u_sw_ref", "i_sw_ref")}),
        "Propeller": enc({k: getattr(prop, k) for k in ("tip_speed_max", "diameter", "pitch")}),
        "PropellerTable": enc({k: getattr(tab, k) for k in
                               ("tip_speed_max", "ct_scale", "cp_scale", "v_air", "diameter")}),
        "Brake": enc({"t_friction": br.t_friction}),
        "RotorShare": enc({"i_other": rs.i_other, "n": rs.n}),
        "Supply": enc({"r_source": sup.r_source, "mass_kg": sup.mass_kg}),
        "BMS": enc({"u_cell_min": bms.u_cell_min, "u_cell_max": bms.u_cell_max,
                    "temp_max_c": bms.temp_max_c, "soc_warn": bms.soc_warn,
                    "estimator_soc": bms.estimator.soc,
                    "estimator_capacity_ah": bms.estimator.capacity_ah,
                    "contactor_closed": bms.contactor_closed}),
    }


def sec_interp():
    tables = [
        ([0.0, 0.5, 1.0], [3.0, 3.5, 4.0]),
        ([0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0], OCV["chemistries"]["NMC"]["ocv"]),
        ([0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0], OCV["chemistries"]["LFP"]["ocv"]),
        ([0.2, 0.8], [1.0, -1.0]),
        ([-2.0, -1.0, 0.0, 5.0, 100.0], [0.0, 0.0, 1.0, 1.0, 50.0]),      # flat segments, wide steps
        ([0.0, 1e-12, 1.0], [0.0, 1.0, 2.0]),                              # nearly duplicate knot
    ]
    xs = [-5.0, -2.0, -0.2, 0.0, 1e-13, 0.05, 0.1, 0.15, 0.2, 0.45, 0.5, 0.5000001, 0.8, 0.999,
          1.0, 1.3, 3.0, 99.9, 100.0, 150.0]
    cases = []
    for xp, fp in tables:
        out = [float(np.interp(x, xp, fp)) for x in xs]
        cases.append({"xp": xp, "fp": fp, "x": xs, "out": enc(out)})
    return cases


def sec_cell():
    simple = [
        dict(CELL_LIPO),
        dict(CELL_NMC),
        dict(chemistry="LFP", capacity_ah=2.5, r_internal=0.035, u_full=3.45, u_empty=2.0,
             i_max=20.0, r_thermal=0.35, soc=0.4, mass_kg=0.07),
        dict(chemistry="ideal", capacity_ah=1.0, r_internal=0.0, u_full=4.2, u_empty=3.3,
             i_max=10.0, r_thermal=0.0, soc=0.0, mass_kg=0.04),
    ]
    steps = [(-35.0, 600.0, 25.0), (0.0, 10.0, 25.0), (10.0, 1800.0, -10.0), (31.0, 100000.0, 40.0)]
    cases = []
    for c in simple:
        for soc in (0.0, 0.37, 1.0):
            for (i, dt, amb) in steps:
                cases.append(_cell_case("simple", {**c, "soc": soc}, i, dt, amb))
    for chem in OCV["chemistries"]:
        for soc in (0.0, 0.05, 0.45, 0.5, 0.999, 1.0, -0.2, 1.3):
            i, dt, amb = steps[len(cases) % len(steps)]
            cases.append(_cell_case("advanced", adv(chem, soc=soc), i, dt, amb))
    # a table that does not span 0..1, and an uneven one
    cases.append(_cell_case("advanced", adv("NMC", soc_points=[0.2, 0.5, 0.9], ocv_points=[3.1, 3.7, 4.1], soc=0.1,
                                            ocv_chemistry=None), 5.0, 60.0, 25.0))
    cases.append(_cell_case("advanced", adv("NMC", soc_points=[0.2, 0.5, 0.9], ocv_points=[3.1, 3.7, 4.1], soc=0.7,
                                            ocv_chemistry=None), 5.0, 60.0, 25.0))
    bad = [
        dict(soc_points=[0.0, 0.5, 0.4], ocv_points=[3.0, 3.5, 4.0]),       # not increasing
        dict(soc_points=[0.0, 1.0], ocv_points=[3.0, 3.5, 4.0]),            # length mismatch
        dict(soc_points=[0.0, 100.0], ocv_points=[3.0, 4.2]),               # percent
        dict(soc_points=[0.5], ocv_points=[3.0]),                           # one point
        dict(soc_points=[-0.1, 0.5, 1.0], ocv_points=[2.9, 3.5, 4.2]),      # starts below 0
        dict(soc_points=[0.0, 0.5, 0.5, 1.0], ocv_points=[3.0, 3.5, 3.6, 4.2]),   # duplicate
        dict(soc_points=[], ocv_points=[]),                                  # empty
    ]
    good = dict(chemistry="NMC", capacity_ah=3.0, r_internal=0.020, i_max=30.0)
    bad_cases = [{"ctor": {**good, **b}, **run(builds, Cell_advanced, **{**good, **b})} for b in bad]
    return {"cases": cases, "bad_tables": bad_cases}


def _cell_case(kind, ctor, i, dt, amb):
    c = make_cell(ctor)
    out = {
        "u_ocv": c.u_ocv(), "terminal_voltage": c.terminal_voltage(i), "p_loss": c.p_loss(i),
        "temperature": c.temperature(i, amb), "temperature_default": c.temperature(i),
        "over_current": c.over_current(i), "is_empty": c.is_empty(),
        "u_full": c.u_full, "u_empty": c.u_empty,
    }
    out["discharge_return"] = c.discharge(i, dt)
    out["soc_after"] = c.soc
    out["is_empty_after"] = c.is_empty()
    return {"kind": kind, "ctor": enc(ctor), "i_load": i, "dt": dt, "ambient_c": amb, "out": enc(out)}


PACKS = [
    ("P1 LiPo 6S2P", CELL_LIPO, dict(n_series=6, n_parallel=2, r_wiring=0.0)),
    ("P2 LiPo 6S2P wired", CELL_LIPO, dict(n_series=6, n_parallel=2, r_wiring=0.015)),
    ("P3 NMC 6S2P", CELL_NMC, dict(n_series=6, n_parallel=2, r_wiring=0.010)),
    ("P4 adv NMC 4S3P", adv("NMC"), dict(n_series=4, n_parallel=3, r_wiring=0.005)),
    ("P5 adv LFP 12S1P", adv("LFP", soc=0.6), dict(n_series=12, n_parallel=1, r_wiring=0.02)),
    ("P6 1S1P half", {**CELL_LIPO, "soc": 0.5}, dict(n_series=1, n_parallel=1, r_wiring=0.0)),
    ("P7 empty", {**CELL_LIPO, "soc": 0.0}, dict(n_series=6, n_parallel=2, r_wiring=0.0)),
    ("P8 massless", {**CELL_LIPO, "mass_kg": 0.0}, dict(n_series=3, n_parallel=2, r_wiring=0.0)),
]


def sec_pack():
    cases = []
    for name, cell, pk in PACKS:
        for i in (-20.0, 0.0, 5.0, 20.0, 55.0, 100.0):
            p = Pack(make_cell(cell), **pk)
            out = {
                "cell_current": p.cell_current(i), "u_ocv": p.u_ocv(),
                "terminal_voltage": p.terminal_voltage(i), "sag": p.sag(i),
                "r_internal": p.r_internal(), "p_loss": p.p_loss(i), "power": p.power(i),
                "mass_kg": p.mass_kg(), "mass_kg_pf1": p.mass_kg(1.0),
                "specific_energy": p.specific_energy_wh_kg(),
                "specific_energy_pf125": p.specific_energy_wh_kg(1.25),
                "capacity_ah": p.capacity_ah(), "energy_wh": p.energy_wh(), "soc_after_energy": p.soc(),
                "i_max": p.i_max, "over_current": p.over_current(i),
                "temperature": p.temperature(i, -10.0), "temperature_default": p.temperature(i),
                "soc": p.soc(), "voltage_at_current": p.voltage_at_current(i), "is_empty": p.is_empty(),
            }
            out["discharge_return"] = p.discharge(i, 1800.0)
            out["soc_after"] = p.soc()
            out["is_empty_after"] = p.is_empty()
            cases.append({"name": name, "cell": enc(cell), "pack": pk, "i_load": i, "out": enc(out)})
    bad = [dict(n_series=0), dict(n_parallel=0), dict(n_series=-1), dict(r_wiring=-0.01)]
    bad_cases = [{"args": b, **run(builds, Pack, make_cell(CELL_LIPO), **b)} for b in bad]
    return {"cases": cases, "bad": bad_cases}


def sec_motor():
    motors = [
        dict(name="Test Motor", k_e=0.1, R_phase=0.5, i_no_load=0.1, pole_pairs=4, i_max=40, v_max=48, r_thermal=0.5),
        MOT_DRONE,
        MOT_SPEC,
        dict(name="no drag", k_e=0.02, R_phase=0.1, i_no_load=0.0, pole_pairs=5, i_max=80, v_max=48, r_thermal=0.3),
    ]
    cases = []
    for m in motors:
        for rpm in (-2000.0, 0.0, 1000.0, 8000.0, 15000.0, 40000.0):
            for u in (0.0, 12.0, 24.0, 25.2):
                cases.append({"ctor": m, "rpm": rpm, "u_terminal": u,
                              "out": enc(Motor(**m).operating_point(rpm, u))})
    thermal = []
    for m in motors:
        mm = Motor(**m)
        for I in (-5.0, 0.0, 10.0, 35.0):
            for amb in (25.0, 40.0, -5.0):
                thermal.append({"ctor": m, "I": I, "ambient": amb, "out": mm.thermal_model(I, amb)})
            thermal.append({"ctor": m, "I": I, "ambient": None, "out": mm.thermal_model(I)})
    mm = Motor(**MOT_SPEC)
    mm.flag_broken()
    return {"cases": cases, "thermal": enc(thermal), "broken_after_flag": mm.broken_flag}


def sec_inverter():
    invs = [
        dict(name="Test ESC", i_max=40.0, u_max=48.0, r_ds_on=0.010, n_conducting=2, f_sw=10000.0,
             e_sw=1e-4, u_sw_ref=48.0, i_sw_ref=40.0),
        dict(name="ideal", i_max=100.0, u_max=48.0, r_ds_on=0.0, n_conducting=2, f_sw=10000.0,
             e_sw=0.0, u_sw_ref=48.0, i_sw_ref=40.0),
        dict(name="sine 3", i_max=60.0, u_max=30.0, r_ds_on=0.004, n_conducting=3, f_sw=48000.0,
             e_sw=2e-4, u_sw_ref=24.0, i_sw_ref=20.0),
        INV_SPEC,
    ]
    cases = []
    for ctor in invs:
        inv = Inverter(**ctor)
        for u_dc in (-5.0, 0.0, 24.0, 48.0, 60.0):
            for duty in (0.0, 0.1, 0.5, 1.0):
                i_acs = [-10.0, 0.0, 5.0, 40.0, 41.0]
                pts = [inv.operating_point(u_dc, duty, i) for i in i_acs]
                cases.append({
                    "ctor": ctor, "u_dc": u_dc, "duty": duty, "i_ac": i_acs, "points": enc(pts),
                    "ac_voltage": inv.ac_voltage(u_dc, duty), "output_voltage": inv.output_voltage(u_dc, duty),
                    "p_conduction": enc([inv.p_conduction(i) for i in i_acs]),
                    "p_switching": enc([inv.p_switching(u_dc, i) for i in i_acs]),
                    "p_loss": enc([inv.p_loss(u_dc, i) for i in i_acs]),
                    "over_current": enc([inv.over_current(i) for i in i_acs]),
                })
    inv = Inverter(**invs[0])
    bad = []
    for d in (1.5, -0.1, 1.0000001, float("nan")):
        bad.append({"duty": enc(d), "ac_voltage": run(inv.ac_voltage, 48.0, d),
                    "operating_point": run(inv.operating_point, 48.0, d, 10.0)})
    return {"cases": cases, "bad_duty": bad}


def sec_loads():
    brakes = [dict(name="eddy", k_visc=2e-4, t_friction=0.02), dict(name="viscous", k_visc=5e-4, t_friction=0.0),
              dict(name="dry", k_visc=0.0, t_friction=0.05), dict(name="zero", k_visc=0.0, t_friction=0.0)]
    cases = []
    for b in brakes:
        br = Brake(**b)
        for rpm in (-1000.0, 0.0, 500.0, 3000.0, 12000.0):
            for rho in (1.225, 0.9):
                cases.append({"ctor": b, "rpm": rpm, "rho": rho, "torque": br.torque(rpm, rho),
                              "torque_default_rho": br.torque(rpm), "point": enc(br.operating_point(rpm, rho)),
                              "point_default_rho": enc(br.operating_point(rpm))})
    bad = [dict(name="x", k_visc=-1e-4), dict(name="x", k_visc=1e-4, t_friction=-0.01)]
    return {"cases": cases, "bad": [{"args": b, **run(builds, Brake, **b)} for b in bad]}


def sec_propeller():
    props = [
        PROP_104,
        dict(name="8in", diameter_in=8.0, pitch_in=4.0, c_t=0.10, c_q=0.0075, tip_speed_max=240.0),
        dict(name="16in", diameter_in=16.0, pitch_in=8.0, c_t=0.12, c_q=0.009, tip_speed_max=300.0),
        dict(name="efficient", diameter_in=10.0, pitch_in=4.5, c_t=0.10, c_q=0.0050, tip_speed_max=240.0),
    ]
    cases = []
    for pc in props:
        p = Propeller(**pc)
        for rpm in (-3000.0, 0.0, 1000.0, 4000.0, 9000.0, 18000.0, 20000.0):
            for rho in (1.225, 0.9):
                cases.append({"ctor": pc, "rpm": rpm, "rho": rho, "out": enc({
                    "thrust": p.thrust(rpm, rho), "torque": p.torque(rpm, rho), "power": p.power(rpm, rho),
                    "tip_speed": p.tip_speed(rpm), "over_tip_speed": p.over_tip_speed(rpm),
                    "figure_of_merit": p.figure_of_merit(rpm, rho), "thrust_default": p.thrust(rpm),
                    "point": p.operating_point(rpm, rho), "point_default": p.operating_point(rpm),
                })})
        rfts = []
        for thrust in (-1.0, 0.0, 1.0, 5.0, 12.0):
            for rho in (1.225, 0.9):
                rfts.append({"thrust": thrust, "rho": rho, "out": p.rpm_for_thrust(thrust, rho)})
            rfts.append({"thrust": thrust, "rho": None, "out": p.rpm_for_thrust(thrust)})
        cases.append({"ctor": pc, "geometry": enc({"diameter": p.diameter, "pitch": p.pitch,
                                                   "disk_area": p.disk_area()}), "rpm_for_thrust": enc(rfts)})
    return cases


def table_kw(**over):
    d = dict(TABLE_KW)
    d.update(over)
    return d


def sec_propeller_table():
    j_list = [-0.5, 0.0, 1e-12, 0.05, 0.092, 0.1, 0.2, 0.3, 0.45, 0.6, 0.7, 0.8, 0.85, 0.9, 1.2, 5.0]
    variants = [table_kw(), table_kw(ct_scale=0.9, cp_scale=1.1), table_kw(tip_speed_max=200.0)]
    cases = []
    for kw in variants:
        t = PropellerTable(**kw)
        knots = [c[0] for c in t.curve]
        coeff = [{"j": j, "out": enc(t.coefficients(j))} for j in j_list + knots]
        pts = []
        for v_air in (0.0, 5.0, 13.0, 25.0):
            t.v_air = v_air
            for rpm in (-100.0, 0.0, 500.0, 3000.0, 6000.0, 12000.0, 20000.0):
                for rho in (1.225, 0.9):
                    pts.append({"v_air": v_air, "rpm": rpm, "rho": rho, "out": enc({
                        "advance_ratio": t.advance_ratio(rpm), "thrust": t.thrust(rpm, rho),
                        "torque": t.torque(rpm, rho), "power": t.power(rpm, rho),
                        "tip_speed": t.tip_speed(rpm), "over_tip_speed": t.over_tip_speed(rpm),
                        "efficiency": t.efficiency(rpm, rho), "point": t.operating_point(rpm, rho)})})
        cases.append({"kwargs": kw, "curve": enc(t.curve), "j_max": t.j_max, "coefficients": coeff,
                      "points": pts})
    d = Path(DATA) if DATA else None
    curve = build_curve(d / TABLE_KW["static_file"], [d / f for f in TABLE_KW["tunnel_files"]])
    return {"cases": cases, "build_curve": enc(curve)}


# ---- powertrain rigs
def rig_cfg(cell, pack, inverter, motor, source=None, load=None):
    return {"cell": cell, "pack": pack, "source": source or {"type": "pack"},
            "inverter": inverter, "motor": motor, "load": load}


def build_rig(cfg):
    pk = Pack(make_cell(cfg["cell"]), **cfg["pack"])
    s = cfg["source"]
    if s["type"] == "pack":
        bus = pk
    elif s["type"] == "rotor_share":
        bus = RotorShare(pk, s["n"], s.get("i_other", 0.0))
    else:
        bus = Supply(s["u_set"], s["r_source"], s.get("mass_kg", 0.0))
    ld = cfg["load"]
    load = None
    if ld is not None:
        if ld["type"] == "propeller":
            load = Propeller(**ld["kwargs"])
        elif ld["type"] == "table":
            load = PropellerTable(**ld["kwargs"])
            load.v_air = ld["v_air"]
        else:
            load = Brake(**ld["kwargs"])
    return Powertrain(bus, Inverter(**cfg["inverter"]), Motor(**cfg["motor"]), load)


def do_call(pt, fn, a):
    if fn == "solve":
        p = pt.solve(**a)
        p["_power_balance_error"] = pt.power_balance_error(p)
        return p
    if fn == "solve_loaded":
        p = pt.solve_loaded(**a)
        p["_power_balance_error"] = pt.power_balance_error(p)
        p["_shaft_power_error"] = pt.shaft_power_error(p)
        return p
    if fn == "hover_power_for_mass":
        p = pt.hover_power_for_mass(**a)
        p["_power_balance_error"] = pt.power_balance_error(p)
        return p
    return getattr(pt, fn)(**a)


def rig_case(name, cfg, calls):
    out = []
    for fn, a in calls:
        pt = build_rig(cfg)               # a fresh rig per call: calls never share state
        out.append({"fn": fn, "args": enc(a), **run(do_call, pt, fn, a)})
    return {"name": name, "cfg": enc(cfg), "calls": out}


def sec_powertrain():
    c = CELL_LIPO
    pk = dict(n_series=6, n_parallel=2, r_wiring=0.0)
    cases = []

    # --- electrical only (test_powertrain.py)
    grid = [("solve", dict(duty=d, rpm=r)) for d in (0.0, 0.3, 0.5, 0.7, 0.9, 1.0)
            for r in (0.0, 2000.0, 5000.0, 8000.0, 11000.0, 30000.0)]
    cases.append(rig_case("electrical stock", rig_cfg(c, pk, INV_ESC, MOT_DRONE), grid))
    cases.append(rig_case("electrical soft pack", rig_cfg({**c, "r_internal": 0.050}, pk, INV_ESC, MOT_DRONE),
                          [("solve", dict(duty=0.45, rpm=8000.0)), ("solve", dict(duty=1.0, rpm=0.0))]))
    cases.append(rig_case("electrical stiff pack", rig_cfg({**c, "r_internal": 0.005}, pk, INV_ESC, MOT_DRONE),
                          [("solve", dict(duty=0.45, rpm=8000.0)), ("solve", dict(duty=1.0, rpm=0.0))]))
    cases.append(rig_case("electrical errors", rig_cfg(c, pk, INV_ESC, MOT_DRONE), [
        ("solve", dict(duty=1.5, rpm=1000.0)), ("solve", dict(duty=-0.2, rpm=1000.0)),
        ("solve", dict(duty=0.8, rpm=8000.0, max_iter=1)),            # NotConverged after every retry
        ("solve", dict(duty=0.8, rpm=8000.0, tol=1e-12, max_iter=60, relaxation=0.9)),
        ("solve", dict(duty=0.8, rpm=8000.0, tol=1e-6, relaxation=0.2)),
        ("solve_loaded", dict(duty=0.5)), ("torque_residual", dict(duty=0.5, rpm=1000.0)),
        ("duty_for_thrust", dict(thrust=1.0)),                        # no propeller: ValueError
    ]))

    # --- mechanical loop with a static propeller (test_powertrain_loaded.py)
    load_p = {"type": "propeller", "kwargs": PROP_104}
    duties = (0.0, 0.05, 0.3, 0.5, 0.7, 0.9, 1.0)
    cfg_p = rig_cfg(c, pk, INV_ESC, MOT_DRONE, load=load_p)
    calls = [("solve_loaded", dict(duty=d)) for d in duties]
    calls += [("solve_loaded", dict(duty=0.6, rho=0.9)), ("solve_loaded", dict(duty=1.5)),
              ("solve_loaded", dict(duty=0.6, max_iter=5)),
              ("solve_loaded", dict(duty=0.6, tol_rpm=1e-3, max_iter=100))]
    calls += [("torque_residual", dict(duty=0.5, rpm=r)) for r in (0.0, 4000.0, 9000.0, 13000.0)]
    calls += [("duty_for_thrust", dict(thrust=t)) for t in (-1.0, 0.0, 1.0, 3.0, 5.0)]
    calls += [("duty_for_thrust", dict(thrust=4.0, rho=0.9)),
              ("duty_for_thrust", dict(thrust=1e6)),                  # ThrustUnreachable
              ("duty_for_thrust", dict(thrust=3.0, max_iter=3)),      # NotConverged
              ("duty_for_thrust", dict(thrust=3.0, tol=1e-4))]
    calls += [("hover_thrust_for_mass", dict(total_mass_kg=m)) for m in (0.0, 1.0, 2.0)]
    calls += [("hover_thrust_for_mass", dict(total_mass_kg=1.5, n_rotors=6, g=9.80665))]
    cases.append(rig_case("static propeller 6S2P", cfg_p, calls))
    cases.append(rig_case("heavy propeller", rig_cfg(c, pk, INV_ESC, MOT_DRONE,
                                                     load={"type": "propeller", "kwargs": {**PROP_104, "c_q": 0.0150}}),
                          [("solve_loaded", dict(duty=d)) for d in (0.4, 0.8, 1.0)]))
    cases.append(rig_case("light propeller", rig_cfg(c, pk, INV_ESC, MOT_DRONE,
                                                     load={"type": "propeller", "kwargs": {**PROP_104, "c_q": 0.0050}}),
                          [("solve_loaded", dict(duty=d)) for d in (0.4, 0.8, 1.0)]))
    cases.append(rig_case("drained pack", rig_cfg({**c, "soc": 0.2}, pk, INV_ESC, MOT_DRONE, load=load_p),
                          [("duty_for_thrust", dict(thrust=4.0)), ("solve_loaded", dict(duty=0.8)),
                           ("duty_for_thrust", dict(thrust=7.0))]))
    cases.append(rig_case("empty pack", rig_cfg({**c, "soc": 0.0}, pk, INV_ESC, MOT_DRONE, load=load_p),
                          [("solve_loaded", dict(duty=0.5)), ("duty_for_thrust", dict(thrust=1.0))]))

    # --- mass and sizing (test_powertrain_mass.py)
    cfg_m = rig_cfg(CELL_NMC, pk | {"r_wiring": 0.010}, dict(name="ESC", i_max=45.0, u_max=30.0, r_ds_on=0.005,
                                                             n_conducting=2, f_sw=10000.0, e_sw=1e-4, u_sw_ref=48.0,
                                                             i_sw_ref=40.0),
                    dict(name="Motor", k_e=0.0106, R_phase=0.060, i_no_load=0.8, pole_pairs=7, i_max=35.0,
                         v_max=26.0, r_thermal=0.5), load=load_p)
    calls = [("hover_power_for_mass", dict(total_mass_kg=m)) for m in (0.5, 1.0, 2.0)]
    calls += [("hover_power_for_mass", dict(total_mass_kg=1.2, n_rotors=6, rho=0.9, g=9.81)),
              ("hover_power_for_mass", dict(total_mass_kg=50.0)),     # ThrustUnreachable
              ("battery_weight_penalty", dict(dry_mass_kg=0.8)),
              ("battery_weight_penalty", dict(dry_mass_kg=0.5, n_rotors=6, rho=1.1, packaging_factor=1.25)),
              ("battery_weight_penalty", dict(dry_mass_kg=3.0))]
    cases.append(rig_case("mass and sizing", cfg_m, calls))

    # --- RotorShare on one pack (test_shared_pack.py, vtol.py)
    spec = json.loads((MISSIONS / "mission_demo.json").read_text())
    cell_s = dict(spec["cell"])
    pk_s = {k: v for k, v in spec["pack"].items() if k != "name"}
    inv_s, mot_s = spec["inverter"], spec["motor"]
    load_s = {"type": "propeller", "kwargs": spec["propeller"]}
    for label, src in (("pack", {"type": "pack"}), ("share 1", {"type": "rotor_share", "n": 1}),
                       ("share 4", {"type": "rotor_share", "n": 4}),
                       ("share 4 + other", {"type": "rotor_share", "n": 4, "i_other": 12.0}),
                       ("share 1 + other", {"type": "rotor_share", "n": 1, "i_other": 30.0})):
        cases.append(rig_case(f"mission_demo on {label}", rig_cfg(cell_s, pk_s, inv_s, mot_s, src, load_s), [
            ("solve_loaded", dict(duty=0.6)), ("solve_loaded", dict(duty=1.0)), ("solve_loaded", dict(duty=0.0)),
            ("duty_for_thrust", dict(thrust=2.94)),
            ("hover_power_for_mass", dict(total_mass_kg=1.5, n_rotors=4)),
            ("battery_weight_penalty", dict(dry_mass_kg=0.8)),
            ("solve", dict(duty=0.5, rpm=6000.0))]))

    # --- lab supply and brake load (test_shadow_loads.py)
    sup = {"type": "supply", "u_set": 24.0, "r_source": 0.065}
    br = {"type": "brake", "kwargs": dict(name="eddy", k_visc=2e-4, t_friction=0.02)}
    cases.append(rig_case("supply with propeller", rig_cfg(c, pk, INV_ESC, MOT_DRONE, sup, load_p), [
        ("solve_loaded", dict(duty=d)) for d in (0.2, 0.5, 0.8, 1.0)] + [
        ("duty_for_thrust", dict(thrust=3.0)), ("battery_weight_penalty", dict(dry_mass_kg=0.8))]))
    cases.append(rig_case("supply with massive supply", rig_cfg(c, pk, INV_ESC, MOT_DRONE,
                                                                {**sup, "mass_kg": 0.4}, load_p),
                          [("battery_weight_penalty", dict(dry_mass_kg=0.8))]))
    cases.append(rig_case("pack with brake", rig_cfg(c, pk, INV_ESC, MOT_DRONE, load=br), [
        ("solve_loaded", dict(duty=d)) for d in (0.0, 0.1, 0.5, 1.0)] + [("duty_for_thrust", dict(thrust=1.0))]))
    cases.append(rig_case("supply with brake", rig_cfg(c, pk, INV_ESC, MOT_DRONE, sup, br), [
        ("solve_loaded", dict(duty=d)) for d in (0.1, 0.5, 0.9)]))

    # --- measured tables, forward flight (fixedwing.py, vtol.py)
    spec_fw = json.loads((MISSIONS / "fixedwing_demo.json").read_text())
    pk_fw = {k: v for k, v in spec_fw["pack"].items() if k != "name"}
    for v_air in (0.0, 8.0, 13.0, 20.0, 40.0):
        ld = {"type": "table", "kwargs": table_kw(), "v_air": v_air}
        cases.append(rig_case(f"fixedwing table v_air={v_air}",
                              rig_cfg(spec_fw["cell"], pk_fw, spec_fw["inverter"], spec_fw["motor"], load=ld), [
            ("solve_loaded", dict(duty=d)) for d in (0.0, 0.3, 0.6, 1.0)] + [
            ("duty_for_thrust", dict(thrust=t)) for t in (1.0, 2.5)] + [
            ("duty_for_thrust", dict(thrust=100.0))]))
    ld = {"type": "table", "kwargs": table_kw(ct_scale=0.9, cp_scale=1.1), "v_air": 13.0}
    cases.append(rig_case("fixedwing table scaled", rig_cfg(spec_fw["cell"], pk_fw, spec_fw["inverter"],
                                                            spec_fw["motor"], load=ld),
                          [("solve_loaded", dict(duty=d)) for d in (0.4, 0.8)]))
    return cases


def sec_shared_pack():
    cases = []
    for name, cell, pk in PACKS[:6]:
        for (n, other) in ((1, 0.0), (4, 0.0), (4, 12.0), (2, 30.0)):
            for i in (0.0, 3.0, 10.0):
                p = Pack(make_cell(cell), **pk)
                s = RotorShare(p, n, other)
                out = {
                    "terminal_voltage": s.terminal_voltage(i), "sag": s.sag(i), "p_loss": s.p_loss(i),
                    "temperature": s.temperature(i, -10.0), "temperature_default": s.temperature(i),
                    "over_current": s.over_current(i), "u_ocv": s.u_ocv(), "soc": s.soc(),
                    "is_empty": s.is_empty(), "mass_kg": s.mass_kg(), "mass_kg_pf": s.mass_kg(1.3),
                    "capacity_ah": s.capacity_ah(),
                }
                out["discharge_return"] = s.discharge(i, 60.0)
                out["soc_after"] = p.soc()
                cases.append({"name": name, "cell": enc(cell), "pack": pk, "n": n, "i_other": other, "i_rotor": i,
                              "out": enc(out)})
    pk = Pack(make_cell(CELL_LIPO), 6, 2)
    bad = [{"n": n, **run(builds, RotorShare, pk, n)} for n in (0, -1)]
    return {"cases": cases, "bad": bad}


def sec_supply():
    cases = []
    for (u, r, m) in ((24.0, 0.065, 0.0), (25.2, 0.0, 0.0), (12.0, 0.5, 0.3), (0.0, 0.1, 0.0)):
        s = Supply(u, r, m)
        for i in (-5.0, 0.0, 10.0, 60.0):
            cases.append({"u_set": u, "r_source": r, "mass_kg": m, "i": i, "out": enc({
                "terminal_voltage": s.terminal_voltage(i), "p_loss": s.p_loss(i), "soc": s.soc(),
                "mass_kg_attr": s.mass_kg, "discharge_returns_none": s.discharge(i, 1.0) is None})})
        cases.append({"u_set": u, "r_source": r, "mass_kg": m, "mass_kg_call": run(s.mass_kg, 1.10)})
    return cases


def sec_bms():
    cell = CELL_LIPO
    pk = dict(n_series=6, n_parallel=2, r_wiring=0.0)

    def scenario(name, bms_kw, steps, cell_over=None, pack_over=None):
        c = {**cell, **(cell_over or {})}
        p = Pack(make_cell(c), **{**pk, **(pack_over or {})})
        bms = BMS(p, **bms_kw)
        out = []
        for st in steps:
            op = st["op"]
            rec = {"step": st}
            if op == "update":
                s = bms.update(st["i_pack"], st["dt"], st.get("ambient_c", 25.0))
                rec["status"] = enc(s)
            elif op == "measure":
                rec["measurement"] = enc(bms.measure(st["i_pack"], st.get("ambient_c", 25.0)))
                rec["limits"] = enc(bms.check_limits(bms.measure(st["i_pack"], st.get("ambient_c", 25.0)), 0.5))
            elif op == "reset":
                bms.reset_faults()
            elif op == "cell_soc":
                p.cell.soc = st["value"]
            elif op == "cell_discharge":
                p.cell.discharge(st["i"], st["dt"])
            rec["after"] = enc({
                "state": bms.state(), "estimation_error": bms.estimation_error(),
                "estimator_soc": bms.estimator.soc, "contactor_closed": bms.contactor_closed,
                "allowed_discharge": bms.current_allowed(), "allowed_charge": bms.current_allowed(charging=True),
                "latched_faults": bms.latched_faults})
            out.append(rec)
        return {"name": name, "cell": enc(c), "pack": {**pk, **(pack_over or {})}, "bms": enc(bms_kw), "steps": out}

    base = dict(i_max_discharge=50.0, i_max_charge=15.0)
    U = lambda i, dt, amb=25.0: {"op": "update", "i_pack": i, "dt": dt, "ambient_c": amb}      # noqa: E731
    return [
        scenario("measure at rest and under load", base,
                 [{"op": "measure", "i_pack": 0.0}, {"op": "measure", "i_pack": 20.0}, {"op": "measure", "i_pack": -20.0},
                  {"op": "measure", "i_pack": 80.0, "ambient_c": 40.0}]),
        scenario("wrong initial guess persists", {**base, "initial_soc_guess": 0.80},
                 [U(6.0, 60.0), {"op": "cell_discharge", "i": 3.0, "dt": 60.0}, U(6.0, 600.0)]),
        scenario("coulomb counter tracks the pack", base,
                 [U(6.0, 1800.0), {"op": "cell_discharge", "i": 3.0, "dt": 1800.0}, U(6.0, 5000.0),
                  U(0.0, 10.0), U(-6.0, 100000.0)]),
        scenario("over current latches and a reset clears", base,
                 [U(60.0, 1.0), U(10.0, 1.0), {"op": "reset"}, U(10.0, 1.0), U(50.0, 1.0), U(50.1, 1.0)]),
        scenario("charge limit is separate", base,
                 [{"op": "cell_soc", "value": 0.5}, U(-10.0, 1.0), U(-20.0, 1.0), U(-15.0, 1.0)]),
        scenario("under voltage trips", {**base, "u_cell_min": 3.0},
                 [{"op": "cell_soc", "value": 0.0}, U(60.0, 1.0), {"op": "reset"}, U(1.0, 1.0)]),
        scenario("over voltage trips", {**base, "u_cell_max": 4.25},
                 [U(-14.0, 1.0), {"op": "reset"}, {"op": "cell_soc", "value": 1.0}], cell_over={"u_full": 4.4}),
        scenario("over temperature trips", {**base, "temp_max_c": 40.0},
                 [U(40.0, 1.0, 25.0), {"op": "reset"}, U(40.0, 1.0, 38.0), U(1.0, 1.0, 41.0)],
                 cell_over={"r_thermal": 1.0}),
        scenario("low soc warns without faulting", {**base, "soc_warn": 0.20, "initial_soc_guess": 0.15},
                 [U(1.0, 1.0), U(1.0, 100000.0), U(-1.0, 100000.0)]),
        scenario("custom limits and several faults at once",
                 dict(i_max_discharge=10.0, i_max_charge=5.0, u_cell_min=3.8, u_cell_max=4.1, temp_max_c=26.0,
                      soc_warn=0.9, initial_soc_guess=0.5),
                 [U(30.0, 1.0), U(-30.0, 1.0), {"op": "reset"}, U(0.0, 1.0)], cell_over={"r_thermal": 0.5}),
        scenario("single cell pack", dict(i_max_discharge=5.0, i_max_charge=5.0),
                 [U(2.0, 3600.0), U(2.0, 3600.0), U(6.0, 1.0)], pack_over=dict(n_series=1, n_parallel=1)),
    ]


def sec_vehicles():
    """Objects built from the mission JSONs, the way the simulators build them."""
    out = []
    for fname in ("mission_demo.json", "fixedwing_demo.json", "vtol_demo.json"):
        spec = json.loads((MISSIONS / fname).read_text())
        cfg_pack = {k: v for k, v in spec["pack"].items() if k != "name"}
        cell = Cell_simple(**spec["cell"])
        pk = Pack(cell, **cfg_pack)
        rec = {"file": fname,
               "vehicle_type": spec.get("_meta", {}).get("vehicle_type", ""),
               "has_propeller": "propeller" in spec, "has_table": "propeller_table" in spec,
               "airframe": enc(spec.get("airframe")),
               "pack": enc({"mass_kg": pk.mass_kg(), "energy_wh": pk.energy_wh(), "u_ocv": pk.u_ocv(),
                            "r_internal": pk.r_internal(), "capacity_ah": pk.capacity_ah(), "i_max": pk.i_max}),
               "chains": []}
        duties = (0.0, 0.25, 0.6, 1.0)
        if "propeller" in spec:
            share = RotorShare(pk, 4) if fname == "vtol_demo.json" else pk
            pt = Powertrain(share, Inverter(**spec["inverter"]), Motor(**spec["motor"]), Propeller(**spec["propeller"]))
            rec["chains"].append({"kind": "propeller", "n_share": 4 if fname == "vtol_demo.json" else 0,
                                  "points": [run(pt.solve_loaded, d) for d in duties],
                                  "duty_for_thrust": run(pt.duty_for_thrust, 2.0)})
        if "propeller_table" in spec:
            tab = PropellerTable(**spec["propeller_table"])
            tab.v_air = 15.0
            share = RotorShare(pk, 1) if fname == "vtol_demo.json" else pk
            pt = Powertrain(share, Inverter(**spec["inverter"]), Motor(**spec["motor"]), tab)
            rec["chains"].append({"kind": "table", "n_share": 1 if fname == "vtol_demo.json" else 0, "v_air": 15.0,
                                  "points": [run(pt.solve_loaded, d) for d in duties],
                                  "duty_for_thrust": run(pt.duty_for_thrust, 2.0)})
        out.append(rec)
    return out


def main():
    golden = {
        "meta": {"note": "written by tests/golden/dump_model.py; do not edit by hand",
                 "numpy": np.__version__, "python": sys.version.split()[0]},
        "defaults": sec_defaults(),
        "interp": sec_interp(),
        "cell": sec_cell(),
        "pack": sec_pack(),
        "motor": sec_motor(),
        "inverter": sec_inverter(),
        "loads": sec_loads(),
        "propeller": sec_propeller(),
        "propeller_table": sec_propeller_table(),
        "powertrain": sec_powertrain(),
        "shared_pack": sec_shared_pack(),
        "supply": sec_supply(),
        "bms": sec_bms(),
        "vehicles": sec_vehicles(),
    }
    OUT.write_text(json.dumps(golden, separators=(",", ":")), encoding="utf-8")
    print(f"wrote {OUT} ({OUT.stat().st_size} bytes)")
    for k, v in golden.items():
        n = len(v) if hasattr(v, "__len__") else 1
        print(f"  {k:16s} {n}")


if __name__ == "__main__":
    main()

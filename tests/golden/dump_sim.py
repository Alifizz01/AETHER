"""Write tests/golden/sim.json: inputs and outputs of the Python sim layer for the C++ port.

Run from the repo root:   python tests/golden/dump_sim.py        (takes several minutes: the
Python solver needs about 0.1 s per step)

Every scripted run is a list of ops (step, set, reset, launch, sweep, ...). The Python object is
driven through the list and what each op returned (the whole record, every field) and the state
afterwards are stored next to the op. tests/cpp/test_sim.cpp replays the same list through the
C++ classes and compares number by number. Nothing here is hand-computed: every expected value
comes from running aether/sim.

Runs that need a pack to run empty quickly use a copy of a mission spec with a smaller cell
capacity. That copy is stored inside sim.json ("spec"), so the C++ test builds the same vehicle.

Non-finite floats are written as the strings "inf", "-inf", "nan" (JSON has no such numbers).
None becomes null.
"""
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "archive" / "python"))

from aether.model import cell, inverter, motor, pack, powertrain, propeller   # noqa: E402
from aether.sim import fixedwing, flight, vtol                                # noqa: E402
from aether.sim.fixedwing import LiveCruise, cruise                           # noqa: E402
from aether.sim.flight import LiveFlight, air_density, gust, station_keeping  # noqa: E402
from aether.sim.simulator import Simulator                                    # noqa: E402
from aether.sim.vtol import LiveVTOL                                          # noqa: E402

OUT = Path(__file__).with_name("sim.json")
MISSIONS = ROOT / "missions"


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


def load(name):
    return json.loads((MISSIONS / name).read_text())


DEMO, PLANE, QUAD = load("mission_demo.json"), load("fixedwing_demo.json"), load("vtol_demo.json")
SHORT = dict(altitude_m=10, cruise_km=0.3, climb_ms=4, descent_ms=3, transition_accel_ms2=4, back_decel_ms2=4)


def small_pack(spec, capacity_ah):
    s = copy.deepcopy(spec)
    s["cell"]["capacity_ah"] = capacity_ah
    return s


def weak_limits(spec, tip=100.0, one_tunnel_file=False):
    """A copy with low current and tip speed limits, so the over-current and tip speed warnings fire
    (and with one tunnel file only, so the cruise propeller leaves its measured J range)."""
    s = copy.deepcopy(spec)
    s["motor"]["i_max"] = 12
    s["inverter"]["i_max"] = 15
    s["cell"]["i_max"] = 5.0
    if "propeller" in s:
        s["propeller"]["tip_speed_max"] = tip
    if "propeller_table" in s:
        s["propeller_table"]["tip_speed_max"] = tip
        if one_tunnel_file:
            s["propeller_table"]["tunnel_files"] = s["propeller_table"]["tunnel_files"][:1]
    return s


# ------------------------------------------------------------------ the scripted runs
class Run:
    """Drives one Live object through ops and stores every result."""

    def __init__(self, name, spec_file, spec, make, state, ctor):
        self.name, self.spec_file, self.spec = name, spec_file, spec
        self.obj, self.state, self.ops = make(), state, []
        self.ctor = ctor

    def _add(self, op, **extra):
        self.ops.append({"op": op, **extra, "state": enc(self.state(self.obj))})

    def step(self, dt=1.0):
        ret = self.obj.step(dt)
        self._add("step", dt=dt, ret=enc(ret))
        return ret

    def steps(self, n, dt=1.0):
        for _ in range(n):
            self.step(dt)

    def until(self, pred, dt, limit):
        for _ in range(limit):
            if pred(self.obj):
                break
            self.step(dt)
        else:
            raise RuntimeError(f"{self.name}: condition not reached in {limit} steps")

    def set(self, **kw):
        self.obj.set_controls(**kw)
        self._add("set", kwargs=kw, controls=enc(dict(self.obj.controls)))

    def reset(self):
        self.obj.reset()
        self._add("reset")

    def step_raises(self, dt=1.0):
        """A step that Python itself aborts with ZeroDivisionError (see NOTES of the port)."""
        try:
            self.obj.step(dt)
        except ZeroDivisionError:
            self._add("step_raises", dt=dt, raises="ZeroDivisionError")
        else:
            raise RuntimeError("expected ZeroDivisionError")

    def launch(self):
        self.obj.launch()
        self._add("launch")

    def sweep(self, n):
        keep = self.obj.prop.v_air
        res = self.obj.sweep_power(n)
        self._add("sweep", n=n, ret=enc(res), v_air_before=keep, v_air_after=self.obj.prop.v_air)

    def solve_at(self, v, rho, climb):
        aero, p, why = self.obj.solve_at(v, rho, climb)
        self._add("solve_at", v=v, rho=rho, climb_ms=climb, aero=enc(aero), point=enc(p), reason=why)

    def result(self):
        out = {"name": self.name, "ctor": self.ctor, "ops": self.ops, "history": enc(self.obj.history)}
        if self.spec_file:
            out["spec_file"] = self.spec_file
        else:
            out["spec"] = self.spec
        return out


def flight_state(f):
    return {"t": f.t, "status": f.status, "reason": f.reason, "hist_len": len(f.history),
            "soc": f.pack.soc(), "mass_kg": f.total_mass(), "has_last": f.last is not None}


def cruise_state(f):
    return {"t": f.t, "status": f.status, "reason": f.reason, "hist_len": len(f.history),
            "soc": f.pack.soc(), "mass_kg": f.total_mass(), "distance_m": f.distance_m,
            "has_last": f.last is not None, "v_air": f.prop.v_air}


def vtol_state(f):
    return {"t": f.t, "phase": f.phase, "status": f.status, "reason": f.reason, "alt": f.alt, "v": f.v,
            "x": f.x, "energy": dict(f.energy), "seconds": dict(f.seconds), "hist_len": len(f.history),
            "soc": f.pack.soc(), "mass_kg": f.mass(), "has_last": f.last is not None,
            "v_air": f.prop.v_air}


def flight_run(name, n, history=600, spec=None, spec_file="mission_demo.json"):
    spec = spec or DEMO
    return Run(name, None if spec is not DEMO else spec_file, spec if spec is not DEMO else None,
               lambda: LiveFlight(spec, n_rotors=n, history=history), flight_state,
               {"n_rotors": n, "history": history})


def cruise_run(name, history=600, spec=None):
    spec = spec or PLANE
    return Run(name, "fixedwing_demo.json" if spec is PLANE else None, None if spec is PLANE else spec,
               lambda: LiveCruise(spec, history=history), cruise_state, {"history": history})


def vtol_run(name, history=900, spec=None):
    spec = spec or QUAD
    return Run(name, "vtol_demo.json" if spec is QUAD else None, None if spec is QUAD else spec,
               lambda: LiveVTOL(spec, history=history), vtol_state, {"history": history})


def multirotor_runs():
    runs = []
    r = flight_run("flight_default_200", 4)
    r.steps(200)
    runs.append(r)

    r = flight_run("flight_controls_mid", 4, history=50)          # history 50: trimmed after step 50
    r.steps(15)
    r.set(wind_ms=8.0, gust=0.4)
    r.steps(15)
    r.set(payload_kg=0.3)
    r.steps(15)
    r.set(altitude_m=1500, temp_c=35)
    r.steps(15)
    r.set(wind_from="right", cda_m2=0.05, speed=2, dry_mass_kg=0.6)
    r.steps(20)
    r.set(wind_ms=14.0, gust=1.0, altitude_m=0, temp_c=-10)
    r.steps(25)
    r.set(wind_ms=0.0, payload_kg=0.0, gust=0.0, wind_from="left", cda_m2=0.03, speed=1.0, dry_mass_kg=0.55,
          temp_c=15)
    r.steps(10)
    runs.append(r)

    for n in (6, 8):
        r = flight_run(f"flight_{n}_rotors", n)
        r.steps(25)
        r.set(wind_ms=6.0, gust=0.3)
        r.steps(25)
        r.set(payload_kg=0.2)
        r.steps(10)
        runs.append(r)

    spec = small_pack(DEMO, 0.5)
    r = flight_run("flight_until_empty", 4, spec=spec)
    r.until(lambda f: f.status != "FLYING", 15.0, 200)
    r.steps(3, 15.0)                                               # landed: step returns the old record
    runs.append(r)

    r = flight_run("flight_unreachable_at_start", 4)
    r.set(payload_kg=50.0)
    r.steps(3)
    r.set(payload_kg=0.0)
    r.steps(2)                                                     # still LANDED
    r.reset()
    r.steps(5)                                                     # flies again, controls kept
    runs.append(r)

    r = flight_run("flight_unreachable_mid_run", 4)
    r.steps(10)
    r.set(payload_kg=50.0)
    r.steps(3)                                                     # landed, step returns the last record
    runs.append(r)

    r = flight_run("flight_warnings_default_spec", 4)             # pack over-current, low headroom
    r.set(payload_kg=5.5)
    r.steps(5)
    r.set(payload_kg=0.0, wind_ms=45.0, gust=0.3)
    r.steps(5)
    runs.append(r)

    r = flight_run("flight_warnings_weak_limits", 4, spec=weak_limits(DEMO, tip=60.0))   # motor, ESC, pack, tip speed
    r.steps(5)
    r.set(payload_kg=1.5, wind_ms=10.0)
    r.steps(5)
    r.set(payload_kg=3.5, wind_ms=20.0)
    r.steps(5)
    runs.append(r)

    r = flight_run("flight_zero_mass", 4)                          # weight 0: headroom and endurance inf
    r.set(dry_mass_kg=-r.obj.pack.mass_kg())
    r.steps(3)
    runs.append(r)

    r = flight_run("flight_reset_mid", 4)
    r.set(wind_ms=7.0, gust=0.5)
    r.steps(20)
    r.reset()
    r.steps(20)
    runs.append(r)
    return runs


def plane_runs():
    runs = []
    r = cruise_run("cruise_default_200")
    r.steps(200)
    runs.append(r)

    r = cruise_run("cruise_controls_mid", history=40)
    r.steps(10)
    for kw in (dict(airspeed_ms=9), dict(airspeed_ms=11), dict(airspeed_ms=16), dict(airspeed_ms=20),
               dict(airspeed_ms=13, climb_ms=1.5), dict(climb_ms=-1.0), dict(climb_ms=0.0, headwind_ms=5),
               dict(headwind_ms=20.0),                       # ground speed <= 0: range None, backwards warning
               dict(headwind_ms=0.0, altitude_m=2000), dict(altitude_m=0, temp_c=30),
               dict(temp_c=15, payload_kg=0.3), dict(cd0=0.05), dict(oswald_e=0.7), dict(speed=2),
               dict(airspeed_ms=7.0),                        # inside the 1.2x stall warning band
               dict(airspeed_ms=8.5),                        # just above the stall speed: near-stall warning
               dict(airspeed_ms=26.0),                       # fast, J near the end of the table
               dict(airspeed_ms=3.0),                        # below stall speed: CANNOT HOLD
               dict(airspeed_ms=45.0),                       # thrust unreachable: CANNOT HOLD
               dict(airspeed_ms=0.2),                        # max(1, v) = 1 m/s: stalled
               dict(airspeed_ms=13.0)):
        r.set(**kw)
        r.steps(4)
    runs.append(r)

    r = cruise_run("cruise_warnings_weak_limits", spec=weak_limits(PLANE, one_tunnel_file=True))
    r.steps(3)
    for v in (7.2, 7.8, 10.0, 16.0, 24.0):
        r.set(airspeed_ms=v)
        r.steps(3)
    r.set(airspeed_ms=13.0, payload_kg=2.0)                        # heavy: near stall at 13 m/s
    r.steps(3)
    runs.append(r)

    r = cruise_run("cruise_cannot_hold_first")                  # no previous record: partial record
    r.set(airspeed_ms=3.0)
    r.steps(3)
    r.set(airspeed_ms=13.0)
    r.steps(5)
    runs.append(r)

    r = cruise_run("cruise_unreachable_first")
    r.set(airspeed_ms=45.0)
    r.steps(2)
    r.set(airspeed_ms=13.0, climb_ms=6.0)
    r.steps(3)
    runs.append(r)

    spec = small_pack(PLANE, 0.4)
    r = cruise_run("cruise_until_empty", spec=spec)
    r.until(lambda f: f.status == "LANDED", 20.0, 200)
    r.steps(3, 20.0)
    runs.append(r)

    r = cruise_run("cruise_idle_descent")                           # thrust 0, p_pack_in 0: Python divides by it
    r.set(climb_ms=-1.0)
    r.steps(3)
    r.set(climb_ms=-1.5)
    r.steps(2)
    r.set(climb_ms=-3.0)
    r.step_raises()
    r.step_raises()
    r.set(climb_ms=0.0)
    r.steps(3)
    runs.append(r)

    r = cruise_run("cruise_reset_mid")
    r.set(airspeed_ms=15.0)
    r.steps(20)
    r.reset()
    r.steps(20)
    runs.append(r)

    r = cruise_run("cruise_sweeps_and_solve_at")
    r.sweep(20)
    r.steps(10)
    r.sweep(20)                                                 # after steps: pack lighter, v_air kept
    r.set(payload_kg=3.0)
    r.sweep(10)                                                 # top speeds out of reach: None points
    r.set(payload_kg=0.0, altitude_m=1000, climb_ms=1.0, cd0=0.04)
    r.sweep(5)
    r.sweep(0)
    r.set(altitude_m=0, climb_ms=0.0, cd0=0.035)
    for v, rho, climb in [(13.0, 1.225, 0.0), (9.0, 1.225, 0.0), (6.0, 1.225, 0.0), (40.0, 1.225, 0.0),
                          (13.0, 1.225, 3.0), (20.0, 1.1, 0.0), (13.0, 0.9, 2.0), (30.0, 1.225, -2.0),
                          (11.0, 1.0, 0.5), (16.0, 1.225, 0.0)]:
        r.solve_at(v, rho, climb)
    runs.append(r)
    return runs


def vtol_runs():
    runs = []
    # full mission, default controls except where noted; changes in the middle of the flight
    r = vtol_run("vtol_default_mission")
    r.set(payload_kg=0.2)
    r.launch()
    r.launch()                                                  # second launch while climbing: nothing
    n = 0
    while r.obj.phase != "LANDED":
        r.step(1.0)
        n += 1
        if n == 60:
            r.set(headwind_ms=3.0, temp_c=30.0)
        if n == 110:
            r.set(cruise_speed_ms=17.0, transition_cl=0.6)
        if n > 600:
            raise RuntimeError("vtol_default_mission does not end")
    r.steps(2)
    runs.append(r)

    r = vtol_run("vtol_short_twice", history=30)
    r.set(**SHORT)
    r.step(1.0)                                                 # still on the ground: returns None
    r.launch()
    r.launch()
    r.until(lambda f: f.phase == "LANDED", 1.0, 400)
    r.steps(2)
    r.launch()                                                  # from LANDED: reset, climb again
    r.steps(25)
    r.launch()                                                  # while flying: nothing
    r.until(lambda f: f.phase == "LANDED", 1.0, 400)
    runs.append(r)

    r = vtol_run("vtol_big_dt")
    r.set(**SHORT)
    r.launch()
    r.until(lambda f: f.phase == "LANDED", 7.3, 400)
    runs.append(r)

    r = vtol_run("vtol_small_dt")
    r.set(**SHORT)
    r.launch()
    r.steps(40, 0.02)
    r.until(lambda f: f.phase == "LANDED", 0.3, 800)
    runs.append(r)

    r = vtol_run("vtol_reset_mid")
    r.set(**SHORT)
    r.launch()
    r.steps(15)
    r.reset()
    r.step(1.0)
    r.launch()
    r.steps(10)
    runs.append(r)

    r = vtol_run("vtol_too_heavy")
    r.set(payload_kg=40.0)
    r.launch()
    r.steps(2)
    r.set(payload_kg=0.0)
    r.launch()                                                  # LANDED -> reset -> climb
    r.steps(3)
    runs.append(r)

    r = vtol_run("vtol_headwind_stops_cruise")
    r.set(**SHORT)
    r.set(headwind_ms=20.0)
    r.launch()
    r.until(lambda f: f.phase == "LANDED", 1.0, 400)
    runs.append(r)

    r = vtol_run("vtol_cruise_speed_too_low")                   # wing cannot carry W at transition_cl
    r.set(**SHORT)
    r.set(cruise_speed_ms=5.0)
    r.launch()
    r.until(lambda f: f.phase == "LANDED", 1.0, 400)
    runs.append(r)

    r = vtol_run("vtol_warnings_weak_limits", spec=weak_limits(QUAD, one_tunnel_file=True))
    r.set(**SHORT)
    r.set(cruise_speed_ms=24.0, payload_kg=0.5)
    r.launch()
    r.until(lambda f: f.phase == "LANDED", 1.0, 400)
    runs.append(r)

    spec = small_pack(QUAD, 0.4)
    r = vtol_run("vtol_pack_empty", spec=spec)
    r.set(cruise_km=3.0)
    r.launch()
    r.until(lambda f: f.phase == "LANDED", 5.0, 400)
    runs.append(r)
    return runs


# ------------------------------------------------------------------ Simulator
def make_pt(spec):
    pk = pack.Pack(cell=cell.Cell_simple(**spec["cell"]), **{k: v for k, v in spec["pack"].items() if k != "name"})
    return powertrain.Powertrain(pk, inverter.Inverter(**spec["inverter"]), motor.Motor(**spec["motor"]),
                                 propeller.Propeller(**spec["propeller"]))


def sim_run(name, spec, phases, dt, rho, ops_fn):
    sim = Simulator(make_pt(spec), phases, dt=dt, rho=rho)
    ops = []

    def add(op, **kw):
        ops.append({"op": op, **kw, "state": enc({"t": sim.t, "stopped_because": sim.stopped_because,
                                                  "log_len": len(sim.log), "soc": sim.powertrain.pack.soc()})})

    ops_fn(sim, add)
    return {"name": name, "spec": spec, "phases": phases, "dt": dt, "rho": rho, "ops": ops,
            "log": enc(sim.log)}


def simulator_runs():
    runs = []
    ph = DEMO["mission"]["phases"]
    dt = DEMO["mission"]["dt"]

    def full(sim, add):
        add("summarise", ret=enc(sim.summarise()))              # empty log: NO_DATA
        add("stop_reason", ret=sim.stop_reason())
        s = sim.run()
        add("run", max_time=None, ret=enc(s))
        add("stop_reason", ret=sim.stop_reason())
        add("step", ret=enc(sim.step()))                        # stopped: None
    runs.append(sim_run("demo_mission", DEMO, ph, dt, 1.225, full))

    def manual(sim, add):
        for _ in range(5):
            add("step", ret=enc(sim.step()))
        add("summarise", ret=enc(sim.summarise()))              # stopped_because still None
        add("stop_reason", ret=sim.stop_reason())
        sim.reset()
        add("reset")
        add("summarise", ret=enc(sim.summarise()))
        for _ in range(3):
            add("step", ret=enc(sim.step()))
        add("run", max_time=30.0, ret=enc(sim.run(max_time=30.0)))   # TIME_LIMIT at t = 30
        add("run", max_time=50.0, ret=enc(sim.run(max_time=50.0)))   # already stopped: same reason
        sim.stopped_because = None
        add("clear_stop")
        add("run", max_time=45.0, ret=enc(sim.run(max_time=45.0)))
        add("run", max_time=None, ret=enc(sim.run()))
    runs.append(sim_run("demo_manual", DEMO, ph, dt, 1.225, manual))

    def high_altitude(sim, add):
        add("run", max_time=None, ret=enc(sim.run()))
    runs.append(sim_run("demo_thin_air_dt2", DEMO, ph, 2.0, 0.9, high_altitude))

    unreachable = [{"name": "ok", "duration_s": 5.0, "thrust_n": 3.0}, {"name": "too_much", "duration_s": 5.0,
                                                                         "thrust_n": 100.0}]
    runs.append(sim_run("thrust_unreachable", DEMO, unreachable, 1.0, 1.225, high_altitude))

    long_mission = [{"name": "hover", "duration_s": 100000.0, "thrust_n": 3.0}]
    runs.append(sim_run("pack_empty", small_pack(DEMO, 0.05), long_mission, 10.0, 1.225, high_altitude))

    odd = [{"duration": 3.0, "thrust": 2.5}, {"name": "b", "duration_s": 2.0}, {"name": "zero", "duration_s": 0.0,
                                                                                "thrust_n": 9.0},
           {"name": "c", "duration": 3.0, "thrust_n": 3.5}]

    def demand_probe(sim, add):
        for tt in (0.0, 2.999, 3.0, 4.5, 5.0, 7.9, 8.0, 100.0, -1.0):
            d = sim.demand(tt)
            add("demand", t=tt, ret=enc(list(d)))
        add("run", max_time=None, ret=enc(sim.run()))
    runs.append(sim_run("odd_phases", DEMO, odd, 1.0, 1.225, demand_probe))

    runs.append(sim_run("empty_mission", DEMO, [], 1.0, 1.225, high_altitude))
    return runs


# ------------------------------------------------------------------ free functions
def free_functions():
    out = {}
    out["air_density"] = [{"args": a, "ok": enc(air_density(*a))} for a in [
        [0.0, 15.0], [0.0, 35.0], [0.0, -20.0], [500.0, 15.0], [1000.0, 25.0], [2000.0, 15.0], [3000.0, 0.0],
        [5000.0, -10.0], [8848.0, -40.0], [11000.0, -56.5], [20000.0, -56.5], [-300.0, 15.0], [0.0, 0.0],
        [1500.5, 21.3]]]
    out["air_density_defaults"] = enc([air_density(), air_density(1000.0), air_density(0.0, 30.0)])
    sk = [[1.2, 0.0, 1.225, 0.03, 4], [1.2, 10.0, 1.225, 0.03, 4], [1.2, 10.0, 1.225, 0.03, 6],
          [2.0, 15.0, 1.1, 0.05, 8], [0.0, 5.0, 1.225, 0.03, 4], [1.2, 0.0, 1.225, 0.03, 1],
          [3.0, 25.0, 0.9, 0.1, 4, 1.62], [1.2, -5.0, 1.225, 0.03, 4], [0.8, 3.3, 1.225, 0.0, 4],
          [5.0, 40.0, 1.225, 0.5, 8], [1.0, 0.001, 1.225, 0.03, 4], [1.2, 10.0, 0.0, 0.03, 4],
          [1.2, 10.0, 1.225, 0.03]]
    out["station_keeping"] = [{"args": a, "ok": enc(station_keeping(*a))} for a in sk]
    out["gust"] = [{"args": a, "ok": enc(gust(*a))} for a in [
        [0.0, 8.0, 0.4], [3.0, 8.0, 0.4], [7.3, 8.0, 1.0], [1.3, 12.0, 1.0], [10.0, 0.0, 1.0], [5.0, -3.0, 0.5],
        [2.9, 5.0, 3.0], [100.5, 6.0, 0.0], [1000.0, 10.0, 0.7], [-4.0, 8.0, 0.4], [0.65, 8.0, 1.0],
        [4.0, 20.0, 2.0], [1.0, 8.0, 5.0], [0.9, 8.0, 5.0], [12.34, 3.5, 0.25]]]
    af = PLANE["airframe"]
    af_q = dict(QUAD["airframe"])
    af_q["cd0"] = af_q["cd0"] + af_q["cd0_lift_system"]
    af_odd = dict(af, oswald_e=0.6, cd0=0.05, cl_max=1.4, alpha_l0_deg=-3.5, span_m=2.0, wing_area_m2=0.5)
    cases = [(1.0, 12.0, 1.225, af), (1.5, 13.0, 1.225, af, 0.0), (1.5, 9.0, 1.225, af, 1.5),
             (1.5, 30.0, 1.0, af, -3.0), (1.5, 5.0, 1.225, af), (2.0, 13.0, 1.225, af, 20.0),
             (2.0, 10.0, 0.9, af_q, -10.0), (0.5, 8.0, 1.225, af_odd), (3.0, 20.0, 0.7, af_odd, 2.0),
             (1.0, 1.0, 1.225, af), (1.2, 10.0, 1.225, af_q), (1.0, 12.0, 1.225, af, 2.0),
             (1.0, 0.5, 1.225, af), (1.0, 12.0, 1.225, af, 6.0), (1.0, 12.0, 1.225, af, -6.0),
             (0.0, 12.0, 1.225, af)]
    out["cruise"] = [{"args": [c[0], c[1], c[2], c[3]] + list(c[4:]), "ok": enc(cruise(*c))} for c in cases]
    return out


# ------------------------------------------------------------------ the vehicle summaries
def vehicle_summaries():
    """The 'vehicle' block of aether/studio/server.py Engine.state(), rebuilt from the same
    expressions (the server class itself starts a thread, so it is not instantiated here)."""
    out = {}
    f6 = LiveFlight(DEMO, n_rotors=6)
    s = DEMO
    out["multirotor_6"] = enc({
        "rotors": f6.n, "pack": f"{s['pack']['n_series']}S{s['pack']['n_parallel']}P {s['cell']['chemistry']} "
                                f"{s['cell']['capacity_ah']} Ah cells", "pack_mass_kg": f6.pack.mass_kg(),
        "propeller": s["propeller"]["name"], "motor": s["motor"]["name"],
        "tip_speed_max": s["propeller"].get("tip_speed_max"), "energy_wh": f6.pack.energy_wh()})
    f = LiveCruise(PLANE)
    s = PLANE
    out["fixed_wing"] = enc({
        "title": s["_meta"]["title"], "pack": f"{s['pack']['n_series']}S{s['pack']['n_parallel']}P "
                                              f"{s['cell']['chemistry']} {s['cell']['capacity_ah']} Ah cells",
        "pack_mass_kg": f.pack.mass_kg(), "propeller": s["propeller_table"]["name"],
        "motor": s["motor"]["name"], "airframe": s["airframe"], "j_max": f.prop.j_max,
        "tip_speed_max": f.prop.tip_speed_max, "energy_wh": f.full_wh})
    f = LiveVTOL(QUAD)
    s = QUAD
    out["vtol"] = enc({
        "title": s["_meta"]["title"], "pack": f"{s['pack']['n_series']}S{s['pack']['n_parallel']}P "
                                              f"{s['cell']['chemistry']} {s['cell']['capacity_ah']} Ah cells",
        "lift_prop": s["propeller"]["name"], "cruise_prop": s["propeller_table"]["name"],
        "airframe": s["airframe"], "pack_mass_kg": f.pack.mass_kg()})
    # the spec with integer cell capacity: Python prints "3", not "3.0"
    s2 = copy.deepcopy(DEMO)
    s2["cell"]["capacity_ah"] = 3
    out["pack_text_int_capacity"] = f"{s2['pack']['n_series']}S{s2['pack']['n_parallel']}P " \
                                    f"{s2['cell']['chemistry']} {s2['cell']['capacity_ah']} Ah cells"
    out["spec_int_capacity"] = s2
    return out


def controls_defaults():
    return enc({"flight": flight.DEFAULT_CONTROLS, "fixedwing": fixedwing.DEFAULT_CONTROLS,
                "vtol": vtol.DEFAULT_CONTROLS})


def main():
    out = {
        "_note": "written by tests/golden/dump_sim.py from the Python reference, do not edit by hand",
        "controls_defaults": controls_defaults(),
        "free": free_functions(),
        "vehicle": vehicle_summaries(),
        "simulator": simulator_runs(),
        "flight": [r.result() for r in multirotor_runs()],
        "cruise": [r.result() for r in plane_runs()],
        "vtol": [r.result() for r in vtol_runs()],
    }
    OUT.write_text(json.dumps(out, separators=(",", ":"), allow_nan=False), encoding="utf-8")
    n_ops = sum(len(r["ops"]) for k in ("flight", "cruise", "vtol", "simulator") for r in out[k])
    print(f"wrote {OUT} ({OUT.stat().st_size / 1e6:.1f} MB, {n_ops} ops)")


if __name__ == "__main__":
    main()

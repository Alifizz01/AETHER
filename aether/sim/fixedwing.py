"""Live cruise of an electric fixed-wing aircraft, for the studio and scripts.

Same contract as LiveFlight (reset, set_controls, step, status, last, history).
The pilot chooses an AIRSPEED; the wing decides how much thrust that costs; the chain
finds the duty. Duty is still an answer, not an input.

    dynamic pressure   q   = 0.5 * rho * V^2
    lift = weight      CL  = W*cos(gamma) / (q * S)          gamma = climb angle
    drag polar         CD  = cd0 + CL^2 / (pi * e * AR)       parasite + induced
                       D   = q * S * CD
    thrust needed      T   = D + W*sin(gamma)
    angle of attack    alpha = CL / a + alpha_L0,   a = 2*pi / (1 + 2 / (e * AR))  per rad
    stall              CL > cl_max

Induced drag falls as 1/V^2, parasite drag rises as V^2. Their sum has a minimum, and
that is why an aeroplane has a best speed: sweep_power() draws that curve.

# simplification: steady, wings level, no wind gradient. Thrust line along the flight path.
# simplification: lift-curve slope from the finite-wing formula with a thin-airfoil 2*pi.
#   alpha only drives the drawing and the warning, never the power.
# simplification: cd0, oswald_e and cl_max are the calibration knobs (glide test or polar).
"""
import math

from aether.model import cell, inverter, motor, pack, powertrain
from aether.model.powertrain import NotConverged, ThrustUnreachable
from aether.model.propeller_table import PropellerTable
from aether.sim.flight import G, air_density

DEFAULT_CONTROLS = {
    "airspeed_ms": 13.0,      # what the pilot holds
    "climb_ms": 0.0,          # vertical speed, + up
    "payload_kg": 0.0,
    "headwind_ms": 0.0,       # changes ground speed and range, not the airspeed physics
    "altitude_m": 0.0,
    "temp_c": 15.0,
    "cd0": 0.035,             # overwritten from the mission's airframe block
    "oswald_e": 0.8,
    "speed": 1.0,
}


def cruise(mass_kg, v, rho, af, climb_ms=0.0):
    """Forces on the airframe at airspeed v. af: airframe dict (see fixedwing_demo.json)."""
    s = af["wing_area_m2"]
    ar = af["span_m"] ** 2 / s
    w = mass_kg * G
    gamma = math.asin(max(-0.5, min(0.5, climb_ms / v)))
    q = 0.5 * rho * v * v
    cl = w * math.cos(gamma) / (q * s)
    cd_i = cl * cl / (math.pi * af["oswald_e"] * ar)
    cd = af["cd0"] + cd_i
    a = 2 * math.pi / (1 + 2 / (af["oswald_e"] * ar))
    return {"q_pa": q, "cl": cl, "cd": cd, "l_over_d": cl / cd, "weight_n": w,
            "lift_n": w * math.cos(gamma), "drag_n": q * s * cd, "drag_parasite_n": q * s * af["cd0"],
            "drag_induced_n": q * s * cd_i, "thrust_needed_n": q * s * cd + w * math.sin(gamma),
            "gamma_deg": math.degrees(gamma), "alpha_deg": math.degrees(cl / a) + af["alpha_l0_deg"],
            "stall": cl > af["cl_max"], "aspect_ratio": ar,
            "v_stall_ms": math.sqrt(2 * w / (rho * s * af["cl_max"]))}


class LiveCruise:
    kind = "fixed_wing"

    def __init__(self, spec, history=600):
        self.spec = spec
        self.history_len = history
        self.controls = dict(DEFAULT_CONTROLS)
        self.controls["cd0"] = spec["airframe"]["cd0"]
        self.controls["oswald_e"] = spec["airframe"]["oswald_e"]
        self.reset()

    def _build(self):
        s = self.spec
        cfg = dict(s["pack"])
        cfg.pop("name", None)
        self.pack = pack.Pack(cell=cell.Cell_simple(**s["cell"]), **cfg)
        self.prop = PropellerTable(**s["propeller_table"])
        self.pt = powertrain.Powertrain(self.pack, inverter.Inverter(**s["inverter"]),
                                        motor.Motor(**s["motor"]), self.prop)
        self.full_wh = self.pack.energy_wh()

    def reset(self):
        self._build()
        self.t = 0.0
        self.distance_m = 0.0
        self.status = "CRUISING"
        self.reason = ""
        self.last = None
        self.history = []

    def set_controls(self, **kw):
        for k, v in kw.items():
            if k in DEFAULT_CONTROLS:
                self.controls[k] = float(v)

    def airframe(self):
        af = dict(self.spec["airframe"])
        af["cd0"], af["oswald_e"] = self.controls["cd0"], self.controls["oswald_e"]
        return af

    def total_mass(self):
        return self.spec["airframe"]["dry_mass_kg"] + self.controls["payload_kg"] + self.pack.mass_kg()

    def solve_at(self, v, rho, climb_ms=0.0):
        """Aero + chain at airspeed v. Returns (aero, point, None) or (aero, None, reason)."""
        aero = cruise(self.total_mass(), v, rho, self.airframe(), climb_ms)
        if aero["stall"]:
            return aero, None, (f"stall: CL {aero['cl']:.2f} above cl_max at {v:.1f} m/s "
                                f"(stall speed {aero['v_stall_ms']:.1f} m/s)")
        self.prop.v_air = v
        try:
            duty = self.pt.duty_for_thrust(aero["thrust_needed_n"], rho)
        except (ThrustUnreachable, NotConverged):
            ceiling = self.pt.solve_loaded(1.0, rho)["thrust"]
            return aero, None, (f"thrust unreachable: {aero['thrust_needed_n']:.2f} N needed, "
                                f"{ceiling:.2f} N at full throttle at {v:.1f} m/s")
        p = self.pt.solve_loaded(duty, rho)
        p["duty"] = duty
        return aero, p, None

    def sweep_power(self, n=20):
        """Pack power vs airspeed, 1.05x to 2.5x stall: the aeroplane's best-speed chart."""
        c = self.controls
        rho = air_density(c["altitude_m"], c["temp_c"])
        v_stall = cruise(self.total_mass(), 10.0, rho, self.airframe())["v_stall_ms"]
        keep = self.prop.v_air
        out = []
        for i in range(n):
            v = v_stall * (1.05 + 1.45 * i / (n - 1))
            aero, p, _ = self.solve_at(v, rho, c["climb_ms"])
            out.append({"v": v, "p_pack_in": p["p_pack_in"] if p else None, "p_drag": aero["drag_n"] * v})
        self.prop.v_air = keep
        return {"v_stall_ms": v_stall, "points": out}

    def step(self, dt):
        if self.status == "LANDED":
            return self.last
        c = self.controls
        rho = air_density(c["altitude_m"], c["temp_c"])
        v = max(1.0, c["airspeed_ms"])
        aero, p, why = self.solve_at(v, rho, c["climb_ms"])
        if not p:
            self.status, self.reason = "CANNOT HOLD", why
            self.last = {**(self.last or {}), **aero, "t": self.t, "airspeed_ms": v, "warnings": [why]}
            self.t += dt
            return self.last
        self.status, self.reason = "CRUISING", ""
        gs = v * math.cos(math.radians(aero["gamma_deg"])) - c["headwind_ms"]
        i_pack, soc = p["i_dc"], self.pack.soc()
        wh_left = self.full_wh * soc        # simplification: energy left ~ SOC, ignores the OCV curve shape
        rec = {
            "t": self.t, "rho": rho, "airspeed_ms": v, "ground_speed_ms": gs, **aero,
            "duty": p["duty"], "rpm": p["rpm"], "thrust_n": p["thrust"], "advance_ratio": p["advance_ratio"],
            "j_in_data": p["j_in_data"], "eta_prop": p["eta_prop"], "tip_speed": p["tip_speed"],
            "u_dc": p["u_dc"], "i_pack": i_pack, "i_phase": p["i_ac"], "soc": soc,
            "cell_temp_c": self.pack.temperature(i_pack, c["temp_c"]),
            "p_pack_in": p["p_pack_in"], "p_pack_loss": p["p_pack_loss"], "p_esc_loss": p["p_inverter_loss"],
            "p_motor_loss": p["p_motor_loss"], "p_shaft": p["p_mech"], "p_useful": aero["thrust_needed_n"] * v,
            "eta_total": p["eta_total"], "eta_overall": aero["thrust_needed_n"] * v / p["p_pack_in"],
            # simplification: at the present consumption, same caveat as the multirotor endurance
            "endurance_left_s": wh_left / p["p_pack_in"] * 3600.0,
            "range_left_km": wh_left / p["p_pack_in"] * gs * 3.6 if gs > 0 else None,
            "distance_km": self.distance_m / 1000.0, "mass_kg": self.total_mass(),
            "warnings": [w for w, on in [
                ("near stall (below 1.2x stall speed)", v < 1.2 * aero["v_stall_ms"]),
                ("propeller outside measured J range", not p["j_in_data"]),
                ("motor over-current", p["motor_over_current"]), ("ESC over-current", p["inverter_over_current"]),
                ("pack over-current", self.pack.over_current(i_pack)), ("propeller tip speed", p["over_tip_speed"]),
                ("flying backwards over the ground", gs <= 0)] if on],
        }
        self.pack.discharge(i_pack, dt)
        self.distance_m += max(0.0, gs) * dt
        self.t += dt
        self.last = rec
        self.history.append({k: rec[k] for k in ("t", "soc", "u_dc", "i_pack", "airspeed_ms", "duty", "alpha_deg", "p_pack_in")})
        if len(self.history) > self.history_len:
            self.history = self.history[-self.history_len:]
        if self.pack.is_empty():
            self.status, self.reason = "LANDED", "Pack empty"
        return rec


if __name__ == "__main__":
    import json
    import time
    from pathlib import Path
    f = LiveCruise(json.loads((Path(__file__).parent.parent / "missions" / "fixedwing_demo.json").read_text()))
    t0 = time.perf_counter()
    for v in (9, 11, 13, 16, 20, 25):
        f.set_controls(airspeed_ms=v)
        r = f.step(1.0)
        if f.status != "CRUISING":
            print(v, f.reason)
            continue
        print(f"{v:4.0f} m/s  CL {r['cl']:.2f}  L/D {r['l_over_d']:4.1f}  alpha {r['alpha_deg']:4.1f} deg  "
              f"T {r['thrust_n']:.2f} N  {r['rpm']:5.0f} rpm  J {r['advance_ratio']:.2f}  eta_p {r['eta_prop']:.2f}  "
              f"P {r['p_pack_in']:5.1f} W  {r['i_pack']:4.1f} A  {r['warnings']}")
    print(f"{time.perf_counter() - t0:.2f} s for 6 steps")

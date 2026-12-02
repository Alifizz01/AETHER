"""A quadplane flying a whole mission: four lift rotors and one cruise motor on ONE pack.

    GROUND -> CLIMB -> TRANSITION -> CRUISE -> BACK-TRANSITION -> DESCENT -> LANDED

    hover phases     the four lift rotors carry the weight (the multirotor chain, RotorShare)
    cruise           the wing carries the weight, the cruise prop beats drag (the fixed-wing chain)
    transition       both at once. The wing flies at a set lift coefficient CL_t, so its lift
                     grows with speed:  L = q * S * CL_t,  rotors carry  W - L.
                     The controller holds an acceleration a, so the cruise prop must give
                     T = D + m * a.  It ends when the wing alone can carry W at a safe speed.
    back-transition  cruise motor off. The controller holds a deceleration; drag gives part of the
                     braking force, the lift rotors tilt with the airframe and give the rest:
                     F_b = m * a_dec - D,  rotor thrust = sqrt((W - L)^2 + F_b^2).
                     (ArduPilot's quadplane code also flies its transitions to rate targets.)

Both chains draw from the same pack at the same instant during transition, so each one sees the
other's current (RotorShare.i_other) and the bus sags by the total. Solved by a short fixed point.

The point of the model: hover is power-hungry, cruise is cheap. Energy is booked per phase, so the
mission report shows where the battery actually went.

# simplification: climb and descent are flown at hover thrust (T = W). The extra climb power, W*vz
#   in the ideal case, is not in the chain because the static propeller has no axial-inflow data.
#   It is reported separately as p_climb_ideal so its size is visible.
# simplification: lift rotors in edgewise flow during transition are treated as in hover; their
#   drag in cruise is the cd0_lift_system knob (booms plus stopped props).
# simplification: transition and cruise at constant altitude, no wind gradient, no pitch dynamics.
"""
import math

from aether.model import cell, inverter, motor, pack, powertrain, propeller
from aether.model.powertrain import NotConverged, ThrustUnreachable
from aether.model.propeller_table import PropellerTable
from aether.model.shared_pack import RotorShare
from aether.sim.fixedwing import cruise
from aether.sim.flight import G, air_density

PHASES = ["GROUND", "CLIMB", "TRANSITION", "CRUISE", "BACK-TRANSITION", "DESCENT", "LANDED"]

DEFAULT_CONTROLS = {
    "altitude_m": 40.0,         # cruise altitude above the pad
    "cruise_speed_ms": 15.0,
    "cruise_km": 2.0,
    "climb_ms": 2.0,
    "descent_ms": 1.5,
    "transition_cl": 0.7,       # knob: wing lift coefficient held while speeding up
    "transition_accel_ms2": 1.5,  # knob: forward acceleration the controller holds
    "back_decel_ms2": 1.5,      # knob: deceleration held in the back-transition
    "payload_kg": 0.0,
    "headwind_ms": 0.0,
    "temp_c": 15.0,
    "speed": 1.0,
}


class LiveVTOL:
    kind = "vtol"

    def __init__(self, spec, history=900):
        self.spec = spec
        self.history_len = history
        self.controls = dict(DEFAULT_CONTROLS)
        self.reset()

    def _build(self):
        s = self.spec
        cfg = dict(s["pack"])
        cfg.pop("name", None)
        self.pack = pack.Pack(cell=cell.Cell_simple(**s["cell"]), **cfg)
        self.lift_bus = RotorShare(self.pack, 4)
        self.cruise_bus = RotorShare(self.pack, 1)
        self.lift = powertrain.Powertrain(self.lift_bus, inverter.Inverter(**s["inverter"]), motor.Motor(**s["motor"]),
                                          propeller.Propeller(**s["propeller"]))
        self.prop = PropellerTable(**s["propeller_table"])
        self.fwd = powertrain.Powertrain(self.cruise_bus, inverter.Inverter(**s["inverter"]), motor.Motor(**s["motor"]),
                                         self.prop)

    def reset(self):
        self._build()
        self.t = 0.0
        self.phase = "GROUND"
        self.status, self.reason = "GROUND", ""
        self.alt = 0.0
        self.v = 0.0
        self.x = 0.0              # ground distance flown in cruise, m
        self.energy = {p: 0.0 for p in PHASES[1:6]}
        self.seconds = {p: 0.0 for p in PHASES[1:6]}
        self.last = None
        self.history = []

    def launch(self):
        if self.phase in ("GROUND", "LANDED"):
            if self.phase == "LANDED":
                self.reset()
            self.phase = self.status = "CLIMB"

    def set_controls(self, **kw):
        for k, v in kw.items():
            if k in DEFAULT_CONTROLS:
                self.controls[k] = float(v)

    def mass(self):
        return self.spec["airframe"]["dry_mass_kg"] + self.controls["payload_kg"] + self.pack.mass_kg()

    def airframe(self):
        af = dict(self.spec["airframe"])
        af["cd0"] = af["cd0"] + af["cd0_lift_system"]
        return af

    # ------------------------------------------------------------- the two chains, one bus
    def _solve(self, rotor_thrust_total, fwd_thrust, rho):
        """Lift rotors at a total thrust, cruise prop at a thrust, same pack. Fixed point on currents."""
        i_lift, i_fwd, lp, fp = 0.0, 0.0, None, None
        for _ in range(6):
            self.lift_bus.i_other, self.cruise_bus.i_other = i_fwd, 4 * i_lift
            lp = None
            if rotor_thrust_total > 1e-6:
                d = self.lift.duty_for_thrust(rotor_thrust_total / 4, rho)
                lp = self.lift.solve_loaded(d, rho)
                lp["duty"] = d
            fp = None
            if fwd_thrust > 1e-6:
                d = self.fwd.duty_for_thrust(fwd_thrust, rho)
                fp = self.fwd.solve_loaded(d, rho)
                fp["duty"] = d
            new_l, new_f = (lp["i_dc"] if lp else 0.0), (fp["i_dc"] if fp else 0.0)
            if abs(new_l - i_lift) < 1e-3 and abs(new_f - i_fwd) < 1e-3:
                break
            i_lift, i_fwd = new_l, new_f
        self.lift_bus.i_other = self.cruise_bus.i_other = 0.0
        return lp, fp

    # ------------------------------------------------------------------------- stepping
    def step(self, dt):
        """Advance by up to dt. Transitions are sub-stepped (their speed changes fast), and a call
        returns after one transition sub-step so a live view can follow the manoeuvre."""
        if self.phase in ("GROUND", "LANDED"):
            return self.last
        left = dt
        while left > 1e-9 and self.phase not in ("GROUND", "LANDED"):
            in_transition = "TRANSITION" in self.phase
            h = min(left, 0.25 if in_transition else 5.0)
            try:
                h = self._substep(h)
            except (ThrustUnreachable, NotConverged) as e:
                self.status, self.reason = "FAILED", f"{self.phase}: {e}"
                self.phase = "LANDED"
                break
            left -= h
            if in_transition:
                break
        return self.last

    def _substep(self, dt):
        c, af = self.controls, self.airframe()
        rho = air_density(self.alt, c["temp_c"])
        m = self.mass()
        w = m * G
        ph = self.phase
        a = 0.0
        wing_lift, alpha, drag = 0.0, None, 0.0
        if ph in ("CLIMB", "DESCENT"):
            vz = c["climb_ms"] if ph == "CLIMB" else -c["descent_ms"]
            target = c["altitude_m"] if ph == "CLIMB" else 0.0
            dt = min(dt, abs(target - self.alt) / abs(vz)) if vz else dt
            lp, fp = self._solve(w, 0.0, rho)
            self.alt += vz * dt
            if abs(self.alt - target) < 1e-6:
                self.alt = target
                self.phase = "TRANSITION" if ph == "CLIMB" else "LANDED"
        elif ph == "CRUISE":
            v = c["cruise_speed_ms"]
            aero = cruise(m, v, rho, af)
            gs = v - c["headwind_ms"]
            if gs <= 0:
                raise ThrustUnreachable("headwind at or above cruise speed: no progress over the ground")
            dt = min(dt, max(0.0, c["cruise_km"] * 1000 - self.x) / gs)
            self.prop.v_air = v
            lp, fp = self._solve(0.0, aero["thrust_needed_n"], rho)
            self.v, self.x = v, self.x + gs * dt
            wing_lift, alpha, drag = aero["lift_n"], aero["alpha_deg"], aero["drag_n"]
            if self.x >= c["cruise_km"] * 1000 - 1e-6:
                self.phase = "BACK-TRANSITION"
        else:                                                   # the two transitions
            v = max(self.v, 0.1)
            q = 0.5 * rho * v * v
            ar = af["span_m"] ** 2 / af["wing_area_m2"]
            cl = min(c["transition_cl"], w / (q * af["wing_area_m2"]))
            wing_lift = q * af["wing_area_m2"] * cl
            drag = q * af["wing_area_m2"] * (af["cd0"] + cl * cl / (math.pi * af["oswald_e"] * ar))
            alpha = math.degrees(cl / (2 * math.pi / (1 + 2 / (af["oswald_e"] * ar)))) + af["alpha_l0_deg"]
            self.prop.v_air = v
            if ph == "TRANSITION":
                a = c["transition_accel_ms2"]
                lp, fp = self._solve(max(0.0, w - wing_lift), drag + m * a, rho)
            else:
                a = -c["back_decel_ms2"]
                brake = max(0.0, m * -a - drag)          # what drag does not already give
                if brake == 0.0:
                    a = -drag / m                         # drag alone slows it faster than asked
                lp, fp = self._solve(math.hypot(max(0.0, w - wing_lift), brake), 0.0, rho)
            self.v = max(0.0, v + a * dt)
            v_end = max(math.sqrt(2 * w / (rho * af["wing_area_m2"] * c["transition_cl"])),
                        1.2 * cruise(m, 10.0, rho, af)["v_stall_ms"])
            if ph == "TRANSITION" and self.v >= min(v_end, c["cruise_speed_ms"]) and wing_lift >= w - 1e-6:
                self.phase = "CRUISE"
            if ph == "TRANSITION" and self.v >= c["cruise_speed_ms"] and wing_lift < w - 1e-6:
                raise ThrustUnreachable("cruise speed too low for the wing to carry the weight at transition_cl")
            if ph == "BACK-TRANSITION" and self.v < 0.5:
                self.v, self.phase = 0.0, "DESCENT"

        i_lift = 4 * lp["i_dc"] if lp else 0.0
        i_fwd = fp["i_dc"] if fp else 0.0
        i_pack = i_lift + i_fwd
        p_lift = 4 * lp["p_pack_in"] if lp else 0.0
        p_fwd = fp["p_pack_in"] if fp else 0.0
        u = (lp or fp)["u_dc"] if (lp or fp) else self.pack.terminal_voltage(0.0)
        self.energy[ph] += (p_lift + p_fwd) * dt / 3600.0
        self.seconds[ph] += dt
        self.pack.discharge(i_pack, dt)
        self.t += dt
        self.status = self.phase if self.phase != "LANDED" else "LANDED"
        rec = {
            "t": self.t, "phase": ph, "altitude_m": self.alt, "airspeed_ms": self.v, "accel_ms2": a,
            "cruise_done_km": self.x / 1000.0, "rho": rho, "mass_kg": m, "weight_n": w,
            "wing_lift_n": wing_lift, "rotor_lift_n": max(0.0, w - wing_lift) if ph != "CRUISE" else 0.0,
            "rotor_thrust_n": 4 * lp["thrust"] if lp else 0.0,
            "drag_n": drag, "alpha_deg": alpha,
            "duty_lift": lp["duty"] if lp else 0.0, "rpm_lift": lp["rpm"] if lp else 0.0,
            "duty_fwd": fp["duty"] if fp else 0.0, "rpm_fwd": fp["rpm"] if fp else 0.0,
            "thrust_fwd_n": fp["thrust"] if fp else 0.0,
            "i_lift": i_lift, "i_fwd": i_fwd, "i_pack": i_pack, "u_dc": u, "soc": self.pack.soc(),
            "p_lift": p_lift, "p_fwd": p_fwd, "p_pack_in": p_lift + p_fwd,
            "p_climb_ideal": w * c["climb_ms"] if ph == "CLIMB" else 0.0,
            "energy_wh": dict(self.energy), "seconds": dict(self.seconds),
            "warnings": [x for x, on in [
                ("pack over-current", self.pack.over_current(i_pack)),
                ("lift motor over-current", bool(lp and lp["motor_over_current"])),
                ("cruise motor over-current", bool(fp and fp["motor_over_current"])),
                ("cruise prop outside measured J range", bool(fp and not fp.get("j_in_data", True)))] if on],
        }
        self.last = rec
        self.history.append({k: rec[k] for k in ("t", "soc", "u_dc", "i_pack", "p_lift", "p_fwd", "altitude_m", "airspeed_ms")})
        if len(self.history) > self.history_len:
            self.history = self.history[-self.history_len:]
        if self.pack.is_empty() and self.phase != "LANDED":
            self.status, self.reason, self.phase = "FAILED", f"pack empty during {ph}", "LANDED"
        return dt


if __name__ == "__main__":
    import json
    import time
    from pathlib import Path
    f = LiveVTOL(json.loads((Path(__file__).parent.parent / "missions" / "vtol_demo.json").read_text()))
    f.launch()
    t0, seen = time.perf_counter(), None
    while f.phase != "LANDED":
        r = f.step(1.0)
        if r["phase"] != seen:
            seen = r["phase"]
            print(f"t {r['t']:6.1f} s  {seen:16s} alt {r['altitude_m']:5.1f} m  v {r['airspeed_ms']:5.1f} m/s  "
                  f"wing {r['wing_lift_n']:5.1f} N  rotors {r['rotor_lift_n']:5.1f} N  P {r['p_pack_in']:6.1f} W  I {r['i_pack']:5.1f} A")
    print(f.status, f.reason)
    tot = sum(f.energy.values())
    for p, e in f.energy.items():
        print(f"  {p:16s} {f.seconds[p]:6.1f} s  {e:6.2f} Wh  {100 * e / tot:5.1f} %")
    print(f"  total {tot:.2f} Wh, SOC left {f.pack.soc() * 100:.1f} %, {time.perf_counter() - t0:.1f} s wall")

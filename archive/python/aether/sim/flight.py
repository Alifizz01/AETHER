"""Live flight of a multirotor holding position in wind, for the studio and for scripts.

Physics added on top of the AETHER chain, kept deliberately small:

  air density   rho = p / (R * T),  p from the ISA troposphere formula at the given altitude,
                T the given ambient temperature (not the ISA lapse), R = 287.05 J/(kg K)

  station keeping in wind (steady, no climb):
                drag  D = 0.5 * rho * CdA * v_wind^2          horizontal, with the wind
                weight W = m * g                              vertical
                the airframe tilts into the wind until the thrust vector cancels both:
                total thrust T = sqrt(W^2 + D^2),  tilt theta = atan(D / W)
                per rotor  T / n_rotors

# simplification: no translational lift. Real rotors in a crosswind gain some efficiency, so
#   the thrust and power here are conservative (slightly too high) in wind.
# simplification: CdA does not change with tilt. Calibration knob: cda_m2, measure it or fit it
#   from a logged tilt angle (theta = atan(D / W) gives CdA directly).
# simplification: all rotors share thrust equally (see RotorShare).

The gust profile is a fixed sum of sines, so a run is reproducible: same settings, same flight.
"""
import math

from aether.model import cell, inverter, motor, pack, powertrain, propeller
from aether.model.powertrain import ThrustUnreachable
from aether.model.shared_pack import RotorShare

G = 9.81
R_AIR = 287.05


def air_density(altitude_m=0.0, temp_c=15.0):
    p = 101325.0 * (1.0 - 2.25577e-5 * altitude_m) ** 5.25588
    return p / (R_AIR * (temp_c + 273.15))


def station_keeping(mass_kg, wind_ms, rho, cda_m2, n_rotors=4, g=G):
    weight = mass_kg * g
    drag = 0.5 * rho * cda_m2 * wind_ms ** 2
    total = math.hypot(weight, drag)
    return {"weight_n": weight, "drag_n": drag, "total_thrust_n": total,
            "thrust_per_rotor_n": total / n_rotors, "tilt_deg": math.degrees(math.atan2(drag, weight))}


def gust(t, mean_ms, intensity):
    """Wind speed at time t: the mean, modulated by up to +-intensity (0..1) of itself."""
    if mean_ms <= 0:
        return 0.0
    w = (0.5 * math.sin(2 * math.pi * t / 7.3) + 0.3 * math.sin(2 * math.pi * t / 2.9 + 1.0)
         + 0.2 * math.sin(2 * math.pi * t / 1.3 + 2.0))
    return max(0.0, mean_ms * (1.0 + intensity * w))


DEFAULT_CONTROLS = {
    "dry_mass_kg": 0.55,      # airframe, motors, ESCs, electronics: everything except pack and payload
    "payload_kg": 0.0,
    "wind_ms": 0.0,
    "wind_from": "left",      # which side the wind comes from (side view)
    "gust": 0.0,              # 0..1
    "altitude_m": 0.0,
    "temp_c": 15.0,
    "cda_m2": 0.03,           # calibration knob: drag area of the airframe (Cd times frontal area)
    "speed": 1.0,             # simulated seconds per wall-clock second
}


class LiveFlight:
    """Steps a multirotor through time under the current controls. Every number comes from
    the AETHER chain: this class only decides what thrust is needed and keeps the clock."""

    def __init__(self, spec, n_rotors=4, history=600):
        self.spec = spec
        self.n = n_rotors
        self.history_len = history
        self.controls = dict(DEFAULT_CONTROLS)
        self.reset()

    def _build(self):
        s = self.spec
        cfg = dict(s["pack"])
        cfg.pop("name", None)
        self.pack = pack.Pack(cell=cell.Cell_simple(**s["cell"]), **cfg)
        self.pt = powertrain.Powertrain(RotorShare(self.pack, self.n), inverter.Inverter(**s["inverter"]),
                                        motor.Motor(**s["motor"]), propeller.Propeller(**s["propeller"]))

    def reset(self):
        self._build()
        self.t = 0.0
        self.status = "FLYING"
        self.reason = ""
        self.last = None
        self.history = []

    def set_controls(self, **kw):
        for k, v in kw.items():
            if k in DEFAULT_CONTROLS:
                self.controls[k] = v if isinstance(DEFAULT_CONTROLS[k], str) else float(v)

    def total_mass(self):
        c = self.controls
        return c["dry_mass_kg"] + c["payload_kg"] + self.pack.mass_kg()

    def step(self, dt):
        if self.status != "FLYING":
            return self.last
        c = self.controls
        rho = air_density(c["altitude_m"], c["temp_c"])
        wind = gust(self.t, c["wind_ms"], c["gust"])
        sk = station_keeping(self.total_mass(), wind, rho, c["cda_m2"], self.n)
        ceiling = self.pt.solve_loaded(1.0, rho)["thrust"]
        try:
            duty = self.pt.duty_for_thrust(sk["thrust_per_rotor_n"], rho)
        except ThrustUnreachable:
            self.status, self.reason = "LANDED", (f"Thrust unreachable: {sk['thrust_per_rotor_n']:.2f} N needed per rotor, "
                                                  f"{ceiling:.2f} N available at full throttle")
            return self.last
        p = self.pt.solve_loaded(duty, rho)
        n = self.n
        i_pack = n * p["i_dc"]
        soc = self.pack.soc()
        rec = {
            "t": self.t, "rho": rho, "wind_ms": wind, **sk,
            "duty": duty, "rpm": p["rpm"], "thrust_per_rotor_actual_n": p["thrust"], "ceiling_per_rotor_n": ceiling,
            "headroom": ceiling / sk["thrust_per_rotor_n"] if sk["thrust_per_rotor_n"] > 0 else float("inf"),
            "u_dc": p["u_dc"], "i_pack": i_pack, "i_phase": p["i_ac"], "soc": soc,
            "cell_temp_c": self.pack.temperature(i_pack, c["temp_c"]),
            "p_pack_in": n * p["p_pack_in"], "p_pack_loss": n * p["p_pack_loss"],
            "p_esc_loss": n * p["p_inverter_loss"], "p_motor_loss": n * p["p_motor_loss"], "p_shaft": n * p["p_mech"],
            "eta_total": p["eta_total"], "tip_speed": p["tip_speed"], "figure_of_merit": p["figure_of_merit"],
            # simplification: endurance at the present current; sag growth near empty makes it optimistic late on
            "endurance_left_s": (self.pack.capacity_ah() * soc / i_pack * 3600.0) if i_pack > 0 else float("inf"),
            "warnings": [w for w, on in [
                ("motor over-current", p["motor_over_current"]), ("ESC over-current", p["inverter_over_current"]),
                ("pack over-current", self.pack.over_current(i_pack)), ("propeller tip speed", p["over_tip_speed"]),
                ("low thrust headroom (<1.3x)", ceiling < 1.3 * sk["thrust_per_rotor_n"])] if on],
            "mass_kg": self.total_mass(),
        }
        self.pt.pack.discharge(p["i_dc"], dt)          # RotorShare: drains by all rotors' current
        self.t += dt
        self.last = rec
        self.history.append({k: rec[k] for k in ("t", "soc", "u_dc", "i_pack", "tilt_deg", "duty", "wind_ms", "p_pack_in")})
        if len(self.history) > self.history_len:
            self.history = self.history[-self.history_len:]
        if self.pack.is_empty():
            self.status, self.reason = "LANDED", "Pack empty"
        return rec

"""A propeller from MEASURED tables, valid in forward flight.

The static Propeller has one c_t and one c_q, measured at J = 0. That is right for
hover and wrong for an aeroplane: moving forward at airspeed V, each blade meets the
air at a smaller angle, so thrust falls. The variable that captures it is the
advance ratio

    J = V / (n * D)        how far the aircraft moves per revolution, in diameters

    thrust = CT(J) * rho * n^2 * D^4
    torque = CP(J) / (2*pi) * rho * n^2 * D^5

CT(J) and CP(J) come from wind-tunnel files (UIUC format, see data/props/uiuc).
Same contract as Propeller, so Powertrain solves it unchanged. Airspeed is a
property of the flight, not of the call, so it is set on the object: v_air.

# simplification: one CT(J), CP(J) curve per propeller, built from the highest-rpm
#   table at each J (closest to flight Reynolds number), lower-rpm tables only where
#   the faster runs stop (the tunnel could not go faster). Reynolds effects between
#   tables are a few percent of CT; they are the knob `ct_scale` / `cp_scale`.
# simplification: past the last measured J the curve is extended linearly, only so
#   the rpm solver stays bracketed. A point there is flagged j_in_data = False.
"""

import math
from pathlib import Path

INCH_TO_M = 0.0254
DATA = Path(__file__).resolve().parents[2] / "data" / "props" / "uiuc"


def _read(path):
    rows = []
    for line in Path(path).read_text().splitlines()[1:]:
        parts = line.split()
        if len(parts) >= 3:
            rows.append(tuple(float(x) for x in parts[:3]))
    return rows


def _rpm_of(name):
    return float(Path(name).stem.split("_")[-1])


def build_curve(static_file, tunnel_files):
    """[(J, CT, CP)] sorted by J, from a static file and tunnel files."""
    static = _read(static_file)
    _, ct0, cp0 = max(static)                           # highest-rpm static point
    curve = [(0.0, ct0, cp0)]
    for f in sorted(tunnel_files, key=_rpm_of, reverse=True):
        reach = curve[-1][0]
        curve += [r for r in _read(f) if r[0] > reach + 1e-9]
    return curve


class PropellerTable:
    def __init__(self, name, diameter_in, pitch_in, static_file, tunnel_files,
                 tip_speed_max=240.0, ct_scale=1.0, cp_scale=1.0, data_dir=None):
        d = Path(data_dir) if data_dir else DATA
        self.name, self.diameter_in, self.pitch_in = name, diameter_in, pitch_in
        self.diameter = diameter_in * INCH_TO_M
        self.curve = build_curve(d / static_file, [d / f for f in tunnel_files])
        self.j_max = self.curve[-1][0]
        self.tip_speed_max = tip_speed_max
        self.ct_scale, self.cp_scale = ct_scale, cp_scale     # calibration knobs
        self.v_air = 0.0                                        # m/s, set by the flight

    def __repr__(self):
        return f"PropellerTable({self.name}, J 0..{self.j_max:.2f}, {len(self.curve)} points)"

    def coefficients(self, j):
        """CT, CP at advance ratio j. Linear in between, linear past the end."""
        c = self.curve
        if j <= 0.0:
            return c[0][1] * self.ct_scale, c[0][2] * self.cp_scale
        k = next((i for i in range(1, len(c)) if c[i][0] >= j), len(c) - 1)
        (j0, t0, p0), (j1, t1, p1) = c[k - 1], c[k]
        f = (j - j0) / (j1 - j0)
        return (t0 + f * (t1 - t0)) * self.ct_scale, (p0 + f * (p1 - p0)) * self.cp_scale

    def advance_ratio(self, rpm):
        n = rpm / 60.0
        return self.v_air / (n * self.diameter) if n > 0 else float("inf")

    def thrust(self, rpm, rho=1.225):
        n = rpm / 60.0
        return self.coefficients(self.advance_ratio(rpm))[0] * rho * n * n * self.diameter ** 4 if n > 0 else 0.0

    def torque(self, rpm, rho=1.225):
        n = rpm / 60.0
        if n <= 0:
            return 0.0
        return self.coefficients(self.advance_ratio(rpm))[1] / (2 * math.pi) * rho * n * n * self.diameter ** 5

    def power(self, rpm, rho=1.225):
        return 2.0 * math.pi * rpm / 60.0 * self.torque(rpm, rho)

    def tip_speed(self, rpm):
        """Helical tip speed: rotation and flight speed together."""
        return math.hypot(math.pi * self.diameter * rpm / 60.0, self.v_air)

    def over_tip_speed(self, rpm):
        return self.tip_speed(rpm) > self.tip_speed_max

    def efficiency(self, rpm, rho=1.225):
        """Propulsive efficiency T*V / P. The forward-flight figure of merit."""
        p = self.power(rpm, rho)
        return self.thrust(rpm, rho) * self.v_air / p if p > 0 else 0.0

    def operating_point(self, rpm, rho=1.225):
        j = self.advance_ratio(rpm)
        return {"rpm": rpm, "rho": rho, "thrust": self.thrust(rpm, rho), "torque": self.torque(rpm, rho),
                "power": self.power(rpm, rho), "tip_speed": self.tip_speed(rpm),
                "figure_of_merit": self.efficiency(rpm, rho), "over_tip_speed": self.over_tip_speed(rpm),
                "advance_ratio": j, "j_in_data": j <= self.j_max, "eta_prop": self.efficiency(rpm, rho)}


if __name__ == "__main__":
    p = PropellerTable("APC SF 10x7", 10, 7, "apcsf_10x7_static_kt0827.txt",
                       ["apcsf_10x7_kt0828_3008.txt", "apcsf_10x7_kt0830_3999.txt",
                        "apcsf_10x7_kt0831_5003.txt", "apcsf_10x7_kt0833_6006.txt"])
    print(p)
    for j in (0, 0.3, 0.6, 0.85):
        print(j, [round(x, 4) for x in p.coefficients(j)])

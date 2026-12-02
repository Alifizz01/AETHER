"""Bench loads: what sits on the motor shaft when there is no propeller.

Same contract as Propeller:

    torque(rpm, rho)            Nm the load takes off the motor shaft
    operating_point(rpm, rho)   dict with at least thrust, torque, power

Powertrain.solve_loaded only ever calls those two, so a Brake can replace the
propeller and the whole chain (pack, inverter, motor) solves unchanged. A fan
load needs no class: it is a Propeller with the fan's c_q (torque ~ rpm^2).
"""

import math


def _omega(rpm):
    return rpm * 2.0 * math.pi / 60.0


class Brake:
    """Bench brake: T = t_friction + k_visc * omega.

    An eddy-current or a generator-into-resistor brake is close to linear in
    speed. k_visc is the knob: set it from one measured (rpm, torque) point.
    """

    def __init__(self, name, k_visc, t_friction=0.0):
        if k_visc < 0 or t_friction < 0:
            raise ValueError("brake coefficients must be >= 0")
        self.name, self.k_visc, self.t_friction = name, k_visc, t_friction

    def torque(self, rpm, rho=1.225):
        return self.t_friction + self.k_visc * _omega(rpm)

    def operating_point(self, rpm, rho=1.225):
        t = self.torque(rpm, rho)
        return {"rpm": rpm, "rho": rho, "thrust": 0.0, "torque": t, "power": t * _omega(rpm)}

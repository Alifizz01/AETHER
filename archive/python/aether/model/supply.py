"""A lab power supply in place of the pack: SPEC-1 configuration A.

    u_terminal = u_set - r_source * i

r_source is the knob: supply output resistance plus leads plus connectors.
Measure it once (no-load volts minus volts at a known current, divided by that
current). Never empties, never heats: those are the pack's job, config B.
"""


class Supply:
    def __init__(self, u_set, r_source=0.0, mass_kg=0.0):
        self.u_set, self.r_source, self.mass_kg = u_set, r_source, mass_kg

    def terminal_voltage(self, i):
        return self.u_set - self.r_source * i

    def p_loss(self, i):
        return self.r_source * i * i

    def discharge(self, i, dt):
        pass

    def soc(self):
        return 1.0

"""One rotor's view of a pack shared by several identical rotors.

Powertrain models one motor, one ESC and one propeller. On a multirotor all of them hang on
the same battery, so the pack carries n_rotors times the current of one rotor, sags by that
total current, and drains n_rotors times as fast.

RotorShare gives a single Powertrain exactly that view without touching Pack or Powertrain:
every call is forwarded to the real pack with the current scaled up to the total.

    shared = RotorShare(pack, n_rotors=4)
    pt = Powertrain(shared, inverter, motor, propeller)
    pt.solve_loaded(0.5)          # rpm, i_dc per rotor, u_dc at the TRUE (sagged) bus voltage

# simplification: all rotors identical and equally loaded. Valid for hover and for steady
# station-keeping in wind, where the attitude controller shares thrust evenly. Not valid for
# yaw manoeuvres or a failed motor.

i_other: current drawn from the same pack by something else at the same moment, e.g. the
cruise motor of a quadplane while its lift rotors are still running. The bus then sags by
everything together, and the heat is shared in proportion to current.
"""


class RotorShare:
    def __init__(self, pack, n_rotors, i_other=0.0):
        if int(n_rotors) != n_rotors or n_rotors < 1:
            raise ValueError(f"n_rotors must be a positive integer, got {n_rotors}")
        self.pack = pack
        self.n = int(n_rotors)
        self.i_other = i_other

    def _total(self, i_rotor):
        return self.n * i_rotor + self.i_other

    def __repr__(self):
        return f"RotorShare(1 of {self.n} rotors on {self.pack!r})"

    # what Powertrain and Simulator ask of a pack, with the rotor current scaled to the total
    def terminal_voltage(self, i_rotor):
        return self.pack.terminal_voltage(self._total(i_rotor))

    def sag(self, i_rotor):
        return self.pack.sag(self._total(i_rotor))

    def p_loss(self, i_rotor):
        """This rotor's share of the pack heat, in proportion to its current. Summed over every
        consumer it is the whole pack's."""
        total = self._total(i_rotor)
        return self.pack.p_loss(total) * i_rotor / total if total > 0 else 0.0

    def discharge(self, i_rotor, dt):
        """Drains the shared pack by the total current. Call once per timestep, not once per rotor."""
        return self.pack.discharge(self.n * i_rotor, dt)

    def temperature(self, i_rotor, ambient_c=25.0):
        return self.pack.temperature(self._total(i_rotor), ambient_c)

    def over_current(self, i_rotor):
        return self.pack.over_current(self._total(i_rotor))

    def u_ocv(self):
        return self.pack.u_ocv()

    def soc(self):
        return self.pack.soc()

    def is_empty(self):
        return self.pack.is_empty()

    def mass_kg(self, packaging_factor=1.10):
        """The whole pack: it is one battery, whichever rotor asks."""
        return self.pack.mass_kg(packaging_factor)

    def capacity_ah(self):
        return self.pack.capacity_ah()

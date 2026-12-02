// One rotor's view of a pack shared by several identical rotors.
// Port of aether/model/shared_pack.py.
//
// Powertrain models one motor, one ESC and one propeller. On a multirotor all of them hang on
// the same battery, so the pack carries n_rotors times the current of one rotor, sags by that
// total current, and drains n_rotors times as fast. RotorShare gives a single Powertrain
// exactly that view: every call is forwarded to the real pack with the current scaled up to
// the total.
//
// simplification: all rotors identical and equally loaded. Valid for hover and for steady
// station-keeping in wind, where the attitude controller shares thrust evenly. Not valid for
// yaw manoeuvres or a failed motor.
//
// i_other: current drawn from the same pack by something else at the same moment, e.g. the
// cruise motor of a quadplane while its lift rotors are still running. The bus then sags by
// everything together, and the heat is shared in proportion to current.
#pragma once

#include "aether/pack.hpp"

namespace aether {

struct RotorShare : PowerSource {
    Pack* pack;          // not owned
    int n;
    double i_other;

    // Throws std::invalid_argument if n_rotors < 1.
    RotorShare(Pack& pack, int n_rotors, double i_other = 0.0);

    // what Powertrain and Simulator ask of a pack, with the rotor current scaled to the total
    double terminal_voltage(double i_rotor) const override;
    double sag(double i_rotor) const;
    // this rotor's share of the pack heat, in proportion to its current. Summed over every
    // consumer it is the whole pack's.
    double p_loss(double i_rotor) const override;
    // drains the shared pack by the total current. Call once per timestep, not once per rotor.
    double discharge(double i_rotor, double dt) override;
    double temperature(double i_rotor, double ambient_c = 25.0) const;
    bool over_current(double i_rotor) const;
    double u_ocv() const;
    double soc() const override;
    bool is_empty() const;
    // the whole pack: it is one battery, whichever rotor asks
    double mass_kg(double packaging_factor = 1.10) const override;
    double capacity_ah() const;

private:
    double total(double i_rotor) const { return n * i_rotor + i_other; }
};

}  // namespace aether

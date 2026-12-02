// A lab power supply in place of the pack: SPEC-1 configuration A. Port of aether/model/supply.py.
//
//     u_terminal = u_set - r_source * i
//
// r_source is the knob: supply output resistance plus leads plus connectors. Measure it once
// (no-load volts minus volts at a known current, divided by that current). Never empties,
// never heats: those are the pack's job, config B.
#pragma once

#include "aether/pack.hpp"

namespace aether {

struct Supply : PowerSource {
    double u_set;
    double r_source;
    double mass_kg_attr;   // Python attribute `mass_kg`; renamed because mass_kg() is a method here

    Supply(double u_set, double r_source = 0.0, double mass_kg = 0.0)
        : u_set(u_set), r_source(r_source), mass_kg_attr(mass_kg) {}

    double terminal_voltage(double i) const override { return u_set - r_source * i; }
    double p_loss(double i) const override { return r_source * i * i; }
    double discharge(double /*i*/, double /*dt*/) override { return 1.0; }   // Python returns None
    double soc() const override { return 1.0; }

    // In Python `Supply.mass_kg` is a float, so `pack.mass_kg(1.10)` raises TypeError, which
    // makes Powertrain.battery_weight_penalty unusable on a Supply. Ported faithfully: throws.
    double mass_kg(double packaging_factor = 1.10) const override;
};

}  // namespace aether

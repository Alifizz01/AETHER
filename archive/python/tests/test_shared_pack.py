import json
from pathlib import Path

import pytest

from aether.model import cell, inverter, motor, pack, powertrain, propeller
from aether.model.shared_pack import RotorShare

DEMO = json.loads((Path(__file__).parent.parent / "aether" / "missions" / "mission_demo.json").read_text())


def make_pack():
    cfg = dict(DEMO["pack"])
    cfg.pop("name")
    return pack.Pack(cell=cell.Cell_simple(**DEMO["cell"]), **cfg)


def make_pt(pk):
    return powertrain.Powertrain(pk, inverter.Inverter(**DEMO["inverter"]), motor.Motor(**DEMO["motor"]),
                                 propeller.Propeller(**DEMO["propeller"]))


def test_one_rotor_share_is_the_pack_itself():
    pk = make_pack()
    s = RotorShare(pk, 1)
    for i in (0.0, 3.0, 10.0):
        assert s.terminal_voltage(i) == pytest.approx(pk.terminal_voltage(i))
        assert s.p_loss(i) == pytest.approx(pk.p_loss(i))


def test_four_rotors_sag_by_the_total_current():
    pk = make_pack()
    s = RotorShare(pk, 4)
    assert s.terminal_voltage(5.0) == pytest.approx(pk.terminal_voltage(20.0))
    assert 4 * s.p_loss(5.0) == pytest.approx(pk.p_loss(20.0))     # heat adds up to the whole pack


def test_four_rotors_drain_four_times_as_fast():
    one, four = make_pack(), make_pack()
    one.discharge(5.0, 60.0)
    RotorShare(four, 4).discharge(5.0, 60.0)
    used_one, used_four = 1 - one.soc(), 1 - four.soc()
    assert used_four == pytest.approx(4 * used_one)


def test_shared_pack_lowers_the_bus_and_keeps_energy_balance():
    alone = make_pt(make_pack())
    shared = make_pt(RotorShare(make_pack(), 4))
    a, s = alone.solve_loaded(0.6), shared.solve_loaded(0.6)
    assert s["u_dc"] < a["u_dc"]                   # three more rotors pull the same bus down
    assert s["rpm"] < a["rpm"]                     # so the same duty spins the rotor slower
    assert abs(shared.power_balance_error(s)) < 1e-6 * s["p_pack_in"]


def test_bad_rotor_count():
    with pytest.raises(ValueError):
        RotorShare(make_pack(), 0)

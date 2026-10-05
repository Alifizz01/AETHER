import json
from pathlib import Path

import pytest

from aether.model import cell, pack
from aether.model.shared_pack import RotorShare
from aether.sim.vtol import LiveVTOL

SPEC = json.loads((Path(__file__).parent.parent / "aether" / "missions" / "vtol_demo.json").read_text())
SHORT = dict(altitude_m=10, cruise_km=0.3, climb_ms=4, descent_ms=3, transition_accel_ms2=4, back_decel_ms2=4)


def make_pack():
    cfg = dict(SPEC["pack"])
    cfg.pop("name")
    return pack.Pack(cell=cell.Cell_simple(**SPEC["cell"]), **cfg)


def test_two_consumers_on_one_bus_see_the_total_current():
    pk = make_pack()
    lift, fwd = RotorShare(pk, 4, i_other=6.0), RotorShare(pk, 1, i_other=4 * 3.0)
    assert lift.terminal_voltage(3.0) == pytest.approx(pk.terminal_voltage(18.0))
    assert fwd.terminal_voltage(6.0) == pytest.approx(pk.terminal_voltage(18.0))
    assert 4 * lift.p_loss(3.0) + fwd.p_loss(6.0) == pytest.approx(pk.p_loss(18.0))   # heat adds up once


@pytest.fixture(scope="module")
def flown():
    f = LiveVTOL(SPEC)
    f.set_controls(**SHORT)
    f.launch()
    order, wing_share = [], []
    while f.phase != "LANDED":
        r = f.step(1.0)
        if not order or order[-1] != r["phase"]:
            order.append(r["phase"])
        if r["phase"] == "TRANSITION":
            wing_share.append(r["wing_lift_n"] / r["weight_n"])
    return f, order, wing_share


def test_mission_flies_every_phase_in_order(flown):
    f, order, _ = flown
    assert f.status == "LANDED" and not f.reason
    assert order == ["CLIMB", "TRANSITION", "CRUISE", "BACK-TRANSITION", "DESCENT"]
    assert f.alt == 0.0 and f.x == pytest.approx(300.0)


def test_wing_takes_the_weight_over_during_transition(flown):
    _, _, share = flown
    assert share == sorted(share) and share[0] < 0.1


def test_hover_costs_more_power_than_cruise(flown):
    f, _, _ = flown
    hover_w = f.energy["CLIMB"] / f.seconds["CLIMB"]
    cruise_w = f.energy["CRUISE"] / f.seconds["CRUISE"]
    assert hover_w > 2 * cruise_w
    used = sum(f.energy.values())
    assert used > 0 and f.pack.soc() < 1.0


def test_too_heavy_fails_with_a_reason():
    f = LiveVTOL(SPEC)
    f.set_controls(payload_kg=40.0)
    f.launch()
    f.step(1.0)
    assert f.status == "FAILED" and "CLIMB" in f.reason

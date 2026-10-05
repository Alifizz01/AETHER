import json
import math
from pathlib import Path

import pytest

from aether.model.propeller_table import PropellerTable
from aether.sim.fixedwing import LiveCruise, cruise

PLANE = json.loads((Path(__file__).parent.parent / "aether" / "missions" / "fixedwing_demo.json").read_text())


def prop():
    return PropellerTable(**PLANE["propeller_table"])


def test_table_matches_the_uiuc_files_exactly():
    p = prop()
    assert p.coefficients(0.0) == pytest.approx((0.1606, 0.0797))      # static file, 5987 rpm row
    assert p.coefficients(0.475) == pytest.approx((0.0937, 0.0659))    # last row of the 6006 rpm run
    assert p.curve == sorted(p.curve)                                  # one monotonic J axis


def test_thrust_falls_with_airspeed_at_fixed_rpm():
    p = prop()
    t_static = p.thrust(6000)
    p.v_air = 15.0
    assert 0 < p.thrust(6000) < t_static
    assert p.efficiency(6000) == pytest.approx(p.thrust(6000) * 15.0 / p.power(6000))


def test_drag_polar_and_lift_balance():
    af = PLANE["airframe"]
    c = cruise(1.0, 12.0, 1.225, af)
    ar = af["span_m"] ** 2 / af["wing_area_m2"]
    assert c["lift_n"] == pytest.approx(9.81)
    assert c["cd"] == pytest.approx(af["cd0"] + c["cl"] ** 2 / (math.pi * af["oswald_e"] * ar))
    assert c["thrust_needed_n"] == pytest.approx(c["drag_n"])          # level: T = D


def test_min_drag_speed_is_where_induced_equals_parasite():
    af = PLANE["airframe"]
    ar = af["span_m"] ** 2 / af["wing_area_m2"]
    cl_md = math.sqrt(math.pi * af["oswald_e"] * ar * af["cd0"])
    v_md = math.sqrt(2 * 1.0 * 9.81 / (1.225 * af["wing_area_m2"] * cl_md))
    c = cruise(1.0, v_md, 1.225, af)
    assert c["drag_induced_n"] == pytest.approx(c["drag_parasite_n"])
    assert c["drag_n"] < cruise(1.0, v_md * 0.9, 1.225, af)["drag_n"]
    assert c["drag_n"] < cruise(1.0, v_md * 1.1, 1.225, af)["drag_n"]


def test_cruise_closes_the_chain_and_climbing_costs_power():
    f = LiveCruise(PLANE)
    level = f.step(1.0)
    assert f.status == "CRUISING" and level["j_in_data"]
    assert level["thrust_n"] == pytest.approx(level["thrust_needed_n"], rel=1e-6)
    f.set_controls(climb_ms=2.0)
    assert f.step(1.0)["p_pack_in"] > level["p_pack_in"]


def test_too_slow_stalls():
    f = LiveCruise(PLANE)
    f.set_controls(airspeed_ms=4.0)
    f.step(1.0)
    assert f.status == "CANNOT HOLD" and f.reason.startswith("stall")


def test_power_curve_rises_at_the_fast_end():
    sw = LiveCruise(PLANE).sweep_power(n=8)
    p = [x["p_pack_in"] for x in sw["points"]]
    assert all(x is not None for x in p) and p[-1] > 2 * p[0]

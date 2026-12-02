import json
import math
from pathlib import Path

import pytest

from aether.sim.flight import LiveFlight, air_density, gust, station_keeping

DEMO = json.loads((Path(__file__).parent.parent / "aether" / "missions" / "mission_demo.json").read_text())


def test_sea_level_isa_density():
    assert air_density(0, 15) == pytest.approx(1.225, abs=0.001)
    assert air_density(2000, 15) < air_density(0, 15)          # thinner air higher up
    assert air_density(0, 35) < air_density(0, 15)              # and when it is hot


def test_no_wind_means_level_hover():
    sk = station_keeping(1.2, 0.0, 1.225, 0.03, 4)
    assert sk["tilt_deg"] == 0.0
    assert sk["thrust_per_rotor_n"] == pytest.approx(1.2 * 9.81 / 4)


def test_wind_tilts_the_thrust_vector_exactly_enough():
    sk = station_keeping(1.2, 10.0, 1.225, 0.03, 4)
    assert sk["drag_n"] == pytest.approx(0.5 * 1.225 * 0.03 * 100)
    assert math.tan(math.radians(sk["tilt_deg"])) == pytest.approx(sk["drag_n"] / sk["weight_n"])
    assert sk["total_thrust_n"] ** 2 == pytest.approx(sk["weight_n"] ** 2 + sk["drag_n"] ** 2)


def test_gusts_are_reproducible_and_bounded():
    assert gust(3.0, 8.0, 0.4) == gust(3.0, 8.0, 0.4)
    assert all(8.0 * 0.6 - 1e-9 <= gust(t / 10, 8.0, 0.4) <= 8.0 * 1.4 + 1e-9 for t in range(500))
    assert gust(1.0, 0.0, 1.0) == 0.0


def test_live_flight_holds_the_demanded_thrust_and_drains():
    f = LiveFlight(DEMO)
    r = f.step(10.0)
    assert r["thrust_per_rotor_actual_n"] == pytest.approx(r["thrust_per_rotor_n"], rel=1e-6)
    assert r["i_pack"] == pytest.approx(4 * r["p_pack_in"] / 4 / r["u_dc"], rel=0.05)
    assert f.pack.soc() < 1.0


def test_wind_costs_power():
    calm, windy = LiveFlight(DEMO), LiveFlight(DEMO)
    windy.set_controls(wind_ms=12.0)
    assert windy.step(1.0)["p_pack_in"] > calm.step(1.0)["p_pack_in"]


def test_too_heavy_means_it_cannot_fly():
    f = LiveFlight(DEMO)
    f.set_controls(payload_kg=50.0)
    assert f.step(1.0) is None and f.status == "LANDED" and "unreachable" in f.reason

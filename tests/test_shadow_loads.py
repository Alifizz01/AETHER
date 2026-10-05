import pytest

from aether.analysis.bench_sil_demo import make_nominal_powertrain
from aether.hardware import VirtualBench
from aether.hardware.shadow import grade, shadow_run, throttle_at
from aether.model.loads import Brake
from aether.model.supply import Supply


def bench_and_model():
    b = VirtualBench()
    b.connect()
    m = make_nominal_powertrain()
    m.pack = Supply(24.0, 0.065)
    return b, m


def test_profile_lookup():
    p = [(2, 0.3), (1, 0.6)]
    assert throttle_at(p, 0) == 0.3 and throttle_at(p, 2.5) == 0.6 and throttle_at(p, 9) == 0.0


def test_shadow_run_logs_both_and_stops_the_motor():
    b, m = bench_and_model()
    rows, why = shadow_run(b, m, [(2, 0.4)], sleep=None)
    assert why == "done" and len(rows) == 4
    assert rows[0]["throttle"] == pytest.approx(0.1)          # slew limited, no step to 0.4
    assert rows[-1]["real_rpm"] > 0 and rows[-1]["sim_rpm"] > 0
    assert b._duty == 0.0                                      # left parked


def test_over_current_aborts():
    b, m = bench_and_model()
    rows, why = shadow_run(b, m, [(10, 0.9)], i_limit=5.0, sleep=None)
    assert why.startswith("over-current") and len(rows) < 20 and b._duty == 0.0


def test_grade_finds_the_planted_current_bias():
    b, m = bench_and_model()
    rows, _ = shadow_run(b, m, [(4, 0.3), (4, 0.5)], sleep=None)
    g = grade(rows)["by_signal"]
    assert g["i_dc"]["mean_error"] > 0                         # the bench has 150 mA the model lacks
    assert abs(g["u_bus"]["mean_error"]) < 0.2                 # same supply, voltages agree


def test_brake_load_and_energy_balance():
    pt = make_nominal_powertrain()
    pt.propeller = Brake("eddy", k_visc=2e-4, t_friction=0.02)
    p = pt.solve_loaded(0.5)
    assert p["thrust"] == 0.0 and abs(pt.power_balance_error(p)) < 1e-6 * p["p_pack_in"]

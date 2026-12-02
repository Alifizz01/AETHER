import json
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest

from aether.studio.server import Engine, Handler

DEMO = json.loads((Path(__file__).parent.parent / "aether" / "missions" / "mission_demo.json").read_text())


@pytest.fixture(scope="module")
def base():
    Handler.engine = Engine(DEMO)
    srv = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    yield f"http://127.0.0.1:{srv.server_address[1]}"
    srv.shutdown()


def get(url):
    with urllib.request.urlopen(url, timeout=10) as r:
        return r.status, r.read()


def post(url, body):
    req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=10) as r:
        return r.status


def wait_for_rec(base, pred, timeout=8.0):
    end = time.time() + timeout
    while time.time() < end:
        s = json.loads(get(base + "/api/state")[1])
        if s["rec"] and pred(s):
            return s
        time.sleep(0.2)
    raise AssertionError("state never matched")


def test_state_is_the_model_output(base):
    s = wait_for_rec(base, lambda s: True)
    r = s["rec"]
    assert s["status"] == "FLYING"
    assert r["thrust_per_rotor_actual_n"] == pytest.approx(r["thrust_per_rotor_n"], rel=1e-6)
    assert r["p_pack_in"] == pytest.approx(r["p_shaft"] + r["p_motor_loss"] + r["p_esc_loss"] + r["p_pack_loss"], rel=1e-6)


def test_controls_reach_the_model(base):
    assert post(base + "/api/controls", {"wind_ms": 12.0, "gust": 0.0}) == 200
    s = wait_for_rec(base, lambda s: s["rec"]["wind_ms"] > 11.9)
    assert s["rec"]["tilt_deg"] > 1.0
    assert post(base + "/api/reset", {}) == 200


def test_static_files_and_no_traversal(base):
    assert get(base + "/")[0] == 200
    with pytest.raises(urllib.error.HTTPError):
        get(base + "/../server.py")


def test_switch_to_hexa_and_reject_odd_counts(base):
    assert post(base + "/api/vehicle", {"rotors": 6}) == 200
    s = wait_for_rec(base, lambda s: s["vehicle"]["rotors"] == 6)
    assert s["rec"]["thrust_per_rotor_n"] == pytest.approx(s["rec"]["total_thrust_n"] / 6)
    with pytest.raises(urllib.error.HTTPError):
        post(base + "/api/vehicle", {"rotors": 5})
    assert post(base + "/api/vehicle", {"rotors": 4}) == 200


def test_switch_to_the_plane_and_back(base):
    assert post(base + "/api/vehicle", {"type": "plane"}) == 200
    s = wait_for_rec(base, lambda s: s["kind"] == "fixed_wing" and s["rec"].get("rpm") is not None)
    assert s["rec"]["lift_n"] == pytest.approx(s["rec"]["weight_n"])
    sweep = json.loads(get(base + "/api/sweep")[1])
    assert sweep["v_stall_ms"] > 0 and len(sweep["points"]) > 5
    assert post(base + "/api/vehicle", {"rotors": 4}) == 200
    wait_for_rec(base, lambda s: s["kind"] == "multirotor")


def test_vtol_mode_launches(base):
    assert post(base + "/api/vehicle", {"type": "vtol"}) == 200
    assert post(base + "/api/controls", {"altitude_m": 10, "climb_ms": 4}) == 200
    assert post(base + "/api/launch", {}) == 200
    s = wait_for_rec(base, lambda s: s["kind"] == "vtol" and s["rec"]["phase"] == "CLIMB")
    assert s["rec"]["rotor_thrust_n"] == pytest.approx(s["rec"]["weight_n"], rel=1e-3)
    assert post(base + "/api/vehicle", {"rotors": 4}) == 200

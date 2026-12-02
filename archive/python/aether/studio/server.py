"""AETHER Studio: watch an electric aircraft fly, every number from the AETHER chain.

    python -m aether.studio                 # opens http://127.0.0.1:8770
    python -m aether.studio --plane         # start on the fixed-wing
    python -m aether.studio --mission path/to/vehicle.json --no-browser

Two kinds of aircraft, switched live from the page header:
    multirotor   quad / hexa / octo holding position in wind      (sim/flight.py)
    fixed_wing   a trainer cruising at a chosen airspeed           (sim/fixedwing.py)
    vtol         a quadplane flying a whole mission, hover to cruise (sim/vtol.py)

The vehicle (motor, ESC, cell, pack, propeller) comes from a mission JSON in the same format as
aether/missions/mission_demo.json. The page is only a view: it sets conditions (payload, wind,
air) and draws what LiveFlight computes. It contains no physics of its own.

    GET  /api/state       latest operating point, controls, status, recent history
    POST /api/controls    {"wind_ms": 8, "payload_kg": 0.3, ...}
    POST /api/reset       full pack, clock to zero
    POST /api/pause       {"paused": true}
    POST /api/vehicle     {"rotors": 6} quad / hexa / octo, or {"type": "plane"} / {"type": "vtol"}
    POST /api/launch      vtol only: fly the mission (again)
    GET  /api/sweep       fixed-wing only: pack power vs airspeed, stall to 2.5x stall
"""
import argparse
import json
import os
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from aether.sim import fixedwing, vtol
from aether.sim.flight import DEFAULT_CONTROLS, LiveFlight

WEB = os.path.abspath(os.path.join(os.path.dirname(__file__), "web"))
DEMO = Path(__file__).resolve().parent.parent / "missions" / "mission_demo.json"
PLANE = Path(__file__).resolve().parent.parent / "missions" / "fixedwing_demo.json"
VTOL = Path(__file__).resolve().parent.parent / "missions" / "vtol_demo.json"
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml"}


class Engine:
    """Runs LiveFlight or LiveCruise in real time (scaled by controls['speed']) on a background thread."""

    def __init__(self, spec, n_rotors=4, plane_spec=None, plane=False, vtol_mode=False):
        self.spec = spec
        self.plane_spec = plane_spec or json.loads(PLANE.read_text(encoding="utf-8"))
        self.vtol_spec = json.loads(VTOL.read_text(encoding="utf-8"))
        if vtol_mode:
            self.flight = vtol.LiveVTOL(self.vtol_spec)
        else:
            self.flight = fixedwing.LiveCruise(self.plane_spec) if plane else LiveFlight(spec, n_rotors=n_rotors)
        self.sweep_cache = (None, None)
        self.lock = threading.Lock()
        self.paused = False
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        last = time.perf_counter()
        while True:
            now = time.perf_counter()
            wall, last = now - last, now
            with self.lock:
                if not self.paused:
                    # one solve takes ~0.1 s, so the simulated step grows with the playback speed
                    self.flight.step(max(0.05, wall) * self.flight.controls["speed"])
            time.sleep(0.02)

    @property
    def plane(self):
        return isinstance(self.flight, fixedwing.LiveCruise)

    @property
    def vtol(self):
        return isinstance(self.flight, vtol.LiveVTOL)

    def sweep(self):
        """Cached: only recomputed when a control that moves the curve changes (about 2 s)."""
        with self.lock:
            c = self.flight.controls
            key = tuple(c[k] for k in ("payload_kg", "altitude_m", "temp_c", "climb_ms", "cd0", "oswald_e"))
            if self.sweep_cache[0] != key:
                self.sweep_cache = (key, self.flight.sweep_power())
            return self.sweep_cache[1]

    def state(self):
        with self.lock:
            f = self.flight
            if self.vtol:
                s = self.vtol_spec
                return {"kind": "vtol", "status": f.status, "reason": f.reason, "paused": self.paused, "t": f.t,
                        "phase": f.phase, "controls": f.controls, "rec": f.last, "history": f.history[-600:],
                        "vehicle": {"title": s["_meta"]["title"], "pack": f"{s['pack']['n_series']}S{s['pack']['n_parallel']}P "
                                    f"{s['cell']['chemistry']} {s['cell']['capacity_ah']} Ah cells",
                                    "lift_prop": s["propeller"]["name"], "cruise_prop": s["propeller_table"]["name"],
                                    "airframe": s["airframe"], "pack_mass_kg": f.pack.mass_kg()}}
            if self.plane:
                s = self.plane_spec
                return {"kind": "fixed_wing", "status": f.status, "reason": f.reason, "paused": self.paused, "t": f.t,
                        "controls": f.controls, "rec": f.last, "history": f.history[-300:],
                        "vehicle": {"title": s["_meta"]["title"], "pack": f"{s['pack']['n_series']}S{s['pack']['n_parallel']}P "
                                    f"{s['cell']['chemistry']} {s['cell']['capacity_ah']} Ah cells",
                                    "pack_mass_kg": f.pack.mass_kg(), "propeller": s["propeller_table"]["name"],
                                    "motor": s["motor"]["name"], "airframe": s["airframe"], "j_max": f.prop.j_max,
                                    "tip_speed_max": f.prop.tip_speed_max, "energy_wh": f.full_wh}}
            s = self.spec
            return {"kind": "multirotor", "status": f.status, "reason": f.reason, "paused": self.paused, "t": f.t, "controls": f.controls,
                    "rec": f.last, "history": f.history[-300:],
                    "vehicle": {"rotors": f.n, "pack": f"{s['pack']['n_series']}S{s['pack']['n_parallel']}P {s['cell']['chemistry']} "
                                f"{s['cell']['capacity_ah']} Ah cells", "pack_mass_kg": f.pack.mass_kg(),
                                "propeller": s["propeller"]["name"], "motor": s["motor"]["name"],
                                "tip_speed_max": s["propeller"].get("tip_speed_max"), "energy_wh": f.pack.energy_wh()}}


class Handler(BaseHTTPRequestHandler):
    engine: Engine = None
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else json.dumps(body, allow_nan=False, default=str).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path.startswith("/api/state"):
            return self._send(200, _finite(self.engine.state()))
        if self.path.startswith("/api/sweep"):
            if not self.engine.plane:
                return self._send(404, {"error": "the power sweep is for the fixed-wing"})
            return self._send(200, _finite(self.engine.sweep()))
        rel = self.path.split("?")[0].lstrip("/") or "index.html"
        path = os.path.abspath(os.path.join(WEB, rel))
        if not path.startswith(WEB + os.sep) or not os.path.isfile(path):
            return self._send(404, {"error": "not found"})
        with open(path, "rb") as fh:
            self._send(200, fh.read(), TYPES.get(os.path.splitext(path)[1], "application/octet-stream"))

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except ValueError:
            return self._send(400, {"error": "send JSON"})
        e = self.engine
        with e.lock:
            if self.path == "/api/controls":
                allowed = vtol.DEFAULT_CONTROLS if e.vtol else fixedwing.DEFAULT_CONTROLS if e.plane else DEFAULT_CONTROLS
                e.flight.set_controls(**{k: v for k, v in body.items() if k in allowed})
            elif self.path == "/api/reset":
                e.flight.reset()
            elif self.path == "/api/vehicle":
                if body.get("type") == "plane":
                    if not e.plane:
                        e.flight = fixedwing.LiveCruise(e.plane_spec)
                elif body.get("type") == "vtol":
                    if not e.vtol:
                        e.flight = vtol.LiveVTOL(e.vtol_spec)
                else:
                    n = body.get("rotors")
                    if n not in (4, 6, 8):
                        return self._send(400, {"error": "rotors must be 4, 6 or 8, or type plane"})
                    controls = {} if (e.plane or e.vtol) else e.flight.controls
                    e.flight = LiveFlight(e.spec, n_rotors=n)
                    e.flight.controls.update(controls)
            elif self.path == "/api/launch":
                if not e.vtol:
                    return self._send(400, {"error": "launch is for the vtol mission"})
                e.flight.launch()
            elif self.path == "/api/pause":
                e.paused = bool(body.get("paused"))
            else:
                return self._send(404, {"error": "not found"})
        self._send(200, {"ok": True})


def _finite(x):
    """JSON has no Infinity: endurance at zero current and similar become null."""
    if isinstance(x, float):
        return x if x == x and abs(x) != float("inf") else None
    if isinstance(x, dict):
        return {k: _finite(v) for k, v in x.items()}
    if isinstance(x, list):
        return [_finite(v) for v in x]
    return x


def main(argv=None):
    p = argparse.ArgumentParser(prog="aether.studio")
    p.add_argument("--mission", default=str(DEMO), help="vehicle JSON (motor, inverter, cell, pack, propeller)")
    p.add_argument("--rotors", type=int, default=4)
    p.add_argument("--plane", action="store_true", help="start on the fixed-wing")
    p.add_argument("--vtol", action="store_true", help="start on the quadplane mission")
    p.add_argument("--port", type=int, default=8770)
    p.add_argument("--no-browser", action="store_true")
    a = p.parse_args(argv)
    spec = json.loads(Path(a.mission).read_text(encoding="utf-8"))
    Handler.engine = Engine(spec, a.rotors, plane=a.plane, vtol_mode=a.vtol)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    url = f"http://127.0.0.1:{a.port}/"
    print(f"AETHER Studio on {url}  (Ctrl+C to stop)")
    if not a.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass

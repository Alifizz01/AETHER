"""AETHER Studio: watch a multirotor hold position in wind, every number from the AETHER chain.

    python -m aether.studio                 # opens http://127.0.0.1:8770
    python -m aether.studio --mission path/to/vehicle.json --no-browser

The vehicle (motor, ESC, cell, pack, propeller) comes from a mission JSON in the same format as
aether/missions/mission_demo.json. The page is only a view: it sets conditions (payload, wind,
air) and draws what LiveFlight computes. It contains no physics of its own.

    GET  /api/state       latest operating point, controls, status, recent history
    POST /api/controls    {"wind_ms": 8, "payload_kg": 0.3, ...}
    POST /api/reset       full pack, clock to zero
    POST /api/pause       {"paused": true}
    POST /api/vehicle     {"rotors": 6}   rebuild as quad / hexa / octo, same motor, ESC, prop and pack
"""
import argparse
import json
import os
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from aether.sim.flight import DEFAULT_CONTROLS, LiveFlight

WEB = os.path.abspath(os.path.join(os.path.dirname(__file__), "web"))
DEMO = Path(__file__).resolve().parent.parent / "missions" / "mission_demo.json"
TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml"}


class Engine:
    """Runs LiveFlight in real time (scaled by controls['speed']) on a background thread."""

    def __init__(self, spec, n_rotors=4):
        self.spec = spec
        self.flight = LiveFlight(spec, n_rotors=n_rotors)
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

    def state(self):
        with self.lock:
            f = self.flight
            s = self.spec
            return {"status": f.status, "reason": f.reason, "paused": self.paused, "t": f.t, "controls": f.controls,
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
                e.flight.set_controls(**{k: v for k, v in body.items() if k in DEFAULT_CONTROLS})
            elif self.path == "/api/reset":
                e.flight.reset()
            elif self.path == "/api/vehicle":
                n = body.get("rotors")
                if n not in (4, 6, 8):
                    return self._send(400, {"error": "rotors must be 4, 6 or 8"})
                controls = e.flight.controls
                e.flight = LiveFlight(e.spec, n_rotors=n)
                e.flight.controls.update(controls)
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
    p.add_argument("--port", type=int, default=8770)
    p.add_argument("--no-browser", action="store_true")
    a = p.parse_args(argv)
    spec = json.loads(Path(a.mission).read_text(encoding="utf-8"))
    Handler.engine = Engine(spec, a.rotors)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    url = f"http://127.0.0.1:{a.port}/"
    print(f"AETHER Studio on {url}  (Ctrl+C to stop)")
    if not a.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass

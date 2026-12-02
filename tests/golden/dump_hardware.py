"""Write tests/golden/hardware.json: inputs and outputs of the Python hardware layer for the C++ port.

Run from the repo root:   python tests/golden/dump_hardware.py

Same contract as dump_model.py: every expected value comes from running aether/hardware (no hand
computed numbers), each case stores the inputs and what Python returned or the exception NAME it
raised, and non-finite floats are the strings "inf", "-inf", "nan".

Bytes are stored as hex strings ("hex" keys) so that nothing depends on a text encoding.

Noise: Python draws VirtualBench noise from random.Random, the C++ port from std::mt19937_64, and the
two sequences differ. So every bench here runs with all noise switched off: the three sigmas are 0
AND the generator is replaced by one whose gauss() returns 0.0 (the temperature noise sigma, 0.2, is
hard-coded in Python). tests/cpp/test_hardware.cpp checks mean and standard deviation of the NOISY
C++ output separately.

The wire section is captured from the real SocketBenchServer running on the loopback interface.
"""
import json
import math
import random
import socket
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "archive" / "python"))

from aether.analysis.bench_sil_demo import make_nominal_powertrain          # noqa: E402
from aether.hardware import (ProtocolError, SocketBenchClient, SocketBenchServer, VirtualBench,   # noqa: E402
                             decode_ascii_command, decode_ascii_telemetry, decode_json_frame,
                             encode_ascii_command, encode_ascii_telemetry, encode_json_frame)
from aether.hardware.shadow import grade, predict, shadow_run, throttle_at   # noqa: E402
from aether.analysis.validate import summary                                 # noqa: E402
from aether.model.cell import Cell_simple                                    # noqa: E402
from aether.model.inverter import Inverter                                   # noqa: E402
from aether.model.motor import Motor                                         # noqa: E402
from aether.model.pack import Pack                                           # noqa: E402
from aether.model.powertrain import Powertrain                               # noqa: E402
from aether.model.propeller import Propeller                                 # noqa: E402
from aether.model.supply import Supply                                       # noqa: E402

OUT = Path(__file__).with_name("hardware.json")
INF = float("inf")
NAN = float("nan")


# ------------------------------------------------------------------ helpers
def enc(x):
    """Make a result JSON-safe. Non-finite floats become strings."""
    if isinstance(x, (bool, np.bool_)):
        return bool(x)
    if isinstance(x, (int, np.integer)):
        return int(x)
    if isinstance(x, (float, np.floating)):
        x = float(x)
        if math.isnan(x):
            return "nan"
        if math.isinf(x):
            return "inf" if x > 0 else "-inf"
        return x
    if isinstance(x, dict):
        return {k: enc(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [enc(v) for v in x]
    if isinstance(x, bytes):
        return x.hex()
    if x is None or isinstance(x, str):
        return x
    raise TypeError(f"cannot encode {type(x)}")


def run(fn, *a, **k):
    """{"ok": result} or {"raises": exception class name, "message": text}."""
    try:
        r = fn(*a, **k)
    except Exception as e:
        return {"raises": type(e).__name__, "message": str(e)}
    return {"ok": enc(r)}


class ZeroRng:
    """Stands in for random.Random: no noise at all (see the module docstring)."""

    def gauss(self, mu, sigma):
        return 0.0


def quiet_bench(**kw):
    b = VirtualBench(noise_i_dc_std=0.0, noise_rpm_std=0.0, noise_v_std=0.0, **kw)
    b._rng = ZeroRng()
    return b


BENCH_KEYS = ("k_e", "r_phase_20c", "r_internal_pack", "c_q", "adc_bits", "v_full_scale", "i_full_scale", "temp_ambient")


# ------------------------------------------------------------------ pyformat
def value_list():
    xs = [0.0, -0.0, 1.0, -1.0, 0.5, 0.25, 0.125, 0.375, 0.625, 1.5, 2.5, 3.5, 0.05, 0.15, 0.35, 0.45, 2.675,
          1e-4, 9.9999e-5, 1e-5, 1.5e-5, 123456.789, 1e15, 1e16, 1.5e16, 123456789012345678.0, 1e22, 1e23,
          5e-324, 1.7976931348623157e308, 2.2250738585072014e-308, math.pi, math.e, 1 / 3, 2 / 3, 100.0,
          99999.5, 999999.5, 0.99995, 9.5, 0.095, NAN, INF, -INF, 1e21, 1e-7, 4.35, 0.045, 24.0, 22.0,
          0.0104, 0.0106, 8120.0, 12.345, 23.45, 34.5, 1234.5, 0.0001, 0.00012345, 12345678.9, 1e5, 1e6,
          99999.0, 100000.0, 0.1 + 0.2, 1e300, -1e300, 7.0e-3, 0.9995, 9.9995, 99.995]
    rng = random.Random(7)
    for e in range(-12, 13):
        for _ in range(3):
            xs.append(rng.choice((-1, 1)) * rng.uniform(1, 10) * 10.0 ** e)
    xs += [k / 8 for k in range(-24, 25)]                  # exact binary ties
    xs += [k / 16 + 0.0 for k in range(1, 40, 2)]
    return xs


def sec_pyformat():
    xs = value_list()
    out = {"repr": [{"x": enc(x), "out": repr(x)} for x in xs],
           "fixed": [], "general": [], "round": []}
    for x in xs:
        for prec in (0, 1, 2, 3, 4):
            for plus in (False, True):
                out["fixed"].append({"x": enc(x), "prec": prec, "plus": plus,
                                     "out": format(x, f"{'+' if plus else ''}.{prec}f")})
        for prec in (1, 3, 4, 6, 12):
            for plus in (False, True):
                out["general"].append({"x": enc(x), "prec": prec, "plus": plus,
                                       "out": format(x, f"{'+' if plus else ''}.{prec}g")})
        for nd in (0, 1, 2):
            out["round"].append({"x": enc(x), "nd": nd, "out": enc(round(x, nd))})
    out["pad"] = [{"s": s, "width": w, "out": f"{s:>{w}}"}
                  for s in ("", "a", "P1", "REQ-01", "t=2.0", "temp_c", "abé", "中文x")
                  for w in (0, 1, 3, 6, 11)]
    return out


# ------------------------------------------------------------------ protocol
def sec_protocol():
    P = {}
    # --- encode_ascii_command
    cmds = [(0.0, 24.0), (1.0, 24.0), (0.5, 24.0), (0.45, 24.5), (0.12345, 12.0), (0.99999, 0.0), (0.00005, 30.0),
            (0.33333333, 48.123456), (1.0, 1e6), (0.0, 1e-9), (0.5, 59.995), (0.12345, 24.005), (0.5, 0.005),
            (-0.0, 24.0), (0.7, -0.0), (0.2, INF), (0.2, NAN), (0.00004999, 24.0), (0.99995, 24.0),
            (1.5, 24.0), (-0.1, 24.0), (1.0000001, 24.0), (NAN, 24.0), (INF, 24.0), (0.5, -1.0), (0.5, -1e-9),
            (0.5, -INF), (0.5, 1e300)]
    P["encode_ascii_command"] = [{"duty": enc(d), "u_bus": enc(u), **run(encode_ascii_command, d, u)} for d, u in cmds]
    P["encode_ascii_command"].append({"duty": 0.3, "u_bus": None, **run(encode_ascii_command, 0.3)})   # default u_bus

    # --- decode_ascii_command (bytes in)
    raws = [b"SET:DUTY=0.5000,U_BUS=24.00\n", b"SET:DUTY=0.45,U_BUS=24.5\n", b"SET:DUTY=1\n", b"SET:DUTY=0\n",
            b"SET:DUTY=.5\n", b"SET:DUTY=5.\n", b"SET:DUTY=00.50,U_BUS=012.0", b"  SET:DUTY=0.2,U_BUS=3  \r\n",
            b"\x1fSET:DUTY=0.2\x1c\n", b"\x0bSET:DUTY=0.2\x0c", b"SET:DUTY=1.5,U_BUS=24.0\n",
            b"SET:DUTY=0.5,U_BUS=0\n", b"SET:DUTY=0.5,U_BUS=0.0\n",
            b"SET:DUTY=" + b"9" * 400 + b"\n", b"SET:DUTY=0." + b"0" * 400 + b"1\n", b"SET:DUTY=" + b"9" * 308 + b"\n",
            b"SET:DUTY=0.123456789012345678901234567890\n",
            # malformed
            b"INVALID:DATA\n", b"", b"\n", b"SET:DUTY=\n", b"SET:DUTY=abc\n", b"SET:DUTY=0.5,\n", b"SET:DUTY=0.5,U_BUS=\n",
            b"SET:DUTY=0.5,U_BUS=24,X=1\n", b"set:duty=0.5\n", b"SET:DUTY=-0.5\n", b"SET:DUTY=+0.5\n",
            b"SET:DUTY=1e-3\n", b"SET:DUTY=0.5 ,U_BUS=24\n", b"SET:DUTY=0.5,U_BUS=24 \n", b"SET: DUTY=0.5\n",
            b"SET:DUTY=0.5\nSET:DUTY=0.6\n", b"SET:DUTY=0.5\x00\n", b"SET:DUTY=1.2.3\n", b"SET:DUTY=.\n", b"SET:DUTY=..\n",
            b"SET:DUTY=0.5,U_BUS=1.2.3\n", b"SET:DUTY=0.5,U_BUS=.\n", b"SET:DUTY=0.5,u_bus=24\n", b"SET:DUTY=0.5;U_BUS=24\n",
            b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=0\n", b"SET:DUTY=0.5\xff\n", b"\xefSET:DUTY=0.5\n",
            b"SET:DUTY=0.5\xc3\xa9\n", b"SET:DUTY=\xd9\xa5\n"]
    P["decode_ascii_command"] = [{"hex": r.hex(), **run(decode_ascii_command, r)} for r in raws]

    # --- encode_ascii_telemetry
    tl = [(24.0, 0.0, 0.0, 22.0, 0), (23.45, 12.345, 8120.0, 34.5, 0), (0.0, 0.0, 0.0, 0.0, 1), (29.99, 49.999, 99999.9, 125.0, 2),
          (23.998046875, 8.4521, 10234.56, 61.25, 0), (24.0, -0.0004, 0.04, -3.7, 0), (1e6, 1e6, 1e6, 1e6, 7),
          (0.004, 0.0004, 0.04, 0.04, 0), (0.005, 0.0005, 0.05, 0.05, 0), (0.015, 0.0015, 0.15, 0.15, 0),
          (12.125, 3.0625, 100.25, 45.75, 0), (INF, -INF, NAN, INF, 0), (24.0, 1.0, 5000.0, 30.0, 123),
          (-1.0, -1.0, -1.0, -1.0, 0), (22.5, 0.15, 0.0, 22.0, 1), (1e-12, 1e-12, 1e-12, -1e-12, 0),
          (23.9999, 8.99949, 8000.05, 40.05, 0), (24.0, 8.0005, 8000.25, 40.15, 0), (1e300, 1e300, 1e300, 1e300, 0)]
    P["encode_ascii_telemetry"] = [{"u_bus": enc(a), "i_dc": enc(b), "rpm": enc(c), "temp_c": enc(d), "status": s,
                                    **run(encode_ascii_telemetry, a, b, c, d, s)} for a, b, c, d, s in tl]
    P["encode_ascii_telemetry"].append({"u_bus": 1.0, "i_dc": 2.0, "rpm": 3.0, "temp_c": 4.0, "status": None,
                                        **run(encode_ascii_telemetry, 1.0, 2.0, 3.0, 4.0)})       # default status

    # --- decode_ascii_telemetry
    ok = [b"TLM:U_BUS=24.00,I_DC=0.000,RPM=0.0,TEMP_C=22.0,STATUS=0\n",
          b"TLM:U_BUS=23.45,I_DC=12.345,RPM=8120.0,TEMP_C=34.5,STATUS=0\n",
          b"TLM:U_BUS=23.45,I_DC=-0.004,RPM=8120.0,TEMP_C=-12.5,STATUS=2\n",
          b"TLM:U_BUS=0,I_DC=0,RPM=0,TEMP_C=0,STATUS=0",
          b"TLM:U_BUS=.5,I_DC=.5,RPM=.5,TEMP_C=.5,STATUS=1\n", b"TLM:U_BUS=5.,I_DC=-5.,RPM=5.,TEMP_C=-5.,STATUS=1\n",
          b"TLM:U_BUS=1,I_DC=-.5,RPM=1,TEMP_C=-.5,STATUS=007\n", b"  TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=3 \r\n",
          b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=2147483647\n",
          b"TLM:U_BUS=" + b"9" * 400 + b",I_DC=1,RPM=1,TEMP_C=1,STATUS=0\n",
          b"TLM:U_BUS=29.99,I_DC=49.999,RPM=99999.9,TEMP_C=125.0,STATUS=2\n",
          b"TLM:U_BUS=24.0,I_DC=1.0,RPM=5000.0,TEMP_C=30.0,STATUS=123\n"]
    bad = [b"", b"\n", b"TLM:\n", b"TLM:U_BUS=24.00\n", b"TLM:U_BUS=24.00,I_DC=1,RPM=1,TEMP_C=1\n",
           b"TLM:U_BUS=24.00,I_DC=1,RPM=1,TEMP_C=1,STATUS=\n", b"TLM:U_BUS=24.00,I_DC=1,RPM=1,TEMP_C=1,STATUS=-1\n",
           b"TLM:U_BUS=24.00,I_DC=1,RPM=1,TEMP_C=1,STATUS=1.0\n", b"TLM:U_BUS=-24.00,I_DC=1,RPM=1,TEMP_C=1,STATUS=0\n",
           b"TLM:U_BUS=24.00,I_DC=1,RPM=-1,TEMP_C=1,STATUS=0\n", b"TLM:U_BUS=24.00,I_DC=1,RPM=1,TEMP_C=1,STATUS=0,X=1\n",
           b"TLM:U_BUS=24.00,I_DC=1,RPM=1,TEMP_C=1,STATUS=0\nTLM:U_BUS=24.00,I_DC=1,RPM=1,TEMP_C=1,STATUS=0\n",
           b"tlm:u_bus=24.00,i_dc=1,rpm=1,temp_c=1,status=0\n", b"TLM:U_BUS=1.2.3,I_DC=1,RPM=1,TEMP_C=1,STATUS=0\n",
           b"TLM:U_BUS=1,I_DC=1-2,RPM=1,TEMP_C=1,STATUS=0\n", b"TLM:U_BUS=1,I_DC=-,RPM=1,TEMP_C=1,STATUS=0\n",
           b"TLM:U_BUS=1,I_DC=--1,RPM=1,TEMP_C=1,STATUS=0\n", b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=5-,STATUS=0\n",
           b"TLM:U_BUS=1,I_DC=.,RPM=1,TEMP_C=1,STATUS=0\n", b"TLM:U_BUS=1,I_DC=-.,RPM=1,TEMP_C=1,STATUS=0\n",
           b"TLM:U_BUS=1, I_DC=1,RPM=1,TEMP_C=1,STATUS=0\n", b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=0\xff\n",
           b"SET:DUTY=0.5\n", b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=\xd9\xa5\n"]
    P["decode_ascii_telemetry"] = [{"hex": r.hex(), **run(decode_ascii_telemetry, r)} for r in ok + bad]

    # --- encode_json_frame. payload_text is json.dumps(payload) read back by the C++ test, "fix" sets
    # the non-finite floats that JSON text cannot carry
    payloads = [({"duty": 0.6, "command": "sweep", "values": [1, 2, 3]}, None),
                ({"duty": 0.4, "u_bus": 25.0}, None), ({}, None), ([], None), ({"a": {}}, None), ({"a": []}, None),
                ({"duty": 1, "u_bus": 24}, None), ({"duty": 1.0, "u_bus": 24.0}, None),
                ({"u_bus": 23.998046875, "i_dc": 8.4521, "rpm": 10234.6, "temp_c": 61.2, "status": 0}, None),
                ({"x": 1e-5, "y": 1e16, "z": 1e15, "w": 123456789.123456789, "v": 5e-324, "u": 1.7976931348623157e308}, None),
                ({"x": 0.1, "y": -0.0, "z": 0.0001, "w": 0.00001, "v": 100.0, "u": -2.5e-7}, None),
                ({"s": "he said \"hi\"\\ \n\r\t\b\f \u0001\u001f \u007f"}, None),
                ({"s": "café 中文 \U0001F600  "}, None),
                ({"kéy": "v", "b": True, "n": None, "f": False}, None),
                ({"nested": {"a": [1, 2.5, {"b": [None, True, "x"]}], "c": []}}, None),
                ({"big": 9007199254740993, "neg": -5, "z": 0}, None),
                ({"b": 1, "a": 2, "c": 3}, None),                        # insertion order is kept
                ([1, 2, [3, [4, []]]], None),
                ("just a string", None), (12, None), (2.5, None), (True, None), (None, None),
                ({"nan": 0.0, "inf": 0.0, "ninf": 0.0}, None)]
    P["encode_json_frame"] = []
    for pl, _ in payloads:
        P["encode_json_frame"].append({"payload_text": json.dumps(pl), "fix": {}, "hex": encode_json_frame(pl).hex()})
    special = {"nan": NAN, "inf": INF, "ninf": -INF}
    P["encode_json_frame"][-1]["fix"] = {k: enc(v) for k, v in special.items()}
    P["encode_json_frame"][-1]["hex"] = encode_json_frame(special).hex()

    # --- decode_json_frame
    dj = [b'{"duty": 0.6, "command": "sweep", "values": [1, 2, 3]}\n', b'{"duty":0.4,"u_bus":25.0}', b'  {"a": 1}  \r\n',
          b'\x1f{"a": 1}\x1c', b'[1, 2, 3]', b'12', b'"text"', b'null', b'true', b'{}', b'[]',
          b'{"u_bus": 23.99, "i_dc": 8.45, "rpm": 10234.6, "temp_c": 61.2, "status": 2}\n',
          b'{"a": 1, "a": 2}', b'{"x": 1e-5, "y": 1E+3, "z": -0.0, "w": 12345678901234567890}', b'{"s": "caf\xc3\xa9 \\u00e9 \\ud83d\\ude00 \\n"}',
          b'{"a": {"b": [1, {"c": null}]}}', b'\n{"a": 1}\n',
          # malformed
          b'', b'\n', b'{', b'{"a": 1', b'{"a": 1}}', b'{"a": 1} {"b": 2}', b"{'a': 1}", b'{"a": }', b'{a: 1}',
          b'{"a": 1,}', b'[1, 2,]', b'not json', b'\xff\xfe', b'{"a": "\xff"}', b'{"a": "\\x"}', b'{"a": "line\nbreak"}',
          b'{"a": 01}', b'{"a": .5}', b'{"a": 1.}', b'{"a": +1}', b'\xef\xbb\xbf{"a": 1}', b'{"a": "\\ud800"}x', b'/* c */ {"a": 1}',
          b'{"a": tru}']
    P["decode_json_frame"] = [{"hex": r.hex(), **run(decode_json_frame, r)} for r in dj]
    # Python accepts a STATUS that does not fit an int; the C++ port throws ProtocolError (checked, not compared)
    P["decode_ascii_telemetry_python_only"] = [
        {"hex": r.hex(), **run(decode_ascii_telemetry, r)}
        for r in (b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=99999999999999999999\n",
                  b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=2147483648\n")]
    # the C++ parser has no NaN / Infinity tokens, so Python-only successes are listed apart and not compared
    P["decode_json_python_only"] = [{"hex": r.hex(), **run(decode_json_frame, r)}
                                    for r in (b'{"a": NaN}', b'{"a": Infinity}', b'{"a": -Infinity}', b'{"a": 1e400}')]
    return P


# ------------------------------------------------------------------ VirtualBench (noise off)
def run_ops(params, ops):
    b = quiet_bench(**params)
    results = []
    for op in ops:
        kind = op["op"]
        try:
            if kind == "connect":
                r = b.connect()
            elif kind == "disconnect":
                r = b.disconnect()
            elif kind == "command":
                r = b.command_duty(op["duty"], u_bus=op["u_bus"]) if "u_bus" in op else b.command_duty(op["duty"])
            elif kind == "fault":
                r = b.inject_fault(op["type"])
            elif kind == "read":
                r = b.read_telemetry()
            else:
                raise AssertionError(kind)
            res = {"ok": enc(r)}
        except Exception as e:
            res = {"raises": type(e).__name__}
        res["state"] = enc({"duty": b._duty, "u_bus_source": b._u_bus_source, "motor_temp": b.motor_temp,
                            "connected": b._is_connected, "fault": b._fault_mode})
        results.append(res)
    return results


def bench_case(name, params, ops):
    return {"name": name, "params": enc(params), "ops": enc(ops), "results": run_ops(params, ops)}


def C(duty, u_bus=None):
    d = {"op": "command", "duty": duty}
    if u_bus is not None:
        d["u_bus"] = u_bus
    return d


R = {"op": "read"}
CONN = {"op": "connect"}


def sec_bench():
    cases = []
    duties = [0.0, 1e-5, 1e-4, 1.0001e-4, 2e-4, 0.001, 0.01, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 0.99, 1.0]
    ops = [CONN]
    for d in duties:
        ops += [C(d, 24.0), R, R, R]                    # repeated reads: the motor temperature settles
    cases.append(bench_case("default params, duty sweep, 3 reads each", {}, ops))
    for ub in (0.0, 5.0, 12.0, 24.0, 30.0, 48.0, 60.0):
        ops = [CONN]
        for d in (0.0, 0.2, 0.6, 1.0):
            ops += [C(d, ub), R, R]
        cases.append(bench_case(f"u_bus {ub}", {}, ops))
    # parameter variants: every knob moved
    variants = [dict(k_e=0.0106), dict(r_phase_20c=0.060), dict(r_phase_20c=0.12), dict(r_internal_pack=0.0),
                dict(r_internal_pack=0.3), dict(c_q=0.0050), dict(c_q=0.0150), dict(adc_bits=8), dict(adc_bits=16),
                dict(adc_bits=3), dict(v_full_scale=60.0, i_full_scale=100.0), dict(temp_ambient=-10.0),
                dict(temp_ambient=45.0), dict(k_e=0.02, r_phase_20c=0.2, c_q=0.01, r_internal_pack=0.01, adc_bits=10)]
    for v in variants:
        ops = [CONN]
        for d in (0.0, 0.15, 0.5, 0.85, 1.0):
            ops += [C(d, 24.0), R, R, R]
        cases.append(bench_case(f"variant {v}", v, ops))
    # input clamping and odd commands
    ops = [CONN, C(-0.5, 24.0), R, C(1.7, 24.0), R, C(NAN, 24.0), R, C(0.5), R, C(0.5, 12.0), R, C(INF, 24.0), R,
           C(-INF, 24.0), R, C(0.5, -5.0), R, C(0.5, 0.0), R]
    cases.append(bench_case("clamping, default u_bus, odd values", {}, ops))
    # a non-finite bus voltage raises when the value is digitised
    cases.append(bench_case("u_bus inf at rest", {}, [CONN, C(0.0, INF), R, C(0.0, 24.0), R]))
    cases.append(bench_case("u_bus inf running", {}, [CONN, C(0.5, INF), R, C(0.5, 24.0), R]))
    cases.append(bench_case("u_bus nan running (motor_temp turns nan)", {}, [CONN, C(0.5, NAN), R, C(0.5, 24.0), R, R]))
    cases.append(bench_case("u_bus nan at rest", {}, [CONN, C(0.0, NAN), R]))
    # connection handling
    cases.append(bench_case("read and command while disconnected", {},
                            [R, C(0.5, 24.0), CONN, C(0.5, 24.0), R, {"op": "disconnect"}, R, C(0.3), CONN, R, R]))
    cases.append(bench_case("disconnect parks the motor", {}, [CONN, C(0.8, 24.0), R, {"op": "disconnect"}, CONN, R, R]))
    # faults
    base = [CONN, C(0.5, 24.0), R]
    for ft in ("NONE", "OPEN_CIRCUIT", "OVER_TEMPERATURE", "STUCK_TACH", "open_circuit", "Stuck_Tach", "over_temperature",
               "none", "FOO", "", "OPEN CIRCUIT"):
        ops = base + [{"op": "fault", "type": ft}, R, R, C(0.9, 24.0), R, C(0.0, 24.0), R, {"op": "fault", "type": "NONE"}, R, R]
        cases.append(bench_case(f"fault {ft!r}", {}, ops))
    ops = [CONN, {"op": "fault", "type": "OPEN_CIRCUIT"}, C(0.0, 20.0), R, C(0.5, 33.3), R, {"op": "fault", "type": "NONE"}, R]
    cases.append(bench_case("open circuit reports the commanded bus", {}, ops))
    return cases


# ------------------------------------------------------------------ wire (captured from the real server)
def capture(mode, params, lines, port):
    """Send every line to a real SocketBenchServer, return what came back. A closed connection
    (the server thread died on a bad frame) is recorded as response None."""
    bench = quiet_bench(**params)
    server = SocketBenchServer(host="127.0.0.1", port=port, mode=mode, bench=bench)
    server.start()
    exchanges = []
    try:
        s = socket.create_connection(("127.0.0.1", port), timeout=3.0)
        for line in lines:
            if line == b"":                        # the server skips an empty line, no answer comes
                s.sendall(b"\n")
                exchanges.append({"request_hex": "", "response_hex": "", "closed": False, "raises": None})
                continue
            s.sendall(line + b"\n")
            buf = b""
            while b"\n" not in buf:
                chunk = s.recv(256)
                if not chunk:
                    break
                buf += chunk
            if b"\n" in buf:
                exchanges.append({"request_hex": line.hex(), "response_hex": buf.hex(), "closed": False, "raises": None})
            else:
                exchanges.append({"request_hex": line.hex(), "response_hex": None, "closed": True,
                                  "raises": server_error(mode, line)})
                break
        s.close()
    finally:
        server.stop()
    return {"mode": mode, "params": enc(params), "exchanges": exchanges}


def server_error(mode, line):
    """The exception the server thread died of, by running the first statements of its loop."""
    try:
        if mode == "ascii":
            cmd = decode_ascii_command(bytes(line + b"\n"))
        else:
            cmd = decode_json_frame(bytes(line + b"\n"))
        float(cmd["duty"])
        float(cmd.get("u_bus", 24.0))
    except Exception as e:
        return type(e).__name__
    return "unknown"


class FakeSock:
    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.sent = []

    def sendall(self, data):
        self.sent.append(data)

    def recv(self, n):
        return self.chunks.pop(0) if self.chunks else b""

    def close(self):
        pass


def sec_wire():
    W = {"exchanges": [], "extract_lines": [], "client_command": [], "client_read": []}
    port = 9971
    good_ascii = [b"SET:DUTY=0.4000,U_BUS=25.00", b"SET:DUTY=0.0000,U_BUS=24.00", b"SET:DUTY=1.0000,U_BUS=24.00",
                  b"SET:DUTY=0.5", b"SET:DUTY=0.2,U_BUS=48", b"SET:DUTY=1.5,U_BUS=24", b"", b"SET:DUTY=0.8,U_BUS=30.0",
                  b"SET:DUTY=0.0001,U_BUS=24", b"SET:DUTY=0.3000,U_BUS=0.0", b"SET:DUTY=0.6,U_BUS=24.00\r"]
    good_json = [b'{"duty": 0.4, "u_bus": 25.0}', b'{"duty": 0.0, "u_bus": 24.0}', b'{"duty": 1}', b'{"duty": 0.5}',
                 b'{"duty": 0.2, "u_bus": 48, "extra": "ignored"}', b'{"duty": 1.5, "u_bus": 24}', b'',
                 b'{"duty": true}', b'  {"duty": 0.7, "u_bus": 30.5}  ', b'{"duty": 0.9, "u_bus": 0}']
    sets = [("ascii", {}, good_ascii), ("json", {}, good_json),
            ("ascii", dict(k_e=0.0106, r_phase_20c=0.06, adc_bits=10), good_ascii[:5]),
            ("json", dict(r_internal_pack=0.0, c_q=0.005), good_json[:5]),
            ("ascii", {}, [b"SET:DUTY=0.5,U_BUS=24"]), ("json", {}, [b'{"duty": 0.5, "u_bus": 24}'])]
    for mode, params, lines in sets:
        W["exchanges"].append(capture(mode, params, lines, port))
        port += 1
    # fault status on the wire
    # (a fault is set on the bench before the server starts)
    # each bad request gets a fresh server: the Python server thread dies on the first bad frame
    bad_ascii = [b"INVALID:DATA", b"SET:DUTY=", b"SET:DUTY=abc", b"set:duty=0.5", b"SET:DUTY=0.5,U_BUS=", b"SET:DUTY=-1",
                 b"SET:DUTY=1.2.3", b"TLM:U_BUS=1,I_DC=1,RPM=1,TEMP_C=1,STATUS=0", b"SET:DUTY=0.5;U_BUS=24", b"x"]
    bad_json = [b"not json", b"{", b"[1, 2]", b"12", b'{"u_bus": 24}', b'{"duty": "abc"}', b'{"duty": null}',
                b'{"duty": [1]}', b"{'duty': 0.5}", b"null"]
    for mode, lines in (("ascii", bad_ascii), ("json", bad_json)):
        for line in lines:
            W["exchanges"].append(capture(mode, {}, [b"SET:DUTY=0.3,U_BUS=24" if mode == "ascii" else b'{"duty": 0.3}', line], port))
            port += 1

    # --- server line splitting: a copy of the buffer handling in SocketBenchServer._serve_loop
    def split(buffer):
        lines = []
        buffer = bytearray(buffer)
        while b"\n" in buffer:
            line, _, remaining = buffer.partition(b"\n")
            buffer = bytearray(remaining)
            if not line:
                continue
            lines.append(bytes(line))
        return lines, bytes(buffer)

    streams = [[b"abc\ndef\n"], [b"ab", b"c\nd", b"ef\n"], [b"\n\n\nx\n"], [b"x\r\ny\r\n"], [b"", b"abc"], [b"a\n\nb\n\n"],
               [b"SET:DUTY=0.5\nSET:DUTY=0.6\nSET:DUT", b"Y=0.7\n"], [b"\n"], [b"no newline yet", b" still none"],
               [b"a\x00b\nc\n"], [b"\xff\xfe\n\x80\n"]]
    for chunks in streams:
        buf, steps = b"", []
        for ch in chunks:
            buf += ch
            lines, buf = split(buf)
            steps.append({"chunk_hex": ch.hex(), "lines_hex": [l.hex() for l in lines], "rest_hex": buf.hex()})
        W["extract_lines"].append(steps)

    # --- client side, through the real SocketBenchClient with a fake socket
    for mode in ("ascii", "json"):
        for duty, ub in ((0.0, 24.0), (0.4, 25.0), (1.0, 24.0), (0.12345, 12.5), (0.5, 0.0), (1e-5, 59.9), (0.99999, 30.0),
                         (1.5, 24.0), (-0.1, 24.0), (NAN, 24.0), (0.5, -1.0), (0.3333333333333333, 24.000000001), (1.0, 1e16),
                         (0.5, 1e-7)):
            c = SocketBenchClient(mode=mode)
            c._sock = FakeSock([])
            res = run(lambda: (c.command_duty(duty, u_bus=ub), b"".join(c._sock.sent))[1])
            W["client_command"].append({"mode": mode, "duty": enc(duty), "u_bus": enc(ub), **res})

    tlm_ascii = [b"TLM:U_BUS=24.00,I_DC=1.234,RPM=5000.0,TEMP_C=30.0,STATUS=0\n", b"TLM:U_BUS=0.00,I_DC=0.000,RPM=0.0,TEMP_C=22.0,STATUS=1\n",
                 b"TLM:U_BUS=24.00,I_DC=-0.004,RPM=5000.0,TEMP_C=-3.5,STATUS=2\n", b"garbage\n", b"TLM:U_BUS=1,I_DC=1\n",
                 b"TLM:U_BUS=24.00,I_DC=1.234,RPM=5000.0,TEMP_C=30.0,STATUS=0\nTLM:U_BUS=99.00,I_DC=9.999,RPM=9999.0,TEMP_C=99.0,STATUS=2\n"]
    tlm_json = [b'{"u_bus": 24.0, "i_dc": 1.234, "rpm": 5000.0, "temp_c": 30.0, "status": 0}\n',
                b'{"u_bus": 0.0, "i_dc": 0.0, "rpm": 0.0, "temp_c": 22.0, "status": 1}\n',
                b'{"u_bus": 24, "i_dc": 1, "rpm": 5000, "temp_c": 30, "status": 2}\n', b"not json\n",
                b'{"u_bus": 24.0, "i_dc": 1.234, "rpm": 5000.0, "temp_c": 30.0, "status": 0}\n{"u_bus": 1.0}\n']
    for mode, items in (("ascii", tlm_ascii), ("json", tlm_json)):
        for raw in items:
            for split_at in (None, 7):                        # one chunk, or the line cut in two
                chunks = [raw] if split_at is None else [raw[:split_at], raw[split_at:]]
                c = SocketBenchClient(mode=mode)
                c._sock = FakeSock(chunks)
                W["client_read"].append({"mode": mode, "chunks_hex": [x.hex() for x in chunks], **run(c.read_telemetry)})
    return W


# ------------------------------------------------------------------ shadow
NOMINAL = {
    "cell": dict(chemistry="NMC", capacity_ah=3.0, r_internal=0.020, u_full=4.2, u_empty=3.0, i_max=35.0),
    "pack": dict(n_series=6, n_parallel=2, r_wiring=0.010),
    "inverter": dict(name="ESC", i_max=45.0, u_max=30.0, r_ds_on=0.005),
    "motor": dict(name="Motor", k_e=0.0106, R_phase=0.060, i_no_load=0.8, pole_pairs=7, i_max=35.0, v_max=26.0),
    "propeller": dict(name="10x4.5", diameter_in=10.0, pitch_in=4.5, c_t=0.10, c_q=0.0075),
    "supply": None,
}


def cfg_with(**over):
    c = json.loads(json.dumps(NOMINAL))
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(c.get(k), dict):
            c[k].update(v)
        else:
            c[k] = v
    return c


def build_model(cfg):
    cell = Cell_simple(**cfg["cell"])
    pack = Pack(cell, **cfg["pack"])
    pt = Powertrain(pack, Inverter(**cfg["inverter"]), Motor(**cfg["motor"]), Propeller(**cfg["propeller"]))
    if cfg["supply"]:
        pt.pack = Supply(cfg["supply"]["u_set"], cfg["supply"]["r_source"])
    return pt


def sec_shadow():
    S = {}
    # the dumped config must be the model bench_sil_demo builds
    a, b = make_nominal_powertrain(), build_model(NOMINAL)
    for d in (0.2, 0.7):
        assert a.solve_loaded(d) == b.solve_loaded(d), "NOMINAL does not match make_nominal_powertrain()"

    profiles = [[(2, 0.3), (1, 0.6)], [(4, 0.2), (4, 0.4), (4, 0.55), (4, 0.7), (4, 0.55), (4, 0.4), (4, 0.2), (2, 0.0)],
                [], [(0, 0.5), (2, 0.4)], [(0.5, 0.9), (0.5, 0.1)], [(1.25, 0.3), (0.75, 0.0), (2.5, 1.0)], [(3, 0.0)]]
    S["throttle_at"] = []
    for p in profiles:
        total = sum(d for d, _ in p)
        for t in sorted({-1.0, 0.0, 0.25, 0.5, 0.99, 1.0, 1.25, 2.0, 2.5, 2.9999, 3.0, 4.0, 4.5, 8.0, 12.0, 20.0, 28.0, 100.0,
                         total, total - 1e-9, total + 1e-9}):
            S["throttle_at"].append({"profile": p, "t": t, "out": throttle_at(p, t)})

    S["predict"] = []
    for cfg in (NOMINAL, cfg_with(supply={"u_set": 24.0, "r_source": 0.065}), cfg_with(cell={"soc": 0.3}),
                cfg_with(supply={"u_set": 12.0, "r_source": 0.2}, propeller={"c_q": 0.005})):
        for duty in (-0.1, 0.0, 5e-5, 1e-4, 1.0001e-4, 0.2, 0.5, 0.8, 1.0, 1.2):
            for rho in (None, 0.9):
                pt = build_model(cfg)
                S["predict"].append({"cfg": enc(cfg), "duty": duty, "rho": rho,
                                     **run(lambda: predict(pt, duty) if rho is None else predict(pt, duty, rho))})

    # --- runs
    runs = []
    S["grade"] = []
    GRADE_TOLERANCES = (None, {"i_dc": 0.05}, {"u_bus": 0.001, "i_dc": 0.5, "rpm": 0.2}, {})

    def add_run(name, cfg, profile, bench_params=None, fault=None, with_sleep=False, **opts):
        model = build_model(cfg)
        bench = quiet_bench(**(bench_params or {}))
        bench.connect()
        if fault:
            bench.inject_fault(fault)
        sleeps = []
        kw = dict(opts)
        kw["sleep"] = sleeps.append if with_sleep else None
        res = {}
        try:
            rows, reason = shadow_run(bench, model, profile, **kw)
            res["ok"] = {"rows": enc(rows), "reason": reason}
            for tol in GRADE_TOLERANCES:                    # grade() on the rows this run produced
                S["grade"].append({"run": name, "tolerances": tol, "rows": enc(rows), "out": enc(grade(rows, tol))})
        except Exception as e:
            res["raises"] = type(e).__name__
        runs.append({"name": name, "cfg": enc(cfg), "profile": profile, "bench_params": enc(bench_params or {}),
                     "fault": fault, "with_sleep": with_sleep, "opts": enc(opts), **res,
                     "bench_duty_after": bench._duty, "model_soc_after": model.pack.soc(), "sleep_calls": sleeps})

    sup = {"u_set": 24.0, "r_source": 0.065}
    add_run("test_shadow_loads: profile 2 s at 0.4", cfg_with(supply=sup), [(2, 0.4)])
    add_run("over-current aborts", cfg_with(supply=sup), [(10, 0.9)], i_limit=5.0)
    add_run("bias run", cfg_with(supply=sup), [(4, 0.3), (4, 0.5)])
    add_run("shadow_demo staircase", cfg_with(supply=sup),
            [(4, 0.2), (4, 0.4), (4, 0.55), (4, 0.7), (4, 0.55), (4, 0.4), (4, 0.2), (2, 0.0)])
    add_run("on a pack, drain", NOMINAL, [(6, 0.5), (4, 0.8)], drain=True)
    add_run("on a pack, no drain", NOMINAL, [(6, 0.5), (4, 0.8)])
    add_run("drain long run", cfg_with(cell={"soc": 0.5}), [(60, 0.6)], drain=True, dt=2.0)
    add_run("duty gain 0.9", cfg_with(supply=sup), [(4, 0.5), (4, 1.0)], duty_gain=0.9)
    add_run("duty gain 1.1", cfg_with(supply=sup), [(4, 0.5), (4, 0.8)], duty_gain=1.1)
    add_run("duty gain 1.5 hits full throttle and the model refuses", cfg_with(supply=sup), [(6, 0.9), (4, 1.0)], duty_gain=1.5)
    add_run("dt 0.25, max_step 0.05", cfg_with(supply=sup), [(2, 0.5)], dt=0.25, max_step=0.05)
    add_run("dt 1.0, max_step 0.5, u_bus 20", cfg_with(supply={"u_set": 20.0, "r_source": 0.065}), [(5, 0.8)], dt=1.0, max_step=0.5, u_bus=20.0)
    add_run("max_step 1.0 steps straight up", cfg_with(supply=sup), [(2, 1.0)], max_step=1.0)
    add_run("throttle steps down at once", cfg_with(supply=sup), [(3, 0.8), (3, 0.0), (2, 0.4)], max_step=1.0)
    add_run("empty profile", cfg_with(supply=sup), [])
    add_run("zero-length segments", cfg_with(supply=sup), [(0, 0.5), (0, 0.9)])
    add_run("fault flag 1 open circuit", cfg_with(supply=sup), [(3, 0.4)], fault="OPEN_CIRCUIT")
    add_run("fault flag 2 stuck tach", cfg_with(supply=sup), [(3, 0.4)], fault="STUCK_TACH")
    add_run("fault flag 2 over temperature", cfg_with(supply=sup), [(3, 0.4)], fault="OVER_TEMPERATURE")
    add_run("unknown fault text flags 2", cfg_with(supply=sup), [(3, 0.4)], fault="FOO")
    add_run("i_limit large, never trips", cfg_with(supply=sup), [(3, 0.3)], i_limit=1000.0)
    add_run("i_limit 2.5", cfg_with(supply=sup), [(6, 0.6)], i_limit=2.5)
    add_run("wait callback is called every tick", cfg_with(supply=sup), [(3, 0.4)], with_sleep=True)
    add_run("wait callback with dt 0.2", cfg_with(supply=sup), [(1, 0.4)], with_sleep=True, dt=0.2)
    add_run("wait callback, run aborted early", cfg_with(supply=sup), [(10, 0.9)], with_sleep=True, i_limit=5.0)
    add_run("bench params offset, soc 0.3", cfg_with(cell={"soc": 0.3}), [(4, 0.5)],
            bench_params=dict(k_e=0.0106, r_phase_20c=0.06, r_internal_pack=0.02, c_q=0.0075), drain=True)
    add_run("light propeller on both sides", cfg_with(supply=sup, propeller={"c_q": 0.005}), [(4, 0.6)],
            bench_params=dict(c_q=0.005))
    add_run("float throttle 0.0001 is parked", cfg_with(supply=sup), [(2, 0.0001), (2, 0.00011)], max_step=1.0)
    S["runs"] = runs

    # --- summary(), on synthetic rows
    rng = random.Random(3)

    def vrow(point, signal, error, verdict):
        return {"point": point, "signal": signal, "error": error, "verdict": verdict}

    sets = {
        "empty": [],
        "one row": [vrow("P1", "i_dc", 1.5, "PASS")],
        "identical errors": [vrow(f"P{i}", "i_dc", 0.5, "PASS") for i in range(5)],
        "zero errors": [vrow(f"P{i}", "rpm", 0.0, "PASS") for i in range(4)],
        "tied worst": [vrow("P1", "i_dc", 2.0, "FAIL"), vrow("P2", "i_dc", -2.0, "FAIL"), vrow("P3", "i_dc", 1.0, "PASS")],
        "bias": [vrow(f"P{i}", "i_dc", 1.0 + 0.01 * i, "FAIL") for i in range(8)],
        "scatter": [vrow(f"P{i}", "u_bus", (-1) ** i * (0.4 + 0.1 * i), "PASS") for i in range(8)],
        "missing": [vrow("P1", "i_dc", None, "MISSING_POINT"), vrow("P2", "i_dc", None, "MISSING_SIGNAL"),
                    vrow("P3", "rpm", None, "NOT_PREDICTED"), vrow("P4", "rpm", 1.0, "PASS")],
        "only missing": [vrow("P1", "i_dc", None, "MISSING_POINT")],
        "two signals": [vrow("P1", "temp_c", 1.0, "PASS"), vrow("P1", "i_dc", 2.0, "FAIL"), vrow("P2", "temp_c", -1.0, "PASS"),
                        vrow("P2", "i_dc", 2.5, "FAIL")],
        "huge and tiny": [vrow("P1", "x", 1e12, "FAIL"), vrow("P2", "x", 1e-12, "PASS"), vrow("P3", "x", -1e12 + 1.0, "FAIL")],
        "random 200": [vrow(f"P{i}", rng.choice(("a", "b", "c")), rng.gauss(0.3, 1.0), rng.choice(("PASS", "FAIL"))) for i in range(200)],
        "random 2000 with bias": [vrow(f"P{i}", "s", rng.gauss(5.0, 0.5), "FAIL") for i in range(2000)],
    }
    S["summary"] = []
    for name, rows in sets.items():
        for ratio in (1.0, 0.5, 2.0):
            S["summary"].append({"name": name, "bias_ratio": ratio, "rows": enc(rows), "out": enc(summary(rows, ratio))})
    return S


def main():
    golden = {
        "meta": {"note": "written by tests/golden/dump_hardware.py; do not edit by hand",
                 "numpy": np.__version__, "python": sys.version.split()[0]},
        "pyformat": sec_pyformat(),
        "protocol": sec_protocol(),
        "bench": sec_bench(),
        "wire": sec_wire(),
        "shadow": sec_shadow(),
    }
    OUT.write_text(json.dumps(golden, separators=(",", ":")), encoding="utf-8")
    print(f"wrote {OUT} ({OUT.stat().st_size} bytes)")
    for k, v in golden.items():
        n = len(v) if hasattr(v, "__len__") else 1
        print(f"  {k:12s} {n}")


if __name__ == "__main__":
    main()

"""Real vs simulated, overlaid. The program drives the throttle, AETHER predicts.

    python -m aether.analysis.shadow_demo                    virtual bench (no hardware)
    python -m aether.analysis.shadow_demo --host 192.168.1.50 --port 8888
                                                             a real rig behind the bench server

Writes results/shadow_run.csv and results/shadow_run.png.
Bench rules apply: motor clamped, NO propeller, fan or brake load, under 60 V.
"""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt

from aether.analysis.bench_sil_demo import make_nominal_powertrain
from aether.hardware import SocketBenchClient, VirtualBench
from aether.hardware.shadow import SIGNALS, grade, shadow_run
from aether.model.supply import Supply

RESULTS = Path(__file__).parent.parent / "results"
# a staircase up and down: exposes thermal drift between the two passes
PROFILE = [(4, 0.2), (4, 0.4), (4, 0.55), (4, 0.7), (4, 0.55), (4, 0.4), (4, 0.2), (2, 0.0)]
UNITS = {"u_bus": "V", "i_dc": "A", "rpm": "rpm"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host")
    ap.add_argument("--port", type=int, default=8888)
    ap.add_argument("--u-bus", type=float, default=24.0)
    ap.add_argument("--r-source", type=float, default=0.065, help="supply + leads, ohm (measure it)")
    ap.add_argument("--i-limit", type=float, default=30.0)
    a = ap.parse_args()

    bench = SocketBenchClient(a.host, a.port) if a.host else VirtualBench()
    model = make_nominal_powertrain()
    model.pack = Supply(a.u_bus, a.r_source)          # config A: bench supply, no pack
    bench.connect()
    try:
        rows, why = shadow_run(bench, model, PROFILE, u_bus=a.u_bus, i_limit=a.i_limit,
                               sleep=None if not a.host else __import__("time").sleep)
    finally:
        bench.disconnect()

    RESULTS.mkdir(exist_ok=True)
    with open(RESULTS / "shadow_run.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

    g = grade(rows)
    t = [r["t"] for r in rows]
    fig, axs = plt.subplots(len(SIGNALS) + 1, 1, sharex=True, figsize=(9, 8))
    axs[0].step(t, [r["throttle"] for r in rows], where="post", color="k")
    axs[0].set_ylabel("throttle")
    axs[0].set_title(f"{'virtual bench' if not a.host else a.host}: real vs AETHER ({why})")
    for ax, s in zip(axs[1:], SIGNALS):
        ax.plot(t, [r["real_" + s] for r in rows], ".", label="real (bench)")
        ax.plot(t, [r["sim_" + s] for r in rows], "-", label="simulated (AETHER)")
        b = g["by_signal"].get(s)
        if b:
            ax.text(0.01, 0.92, f"bias {b['mean_error']:+.3g} {UNITS[s]}, scatter {b['spread']:.3g}, "
                    f"{'SYSTEMATIC' if b['systematic'] else 'noise'}", transform=ax.transAxes, va="top")
        ax.set_ylabel(f"{s} [{UNITS[s]}]")
        ax.legend(loc="best", fontsize=8)
    axs[-1].set_xlabel("t [s]")
    fig.tight_layout()
    fig.savefig(RESULTS / "shadow_run.png", dpi=110)

    print(f"run: {why}, {len(rows)} samples, verdict {g['verdict']}")
    for s, b in g["by_signal"].items():
        print(f"  {s:6s} bias {b['mean_error']:+9.3f}  scatter {b['spread']:8.3f}  "
              f"fails {b['n_fail']}/{b['n']}  {'SYSTEMATIC: a parameter is off' if b['systematic'] else 'noise'}")


if __name__ == "__main__":
    main()

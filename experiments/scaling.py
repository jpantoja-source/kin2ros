#!/usr/bin/env python3
"""
Scaling of the generation time with the wheel count n (stress test, no ROS needed).

The layouts are synthetic: n wheels placed on the axle line of the heterogeneous
configuration. They exercise the generator, they are not physical robots.
Writes results/scaling_rows.tex and prints a least-squares fit t = a + b*n.

    python3 experiments/scaling.py --runs 15
"""
import argparse
import copy
import os
import statistics as st
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from kin2ros_generator.config_loader import load_config            # noqa: E402
from kin2ros_generator.kinematics import Wheel                     # noqa: E402
from kin2ros_generator.pipeline import generate_package            # noqa: E402
import math                                                        # noqa: E402


def synthetic(base, n, roller):
    """n fixed wheels on the rear axle line; with roller=True every second wheel is a
    9-roller wheel (alpha = 45 deg) on the front axle line (heterogeneous layout)."""
    cfg = copy.deepcopy(base)
    ws = []
    for i in range(n):
        is_roller = roller and i % 2 == 1
        ws.append(Wheel(name=f"w{i}", x=0.25 if is_roller else -0.25, y=(0.2 if i % 4 < 2 else -0.2),
                        radius=0.08, wheel_type="roller" if is_roller else "fixed", beta=0.0,
                        steer_actuated=False, steering_group=None,
                        alpha=math.radians(45.0 if is_roller else 0.0), num_rollers=9))
    cfg.wheels = ws
    return cfg


def measure(cfg, runs):
    ts = []
    for _ in range(runs):
        with tempfile.TemporaryDirectory() as out:
            ts.append(generate_package(cfg, out).elapsed_seconds * 1e3)
    return st.mean(ts), st.stdev(ts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=15)
    ap.add_argument("--outdir", default="results")
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    base = load_config(os.path.join(ROOT, "configs", "heterogeneous.yaml"))
    rows, xs, ys = [], [], []
    for n in (4, 16, 64, 256):
        mf = measure(synthetic(base, n, False), a.runs)
        mr = measure(synthetic(base, n, True), a.runs) if n <= 64 else None
        xs.append(n); ys.append(mf[0])
        r = "--" if mr is None else f"${mr[0]:.1f}\\pm{mr[1]:.1f}$"
        rows.append(f"{n} & ${mf[0]:.1f}\\pm{mf[1]:.1f}$ & {r} \\\\")
        print(f"n={n:4d} fixed {mf[0]:7.2f}+-{mf[1]:5.2f} ms   roller(k=9) {'--' if mr is None else round(mr[0],2)}")
    mx, my = st.mean(xs), st.mean(ys)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sum((x - mx) ** 2 for x in xs)
    print(f"fit (fixed wheels): t = {my - b * mx:.2f} ms + {b:.3f} ms * n")
    open(os.path.join(a.outdir, "scaling_rows.tex"), "w").write("\n".join(rows) + "\n")
    # slope and intercept quoted in the text of the article, from the same measurement
    open(os.path.join(a.outdir, "numbers_scaling.tex"), "w").write(
        f"\\newcommand{{\\SCALINGSLOPE}}{{\\SI{{{b:.2f}}}{{\\milli\\second}}}}\n"
        f"\\newcommand{{\\SCALINGINTERCEPT}}{{\\SI{{{my - b * mx:.1f}}}{{\\milli\\second}}}}\n")


if __name__ == "__main__":
    main()

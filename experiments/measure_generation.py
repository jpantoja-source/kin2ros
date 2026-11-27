#!/usr/bin/env python3
"""
Measure generation time, file count, TF frames and static validation of the four
configurations on THIS machine (no ROS needed). Writes results/gen_rows.tex.

    python3 experiments/measure_generation.py --runs 30
"""
import argparse
import glob
import json
import os
import statistics as st
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from kin2ros_generator.config_loader import load_config            # noqa: E402
from kin2ros_generator.pipeline import generate_package            # noqa: E402
from kin2ros_generator.validate import validate_package            # noqa: E402

META = {"differential": ("Differential", "$(2,0)$", "\\texttt{diff\\_drive\\_controller}; RPP, NavFn"),
        "mecanum": ("Mecanum", "$(3,0)$", "\\texttt{mecanum\\_drive\\_controller}; MPPI, NavFn"),
        "ackermann": ("Ackermann", "$(1,1)$", "\\texttt{ackermann\\_steering\\_controller}; RPP$^{*}$, Smac"),
        "heterogeneous": ("Heterogeneous", "$(2,0)$", "\\texttt{forward\\_command\\_controller}$^\\dagger$; RPP, NavFn"),
        "omni3": ("Three-wheel omni", "$(3,0)$", "\\texttt{forward\\_command\\_controller}$^\\dagger$; MPPI, NavFn"),
        "tricycle": ("Tricycle", "$(1,1)$", "\\texttt{tricycle\\_steering\\_controller}; RPP$^{*}$, Smac")}
PATHS = {"omni3": "extra/omni3.yaml", "tricycle": "extra/tricycle.yaml"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs", type=int, default=30)
    ap.add_argument("--outdir", default="results")
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    lines, means = [], []
    for key in META:
        cfg = load_config(os.path.join(ROOT, "configs", PATHS.get(key, f"{key}.yaml")))
        times = []
        for _ in range(a.runs):
            with tempfile.TemporaryDirectory() as out:
                rep = generate_package(cfg, out)
                times.append(rep.elapsed_seconds * 1e3)
        with tempfile.TemporaryDirectory() as out:
            rep = generate_package(cfg, out)
            pkg = os.path.join(out, f"{cfg.name}_description")
            res = validate_package(pkg)
            frames = len(json.load(open(os.path.join(pkg, "config", "expected_tf_tree.json")))["frames"])
        name, kappa, ctrl = META[key]
        means.append(st.mean(times))
        lines.append(f"{name} & {kappa} & {ctrl} & ${st.mean(times):.1f}\\pm{st.stdev(times):.1f}$ & "
                     f"{len(rep.files_written)} & {frames} & {res['passed']}/{res['total']} \\\\")
        print(f"{key:14s} {st.mean(times):6.2f} +- {st.stdev(times):5.2f} ms  files={len(rep.files_written)} "
              f"frames={frames} checks={res['passed']}/{res['total']}")
    open(os.path.join(a.outdir, "gen_rows.tex"), "w").write("\n".join(lines) + "\n")
    # numbers quoted in the text of the article, from the same measurement
    open(os.path.join(a.outdir, "numbers_generation.tex"), "w").write(
        f"\\newcommand{{\\GENTIMEMIN}}{{{min(means):.0f}}}\n"
        f"\\newcommand{{\\GENTIMEMAX}}{{{max(means):.0f}}}\n")
    print(f"wrote {a.outdir}/gen_rows.tex and numbers_generation.tex")


if __name__ == "__main__":
    main()

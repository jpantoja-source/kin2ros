#!/usr/bin/env python3
"""
Aggregate the CSV files of nav_experiment.py into LaTeX rows for the article
and a plain-text summary. Pure Python (no ROS needed).

    python3 experiments/aggregate_results.py results/*.csv --goals experiments/goals.yaml --outdir results

Writes  <outdir>/goal_rows.tex  (table of goals)  and  <outdir>/nav_rows.tex  (table of results).
The article loads them with \\IfFileExists{...}{\\input{...}}{...}.
"""
import argparse
import csv
import math
import os
import statistics as st
from collections import defaultdict

import yaml

MIN_PLAN_FOR_RATIO = 0.5   # [m]
ORDER = ["differential", "mecanum", "ackermann", "heterogeneous", "omni3", "tricycle",
         "ackermann_reverse"]
MAIN = ["differential", "mecanum", "ackermann", "heterogeneous"]
NAMES = {"differential": "Differential", "mecanum": "Mecanum",
         "ackermann": "Ackermann", "heterogeneous": "Heterogeneous",
         "omni3": "Three-wheel omni", "tricycle": "Tricycle",
         "ackermann_reverse": "Ackermann (free reversing)"}


def read_rows(paths):
    """Rows grouped by the name of the CSV file (ackermann_reverse.csv is kept apart
    from ackermann.csv although both carry arch=ackermann; a prefix gt_ is ignored)."""
    rows = defaultdict(list)
    for p in paths:
        key = os.path.splitext(os.path.basename(p))[0]
        key = key[3:] if key.startswith("gt_") else key
        with open(p, newline="") as fh:
            for r in csv.DictReader(fh):
                rows[key if key in NAMES else r["arch"]].append(r)
    return rows


def f(x):
    try:
        v = float(x)
        return v if not math.isnan(v) else None
    except (TypeError, ValueError):
        return None


def mean_sd(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return None
    return st.mean(vals), (st.stdev(vals) if len(vals) > 1 else 0.0)


def fmt(ms, digits=1):
    if ms is None:
        return "--"
    return f"${ms[0]:.{digits}f}\\pm{ms[1]:.{digits}f}$"


def summarize(rows):
    n = len(rows)
    ok = [r for r in rows if r["success"] == "1"]
    return {
        "runs": n,
        "success": 100.0 * len(ok) / n if n else 0.0,
        "time": mean_sd([f(r["time_s"]) for r in ok]),
        # The ratio is undefined for a goal reached by turning in place
        # (plan of a few centimetres, no path driven): those runs are left out.
        "ratio": mean_sd([f(r["path_ratio"]) for r in ok
                          if (f(r["plan_m"]) or 0.0) >= MIN_PLAN_FOR_RATIO]),
        "collisions": sum(int(r["collisions"]) for r in rows),
        "rec": sum(int(r["recoveries"]) for r in rows),
        "xy": mean_sd([f(r["xy_err_m"]) for r in ok]),
        "yaw": mean_sd([f(r["yaw_err_rad"]) for r in ok]),
        # Ground-truth columns (nav_experiment.py with the Gazebo pose bridge).
        # None when the CSV comes from an older run without them.
        "contacts": (sum(int(r["contacts"]) for r in rows)
                     if rows and "contacts" in rows[0] else None),
        "clearance": (min(f(r["min_clearance_m"]) for r in rows
                          if f(r.get("min_clearance_m")) is not None)
                      if rows and "min_clearance_m" in rows[0] else None),
        "gt_xy": mean_sd([f(r.get("gt_xy_err_m")) for r in ok]),
    }


def nav_rows_tex(by_arch):
    lines = []
    for a in MAIN:
        if a not in by_arch:
            continue
        s = summarize(by_arch[a])
        # columns of the article table: proximity events (LiDAR) and recoveries;
        # ground-truth contacts go to gt_rows.tex (--gt)
        lines.append(f"{NAMES[a]} & {s['runs']} & {s['success']:.0f} & {fmt(s['time'])} & "
                     f"{fmt(s['ratio'], 2)} & {fmt(s['xy'], 2)} & {fmt(s['yaw'], 2)} & "
                     f"{s['collisions']} & {s['rec']} \\\\")
    return "\n".join(lines) + "\n"


def goal_rows_tex(goals):
    out = []
    for g in goals:
        purpose = g["purpose"].replace("_", "\\_").replace("%", "\\%")
        out.append(f"{g['id']} & {g['x']:.2f} & {g['y']:.2f} & {g['yaw']:.2f} & {purpose} \\\\")
    return "\n".join(out) + "\n"


def gt_tables(by_arch, outdir):
    """Rows and quoted numbers of the ground-truth table (CSV files with the
    contact and clearance columns)."""
    lines, runs, contacts, clear, n_arch, succ = [], 0, 0, [], 0, 0
    for a in ORDER:
        rows = by_arch.get(a)
        if not rows or "contacts" not in rows[0]:
            continue
        sm = summarize(rows)
        n_arch += 1
        runs += sm["runs"]
        succ += sum(r["success"] == "1" for r in rows)
        contacts += sm["contacts"]
        clear.append(sm["clearance"])
        lines.append(f"{NAMES[a]} & {sm['runs']} & {sm['success']:.0f} & {fmt(sm['time'])} & "
                     f"{fmt(sm['ratio'], 2)} & {fmt(sm['gt_xy'], 2)} & {sm['contacts']} & "
                     f"{sm['clearance']:.2f} & {sm['rec']} \\\\")
    if not lines:
        return
    open(os.path.join(outdir, "gt_rows.tex"), "w").write("\n".join(lines) + "\n")
    with open(os.path.join(outdir, "numbers_groundtruth.tex"), "w") as f:
        f.write(f"\\newcommand{{\\GTRUNS}}{{{runs}}}\n")
        f.write(f"\\newcommand{{\\GTSUCC}}{{{succ}}}\n")
        f.write(f"\\newcommand{{\\GTARCH}}{{{n_arch}}}\n")
        f.write(f"\\newcommand{{\\GTCONTACTS}}{{{contacts}}}\n")
        f.write(f"\\newcommand{{\\GTMINCLEAR}}{{{min(clear):.2f}}}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--gt", action="store_true",
                    help="the CSV files are ground-truth runs: write gt_rows.tex instead")
    ap.add_argument("--goals", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "goals.yaml"))
    ap.add_argument("--outdir", default="results")
    a = ap.parse_args()
    os.makedirs(a.outdir, exist_ok=True)
    by_arch = read_rows(a.csv)
    if a.gt:
        gt_tables(by_arch, a.outdir)
        for arch in ORDER:
            if arch in by_arch:
                sm = summarize(by_arch[arch])
                print(f"{arch:18s} runs {sm['runs']:3d} succ {sm['success']:5.1f} contacts {sm['contacts']} "
                      f"clear {sm['clearance']} gt_xy {sm['gt_xy']}")
        return
    goals = yaml.safe_load(open(a.goals))["goals"]
    open(os.path.join(a.outdir, "nav_rows.tex"), "w").write(nav_rows_tex(by_arch))
    open(os.path.join(a.outdir, "goal_rows.tex"), "w").write(goal_rows_tex(goals))
    print(f"{'arch':18s} runs  succ%  time[s]        path/plan   prox  contact clear[m] recov  xy_err[m]  yaw_err[rad]")
    for arch in ORDER:
        if arch in by_arch:
            s = summarize(by_arch[arch])
            t = "--" if s["time"] is None else f"{s['time'][0]:.1f}+-{s['time'][1]:.1f}"
            r = "--" if s["ratio"] is None else f"{s['ratio'][0]:.2f}+-{s['ratio'][1]:.2f}"
            x = "--" if s["xy"] is None else f"{s['xy'][0]:.3f}"
            y = "--" if s["yaw"] is None else f"{s['yaw'][0]:.3f}"
            c = "--" if s["contacts"] is None else str(s["contacts"])
            cl = "--" if s["clearance"] is None else f"{s['clearance']:.3f}"
            print(f"{arch:18s} {s['runs']:4d} {s['success']:6.1f}  {t:13s} {r:11s} {s['collisions']:5d} {c:>7s} {cl:>8s} {s['rec']:6d}  {x:9s}  {y}")
    # per-goal breakdown
    print("\nper-goal success (%):")
    for arch in ORDER:
        if arch not in by_arch:
            continue
        per = defaultdict(list)
        for r in by_arch[arch]:
            per[r["goal"]].append(int(r["success"]))
        print(f"  {arch:18s}", "  ".join(f"{g['id']}:{100*sum(per[g['id']])/len(per[g['id']]):.0f}"
                                         for g in goals if per[g['id']]))
    print(f"\nwrote {a.outdir}/nav_rows.tex and {a.outdir}/goal_rows.tex")


if __name__ == "__main__":
    main()

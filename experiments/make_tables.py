#!/usr/bin/env python3
"""LaTeX rows of the mutation, third-party and parameter tables of the article.

    python3 experiments/make_tables.py --results results --outdir results

Reads results/mutation_summary.json (revised checks),
results/mutation_summary_v0.1_checks.json (checks of version 0.1, optional),
results/third_party.json and results/parameter_dependency.json.
"""
import argparse
import collections
import json
import os

CATS = ["frames", "topics", "joints and interfaces", "geometry and ranges", "initial pose",
        "motion model and platform behavior", "plugin ids and references", "tuning"]
LABEL = {"frames": "Frames", "topics": "Topics", "joints and interfaces": "Joints, interfaces",
         "geometry and ranges": "Geometry, ranges", "initial pose": "Initial pose",
         "motion model and platform behavior": "Motion model, platform behavior",
         "plugin ids and references": "Plugin and block names", "tuning": "Tuning"}
CASE = {"differential": "Differential", "mecanum": "Mecanum", "ackermann": "Ackermann",
        "heterogeneous": "Heterogeneous", "omni3": "Three-wheel omni", "tricycle": "Tricycle"}


def counts(rows, cat):
    rs = [r for r in rows if r["category"] == cat]
    return len(rs), collections.Counter(r["outcome"] for r in rs)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--results", default="results")
    ap.add_argument("--outdir", default="results")
    a = ap.parse_args()
    R = lambda f: os.path.join(a.results, f)  # noqa: E731
    new = json.load(open(R("mutation_summary.json")))
    old = json.load(open(R("mutation_summary_v0.1_checks.json"))) if os.path.exists(
        R("mutation_summary_v0.1_checks.json")) else None
    lines = []
    tot = collections.Counter()
    for cat in CATS:
        n, c = counts(new["C"], cat)
        o = counts(old["C"], cat)[1] if old else collections.Counter()
        cells = [LABEL[cat], str(n)]
        miss = (lambda x: "--") if cat == "tuning" else (lambda x: str(x))
        if old:
            cells += [str(o["detected"]), miss(o["missed"])]
        cells += [str(c["detected"]), miss(c["missed"]),
                  miss(c["admissible"]), miss(c["loud"])]
        lines.append(" & ".join(cells) + r" \\")
        if cat != "tuning":
            tot["n"] += n
            for k in ("detected", "missed", "admissible", "loud"):
                tot[k] += c[k]
                tot["o_" + k] += o[k]
    lines.insert(len(CATS) - 1, r"\midrule")
    open(os.path.join(a.outdir, "mutation_rows.tex"), "w").write("\n".join(lines) + "\n")

    kin = []
    oldD = {r["id"]: r for r in old["D"]} if old else {}
    for r in new["D"]:
        o = oldD.get(r["id"])
        ov = "--" if o is None else ("yes" if o["detected"] else "no")
        fault = r["fault"].replace("%", "\\%").replace("45 deg", "45$^\\circ$")
        kin.append(f"{r['id']} & {CASE[r['case']]} & {fault} & {ov} & "
                   f"{'yes' if r['detected'] else 'no'} \\\\")
    open(os.path.join(a.outdir, "kinematic_rows.tex"), "w").write("\n".join(kin) + "\n")

    A, B = new["A"], new["B"]
    K = [r for r in new["D"] if r["id"].startswith("K")]
    nums = {
        "MUTRANDOM": A["generated"], "MUTRANDOMFP": A["false_positive"], "MUTREJECTED": A["rejected"],
        "MUTREWRITES": B["variants"], "MUTREWRITESFP": B["false_positive"],
        "MUTTOTAL": len(new["C"]), "MUTSHARED": tot["n"],
        "MUTDET": tot["detected"], "MUTMISS": tot["missed"], "MUTADM": tot["admissible"],
        "MUTLOUD": tot["loud"], "MUTTUNING": counts(new["C"], "tuning")[0],
        "MUTTUNINGFLAG": counts(new["C"], "tuning")[1]["detected"],
        "MUTOLDDET": tot["o_detected"], "MUTOLDMISS": tot["o_missed"],
        "KINDET": sum(r["detected"] for r in K), "KINTOTAL": len(K),
        "KINOLDDET": sum(oldD[r["id"]]["detected"] for r in K if r["id"] in oldD),
    }
    with open(os.path.join(a.outdir, "numbers_mutation.tex"), "w") as f:
        for k, v in nums.items():
            f.write(f"\\newcommand{{\\{k}}}{{{v}}}\n")

    if os.path.exists(R("parameter_dependency.json")):
        d = json.load(open(R("parameter_dependency.json")))
        rows = []
        for c in CASE:
            if c in d:
                x = d[c]
                rows.append(f"{CASE[c]} & {x['input_entries']} & {x['inputs']} & {x['params']} & "
                            f"{x.get('geometric', 0)} & {x.get('structural', 0)} & {x.get('constant', 0)} \\\\")
        open(os.path.join(a.outdir, "param_rows.tex"), "w").write("\n".join(rows) + "\n")
        ex = d.get("explain", {}).get("by_node", {})
        with open(os.path.join(a.outdir, "numbers_params.tex"), "w") as f:
            def g(k):
                return ex.get(k, 0)
            f.write(f"\\newcommand{{\\PDREVPLANNER}}{{{g('nav2_params.yaml/reversing/planner_server')}}}\n")
            f.write(f"\\newcommand{{\\PDREVCOSTMAP}}{{{g('nav2_params.yaml/reversing/global_costmap')}}}\n")
            f.write(f"\\newcommand{{\\PDCONTROLLER}}{{{g('nav2_params.yaml/controller_server')}}}\n")
            f.write(f"\\newcommand{{\\PDPLANNER}}{{{g('nav2_params.yaml/planner_server')}}}\n")
            f.write(f"\\newcommand{{\\PDBEHAVIOR}}{{{-g('nav2_params.yaml/behavior_server')}}}\n")
            f.write(f"\\newcommand{{\\PDCONSTANT}}{{{d['differential'].get('constant', 0)}}}\n")
    print("tables written to", a.outdir)


if __name__ == "__main__":
    main()

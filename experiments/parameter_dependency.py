#!/usr/bin/env python3
"""Which generated parameters depend on the kinematic configuration?

For each case study, every numeric entry of the configuration file is
perturbed in turn (x -> 1.03 x, or 0.01 if x = 0) and the package is
generated again. A scalar parameter of controllers.yaml or nav2_params.yaml
is classified as

  geometric   its value changes under at least one perturbation;
  structural  it does not change under any perturbation, but it is absent
              or has another value in at least one other case study (it
              depends on kappa and the wheel topology);
  constant    same value in all case studies and under every perturbation
              (a default of the generator).

The script also lists, for each geometric parameter, the input entries that
move it, and explains the size difference between two cases (--explain).

Usage:
    python experiments/parameter_dependency.py [--outdir results] [--explain ackermann differential]
"""
import argparse
import collections
import copy
import json
import os
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from kin2ros_generator.config_loader import load_config  # noqa: E402
from kin2ros_generator.pipeline import generate_package  # noqa: E402

CASES = {
    "differential": "configs/differential.yaml",
    "mecanum": "configs/mecanum.yaml",
    "ackermann": "configs/ackermann.yaml",
    "heterogeneous": "configs/heterogeneous.yaml",
    "omni3": "configs/extra/omni3.yaml",
    "tricycle": "configs/extra/tricycle.yaml",
}
FILES = ("controllers.yaml", "nav2_params.yaml")


def leaves(node, path=()):
    if isinstance(node, dict):
        for k, v in node.items():
            yield from leaves(v, path + (str(k),))
    elif isinstance(node, list):
        for i, v in enumerate(node):
            yield from leaves(v, path + (f"[{i}]",))
    else:
        yield path, node


def params_of(cfg_dict):
    """Scalar parameters of the generated package for a configuration given
    as the parsed YAML of a configuration file."""
    with tempfile.TemporaryDirectory() as tmp:
        p = os.path.join(tmp, "k.yaml")
        yaml.safe_dump(cfg_dict, open(p, "w"))
        cfg = load_config(p)
        generate_package(cfg, tmp)
        pkg = os.path.join(tmp, f"{cfg.name}_description", "config")
        out = {}
        for f in FILES:
            data = yaml.safe_load(open(os.path.join(pkg, f)))
            # Counting rule of the size table of the article: every scalar
            # leaf, every element of a list, the footprint string as one.
            for path, v in leaves(data):
                out[(f,) + path] = v
        return out


def input_scalars(d, path=()):
    """Numeric entries of a configuration file (the input scalars)."""
    if isinstance(d, dict):
        for k, v in d.items():
            yield from input_scalars(v, path + (k,))
    elif isinstance(d, list):
        for i, v in enumerate(d):
            yield from input_scalars(v, path + (i,))
    elif isinstance(d, (int, float)) and not isinstance(d, bool):
        yield path, d


def set_in(d, path, v):
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = v


def name_of(cfg, path):
    if path[0] == "wheels":
        return f"{cfg['wheels'][path[1]]['name']}.{path[2]}"
    return ".".join(str(k) for k in path)


def analyse(case, base_cfg, base, others):
    moved = collections.defaultdict(set)
    rejected = []
    trials = []
    for path, v in input_scalars(base_cfg):
        d = copy.deepcopy(base_cfg)
        set_in(d, path, v * 1.03 if v else 0.01)
        trials.append((name_of(base_cfg, path), d))
    # Entries that a valid configuration can only change together (both
    # radii of an axle, all lengths): one perturbation per group.
    for attr in ("radius", "y", "x"):
        d = copy.deepcopy(base_cfg)
        for w in d["wheels"]:
            w[attr] = w[attr] * 1.03 if w[attr] else w[attr]
        trials.append((f"all wheels.{attr}", d))
    d = copy.deepcopy(base_cfg)
    for w in d["wheels"]:
        for attr in ("x", "y", "radius"):
            w[attr] *= 1.03
    for k, v in (d.get("chassis") or {}).items():
        if isinstance(v, (int, float)):
            d["chassis"][k] = v * 1.03
    trials.append(("all lengths", d))
    for label, d in trials:
        try:
            pert = params_of(d)
        except ValueError as exc:
            rejected.append((label, str(exc)[:120]))
            continue
        for k, val in base.items():
            if pert.get(k) != val:
                moved[k].add(label)
    cls = {}
    for k, val in base.items():
        if k in moved:
            cls[k] = "geometric"
        elif any(o.get(k, object()) != val for o in others):
            cls[k] = "structural"
        else:
            cls[k] = "constant"
    return cls, moved, rejected


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--outdir", default=os.path.join(ROOT, "results"))
    ap.add_argument("--explain", nargs=2, default=("ackermann", "differential"))
    a = ap.parse_args()
    cfgs = {c: yaml.safe_load(open(os.path.join(ROOT, p))) for c, p in CASES.items()}
    base = {c: params_of(cfgs[c]) for c in CASES}
    summary = {}
    print(f"{'case':14s} {'entries':>7s} {'numeric':>7s} {'params':>6s} {'geometric':>9s} {'structural':>10s} {'constant':>8s}")
    for c in CASES:
        others = [base[o] for o in CASES if o != c]
        cls, moved, rejected = analyse(c, cfgs[c], base[c], others)
        n = collections.Counter(cls.values())
        n_in = sum(1 for _ in input_scalars(cfgs[c]))
        n_entries = sum(1 for _ in leaves(cfgs[c]))
        summary[c] = {"input_entries": n_entries, "inputs": n_in, "params": len(cls), **n,
                      "geometric_params": {"/".join(k): sorted(v) for k, v in moved.items()},
                      "rejected_perturbations": rejected}
        print(f"{c:14s} {n_entries:7d} {n_in:7d} {len(cls):6d} {n['geometric']:9d} {n['structural']:10d} {n['constant']:8d}")
    # size difference between two cases, by top-level node
    x, y = a.explain
    def by_node(p):
        cnt = collections.Counter()
        for k in p:
            node = k[1] if k[1] != "controller_manager" else "controller_manager"
            if k[1] in ("reversing",):
                node = "reversing/" + k[2]
            cnt[(k[0], node)] += 1
        return cnt
    bx, by = by_node(base[x]), by_node(base[y])
    print(f"\nparameters of {x} minus {y}, by node:")
    diff = {}
    for node in sorted(set(bx) | set(by)):
        d = bx[node] - by[node]
        if d:
            diff["/".join(node)] = d
            print(f"   {'/'.join(node):60s} {d:+d}")
    print(f"   total {len(base[x]) - len(base[y]):+d}")
    summary["explain"] = {"cases": [x, y], "by_node": diff}
    json.dump(summary, open(os.path.join(a.outdir, "parameter_dependency.json"), "w"), indent=1)


if __name__ == "__main__":
    main()

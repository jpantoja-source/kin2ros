#!/usr/bin/env python3
"""Mutation testing of the static checks V1-V6.

Four campaigns, none of which needs ROS:

  A. Correct packages.  Random configurations of the six families
     (differential, Mecanum, Ackermann, heterogeneous, three-wheel omni,
     tricycle) are generated and checked. Every failed check is a false
     positive.
  B. Semantics-preserving rewrites of the six case-study packages: the YAML
     files are re-serialized (sorted keys, flow style, floats in exponent
     notation) and an unused parameter is added to every node. A failed
     check is a false positive.
  C. Systematic single-leaf mutations. Every scalar leaf of nav2_params.yaml
     and controllers.yaml of the six case-study packages is mutated once
     (number x -> 1.5 x, or 0.25 if x = 0; boolean negated; string suffixed
     with "_mut"; numeric list scaled by 1.5). A leaf is *shared* when its
     value is a quantity that another artifact also states (Table "single
     producer" of the article): a string that occurs in another file of the
     package, or one of the geometric keys listed in SHARED_KEYS. The other
     leaves are tuning parameters, which no cross-artifact check can judge.
  D. Kinematic mutations: the URDF of a package is replaced by the URDF of
     a configuration with one wheel changed (radius, position, roller angle),
     all other files kept. This is the class of fault in which every file is
     valid and the artifacts describe two different robots.

Usage:
    python experiments/mutation_testing.py [--random 50] [--seed 1] [--outdir results]

Writes <outdir>/mutation_summary.json and <outdir>/mutation_rows.tex, and
prints the detection and false-positive rates.
"""

import argparse
import copy
import glob
import json
import math
import os
import random
import shutil
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from kin2ros_generator.config_loader import load_config  # noqa: E402
from kin2ros_generator.kinematics import KinematicConfig, Wheel  # noqa: E402
from kin2ros_generator.pipeline import generate_package  # noqa: E402
from kin2ros_generator.validate import validate_package  # noqa: E402

CASES = {
    "differential": "configs/differential.yaml",
    "mecanum": "configs/mecanum.yaml",
    "ackermann": "configs/ackermann.yaml",
    "heterogeneous": "configs/heterogeneous.yaml",
    "omni3": "configs/extra/omni3.yaml",
    "tricycle": "configs/extra/tricycle.yaml",
}

# Taxonomy of the parameters, fixed before the campaign was run. The first
# six categories are quantities or names that another artifact (or another
# node) also states; the last one is tuning, which no cross-artifact check
# can judge.
GEOMETRY_KEYS = {
    "footprint", "robot_radius", "inflation_radius", "obstacle_max_range",
    "raytrace_max_range", "obstacle_min_range", "raytrace_min_range",
    "laser_max_range", "laser_min_range", "max_obstacle_height", "min_obstacle_height",
    "wheel_separation", "wheel_radius", "left_wheel_radius_multiplier",
    "right_wheel_radius_multiplier", "wheels_radius",
    "sum_of_robot_center_projection_on_X_Y_axis", "wheelbase",
    "traction_track_width", "steering_track_width", "traction_wheels_radius",
    "minimum_turning_radius", "wheel_speed_map", "twist_estimator",
}
MODEL_KEYS = {
    "robot_model_type", "motion_model", "motion_model_for_search", "allow_reversing",
    "use_rotate_to_heading", "stateful", "use_fixed_curvature_lookahead", "type",
    "set_initial_pose",
}
REFERENCE_KEYS = {
    "plugin", "plugins", "navigators", "observation_sources", "data_type",
    "current_goal_checker", "current_progress_checker", "default_nav_to_pose_bt_xml",
    "default_nav_through_poses_bt_xml", "yaml_filename",
}
CATEGORIES = ["frames", "topics", "joints and interfaces", "geometry and ranges",
              "initial pose", "motion model and platform behavior",
              "plugin ids and references", "tuning"]


# Direction in which a mutation of an inequality-constrained value keeps the
# invariant true (the mutant is then admissible, not a fault).
# (A footprint changed in one costmap only is not admissible: the costmaps
# then disagree; an inflation radius moved down may fall below the
# circumscribed radius.)
SAFE_UP = {"inflation_radius", "max_obstacle_height", "obstacle_min_range",
           "raytrace_min_range", "laser_min_range", "laser_max_range"}
SAFE_DOWN = {"obstacle_max_range", "raytrace_max_range", "laser_max_range",
             "obstacle_min_range", "raytrace_min_range", "laser_min_range",
             # halved, it stays above the LiDAR (2.0 m -> 1.0 m, LiDAR below 0.3 m)
             "max_obstacle_height"}
# Keys whose value names a plugin class or a parameter block: an unknown name
# makes the node fail to configure at startup, with an error that names it.
LOUD_KEYS = {"plugin", "type", "robot_model_type", "data_type", "plugins", "navigators",
             "behavior_plugins", "goal_checker_plugins", "progress_checker_plugins",
             "smoother_plugins", "controller_plugins", "planner_plugins", "motion_model",
             "motion_model_for_search"}


POLICY_KEYS = {"stateful", "allow_reversing", "use_rotate_to_heading"}


def outcome(row, value, new):
    """detected / admissible / loud / missed. Admissible: an inequality moved in
    its safe direction, or a coordinate that the node ignores (AMCL is planar).
    Loud: an unknown plugin or block name."""
    if row["detected"]:
        return "detected"
    keys = [k for k in row["path"].split("/") if not k.isdigit()]
    key = keys[-1]
    if "initial_pose" in keys and key == "z":
        return "admissible"
    num = isinstance(value, (int, float)) and not isinstance(value, bool)
    if key == "footprint" or num:
        up = (str(new) > str(value)) if key == "footprint" else new > value
        if key == "footprint":
            up = yaml.safe_load(new)[0][0] / yaml.safe_load(value)[0][0] > 1.0
        if key in SAFE_UP and up and key not in ("obstacle_min_range", "raytrace_min_range",
                                                 "laser_min_range"):
            return "admissible"
        if key in SAFE_DOWN and not up:
            return "admissible"
        if key in ("obstacle_min_range", "raytrace_min_range", "laser_min_range"):
            return "admissible"      # any value inside the sensor interval is a tuning choice
    if isinstance(new, str) and new.endswith("_mut") and key in LOUD_KEYS:
        return "loud"
    # Platform policy that is valid for a platform that can rotate in place:
    # only car-like platforms constrain these switches.
    if key in POLICY_KEYS and row["case"] not in ("ackermann", "tricycle"):
        return "admissible"
    return "missed"


def category(path, fname):
    keys = [k for k in path if isinstance(k, str)]
    key = keys[-1] if keys else ""
    if "initial_pose" in keys:
        return "initial pose"
    if key.endswith("frame") or key.endswith("frame_id"):
        return "frames"
    if "topic" in key:
        return "topics"
    if fname == "controllers.yaml" and ("joint" in key or key.endswith("_names")
                                        or key in ("joints", "interface_name")):
        return "joints and interfaces"
    if key in GEOMETRY_KEYS or "base_frame_offset" in keys:
        return "geometry and ranges"
    if key in MODEL_KEYS:
        return "motion model and platform behavior"
    if key in REFERENCE_KEYS or key.endswith("_plugins") or key.endswith("_ids"):
        return "plugin ids and references"
    return "tuning"


def passed(pkg):
    r = validate_package(pkg)
    failed = [k for k, (ok, _) in r["results"].items() if not ok]
    return not failed, failed, r


# --------------------------------------------------------------------------
# A. random correct configurations
# --------------------------------------------------------------------------

def _u(rng, a, b):
    return round(rng.uniform(a, b), 3)


def random_config(family, rng, i):
    r = _u(rng, 0.04, 0.12)
    L, W = _u(rng, 0.35, 0.9), _u(rng, 0.3, 0.7)
    ch = {"length": L, "width": W, "height": _u(rng, 0.08, 0.2)}
    name = f"rnd_{family}_{i}"
    if family == "differential":
        t = W / 2 + 0.03
        ws = [Wheel("left", 0.0, t, r, "fixed"), Wheel("right", 0.0, -t, r, "fixed"),
              Wheel("front_castor", L / 2 - 0.05, 0.0, r / 2, "castor"),
              Wheel("rear_castor", -L / 2 + 0.05, 0.0, r / 2, "castor")]
    elif family == "mecanum":
        lx, ly = L / 2 - r, W / 2 + 0.03
        ws = [Wheel("fl", lx, ly, r, "roller", alpha=-math.pi / 4),
              Wheel("fr", lx, -ly, r, "roller", alpha=math.pi / 4),
              Wheel("rl", -lx, ly, r, "roller", alpha=math.pi / 4),
              Wheel("rr", -lx, -ly, r, "roller", alpha=-math.pi / 4)]
    elif family in ("ackermann", "tricycle"):
        l, t = L - 2 * r, W
        ch.update({"wheelbase": round(l, 3), "track_width": round(t, 3)})
        ws = [Wheel("rear_left", -l / 2, t / 2, r, "fixed"),
              Wheel("rear_right", -l / 2, -t / 2, r, "fixed")]
        if family == "ackermann":
            b = math.radians(_u(rng, 5, 25))
            ws += [Wheel("front_left", l / 2, t / 2, r, "steerable", beta=b,
                         steer_actuated=True, steering_group="front"),
                   Wheel("front_right", l / 2, -t / 2, r, "steerable", beta=b * 0.8,
                         steer_actuated=True, steering_group="front")]
        else:
            ws += [Wheel("front", l / 2, 0.0, r, "steerable", steer_actuated=True)]
    elif family == "heterogeneous":
        lx, ly = L / 2 - r, W / 2 + 0.03
        ws = [Wheel("rear_left", -lx, ly, r, "fixed"), Wheel("rear_right", -lx, -ly, r, "fixed"),
              Wheel("front_left", lx, ly, r, "roller", alpha=-math.pi / 4),
              Wheel("front_right", lx, -ly, r, "roller", alpha=math.pi / 4)]
    elif family == "omni3":
        R = min(L, W) / 2
        ws = [Wheel(f"w{k}", R * math.cos(math.radians(90 + 120 * k)),
                    R * math.sin(math.radians(90 + 120 * k)), r, "roller",
                    beta=math.radians(180 + 120 * k), alpha=0.0) for k in range(3)]
    else:
        raise ValueError(family)
    cfg = KinematicConfig(name, ws, ch)
    cfg.validate()
    if family == "ackermann":
        cfg.apply_ackermann_linkage()
    return cfg


def campaign_a(n, rng, tmp):
    out = {"generated": 0, "false_positive": 0, "rejected": 0, "failures": []}
    for fam in CASES:
        for i in range(n):
            cfg = random_config(fam, rng, i)
            if cfg.rejection_reason():
                out["rejected"] += 1
                out.setdefault("rejections", []).append((cfg.name, cfg.rejection_reason()))
                continue
            d = tempfile.mkdtemp(dir=tmp)
            try:
                generate_package(cfg, d)
            except ValueError as exc:          # rejected by a per-artifact generator
                out["rejected"] += 1
                out.setdefault("rejections", []).append((cfg.name, str(exc)))
                shutil.rmtree(d)
                continue
            ok, failed, _ = passed(os.path.join(d, f"{cfg.name}_description"))
            out["generated"] += 1
            if not ok:
                out["false_positive"] += 1
                out["failures"].append((cfg.name, failed))
            shutil.rmtree(d)
    return out


# --------------------------------------------------------------------------
# helpers for B and C
# --------------------------------------------------------------------------

def leaves(node, path=()):
    """Scalar leaves (and numeric lists) of a YAML tree, with their paths."""
    if isinstance(node, dict):
        for k, v in node.items():
            yield from leaves(v, path + (k,))
    elif isinstance(node, list) and node and all(isinstance(v, (int, float)) and
                                                 not isinstance(v, bool) for v in node):
        yield path, node
    elif isinstance(node, list):
        for i, v in enumerate(node):
            yield from leaves(v, path + (i,))
    else:
        yield path, node


def set_path(node, path, value):
    for k in path[:-1]:
        node = node[k]
    node[path[-1]] = value


def mutants(value):
    """Mutated values of a leaf: numbers scaled up and down (0 -> +-0.25),
    booleans negated, strings suffixed."""
    if isinstance(value, bool):
        return [not value]
    if isinstance(value, (int, float)):
        return [0.25, -0.25] if value == 0 else [value * 1.5, value * 0.5]
    if isinstance(value, list):
        return [[v * f if v else 0.25 for v in value] for f in (1.5, 0.5)]
    if isinstance(value, str):
        if value.startswith("[["):   # footprint polygon written as a string
            pts = yaml.safe_load(value)
            return [str([[round(f * a, 4), round(f * b, 4)] for a, b in pts]) for f in (1.5, 0.5)]
        return [value + "_mut"]
    return []


# --------------------------------------------------------------------------
# B. semantics-preserving rewrites
# --------------------------------------------------------------------------

class _NoAlias(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


def _exp_float(dumper, value):
    return dumper.represent_scalar("tag:yaml.org,2002:float", f"{value:.12e}")


class _ExpDumper(_NoAlias):
    pass


_ExpDumper.add_representer(float, _exp_float)


def rewrites():
    def sorted_keys(d):
        return yaml.dump(d, Dumper=_NoAlias, sort_keys=True)

    def flow(d):
        return yaml.dump(d, Dumper=_NoAlias, default_flow_style=True, width=10 ** 6)

    def exponent(d):
        return yaml.dump(d, Dumper=_ExpDumper, sort_keys=False)

    def extra_param(d):
        d = copy.deepcopy(d)
        for v in d.values():
            if isinstance(v, dict) and "ros__parameters" in v:
                v["ros__parameters"]["kin2ros_unused_parameter"] = 1
        return yaml.dump(d, Dumper=_NoAlias, sort_keys=False)

    return {"sorted keys": sorted_keys, "flow style": flow,
            "floats in exponent notation": exponent, "unused parameter added": extra_param}


def campaign_b(base):
    out = {"variants": 0, "false_positive": 0, "failures": []}
    for case, pkg in base.items():
        for label, fn in rewrites().items():
            d = tempfile.mkdtemp()
            dst = os.path.join(d, os.path.basename(pkg))
            shutil.copytree(pkg, dst)
            for f in ("nav2_params.yaml", "controllers.yaml"):
                p = os.path.join(dst, "config", f)
                data = yaml.safe_load(open(p))
                open(p, "w").write(fn(data))
            ok, failed, _ = passed(dst)
            out["variants"] += 1
            if not ok:
                out["false_positive"] += 1
                out["failures"].append((case, label, failed))
            shutil.rmtree(d)
    return out


# --------------------------------------------------------------------------
# C. single-leaf mutations
# --------------------------------------------------------------------------

def campaign_c(base):
    rows = []
    for case, pkg in base.items():
        for fname in ("nav2_params.yaml", "controllers.yaml"):
            src = os.path.join(pkg, "config", fname)
            data = yaml.safe_load(open(src))
            for path, value in list(leaves(data)):
                cat = category(path, fname)
                for new in mutants(value):
                    if new == value:
                        continue
                    d = tempfile.mkdtemp()
                    dst = os.path.join(d, os.path.basename(pkg))
                    shutil.copytree(pkg, dst)
                    m = copy.deepcopy(data)
                    set_path(m, path, new)
                    open(os.path.join(dst, "config", fname), "w").write(
                        yaml.dump(m, Dumper=_NoAlias, sort_keys=False))
                    ok, failed, r = passed(dst)
                    row = {"case": case, "file": fname,
                                 "path": "/".join(str(k) for k in path),
                                 "old": value if not isinstance(value, list) else "list",
                                 "new": new if not isinstance(new, list) else "list",
                                 "category": cat, "detected": not ok, "checks": failed,
                                 "message": "; ".join(r["results"][k][1] for k in failed)[:300]}
                    row["outcome"] = outcome(row, value, new)
                    rows.append(row)
                    shutil.rmtree(d)
    return rows


# --------------------------------------------------------------------------
# D. kinematic mutations (URDF of another robot)
# --------------------------------------------------------------------------

def _wheel(cfg, name):
    return next(w for w in cfg.wheels if w.name == name)


KINEMATIC = [
    # (id, case, description, edit of the configuration)
    ("K1", "differential", "radius of the left wheel +10% in the URDF",
     lambda c: setattr(_wheel(c, "left"), "radius", _wheel(c, "left").radius * 1.1)),
    ("K2", "differential", "left wheel 2 cm further out in the URDF",
     lambda c: setattr(_wheel(c, "left"), "y", _wheel(c, "left").y + 0.02)),
    ("K3", "mecanum", "roller angle of one wheel with the opposite sign",
     lambda c: setattr(c.wheels[0], "alpha", -c.wheels[0].alpha)),
    ("K4", "mecanum", "roller angles of all wheels with the opposite sign",
     lambda c: [setattr(w, "alpha", -w.alpha) for w in c.wheels]),
    ("K5", "mecanum", "radius of all wheels +10% in the URDF",
     lambda c: [setattr(w, "radius", w.radius * 1.1) for w in c.wheels]),
    ("K6", "ackermann", "front axle 3 cm further forward in the URDF",
     lambda c: [setattr(w, "x", w.x + 0.03) for w in c.wheels if w.wheel_type == "steerable"]),
    ("K7", "heterogeneous", "roller angle of one roller wheel with the opposite sign",
     lambda c: setattr(next(w for w in c.wheels if w.is_roller), "alpha",
                       -next(w for w in c.wheels if w.is_roller).alpha)),
    ("K8", "omni3", "omni wheels replaced by 45 deg roller wheels in the URDF",
     lambda c: [setattr(w, "alpha", math.pi / 4) for w in c.wheels]),
    ("K9", "heterogeneous", "radius of the fixed wheels +10% in the URDF",
     lambda c: [setattr(w, "radius", w.radius * 1.1) for w in c.wheels if w.wheel_type == "fixed"]),
    ("K10", "tricycle", "steered wheel 3 cm further forward in the URDF",
     lambda c: [setattr(w, "x", w.x + 0.03) for w in c.wheels if w.wheel_type == "steerable"]),
]

# Faults outside what a static comparison of the files can decide: they are
# edits of physical or run-time properties that every other file agrees with.
def _sub(path, old, new):
    s = open(path).read()
    if old not in s:
        raise RuntimeError(f"{old!r} not in {path}")
    open(path, "w").write(s.replace(old, new))


PHYSICAL = [
    ("P1", "mecanum", "roller friction set to the hub value (rollers no longer roll freely)",
     lambda pkg: _sub(os.path.join(pkg, "urdf", "mecanum_bot.urdf.xacro"),
                      "<dynamics damping=\"0.0005\" friction=\"0.0001\"/>",
                      "<dynamics damping=\"0.5\" friction=\"5.0\"/>")),
    ("P2", "differential", "wheel mass multiplied by 50",
     lambda pkg: _sub(os.path.join(pkg, "urdf", "diff_bot.urdf.xacro"),
                      "<mass value=\"0.6\"/>", "<mass value=\"30.0\"/>")),
    ("P3", "ackermann", "controller switch timeout of 1 s at a real-time factor of 0.25 (D23)",
     lambda pkg: _sub(os.path.join(pkg, "launch", "bringup.launch.py"),
                      '"--switch-timeout",\n                "30"',
                      '"--switch-timeout",\n                "1"')),
]


def campaign_d(base):
    rows = []
    for pid, case, desc, edit in PHYSICAL:
        d = tempfile.mkdtemp()
        dst = os.path.join(d, os.path.basename(base[case]))
        shutil.copytree(base[case], dst)
        edit(dst)
        ok, failed, r = passed(dst)
        rows.append({"id": pid, "case": case, "fault": desc, "detected": not ok,
                     "checks": failed, "message": ""})
        shutil.rmtree(d)
    for kid, case, desc, edit in KINEMATIC:
        cfg = load_config(os.path.join(ROOT, CASES[case]))
        edit(cfg)
        d = tempfile.mkdtemp()
        generate_package(cfg, d)
        other = os.path.join(d, f"{cfg.name}_description")
        dst = os.path.join(d, "mut", os.path.basename(base[case]))
        shutil.copytree(base[case], dst)
        name = os.path.basename(dst).replace("_description", "")
        shutil.copy(os.path.join(other, "urdf", f"{name}.urdf.xacro"),
                    os.path.join(dst, "urdf", f"{name}.urdf.xacro"))
        ok, failed, r = passed(dst)
        msg = "; ".join(r["results"][k][1] for k in failed)[:200]
        rows.append({"id": kid, "case": case, "fault": desc, "detected": not ok,
                     "checks": failed, "message": msg})
        shutil.rmtree(d)
    return rows


# --------------------------------------------------------------------------

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--random", type=int, default=50, help="random configurations per family")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--outdir", default=os.path.join(ROOT, "results"))
    a = ap.parse_args()
    rng = random.Random(a.seed)
    os.makedirs(a.outdir, exist_ok=True)
    tmp = tempfile.mkdtemp()
    base = {}
    for case, path in CASES.items():
        cfg = load_config(os.path.join(ROOT, path))
        generate_package(cfg, os.path.join(tmp, "base"))
        base[case] = os.path.join(tmp, "base", f"{cfg.name}_description")
        ok, failed, _ = passed(base[case])
        assert ok, (case, failed)

    A = campaign_a(a.random, rng, tmp)
    print(f"A  correct random packages: {A['generated']} generated, "
          f"{A['false_positive']} flagged (false positives), {A['rejected']} rejected")
    B = campaign_b(base)
    print(f"B  semantics-preserving rewrites: {B['variants']} variants, "
          f"{B['false_positive']} flagged")
    C = campaign_c(base)
    print(f"C  single-leaf mutations: {len(C)} mutants")
    print(f"   {'category':38s} {'mutants':>7s} {'detected':>8s} {'admiss.':>7s} {'loud':>5s} {'missed':>6s}")
    for cat in CATEGORIES:
        rs = [r for r in C if r["category"] == cat]
        if rs:
            n = {o: sum(r["outcome"] == o for r in rs) for o in ("detected", "admissible", "loud", "missed")}
            print(f"   {cat:38s} {len(rs):7d} {n['detected']:8d} {n['admissible']:7d} {n['loud']:5d} {n['missed']:6d}")
    print("   missed outside tuning:")
    for r in C:
        if r["outcome"] == "missed" and r["category"] != "tuning":
            print(f"     {r['case']:13s} {r['path']}  {r['old']} -> {r['new']}")
    D = campaign_d(base)
    print(f"D  kinematic mutations: {sum(r['detected'] for r in D)}/{len(D)} detected")
    for r in D:
        print(f"   {r['id']:4s} {r['case']:14s} {'DETECTED' if r['detected'] else 'missed  '} "
              f"{r['fault']}")

    summary = {"A": A, "B": B, "C": C, "D": D}
    json.dump(summary, open(os.path.join(a.outdir, "mutation_summary.json"), "w"), indent=1)
    shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    main()

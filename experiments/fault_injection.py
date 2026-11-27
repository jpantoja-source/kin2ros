#!/usr/bin/env python3
"""Fault-injection test of the static checks.

Each fault is one edit of a correct generated package, of the kind that
breaks navigation at run time without breaking the build: most of them are
defects that were met while developing the generator (Table "Defects" of the
article). The script generates the four case studies, applies every fault to
a fresh copy of the package it targets, runs the six checks, and reports
whether a check failed and which one. No ROS installation is needed.

Usage:
    python experiments/fault_injection.py [--outdir results]

Writes results/fault_rows.tex and prints a table. Exit status 1 if a fault
went undetected or a correct package failed a check.
"""

import argparse
import os
import re
import shutil
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)

from kin2ros_generator.config_loader import load_config  # noqa: E402
from kin2ros_generator.pipeline import generate_package  # noqa: E402
from kin2ros_generator.validate import validate_package  # noqa: E402

CONFIGS = {
    "differential": "differential.yaml",
    "mecanum": "mecanum.yaml",
    "ackermann": "ackermann.yaml",
    "heterogeneous": "heterogeneous.yaml",
}


# --------------------------------------------------------------------------
# helpers that edit one file of a package
# --------------------------------------------------------------------------

def _yaml_edit(path, fn):
    with open(path) as f:
        data = yaml.safe_load(f)
    fn(data)
    with open(path, "w") as f:
        yaml.safe_dump(data, f, sort_keys=False)


def _nav(pkg, fn):
    _yaml_edit(os.path.join(pkg, "config", "nav2_params.yaml"), fn)


def _ctrl(pkg, fn):
    _yaml_edit(os.path.join(pkg, "config", "controllers.yaml"), fn)


def _text(path, old, new, count=1):
    with open(path) as f:
        s = f.read()
    if old not in s:
        raise RuntimeError(f"fault target not found in {path}: {old[:60]!r}")
    with open(path, "w") as f:
        f.write(s.replace(old, new, count))


def _urdf(pkg):
    name = os.path.basename(pkg).replace("_description", "")
    return os.path.join(pkg, "urdf", f"{name}.urdf.xacro")


def _lc(d):
    return d["local_costmap"]["local_costmap"]["ros__parameters"]


def _gc(d):
    return d["global_costmap"]["global_costmap"]["ros__parameters"]


def _cs(d):
    return d["controller_server"]["ros__parameters"]


# --------------------------------------------------------------------------
# faults: (id, platform, invariant, description, function(pkg))
# --------------------------------------------------------------------------

def f_amcl_pose(pkg):
    _nav(pkg, lambda d: d["amcl"]["ros__parameters"].pop("set_initial_pose"))


def f_base_frame(pkg):
    def fn(d):
        _lc(d)["robot_base_frame"] = "base"
        _gc(d)["robot_base_frame"] = "base"
    _nav(pkg, fn)


def f_scan_frame(pkg):
    path = _urdf(pkg)
    with open(path) as f:
        s = f.read()
    s = re.sub(r"\s*<gz_frame_id>.*?</gz_frame_id>", "", s)
    with open(path, "w") as f:
        f.write(s)


def f_inflation(pkg):
    def fn(d):
        _lc(d)["inflation_layer"]["inflation_radius"] = 0.30
        _gc(d)["inflation_layer"]["inflation_radius"] = 0.30
    _nav(pkg, fn)


def f_odom_topic(pkg):
    _nav(pkg, lambda d: _cs(d).__setitem__("odom_topic", "/odom"))


def f_map_image(pkg):
    os.remove(os.path.join(pkg, "maps", "kin2ros_map.pgm"))


def f_scan_topic(pkg):
    def fn(d):
        _lc(d)["obstacle_layer"]["scan"]["topic"] = "/laser"
    _nav(pkg, fn)


def f_joint_name(pkg):
    def fn(d):
        p = d["diff_drive_controller"]["ros__parameters"]
        p["left_wheel_names"] = ["left_wheel_joint_typo"]
    _ctrl(pkg, fn)


def f_amcl_model(pkg):
    _nav(pkg, lambda d: d["amcl"]["ros__parameters"].__setitem__(
        "robot_model_type", "nav2_amcl::DifferentialMotionModel"))


def f_mppi_model(pkg):
    _nav(pkg, lambda d: _cs(d)["FollowPath"].__setitem__("motion_model", "DiffDrive"))


def f_bicycle_limit(pkg):
    # D18: the bicycle limit written on the steering joints
    path = _urdf(pkg)
    with open(path) as f:
        s = f.read()
    s = re.sub(r'(<joint name="front_(?:left|right)_steer_joint" type="revolute">'
               r'.*?<limit lower=")[^"]*(" upper=")[^"]*"',
               r'\g<1>-0.6109\g<2>0.6109"', s, flags=re.S)
    with open(path, "w") as f:
        f.write(s)


def f_frame_center(pkg):
    # D17: base_footprint at the chassis center instead of the traction axle
    path = _urdf(pkg)
    with open(path) as f:
        s = f.read()
    s = re.sub(r'(<joint name="base_footprint_joint" type="fixed">.*?<origin xyz=")'
               r'[-0-9.]+ ', r'\g<1>0.0 ', s, count=1, flags=re.S)
    with open(path, "w") as f:
        f.write(s)


def f_rotate(pkg):
    _nav(pkg, lambda d: _cs(d)["FollowPath"].__setitem__("use_rotate_to_heading", True))


def f_stateful(pkg):
    # D21
    _nav(pkg, lambda d: _cs(d)["general_goal_checker"].__setitem__("stateful", True))


def f_spin(pkg):
    # D13
    def fn(d):
        b = d["behavior_server"]["ros__parameters"]
        b["behavior_plugins"] = list(b["behavior_plugins"]) + ["spin"]
        b["spin"] = {"plugin": "nav2_behaviors::Spin"}
    _nav(pkg, fn)


def f_timer(pkg):
    # D19: replanning on every tick of the rate controller. Without the
    # "path still usable" branch the fallback recomputes the path each time.
    path = os.path.join(pkg, "behavior_trees",
                        "navigate_to_pose_w_replanning_and_recovery.xml")
    with open(path) as f:
        s = f.read()
    s2 = re.sub(r'\s*<ReactiveSequence name="PathStillUsable">.*?</ReactiveSequence>',
                "", s, count=1, flags=re.S)
    if s2 == s:
        raise RuntimeError("fault target not found in the behavior tree")
    with open(path, "w") as f:
        f.write(s2)


def f_reverse_radius(pkg):
    def fn(d):
        rp = d["reversing"]["planner_server"]["ros__parameters"]["GridBased"]
        rp["minimum_turning_radius"] = 0.5
    _nav(pkg, fn)


FAULTS = [
    ("F1", "differential", "I6", "AMCL initial pose removed", f_amcl_pose),
    ("F2", "differential", "I1", "costmap base frame set to a frame that does not exist", f_base_frame),
    ("F3", "differential", "I2", "LiDAR gz_frame_id removed", f_scan_frame),
    ("F4", "differential", "I5", "inflation radius 0.30 m, below the circumscribed radius", f_inflation),
    ("F5", "differential", "I4", "controller-server odometry topic set to /odom", f_odom_topic),
    ("F6", "differential", "I6", "map image deleted", f_map_image),
    ("F7", "differential", "I3", "costmap scan topic differs from the sensor topic", f_scan_topic),
    ("F8", "differential", "V2", "controller refers to a wheel joint that does not exist", f_joint_name),
    ("F9", "mecanum", "I7", "AMCL differential motion model on the Mecanum platform", f_amcl_model),
    ("F10", "mecanum", "I7", "MPPI differential motion model on the Mecanum platform", f_mppi_model),
    ("F11", "heterogeneous", "I6", "AMCL initial pose removed", f_amcl_pose),
    ("F12", "ackermann", "I8", "bicycle steering limit on both steering joints (D18)", f_bicycle_limit),
    ("F13", "ackermann", "I8", "navigation frame at the chassis center (D17)", f_frame_center),
    ("F14", "ackermann", "I8", "tracking controller rotates in place", f_rotate),
    ("F15", "ackermann", "I8", "stateful goal checker (D21)", f_stateful),
    ("F16", "ackermann", "I8", "Spin loaded in the behavior server (D13)", f_spin),
    ("F17", "ackermann", "I8", "timer-driven replanning in the behavior tree (D19)", f_timer),
    ("F18", "ackermann", "I8", "reversing planner with another turning radius", f_reverse_radius),
]


def run(outdir):
    rows = []
    ok_all = True
    with tempfile.TemporaryDirectory() as tmp:
        clean = os.path.join(tmp, "clean")
        pkgs = {}
        for arch, fname in CONFIGS.items():
            cfg = load_config(os.path.join(ROOT, "configs", fname))
            generate_package(cfg, clean)
            pkgs[arch] = os.path.join(clean, f"{cfg.name}_description")
            res = validate_package(pkgs[arch])
            if res["passed"] != res["total"]:
                print(f"clean {arch} package fails: {res['results']}")
                ok_all = False

        for fid, arch, inv, desc, fn in FAULTS:
            work = os.path.join(tmp, fid, os.path.basename(pkgs[arch]))
            shutil.copytree(pkgs[arch], work)
            fn(work)
            try:
                res = validate_package(work)
                failed = [k for k, (ok, _) in res["results"].items() if not ok]
            except Exception as exc:  # a crash is not a detection
                failed = []
                print(f"{fid}: validation raised {exc!r}")
            detected = bool(failed)
            ok_all &= detected
            rows.append((fid, arch, inv, desc, failed))
            print(f"{fid:4s} {arch:13s} {inv:3s} {'yes' if detected else 'NO ':3s} "
                  f"{','.join(failed):40s} {desc}")

    os.makedirs(outdir, exist_ok=True)
    with open(os.path.join(outdir, "fault_rows.tex"), "w") as f:
        for fid, arch, inv, desc, failed in rows:
            checks = ", ".join(_short(c) for c in failed) or "none"
            f.write(f"{fid} & {arch.capitalize()} & {_tex(desc)} & ({inv}) & {checks} \\\\\n")
    print(f"{sum(bool(r[4]) for r in rows)}/{len(rows)} faults detected")
    return ok_all


_SHORT = {
    "urdf_well_formed": "V1", "joint_crossrefs": "V2", "tf_tree_connected": "V3",
    "wheels_touch_ground": "V4", "artifact_completeness": "V5",
    "nav2_consistency": "V6",
}


def _short(check):
    return _SHORT.get(check, check)


def _tex(s):
    return (s.replace("_", r"\_").replace("/odom", r"\texttt{/odom}")
            .replace("gz\\_frame\\_id", r"\texttt{gz\_frame\_id}"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--outdir", default=os.path.join(ROOT, "results"))
    sys.exit(0 if run(ap.parse_args().outdir) else 1)

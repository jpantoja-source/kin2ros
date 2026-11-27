#!/usr/bin/env python3
"""Cross-artifact checks of V6 applied to hand-written, third-party packages.

The generated packages share one file layout; public robot packages do not.
This script therefore re-reads the same invariants from the files that a
third-party robot provides: its URDF (kinematic tree, wheels, LiDAR link), the
simulation description that holds the Gazebo LiDAR and the drive system (the
URDF itself or a separate SDF), and its Navigation2 parameter file. The drive
system is a Gazebo plugin in these packages, not a ros2_control controller,
so its geometry and frames are read from the plugin parameters.

Checks (the letters refer to V6 in kin2ros_generator/validate.py):
  T1 (a, k1)  every frame named in the Navigation2 parameters is a URDF link,
              or the odometry frame of the drive system, or map;
  T2 (k2)     the odometry and base frames of Navigation2 are those of the
              transform that the drive system publishes;
  T3 (c, k3)  costmap and AMCL scan topics are the topic of the LiDAR;
  T4 (c, k8)  costmap and AMCL ranges do not exceed the LiDAR range, and the
              LiDAR lies below max_obstacle_height;
  T5 (e)      the footprint (or robot_radius) contains every wheel axle, and
              the inflation radius exceeds the circumscribed radius;
  T6 (i)      AMCL and the local controller assume the mobility of the drive
              system (differential or Mecanum);
  T7 (j)      wheel separation, wheelbase and radius of the drive system equal
              the URDF values.

Usage:
    python experiments/v6_third_party.py <checkout-root> [--out results/third_party.json]

<checkout-root> holds the public repositories listed in CASES (cloned at the
branch named there) and a directory urdf/ with the expanded xacro files (see
docs/Developer_Guide.md).
"""
import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET

import numpy as np
import yaml

CASES = [
    # name, URDF, simulation description (sensor, drive), Navigation2 parameters, source
    ("TurtleBot 4 + nav2_bringup", "urdf/tb4.urdf", "urdf/tb4.urdf",
     "nav2/nav2_bringup/params/nav2_params.yaml",
     "ros-navigation/navigation2 (jazzy), nav2_minimal_turtlebot_simulation (main)"),
    ("TurtleBot 3 Waffle + nav2_bringup", "urdf/tb3.urdf", "urdf/tb3.sdf",
     "nav2/nav2_bringup/params/nav2_params.yaml",
     "ros-navigation/navigation2 (jazzy), nav2_minimal_turtlebot_simulation (main)"),
    ("TurtleBot 4 + turtlebot4_navigation", "urdf/tb4.urdf", "urdf/tb4.urdf",
     "turtlebot4/turtlebot4_navigation/config/nav2.yaml",
     "turtlebot/turtlebot4 (jazzy), nav2_minimal_turtlebot_simulation (main)"),
    ("sam_bot (Nav2 tutorial)", "urdf/sam_bot.urdf", "urdf/sam_bot.sdf",
     "navigation2_tutorials/sam_bot_description/config/nav2_params.yaml",
     "ros-navigation/navigation2_tutorials (jazzy)"),
    ("linorobot2 2WD", "urdf/lino_2wd.urdf", "urdf/lino_2wd.urdf",
     "linorobot2/linorobot2_navigation/config/navigation.yaml", "linorobot/linorobot2 (jazzy)"),
    ("linorobot2 Mecanum", "urdf/lino_mecanum.urdf", "urdf/lino_mecanum.urdf",
     "linorobot2/linorobot2_navigation/config/navigation.yaml", "linorobot/linorobot2 (jazzy)"),
]


# ------------------------------------------------------------------ geometry

def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = map(lambda f: f, (math.cos(r), math.sin(r), math.cos(p),
                                                math.sin(p), math.cos(y), math.sin(y)))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _origin(el):
    o = el.find("origin")
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return np.array(xyz), rpy_matrix(*rpy)


class Tree:
    def __init__(self, root):
        self.root = root
        self.links = {l.get("name") for l in root.findall("link")}
        self.joints = {j.get("name"): j for j in root.findall("joint")}
        self.parent = {j.find("child").get("link"): j for j in root.findall("joint")}

    def pose(self, link, base):
        """Pose (p, R) of a link in the frame of `base` (both URDF links)."""
        def to_root(l):
            p, R = np.zeros(3), np.eye(3)
            chain = []
            while l in self.parent:
                chain.append(self.parent[l])
                l = self.parent[l].find("parent").get("link")
            for j in reversed(chain):
                jp, jR = _origin(j)
                p, R = p + R @ jp, R @ jR
            return p, R
        pl, Rl = to_root(link)
        pb, Rb = to_root(base)
        return Rb.T @ (pl - pb), Rb.T @ Rl

    def wheel_radius(self, link):
        """Collision cylinder or sphere radius of a wheel link."""
        el = next(l for l in self.root.findall("link") if l.get("name") == link)
        for c in el.iter("collision"):
            for g in c.iter("cylinder"):
                return float(g.get("radius"))
            for g in c.iter("sphere"):
                return float(g.get("radius"))
        return None


def point_in_convex(poly, pt):
    sign = 0
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        c = (x2 - x1) * (pt[1] - y1) - (y2 - y1) * (pt[0] - x1)
        if abs(c) < 1e-9:
            continue
        s = 1 if c > 0 else -1
        if sign and s != sign:
            return False
        sign = s
    return True


# ------------------------------------------------------------------ inputs

def sim_info(path):
    """LiDAR (topic, frame, min, max) and drive system parameters of a URDF
    with <gazebo> blocks or of an SDF model."""
    root = ET.parse(path).getroot()
    lidar, drive = None, None
    for s in root.iter("sensor"):
        if s.get("type") in ("gpu_lidar", "lidar", "gpu_ray", "ray"):
            rng = s.find(".//range")
            t = s.find("topic")
            f = s.find("gz_frame_id")
            if f is None:
                f = s.find(".//frame_id")
            lidar = {"topic": t.text.strip() if t is not None else None,
                     "frame": f.text.strip() if f is not None else None,
                     "min": float(rng.find("min").text), "max": float(rng.find("max").text),
                     "link": None}
            # SDF/URDF: the sensor sits in the <gazebo reference> or <link> that holds it
            for g in root.iter():
                if s in list(g):
                    lidar["link"] = g.get("reference") or g.get("name")
            break
    for p in root.iter("plugin"):
        name = p.get("name", "")
        if name.endswith("DiffDrive") or name.endswith("MecanumDrive"):
            drive = {"type": "mecanum" if "Mecanum" in name else "diff"}
            for c in p:
                drive.setdefault(c.tag, []).append(c.text.strip() if c.text else "")
    odom = None
    for p in root.iter("plugin"):
        if p.get("name", "").endswith("OdometryPublisher"):
            odom = {c.tag: (c.text or "").strip() for c in p}
    return lidar, drive, odom


def load_nav(path):
    d = yaml.safe_load(open(path))
    # parameter files keyed by node name, possibly under a namespace wildcard
    if "/**" in d:
        d = d["/**"]
    return d


def g(d, *keys, default=None):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return default
        d = d[k]
    return d


def walk(node, path=()):
    if isinstance(node, dict):
        for k, v in node.items():
            yield from walk(v, path + (k,))
    elif isinstance(node, list):
        for v in node:
            yield from walk(v, path)
    else:
        yield path, node


def scan_sources(cm):
    out = []
    for layer in cm.get("plugins", []) or []:
        block = cm.get(layer) or {}
        for src in str(block.get("observation_sources", "")).split():
            if isinstance(block.get(src), dict):
                out.append((layer, src, block[src]))
    return out


# ------------------------------------------------------------------ checks

def check(root_dir, urdf, sim, navf):
    tree = Tree(ET.parse(os.path.join(root_dir, urdf)).getroot())
    lidar, drive, odom_pub = sim_info(os.path.join(root_dir, sim))
    nav = load_nav(os.path.join(root_dir, navf))
    findings = []

    def add(code, msg):
        findings.append({"check": code, "finding": msg})

    dv = lambda k, d=None: (drive.get(k, [d])[0] if drive else d)  # noqa: E731
    odom_frame = (odom_pub or {}).get("odom_frame") or dv("frame_id", "odom")
    base_frame = (odom_pub or {}).get("robot_base_frame") or dv("child_frame_id", "base_link")

    # T1
    known = tree.links | {"map", odom_frame}
    for path, v in walk(nav):
        key = str(path[-1]) if path else ""
        if isinstance(v, str) and (key.endswith("frame") or key.endswith("frame_id")) \
                and v not in known:
            add("T1", f"{'/'.join(map(str, path))} = {v!r} is not a link of the URDF "
                      f"nor the odometry frame {odom_frame!r}")
    # T2
    lc = g(nav, "local_costmap", "local_costmap", "ros__parameters", default={})
    gc = g(nav, "global_costmap", "global_costmap", "ros__parameters", default={})
    pairs = {
        "amcl/odom_frame_id": (g(nav, "amcl", "ros__parameters", "odom_frame_id", default="odom"), odom_frame),
        "local_costmap/global_frame": (lc.get("global_frame", "map"), odom_frame),
        "amcl/base_frame_id": (g(nav, "amcl", "ros__parameters", "base_frame_id", default="base_footprint"), base_frame),
        "local_costmap/robot_base_frame": (lc.get("robot_base_frame", "base_link"), base_frame),
        "global_costmap/robot_base_frame": (gc.get("robot_base_frame", "base_link"), base_frame),
        "bt_navigator/robot_base_frame": (g(nav, "bt_navigator", "ros__parameters", "robot_base_frame", default="base_link"), base_frame),
    }
    def rigid_offset(a, b):
        """Horizontal offset between two links joined by fixed joints only, or None."""
        if a not in tree.links or b not in tree.links:
            return None
        def chain(l):
            out = [l]
            while l in tree.parent:
                j = tree.parent[l]
                if j.get("type") != "fixed":
                    break
                l = j.find("parent").get("link")
                out.append(l)
            return out
        if not (set(chain(a)) & set(chain(b))):
            return None
        p, _ = tree.pose(a, b)
        return math.hypot(p[0], p[1])
    for k, (used, pub) in pairs.items():
        if used == pub:
            continue
        if pub == base_frame and used != odom_frame:
            off = rigid_offset(used, pub)
            if off is not None and off < 1e-6:
                continue        # same vertical line: same planar pose
            if off is not None:
                add("T2", f"{k} = {used!r} is fixed to {pub!r} but {off:.3f} m away in the plane")
                continue
        add("T2", f"{k} = {used!r}, the drive system publishes {odom_frame!r} -> {base_frame!r}")
    # T3, T4
    if lidar:
        topic = "/" + str(lidar["topic"]).lstrip("/")
        z_lidar = None
        if lidar["link"] in tree.links and base_frame in tree.links:
            z_lidar = tree.pose(lidar["link"], base_frame)[0][2]
        for label, cm in (("local_costmap", lc), ("global_costmap", gc)):
            for layer, src, sc in scan_sources(cm):
                if "/" + str(sc.get("topic", "")).lstrip("/") != topic:
                    add("T3", f"{label} {layer}.{src} reads {sc.get('topic')}, the LiDAR publishes {lidar['topic']}")
                for k in ("obstacle_max_range", "raytrace_max_range"):
                    if k in sc and float(sc[k]) > lidar["max"] + 1e-9:
                        add("T4", f"{label} {k} = {sc[k]} exceeds the LiDAR range {lidar['max']}")
                if z_lidar is not None and float(sc.get("max_obstacle_height", 2.0)) <= z_lidar:
                    add("T4", f"{label} max_obstacle_height {sc.get('max_obstacle_height')} is below the LiDAR ({z_lidar:.3f} m)")
        amcl = g(nav, "amcl", "ros__parameters", default={})
        if amcl:
            if "/" + str(amcl.get("scan_topic", "scan")).lstrip("/") != topic:
                add("T3", f"amcl scan_topic {amcl.get('scan_topic', 'scan')} is not the LiDAR topic {lidar['topic']}")
            # laser_max_range above the sensor range is harmless: AMCL uses
            # min(scan.range_max, laser_max_range) (amcl_node.cpp).
    else:
        add("T3", "no LiDAR found in the simulation description")
    # T5
    wheels = [j for j in tree.joints.values() if j.get("type") == "continuous"]
    for label, cm in (("local_costmap", lc), ("global_costmap", gc)):
        fp = cm.get("footprint")
        if fp and fp != "[]":
            poly = [tuple(p) for p in yaml.safe_load(fp)]
        else:
            rr = float(cm.get("robot_radius", 0.1))
            poly = [(rr * math.cos(2 * math.pi * k / 64), rr * math.sin(2 * math.pi * k / 64)) for k in range(64)]
        for j in wheels:
            if base_frame not in tree.links:
                break
            p, _ = tree.pose(j.find("child").get("link"), base_frame)
            if not point_in_convex(poly, (p[0], p[1])):
                add("T5", f"{label} footprint does not contain the axle of {j.get('name')} at "
                          f"({p[0]:.3f}, {p[1]:.3f})")
        rc = max(math.hypot(x, y) for x, y in poly)
        infl = g(cm, "inflation_layer", "inflation_radius")
        if infl is not None and float(infl) <= rc:
            add("T5", f"{label} inflation_radius {infl} <= circumscribed radius {rc:.3f}")
    # T6
    if drive:
        lateral = drive["type"] == "mecanum"
        model = str(g(nav, "amcl", "ros__parameters", "robot_model_type",
                      default="nav2_amcl::DifferentialMotionModel"))
        if lateral != ("Omni" in model):
            add("T6", f"AMCL {model} on a {'Mecanum' if lateral else 'differential'} drive")
        cs = g(nav, "controller_server", "ros__parameters", default={})
        for cid in cs.get("controller_plugins", []) or []:
            b = cs.get(cid) or {}
            if "MPPI" in str(b.get("plugin", "")):
                mm = str(b.get("motion_model", "DiffDrive"))
                if lateral != (mm == "Omni"):
                    add("T6", f"MPPI motion_model {mm} on a {'Mecanum' if lateral else 'differential'} drive")
            if lateral and "RegulatedPurePursuit" in str(b.get("plugin", "")):
                add("T6", "regulated pure pursuit cannot use the lateral mobility of a Mecanum drive")
    # T7
    if drive and base_frame in tree.links:
        names = {k: drive.get(k, []) or drive.get(k.replace("rear_", "back_"), [])
                 for k in ("left_joint", "right_joint", "front_left_joint",
                           "front_right_joint", "rear_left_joint", "rear_right_joint")}
        def jpos(n):
            j = tree.joints[n]
            return tree.pose(j.find("child").get("link"), base_frame)[0], j.find("child").get("link")
        if drive["type"] == "diff" and names["left_joint"] and names["right_joint"]:
            L = [jpos(n) for n in names["left_joint"]]
            R = [jpos(n) for n in names["right_joint"]]
            sep = np.mean([p[1] for p, _ in L]) - np.mean([p[1] for p, _ in R])
            ws = float(dv("wheel_separation"))
            if abs(sep - ws) > 2e-3:
                add("T7", f"DiffDrive wheel_separation {ws} differs from the URDF axle separation {sep:.4f}")
            wr = float(dv("wheel_radius"))
            for p, link in L + R:
                r = tree.wheel_radius(link)
                if r is not None and abs(r - wr) > 1e-3:
                    add("T7", f"DiffDrive wheel_radius {wr} differs from the collision radius {r} of {link}")
        if drive["type"] == "mecanum" and names["front_left_joint"]:
            fl = jpos(names["front_left_joint"][0])[0]
            rl = jpos(names["rear_left_joint"][0])[0]
            fr = jpos(names["front_right_joint"][0])[0]
            for key, val in (("wheelbase", fl[0] - rl[0]), ("wheel_separation", fl[1] - fr[1])):
                if key in drive and abs(float(dv(key)) - val) > 2e-3:
                    add("T7", f"MecanumDrive {key} {dv(key)} differs from the URDF value {val:.4f}")
            wr = float(dv("wheel_radius"))
            for n in ("front_left_joint", "front_right_joint", "rear_left_joint", "rear_right_joint"):
                link = jpos(names[n][0])[1]
                r = tree.wheel_radius(link)
                if r is not None and abs(r - wr) > 1e-3:
                    add("T7", f"MecanumDrive wheel_radius {wr} differs from the collision radius {r} of {link}")
    return findings


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("root")
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    report = []
    for name, urdf, sim, navf, src in CASES:
        try:
            f = check(a.root, urdf, sim, navf)
        except Exception as exc:  # noqa: BLE001
            f = [{"check": "error", "finding": f"{type(exc).__name__}: {exc}"}]
        report.append({"case": name, "source": src, "findings": f})
        print(f"== {name}  ({len(f)} findings)")
        for x in f:
            print(f"   {x['check']}: {x['finding']}")
    if a.out:
        json.dump(report, open(a.out, "w"), indent=1)


if __name__ == "__main__":
    main()

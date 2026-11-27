"""
kin2ros_generator.validate
===========================
Implements the four metrics of Section 9 ("Validation Methodology"):
  (i)   generation time            -- measured directly, no ROS 2 needed
  (ii)  artifact completeness      -- file count, no ROS 2 needed
  (iii) structural validity        -- URDF well-formedness, joint cross-refs,
                                       TF-tree connectivity (Proposition 2),
                                       and wheel ground-contact geometry;
                                       no ROS 2 needed for these checks
  (iv)  cross-distribution compat. -- NOT measurable from Python alone; this
                                       module prints the ros2/colcon commands
                                       to run manually on Humble/Jazzy/Kilted
                                       (see the guide, Section 6).
"""
from __future__ import annotations
import os
import json
import xml.etree.ElementTree as ET
import yaml


def check_urdf_well_formed(urdf_path: str) -> tuple[bool, str]:
    try:
        ET.parse(urdf_path)
        return True, "URDF parses as well-formed XML"
    except ET.ParseError as e:
        return False, f"XML parse error: {e}"


def check_joint_crossrefs(urdf_path: str, controllers_yaml_path: str) -> tuple[bool, str]:
    """Every joint name referenced by the controller config must exist as a
    <joint> in the URDF (a concrete, checkable instance of Proposition 3's
    premise: C is built consistently with the joints f3 put into U)."""
    root = ET.parse(urdf_path).getroot()
    urdf_joints = {j.get("name") for j in root.findall("joint")}

    with open(controllers_yaml_path) as f:
        data = yaml.safe_load(f)

    referenced = set()

    # A joint is referenced by the value of a key whose name says so
    # (left_wheel_names, traction_joints_names, joints, wheel_joints,
    # front_left_wheel_command_joint_name, ...), whatever the joint is
    # called. Matching on the value (a name ending in "_joint") would let a
    # misspelled joint name pass unnoticed.
    def names(v):
        if isinstance(v, str):
            return [v]
        if isinstance(v, list):
            return [x for x in v if isinstance(x, str)]
        return []

    def is_joint_key(k):
        k = str(k).lower()
        return "joint" in k or k in ("left_wheel_names", "right_wheel_names")

    def walk(node):
        if isinstance(node, dict):
            for k, v in node.items():
                if is_joint_key(k) and not isinstance(v, dict):
                    referenced.update(names(v))
                walk(v)
        elif isinstance(node, list):
            for item in node:
                walk(item)

    walk(data)
    missing = referenced - urdf_joints
    if missing:
        return False, f"controller config references unknown joints: {missing}"
    return True, f"all {len(referenced)} referenced joints exist in the URDF"


def check_tf_tree_connected(tf_tree_path: str) -> tuple[bool, str]:
    """No orphaned frames: every non-root frame must be reachable from
    base_footprint by following joint edges (Proposition 2)."""
    with open(tf_tree_path) as f:
        tree = json.load(f)
    frames = set(tree["frames"])
    children = {c for _, c, _ in tree["edges"]}
    parents = {p for p, _, _ in tree["edges"]}
    roots = frames - children
    if roots != {"base_footprint"}:
        return False, f"unexpected root frame(s): {roots} (expected just 'base_footprint')"
    reachable = {"base_footprint"}
    changed = True
    while changed:
        changed = False
        for p, c, _ in tree["edges"]:
            if p in reachable and c not in reachable:
                reachable.add(c)
                changed = True
    orphans = frames - reachable
    if orphans:
        return False, f"orphaned frames not reachable from base_footprint: {orphans}"
    return True, f"all {len(frames)} frames reachable from base_footprint, 0 orphans"


def _world_z(root, base_z, link_name, depth=0):
    if depth > 8:
        return None
    if link_name == "base_link":
        return base_z
    for j in root.findall("joint"):
        if j.find("child").get("link") == link_name:
            z = float(j.find("origin").get("xyz").split()[2])
            parent_z = _world_z(root, base_z, j.find("parent").get("link"), depth + 1)
            return None if parent_z is None else parent_z + z
    return None


def check_wheels_touch_ground(urdf_path: str) -> tuple[bool, str]:
    """Every *_wheel link's contact point must land at world z=0, and the
    chassis box must not overlap the wheel vertically at all -- i.e. the
    wheel's TOP must clear the chassis' bottom face, not merely avoid being
    fully swallowed by it. This is a direct regression guard for two
    related bugs found in earlier releases: first, every wheel placed at
    the same height as the chassis center (nearly fully hidden inside the
    chassis); later, a ground-clearance formula that got each wheel's
    *bottom* to the ground correctly but budgeted only one wheel radius for
    the chassis to clear, leaving the top half of any wheel whose radius
    was within a factor of ~2 of the largest wheel's embedded in the
    chassis box -- visible wherever that wheel's (x, y) position also fell
    within the chassis footprint (a centered wheel like the tricycle's
    single front wheel, or a wheel that only barely cleared the footprint
    edge, like the swerve modules). Checking "not fully enclosed" (the
    original guard) does not catch this: a wheel half-buried in the
    chassis is not *fully* enclosed by it, so that weaker check passed
    throughout. This function instead checks for ANY vertical overlap.

    Mecanum/Swedish (roller) wheels are checked differently: their hub is
    *deliberately* recessed (radius < contact radius) so it does not itself
    touch the ground -- only the ring of free rollers around it does, and a
    frozen, discretized ring generally has no single roller sitting exactly
    at the bottom-most angle. So instead of checking the hub's own bottom
    edge against z=0, we recover the *intended* contact radius from any one
    roller (its offset-from-hub-center magnitude plus its own radius, which
    is the same for every roller in the ring by construction) and check
    that -- and the resulting wheel envelope's clearance from the chassis
    -- against the hub's world position instead."""
    root = ET.parse(urdf_path).getroot()
    fp_joint = next((j for j in root.findall("joint") if j.get("name") == "base_footprint_joint"), None)
    if fp_joint is None:
        return False, "no base_footprint_joint found"
    base_z = float(fp_joint.find("origin").get("xyz").split()[2])
    base_link = next(l for l in root.findall("link") if l.get("name") == "base_link")
    chassis_h = float(base_link.find("collision/geometry/box").get("size").split()[2])
    chassis_lo, chassis_hi = base_z - chassis_h / 2, base_z + chassis_h / 2

    joints_by_name = {j.get("name"): j for j in root.findall("joint")}
    links_by_name = {l.get("name"): l for l in root.findall("link")}

    bad = []
    n_checked = 0
    for link in root.findall("link"):
        name = link.get("name")
        if not name.endswith("_wheel"):
            continue
        wz = _world_z(root, base_z, name)
        if wz is None:
            bad.append(f"{name}: could not resolve world position")
            continue

        roller1_joint = joints_by_name.get(f"{name.removesuffix('_wheel')}_roller1_joint")
        if roller1_joint is not None:
            # Mecanum/Swedish hub: derive the true contact radius from a roller.
            offset = [float(v) for v in roller1_joint.find("origin").get("xyz").split()]
            offset_mag = (offset[0] ** 2 + offset[1] ** 2 + offset[2] ** 2) ** 0.5
            roller_link = links_by_name[roller1_joint.find("child").get("link")]
            roller_r = float(roller_link.find("collision/geometry/cylinder").get("radius"))
            contact_r = offset_mag + roller_r
            n_checked += 1
            if abs(wz - contact_r) > 1e-6:
                bad.append(f"{name}: roller ring contact radius puts ground contact at "
                           f"z={wz - contact_r:.4f}, expected 0")
            hub_r = float(link.find("collision/geometry/cylinder").get("radius"))
            if hub_r >= contact_r:
                bad.append(f"{name}: hub (r={hub_r:.4f}) is not recessed inside the roller "
                           f"ring (contact r={contact_r:.4f}) -- hub would drag on the ground")
            wheel_top = wz + contact_r
            if wheel_top > chassis_lo + 1e-9:
                bad.append(f"{name}: roller ring top (z={wheel_top:.4f}) overlaps the chassis "
                           f"box (bottom face at z={chassis_lo:.4f})")
            continue

        geo = link.find("collision/geometry")
        cyl, sph = geo.find("cylinder"), geo.find("sphere")
        r = float(cyl.get("radius")) if cyl is not None else float(sph.get("radius"))
        lo, hi = wz - r, wz + r
        n_checked += 1
        if abs(lo) > 1e-6:
            bad.append(f"{name}: contact point at z={lo:.4f}, expected 0")
        if hi > chassis_lo + 1e-9:
            bad.append(f"{name}: wheel top (z={hi:.4f}) overlaps the chassis box "
                       f"(bottom face at z={chassis_lo:.4f})")
    if bad:
        return False, "; ".join(bad)
    return True, f"all {n_checked} wheels touch the ground plane and clear the chassis box"


# ---------------------------------------------------------------------------
# (v) artifact completeness  and  (vi) navigation-stack consistency
# ---------------------------------------------------------------------------

_REQUIRED_FILES = (
    "package.xml", "CMakeLists.txt",
    "config/controllers.yaml", "config/nav2_params.yaml",
    "config/expected_tf_tree.json",
    "launch/bringup.launch.py", "launch/simulation.launch.py",
    "launch/navigation.launch.py",
    "rviz/view.rviz", "rviz/nav.rviz",
    "worlds/kin2ros_world.sdf",
    "maps/kin2ros_map.yaml", "maps/kin2ros_map.pgm",
    "scripts/trajectory_publisher.py",
    "behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml",
    "behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml",
)


def check_artifact_completeness(pkg_dir: str) -> tuple[bool, str]:
    """Every artifact referenced by the launch files exists on disk."""
    name = os.path.basename(pkg_dir).replace("_description", "")
    required = list(_REQUIRED_FILES) + [f"urdf/{name}.urdf.xacro"]
    missing = [f for f in required if not os.path.isfile(os.path.join(pkg_dir, f))]
    if missing:
        return False, f"missing artifacts: {missing}"

    import xml.etree.ElementTree as ET
    for relpath in (
        "behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml",
        "behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml",
    ):
        try:
            bt_root = ET.parse(os.path.join(pkg_dir, relpath)).getroot()
        except ET.ParseError as exc:
            return False, f"invalid BT XML {relpath}: {exc}"

        if bt_root.find(".//Spin") is not None:
            return False, f"car-like BT must not contain Spin: {relpath}"

    return True, f"all {len(required)} required artifacts present; BT XML valid and without Spin"


def _point_in_convex(poly, pt, tol=1e-9) -> bool:
    """poly is counter-clockwise (monotone-chain output)."""
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if (x2 - x1) * (pt[1] - y1) - (y2 - y1) * (pt[0] - x1) < -tol:
            return False
    return True


def _get(d, *path):
    """Nested lookup that returns None instead of raising."""
    for k in path:
        if not isinstance(d, dict) or k not in d:
            return None
        d = d[k]
    return d


def _scan_sources(costmap: dict) -> list:
    """Observation sources of every layer listed in ``plugins``, resolved the
    way the costmap does it (layer -> observation_sources -> source block)."""
    out = []
    for layer in costmap.get("plugins", []) or []:
        block = costmap.get(layer)
        if not isinstance(block, dict):
            continue
        names = block.get("observation_sources")
        if not names:
            continue
        for src in str(names).split():
            if isinstance(block.get(src), dict):
                out.append((layer, src, block[src]))
    return out


def check_nav2_consistency(pkg_dir: str) -> tuple[bool, str]:
    """Static cross-artifact consistency of the navigation stack.

    Verifies, without ROS 2, the invariants whose violation caused a robot
    that launches but cannot navigate:
      (a) every frame Nav2 refers to is a link of the URDF (or odom/map);
      (b) the scan frame stamped by Gazebo (gz_frame_id) is the lidar link;
      (c) scan topic / range agree between the sensor and the costmaps;
      (d) the odometry topic Nav2 reads is the one the controller publishes;
      (e) the footprint contains every wheel mounting point and the inflation
          radius exceeds its circumscribed radius;
      (f) AMCL has an initial pose, so map->odom exists;
      (g) the map image exists, its size matches the YAML and its cells
          contain free, occupied and unknown space.
      (i) the AMCL motion model and the tracking controller agree with the
          lateral mobility of the platform;
      (h) on a steering platform: base_footprint at the midpoint of the
          traction axle, steering joint limits that reach the planner
          radius, a tracking controller and behavior trees that respect the
          absence of in-place rotation (see _steering_consistency).
    """
    import ast
    import math
    import re

    name = os.path.basename(pkg_dir).replace("_description", "")
    problems = []

    with open(os.path.join(pkg_dir, "config", "nav2_params.yaml")) as f:
        nav = yaml.safe_load(f)
    with open(os.path.join(pkg_dir, "config", "expected_tf_tree.json")) as f:
        frames = set(json.load(f)["frames"]) | {"odom", "map"}
    urdf_path = os.path.join(pkg_dir, "urdf", f"{name}.urdf.xacro")
    urdf_text = open(urdf_path).read()
    root = ET.parse(urdf_path).getroot()

    # The check reads files that a user may have written by hand, so a
    # missing parameter is reported, never raised. Where a node has a
    # default, the Jazzy default is used, as the node itself would.
    lc = _get(nav, "local_costmap", "local_costmap", "ros__parameters") or {}
    gc = _get(nav, "global_costmap", "global_costmap", "ros__parameters") or {}
    if not lc or not gc:
        problems.append("local or global costmap parameters missing")

    # (a) frames (Jazzy defaults: base_link, odom, map)
    used = {
        _get(nav, "amcl", "ros__parameters", "base_frame_id") or "base_footprint",
        _get(nav, "bt_navigator", "ros__parameters", "robot_base_frame") or "base_link",
        _get(nav, "behavior_server", "ros__parameters", "robot_base_frame") or "base_link",
        lc.get("robot_base_frame", "base_link"), gc.get("robot_base_frame", "base_link"),
        lc.get("global_frame", "map"), gc.get("global_frame", "map"),
    }
    unknown = used - frames
    if unknown:
        problems.append(f"frames not in URDF/TF: {sorted(unknown)}")

    # (b) scan frame
    m = re.search(r"<gz_frame_id>(.*?)</gz_frame_id>", urdf_text)
    if m is None or m.group(1) not in frames:
        problems.append("lidar <gz_frame_id> missing or not a URDF link")

    # (c) scan topic and range
    topic = re.search(r"<sensor[^>]*gpu_lidar.*?<topic>(.*?)</topic>", urdf_text, re.S)
    rmax = re.search(r"<range>\s*<min>.*?</min>\s*<max>(.*?)</max>", urdf_text, re.S)
    for label, cm in (("local", lc), ("global", gc)):
        sources = _scan_sources(cm)
        if not sources:
            problems.append(f"{label} costmap has no observation source")
        for layer, src, scan in sources:
            if topic and scan.get("topic") != topic.group(1):
                problems.append(f"{label} costmap {layer}.{src} topic "
                                f"{scan.get('topic')} != sensor {topic.group(1)}")
            if rmax and float(scan.get("obstacle_max_range", 2.5)) > float(rmax.group(1)):
                problems.append(f"{label} costmap obstacle_max_range exceeds the sensor range")

    # (d) odometry topic vs controller (Jazzy default: odom)
    # A relative name resolves to the same topic in the root namespace.
    odom = "/" + str(_get(nav, "bt_navigator", "ros__parameters", "odom_topic")
                     or "odom").lstrip("/")
    server_odom = "/" + str(_get(nav, "controller_server", "ros__parameters",
                                 "odom_topic") or "odom").lstrip("/")
    if server_odom != odom:
        problems.append("bt_navigator and controller_server odom_topic differ")
    with open(os.path.join(pkg_dir, "config", "controllers.yaml")) as f:
        ctrl = yaml.safe_load(f)
    cm_params = ctrl["controller_manager"]["ros__parameters"]
    ctrl_names = [k for k, v in cm_params.items() if isinstance(v, dict) and "type" in v
                  and k != "joint_state_broadcaster"]
    if not any(odom.startswith(f"/{c}/") for c in ctrl_names):
        problems.append(f"odom topic {odom} does not belong to controller(s) {ctrl_names}")

    # (e) footprint: a polygon, or a circle of robot_radius when no polygon
    # is given (the costmap default, which ignores the shape of the robot)
    fp_text = lc.get("footprint")
    if not fp_text or fp_text == "[]":
        radius = float(lc.get("robot_radius", 0.1))
        fp = [(radius * math.cos(2 * math.pi * k / 32),
               radius * math.sin(2 * math.pi * k / 32)) for k in range(32)]
    else:
        fp = ast.literal_eval(fp_text)
    if len(fp) < 3:
        problems.append("footprint has fewer than 3 vertices")
    else:
        # Mounting points are given in base_link; the footprint is given in
        # base_footprint, so add the offset of base_footprint_joint.
        fpj = next(j for j in root.findall("joint")
                   if j.get("name") == "base_footprint_joint")
        bx, by = (float(v) for v in fpj.find("origin").get("xyz").split()[:2])
        for j in root.findall("joint"):
            par = j.find("parent").get("link")
            ch = j.find("child").get("link")
            if par == "base_link" and (ch.endswith("_wheel") or ch.endswith("_steer_link")):
                x, y = (float(v) for v in j.find("origin").get("xyz").split()[:2])
                x, y = x + bx, y + by
                if not _point_in_convex(fp, (x, y)):
                    problems.append(f"footprint does not contain mounting point of {ch}")
        r_circ = max(math.hypot(x, y) for x, y in fp)
        for label, cm in (("local", lc), ("global", gc)):
            infl = _get(cm, "inflation_layer", "inflation_radius")
            if infl is None or float(infl) <= r_circ:
                problems.append(f"{label} inflation_radius <= circumscribed radius")

    # (f) AMCL initial pose
    amcl = _get(nav, "amcl", "ros__parameters") or {}
    if not (amcl.get("set_initial_pose") and "initial_pose" in amcl):
        problems.append("AMCL has no initial pose (map->odom would never be published)")

    # (g) map
    with open(os.path.join(pkg_dir, "maps", "kin2ros_map.yaml")) as f:
        mp = yaml.safe_load(f)
    pgm_path = os.path.join(pkg_dir, "maps", mp["image"])
    if not os.path.isfile(pgm_path):
        problems.append("map image missing")
    else:
        with open(pgm_path, "rb") as f:
            data = f.read()
        hdr = data.split(b"\n", 3)
        w, h = (int(v) for v in hdr[1].split())
        pix = hdr[3]
        if len(pix) != w * h:
            problems.append("PGM size does not match its header")
        if not ({0, 205, 254} <= set(pix)):
            problems.append("map lacks occupied, free or unknown cells")
        ox, oy = mp["origin"][:2]
        res = mp["resolution"]
        sx, sy, _ = (0.0, 0.0, 0.0)
        ci, cj = int((sx - ox) / res), h - 1 - int((sy - oy) / res)
        if pix[cj * w + ci] != 254:
            problems.append("spawn pose lies on a non-free map cell")

    # (h) steering platforms: what the planner assumes, the vehicle can do
    # (i) motion models agree with the mobility of the platform
    problems += _motion_model_consistency(nav, ctrl)

    try:
        problems += _steering_consistency(pkg_dir, nav, ctrl, root)
    except (KeyError, TypeError, AttributeError, ValueError, StopIteration) as exc:
        problems.append(f"steering-platform parameters missing or malformed ({exc!r})")

    # (l) the kinematics that the controller file encodes is the kinematics
    # of the wheels that the URDF describes
    try:
        problems += _kinematic_roundtrip(ctrl, root)
    except (KeyError, TypeError, AttributeError, ValueError, StopIteration) as exc:
        problems.append(f"wheel kinematics cannot be read from the URDF ({exc!r})")

    # (k) further references between the files (found by mutation testing)
    try:
        problems += _references(pkg_dir, nav, ctrl, root, frames, urdf_text)
    except (KeyError, TypeError, AttributeError, ValueError, StopIteration) as exc:
        problems.append(f"references cannot be read ({exc!r})")

    # (j) the geometry written in the controller file is the geometry of the URDF
    try:
        problems += _controller_geometry(ctrl, root)
    except (KeyError, TypeError, AttributeError, ValueError, StopIteration) as exc:
        problems.append(f"controller geometry cannot be read ({exc!r})")

    if problems:
        return False, "; ".join(problems)
    return True, "frames, topics, ranges, footprint, AMCL pose and map are mutually consistent"


def _joint_position(root, joint_name):
    """Position (x, y, z) of a joint origin in base_footprint, obtained by
    adding the origins of the chain of joints up to base_footprint. Valid
    when the joints above it carry no rotation, which is checked."""
    joints = {j.get("name"): j for j in root.findall("joint")}
    by_child = {j.find("child").get("link"): j for j in root.findall("joint")}
    j = joints[joint_name]
    x = y = z = 0.0
    first = True
    while j is not None:
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
        if not first:
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            if any(abs(a) > 1e-9 for a in rpy):
                raise ValueError(f"rotated parent joint {j.get('name')}")
        x, y, z = x + xyz[0], y + xyz[1], z + xyz[2]
        first = False
        parent = j.find("parent").get("link")
        if parent == "base_footprint":
            return x, y, z
        j = by_child.get(parent)
    raise ValueError(f"{joint_name} is not below base_footprint")


def _controller_geometry(ctrl: dict, root, tol: float = 2e-4) -> list:
    """(j) Wheel radius, separation, wheelbase and track width in the
    controller file equal the URDF values. The effective radius of a wheel is
    the height of its axle above the ground plane of base_footprint (the
    rollers of a roller wheel included); positions are axle positions in
    base_footprint. Tolerance: 0.2 mm, the rounding of the written URDF."""
    out = []

    def pos(n):
        return _joint_position(root, n)

    def near(a, b):
        return abs(float(a) - float(b)) <= tol

    for cname, block in ctrl.items():
        if cname == "controller_manager" or not isinstance(block, dict):
            continue
        p = block.get("ros__parameters") or {}
        if "left_wheel_names" in p and "wheel_separation" in p:      # diff_drive
            left = [pos(n) for n in p["left_wheel_names"]]
            right = [pos(n) for n in p["right_wheel_names"]]
            sep = (sum(q[1] for q in left) / len(left)
                   - sum(q[1] for q in right) / len(right))
            if not near(sep, p["wheel_separation"]):
                out.append(f"{cname}: wheel_separation {p['wheel_separation']} differs "
                           f"from the URDF axle separation {sep:.4f}")
            for side, wheels in (("left", left), ("right", right)):
                r = float(p["wheel_radius"]) * float(p.get(f"{side}_wheel_radius_multiplier", 1.0))
                for q in wheels:
                    if not near(r, q[2]):
                        out.append(f"{cname}: {side} wheel radius {r:.4f} differs from "
                                   f"the URDF axle height {q[2]:.4f}")
        if "front_left_wheel_command_joint_name" in p:
            k = p.get("kinematics", {})
            off = k.get("base_frame_offset", {}) or {}
            ox, oy = float(off.get("x", 0.0)), float(off.get("y", 0.0))
            names = [p[f"{c}_wheel_command_joint_name"]
                     for c in ("front_left", "front_right", "rear_left", "rear_right")]
            if abs(float(off.get("theta", 0.0))) > 1e-9:
                out.append(f"{cname}: base_frame_offset theta {off.get('theta')} rotates the "
                           "odometry with respect to base_footprint")
            for n in names:
                q = pos(n)
                if not near(k["wheels_radius"], q[2]):
                    out.append(f"{cname}: wheels_radius {k['wheels_radius']} differs from "
                               f"the URDF axle height {q[2]:.4f} of {n}")
                proj = abs(q[0] - ox) + abs(q[1] - oy)
                if not near(k["sum_of_robot_center_projection_on_X_Y_axis"], proj):
                    out.append(f"{cname}: sum_of_robot_center_projection_on_X_Y_axis "
                               f"{k['sum_of_robot_center_projection_on_X_Y_axis']} differs "
                               f"from |x|+|y| = {proj:.4f} of {n}")
        if "traction_joints_names" in p and "wheelbase" in p:       # steering library
            tr = [pos(n) for n in p["traction_joints_names"]]
            st = [pos(n) for n in p["steering_joints_names"]]
            wb = (sum(q[0] for q in st) / len(st) - sum(q[0] for q in tr) / len(tr))
            if not near(wb, p["wheelbase"]):
                out.append(f"{cname}: wheelbase {p['wheelbase']} differs from the URDF "
                           f"distance between the axles {wb:.4f}")
            tw = max(q[1] for q in tr) - min(q[1] for q in tr)
            if "traction_track_width" in p and not near(tw, p["traction_track_width"]):
                out.append(f"{cname}: traction_track_width {p['traction_track_width']} "
                           f"differs from the URDF value {tw:.4f}")
            if "steering_track_width" in p and len(st) > 1:
                sw = max(q[1] for q in st) - min(q[1] for q in st)
                if not near(sw, p["steering_track_width"]):
                    out.append(f"{cname}: steering_track_width {p['steering_track_width']} "
                               f"differs from the URDF value {sw:.4f}")
            r = p.get("traction_wheels_radius")
            for q in tr:
                if r is not None and not near(r, q[2]):
                    out.append(f"{cname}: traction_wheels_radius {r} differs from the "
                               f"URDF axle height {q[2]:.4f}")
    return out


def _rpy_matrix(roll, pitch, yaw):
    import numpy as np
    cr, sr, cp, sp, cy, sy = (np.cos(roll), np.sin(roll), np.cos(pitch),
                              np.sin(pitch), np.cos(yaw), np.sin(yaw))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def urdf_wheels(root):
    """Wheel descriptors read back from the URDF: for every driven wheel joint
    (continuous joint named <wheel>_wheel_joint) its position in
    base_footprint, its orientation beta (yaw of the joint), its effective
    radius (axle height) and, for a wheel that carries rollers, the roller
    angle alpha recovered from the roller joints. The roller axis of a roller
    at hub angle theta is +-(cos(alpha) t(theta) + sin(alpha) y), so
    alpha = atan((a . y) / (a . t)) whatever the direction of the joint axis.
    Returns {wheel joint: dict(type, x, y, beta, radius, alpha)}."""
    import math
    import numpy as np
    joints = list(root.findall("joint"))
    out = {}
    for j in joints:
        name = j.get("name")
        if j.get("type") != "continuous" or not name.endswith("_wheel_joint"):
            continue
        parent = j.find("parent").get("link")
        child = j.find("child").get("link")
        o = j.find("origin")
        yaw = float((o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()[2])
        if parent != "base_link":
            out[name] = {"type": "steerable"}
            continue
        x, y, z = _joint_position(root, name)
        rollers = [q for q in joints if q.find("parent").get("link") == child
                   and q.get("type") == "continuous"]
        entry = {"type": "roller" if rollers else "fixed", "x": x, "y": y,
                 "beta": yaw, "radius": z, "alpha": 0.0}
        if rollers:
            alphas = []
            for q in rollers:
                qo = q.find("origin")
                px, _, pz = (float(v) for v in qo.get("xyz").split())
                R = _rpy_matrix(*(float(v) for v in qo.get("rpy", "0 0 0").split()))
                ax = np.array([float(v) for v in q.find("axis").get("xyz").split()])
                a = R @ ax
                th = math.atan2(pz, px)
                t = np.array([-math.sin(th), 0.0, math.cos(th)])
                alphas.append(math.atan(float(a[1]) / float(a @ t)))
            if max(alphas) - min(alphas) > 1e-6:
                raise ValueError(f"rollers of {child} have different angles")
            entry["alpha"] = alphas[0]
        out[name] = entry
    return out


# Inverse kinematics of mecanum_drive_controller (Jazzy), rows fl, fr, rl, rr,
# columns (v_x, v_y, l omega), with l the sum of the projections.
_MECANUM_MODEL = [[1, -1, -1], [1, 1, 1], [1, 1, -1], [1, -1, 1]]


def _kinematic_roundtrip(ctrl, root, rtol=1e-3) -> list:
    """(l) Wheel kinematics read back from the URDF (urdf_wheels) give the
    wheel-speed map of the controller file: the matrices W and E of the
    kinematic bridge, or the inverse kinematics of mecanum_drive_controller.
    Platforms with steerable wheels are covered by (j)."""
    import numpy as np
    from .kinematics import Wheel, KinematicConfig
    wheels = urdf_wheels(root)
    if any(v["type"] == "steerable" for v in wheels.values()):
        return []
    out = []
    bridge = _get(ctrl, "kin2ros_kinematic_bridge", "ros__parameters")
    mec = _get(ctrl, "mecanum_drive_controller", "ros__parameters")
    if bridge:
        names = bridge["wheel_joints"]
        ws = [Wheel(n, wheels[n]["x"], wheels[n]["y"], wheels[n]["radius"], wheels[n]["type"],
                    beta=wheels[n]["beta"], alpha=wheels[n]["alpha"]) for n in names]
        cfg = KinematicConfig("urdf", ws, {"length": 1.0, "width": 1.0},
                              navigation_frame="chassis_center")
        W = cfg.wheel_speed_map()
        E = cfg.twist_estimator()
        n = len(names)
        Wc = np.array(bridge["wheel_speed_map"], dtype=float).reshape(n, 3)
        Ec = np.array(bridge["twist_estimator"], dtype=float).reshape(3, n)
        if np.abs(W - Wc).max() > rtol * max(1.0, np.abs(W).max()):
            i = int(np.abs(W - Wc).max(axis=1).argmax())
            out.append(f"bridge wheel_speed_map row of {names[i]} is not the one of the "
                       f"wheel in the URDF ({np.round(Wc[i], 4).tolist()} vs "
                       f"{np.round(W[i], 4).tolist()})")
        if np.abs(E - Ec).max() > rtol * max(1.0, np.abs(E).max()):
            out.append("bridge twist_estimator is not the estimator of the wheels in the URDF")
    elif mec:
        k = mec["kinematics"]
        r, l = float(k["wheels_radius"]), float(k["sum_of_robot_center_projection_on_X_Y_axis"])
        names = [mec[f"{c}_wheel_command_joint_name"]
                 for c in ("front_left", "front_right", "rear_left", "rear_right")]
        for n, model in zip(names, _MECANUM_MODEL):
            w = wheels[n]
            wh = Wheel(n, w["x"], w["y"], w["radius"], w["type"], beta=w["beta"], alpha=w["alpha"])
            cfg = KinematicConfig("urdf", [wh], {"length": 1.0, "width": 1.0})
            row = cfg.assemble_jacobians()[0][0] / w["radius"]
            ref = np.array([model[0], model[1], model[2] * l]) / r
            if np.abs(row - ref).max() > rtol * np.abs(ref).max():
                out.append(f"{n}: the rollers in the URDF give the row "
                           f"{np.round(row, 3).tolist()}, mecanum_drive_controller assumes "
                           f"{np.round(ref, 3).tolist()}")
    return out


_BT_BEHAVIORS = {"Spin": "spin", "BackUp": "backup", "Wait": "wait",
                 "DriveOnHeading": "drive_on_heading", "AssistedTeleop": "assisted_teleop"}


def _walk(node, path=()):
    if isinstance(node, dict):
        for k, v in node.items():
            yield from _walk(v, path + (k,))
    elif isinstance(node, list):
        for v in node:
            yield from _walk(v, path)
    else:
        yield path, node


def _references(pkg_dir, nav, ctrl, root, frames, urdf_text) -> list:
    """(k) Names and values that one file states and another file uses.

      (k1) every frame named anywhere in the Navigation2 or controller
           parameters (keys ending in 'frame' or 'frame_id') exists;
      (k2) the odometry and base frames of Navigation2 are the frames of the
           transform that the controller publishes;
      (k3) AMCL reads the scan topic of the sensor, within its range;
      (k4) the AMCL initial pose is the spawn pose of the launch file;
      (k5) the planner and controller ids and the behaviors named in the
           behavior trees are loaded by the servers;
      (k6) the command interfaces that the controllers claim exist in the
           ros2_control block of the URDF;
      (k7) the kinematic bridge: E W is an orthogonal projector (Lemma of
           the article), and it reads and writes the topics that
           Navigation2 and the forward controller use.
    """
    import math
    import re
    import numpy as np
    out = []

    # (k1)
    for tree, label in ((nav, "Navigation2"), (ctrl, "controller")):
        for path, v in _walk(tree):
            key = str(path[-1]) if path else ""
            if isinstance(v, str) and (key.endswith("frame") or key.endswith("frame_id")) \
                    and v not in frames:
                out.append(f"{label} parameter {'/'.join(map(str, path[-3:]))} names "
                           f"frame {v!r}, which does not exist")

    # (k2)
    pub = [b["ros__parameters"] for k, b in ctrl.items() if k != "controller_manager"
           and isinstance(b, dict) and "odom_frame_id" in (b.get("ros__parameters") or {})]
    if pub:
        odom_f, base_f = pub[0]["odom_frame_id"], pub[0].get("base_frame_id", "base_link")
        odom_users = {
            "amcl odom_frame_id": _get(nav, "amcl", "ros__parameters", "odom_frame_id") or "odom",
            "local costmap global_frame": _get(nav, "local_costmap", "local_costmap",
                                               "ros__parameters", "global_frame") or "odom",
            "behavior_server local_frame": _get(nav, "behavior_server", "ros__parameters",
                                                "local_frame") or "odom",
        }
        base_users = {
            "amcl base_frame_id": _get(nav, "amcl", "ros__parameters", "base_frame_id") or "base_footprint",
            "bt_navigator robot_base_frame": _get(nav, "bt_navigator", "ros__parameters",
                                                  "robot_base_frame") or "base_link",
            "local costmap robot_base_frame": _get(nav, "local_costmap", "local_costmap",
                                                   "ros__parameters", "robot_base_frame") or "base_link",
            "global costmap robot_base_frame": _get(nav, "global_costmap", "global_costmap",
                                                    "ros__parameters", "robot_base_frame") or "base_link",
            "behavior_server robot_base_frame": _get(nav, "behavior_server", "ros__parameters",
                                                     "robot_base_frame") or "base_link",
        }
        for k, v in odom_users.items():
            if v != odom_f:
                out.append(f"{k} {v!r} is not the odometry frame {odom_f!r} of the controller")
        for k, v in base_users.items():
            if v != base_f:
                out.append(f"{k} {v!r} is not the base frame {base_f!r} of the controller")

    # (k3)
    topic = re.search(r"<sensor[^>]*gpu_lidar.*?<topic>(.*?)</topic>", urdf_text, re.S)
    rmax = re.search(r"<range>\s*<min>.*?</min>\s*<max>(.*?)</max>", urdf_text, re.S)
    amcl = _get(nav, "amcl", "ros__parameters") or {}
    if amcl and topic:
        scan = "/" + str(amcl.get("scan_topic", "scan")).lstrip("/")
        if scan != "/" + topic.group(1).lstrip("/"):
            out.append(f"AMCL scan_topic {scan} is not the sensor topic {topic.group(1)}")
        # laser_max_range above the sensor range is harmless: AMCL uses
        # min(scan.range_max, laser_max_range).

    # (k4)
    launch = os.path.join(pkg_dir, "launch", "simulation.launch.py")
    if amcl and os.path.isfile(launch):
        text = open(launch).read()
        spawn = {}
        for flag, key in (("-x", "x"), ("-y", "y"), ("-Y", "yaw")):
            m = re.search(r'"%s",\s*"([-0-9.eE+]+)"' % re.escape(flag), text)
            if m:
                spawn[key] = float(m.group(1))
        ip = amcl.get("initial_pose") or {}
        for key, val in spawn.items():
            if key in ip and abs(float(ip[key]) - val) > 1e-6:
                out.append(f"AMCL initial pose {key} = {ip[key]} differs from the spawn pose {val}")

    # (k5)
    bt_dir = os.path.join(pkg_dir, "behavior_trees")
    servers = {"": nav}
    for k, v in nav.items():
        if isinstance(v, dict) and "planner_server" in v:
            servers[k + "/"] = v
    behaviors = set(_get(nav, "behavior_server", "ros__parameters", "behavior_plugins") or [])
    controllers = set(_get(nav, "controller_server", "ros__parameters", "controller_plugins") or [])
    if os.path.isdir(bt_dir):
        for fname in sorted(os.listdir(bt_dir)):
            tree = ET.parse(os.path.join(bt_dir, fname))
            for el in tree.iter():
                pid = el.get("planner_id")
                if pid and not pid.startswith("{"):
                    sname = el.get("server_name", "")
                    ns = sname.split("/")[0] + "/" if "/" in sname else ""
                    srv = servers.get(ns, nav)
                    plugins = _get(srv, "planner_server", "ros__parameters", "planner_plugins") or []
                    if pid not in plugins:
                        out.append(f"{fname}: planner_id {pid!r} is not loaded by the "
                                   f"{ns or 'main '}planner server")
                cid = el.get("controller_id")
                ids = [cid] if cid and not cid.startswith("{") else []
                ids += re.findall(r"controller\s*:=\s*'([^']+)'", el.get("code", ""))
                for c in ids:
                    if c not in controllers:
                        out.append(f"{fname}: controller id {c!r} is not loaded by the controller server")
                if el.tag in _BT_BEHAVIORS and el.get("server_name") is None \
                        and _BT_BEHAVIORS[el.tag] not in behaviors:
                    out.append(f"{fname}: {el.tag} needs the behavior "
                               f"{_BT_BEHAVIORS[el.tag]!r}, which is not loaded")

    # (k6)
    rc = {}
    for rcb in root.iter("ros2_control"):
        for j in rcb.findall("joint"):
            rc[j.get("name")] = {c.get("name") for c in j.findall("command_interface")}
    def need(joint, iface, who):
        if joint in rc and iface not in rc[joint]:
            out.append(f"{who} commands {joint} through {iface!r}, which the URDF does not offer")
    for cname, block in ctrl.items():
        p = (block or {}).get("ros__parameters") if isinstance(block, dict) else None
        if not p or cname == "controller_manager":
            continue
        if "interface_name" in p:
            for j in p.get("joints", []):
                need(j, p["interface_name"], cname)
        for key in ("left_wheel_names", "right_wheel_names", "traction_joints_names"):
            for j in p.get(key, []):
                need(j, "velocity", cname)
        for j in p.get("steering_joints_names", []):
            need(j, "position", cname)
        for c in ("front_left", "front_right", "rear_left", "rear_right"):
            if f"{c}_wheel_command_joint_name" in p:
                need(p[f"{c}_wheel_command_joint_name"], "velocity", cname)

    # (k8) every costmap (main ones and those of further planner servers):
    # sensor topic and ranges, LiDAR below max_obstacle_height, one footprint,
    # inflation beyond it, map from the map server; the behavior server reads
    # the topics that the costmaps publish
    costmaps = []
    for top, v in nav.items():
        if not isinstance(v, dict):
            continue
        for name in ("local_costmap", "global_costmap"):
            cm = _get(v, name, "ros__parameters") if top == name else _get(v, name, name, "ros__parameters")
            if cm:
                costmaps.append((f"{top}/{name}" if top != name else name, cm))
    rmin = re.search(r"<range>\s*<min>(.*?)</min>", urdf_text, re.S)
    try:
        lidar_z = _joint_position(root, "laser_joint")[2]
    except (KeyError, ValueError):
        lidar_z = None
    fps = {str(cm.get("footprint")) for _, cm in costmaps}
    if len(fps) > 1:
        out.append("the costmaps use different footprints")
    for label, cm in costmaps:
        for layer in cm.get("plugins", []) or []:
            block = cm.get(layer)
            if isinstance(block, dict) and "observation_sources" in block:
                for src in str(block["observation_sources"]).split():
                    if not isinstance(block.get(src), dict):
                        out.append(f"{label} {layer}: observation source {src!r} has no "
                                   "parameters (it would subscribe to no topic)")
        if "obstacle_layer" in (cm.get("plugins") or []) and not _scan_sources(cm):
            out.append(f"{label} has an obstacle layer without observation source")
        for layer, src, scan in _scan_sources(cm):
            if topic and "/" + str(scan.get("topic", "")).lstrip("/") != "/" + topic.group(1).lstrip("/"):
                out.append(f"{label} {layer}.{src} topic {scan.get('topic')} is not the sensor topic")
            if rmax and float(scan.get("raytrace_max_range", 3.0)) > float(rmax.group(1)) + 1e-9:
                out.append(f"{label} raytrace_max_range exceeds the sensor range")
            if rmax and float(scan.get("obstacle_max_range", 2.5)) > float(rmax.group(1)) + 1e-9:
                out.append(f"{label} obstacle_max_range exceeds the sensor range")
            if lidar_z is not None and float(scan.get("max_obstacle_height", 2.0)) <= lidar_z:
                out.append(f"{label} max_obstacle_height is below the LiDAR, which drops every return")
        infl = _get(cm, "inflation_layer", "inflation_radius")
        fp = cm.get("footprint")
        if infl is not None and fp and fp != "[]":
            pts = yaml.safe_load(fp)
            if float(infl) <= max(math.hypot(a, b) for a, b in pts):
                out.append(f"{label} inflation_radius <= circumscribed radius")
        st = cm.get("static_layer")
        if isinstance(st, dict) and "/" + str(st.get("map_topic", "map")).lstrip("/") != "/map":
            out.append(f"{label} static layer reads {st.get('map_topic')}, not the map server topic /map")
    bs = _get(nav, "behavior_server", "ros__parameters") or {}
    for key, default in (("local_costmap_topic", "local_costmap/costmap_raw"),
                         ("global_costmap_topic", "global_costmap/costmap_raw"),
                         ("local_footprint_topic", "local_costmap/published_footprint"),
                         ("global_footprint_topic", "global_costmap/published_footprint")):
        if str(bs.get(key, default)).lstrip("/") != default:
            out.append(f"behavior_server {key} {bs.get(key)} is not the topic {default} "
                       "that the costmap publishes")
    world = os.path.join(pkg_dir, "worlds", "kin2ros_world.sdf")
    if lidar_z is not None and os.path.isfile(world):
        for model in ET.parse(world).getroot().iter("model"):
            if model.get("name") == "ground_plane":
                continue
            for size in model.iter("size"):
                vals = [float(v) for v in size.text.split()]
                if len(vals) == 3 and vals[2] <= lidar_z:
                    out.append(f"world obstacle {model.get('name')} is lower than the LiDAR "
                               "and is not seen by it")
                break

    # (k7)
    bridge = _get(ctrl, "kin2ros_kinematic_bridge", "ros__parameters")
    if bridge:
        n = len(bridge["wheel_joints"])
        W = np.array(bridge["wheel_speed_map"], dtype=float).reshape(n, 3)
        E = np.array(bridge["twist_estimator"], dtype=float).reshape(3, n)
        P = E @ W
        if np.abs(P @ P - P).max() > 1e-6 or np.abs(P - P.T).max() > 1e-6:
            out.append("bridge maps: E W is not an orthogonal projector, so the odometry "
                       "of an executed command is not the command")
        nav_odom = "/" + str(_get(nav, "controller_server", "ros__parameters", "odom_topic")
                             or "odom").lstrip("/")
        if "/" + str(bridge.get("odom_topic", "")).lstrip("/") != nav_odom:
            out.append(f"bridge odom_topic {bridge.get('odom_topic')} is not the topic "
                       f"{nav_odom} that Navigation2 reads")
        fwd = [k for k, b in ctrl.items() if isinstance(b, dict) and
               "interface_name" in (b.get("ros__parameters") or {})]
        if not any(bridge.get("commands_topic") == f"/{k}/commands" for k in fwd):
            out.append(f"bridge commands_topic {bridge.get('commands_topic')} is not the input "
                       f"of a forward command controller {fwd}")
        if bridge.get("wheel_joints") != next(
                (ctrl[k]["ros__parameters"].get("joints") for k in fwd), None):
            out.append("bridge wheel_joints differ from the joints of the forward controller")
        nl = os.path.join(pkg_dir, "launch", "navigation.launch.py")
        if os.path.isfile(nl) and str(bridge.get("cmd_topic")) not in open(nl).read():
            out.append(f"Navigation2 does not publish on the bridge cmd_topic "
                       f"{bridge.get('cmd_topic')}")
    return out


# Controllers whose platform can move sideways (delta_m = 3).
_OMNIDIRECTIONAL_CONTROLLERS = {
    "mecanum_drive_controller/MecanumDriveController",
    "omni_wheel_drive_controller/OmniWheelDriveController",
}


def _lateral_mobility(ctrl: dict):
    """True if the platform can move sideways, False if it cannot, None if
    the controller file does not tell. Read from the controller file only:
    the controller type for stock controllers, and for the kinematic bridge
    the rank of E W, which is the feasible projection P (rank = delta_m)."""
    import numpy as np

    cm = _get(ctrl, "controller_manager", "ros__parameters") or {}
    types = {v.get("type") for v in cm.values() if isinstance(v, dict)}
    if types & _OMNIDIRECTIONAL_CONTROLLERS:
        return True
    bridge = _get(ctrl, "kin2ros_kinematic_bridge", "ros__parameters")
    if bridge:
        n = len(bridge["wheel_joints"])
        W = np.array(bridge["wheel_speed_map"], dtype=float).reshape(n, 3)
        E = np.array(bridge["twist_estimator"], dtype=float).reshape(3, n)
        return int(np.linalg.matrix_rank(E @ W, tol=1e-9)) == 3
    if types:
        return False
    return None


def _motion_model_consistency(nav: dict, ctrl: dict) -> list:
    """(i) AMCL and the tracking controller assume the mobility that the
    controller file gives the platform: an omnidirectional platform needs the
    omnidirectional AMCL model and a controller that commands v_y; a platform
    without lateral mobility must not be modelled as omnidirectional."""
    lateral = _lateral_mobility(ctrl)
    if lateral is None:
        return []
    out = []
    amcl_model = str(_get(nav, "amcl", "ros__parameters", "robot_model_type")
                     or "nav2_amcl::DifferentialMotionModel")
    if lateral != ("Omni" in amcl_model):
        out.append(f"AMCL motion model {amcl_model} does not match a platform "
                   f"{'with' if lateral else 'without'} lateral mobility")
    server = _get(nav, "controller_server", "ros__parameters") or {}
    for cid in server.get("controller_plugins", []) or []:
        block = server.get(cid) or {}
        if "MPPI" in str(block.get("plugin", "")):
            model = str(block.get("motion_model", "DiffDrive"))
            if lateral != (model == "Omni"):
                out.append(f"MPPI motion model {model} does not match a platform "
                           f"{'with' if lateral else 'without'} lateral mobility")
        elif lateral and "RegulatedPurePursuit" in str(block.get("plugin", "")):
            out.append("pure pursuit cannot command the lateral velocity of an "
                       "omnidirectional platform")
    return out


def _steering_consistency(pkg_dir, nav, ctrl, root) -> list:
    """Invariants of a platform driven by a steering controller.

      (h1) the traction axle passes through base_footprint: the steering
           controllers integrate the odometry at its midpoint, and the
           planner curves and pursuit arcs describe the path of that point;
      (h2) every steering joint can reach the angle that the planner radius
           asks of the inner wheel, atan(l / (R - e));
      (h3) the tracking controller does not rotate in place, the forward
           planner and its tracker do not reverse, and the end-of-path
           interpolation has the fixed lookahead it depends on;
      (h4) the behavior trees do not spin and do not replan on a timer;
      (h5) reversing is complete or absent: a second planner server with the
           Reeds-Shepp model, the same radius and the same footprint, a
           tracker that accepts direction changes, a launch file that starts
           that server and trees that refer to both, or none of them; and no
           planner server hosts two motion models (SmacPlannerHybrid keeps
           the model in static storage).
    """
    import math

    steering = [(k, v) for k, v in ctrl.items()
                if isinstance(v, dict) and "ros__parameters" in v
                and "steering_joints_names" in v["ros__parameters"]]
    if not steering:
        return []
    out = []
    params = steering[0][1]["ros__parameters"]
    wb = float(params["wheelbase"])

    fpj = next(j for j in root.findall("joint")
               if j.get("name") == "base_footprint_joint")
    bx, by = (float(v) for v in fpj.find("origin").get("xyz").split()[:2])

    def mount(joint_name):
        """Position of a joint in base_footprint, following fixed parents."""
        j = next(j for j in root.findall("joint") if j.get("name") == joint_name)
        x, y = (float(v) for v in j.find("origin").get("xyz").split()[:2])
        parent = j.find("parent").get("link")
        if parent != "base_link":
            pj = next(q for q in root.findall("joint")
                      if q.find("child").get("link") == parent)
            px, py = (float(v) for v in pj.find("origin").get("xyz").split()[:2])
            x, y = x + px, y + py
        return x + bx, y + by, j

    # (h1)
    traction = [mount(n) for n in params["traction_joints_names"]]
    if any(abs(x) > 1e-6 for x, _, _ in traction):
        out.append("traction axle does not pass through base_footprint")
    y_mid = sum(y for _, y, _ in traction) / len(traction)
    if abs(y_mid) > 1e-6:
        out.append("base_footprint is not at the midpoint of the traction axle")

    # (h2)
    planner = nav["planner_server"]["ros__parameters"]["GridBased"]
    r_plan = planner.get("minimum_turning_radius")
    if r_plan is None:
        out.append("steering platform without a minimum-turning-radius planner")
    else:
        for name in params["steering_joints_names"]:
            x, y, j = mount(name)
            if abs(x - wb) > 1e-6:
                out.append(f"{name} is not one wheelbase ahead of the traction axle")
            limit = float(j.find("limit").get("upper"))
            r_joint = wb / math.tan(limit) + abs(y - y_mid)
            if r_joint > float(r_plan) + 1e-3:
                out.append(
                    f"{name} limits the turning radius to {r_joint:.3f} m, above "
                    f"the planner radius {float(r_plan):.3f} m")

    # (h3)
    follow = nav["controller_server"]["ros__parameters"]["FollowPath"]
    if follow.get("use_rotate_to_heading", True):
        out.append("tracking controller rotates in place on a steering platform")
    if planner.get("motion_model_for_search") != "DUBIN":
        out.append("the first planner server does not plan forward paths")
    if follow.get("allow_reversing", False):
        out.append("FollowPath reverses on the paths of the forward planner")
    cs = nav["controller_server"]["ros__parameters"]
    for cid in cs.get("controller_plugins", []):
        block = cs.get(cid) or {}
        if block.get("interpolate_curvature_after_goal") and \
                not block.get("use_fixed_curvature_lookahead"):
            out.append(f"{cid}: interpolate_curvature_after_goal needs "
                       "use_fixed_curvature_lookahead")
    checker = nav["controller_server"]["ros__parameters"]["general_goal_checker"]
    if checker.get("stateful", True):
        out.append("stateful goal checker on a platform that cannot rotate "
                   "in place (a goal at the current position is reported as "
                   "reached when only the heading matches)")
    if "spin" in nav["behavior_server"]["ros__parameters"]["behavior_plugins"]:
        out.append("behavior server loads Spin on a steering platform")

    # (h4)
    bt_dir = os.path.join(pkg_dir, "behavior_trees")
    for fname in sorted(os.listdir(bt_dir)):
        tree = ET.parse(os.path.join(bt_dir, fname)).getroot()
        if tree.find(".//Spin") is not None:
            out.append(f"{fname} contains Spin")
        for rate in tree.iter("RateController"):
            if rate.find(".//IsPathValid") is None:
                out.append(f"{fname} replans on a timer")

    # (h5)
    from .behavior_tree_generator import (REVERSING_NAMESPACE,
                                          REVERSING_CONTROLLER)
    controller = nav["controller_server"]["ros__parameters"]
    second = nav.get(REVERSING_NAMESPACE)
    launch_text = open(os.path.join(
        pkg_dir, "launch", "navigation.launch.py")).read()
    in_launch = f'namespace="{REVERSING_NAMESPACE}"' in launch_text
    in_trees = []
    for fname in sorted(os.listdir(bt_dir)):
        text = open(os.path.join(bt_dir, fname)).read()
        in_trees.append(f'server_name="{REVERSING_NAMESPACE}/' in text
                        and f"'{REVERSING_CONTROLLER}'" in text)
    for server in [nav["planner_server"]] + ([second["planner_server"]]
                                             if second else []):
        sp = server["ros__parameters"]
        models = {sp[n].get("motion_model_for_search")
                  for n in sp["planner_plugins"]}
        if len(models) > 1:
            out.append("a planner server hosts two motion models")
    if second is None:
        if in_launch or any(in_trees) or \
                REVERSING_CONTROLLER in controller["controller_plugins"]:
            out.append("reversing artifacts without a reversing planner")
    else:
        rev = second["planner_server"]["ros__parameters"]["GridBased"]
        if rev.get("motion_model_for_search") != "REEDS_SHEPP":
            out.append("the reversing planner does not use Reeds-Shepp")
        if rev.get("minimum_turning_radius") != r_plan:
            out.append("the two planners use different turning radii")
        rev_cm = second["global_costmap"]["global_costmap"]["ros__parameters"]
        main_cm = nav["global_costmap"]["global_costmap"]["ros__parameters"]
        if rev_cm["footprint"] != main_cm["footprint"]:
            out.append("the two planners use different footprints")
        if not str(rev_cm["static_layer"].get("map_topic", "")).startswith("/"):
            out.append("the reversing costmap needs an absolute map topic")
        tracker = controller.get(REVERSING_CONTROLLER, {})
        if REVERSING_CONTROLLER not in controller["controller_plugins"] \
                or not tracker.get("allow_reversing", False):
            out.append("no tracking controller for reversing paths")
        if tracker.get("use_rotate_to_heading", True):
            out.append("the reversing tracker rotates in place")
        if not in_launch:
            out.append("navigation.launch.py does not start the reversing "
                       "planner")
        if not all(in_trees):
            out.append("a behavior tree does not use the reversing planner")
    return out


def validate_package(pkg_dir: str) -> dict:
    """Runs checks (i)-(iii) against a package produced by pipeline.generate_package."""
    name = os.path.basename(pkg_dir).replace("_description", "")
    urdf_path = os.path.join(pkg_dir, "urdf", f"{name}.urdf.xacro")
    ctrl_path = os.path.join(pkg_dir, "config", "controllers.yaml")
    tf_path = os.path.join(pkg_dir, "config", "expected_tf_tree.json")

    def guarded(check, *args):
        # A check that cannot read its input reports a failure; it never
        # stops the remaining checks.
        try:
            return check(*args)
        except Exception as exc:  # noqa: BLE001
            return False, f"check could not read the package ({type(exc).__name__}: {exc})"

    results = {}
    results["urdf_well_formed"] = guarded(check_urdf_well_formed, urdf_path)
    results["joint_crossrefs"] = guarded(check_joint_crossrefs, urdf_path, ctrl_path)
    results["tf_tree_connected"] = guarded(check_tf_tree_connected, tf_path)
    results["wheels_touch_ground"] = guarded(check_wheels_touch_ground, urdf_path)

    results["artifact_completeness"] = guarded(check_artifact_completeness, pkg_dir)
    results["nav2_consistency"] = guarded(check_nav2_consistency, pkg_dir)

    passed = sum(1 for ok, _ in results.values() if ok)
    total = len(results)
    return {"name": name, "results": results, "passed": passed, "total": total}

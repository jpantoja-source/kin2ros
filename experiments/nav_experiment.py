#!/usr/bin/env python3
"""
Closed-loop navigation experiment for a Kin2ROS-generated package.

Run it in a third terminal while `simulation.launch.py` and `navigation.launch.py`
are already up (both with use_sim_time):

    python3 experiments/nav_experiment.py --arch differential --repeats 5 \
        --out results/differential.csv

For every repetition and every goal in goals.yaml the script
  1. navigates back to the start pose (not measured),
  2. sends the goal through the NavigateToPose action and records
       success, time to goal (simulated time), travelled path length (odometry),
       length of the first global plan, number of recoveries (action feedback),
       final position/heading error (TF map -> base_footprint),
       LiDAR proximity events (a proxy, see --collision-range), and the
       ground-truth clearance: the distance between the robot footprint,
       placed at the pose that Gazebo reports for the robot model, and the
       walls and obstacles of the generated world. A contact is counted when
       that distance reaches zero.

The footprint is read from the package's nav2_params.yaml and the obstacle
boxes from its world SDF, so the measure uses the same geometry as the
navigation stack and the simulator. The ground-truth poses are bridged from
Gazebo by a ros_gz_bridge process that this script starts and stops.

Output: one CSV row per run. Use aggregate_results.py afterwards.
Requires: ROS 2 Jazzy, nav2_msgs, tf2_ros, PyYAML.
"""
import argparse
import csv
import math
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Empty
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

ODOM_TOPICS = {
    "differential": "/diff_drive_controller/odom",
    "omni3": "/kin2ros_pseudoinverse_controller/odom",
    "tricycle": "/tricycle_steering_controller/odometry",
    "mecanum": "/mecanum_drive_controller/odometry",
    "ackermann": "/ackermann_steering_controller/odometry",
    "heterogeneous": "/kin2ros_pseudoinverse_controller/odom",
}
PACKAGES = {
    "differential": "diff_bot_description",
    "omni3": "omni3_bot_description",
    "tricycle": "tricycle_bot_description",
    "mecanum": "mecanum_bot_description",
    "ackermann": "ackermann_bot_description",
    "heterogeneous": "hetero_bot_description",
}
FIELDS = ["arch", "repeat", "goal", "success", "status", "time_s", "path_m", "plan_m",
          "path_ratio", "collisions", "recoveries", "xy_err_m", "yaw_err_rad", "min_range_m",
          "contacts", "min_clearance_m", "gt_path_m", "gt_xy_err_m", "gt_yaw_err_rad"]
CONTACT_RELEASE = 0.02      # [m] clearance that ends a contact episode


# ---- ground-truth geometry ------------------------------------------------

def load_footprint(share):
    """Footprint polygon of the package, in base_footprint (counter-clockwise)."""
    import ast
    with open(os.path.join(share, "config", "nav2_params.yaml")) as f:
        nav = yaml.safe_load(f)
    fp = nav["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
    return [(float(x), float(y)) for x, y in ast.literal_eval(fp)]


def load_world(share):
    """World name and the obstacle boxes (walls included) as polygons."""
    root = ET.parse(os.path.join(share, "worlds", "kin2ros_world.sdf")).getroot()
    world = root.find("world")
    boxes = []
    for model in world.findall("model"):
        if model.get("name") == "ground_plane":
            continue
        size = model.find(".//collision/geometry/box/size")
        pose = model.find("pose")
        if size is None:
            continue
        sx, sy = (float(v) for v in size.text.split()[:2])
        px, py, _, _, _, yaw = (float(v) for v in pose.text.split())
        boxes.append(transform([(-sx / 2, -sy / 2), (sx / 2, -sy / 2),
                                (sx / 2, sy / 2), (-sx / 2, sy / 2)], px, py, yaw))
    return world.get("name"), boxes


def transform(poly, x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v) for u, v in poly]


def _axes(poly):
    n = len(poly)
    for i in range(n):
        (x1, y1), (x2, y2) = poly[i], poly[(i + 1) % n]
        yield (y1 - y2, x2 - x1)


def _overlap(a, b):
    """Separating-axis test for two convex polygons."""
    for ax in list(_axes(a)) + list(_axes(b)):
        pa = [ax[0] * x + ax[1] * y for x, y in a]
        pb = [ax[0] * x + ax[1] * y for x, y in b]
        if max(pa) < min(pb) or max(pb) < min(pa):
            return False
    return True


def _point_segment(p, a, b):
    ax, ay = b[0] - a[0], b[1] - a[1]
    t = ((p[0] - a[0]) * ax + (p[1] - a[1]) * ay) / max(ax * ax + ay * ay, 1e-18)
    t = min(1.0, max(0.0, t))
    return math.hypot(p[0] - a[0] - t * ax, p[1] - a[1] - t * ay)


def polygon_distance(a, b):
    """Euclidean distance between two convex polygons, zero if they touch."""
    if _overlap(a, b):
        return 0.0
    d = float("inf")
    for P, Q in ((a, b), (b, a)):
        for p in P:
            for i in range(len(Q)):
                d = min(d, _point_segment(p, Q[i], Q[(i + 1) % len(Q)]))
    return d


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def path_length(path):
    pts = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
    return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


class Runner(Node):
    def __init__(self, args):
        super().__init__("kin2ros_nav_experiment")
        self.args = args
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.init_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.create_subscription(Odometry, ODOM_TOPICS[args.arch], self.on_odom, 20)
        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, 10)
        self.footprint = load_footprint(args.share)
        self.world_name, self.boxes = load_world(args.share)
        self.gt_pose = None
        self.create_subscription(TFMessage, "/kin2ros/ground_truth", self.on_ground_truth, 10)
        self.recording = False
        self.reset_metrics()

    # ---- metric collection -------------------------------------------------
    def reset_metrics(self):
        self.path_m = 0.0
        self.last_xy = None
        self.plan_m = None
        self.capture_plan = False
        self.collisions = 0
        self.in_contact = False
        self.min_range = float("inf")
        self.recoveries = 0
        self.contacts = 0
        self.gt_in_contact = False
        self.min_clearance = float("inf")
        self.gt_path_m = 0.0
        self.gt_last_xy = None

    def on_ground_truth(self, msg):
        """Pose of the robot model in the Gazebo world frame, which is the
        map frame of the generated map. The bridge may or may not carry the
        entity names; without names, the first entry of the dynamic poses is
        the robot model, the only dynamic model of the world."""
        tfs = msg.transforms
        if not tfs:
            return
        t = next((x for x in tfs if x.child_frame_id == self.args.model), tfs[0])
        tr, q = t.transform.translation, t.transform.rotation
        self.gt_pose = (tr.x, tr.y, quat_to_yaw(q))
        if not self.recording:
            return
        xy = (tr.x, tr.y)
        if self.gt_last_xy is not None:
            self.gt_path_m += math.dist(xy, self.gt_last_xy)
        self.gt_last_xy = xy
        body = transform(self.footprint, *self.gt_pose)
        c = min(polygon_distance(body, b) for b in self.boxes)
        self.min_clearance = min(self.min_clearance, c)
        if not self.gt_in_contact and c <= 0.0:
            self.gt_in_contact = True
            self.contacts += 1
        elif self.gt_in_contact and c > CONTACT_RELEASE:
            self.gt_in_contact = False

    def on_odom(self, msg):
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.recording and self.last_xy is not None:
            self.path_m += math.dist(xy, self.last_xy)
        self.last_xy = xy

    def on_plan(self, msg):
        if self.capture_plan and self.plan_m is None and len(msg.poses) > 1:
            self.plan_m = path_length(msg)

    def on_scan(self, msg):
        if not self.recording:
            return
        valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
        if not valid:
            return
        r = min(valid)
        self.min_range = min(self.min_range, r)
        d = self.args.collision_range
        if not self.in_contact and r < d:
            self.in_contact = True
            self.collisions += 1
        elif self.in_contact and r > d + 0.05:     # hysteresis: one event per episode
            self.in_contact = False

    # ---- helpers -----------------------------------------------------------
    def spin_for(self, seconds):
        end = self.get_clock().now() + Duration(seconds=seconds)
        while rclpy.ok() and self.get_clock().now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def pose_msg(self, x, y, yaw):
        m = PoseStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = yaw_to_quat(yaw)
        return m

    def at_pose(self, x, y, yaw, xy_tol=0.15, yaw_tol=0.15):
        """True when the robot is already at (x, y, yaw). Asking Nav2 for a
        goal that coincides with the current pose yields a one-pose plan,
        which the controller server rejects."""
        p = self.current_pose()
        if p is None:
            return False
        dyaw = math.atan2(math.sin(p[2] - yaw), math.cos(p[2] - yaw))
        return math.hypot(p[0] - x, p[1] - y) <= xy_tol and abs(dyaw) <= yaw_tol

    def current_pose(self):
        try:
            t = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:
            return None
        return t.transform.translation.x, t.transform.translation.y, quat_to_yaw(t.transform.rotation)

    def set_initial_pose(self, x, y, yaw):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = yaw_to_quat(yaw)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05
        m.pose.covariance[35] = 0.05
        for _ in range(5):
            self.init_pub.publish(m)
            self.spin_for(0.3)
        self.nomotion_updates()

    def nomotion_updates(self, n=15):
        """Let AMCL align the pose with the scan while the robot stands still.

        AMCL only updates its filter after the robot moves, so a small error
        in the initial heading stays visible (scan rotated against the map)
        until the first motion. The no-motion update service forces updates.
        """
        cli = self.create_client(Empty, "/request_nomotion_update")
        if not cli.wait_for_service(timeout_sec=2.0):
            return
        for _ in range(n):
            cli.call_async(Empty.Request())
            self.spin_for(0.2)

    def wait_ready(self):
        self.get_logger().info("waiting for sim clock, navigate_to_pose, TF map->base_footprint "
                               "and the ground-truth pose ...")
        deadline = time.time() + self.args.startup_timeout
        while rclpy.ok() and time.time() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if (self.client.wait_for_server(timeout_sec=0.1) and self.current_pose() is not None
                    and self.gt_pose is not None):
                return True
        return False

    def check_ground_truth(self):
        """The ground-truth entry must be the robot: compare it with the
        localization estimate at the start."""
        p, g = self.current_pose(), self.gt_pose
        if p is None or g is None:
            return False
        d = math.dist(p[:2], g[:2])
        self.get_logger().info(f"ground truth ({g[0]:.3f}, {g[1]:.3f}, {g[2]:.3f}) vs localization "
                               f"({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}): {d:.3f} m apart")
        return d < 0.3

    def navigate(self, x, y, yaw, timeout, measure):
        """Send one goal. Returns a dict with the outcome."""
        self.reset_metrics()
        # The first plan can arrive before the goal handle does, and a stack
        # that replans only on events publishes no second one.
        self.capture_plan = measure
        goal = NavigateToPose.Goal()
        goal.pose = self.pose_msg(x, y, yaw)
        send = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        while rclpy.ok() and not send.done():
            rclpy.spin_once(self, timeout_sec=0.05)
        handle = send.result()
        if not handle.accepted:
            return {"success": 0, "status": "REJECTED", "time_s": 0.0}
        t0 = self.get_clock().now()
        self.recording = measure
        self.last_xy = None
        result = handle.get_result_async()
        status = "TIMEOUT"
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if result.done():
                status = {GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED", GoalStatus.STATUS_ABORTED: "ABORTED",
                          GoalStatus.STATUS_CANCELED: "CANCELED"}.get(result.result().status, "UNKNOWN")
                break
            if (self.get_clock().now() - t0).nanoseconds * 1e-9 > timeout:
                cancel = handle.cancel_goal_async()
                while rclpy.ok() and not cancel.done():
                    rclpy.spin_once(self, timeout_sec=0.05)
                break
        elapsed = (self.get_clock().now() - t0).nanoseconds * 1e-9
        self.recording = False
        self.capture_plan = False
        self.spin_for(1.0)                      # let the robot settle before reading the pose
        pose = self.current_pose()
        out = {"success": int(status == "SUCCEEDED"), "status": status, "time_s": elapsed}
        if pose is not None:
            out["xy_err_m"] = math.dist(pose[:2], (x, y))
            out["yaw_err_rad"] = abs(wrap(pose[2] - yaw))
        if self.gt_pose is not None:
            out["gt_xy_err_m"] = math.dist(self.gt_pose[:2], (x, y))
            out["gt_yaw_err_rad"] = abs(wrap(self.gt_pose[2] - yaw))
        return out

    def on_feedback(self, fb):
        self.recoveries = max(self.recoveries, fb.feedback.number_of_recoveries)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--arch", required=True, choices=sorted(ODOM_TOPICS))
    p.add_argument("--goals", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "goals.yaml"))
    p.add_argument("--repeats", type=int, default=3)
    p.add_argument("--timeout", type=float, default=120.0, help="per-goal timeout [s of simulated time]")
    p.add_argument("--startup-timeout", type=float, default=300.0,
                   help="wall-clock seconds to wait for Nav2 (the car-like planner precomputes a table at startup)")
    p.add_argument("--collision-range", type=float, default=0.22,
                   help="LiDAR range [m] below which a proximity (contact) event is counted")
    p.add_argument("--package", default=None,
                   help="generated package (default: the one of --arch); its footprint and world are used")
    p.add_argument("--model", default=None, help="Gazebo model name of the robot (default: package name "
                   "without _description)")
    p.add_argument("--out", default=None)
    args, ros_args = p.parse_known_args()
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    args.package = args.package or PACKAGES[args.arch]
    args.model = args.model or args.package.replace("_description", "")
    args.share = get_package_share_directory(args.package)
    args.out = args.out or f"results/{args.arch}.csv"
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)

    spec = yaml.safe_load(open(args.goals))
    start = spec["start"]

    rclpy.init(args=ros_args + ["--ros-args", "-p", "use_sim_time:=true"])
    node = Runner(args)
    # Ground-truth poses of the dynamic models, bridged from Gazebo.
    bridge_exe = os.path.join(get_package_prefix("ros_gz_bridge"), "lib", "ros_gz_bridge", "parameter_bridge")
    gz_topic = f"/world/{node.world_name}/dynamic_pose/info"
    bridge = subprocess.Popen([bridge_exe, f"{gz_topic}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                               "--ros-args", "-r", f"{gz_topic}:=/kin2ros/ground_truth"],
                              stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        run(node, args, spec, start)
    finally:
        bridge.terminate()
        node.destroy_node()
        rclpy.shutdown()
    print(f"results written to {args.out}")


def run(node, args, spec, start):
    if not node.wait_ready():
        node.get_logger().error("Nav2, the simulation or the ground-truth bridge is not up (see README).")
        sys.exit(1)
    node.set_initial_pose(start["x"], start["y"], start["yaw"])
    if not node.check_ground_truth():
        node.get_logger().error("the ground-truth pose does not match the robot; pass --model")
        sys.exit(1)

    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        w.writeheader()
        for rep in range(1, args.repeats + 1):
            for g in spec["goals"]:
                node.get_logger().info(f"[{args.arch}] repeat {rep}/{args.repeats}, goal {g['id']}: returning to start")
                if node.at_pose(start["x"], start["y"], start["yaw"]):
                    back = {"success": 1, "status": "ALREADY_AT_START"}
                else:
                    back = node.navigate(start["x"], start["y"], start["yaw"], args.timeout, measure=False)
                if not back["success"]:
                    node.get_logger().warn(f"could not return to start ({back['status']}); trying to continue")
                node.get_logger().info(f"[{args.arch}] repeat {rep}/{args.repeats}, goal {g['id']}: navigating")
                r = node.navigate(g["x"], g["y"], g["yaw"], args.timeout, measure=True)
                plan = node.plan_m
                row = {
                    "arch": args.arch, "repeat": rep, "goal": g["id"],
                    "success": r["success"], "status": r["status"], "time_s": round(r["time_s"], 3),
                    "path_m": round(node.path_m, 4),
                    "plan_m": "" if plan is None else round(plan, 4),
                    "path_ratio": "" if not plan else round(node.path_m / plan, 4),
                    "collisions": node.collisions, "recoveries": node.recoveries,
                    "xy_err_m": round(r.get("xy_err_m", float("nan")), 4),
                    "yaw_err_rad": round(r.get("yaw_err_rad", float("nan")), 4),
                    "min_range_m": "" if node.min_range == float("inf") else round(node.min_range, 3),
                    "contacts": node.contacts,
                    "min_clearance_m": "" if node.min_clearance == float("inf") else round(node.min_clearance, 3),
                    "gt_path_m": round(node.gt_path_m, 4),
                    "gt_xy_err_m": round(r.get("gt_xy_err_m", float("nan")), 4),
                    "gt_yaw_err_rad": round(r.get("gt_yaw_err_rad", float("nan")), 4),
                }
                w.writerow(row)
                fh.flush()
                node.get_logger().info(f"  -> {row['status']} in {row['time_s']} s, path {row['path_m']} m, "
                                       f"contacts {row['contacts']} (clearance {row['min_clearance_m']} m), "
                                       f"recoveries {row['recoveries']}")


if __name__ == "__main__":
    main()

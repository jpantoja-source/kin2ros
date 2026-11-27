"""
kin2ros_generator.pipeline
===========================
Algorithm 9 (Kin2ROS master orchestration): K -> R, materialized as a
complete, buildable ament_cmake "<name>_description" package on disk.
"""
from __future__ import annotations
import os
import time
from dataclasses import dataclass
from typing import Dict

from .kinematics import KinematicConfig
from .urdf_generator import generate_urdf
from .controller_generator import (
    generate_controller_config, resolve_controller_name, BRIDGE_NODE_NAME, BRIDGE_SCRIPT,
)
from .bridge_generator import BRIDGE_SCRIPT as _BRIDGE_SOURCE
from .gazebo_generator import generate_gazebo_snippet
from .tf_generator import derive_tf_tree
from .nav2_generator import (generate_nav2_params, dead_end_backup_distance,
                             plans_reversing)
from .behavior_tree_generator import generate_behavior_trees
from .launch_generator import generate_launch_and_rviz
from .world_generator import (
    WorldSpec, generate_world_sdf, generate_map, MAP_BASENAME, WORLD_FILENAME,
)

_PACKAGE_XML = """<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>{name}_description</name>
  <version>0.1.0</version>
  <description>Kin2ROS-generated description package for '{name}' (kappa={kappa}).</description>
  <maintainer email="you@example.com">your_name</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>
  <exec_depend>robot_state_publisher</exec_depend>
  <exec_depend>rclpy</exec_depend>
  <exec_depend>nav_msgs</exec_depend>
  <exec_depend>geometry_msgs</exec_depend>
  <exec_depend>teleop_twist_keyboard</exec_depend>
  <exec_depend>joint_state_broadcaster</exec_depend>
  <exec_depend>controller_manager</exec_depend>
  <exec_depend>xacro</exec_depend>
  <exec_depend>ros_gz_sim</exec_depend>
  <exec_depend>ros_gz_bridge</exec_depend>
  <exec_depend>gz_sim_vendor</exec_depend>
  <exec_depend>gz_ros2_control</exec_depend>
  <exec_depend>nav2_bringup</exec_depend>
  <exec_depend>nav2_amcl</exec_depend>
  <exec_depend>nav2_map_server</exec_depend>
  <exec_depend>nav2_smac_planner</exec_depend>
  <exec_depend>nav2_mppi_controller</exec_depend>
  <exec_depend>nav2_regulated_pure_pursuit_controller</exec_depend>
  <exec_depend>nav2_velocity_smoother</exec_depend>
  <exec_depend>nav2_rviz_plugins</exec_depend>
  <exec_depend>rviz2</exec_depend>
{controller_deps}

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""

_CMAKELISTS = """cmake_minimum_required(VERSION 3.8)
project({name}_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch rviz worlds maps behavior_trees
  DESTINATION share/${{PROJECT_NAME}}
)

install(PROGRAMS
{programs}  DESTINATION lib/${{PROJECT_NAME}}
)

ament_package()
"""


_TRAJECTORY_NODE = '''#!/usr/bin/env python3
"""
Kin2ROS trajectory publisher.

Subscribes:
    /diff_drive_controller/odom

Publishes:
    /kin2ros/path
"""

import copy

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped


class TrajectoryPublisher(Node):

    def __init__(self):
        super().__init__("kin2ros_trajectory_publisher")

        self.declare_parameter(
            "odom_topic",
            "/diff_drive_controller/odom",
        )

        self.declare_parameter(
            "path_topic",
            "/kin2ros/path",
        )

        self.declare_parameter(
            "max_poses",
            5000,
        )

        odom_topic = self.get_parameter(
            "odom_topic"
        ).value

        path_topic = self.get_parameter(
            "path_topic"
        ).value

        self.max_poses = max(
            1,
            int(self.get_parameter("max_poses").value),
        )

        self.path = Path()

        self.publisher = self.create_publisher(
            Path,
            path_topic,
            10,
        )

        self.subscription = self.create_subscription(
            Odometry,
            odom_topic,
            self.odom_callback,
            10,
        )

        self.get_logger().info(
            f"Trajectory publisher started: "
            f"{odom_topic} -> {path_topic}"
        )

    def odom_callback(self, msg):

        pose = PoseStamped()

        pose.header = copy.deepcopy(msg.header)
        pose.pose = copy.deepcopy(msg.pose.pose)

        if not self.path.header.frame_id:
            self.path.header.frame_id = msg.header.frame_id

        self.path.header.stamp = msg.header.stamp

        self.path.poses.append(pose)

        if len(self.path.poses) > self.max_poses:
            self.path.poses = self.path.poses[-self.max_poses:]

        self.publisher.publish(self.path)


def main(args=None):

    rclpy.init(args=args)

    node = TrajectoryPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
'''

_CONTROLLER_PKG_GUESS = {
    "diff_drive_controller": "diff_drive_controller",
    "ackermann_steering_controller": "ackermann_steering_controller",
    "tricycle_steering_controller": "tricycle_steering_controller",
    "mecanum_drive_controller": "mecanum_drive_controller",
    # No dedicated plugin: the generated kinematic bridge drives stock
    # forward_command_controller (see bridge_generator.py).
    "kin2ros_pseudoinverse_controller": "forward_command_controller",
}


@dataclass
class GenerationReport:
    name: str
    kappa: tuple
    controller_family: str
    planner_class: str
    elapsed_seconds: float
    files_written: list


def generate_package(cfg: KinematicConfig, output_dir: str,
                     with_velocity_smoother: bool = False,
                     world: WorldSpec | None = None) -> GenerationReport:
    """Algorithm 9. Writes <output_dir>/<name>_description/... to disk and
    returns a report used to fill Table 3 (generation time, file count)."""
    t0 = time.perf_counter()

    # F is partial: configurations of the rejection set get no package, and
    # nothing is written for them.
    reason = cfg.rejection_reason()
    if reason is not None:
        raise ValueError(f"'{cfg.name}': not generated: {reason}")

    pkg_dir = os.path.join(output_dir, f"{cfg.name}_description")
    for sub in ("urdf", "config", "launch", "rviz", "worlds", "maps", "behavior_trees", "scripts"):
        os.makedirs(os.path.join(pkg_dir, sub), exist_ok=True)

    files_written = []

    def write(relpath, content):
        full = os.path.join(pkg_dir, relpath)
        mode = "wb" if isinstance(content, (bytes, bytearray)) else "w"
        with open(full, mode) as f:
            f.write(content)
        files_written.append(relpath)

    # Gazebo world and the occupancy map are rasterised from ONE WorldSpec,
    # so the map is consistent with what the LiDAR sees by construction.
    world = world or WorldSpec()
    from .nav2_generator import _footprint, circumscribed_radius
    from .world_generator import SPAWN_CLEARANCE
    r_circ = circumscribed_radius(_footprint(cfg))
    if r_circ >= SPAWN_CLEARANCE:
        raise ValueError(
            f"'{cfg.name}': not generated: the circumscribed radius of the footprint, "
            f"{r_circ:.3f} m, does not fit in the spawn area of the world "
            f"({SPAWN_CLEARANCE} m); use a larger world specification")
    write(f"worlds/{WORLD_FILENAME}", generate_world_sdf(world))
    map_yaml, map_pgm = generate_map(world, MAP_BASENAME)
    write(f"maps/{MAP_BASENAME}.yaml", map_yaml)
    write(f"maps/{MAP_BASENAME}.pgm", map_pgm)

    # f3 (URDF) + f5 (Gazebo friction tags folded in before the closing tag)
    urdf = generate_urdf(cfg)
    gz_snippet = generate_gazebo_snippet(cfg)
    urdf_with_gz = urdf.replace("</robot>", gz_snippet + "</robot>")
    write(f"urdf/{cfg.name}.urdf.xacro", urdf_with_gz)

    # f4 (ros2_control / controllers.yaml)
    controller_yaml = generate_controller_config(cfg)
    write("config/controllers.yaml", controller_yaml)

    # f6 (Navigation2 params)
    nav2_yaml = generate_nav2_params(cfg, with_velocity_smoother)
    write("config/nav2_params.yaml", nav2_yaml)

    # Nav2 BTs without Spin; selected only for car-like architectures.
    # A car-like platform gets the forward-first tree with a reversing
    # planner, or, if it must not reverse, the forward-only tree with a long
    # BackUp as first recovery action.
    for bt_name, bt_xml in generate_behavior_trees(
            tuple(cfg.mobility()) == (1, 1),
            dead_end_backup_distance(cfg),
            plans_reversing(cfg)).items():
        write(f"behavior_trees/{bt_name}", bt_xml)
    
    # Trajectory publisher node
    write(
        "scripts/trajectory_publisher.py",
        _TRAJECTORY_NODE,
    )

    # Ensure that the generated Python node is executable.
    os.chmod(
        os.path.join(
            pkg_dir,
            "scripts",
            "trajectory_publisher.py",
        ),
        0o755,
    )

    # tau (expected TF tree, saved for the Proposition 2 check in validate.py)
    import json
    tf_tree = derive_tf_tree(urdf)  # derived from the *pre-gazebo-snippet* URDF; joints unaffected
    write("config/expected_tf_tree.json", json.dumps(tf_tree, indent=2))

    # lambda (launch files + RViz)
    launch_files = generate_launch_and_rviz(cfg, with_velocity_smoother)
    for fname, content in launch_files.items():
        sub = "rviz" if fname.endswith(".rviz") else "launch"
        write(f"{sub}/{fname}", content)

    # package scaffolding
    controller_name = resolve_controller_name(cfg)
    controller_pkg = _CONTROLLER_PKG_GUESS.get(controller_name, controller_name)
    uses_bridge = controller_name == "kin2ros_pseudoinverse_controller"
    deps = [controller_pkg]
    programs = ["  scripts/trajectory_publisher.py\n"]
    if uses_bridge:
        deps += ["tf2_ros", "sensor_msgs", "std_msgs"]
        programs.append(f"  scripts/{BRIDGE_SCRIPT}\n")
        write(f"scripts/{BRIDGE_SCRIPT}", _BRIDGE_SOURCE)
        os.chmod(os.path.join(pkg_dir, "scripts", BRIDGE_SCRIPT), 0o755)
    controller_deps = "".join(
        f"  <exec_depend>{d}</exec_depend>\n" for d in deps).rstrip("\n")
    write("package.xml", _PACKAGE_XML.format(
        name=cfg.name, kappa=cfg.mobility(), controller_deps=controller_deps))
    write("CMakeLists.txt", _CMAKELISTS.format(
        name=cfg.name, programs="".join(programs)))

    elapsed = time.perf_counter() - t0
    return GenerationReport(
        name=cfg.name,
        kappa=cfg.mobility(),
        controller_family=controller_name,
        planner_class=cfg.planner_class(),
        elapsed_seconds=elapsed,
        files_written=files_written,
    )

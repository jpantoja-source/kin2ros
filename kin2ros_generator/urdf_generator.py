"""
kin2ros_generator.urdf_generator
================================

Algorithm 3 (f3): instantiates chassis + wheel link/joint pairs into U.

Features:
  1. Chassis raised so that its collision box does not intersect the wheels.
  2. Visual mounts (struts) between the chassis and the wheels.
  3. Wheel orientation through rpy="0 0 {theta}".
  4. GPU LiDAR sensor for Gazebo Harmonic.
  5. laser_link rigidly attached to base_link.
  6. ros2_control interfaces for the driven and steering joints.
"""

from __future__ import annotations

import math
from typing import List

import numpy as np

from .kinematics import KinematicConfig, Wheel

# ---------------------------------------------------------------------
# Geometry constants shared with nav2_generator.py and validate.py, so the
# navigation footprint / turning radius is derived from the SAME numbers
# that the URDF uses (single source of truth).
# ---------------------------------------------------------------------
WHEEL_WIDTH = 0.04          # [m]  wheel thickness
CASTOR_RADIUS = 0.04        # [m]  castor sphere radius
SPIN_MARKER_PROTRUSION = 0.005       # [m] the marker stands out of each wheel face
SPIN_MARKER_THICKNESS_RATIO = 0.25   # marker thickness over the wheel radius
CHASSIS_HEIGHT = 0.15       # [m]
MAX_STEER_ANGLE = 0.6109    # [rad] steering limit (35 deg) of the equivalent
                            #       bicycle; see steer_joint_limit()
LIDAR_HEIGHT_ABOVE_CHASSIS = 0.04   # [m] laser_link above chassis top face


def wheelbase(cfg: KinematicConfig) -> float:
    """Distance [m] between the traction axle and the steering axle."""
    wb = cfg.chassis.get("wheelbase")
    if wb:
        return float(wb)
    steer = [w.x for w in cfg.wheels if w.wheel_type == "steerable"]
    fixed = [w.x for w in cfg.wheels if w.wheel_type == "fixed"]
    if steer and fixed:
        return abs(sum(steer) / len(steer) - sum(fixed) / len(fixed))
    return float(cfg.chassis.get("length", 0.5))


def steer_joint_limit(cfg: KinematicConfig, w) -> float:
    """Limit [rad] of the steering joint of wheel ``w``.

    MAX_STEER_ANGLE bounds the steering angle phi of the equivalent bicycle,
    which is the angle the steering controllers work with and the one that
    fixes the minimum turning radius R_min = l / tan(MAX_STEER_ANGLE) used by
    the planner. A steering wheel whose kingpin is at a lateral distance e
    from the centerline is, on the inside of the turn, steered to
    atan(l / (R - e)) > phi (steering_kinematics.cpp of ros2_controllers).
    Its joint therefore needs the limit atan(l / (R_min - e)); with the
    bicycle limit on every joint the inner wheel would stop first and the
    vehicle could not turn tighter than R_min + e.

    A centered wheel (tricycle) gets MAX_STEER_ANGLE, and so does every
    steering wheel of a layout without a fixed axle.
    """
    axle = cfg.fixed_axle_midpoint()
    if axle is None:
        return MAX_STEER_ANGLE
    e = abs(float(w.y) - axle[1])
    r_min = wheelbase(cfg) / math.tan(MAX_STEER_ANGLE)
    if e >= r_min:
        raise ValueError(
            f"{cfg.name}: steering wheel '{w.name}' is {e:.3f} m off the "
            f"centerline, beyond the minimum turning radius {r_min:.3f} m.")
    return round(math.atan(wheelbase(cfg) / (r_min - e)), 4)


# ============================================================
# ROBOT HEADER
# ============================================================

_HEADER = """<?xml version="1.0"?>
<robot name="{name}" xmlns:xacro="http://www.ros.org/wiki/xacro">

  <material name="chassis_grey">
    <color rgba="0.5 0.5 0.55 1.0"/>
  </material>

  <material name="wheel_black">
    <color rgba="0.1 0.1 0.1 1.0"/>
  </material>

  <material name="wheel_marker">
    <color rgba="1.0 0.8 0.0 1.0"/>
  </material>

  <material name="body_color">
    <color rgba="{body_rgb} 1.0"/>
  </material>

  <material name="chassis_dark">
    <color rgba="0.13 0.14 0.16 1.0"/>
  </material>

  <material name="rim_silver">
    <color rgba="0.78 0.80 0.83 1.0"/>
  </material>

  <material name="light_front">
    <color rgba="1.0 0.97 0.80 1.0"/>
  </material>

  <material name="light_rear">
    <color rgba="0.85 0.08 0.08 1.0"/>
  </material>

  <link name="base_footprint"/>

  <joint name="base_footprint_joint" type="fixed">
    <parent link="base_footprint"/>
    <child link="base_link"/>
    <origin xyz="{base_xy} {ground_clearance}" rpy="0 0 0"/>
  </joint>

  <link name="base_link">
{chassis_visuals}
    <collision>
      <geometry>
        <box size="{length} {width} {height}"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="{chassis_mass}"/>
      <inertia
        ixx="{ixx}" ixy="0" ixz="0"
        iyy="{iyy}" iyz="0"
        izz="{izz}"/>
    </inertial>

    {struts}
  </link>
"""


# ============================================================
# LIDAR
# ============================================================

_LIDAR_LINK = """
  <link name="laser_link">

    <visual>
      <geometry>
        <cylinder radius="0.035" length="0.04"/>
      </geometry>
      <material name="chassis_dark"/>
    </visual>

    <visual>
      <origin xyz="0 0 -0.012" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.0362" length="0.006"/>
      </geometry>
      <material name="body_color"/>
    </visual>

    <visual>
      <origin xyz="0 0 0.021" rpy="0 0 0"/>
      <geometry>
        <cylinder radius="0.030" length="0.004"/>
      </geometry>
      <material name="rim_silver"/>
    </visual>

    <collision>
      <geometry>
        <cylinder radius="0.035" length="0.04"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="0.01"/>
      <inertia
        ixx="1e-5" ixy="0" ixz="0"
        iyy="1e-5" iyz="0"
        izz="1e-5"/>
    </inertial>

  </link>

  <joint name="laser_joint" type="fixed">
    <parent link="base_link"/>
    <child link="laser_link"/>
    <origin xyz="0 0 {laser_z}" rpy="0 0 0"/>
  </joint>
"""


# ============================================================
# FIXED WHEEL
# ============================================================

_WHEEL_FIXED = """
  <link name="{n}_wheel">

    <visual>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="{r}" length="{wwidth}"/>
      </geometry>
      <material name="wheel_black"/>
    </visual>
{rim}{marker}
    <collision>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="{r}" length="{wwidth}"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="{wmass}"/>
      <inertia
        ixx="{wi}" ixy="0" ixz="0"
        iyy="{wi}" iyz="0"
        izz="{wiz}"/>
    </inertial>

  </link>

  <joint name="{n}_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="{n}_wheel"/>
    <origin xyz="{x} {y} {wheel_z}" rpy="0 0 {theta}"/>
    <axis xyz="0 1 0"/>
    <dynamics damping="0.0005" friction="0.0002"/>
  </joint>
"""


# ============================================================
# STEERABLE WHEEL
# ============================================================

_WHEEL_STEERABLE = """
  <link name="{n}_steer_link">
{fork}
    <inertial>
      <mass value="0.05"/>
      <inertia
        ixx="1e-5" ixy="0" ixz="0"
        iyy="1e-5" iyz="0"
        izz="1e-5"/>
    </inertial>

  </link>

  <joint name="{n}_steer_joint" type="revolute">
    <parent link="base_link"/>
    <child link="{n}_steer_link"/>
    <origin xyz="{x} {y} {wheel_z}" rpy="0 0 {theta}"/>
    <axis xyz="0 0 1"/>
    <limit lower="-{steer_lim}" upper="{steer_lim}" effort="20" velocity="4"/>
    <dynamics damping="0.001" friction="0.0005"/>
  </joint>

  <link name="{n}_wheel">

    <visual>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="{r}" length="{wwidth}"/>
      </geometry>
      <material name="wheel_black"/>
    </visual>
{rim}{marker}
    <collision>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="{r}" length="{wwidth}"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="{wmass}"/>
      <inertia
        ixx="{wi}" ixy="0" ixz="0"
        iyy="{wi}" iyz="0"
        izz="{wiz}"/>
    </inertial>

  </link>

  <joint name="{n}_wheel_joint" type="continuous">
    <parent link="{n}_steer_link"/>
    <child link="{n}_wheel"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <dynamics damping="0.0005" friction="0.0002"/>
  </joint>
"""


# ============================================================
# MECANUM HUB
# ============================================================

_MECANUM_HUB = """
  <link name="{n}_wheel">

    <visual>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="{hub_r}" length="{wwidth}"/>
      </geometry>
      <material name="wheel_black"/>
    </visual>

    <collision>
      <origin xyz="0 0 0" rpy="1.5708 0 0"/>
      <geometry>
        <cylinder radius="{hub_r}" length="{wwidth}"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="{wmass}"/>
      <inertia
        ixx="{wi}" ixy="0" ixz="0"
        iyy="{wi}" iyz="0"
        izz="{wiz}"/>
    </inertial>

  </link>

  <joint name="{n}_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="{n}_wheel"/>
    <origin xyz="{x} {y} {wheel_z}" rpy="0 0 {theta}"/>
    <axis xyz="0 1 0"/>
    <dynamics damping="0.0005" friction="0.0002"/>
  </joint>
"""


# ============================================================
# MECANUM ROLLERS
# ============================================================

_ROLLER = """
  <link name="{n}_roller{i}_link">

    <visual>
      <geometry>
        <cylinder radius="{rr}" length="{rlen}"/>
      </geometry>
      <material name="wheel_black"/>
    </visual>

    <collision>
      <geometry>
        <cylinder radius="{rr}" length="{rlen}"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="{rmass}"/>
      <inertia
        ixx="{ri}" ixy="0" ixz="0"
        iyy="{ri}" iyz="0"
        izz="{riz}"/>
    </inertial>

  </link>

  <joint name="{n}_roller{i}_joint" type="continuous">
    <parent link="{n}_wheel"/>
    <child link="{n}_roller{i}_link"/>
    <origin xyz="{x} {y} {z}" rpy="{roll} {pitch} {yaw}"/>
    <axis xyz="0 0 1"/>
    <dynamics damping="0.0005" friction="0.0001"/>
  </joint>
"""


# ============================================================
# CASTOR WHEEL
# ============================================================

_WHEEL_CASTOR = """
  <link name="{n}_wheel">

    <visual>
      <geometry>
        <sphere radius="{r}"/>
      </geometry>
      <material name="wheel_black"/>
    </visual>

    <collision>
      <geometry>
        <sphere radius="{r}"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="{wmass}"/>
      <inertia
        ixx="{wi}" ixy="0" ixz="0"
        iyy="{wi}" iyz="0"
        izz="{wi}"/>
    </inertial>

  </link>

  <joint name="{n}_wheel_joint" type="fixed">
    <parent link="base_link"/>
    <child link="{n}_wheel"/>
    <origin xyz="{x} {y} {wheel_z}" rpy="0 0 0"/>
  </joint>
"""


# ============================================================
# ROS 2 CONTROL
# ============================================================

_ROS2_CONTROL_JOINT = """    <joint name="{jname}">
{command_interface_xml}      <state_interface name="position"/>
      <state_interface name="velocity"/>
    </joint>
"""


_ROS2_CONTROL_BLOCK = """
  <ros2_control name="{name}_system" type="system">

    <hardware>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware>

{joints}  </ros2_control>

  <gazebo>
    <plugin
      filename="gz_ros2_control-system"
      name="gz_ros2_control::GazeboSimROS2ControlPlugin">

      <parameters>$(find {name}_description)/config/controllers.yaml</parameters>

    </plugin>
  </gazebo>
"""


# ============================================================
# INERTIA CALCULATIONS
# ============================================================

def _box_inertia(mass, lx, ly, lz):
    ixx = mass / 12.0 * (ly**2 + lz**2)
    iyy = mass / 12.0 * (lx**2 + lz**2)
    izz = mass / 12.0 * (lx**2 + ly**2)

    return ixx, iyy, izz


def _cylinder_inertia(mass, r, h):
    i_radial = mass / 12.0 * (3 * r**2 + h**2)
    i_axial = mass / 2.0 * r**2

    return i_radial, i_axial


def _sphere_inertia(mass, r):
    return 2.0 * mass * r**2 / 5.0


# ============================================================
# ROTATION UTILITIES
# ============================================================

def _axis_to_rotation_matrix(axis: np.ndarray) -> np.ndarray:

    axis = axis / np.linalg.norm(axis)

    helper = (
        np.array([1.0, 0.0, 0.0])
        if abs(axis[0]) < 0.9
        else np.array([0.0, 1.0, 0.0])
    )

    e1 = helper - np.dot(helper, axis) * axis
    e1 = e1 / np.linalg.norm(e1)

    e2 = np.cross(axis, e1)

    return np.column_stack([e1, e2, axis])


def _rotation_matrix_to_rpy(R: np.ndarray):

    sy = max(-1.0, min(1.0, -R[2, 0]))
    pitch = math.asin(sy)

    if abs(math.cos(pitch)) > 1e-6:

        roll = math.atan2(R[2, 1], R[2, 2])
        yaw = math.atan2(R[1, 0], R[0, 0])

    else:

        roll = math.atan2(-R[1, 2], R[1, 1])
        yaw = 0.0

    return roll, pitch, yaw


# ============================================================
# VISUAL STRUTS
# ============================================================

def _base_offset_xy(cfg) -> str:
    """Position of base_link (chassis center) in base_footprint (navigation
    frame). "0 0" when the navigation frame is the chassis center, so the
    output is then identical to earlier versions of the generator."""
    rx, ry = cfg.navigation_reference()
    if rx == 0.0 and ry == 0.0:
        return "0 0"
    return f"{round(-rx, 6) + 0.0} {round(-ry, 6) + 0.0}"


# Body color of the chassis, by controller family, so that the platforms are
# told apart at a glance. `body_color: [r, g, b]` in the configuration file
# overrides it.
BODY_COLORS = {
    "diff_drive_controller": (0.13, 0.39, 0.78),             # blue
    "mecanum_drive_controller": (0.93, 0.49, 0.10),          # orange
    "ackermann_steering_controller": (0.80, 0.16, 0.16),     # red
    "kin2ros_pseudoinverse_controller": (0.16, 0.62, 0.36),  # green
}
DEFAULT_BODY_COLOR = (0.50, 0.30, 0.70)                      # purple


def body_color(cfg: KinematicConfig):
    """RGB body color of the platform, each component in [0, 1]."""
    rgb = getattr(cfg, "body_color", None)
    if rgb is None:
        return BODY_COLORS.get(cfg.controller_family(), DEFAULT_BODY_COLOR)
    rgb = tuple(float(c) for c in rgb)
    if len(rgb) != 3 or any(c < 0.0 or c > 1.0 for c in rgb):
        raise ValueError(f"'{cfg.name}': body_color must be three numbers "
                         f"between 0 and 1")
    return rgb


def _box_visual(size, xyz, material: str) -> str:
    sx, sy, sz = size
    x, y, z = xyz
    return f"""    <visual>
      <origin xyz="{x:.5f} {y:.5f} {z:.5f}" rpy="0 0 0"/>
      <geometry>
        <box size="{sx:.5f} {sy:.5f} {sz:.5f}"/>
      </geometry>
      <material name="{material}"/>
    </visual>
"""


def _cylinder_visual(radius, length, xyz, material: str, rpy="0 0 0") -> str:
    x, y, z = xyz
    return f"""    <visual>
      <origin xyz="{x:.5f} {y:.5f} {z:.5f}" rpy="{rpy}"/>
      <geometry>
        <cylinder radius="{radius:.5f}" length="{length:.5f}"/>
      </geometry>
      <material name="{material}"/>
    </visual>
"""


def _chassis_visuals(length: float, width: float, height: float) -> str:
    """Visuals of the chassis. Appearance only.

    Every element lies inside the chassis collision box (length x width x
    height, centered on base_link), so what is drawn never exceeds what the
    costmap footprint and the physics assume, and nothing reaches the scan
    plane of the LiDAR above the chassis.

      base plate   dark, full length and width: a bumper all around
      body shell   body color, slightly inset
      deck         dark, raised, set back: the front of the shell is a hood
      lights       pale at the front, red at the rear: they show the heading
    """
    plate_h = height / 3.0
    deck_h = height * 2.0 / 15.0
    shell_h = height - plate_h - deck_h
    shell_l = length - min(0.03, 0.1 * length)
    shell_w = width - min(0.02, 0.1 * width)

    plate_z = -height / 2.0 + plate_h / 2.0
    shell_z = -height / 2.0 + plate_h + shell_h / 2.0
    deck_z = height / 2.0 - deck_h / 2.0

    deck_l = 0.62 * length
    deck_w = shell_w - min(0.08, 0.25 * shell_w)
    deck_x = -0.06 * length

    light_w = min(0.06, 0.3 * shell_w)
    light_y = shell_w / 2.0 - light_w / 2.0 - 0.1 * shell_w
    light_t = 0.008                    # half of it stands out of the shell
    light_h = 0.3 * shell_h
    light_z = shell_z + 0.1 * shell_h

    out = [
        _box_visual((length, width, plate_h), (0, 0, plate_z), "chassis_dark"),
        _box_visual((shell_l, shell_w, shell_h), (0, 0, shell_z), "body_color"),
        _box_visual((deck_l, deck_w, deck_h), (deck_x, 0, deck_z),
                    "chassis_dark"),
        # light strip along the front edge of the deck
        _box_visual((0.02, deck_w, deck_h),
                    (deck_x + deck_l / 2.0 + 0.01, 0, deck_z),
                    "rim_silver"),
    ]
    for side in (1.0, -1.0):
        out.append(_box_visual((light_t, light_w, light_h),
                               (shell_l / 2.0, side * light_y, light_z),
                               "light_front"))
        out.append(_box_visual((light_t, light_w, light_h),
                               (-shell_l / 2.0, side * light_y, light_z),
                               "light_rear"))
    return "".join(out)


def _lidar_pedestal(height: float) -> str:
    """Dark base between the top of the chassis and the LiDAR body (a visual
    of base_link, below the scan plane)."""
    gap = LIDAR_HEIGHT_ABOVE_CHASSIS - 0.02     # LiDAR body is 0.04 m tall
    if gap <= 0.0:
        return ""
    return _cylinder_visual(0.045, gap, (0, 0, height / 2.0 + gap / 2.0),
                            "chassis_dark")


def _wheel_mount(w: Wheel, wheel_z: float, height: float,
                 wheel_width: float, castor_radius: float) -> str:
    """Visual that joins a wheel to the underside of the chassis (a visual of
    base_link). ``wheel_z`` is the height of the wheel center in base_link."""
    bottom = -height / 2.0
    if w.wheel_type == "castor":
        top_of_wheel = wheel_z + castor_radius
        return _cylinder_visual(0.012, bottom - top_of_wheel,
                                (w.x, w.y, (bottom + top_of_wheel) / 2.0),
                                "chassis_dark")
    if w.wheel_type == "steerable":
        # kingpin stub; the fork belongs to the steering link and turns
        return _cylinder_visual(0.014, 0.012, (w.x, w.y, bottom - 0.006),
                                "chassis_dark")
    # axle bracket on the inner side of the wheel, along the wheel plane
    inward = -1.0 if w.y > 0 else 1.0
    off = inward * (wheel_width / 2.0 + 0.011)
    bx = w.x - off * math.sin(w.beta)
    by = w.y + off * math.cos(w.beta)
    drop = bottom - wheel_z
    return f"""    <visual>
      <origin xyz="{bx:.5f} {by:.5f} {(bottom + wheel_z) / 2.0 - 0.01:.5f}" rpy="0 0 {w.beta:.5f}"/>
      <geometry>
        <box size="0.04000 0.01000 {drop + 0.02:.5f}"/>
      </geometry>
      <material name="chassis_dark"/>
    </visual>
"""


def _wheel_rim(radius: float, wheel_width: float) -> str:
    """Rim and hub cap of a conventional wheel (visuals of the wheel link).
    They stand 2 mm and 4 mm out of each face of the tire."""
    rpy = "1.5708 0 0"
    return ("\n"
            + _cylinder_visual(0.62 * radius, wheel_width + 0.004, (0, 0, 0),
                               "rim_silver", rpy)
            + _cylinder_visual(0.18 * radius, wheel_width + 0.008, (0, 0, 0),
                               "chassis_dark", rpy))


def _steer_fork(radius: float, wheel_width: float) -> str:
    """Fork of a steerable wheel (visuals of the steering link, so that it
    turns with the wheel). It fits between the wheel and the chassis, inside
    the bounding circle of the steered wheel used for the footprint."""
    bar_z = radius + 0.008
    plate_y = wheel_width / 2.0 + 0.009
    plate_h = radius + 0.014
    out = ["\n", _box_visual((0.05, wheel_width + 0.024, 0.012),
                             (0, 0, bar_z), "chassis_dark")]
    for side in (1.0, -1.0):
        out.append(_box_visual((0.03, 0.006, plate_h),
                               (0, side * plate_y, plate_h / 2.0),
                               "chassis_dark"))
    return "".join(out)


def _spin_marker(radius: float, wheel_width: float) -> str:
    """Visual of a conventional wheel that shows its rotation.

    A plain cylinder looks the same at every angle, so neither RViz nor
    Gazebo shows whether, or in which direction, the wheel turns. The marker
    is a radial stripe from the hub to the rim, slightly wider than the wheel
    so that it is seen on both faces. It is a second <visual> of the wheel
    link: it adds no link, no frame, no collision and no inertia. Roller
    wheels already show their rotation through the rollers, and a castor is
    a passive sphere."""
    length = radius
    width = wheel_width + 2.0 * SPIN_MARKER_PROTRUSION
    thickness = SPIN_MARKER_THICKNESS_RATIO * radius
    return f"""
    <visual>
      <origin xyz="{length / 2.0:.5f} 0 0" rpy="0 0 0"/>
      <geometry>
        <box size="{length:.5f} {width:.5f} {thickness:.5f}"/>
      </geometry>
      <material name="wheel_marker"/>
    </visual>
"""


def _strut_visual(x: float, y: float, z: float) -> str:
    """Visual support cylinder from base_link to (x, y, z)."""

    v = np.array([x, y, z])
    L = np.linalg.norm(v)

    if L < 1e-6:
        return ""

    axis = v / L

    R = _axis_to_rotation_matrix(axis)
    roll, pitch, yaw = _rotation_matrix_to_rpy(R)

    cx, cy, cz = v / 2.0

    return f"""    <visual>
      <origin xyz="{cx} {cy} {cz}" rpy="{roll} {pitch} {yaw}"/>
      <geometry>
        <cylinder radius="0.015" length="{L}"/>
      </geometry>
      <material name="wheel_black"/>
    </visual>
"""


# ============================================================
# MECANUM ROLLER PARAMETERS
# ============================================================

def _mecanum_roller_params(w: Wheel, wheel_width: float):

    n = max(3, w.num_rollers)

    gamma = w.alpha

    roller_r = max(0.010, 0.18 * w.radius)
    roller_len = 1.3 * wheel_width
    center_radius = w.radius - roller_r

    rollers = []

    y_axis = np.array([0.0, 1.0, 0.0])

    for i in range(n):

        th = 2.0 * math.pi * i / n

        radial = np.array([
            math.cos(th),
            0.0,
            math.sin(th)
        ])

        tangent = np.array([
            -math.sin(th),
            0.0,
            math.cos(th)
        ])

        # alpha is the angle between the roller axis and the wheel plane
        # (Definition 1): alpha = 0 is an omni wheel, whose rollers lie
        # along the rim and roll sideways; alpha = +-45 deg is a Mecanum
        # wheel. The axis is therefore cos(alpha) along the tangent plus
        # sin(alpha) along the axle. The direction of a free joint axis does
        # not matter; the sign factor keeps the axis of the +-45 deg rollers
        # as it was written before this correction.
        sign = -1.0 if gamma < 0.0 else 1.0
        axis = sign * (
            math.cos(gamma) * tangent
            + math.sin(gamma) * y_axis
        )

        pos = center_radius * radial

        R = _axis_to_rotation_matrix(axis)
        roll, pitch, yaw = _rotation_matrix_to_rpy(R)

        rollers.append(dict(
            i=i + 1,
            x=pos[0],
            y=pos[1],
            z=pos[2],
            roll=roll,
            pitch=pitch,
            yaw=yaw,
            rr=roller_r,
            rlen=roller_len,
        ))

    return rollers, roller_r


# ============================================================
# MAIN URDF GENERATOR
# ============================================================

def generate_urdf(
    cfg: KinematicConfig,
    wheel_width: float = WHEEL_WIDTH,
    chassis_height: float = CHASSIS_HEIGHT,
    chassis_mass: float = 8.0,
    wheel_mass: float = 0.6,
    castor_radius: float = CASTOR_RADIUS,
    castor_mass: float = 0.15,
    max_wheel_velocity: float = 50.0,
    chassis_wheel_standoff: float = 0.02,
) -> str:
    """
    Algorithm 3: U = GenerateURDF(W, Lambda).

    Writes:
      - base_footprint and base_link;
      - the chassis and its visual mounts;
      - fixed, steerable, roller and castor wheels;
      - the GPU LiDAR on laser_link;
      - the ros2_control interfaces.

    The LiDAR is centered on the chassis.
    """

    # --------------------------------------------------------
    # Chassis dimensions and inertia
    # --------------------------------------------------------

    length = cfg.chassis.get("length", 0.5)
    width = cfg.chassis.get("width", 0.4)

    ixx, iyy, izz = _box_inertia(
        chassis_mass,
        length,
        width,
        chassis_height
    )

    # --------------------------------------------------------
    # Reference wheel radius
    # --------------------------------------------------------

    driven_radii = [
        w.radius
        for w in cfg.wheels
        if w.wheel_type != "castor"
    ]

    ref_radius = (
        max(driven_radii)
        if driven_radii
        else max(
            (w.radius for w in cfg.wheels),
            default=0.08
        )
    )

    # --------------------------------------------------------
    # Ground clearance
    # --------------------------------------------------------

    ground_clearance = (
        2.0 * ref_radius
        + chassis_height / 2.0
        + chassis_wheel_standoff
    )

    # --------------------------------------------------------
    # Wheel mounts and LiDAR pedestal (visuals of base_link)
    # --------------------------------------------------------

    struts_xml = _lidar_pedestal(chassis_height)

    for w in cfg.wheels:

        if w.wheel_type == "castor":
            wheel_z = castor_radius - ground_clearance
        else:
            wheel_z = w.radius - ground_clearance

        struts_xml += _wheel_mount(
            w, wheel_z, chassis_height, wheel_width, castor_radius
        )

    # --------------------------------------------------------
    # Robot header
    # --------------------------------------------------------

    xml = [
        _HEADER.format(
            name=cfg.name,
            length=length,
            width=width,
            height=chassis_height,
            chassis_mass=chassis_mass,
            ixx=ixx,
            iyy=iyy,
            izz=izz,
            ground_clearance=ground_clearance,
            base_xy=_base_offset_xy(cfg),
            body_rgb="{:.2f} {:.2f} {:.2f}".format(*body_color(cfg)),
            chassis_visuals=_chassis_visuals(length, width, chassis_height),
            struts=struts_xml
        )
    ]

    # --------------------------------------------------------
    # LiDAR link and fixed joint
    # --------------------------------------------------------

    # Position with respect to the center of base_link.
    # El sensor queda 4 cm por encima del chasis.

    laser_z = chassis_height / 2.0 + LIDAR_HEIGHT_ABOVE_CHASSIS

    xml.append(
        _LIDAR_LINK.format(
            laser_z=laser_z
        )
    )

    # --------------------------------------------------------
    # Wheel generation
    # --------------------------------------------------------

    steerable_wheels = [
        w for w in cfg.wheels if w.wheel_type == "steerable"
    ]
    fixed_wheels = [
        w for w in cfg.wheels if w.wheel_type == "fixed"
    ]
    steering_groups = {
        w.steering_group for w in steerable_wheels
    }

    # Platforms served by a steering controller (Ackermann: two steerable
    # wheels; tricycle: one): the traction wheels are commanded in velocity,
    # the steering joints in position, and the steered wheels roll freely.
    # The decision is the controller selection itself (single producer), not
    # a second test on the wheel list.
    ackermann_mode = cfg.controller_family() == "ackermann_steering_controller"

    joint_specs = []

    for w in cfg.wheels:

        # ----------------------------------------------------
        # Castor wheel
        # ----------------------------------------------------

        if w.wheel_type == "castor":

            wi = _sphere_inertia(
                castor_mass,
                castor_radius
            )

            wheel_z = castor_radius - ground_clearance

            xml.append(
                _WHEEL_CASTOR.format(
                    n=w.name,
                    x=w.x,
                    y=w.y,
                    r=castor_radius,
                    wmass=castor_mass,
                    wi=wi,
                    wheel_z=wheel_z
                )
            )

            continue

        # ----------------------------------------------------
        # Driven wheel inertia and position
        # ----------------------------------------------------

        wi, wiz = _cylinder_inertia(
            wheel_mass,
            w.radius,
            wheel_width
        )

        wheel_z = w.radius - ground_clearance

        common = dict(
            n=w.name,
            x=w.x,
            y=w.y,
            theta=w.beta,
            r=w.radius,
            wwidth=wheel_width,
            wmass=wheel_mass,
            wi=wi,
            wiz=wiz,
            wheel_z=wheel_z,
            steer_lim=MAX_STEER_ANGLE,
            marker=_spin_marker(w.radius, wheel_width),
            rim=_wheel_rim(w.radius, wheel_width),
            fork=_steer_fork(w.radius, wheel_width),
        )

        # ----------------------------------------------------
        # Fixed wheel
        # ----------------------------------------------------

        if w.wheel_type == "fixed":

            xml.append(
                _WHEEL_FIXED.format(**common)
            )

            joint_specs.append(
                (f"{w.name}_wheel_joint", "velocity", max_wheel_velocity)
            )

        # ----------------------------------------------------
        # Mecanum / roller wheel
        # ----------------------------------------------------

        elif w.wheel_type == "roller":

            hub_r = 0.6 * w.radius

            hub_wi, hub_wiz = _cylinder_inertia(
                wheel_mass,
                hub_r,
                wheel_width
            )

            xml.append(
                _MECANUM_HUB.format(
                    n=w.name,
                    x=w.x,
                    y=w.y,
                    theta=w.beta,
                    hub_r=hub_r,
                    wwidth=wheel_width,
                    wmass=wheel_mass,
                    wi=hub_wi,
                    wiz=hub_wiz,
                    wheel_z=wheel_z
                )
            )

            joint_specs.append(
                (f"{w.name}_wheel_joint", "velocity", max_wheel_velocity)
            )

            rollers, roller_r = _mecanum_roller_params(
                w,
                wheel_width
            )

            roller_mass = 0.08 * wheel_mass

            r_i, r_iz = _cylinder_inertia(
                roller_mass,
                roller_r,
                1.3 * wheel_width
            )

            for rl in rollers:

                xml.append(
                    _ROLLER.format(
                        n=w.name,
                        i=rl["i"],
                        x=rl["x"],
                        y=rl["y"],
                        z=rl["z"],
                        roll=rl["roll"],
                        pitch=rl["pitch"],
                        yaw=rl["yaw"],
                        rr=rl["rr"],
                        rlen=rl["rlen"],
                        rmass=roller_mass,
                        ri=r_i,
                        riz=r_iz
                    )
                )

        # ----------------------------------------------------
        # Steerable wheel
        # ----------------------------------------------------

        elif w.wheel_type == "steerable":

            common["theta"] = 0.0
            common["steer_lim"] = steer_joint_limit(cfg, w)

            xml.append(
                _WHEEL_STEERABLE.format(**common)
            )

            if ackermann_mode:
                # The front wheel rolls freely through ground contact.
                joint_specs.append(
                    (f"{w.name}_wheel_joint", None, 0.0)
                )
                # The steering joint receives a position command.
                joint_specs.append(
                    (f"{w.name}_steer_joint", "position",
                     steer_joint_limit(cfg, w))
                )
            else:
                # Other architectures keep their behavior.
                joint_specs.append(
                    (f"{w.name}_wheel_joint", "velocity", max_wheel_velocity)
                )
                joint_specs.append(
                    (f"{w.name}_steer_joint", "velocity", max_wheel_velocity)
                )

    # --------------------------------------------------------
    # ros2_control interfaces
    # --------------------------------------------------------

    joints_xml_parts = []

    for jname, interface, limit in joint_specs:
        command_interface_xml = ""

        if interface is not None:
            command_interface_xml = (
                f'      <command_interface name="{interface}">\n'
                f'        <param name="min">-{limit:.9g}</param>\n'
                f'        <param name="max">{limit:.9g}</param>\n'
                '      </command_interface>\n'
            )

        joints_xml_parts.append(
            _ROS2_CONTROL_JOINT.format(
                jname=jname,
                command_interface_xml=command_interface_xml,
            )
        )

    joints_xml = "".join(joints_xml_parts)

    xml.append(
        _ROS2_CONTROL_BLOCK.format(
            name=cfg.name,
            joints=joints_xml
        )
    )

    # --------------------------------------------------------
    # Close URDF
    # --------------------------------------------------------

    xml.append("</robot>\n")

    return "".join(xml)

"""
kin2ros_generator.controller_generator
=======================================
Algorithm 4 (f4): looks up the controller family for kappa (Table 1),
populates its parameters from J_phi/rho, and emits the controller_manager
YAML consumed by ros2_control.
"""
from __future__ import annotations
import numpy as np
import yaml

from .kinematics import KinematicConfig
from .urdf_generator import wheelbase


def _diff_drive_yaml(cfg: KinematicConfig) -> dict:
    """
    Generates the ros2_control configuration for a differential-drive robot.

    The controller publishes:
        /diff_drive_controller/odom
        TF: odom -> base_footprint

    It subscribes to:
        /diff_drive_controller/cmd_vel
        geometry_msgs/msg/TwistStamped
    """

    # ---------------------------------------------------------
    # 1. Identify driven wheels.
    # Castor wheels must not be included.
    # ---------------------------------------------------------
    driven_wheels = [
        w for w in cfg.wheels
        if w.wheel_type == "fixed"
    ]

    left_wheels = [w for w in driven_wheels if w.y > 0.0]
    right_wheels = [w for w in driven_wheels if w.y < 0.0]

    if not left_wheels:
        raise ValueError(
            f"{cfg.name}: differential drive requires at least "
            "one driven wheel on the left side (y > 0)."
        )

    if not right_wheels:
        raise ValueError(
            f"{cfg.name}: differential drive requires at least "
            "one driven wheel on the right side (y < 0)."
        )

    if any(abs(w.y) < 1e-9 for w in driven_wheels):
        raise ValueError(
            f"{cfg.name}: a differential-drive wheel cannot be "
            "located on the robot centerline (y = 0)."
        )

    # ---------------------------------------------------------
    # 2. Calculate wheel geometry.
    # ---------------------------------------------------------
    wheel_separation = (
        sum(abs(w.y) for w in left_wheels) / len(left_wheels)
        +
        sum(abs(w.y) for w in right_wheels) / len(right_wheels)
    )

    all_radii = [w.radius for w in left_wheels + right_wheels]

    if any(radius <= 0.0 for radius in all_radii):
        raise ValueError(
            f"{cfg.name}: all driven wheel radii must be positive."
        )

    # ros2_control uses one nominal radius and side multipliers.
    nominal_radius = sum(all_radii) / len(all_radii)

    left_radius = sum(w.radius for w in left_wheels) / len(left_wheels)
    right_radius = sum(w.radius for w in right_wheels) / len(right_wheels)

    left_radius_multiplier = left_radius / nominal_radius
    right_radius_multiplier = right_radius / nominal_radius

    # Check that wheels on the same side have compatible radii.
    tolerance = 1e-6

    for side_name, wheels in (
        ("left", left_wheels),
        ("right", right_wheels),
    ):
        reference_radius = wheels[0].radius

        for wheel in wheels[1:]:
            if abs(wheel.radius - reference_radius) > tolerance:
                raise ValueError(
                    f"{cfg.name}: all {side_name} driven wheels "
                    "must have the same radius when using "
                    "diff_drive_controller."
                )

    # ---------------------------------------------------------
    # 3. Build ros2_control YAML.
    # ---------------------------------------------------------
    return {
        "controller_manager": {
            "ros__parameters": {
                "update_rate": 50,

                "joint_state_broadcaster": {
                    "type": "joint_state_broadcaster/JointStateBroadcaster"
                },

                "diff_drive_controller": {
                    "type": "diff_drive_controller/DiffDriveController"
                },
            }
        },

        "diff_drive_controller": {
            "ros__parameters": {

                # Wheel joints
                "left_wheel_names": [
                    f"{w.name}_wheel_joint" for w in left_wheels
                ],

                "right_wheel_names": [
                    f"{w.name}_wheel_joint" for w in right_wheels
                ],

                # Robot geometry
                "wheel_separation": wheel_separation,
                "wheel_radius": nominal_radius,

                "left_wheel_radius_multiplier": left_radius_multiplier,
                "right_wheel_radius_multiplier": right_radius_multiplier,

                # Odometry and TF
                "odom_frame_id": "odom",
                "base_frame_id": "base_footprint",
                "enable_odom_tf": True,

                # Velocity command interface
                "use_stamped_vel": True,
                "cmd_vel_timeout": 0.5,

                # Odometry configuration
                "publish_rate": 50.0,
                "velocity_rolling_window_size": 10,
                "open_loop": False,
                "position_feedback": True,

                # Initial covariance estimates.
                # These values can be tuned after simulation tests.
                "pose_covariance_diagonal": [
                    0.001, 0.001, 0.001,
                    0.001, 0.001, 0.01
                ],

                "twist_covariance_diagonal": [
                    0.001, 0.001, 0.001,
                    0.001, 0.001, 0.01
                ],
            }
        },
    }


def _ackermann_yaml(cfg: KinematicConfig) -> dict:
    steer = [w for w in cfg.wheels if w.wheel_type == "steerable"]
    fixed = [w for w in cfg.wheels if w.wheel_type == "fixed"]

    is_ackermann = len(steer) == 2
    ctrl_type = (
        "ackermann_steering_controller/AckermannSteeringController"
        if is_ackermann
        else "tricycle_steering_controller/TricycleSteeringController"
    )
    ctrl_name = (
        "ackermann_steering_controller"
        if is_ackermann
        else "tricycle_steering_controller"
    )

    if is_ackermann:
        if len(fixed) != 2:
            raise ValueError(
                f"{cfg.name}: Ackermann needs exactly two fixed traction "
                "wheels and two steerable wheels."
            )

        groups = {w.steering_group for w in steer}
        if len(groups) != 1 or None in groups:
            raise ValueError(
                f"{cfg.name}: the two front wheels must share "
                "one steering_group."
            )

        def right_left_pair(wheels, role):
            right = [w for w in wheels if w.y < 0.0]
            left = [w for w in wheels if w.y > 0.0]
            if len(right) != 1 or len(left) != 1:
                raise ValueError(
                    f"{cfg.name}: no right and left wheel could be "
                    f"identified for {role}."
                )
            return right[0], left[0]

        rear_right, rear_left = right_left_pair(fixed, "traction")
        front_right, front_left = right_left_pair(steer, "steering")

        if abs(rear_right.radius - rear_left.radius) > 1e-9:
            raise ValueError(
                f"{cfg.name}: the rear wheels must have the same radius."
            )

        traction_track = abs(rear_left.y - rear_right.y)
        steering_track = abs(front_left.y - front_right.y)

        params = {
            "traction_joints_names": [
                f"{rear_right.name}_wheel_joint",
                f"{rear_left.name}_wheel_joint",
            ],
            "steering_joints_names": [
                f"{front_right.name}_steer_joint",
                f"{front_left.name}_steer_joint",
            ],
            "wheelbase": cfg.chassis["wheelbase"],
            "traction_track_width": traction_track,
            "steering_track_width": steering_track,
            "traction_wheels_radius": rear_right.radius,
            "reference_timeout": 0.5,
            "open_loop": False,
            "position_feedback": False,
            "velocity_rolling_window_size": 10,
            "base_frame_id": "base_footprint",
            "odom_frame_id": "odom",
            "enable_odom_tf": True,
            "twist_covariance_diagonal": [
                0.001, 0.001, 0.001,
                0.001, 0.001, 0.01,
            ],
            "pose_covariance_diagonal": [
                0.001, 0.001, 0.001,
                0.001, 0.001, 0.01,
            ],
        }

    else:
        # Tricycle: two fixed traction wheels and one steerable wheel on the
        # centerline. The controller of the same steering library as the
        # Ackermann one (tricycle_steering_controller) takes the two traction
        # joints, right then left, and the single steering joint. The older
        # tricycle_controller drives and steers one and the same wheel, which
        # is another vehicle.
        if len(steer) != 1 or len(fixed) != 2:
            raise ValueError(
                f"{cfg.name}: a tricycle needs exactly two fixed traction "
                "wheels and one steerable wheel."
            )
        right = [w for w in fixed if w.y < 0.0]
        left = [w for w in fixed if w.y > 0.0]
        if len(right) != 1 or len(left) != 1:
            raise ValueError(
                f"{cfg.name}: the traction wheels of a tricycle must be one "
                "on each side of the centerline."
            )
        if abs(right[0].radius - left[0].radius) > 1e-9:
            raise ValueError(
                f"{cfg.name}: the traction wheels must have the same radius."
            )
        if abs(steer[0].y) > 1e-9:
            raise ValueError(
                f"{cfg.name}: the steerable wheel of a tricycle must be on "
                "the centerline."
            )
        params = {
            "traction_joints_names": [
                f"{right[0].name}_wheel_joint",
                f"{left[0].name}_wheel_joint",
            ],
            "steering_joints_names": [f"{steer[0].name}_steer_joint"],
            "wheelbase": wheelbase(cfg),
            "traction_track_width": abs(left[0].y - right[0].y),
            "traction_wheels_radius": right[0].radius,
            "reference_timeout": 0.5,
            "open_loop": False,
            "position_feedback": False,
            "velocity_rolling_window_size": 10,
            "base_frame_id": "base_footprint",
            "odom_frame_id": "odom",
            "enable_odom_tf": True,
            "twist_covariance_diagonal": [
                0.001, 0.001, 0.001,
                0.001, 0.001, 0.01,
            ],
            "pose_covariance_diagonal": [
                0.001, 0.001, 0.001,
                0.001, 0.001, 0.01,
            ],
        }

    return {
        "controller_manager": {
            "ros__parameters": {
                "update_rate": 50,
                "joint_state_broadcaster": {
                    "type": "joint_state_broadcaster/JointStateBroadcaster"
                },
                ctrl_name: {"type": ctrl_type},
            }
        },
        ctrl_name: {"ros__parameters": params},
    }


def _mecanum_yaml(cfg: KinematicConfig) -> dict:
    """Parameters of the official ROS 2 Jazzy MecanumDriveController.

    kinematics.wheels_radius                              = r
    kinematics.sum_of_robot_center_projection_on_X_Y_axis = lx + ly
    """
    fl = next(w for w in cfg.wheels if w.x > 0 and w.y > 0)
    fr = next(w for w in cfg.wheels if w.x > 0 and w.y < 0)
    rl = next(w for w in cfg.wheels if w.x < 0 and w.y > 0)
    rr = next(w for w in cfg.wheels if w.x < 0 and w.y < 0)

    lx = (abs(fl.x) + abs(fr.x) + abs(rl.x) + abs(rr.x)) / 4.0
    ly = (abs(fl.y) + abs(fr.y) + abs(rl.y) + abs(rr.y)) / 4.0
    radii = {fl.radius, fr.radius, rl.radius, rr.radius}
    if max(radii) - min(radii) > 1e-9:
        raise ValueError(f"{cfg.name}: mecanum_drive_controller needs equal wheel radii")

    return {
        "controller_manager": {
            "ros__parameters": {
                "update_rate": 50,
                "joint_state_broadcaster": {
                    "type": "joint_state_broadcaster/JointStateBroadcaster"},
                "mecanum_drive_controller": {
                    "type": "mecanum_drive_controller/MecanumDriveController"},
            }
        },
        "mecanum_drive_controller": {
            "ros__parameters": {
                "front_left_wheel_command_joint_name": f"{fl.name}_wheel_joint",
                "front_right_wheel_command_joint_name": f"{fr.name}_wheel_joint",
                "rear_left_wheel_command_joint_name": f"{rl.name}_wheel_joint",
                "rear_right_wheel_command_joint_name": f"{rr.name}_wheel_joint",

                "reference_timeout": 0.5,

                "kinematics": {
                    "base_frame_offset": {"x": 0.0, "y": 0.0, "theta": 0.0},
                    "wheels_radius": fl.radius,
                    "sum_of_robot_center_projection_on_X_Y_axis": lx + ly,
                },

                "base_frame_id": "base_footprint",
                "odom_frame_id": "odom",
                "enable_odom_tf": True,
                "tf_frame_prefix_enable": False,
            }
        },
    }


BRIDGE_NODE_NAME = "kin2ros_kinematic_bridge"
BRIDGE_SCRIPT = "kin2ros_kinematic_bridge.py"


def _custom_yaml(cfg: KinematicConfig, controller_name: str) -> dict:
    """Layouts with no matching entry in ros2_controllers (heterogeneous
    fixed + roller wheels whose kappa coincides with a canonical one but whose
    topology does not).

    Wheel speeds are commanded through the stock
    forward_command_controller/ForwardCommandController (velocity interface),
    so nothing has to be compiled. The Kin2ROS kinematics live in the generated
    node ``kin2ros_kinematic_bridge`` (scripts/kin2ros_kinematic_bridge.py):

        cmd_vel (TwistStamped) --W--> <controller>/commands   (phi_dot)
        /joint_states          --E--> <controller>/odom + TF  (xi_hat)

    with W = rho^-1 J_phi P (cfg.wheel_speed_map) and E = J_phi^+ rho
    (cfg.twist_estimator). Both matrices are stored in the YAML so the node
    carries no geometry of its own. Castors are excluded, as in J_phi.
    Steerable wheels need position interfaces and are not handled here."""
    driven = [w for w in cfg.wheels if w.wheel_type != "castor"]
    if any(w.wheel_type == "steerable" for w in driven):
        raise ValueError(
            f"{cfg.name}: the pseudoinverse path supports fixed/roller wheels "
            "only; steerable wheels need a dedicated controller.")
    joints = [f"{w.name}_wheel_joint" for w in driven]
    # Both maps are expressed in the navigation frame (base_footprint), the
    # frame in which Navigation2 commands the twist and reads the odometry.
    nav = cfg.in_navigation_frame()
    W = np.round(nav.wheel_speed_map(), 12) + 0.0
    E = np.round(nav.twist_estimator(), 12) + 0.0
    return {
        "controller_manager": {
            "ros__parameters": {
                "update_rate": 50,
                "joint_state_broadcaster": {
                    "type": "joint_state_broadcaster/JointStateBroadcaster"},
                controller_name: {
                    "type": "forward_command_controller/ForwardCommandController"},
            }
        },
        controller_name: {
            "ros__parameters": {
                "joints": joints,
                "interface_name": "velocity",
            }
        },
        BRIDGE_NODE_NAME: {
            "ros__parameters": {
                "wheel_joints": joints,
                "wheel_speed_map": [float(v) for v in W.flatten()],
                "twist_estimator": [float(v) for v in E.flatten()],
                "cmd_topic": f"/{controller_name}/cmd_vel",
                "commands_topic": f"/{controller_name}/commands",
                "odom_topic": f"/{controller_name}/odom",
                "base_frame_id": "base_footprint",
                "odom_frame_id": "odom",
                "cmd_timeout": 0.5,
            }
        },
    }


def resolve_controller_name(cfg: KinematicConfig) -> str:
    """Returns the CONCRETE controller name that generate_controller_config
    actually writes into controllers.yaml. Needed because kappa=(1,1) covers
    both Ackermann (2 steerable wheels) and tricycle (1 steerable wheel),
    which resolve to two different controllers from the same table entry."""
    family = cfg.controller_family()
    if family == "ackermann_steering_controller":
        steer = [w for w in cfg.wheels if w.wheel_type == "steerable"]
        return ("ackermann_steering_controller" if len(steer) == 2
                else "tricycle_steering_controller")
    return family


def generate_controller_config(cfg: KinematicConfig) -> str:
    """Algorithm 4: C = GenerateControllerConfig(kappa, J_phi, rho)."""
    family = cfg.controller_family()
    if family == "diff_drive_controller":
        data = _diff_drive_yaml(cfg)
    elif family == "ackermann_steering_controller":
        data = _ackermann_yaml(cfg)
    elif family == "mecanum_drive_controller":
        data = _mecanum_yaml(cfg)
    else:
        data = _custom_yaml(cfg, family)
    class _NoAlias(yaml.SafeDumper):
        # rcl_yaml_param_parser rejects anchors/aliases: always expand them.
        def ignore_aliases(self, data):
            return True

    return yaml.dump(data, Dumper=_NoAlias, sort_keys=False,
                     default_flow_style=False)


# ---------------------------------------------------------------------
# Runtime topic names of each controller family (single source of truth for
# launch_generator.py, nav2_generator.py and validate.py).
# diff/tricycle expose ~/cmd_vel + ~/odom; the steering/omni controller
# library exposes ~/reference + ~/odometry. Generated custom controllers
# follow the diff-drive convention. (Verify against the controller version
# installed on your distribution; the table is the only place to edit.)
# ---------------------------------------------------------------------
_CONTROLLER_TOPICS = {
    "diff_drive_controller": ("cmd_vel", "odom"),
    "tricycle_steering_controller": ("reference", "odometry"),
    "ackermann_steering_controller": ("reference", "odometry"),
    "mecanum_drive_controller": ("reference", "odometry"),
}


def controller_topics(cfg: KinematicConfig):
    """Returns (cmd_topic, odom_topic) as absolute topic names."""
    name = resolve_controller_name(cfg)
    cmd, odom = _CONTROLLER_TOPICS.get(name, ("cmd_vel", "odom"))
    return f"/{name}/{cmd}", f"/{name}/{odom}"

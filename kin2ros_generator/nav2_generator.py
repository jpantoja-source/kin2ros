"""
kin2ros_generator.nav2_generator
================================

Generates the Nav2 parameter file (ROS 2 Jazzy) for the robot described by a
KinematicConfig. Algorithm 7 (f6) of the paper.

Everything that must agree with another artifact is imported from the module
that owns it, never retyped:

    footprint, castor/wheel size, steering limit  <- urdf_generator
    LiDAR topic / range                           <- gazebo_generator
    odometry and cmd_vel topics                   <- controller_generator
    robot spawn pose                              <- SPAWN_POSE (launch_generator)

Per-kappa selection (Table 1 of the paper)
------------------------------------------
    nonholonomic, in-place rotation (kappa = (2,0))  RPP  + NavFn
    car-like, no in-place rotation   (kappa = (1,1))  RPP* + Smac Hybrid-A*
                                                      (*rotate-to-heading off,
                                                      fixed curvature lookahead
                                                      projected past the goal,
                                                      min. turning radius from
                                                      wheelbase and steer limit)
    omnidirectional (delta_m = 3)                   MPPI (Omni) + NavFn
                                                      AMCL Omni motion model

Fixes with respect to the previous revision (all verified against the Nav2
Jazzy documentation):
    * behavior_server used Humble parameter names (costmap_topic, footprint_topic)
      and global_frame=odom; Jazzy uses local_/global_costmap_topic, local_frame,
      global_frame=map.
    * AMCL had no initial pose, so map->odom was never published and both
      costmaps/BT waited forever for the `map` frame.
    * MPPI had no critics (the controller cannot score trajectories).
    * Footprint ignored castors and wheel radii; inflation radius (0.30 m) was
      smaller than the robot's circumscribed radius.
    * Goal checker id aligned with the Jazzy default (`general_goal_checker`).
    * Odometry / cmd_vel topics derived from the dispatched controller.
"""

from __future__ import annotations

import math

import yaml

from .kinematics import KinematicConfig
from .urdf_generator import (WHEEL_WIDTH, CASTOR_RADIUS, MAX_STEER_ANGLE,
                             wheelbase)
from .gazebo_generator import SCAN_TOPIC, LIDAR_RANGE_MIN, LIDAR_RANGE_MAX
from .controller_generator import controller_topics
from .behavior_tree_generator import (REVERSING_NAMESPACE, FORWARD_CONTROLLER,
                                      REVERSING_CONTROLLER)

# World-frame pose at which the robot is spawned (== AMCL initial pose).
SPAWN_POSE = (0.0, 0.0, 0.0)          # x [m], y [m], yaw [rad]

BASE_FRAME = "base_footprint"
ODOM_FRAME = "odom"
MAP_FRAME = "map"

# Conservative velocity limits (m/s, rad/s) used by every controller.
V_LIN = 0.35
V_ANG = 1.0

INFLATION_MARGIN = 0.25               # [m] added to the circumscribed radius

# Fixed lookahead of the steering carrot of a car-like platform, as a
# fraction of R_min and capped by the Nav2 default of curvature_lookahead_dist.
#
# The goal is accepted only if the heading is within yaw_goal_tolerance before
# the vehicle reaches the last pose of the path: at that pose the tracking
# controller has one path point left and rejects it. A pure pursuit with
# lookahead L leaves the final arc of radius R about L before its end and
# arrives with a heading error that grows with L / R (about 0.2 L/R on average
# and 0.35 L/R at worst in a kinematic simulation of the control law). With
# L = 0.6 m and R = 0.714 m that is 0.17 to 0.29 rad against a tolerance of
# 0.25 rad, which is what the closed-loop runs showed (arrival errors of 0.24
# to 0.25 rad and recoveries at the goal). Half a turning radius halves it.
CURVATURE_LOOKAHEAD_MAX = 0.6          # [m]
CURVATURE_LOOKAHEAD_RATIO = 0.5        # of R_min


# =============================================================
# 1. GEOMETRY
# =============================================================

def _convex_hull(points):
    """Monotone-chain convex hull (counter-clockwise)."""
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower = []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)

    upper = []
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)

    return lower[:-1] + upper[:-1]


def _wheel_extent(w):
    """Half extents (along x, along y) of the wheel body seen from above."""
    if w.wheel_type == "castor":
        return CASTOR_RADIUS, CASTOR_RADIUS
    if w.wheel_type == "steerable":
        # A steered wheel turns about its kingpin: bound it by the circle
        # that its corners sweep, whatever the steering angle.
        swept = round(math.hypot(w.radius, WHEEL_WIDTH / 2.0), 4)
        return swept, swept
    return w.radius, WHEEL_WIDTH / 2.0


def _footprint(cfg: KinematicConfig):
    """
    Convex hull of the chassis rectangle and of every wheel body (castors
    included, since they bound the swept area just like driven wheels).
    """
    length = float(cfg.chassis.get("length", 0.50))
    width = float(cfg.chassis.get("width", 0.40))
    if length <= 0.0 or width <= 0.0:
        raise ValueError(f"{cfg.name}: chassis length and width must be positive.")

    pts = [(length / 2, width / 2), (length / 2, -width / 2),
           (-length / 2, -width / 2), (-length / 2, width / 2)]

    for w in cfg.wheels:
        ex, ey = _wheel_extent(w)
        for sx in (-1, 1):
            for sy in (-1, 1):
                pts.append((float(w.x) + sx * ex, float(w.y) + sy * ey))

    # The footprint is expressed in base_footprint (the navigation frame),
    # which may be offset from the chassis center (navigation_reference).
    rx, ry = cfg.navigation_reference()
    return [[round(x - rx, 4) + 0.0, round(y - ry, 4) + 0.0]
            for x, y in _convex_hull(pts)]


def circumscribed_radius(footprint) -> float:
    return max(math.hypot(x, y) for x, y in footprint)


def _is_car_like(cfg: KinematicConfig) -> bool:
    """kappa = (1,1): one steering DOF, no in-place rotation."""
    return tuple(cfg.mobility()) == (1, 1)


def _is_holonomic(cfg: KinematicConfig) -> bool:
    return cfg.planner_class() == "omnidirectional"


def min_turning_radius(cfg: KinematicConfig) -> float:
    """R_min = l / tan(delta_max) of the navigation frame (traction-axle
    midpoint), with delta_max the steering limit of the equivalent bicycle.
    The URDF gives every steering joint the limit that this radius needs
    (urdf_generator.steer_joint_limit), so the radius the planner uses is one
    the vehicle can follow."""
    return wheelbase(cfg) / math.tan(MAX_STEER_ANGLE)


def plans_reversing(cfg: KinematicConfig) -> bool:
    """True when the car-like stack may drive backwards as part of the plan.
    This is the default. Paths are forward (Dubins) whenever a forward path
    exists; when none exists (the vehicle faces a wall, or the goal can only
    be entered backwards) the path comes from a second planner server with
    the Reeds-Shepp model and is followed by a tracker that accepts
    direction changes (behavior_tree_generator explains the rule). The key
    ``reversing: false`` of the configuration file removes that second
    planner, for vehicles that must not reverse."""
    if not _is_car_like(cfg):
        return False
    if cfg.reversing not in (None, True, False):
        raise ValueError(f"'{cfg.name}': reversing must be true or false")
    return cfg.reversing is not False


def dead_end_backup_distance(cfg: KinematicConfig):
    """Distance [m] a forward-only car-like platform backs up as its first
    recovery action, or None for every other platform (a platform that plans
    reversing maneuvers leaves a dead end as part of its plan).

    During a U-turn at
    R_min the outer front corner of the footprint sweeps a circle of radius
    hypot(R_min + half_width, front), with `front` the distance from the
    navigation frame to the front of the footprint. A vehicle that stops
    with its nose at a wall has only `front` available, so no forward path
    exists until it has backed up by the difference."""
    if not _is_car_like(cfg) or plans_reversing(cfg):
        return None
    footprint = _footprint(cfg)
    half_width = max(abs(y) for _, y in footprint)
    front = max(x for x, _ in footprint)
    swept = math.hypot(min_turning_radius(cfg) + half_width, front)
    return round(swept - front, 2)


# =============================================================
# 2. COSTMAPS
# =============================================================

def _costmap_parameters(footprint, local: bool):
    inflation = round(circumscribed_radius(footprint) + INFLATION_MARGIN, 2)

    params = {
        "use_sim_time": True,
        "global_frame": ODOM_FRAME if local else MAP_FRAME,
        "robot_base_frame": BASE_FRAME,
        "transform_tolerance": 0.3,
        "update_frequency": 5.0 if local else 1.0,
        "publish_frequency": 2.0 if local else 1.0,
        "footprint": str(footprint),
        "resolution": 0.05,
        "plugins": (["obstacle_layer", "inflation_layer"] if local
                    else ["static_layer", "obstacle_layer", "inflation_layer"]),

        "obstacle_layer": {
            "plugin": "nav2_costmap_2d::ObstacleLayer",
            "enabled": True,
            "observation_sources": "scan",
            "scan": {
                "topic": SCAN_TOPIC,
                "data_type": "LaserScan",
                "marking": True,
                "clearing": True,
                "inf_is_valid": True,
                "obstacle_min_range": LIDAR_RANGE_MIN,
                "obstacle_max_range": round(LIDAR_RANGE_MAX - 0.5, 2),
                "raytrace_min_range": LIDAR_RANGE_MIN,
                "raytrace_max_range": LIDAR_RANGE_MAX,
                "max_obstacle_height": 2.0,
            },
        },

        "inflation_layer": {
            "plugin": "nav2_costmap_2d::InflationLayer",
            "enabled": True,
            "inflation_radius": inflation,
            "cost_scaling_factor": 3.0,
        },

        "always_send_full_costmap": True,
    }

    if local:
        params.update({"rolling_window": True, "width": 3, "height": 3})
    else:
        params["track_unknown_space"] = True
        params["static_layer"] = {
            "plugin": "nav2_costmap_2d::StaticLayer",
            "map_subscribe_transient_local": True,
        }

    return params


# =============================================================
# 3. AMCL
# =============================================================

def _amcl_parameters(cfg: KinematicConfig):
    x, y, yaw = SPAWN_POSE
    return {
        "use_sim_time": True,
        "global_frame_id": MAP_FRAME,
        "odom_frame_id": ODOM_FRAME,
        "base_frame_id": BASE_FRAME,
        "scan_topic": SCAN_TOPIC,
        "tf_broadcast": True,
        "transform_tolerance": 1.0,

        "robot_model_type": (
            "nav2_amcl::OmniMotionModel" if _is_holonomic(cfg)
            else "nav2_amcl::DifferentialMotionModel"
        ),

        # Without an initial pose AMCL never publishes map->odom.
        "set_initial_pose": True,
        "always_reset_initial_pose": False,
        "initial_pose": {"x": x, "y": y, "z": 0.0, "yaw": yaw},

        "min_particles": 500,
        "max_particles": 2000,
        "update_min_d": 0.10,
        "update_min_a": 0.10,
        "resample_interval": 1,

        "laser_model_type": "likelihood_field",
        "laser_min_range": LIDAR_RANGE_MIN,
        "laser_max_range": LIDAR_RANGE_MAX,
        "max_beams": 60,
        "sigma_hit": 0.20,
        "z_hit": 0.5,
        "z_rand": 0.5,
        "laser_likelihood_max_dist": 2.0,

        "alpha1": 0.2, "alpha2": 0.2, "alpha3": 0.2, "alpha4": 0.2, "alpha5": 0.2,

        "save_pose_rate": 0.5,
    }


# =============================================================
# 4. CONTROLLER SERVER
# =============================================================

_MPPI_CRITICS = {
    "ConstraintCritic": {"enabled": True, "cost_power": 1, "cost_weight": 4.0},
    "GoalCritic": {"enabled": True, "cost_power": 1, "cost_weight": 5.0,
                   "threshold_to_consider": 1.4},
    "GoalAngleCritic": {"enabled": True, "cost_power": 1, "cost_weight": 3.0,
                        "threshold_to_consider": 0.5},
    "CostCritic": {"enabled": True, "cost_power": 1, "cost_weight": 3.81,
                   "critical_cost": 300.0, "consider_footprint": True,
                   "collision_cost": 1000000.0, "near_goal_distance": 1.0,
                   "trajectory_point_step": 2},
    "PathAlignCritic": {"enabled": True, "cost_power": 1, "cost_weight": 14.0,
                        "max_path_occupancy_ratio": 0.05,
                        "trajectory_point_step": 4,
                        "threshold_to_consider": 0.5,
                        "offset_from_furthest": 20,
                        "use_path_orientations": False},
    "PathFollowCritic": {"enabled": True, "cost_power": 1, "cost_weight": 5.0,
                         "offset_from_furthest": 5,
                         "threshold_to_consider": 1.4},
    "PathAngleCritic": {"enabled": True, "cost_power": 1, "cost_weight": 2.0,
                        "offset_from_furthest": 4,
                        "threshold_to_consider": 0.5,
                        "max_angle_to_furthest": 1.0, "mode": 0},
}


def _controller_parameters(cfg: KinematicConfig):
    _, odom = controller_topics(cfg)

    params = {
        "use_sim_time": True,
        "controller_frequency": 20.0,
        "odom_topic": odom,
        "enable_stamped_cmd_vel": True,     # default is False in Jazzy

        "min_x_velocity_threshold": 0.001,
        "min_y_velocity_threshold": 0.001,
        "min_theta_velocity_threshold": 0.001,
        "failure_tolerance": 0.3,

        "progress_checker_plugins": ["progress_checker"],
        "goal_checker_plugins": ["general_goal_checker"],
        "controller_plugins": ["FollowPath"],

        "progress_checker": {
            "plugin": "nav2_controller::SimpleProgressChecker",
            "required_movement_radius": 0.10,
            "movement_time_allowance": 10.0,
        },
        "general_goal_checker": {
            "plugin": "nav2_controller::SimpleGoalChecker",
            "xy_goal_tolerance": 0.20,
            "yaw_goal_tolerance": 0.25 if _is_car_like(cfg) else 0.20,
            # A stateful checker stops checking the position once it has
            # been within tolerance, so that a rotation in place towards the
            # goal heading cannot undo it. A car-like vehicle does not rotate
            # in place: for a goal at its own position with another heading
            # the position is latched on the first cycle, and the goal is then
            # reported as reached wherever the heading first matches, in the
            # middle of the U-turn. Position and heading are therefore
            # required together.
            "stateful": not _is_car_like(cfg),
        },
    }

    if _is_holonomic(cfg):
        params["FollowPath"] = {
            "plugin": "nav2_mppi_controller::MPPIController",
            "motion_model": "Omni",
            "time_steps": 56,
            "model_dt": 0.05,
            "batch_size": 2000,
            "vx_std": 0.2, "vy_std": 0.2, "wz_std": 0.4,
            "vx_max": V_LIN, "vx_min": -V_LIN,
            "vy_max": V_LIN,
            "wz_max": V_ANG,
            "iteration_count": 1,
            "prune_distance": 1.7,
            "transform_tolerance": 0.1,
            "temperature": 0.3,
            "gamma": 0.015,
            "visualize": False,
            "regenerate_noises": True,
            "critics": list(_MPPI_CRITICS),
            **_MPPI_CRITICS,
        }
        return params

    rpp = {
        "plugin": ("nav2_regulated_pure_pursuit_controller"
                   "::RegulatedPurePursuitController"),
        "desired_linear_vel": V_LIN,
        "lookahead_dist": 0.50,
        "min_lookahead_dist": 0.25,
        "max_lookahead_dist": 0.75,
        "lookahead_time": 1.5,
        "use_velocity_scaled_lookahead_dist": True,
        "min_approach_linear_velocity": 0.05,
        "approach_velocity_scaling_dist": 0.60,
        "use_collision_detection": True,
        "max_allowed_time_to_collision_up_to_carrot": 1.0,
        "use_regulated_linear_velocity_scaling": True,
        "use_cost_regulated_linear_velocity_scaling": False,
        "allow_reversing": False,
        "max_angular_accel": 2.0,
        "transform_tolerance": 0.1,
    }

    if _is_car_like(cfg):
        # Ackermann / tricycle cannot spin in place and cannot turn tighter
        # than R_min: no rotate-to-heading, curvature-regulated speed.
        #
        # The vehicle cannot correct its heading once it is on the goal, so
        # it has to arrive aligned. With a fixed curvature lookahead the
        # steering carrot is taken at a constant distance, and
        # interpolate_curvature_after_goal projects it beyond the last pose
        # along the final direction of the path instead of pinning it to the
        # goal point (Nav2: "to avoid oscillations at the end of the path").
        #
        # FollowPath tracks forward (Dubins) paths and keeps allow_reversing
        # off. With reversing allowed the controller takes the sign of the
        # speed from the side the last pose is on, so a vehicle that passes
        # the last pose with the heading out of tolerance is sent back and
        # forth over it at the approach speed until the progress checker
        # gives up; with reversing off it keeps creeping along the final
        # direction of the path and the heading converges.
        r_min = min_turning_radius(cfg)
        rpp.update({
            "use_rotate_to_heading": False,
            "allow_reversing": False,
            "lookahead_dist": 0.75,
            "min_lookahead_dist": 0.40,
            "max_lookahead_dist": 1.00,
            "use_fixed_curvature_lookahead": True,
            "curvature_lookahead_dist":
                round(min(CURVATURE_LOOKAHEAD_MAX,
                          CURVATURE_LOOKAHEAD_RATIO * r_min), 2),
            "interpolate_curvature_after_goal": True,
            "regulated_linear_scaling_min_radius": round(r_min, 3),
            "regulated_linear_scaling_min_speed": 0.10,
        })
    else:
        rpp.update({
            "use_rotate_to_heading": True,
            "rotate_to_heading_angular_vel": V_ANG,
        })

    params["FollowPath"] = rpp

    if plans_reversing(cfg):
        # FollowPathReversing tracks the Reeds-Shepp paths of the reversing
        # planner. Such a path contains cusps where the vehicle changes
        # direction (Nav2: allow_reversing "cannot be set to true if
        # use_rotate_to_heading is true", and those paths are "made by the
        # Smac Planner variants"), and it comes back close to itself around
        # a cusp, so the search for the closest path point is bounded to one
        # turning radius of path length; Nav2 asks for a smaller bound than
        # the default on paths with loops, to prevent shortcuts.
        reversing = dict(rpp)
        reversing.update({
            "allow_reversing": True,
            "max_robot_pose_search_dist":
                round(min_turning_radius(cfg), 2),
        })
        params["controller_plugins"] = [FORWARD_CONTROLLER,
                                        REVERSING_CONTROLLER]
        params[REVERSING_CONTROLLER] = reversing

    return params


# =============================================================
# 5. PLANNER SERVER
# =============================================================

def _planner_parameters(cfg: KinematicConfig, reversing: bool = False):
    """Planner server. ``reversing`` gives the parameters of the second
    planner server of a car-like platform (Reeds-Shepp); the first one plans
    forward paths (Dubins)."""
    if _is_car_like(cfg):
        grid = {
            "plugin": "nav2_smac_planner::SmacPlannerHybrid",
            "downsample_costmap": False,
            "downsampling_factor": 1,
            "tolerance": 0.25,
            "allow_unknown": True,
            "max_iterations": 1000000,
            "max_on_approach_iterations": 1000,
            "max_planning_time": 5.0,
            # Dubins: forward arcs only. Reeds-Shepp: forward and reverse
            # arcs, so the plan can leave a dead end or back into a goal.
            # The two models need one planner server each: SmacPlannerHybrid
            # keeps its motion table in static storage, and two instances in
            # one process end up sharing the model of the last one to plan.
            "motion_model_for_search":
                "REEDS_SHEPP" if reversing else "DUBIN",
            "angle_quantization_bins": 72,
            "analytic_expansion_ratio": 3.5,
            # Nav2: "should never be smaller than 4-5x the minimum turning
            # radius being used, or planning times will begin to spike".
            "analytic_expansion_max_length":
                round(max(3.0, 5.0 * min_turning_radius(cfg)), 2),
            "minimum_turning_radius": round(min_turning_radius(cfg), 3),
            "reverse_penalty": 2.0,
            "change_penalty": 0.0,
            "non_straight_penalty": 1.2,
            "cost_penalty": 2.0,
            "retrospective_penalty": 0.015,
            "lookup_table_size": 20.0,
            "cache_obstacle_heuristic": False,
            "smooth_path": True,
            "smoother": {"max_iterations": 1000, "w_smooth": 0.3,
                         "w_data": 0.2, "tolerance": 1.0e-10},
        }
    else:
        grid = {
            "plugin": "nav2_navfn_planner::NavfnPlanner",
            "tolerance": 0.5,
            "use_astar": True,
            "allow_unknown": True,
        }

    return {
        "use_sim_time": True,
        "expected_planner_frequency": 5.0,
        "planner_plugins": ["GridBased"],
        "GridBased": grid,
    }


# =============================================================
# 6. OTHER SERVERS
# =============================================================

def _smoother_parameters():
    return {
        "use_sim_time": True,
        "smoother_plugins": ["simple_smoother"],
        "simple_smoother": {
            "plugin": "nav2_smoother::SimpleSmoother",
            "tolerance": 1.0e-10,
            "max_its": 1000,
            "do_refinement": True,
        },
    }


def _behavior_parameters(cfg: KinematicConfig):
    # Car-like robots cannot rotate around their own center.
    # Therefore Spin is not loaded for Ackermann / tricycle.
    car_like = _is_car_like(cfg)

    plugins = (
        ["backup", "drive_on_heading", "wait"]
        if car_like
        else ["spin", "backup", "drive_on_heading", "wait"]
    )

    params = {
        "use_sim_time": True,
        "local_costmap_topic": "local_costmap/costmap_raw",
        "global_costmap_topic": "global_costmap/costmap_raw",
        "local_footprint_topic": "local_costmap/published_footprint",
        "global_footprint_topic": "global_costmap/published_footprint",
        "local_frame": ODOM_FRAME,
        "global_frame": MAP_FRAME,
        "robot_base_frame": BASE_FRAME,
        "transform_tolerance": 0.1,
        "cycle_frequency": 10.0,
        "enable_stamped_cmd_vel": True,
        "behavior_plugins": plugins,
        "backup": {"plugin": "nav2_behaviors::BackUp"},
        "drive_on_heading": {"plugin": "nav2_behaviors::DriveOnHeading"},
        "wait": {"plugin": "nav2_behaviors::Wait"},
    }

    if not car_like:
        params["spin"] = {
            "plugin": "nav2_behaviors::Spin",
            "simulate_ahead_time": 2.0,
            "max_rotational_vel": V_ANG,
            "min_rotational_vel": 0.4,
            "rotational_acc_lim": 2.0,
        }

    return params


def _velocity_smoother_parameters(cfg: KinematicConfig):
    vy = V_LIN if _is_holonomic(cfg) else 0.0
    return {
        "use_sim_time": True,
        "smoothing_frequency": 20.0,
        "scale_velocities": False,
        "feedback": "OPEN_LOOP",
        "max_velocity": [V_LIN, vy, V_ANG],
        "min_velocity": [-V_LIN, -vy, -V_ANG],
        "max_accel": [0.8, 0.8 if vy else 0.0, 1.5],
        "max_decel": [-0.8, -0.8 if vy else 0.0, -1.5],
        "deadband_velocity": [0.0, 0.0, 0.0],
        "velocity_timeout": 1.0,
        "enable_stamped_cmd_vel": True,
    }


# =============================================================
# 7. MAIN GENERATOR
# =============================================================

def generate_nav2_params(cfg: KinematicConfig,
                         with_velocity_smoother: bool = False) -> str:
    """Algorithm 7: N = f6(kappa, Lambda)."""

    footprint = _footprint(cfg)
    _, odom = controller_topics(cfg)

    data = {
        "amcl": {"ros__parameters": _amcl_parameters(cfg)},

        "map_server": {"ros__parameters": {
            "use_sim_time": True,
            #"yaml_filename": "",           # injected by localization_launch.py
        }},

        "bt_navigator": {"ros__parameters": {
            "use_sim_time": True,
            "global_frame": MAP_FRAME,
            "robot_base_frame": BASE_FRAME,
            "odom_topic": odom,
            "transform_tolerance": 0.3,
            "bt_loop_duration": 10,
            "default_server_timeout": 20,
            # The tree of a reversing car-like platform has clients of the
            # second planner server, which is brought up by its own lifecycle
            # manager and takes as long as the first one to precompute its
            # heuristic table; the tree is loaded once that server answers.
            "wait_for_service_timeout":
                120000 if plans_reversing(cfg) else 1000,
            "navigators": ["navigate_to_pose", "navigate_through_poses"],
            "navigate_to_pose": {
                "plugin": "nav2_bt_navigator::NavigateToPoseNavigator"},
            "navigate_through_poses": {
                "plugin": "nav2_bt_navigator::NavigateThroughPosesNavigator"},
        }},

        "controller_server": {"ros__parameters": _controller_parameters(cfg)},
        "planner_server": {"ros__parameters": _planner_parameters(cfg)},
        "smoother_server": {"ros__parameters": _smoother_parameters()},
        "behavior_server": {"ros__parameters": _behavior_parameters(cfg)},

        "waypoint_follower": {"ros__parameters": {
            "use_sim_time": True,
            "loop_rate": 20,
            "stop_on_failure": False,
            "waypoint_task_executor_plugin": "wait_at_waypoint",
            "wait_at_waypoint": {
                "plugin": "nav2_waypoint_follower::WaitAtWaypoint",
                "enabled": True,
                "waypoint_pause_duration": 200,
            },
        }},

        "local_costmap": {"local_costmap": {
            "ros__parameters": _costmap_parameters(footprint, local=True)}},

        "global_costmap": {"global_costmap": {
            "ros__parameters": _costmap_parameters(footprint, local=False)}},
    }

    if plans_reversing(cfg):
        # Second planner server, in its own namespace. Its costmap is a
        # node of that namespace, so the map topic is given in absolute form.
        costmap = _costmap_parameters(footprint, local=False)
        costmap["static_layer"] = dict(costmap["static_layer"],
                                       map_topic="/map")
        data[REVERSING_NAMESPACE] = {
            "planner_server": {
                "ros__parameters": _planner_parameters(cfg, reversing=True)},
            "global_costmap": {"global_costmap": {
                "ros__parameters": costmap}},
        }

    if with_velocity_smoother:
        data["velocity_smoother"] = {
            "ros__parameters": _velocity_smoother_parameters(cfg)}

    return yaml.dump(data, sort_keys=False, default_flow_style=False)

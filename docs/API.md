# API reference

Python API of the package `kin2ros_generator`. Python 3.10 or later, NumPy and PyYAML. No module
imports ROS 2.

```python
from kin2ros_generator.config_loader import load_config
from kin2ros_generator.pipeline import generate_package
from kin2ros_generator.validate import validate_package

cfg = load_config("configs/ackermann.yaml")
print(cfg.mobility())                       # (1, 1)
report = generate_package(cfg, "out")
result = validate_package("out/ackermann_bot_description")
assert result["passed"] == result["total"]
```

## Command line

```
python -m kin2ros_generator.cli CONFIG [-o OUTPUT] [--validate] [--velocity-smoother]
```

| Argument | Meaning |
|---|---|
| `CONFIG` | wheel-configuration YAML file |
| `-o`, `--output` | directory in which `<robot>_description` is created (normally the `src` of a colcon workspace) |
| `--validate` | run the six static checks on the result |
| `--velocity-smoother` | insert `nav2_velocity_smoother` between Navigation2 and the controller |

Exit status: 0 on success, 1 if the configuration file does not exist, 2 if a static check fails.
After `pip install -e .` the same command is available as `kin2ros`.

---

## `kin2ros_generator.kinematics`

### `WHEEL_TYPES`

`("fixed", "steerable", "castor", "roller")`

### `class Wheel`

Dataclass.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `name` | `str` | | unique name; used in link and joint names |
| `x`, `y` | `float` | | position in the chassis frame [m] |
| `radius` | `float` | | wheel radius [m], must be positive |
| `wheel_type` | `str` | | one of `WHEEL_TYPES` |
| `beta` | `float` | `0.0` | orientation of the wheel plane [rad] |
| `steer_actuated` | `bool` | `False` | the steering angle is a commanded degree of freedom |
| `steering_group` | `str \| None` | `None` | wheels of one group share one steering degree of freedom |
| `alpha` | `float` | `0.0` | roller offset angle [rad]; reset to 0 unless the wheel is a roller wheel |
| `num_rollers` | `int` | `9` | rollers instantiated in the URDF |

| Member | Returns |
|---|---|
| `is_roller` (property) | `True` for a roller wheel |
| `rolling_direction()` | `ndarray(2)`, $u_i$ |
| `rolling_direction_perp()` | `ndarray(2)`, $u_{n,i}$ |
| `position_perp()` | `ndarray(2)`, $r_i^\perp = (-y, x)$ |

Raises `ValueError` for an unknown type or a radius that is not positive.

### `class KinematicConfig`

Dataclass.

| Field | Type | Default | Meaning |
|---|---|---|---|
| `name` | `str` | | robot name |
| `wheels` | `list[Wheel]` | | |
| `chassis` | `dict[str, float]` | `{}` | `length`, `width` (required), `wheelbase`, `track_width` |
| `navigation_frame` | `str \| None` | `None` | `None` (automatic), `"chassis_center"` or `"fixed_axle"` |
| `reversing` | `bool \| None` | `None` | car-like platforms; `None` means `True` |
| `body_color` | `tuple \| None` | `None` | RGB in [0, 1]; `None` selects a color by controller family. Appearance only |

| Method | Returns | Notes |
|---|---|---|
| `validate()` | `None` | raises `ValueError` if there is no wheel, a duplicate name, an invalid type, or a missing chassis key |
| `assemble_jacobians()` | `(J_phi, J_perp, names)` | `J_phi` is $n\times3$ over the wheels that are not castors; `J_perp` has one row per fixed or steerable wheel; `names` lists the owners of the rows of `J_perp` |
| `mobility(rank_tol=1e-9)` | `(delta_m, delta_s)` | |
| `kappa()` | `(delta_m, delta_s)` | alias of `mobility()` |
| `controller_family()` | `str` | `diff_drive_controller`, `ackermann_steering_controller`, `mecanum_drive_controller` or `kin2ros_pseudoinverse_controller` |
| `planner_class()` | `str` | `"omnidirectional"` ($\delta_m=3$), `"car_like"` ($\kappa=(1,1)$) or `"nonholonomic"` |
| `rejection_reason()` | `str` or `None` | why no package is generated (rejection set), `None` otherwise |
| `campion_matrices()` | `(C1f, C1s)` | lateral rows of the fixed wheels and of one wheel per steering group |
| `numerical_rank(M)` | `int` | rank of `M diag(1,1,1/ell)` with relative tolerance `RANK_RTOL = 1e-6` |
| `fixed_axle_midpoint()` | `(x, y) \| None` | `None` when the fixed wheels do not share one axle |
| `navigation_reference()` | `(x, y)` | position of `base_footprint` in the chassis frame; raises `ValueError` for an invalid `navigation_frame` |
| `in_navigation_frame()` | `KinematicConfig` | deep copy with wheel positions in the navigation frame |
| `feasible_projection()` | `ndarray(3, 3)` | $P = I - J_\perp^{+}J_\perp$ |
| `wheel_speed_map()` | `ndarray(n, 3)` | $W = \rho^{-1}J_\varphi P$ |
| `twist_estimator()` | `ndarray(3, n)` | $E = (J_\varphi P)^{+}\rho$, constrained least squares |
| `unconstrained_twist_estimator()` | `ndarray(3, n)` | $E_0 = J_\varphi^{+}\rho$ (version 0.1) |
| `pseudo_inverse_map()` | `ndarray(3, n)` | deprecated alias of `twist_estimator()` |
| `apply_ackermann_linkage()` | `self` | recomputes the outer angle of each two-wheel steering group |

---

## `kin2ros_generator.config_loader`

### `load_config(path) -> KinematicConfig`

Reads a YAML file (see [Pipeline.md](Pipeline.md) for the keys), validates it, and applies the
Ackermann linkage. Accepts the legacy keys `theta_deg` (added to `beta_deg`) and `roller_angle_deg`
(alias of `alpha_deg`). Raises `ValueError` for an invalid configuration and `KeyError` for a missing
required key.

### `set_beta_deg(cfg, betas_deg) -> KinematicConfig`

Overrides the orientation of every wheel, in degrees, in order. For what-if analysis of $\kappa$.

---

## `kin2ros_generator.pipeline`

### `generate_package(cfg, output_dir, with_velocity_smoother=False, world=None) -> GenerationReport`

Writes `<output_dir>/<cfg.name>_description/`. `world` is a `WorldSpec`; the default room is used when
it is `None`. Existing files are overwritten.

### `class GenerationReport`

| Field | Type |
|---|---|
| `name` | `str` |
| `kappa` | `tuple` |
| `controller_family` | `str` |
| `planner_class` | `str` |
| `elapsed_seconds` | `float` |
| `files_written` | `list[str]` |

---

## `kin2ros_generator.urdf_generator`

| Name | Signature | Returns |
|---|---|---|
| `generate_urdf` | `(cfg, wheel_width=0.04, chassis_height=0.15, chassis_mass=8.0, wheel_mass=0.6, castor_radius=0.04, castor_mass=0.15, max_wheel_velocity=50.0, chassis_wheel_standoff=0.02) -> str` | URDF (xacro) text with the `ros2_control` block and the LiDAR link |
| `wheelbase` | `(cfg) -> float` | distance between the traction and the steering axle [m] |
| `steer_joint_limit` | `(cfg, wheel) -> float` | limit of the steering joint of `wheel` [rad] |
| `body_color` | `(cfg) -> (r, g, b)` | body color: `cfg.body_color` if set, otherwise by controller family (`BODY_COLORS`) |

Constants: `WHEEL_WIDTH = 0.04`, `CASTOR_RADIUS = 0.04`, `CHASSIS_HEIGHT = 0.15`,
`MAX_STEER_ANGLE = 0.6109`, `LIDAR_HEIGHT_ABOVE_CHASSIS = 0.04`, `SPIN_MARKER_PROTRUSION = 0.005`,
`SPIN_MARKER_THICKNESS_RATIO = 0.25`.

Fixed and steerable wheels carry a spin marker: a yellow radial stripe from the hub to the rim, added
as a second `<visual>` of the wheel link (material `wheel_marker`). It shows in RViz and Gazebo
whether and in which direction a wheel turns, and adds no link, frame, collision or inertia. Roller
wheels show their rotation through the rollers, and castors have none.

Naming: links `base_footprint`, `base_link`, `laser_link`, `<wheel>_wheel`, `<wheel>_steer_link`,
`<wheel>_roller<i>_link`; joints `<wheel>_wheel_joint`, `<wheel>_steer_joint`.

## `kin2ros_generator.gazebo_generator`

`generate_gazebo_snippet(cfg) -> str`: friction tags per wheel type and the LiDAR sensor, to be
inserted before `</robot>`.

Constants: `LIDAR_FRAME = "laser_link"`, `SCAN_TOPIC = "/scan"`, `LIDAR_RANGE_MIN = 0.12`,
`LIDAR_RANGE_MAX = 8.0`, `LIDAR_SAMPLES = 720`, `LIDAR_RATE_HZ = 10`.

## `kin2ros_generator.world_generator`

### `class WorldSpec`

| Field | Default | Meaning |
|---|---|---|
| `room_x`, `room_y` | `10.0`, `8.0` | interior size [m] |
| `wall_thickness`, `wall_height` | `0.2`, `1.0` | [m] |
| `obstacle_height` | `1.0` | [m] |
| `margin` | `1.0` | unknown border around the room in the map [m] |
| `resolution` | `0.05` | map resolution [m/cell] |
| `obstacles` | four boxes | list of `(cx, cy, size_x, size_y)` |

`walls()` returns the four wall rectangles. `validate()` raises `ValueError` if an obstacle lies
outside the room or overlaps the spawn area (0.8 m around the origin).

| Function | Returns |
|---|---|
| `generate_world_sdf(spec) -> str` | SDF world |
| `generate_map(spec, name="kin2ros_map") -> (str, bytes)` | map YAML and PGM image |

Constants: `MAP_BASENAME = "kin2ros_map"`, `WORLD_FILENAME = "kin2ros_world.sdf"`.

```python
from kin2ros_generator.world_generator import WorldSpec
world = WorldSpec(room_x=12.0, room_y=6.0, obstacles=[(3.0, 1.0, 0.5, 0.5)])
generate_package(cfg, "out", world=world)
```

## `kin2ros_generator.controller_generator`

| Function | Returns |
|---|---|
| `generate_controller_config(cfg) -> str` | text of `controllers.yaml` |
| `resolve_controller_name(cfg) -> str` | concrete controller name |
| `controller_topics(cfg) -> (str, str)` | command topic, odometry topic |

See [controller_Generator.md](controller_Generator.md).

## `kin2ros_generator.bridge_generator`

`BRIDGE_SCRIPT: str`: source of the node `kin2ros_kinematic_bridge.py`. The class `Kinematics(W, E)`
defined in that source has `wheel_speeds(vx, vy, wz)`, `twist(wheel_speeds)` and `integrate(xi, dt)`.

## `kin2ros_generator.nav2_generator`

| Function | Returns |
|---|---|
| `generate_nav2_params(cfg, with_velocity_smoother=False) -> str` | text of `nav2_params.yaml` |
| `min_turning_radius(cfg) -> float` | $R_{min}$ [m] |
| `plans_reversing(cfg) -> bool` | whether a car-like stack has the reversing planner; raises `ValueError` if `reversing` is not a boolean |
| `dead_end_backup_distance(cfg) -> float \| None` | back-up distance of a forward-only car-like platform [m]; `None` otherwise |
| `circumscribed_radius(footprint) -> float` | largest distance from the origin to a footprint vertex [m] |

Constants: `SPAWN_POSE = (0.0, 0.0, 0.0)`, `BASE_FRAME = "base_footprint"`, `ODOM_FRAME = "odom"`,
`MAP_FRAME = "map"`, `V_LIN = 0.35`, `V_ANG = 1.0`, `INFLATION_MARGIN = 0.25`,
`CURVATURE_LOOKAHEAD_MAX = 0.6`, `CURVATURE_LOOKAHEAD_RATIO = 0.5`.

## `kin2ros_generator.behavior_tree_generator`

`generate_behavior_trees(car_like=False, dead_end_backup=None, reversing=False) -> dict[str, str]`

Returns the two trees, keyed by file name:
`navigate_to_pose_w_replanning_and_recovery.xml` and
`navigate_through_poses_w_replanning_and_recovery.xml`.

| Arguments | Trees |
|---|---|
| `car_like=False` | standard Navigation2 structure without Spin |
| `car_like=True, reversing=True` | event replanning, forward planner first, reversing planner as fallback |
| `car_like=True, reversing=False` | event replanning, forward only, back-up of `dead_end_backup` metres as first recovery |

Constants: `SHORT_BACKUP = 0.3`, `REVERSING_NAMESPACE = "reversing"`,
`FORWARD_CONTROLLER = "FollowPath"`, `REVERSING_CONTROLLER = "FollowPathReversing"`.

## `kin2ros_generator.tf_generator`

`derive_tf_tree(urdf_xml) -> dict`: `{"frames": [...], "edges": [(parent, child, joint_type), ...]}`.

## `kin2ros_generator.launch_generator`

`generate_launch_and_rviz(cfg, with_velocity_smoother=False) -> dict[str, str]`

Keys: `bringup.launch.py`, `simulation.launch.py`, `navigation.launch.py`, `view.rviz`, `nav.rviz`.

Launch arguments of the generated files: `use_sim_time` (default `true`), `use_rviz`, `use_teleop`
(simulation), `map`, `params_file` (navigation).

---

## `kin2ros_generator.validate`

### `validate_package(pkg_dir) -> dict`

```python
{"name": "ackermann_bot",
 "results": {"urdf_well_formed": (True, "..."), ...},
 "passed": 6, "total": 6}
```

Each check can be called on its own and returns `(ok: bool, message: str)`:

| Function | Check |
|---|---|
| `check_urdf_well_formed(urdf_path)` | V1 |
| `check_joint_crossrefs(urdf_path, controllers_yaml_path)` | V2 |
| `check_tf_tree_connected(tf_tree_path)` | V3 |
| `check_wheels_touch_ground(urdf_path)` | V4 |
| `check_artifact_completeness(pkg_dir)` | V5 |
| `check_nav2_consistency(pkg_dir)` | V6 |

---

## Experiment scripts

| Script | Arguments |
|---|---|
| `experiments/measure_generation.py` | `--runs 30`, `--outdir results` |
| `experiments/scaling.py` | `--runs 15`, `--outdir results` |
| `experiments/goal_feasibility.py CONFIG` | `--goals FILE`, `--padding 0.05`, `--forward-only` |
| `experiments/fault_injection.py` | `--outdir results` |
| `experiments/nav_experiment.py` | `--arch {ackermann,differential,heterogeneous,mecanum,omni3,tricycle}` (required), `--goals FILE`, `--repeats 3`, `--timeout 120`, `--startup-timeout 300`, `--collision-range 0.22`, `--out FILE` |
| `experiments/aggregate_results.py CSV...` | `--goals FILE`, `--outdir results` |

Columns of the CSV written by `nav_experiment.py`: `arch`, `repeat`, `goal`, `success`, `status`,
`time_s`, `path_m`, `plan_m`, `path_ratio`, `collisions`, `recoveries`, `xy_err_m`, `yaw_err_rad`,
`min_range_m`.

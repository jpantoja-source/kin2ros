# Controller generator

`kin2ros_generator/controller_generator.py` writes `config/controllers.yaml`, the file that
`controller_manager` loads. It selects a controller from the kinematic model, fills its parameters
from the wheel geometry, and is the single source of the command and odometry topic names that the
launch files, the Navigation2 parameters and the static checks use.

## Selection

```
cfg.controller_family()                      kinematics.py
   kappa = (delta_m, delta_s)
   topology = number and type of driven wheels (castors excluded)
        │
        ├─ (2,0) and exactly 2 fixed wheels            → diff_drive_controller
        ├─ (1,1) and 3 or 4 wheels, 1 or 2 steerable   → ackermann_steering_controller
        ├─ (3,0) and exactly 4 roller wheels           → mecanum_drive_controller
        └─ otherwise                                   → kin2ros_pseudoinverse_controller

resolve_controller_name(cfg)                 controller_generator.py
   ackermann family with 2 steerable wheels            → ackermann_steering_controller
   ackermann family with 1 steerable wheel             → tricycle_steering_controller
```

$\kappa$ alone is not enough. A stock controller has a fixed number of slots: `diff_drive_controller`
expects a left side and a right side. The heterogeneous configuration (two fixed wheels and two
roller wheels) has $\kappa = (2,0)$, the same as a differential drive, but a differential-drive
controller would leave the two roller wheels without command. The topology test catches this and
routes the layout to the kinematic bridge.

| Configuration | $\kappa$ | Driven wheels | Controller written |
|---|---|---|---|
| `differential.yaml` | (2, 0) | 2 fixed (+ 2 castors) | `diff_drive_controller/DiffDriveController` |
| `mecanum.yaml` | (3, 0) | 4 roller | `mecanum_drive_controller/MecanumDriveController` |
| `ackermann.yaml` | (1, 1) | 2 fixed + 2 steerable | `ackermann_steering_controller/AckermannSteeringController` |
| `heterogeneous.yaml` | (2, 0) | 2 fixed + 2 roller | `forward_command_controller/ForwardCommandController` + bridge node |

## Public functions

| Function | Returns |
|---|---|
| `generate_controller_config(cfg) -> str` | the text of `controllers.yaml` |
| `resolve_controller_name(cfg) -> str` | the concrete controller name written in the file |
| `controller_topics(cfg) -> (str, str)` | absolute command topic and odometry topic |

Constants: `BRIDGE_NODE_NAME = "kin2ros_kinematic_bridge"`, `BRIDGE_SCRIPT = "kin2ros_kinematic_bridge.py"`.

The YAML is dumped without anchors or aliases, because the parameter parser of ROS 2
(`rcl_yaml_param_parser`) rejects them (`test_no_yaml_anchors`).

## Common structure of the file

```yaml
controller_manager:
  ros__parameters:
    update_rate: 50
    joint_state_broadcaster: {type: joint_state_broadcaster/JointStateBroadcaster}
    <controller_name>: {type: <plugin>}
<controller_name>:
  ros__parameters: { ... }
```

Joint names follow the URDF: `<wheel>_wheel_joint` for the rolling joint and `<wheel>_steer_joint`
for the steering joint. All controllers publish odometry and the transform `odom → base_footprint`.

## Topics

| Controller | Command (geometry_msgs/TwistStamped) | Odometry |
|---|---|---|
| `diff_drive_controller` | `/diff_drive_controller/cmd_vel` | `/diff_drive_controller/odom` |
| `tricycle_steering_controller` | `/tricycle_steering_controller/reference` | `/tricycle_steering_controller/odometry` |
| `ackermann_steering_controller` | `/ackermann_steering_controller/reference` | `/ackermann_steering_controller/odometry` |
| `mecanum_drive_controller` | `/mecanum_drive_controller/reference` | `/mecanum_drive_controller/odometry` |
| kinematic bridge | `/kin2ros_pseudoinverse_controller/cmd_vel` | `/kin2ros_pseudoinverse_controller/odom` |

These names come from `_CONTROLLER_TOPICS`. It is the only place to edit if a controller version
renames its topics. The names above were confirmed on ROS 2 Jazzy with `ros2_controllers` 4.42.1.

## Differential drive

Builder: `_diff_drive_yaml(cfg)`.

| Parameter | Value |
|---|---|
| `left_wheel_names`, `right_wheel_names` | fixed wheels with $y > 0$ and $y < 0$ |
| `wheel_separation` | mean $\lvert y\rvert$ of the left wheels plus mean $\lvert y\rvert$ of the right wheels |
| `wheel_radius` | mean radius of the driven wheels |
| `left_wheel_radius_multiplier`, `right_wheel_radius_multiplier` | side radius over the mean radius |
| `base_frame_id`, `odom_frame_id`, `enable_odom_tf` | `base_footprint`, `odom`, `true` |
| `use_stamped_vel`, `cmd_vel_timeout` | `true`, 0.5 s |

Rejected with `ValueError`: no driven wheel on one side, a driven wheel on the centerline, different
radii on the same side.

## Ackermann and tricycle

Builder: `_ackermann_yaml(cfg)`.

| Parameter | Value |
|---|---|
| `traction_joints_names` | `[<rear_right>_wheel_joint, <rear_left>_wheel_joint]` |
| `steering_joints_names` | `[<front_right>_steer_joint, <front_left>_steer_joint]` |
| `wheelbase` | `chassis.wheelbase` |
| `traction_track_width`, `steering_track_width` | $\lvert y_{left} - y_{right}\rvert$ of each axle |
| `traction_wheels_radius` | radius of the fixed wheels |
| `position_feedback`, `open_loop` | `false`, `false` |
| `reference_timeout` | 0.5 s |

The order right, left is the one the controller expects. The controller integrates odometry at the
midpoint of the traction axle with $\omega = v\tan\gamma/l$, which is why the generator places
`base_footprint` there (see [Mathematical_model.md](Mathematical_model.md), section 6).

The steering joints of the URDF are limited to $\arctan\bigl(l/(R_{min}-e)\bigr)$, not to the bicycle
angle, so that the inner wheel can reach the radius that the planner uses.

Rejected with `ValueError`: a number of fixed wheels other than two, front wheels that do not share
one `steering_group`, no clear left and right wheel on an axle, different rear radii.

With one steerable wheel on the centerline and two fixed traction wheels (`configs/extra/tricycle.yaml`)
the builder writes a `tricycle_steering_controller`, from the same steering library as the Ackermann
controller: two traction joints (right, left) in velocity, one steering joint in position, and odometry at
the midpoint of the traction axle. The older `tricycle_controller` drives and steers one and the same
wheel, which is a different vehicle. The tricycle receives the whole car-like navigation stack.

Rejected with `ValueError`: a number of fixed wheels other than two, a steerable wheel off the
centerline, traction wheels not one on each side, different traction radii.

Version note: `ackermann_steering_controller` and `steering_controllers_library` must be the same
version (4.42.1 or later on Jazzy). A mismatch fails at load time with an ABI error.

## Mecanum

Builder: `_mecanum_yaml(cfg)`.

| Parameter | Value |
|---|---|
| `front_left_wheel_command_joint_name` and the other three | the wheel in each quadrant of the chassis frame |
| `kinematics.wheels_radius` | common wheel radius |
| `kinematics.sum_of_robot_center_projection_on_X_Y_axis` | $l_x + l_y$, mean $\lvert x\rvert$ plus mean $\lvert y\rvert$ |
| `kinematics.base_frame_offset` | zero |

Rejected with `ValueError`: wheels of different radii.

## Kinematic bridge

Builder: `_custom_yaml(cfg, controller_name)`. Used when no stock controller matches the topology.

No controller is compiled. The wheel speeds are commanded through the stock
`forward_command_controller` on the velocity interface, and a generated Python node,
`scripts/kin2ros_kinematic_bridge.py`, holds the kinematics:

```
<controller>/cmd_vel   (TwistStamped)       ──  W  ──►  <controller>/commands  (Float64MultiArray, rad/s)
/joint_states          (JointState)         ──  E  ──►  <controller>/odom  (Odometry)  +  TF odom → base_footprint
```

$$W = \rho^{-1} J_\varphi P, \qquad E = (J_\varphi P)^{+}\rho,$$

both computed in the navigation frame (`cfg.in_navigation_frame()`), which is the frame in which
Navigation2 commands the twist and reads the odometry. The two matrices are stored in the YAML, row
by row, so the node carries no geometry of its own:

```yaml
kin2ros_kinematic_bridge:
  ros__parameters:
    wheel_joints: [rl_wheel_joint, rr_wheel_joint, fl_wheel_joint, fr_wheel_joint]
    wheel_speed_map: [ ... ]        # W, n x 3, row-major
    twist_estimator: [ ... ]        # E, 3 x n, row-major
    cmd_topic: /kin2ros_pseudoinverse_controller/cmd_vel
    commands_topic: /kin2ros_pseudoinverse_controller/commands
    odom_topic: /kin2ros_pseudoinverse_controller/odom
    base_frame_id: base_footprint
    odom_frame_id: odom
    cmd_timeout: 0.5
```

The class `Kinematics` inside the node (`wheel_speeds`, `twist`, `integrate`) can be imported without
ROS, and the tests use it to check that $E\,W = P$, that a feasible twist is reproduced exactly, and
that dead reckoning closes a loop.

Limits of this path: fixed and roller wheels only. A layout with steerable wheels needs position
interfaces and is rejected with `ValueError`. The node is written in Python and is intended for
simulation rates.

Motion tests for the heterogeneous layout are in [VALIDATE_HETEROGENEOUS.md](VALIDATE_HETEROGENEOUS.md).

## Adding a controller

1. Add the pair $\kappa$ to controller name in `KinematicConfig.controller_family()` and the topology
   condition in `_matches_canonical_topology()`.
2. Write `_<name>_yaml(cfg) -> dict` with the two top-level keys shown above.
3. Call it from `generate_controller_config()`.
4. Add the command and odometry topic suffixes to `_CONTROLLER_TOPICS`.
5. Add the ROS package of the plugin to `_CONTROLLER_PKG_GUESS` in `pipeline.py`, so that it appears
   in `package.xml`.
6. Add a configuration file and a test, and run `python run_all.py out`.

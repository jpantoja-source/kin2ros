# Architecture

Kin2ROS-gen turns one YAML file that describes the wheels of a robot into a ROS 2 package that
builds, simulates and navigates. This document describes how the generator is organized and what it
produces. The formulas are in [Mathematical_model.md](Mathematical_model.md), the order of execution
in [Pipeline.md](Pipeline.md), and the diagrams in [UML.md](UML.md).

## Design principles

1. **One producer per shared quantity.** A frame name, a topic, a joint name, a footprint or a
   steering limit is defined in exactly one module. Every other module imports it. Most navigation
   failures of hand-written stacks come from two files that disagree, not from a wrong equation.
2. **The mathematical core has no ROS dependency.** `kinematics.py` needs NumPy only. Generation,
   the static checks and the unit tests run on a machine without ROS 2.
3. **Decisions follow from the model.** The controller, the planner, the tracking controller, the
   localization model and the behavior tree are selected from $\kappa = (\delta_m, \delta_s)$ and the
   wheel topology, never from the name of the robot.
4. **Deterministic output.** The same configuration gives the same files, byte for byte
   (`test_deterministic`).
5. **The output is checked independently.** `validate.py` reads the generated files from disk and
   does not reuse the generator's internal state.

## Layers

```
            configs/<robot>.yaml
                    |
        +-----------v-----------+
        |  Model layer          |   config_loader.py, kinematics.py
        |  K = (W, Psi, J, rho, Lambda), kappa, P, W, E
        +-----------+-----------+
                    |
        +-----------v-----------+
        |  Generation layer     |   urdf, gazebo, world, controller, bridge,
        |  one module per       |   nav2, behavior_tree, tf, launch
        |  artifact family      |
        +-----------+-----------+
                    |
        +-----------v-----------+
        |  Orchestration        |   pipeline.py, cli.py
        +-----------+-----------+
                    |
          <robot>_description/        (ament_cmake package)
                    |
        +-----------v-----------+
        |  Verification         |   validate.py (six static checks), tests/
        +-----------+-----------+
                    |
        +-----------v-----------+
        |  Experiments          |   experiments/ (generation time, scaling,
        |                       |   closed-loop navigation, aggregation)
        +-----------------------+
```

## Modules

| Module | Responsibility | Owns (single producer of) |
|---|---|---|
| `kinematics.py` | `Wheel`, `KinematicConfig`; Jacobians, $\kappa$, projection, wheel maps, navigation frame, controller family | the model |
| `config_loader.py` | YAML to `KinematicConfig`; domain check; Ackermann linkage | input schema |
| `urdf_generator.py` | links, joints, inertias, `ros2_control` block, LiDAR link | joint and link names, wheel and castor sizes, `MAX_STEER_ANGLE`, `wheelbase()`, `steer_joint_limit()` |
| `gazebo_generator.py` | friction per wheel type, LiDAR sensor | scan topic, scan frame, LiDAR range |
| `world_generator.py` | SDF world and occupancy map from one `WorldSpec` | world geometry, map name |
| `controller_generator.py` | `controllers.yaml` for the selected controller | controller name, command and odometry topics |
| `bridge_generator.py` | source of the kinematic bridge node | bridge node |
| `nav2_generator.py` | `nav2_params.yaml` | footprint, $R_{min}$, velocity limits, tolerances, spawn pose |
| `behavior_tree_generator.py` | the two behavior trees | names of the two tracking controllers, reversing namespace |
| `tf_generator.py` | expected TF tree derived from the URDF | reference for the TF check |
| `launch_generator.py` | three launch files and two RViz configurations | process layout |
| `pipeline.py` | calls the generators and writes the package | package layout |
| `validate.py` | six static checks on a generated package | |
| `cli.py` | command line | |

## Generated package

```
<robot>_description/
├── package.xml
├── CMakeLists.txt
├── urdf/<robot>.urdf.xacro                 robot, ros2_control, Gazebo tags, LiDAR
├── config/
│   ├── controllers.yaml                    controller_manager and controller parameters
│   ├── nav2_params.yaml                    AMCL, costmaps, planner(s), controller, behaviors
│   └── expected_tf_tree.json               frames and edges derived from the URDF
├── launch/
│   ├── bringup.launch.py                   robot_state_publisher and controller spawners
│   ├── simulation.launch.py                Gazebo, bridge, bringup, spawn
│   └── navigation.launch.py                map_server, AMCL, Nav2 servers, RViz
├── rviz/view.rviz, rviz/nav.rviz
├── worlds/kin2ros_world.sdf
├── maps/kin2ros_map.yaml, maps/kin2ros_map.pgm
├── behavior_trees/
│   ├── navigate_to_pose_w_replanning_and_recovery.xml
│   └── navigate_through_poses_w_replanning_and_recovery.xml
└── scripts/
    ├── trajectory_publisher.py             odometry to nav_msgs/Path
    └── kin2ros_kinematic_bridge.py         only for layouts without a stock controller
```

17 files, 18 with the kinematic bridge.

## Selection by κ

| | (2, 0) differential | (3, 0) Mecanum | (1, 1) Ackermann | (2, 0) heterogeneous |
|---|---|---|---|---|
| Controller | `diff_drive_controller` | `mecanum_drive_controller` | `ackermann_steering_controller` | `forward_command_controller` + kinematic bridge |
| Navigation frame | axle midpoint | chassis center | traction-axle midpoint | fixed-axle midpoint |
| Global planner | NavFn | NavFn | Smac Hybrid-A*, Dubins first, Reeds-Shepp as fallback | NavFn |
| Tracking controller | Regulated Pure Pursuit | MPPI (Omni) | Regulated Pure Pursuit, no rotation in place | Regulated Pure Pursuit |
| AMCL motion model | differential | omnidirectional | differential | differential |
| Behavior tree | standard, without Spin | standard, without Spin | event replanning, forward first | standard, without Spin |
| Goal checker | stateful | stateful | position and heading together | stateful |

## Runtime architecture

After `simulation.launch.py` and `navigation.launch.py`:

```
 Gazebo Harmonic ──/scan──────────────► AMCL, costmaps
      ▲   │
      │   └─ joint states ─► joint_state_broadcaster ─► robot_state_publisher ─► /tf
      │
 gz_ros2_control ◄── controller_manager ◄── controller
                                              ▲      │ odometry + TF odom → base_footprint
                                 cmd (TwistStamped)  ▼
                          Nav2: bt_navigator ─ planner_server ─ controller_server ─ behavior_server
```

For a layout without a stock controller, the bridge node sits between Navigation2 and the
`forward_command_controller`: it converts the commanded twist into wheel speeds with $W$ and the
joint states into odometry with $E$.

For a car-like platform that may reverse, there is a second `planner_server` in the namespace
`reversing`, with its own lifecycle manager. It uses the Reeds-Shepp model and is asked only when the
forward planner finds no path. It is a separate process because the Smac Hybrid-A* implementation
keeps its motion model in static storage: two instances with different models in one server both end
up with the model of the first one that plans.

## Frames

```
map ──(AMCL)──► odom ──(controller or bridge)──► base_footprint ──► base_link ──► laser_link
                                                                         ├──► <wheel>_wheel
                                                                         └──► <wheel>_steer_link ──► <wheel>_wheel
```

`base_footprint` is the navigation frame. `base_link` is the chassis center, raised to the chassis
height and shifted by the navigation-frame offset.

## Invariants checked on the output

The check `nav2_consistency` verifies the agreements that a robot needs to navigate and that no single
file reveals:

| | Invariant |
|---|---|
| a | every frame that Navigation2 refers to is a link of the URDF (or `odom`, `map`) |
| b | the frame stamped on the scan is the LiDAR link |
| c | scan topic and range agree between the sensor and the costmaps |
| d | the odometry topic that Navigation2 reads is the one the controller publishes |
| e | the footprint contains every wheel and the inflation radius exceeds its circumscribed radius |
| f | AMCL has an initial pose, so `map → odom` exists |
| g | the map image exists, matches its YAML, and contains free, occupied and unknown cells |
| h | steering platforms: `base_footprint` on the traction axle, joint limits that reach $R_{min}$, no rotation in place, no Spin, no timed replanning, position and heading checked together, reversing complete or absent |
| i | the AMCL motion model and the tracking controller agree with the lateral mobility of the platform, read from the controller file (controller type, or the rank of $E\,W$ for the bridge) |

The check reads the files as a user may have edited them. A missing parameter is reported as a problem,
never raised as an exception, and where a Navigation2 node has a default value the check uses it. It
can therefore be run on a package whose parameters were written or changed by hand.

## Extension points

| To add | Touch |
|---|---|
| a wheel type | `WHEEL_TYPES` and `assemble_jacobians()` in `kinematics.py`; a link template in `urdf_generator.py`; friction in `gazebo_generator.py` |
| a stock controller | `controller_family()` and `_matches_canonical_topology()`; a `_<name>_yaml()` builder and an entry in `_CONTROLLER_TOPICS` in `controller_generator.py` |
| a navigation plugin | `_controller_parameters()` or `_planner_parameters()` in `nav2_generator.py` |
| a world | pass a `WorldSpec` to `generate_package()` |
| a static check | a `check_*` function in `validate.py`, registered in `validate_package()` |

[Developer_Guide.md](Developer_Guide.md) walks through each case.

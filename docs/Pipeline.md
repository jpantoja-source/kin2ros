# Pipeline

`pipeline.generate_package()` is the function that turns a `KinematicConfig` into a package on disk.
This document follows one call from the command line to the last file.

## From the command line to the package

```bash
python -m kin2ros_generator.cli configs/ackermann.yaml -o ~/ros2_ws/src --validate
```

| Step | Function | Result |
|---|---|---|
| 1 | `cli.main()` | parses the arguments and resolves the output directory |
| 2 | `config_loader.load_config()` | `KinematicConfig`, checked and with the Ackermann linkage applied |
| 3 | `pipeline.generate_package()` | package written, `GenerationReport` returned |
| 4 | `validate.validate_package()` (with `--validate`) | six checks; exit status 2 if any fails |

If `-o` is omitted, the CLI looks for a `src/kin2ros_generator` directory above the configuration
file and writes to that `src`; otherwise it writes to `./src`.

## Stage 1: loading

`load_config(path)`:

1. reads the YAML;
2. builds one `Wheel` per entry (angles in degrees are converted to radians; `alpha` is forced to
   zero for every wheel that is not a roller wheel);
3. builds the `KinematicConfig` and calls `validate()`: at least one wheel, unique names, valid
   types, chassis `length` and `width` present;
4. applies `apply_ackermann_linkage()` when a steering group exists.

### Configuration file

```yaml
robot_name: ackermann_bot
chassis: {length: 0.6, width: 0.4, wheelbase: 0.5, track_width: 0.4}
wheels:
  - {name: rear_left,   x: -0.25, y:  0.2, radius: 0.08, type: fixed}
  - {name: rear_right,  x: -0.25, y: -0.2, radius: 0.08, type: fixed}
  - {name: front_left,  x:  0.25, y:  0.2, radius: 0.08, type: steerable,
     beta_deg: 15.0, steer_actuated: true, steering_group: front}
  - {name: front_right, x:  0.25, y: -0.2, radius: 0.08, type: steerable,
     beta_deg: 12.0, steer_actuated: true, steering_group: front}
# optional
navigation_frame: fixed_axle     # or chassis_center; default: automatic
reversing: true                  # car-like only; false removes the reversing planner
```

| Key | Required | Meaning |
|---|---|---|
| `robot_name` | yes | the package is named `<robot_name>_description` |
| `chassis.length`, `chassis.width` | yes | chassis rectangle [m] |
| `chassis.wheelbase`, `chassis.track_width` | steering layouts | [m]; `wheelbase` defaults to the distance between the steering and the traction axle |
| `wheels[].name`, `x`, `y`, `radius`, `type` | yes | position in the chassis frame [m], radius [m], one of `fixed`, `steerable`, `castor`, `roller` |
| `wheels[].beta_deg` | no (0) | orientation of the wheel plane [deg] |
| `wheels[].alpha_deg` | roller wheels (45) | roller offset angle [deg] |
| `wheels[].num_rollers` | no (9) | rollers instantiated per wheel |
| `wheels[].steer_actuated` | no (false) | the steering angle is commanded |
| `wheels[].steering_group` | no | wheels in one group share one steering degree of freedom |
| `navigation_frame` | no | overrides the automatic placement of `base_footprint` |
| `reversing` | no | car-like platforms only |
| `body_color` | no | `[r, g, b]`, components between 0 and 1; appearance only |

## Stage 2: generation

`generate_package(cfg, output_dir, with_velocity_smoother=False, world=None)` creates the directory
tree and then writes the artifacts in this order:

| # | Artifact | Producer | Depends on |
|---|---|---|---|
| 1 | `worlds/kin2ros_world.sdf` | `generate_world_sdf(world)` | `WorldSpec` |
| 2 | `maps/kin2ros_map.yaml`, `.pgm` | `generate_map(world)` | the same `WorldSpec` |
| 3 | `urdf/<robot>.urdf.xacro` | `generate_urdf(cfg)` with `generate_gazebo_snippet(cfg)` inserted before `</robot>` | wheels, chassis, navigation frame |
| 4 | `config/controllers.yaml` | `generate_controller_config(cfg)` | $\kappa$, topology, joint names of the URDF |
| 5 | `config/nav2_params.yaml` | `generate_nav2_params(cfg, with_velocity_smoother)` | $\kappa$, footprint, $R_{min}$, controller topics, scan topic |
| 6 | `behavior_trees/*.xml` | `generate_behavior_trees(car_like, dead_end_backup, reversing)` | $\kappa$, `reversing` |
| 7 | `scripts/trajectory_publisher.py` | constant | |
| 8 | `config/expected_tf_tree.json` | `derive_tf_tree(urdf)` | the URDF of step 3 |
| 9 | `launch/*.launch.py`, `rviz/*.rviz` | `generate_launch_and_rviz(cfg, with_velocity_smoother)` | controller name, topics, reversing |
| 10 | `scripts/kin2ros_kinematic_bridge.py` | `bridge_generator.BRIDGE_SCRIPT` | only when the controller is the kinematic bridge |
| 11 | `package.xml`, `CMakeLists.txt` | templates in `pipeline.py` | controller package, list of scripts |

The world and the map are written first and from the same specification. The TF tree is derived from
the URDF and not from the configuration, so that the check of step V3 compares against what
`robot_state_publisher` will publish.

### Decisions taken on the way

```
kappa = cfg.mobility()
│
├─ controller  = cfg.controller_family()            kappa + topology
│     └─ resolve_controller_name(cfg)               Ackermann or tricycle steering controller for (1,1)
│
├─ omnidirectional = (delta_m == 3)                 MPPI (Omni), AMCL omni model
├─ car_like    = (kappa == (1,1))                   Smac Hybrid-A*, RPP without rotation
│     ├─ plans_reversing(cfg)                       second planner server (Reeds-Shepp)
│     └─ dead_end_backup_distance(cfg)              only when reversing is false
└─ otherwise                                        NavFn, RPP with rotation to heading
```

## Stage 3: static validation

`validate_package(pkg_dir)` reads the files back from disk.

| | Check | What it verifies |
|---|---|---|
| V1 | `urdf_well_formed` | the URDF parses as XML |
| V2 | `joint_crossrefs` | every joint named in `controllers.yaml` exists in the URDF |
| V3 | `tf_tree_connected` | every frame is reachable from `base_footprint` |
| V4 | `wheels_touch_ground` | every wheel touches $z = 0$ and clears the chassis box |
| V5 | `artifact_completeness` | every required file exists; the behavior trees are valid XML without Spin |
| V6 | `nav2_consistency` | frames, topics, ranges, footprint, AMCL pose, map and the steering invariants agree across files |

The return value is `{"name", "results": {check: (ok, message)}, "passed", "total"}`.

## Stage 4: build and run

```bash
cd ~/ros2_ws && colcon build --packages-select ackermann_bot_description && source install/setup.bash
ros2 launch ackermann_bot_description simulation.launch.py      # terminal 1
ros2 launch ackermann_bot_description navigation.launch.py      # terminal 2
```

`navigation.launch.py` is ready when the log shows `Managed nodes are active` twice (localization and
navigation), or three times for a car-like platform with the reversing planner.

## Stage 5: experiments

| Script | Needs ROS | Output |
|---|---|---|
| `experiments/measure_generation.py --runs 30` | no | generation time, file count, frames, validation; `results/gen_rows.tex` |
| `experiments/scaling.py --runs 15` | no | generation time against the wheel count; `results/scaling_rows.tex` |
| `experiments/goal_feasibility.py <config>` | no | geometric feasibility of each goal for a car-like platform |
| `experiments/fault_injection.py` | no | 18 faults injected into correct packages; `results/fault_rows.tex`; exit status 1 if one is missed |
| `experiments/nav_experiment.py --arch <a> --repeats 5 --out results/<a>.csv` | yes | one CSV row per goal attempt |
| `experiments/aggregate_results.py results/*.csv --outdir results` | no | `nav_rows.tex`, `goal_rows.tex`, text summary |

## Levels of evidence

| Level | Meaning | How it is obtained |
|---|---|---|
| L1 | the package is generated and passes V1 to V6 | `--validate`, `python run_all.py out` |
| L2 | the generated kinematics are numerically consistent (round trip $E\,W = P$, dead reckoning) | `tests/test_generation.py`, class `TestHeterogeneousBridge` |
| L3 | the robot navigates in closed loop in Gazebo with Navigation2 | `nav_experiment.py` |

## Report

`generate_package()` returns a `GenerationReport`:

| Field | Content |
|---|---|
| `name` | robot name |
| `kappa` | $(\delta_m, \delta_s)$ |
| `controller_family` | concrete controller name |
| `planner_class` | `omnidirectional`, `car_like` or `nonholonomic` |
| `elapsed_seconds` | generation time, including file output |
| `files_written` | relative paths of the files written |

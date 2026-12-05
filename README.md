# Kin2ROS generator

Generates a complete, buildable ROS 2 **Jazzy** + **Gazebo Harmonic** + **Nav2** package
(`<robot>_description`) from a wheel-level kinematic description (YAML).
The controller family, Nav2 planner/controller, behavior trees, TF tree, URDF,
`ros2_control` interfaces, world and occupancy map are all derived from the
mobility/steerability degrees κ = (δm, δs) of the wheel configuration.

| Config | κ | Controller | Nav2 planner / controller |
|---|---|---|---|
| `configs/differential.yaml` | (2,0) | `diff_drive_controller` | NavFn + RPP (rotate-to-heading) |
| `configs/mecanum.yaml` | (3,0) | `mecanum_drive_controller` | NavFn + MPPI (Omni) |
| `configs/ackermann.yaml` | (1,1) | `ackermann_steering_controller` | Smac Hybrid-A* (Dubins first, Reeds-Shepp as fallback) + RPP without rotation in place, event-replanning BT |
| `configs/heterogeneous.yaml` | (2,0) | `forward_command_controller` + generated kinematic bridge | NavFn + RPP |
| `configs/extra/omni3.yaml` | (3,0) | `forward_command_controller` + generated kinematic bridge | NavFn + MPPI (Omni) |
| `configs/extra/tricycle.yaml` | (1,1) | `tricycle_steering_controller` | Smac Hybrid-A* + RPP, car-like stack |

## Install

```bash
git clone https://github.com/jpantoja-source/kin2ros.git
cd kin2ros
```

**With ROS 2 Jazzy installed, nothing else is needed.** The generator uses only numpy and PyYAML, which
ROS 2 already installs (`python3-numpy`, `python3-yaml`). Run it from the repository root:

```bash
python3 -m kin2ros_generator.cli configs/differential.yaml -o ~/ros2_ws/src --validate
```

**Without ROS 2, or to get the `kin2ros` command**, install it in a virtual environment:

```bash
python3 -m venv .venv && source .venv/bin/activate   # Ubuntu 24.04: sudo apt install python3.12-venv
pip install -e .                         # numpy, PyYAML; installs the `kin2ros` command
```

The generator needs Python 3.10 or later, numpy 1.24 or later, and PyYAML; it was tested with numpy 1.26
(Ubuntu 24.04) and 2.5. Ubuntu 24.04 does not allow `pip install` into the system Python, hence the virtual
environment, which also keeps the packages that pip installs away from the Python of ROS 2. Leave it
(`deactivate`) before `colcon build`, which must use the system Python of ROS 2.

Runtime (to simulate/navigate): ROS 2 Jazzy, Gazebo Harmonic, `ros_gz`, `gz_ros2_control`,
`ros2_controllers`, `nav2_bringup`, `xacro`, `rviz2`, `xterm` (teleop).
For Ackermann use `ros-jazzy-ackermann-steering-controller`, and for the tricycle
`ros-jazzy-tricycle-steering-controller`, together with `ros-jazzy-steering-controllers-library`,
all ≥ 4.42.1 and from the same release. If the controller packages and the library come from
different releases, the controller fails to load with
`undefined symbol: ...SteeringControllersLibrary...`; update them together with
`sudo apt update && sudo apt install --only-upgrade ros-jazzy-steering-controllers-library
ros-jazzy-ackermann-steering-controller ros-jazzy-tricycle-steering-controller`.

## Generate

```bash
# from the repository root; -o is your colcon workspace src/
# (`kin2ros <config>` does the same after `pip install -e .`)
python3 -m kin2ros_generator.cli configs/differential.yaml -o ~/ros2_ws/src --validate
python3 -m kin2ros_generator.cli configs/ackermann.yaml    -o ~/ros2_ws/src --validate
python3 -m kin2ros_generator.cli configs/mecanum.yaml      -o ~/ros2_ws/src --validate
python3 -m kin2ros_generator.cli configs/heterogeneous.yaml -o ~/ros2_ws/src --validate
python3 -m kin2ros_generator.cli configs/extra/omni3.yaml    -o ~/ros2_ws/src --validate
python3 -m kin2ros_generator.cli configs/extra/tricycle.yaml -o ~/ros2_ws/src --validate
# optional: --velocity-smoother
```

`--validate` runs six static checks (URDF, joint cross-references, TF tree, wheel ground contact,
artifact completeness incl. Spin-free BTs, and cross-artifact consistency, which also compares the
controller geometry with the URDF and recovers the wheel kinematics from it) and exits with status 2 on failure.
A configuration that the generator cannot realize (for example a swerve layout) is rejected with the reason,
and nothing is written. The check report is printed to standard error; to keep only the summary line,
append `2>&1 | grep 'checks passed'`.
Edit `maintainer` in the generated `package.xml` before publishing a package.

## Build and run (two terminals)

```bash
cd ~/ros2_ws && colcon build --symlink-install --packages-select <name>_description
source install/setup.bash

# Terminal 1 — Gazebo + controllers (+ RViz for manual driving)
ros2 launch <name>_description simulation.launch.py use_rviz:=false
# Terminal 2 — Nav2 (map_server, AMCL, planner, controller, BT) + RViz
ros2 launch <name>_description navigation.launch.py
```

`<name>` is `diff_bot`, `mecanum_bot`, `ackermann_bot`, `hetero_bot`, `omni3_bot` or `tricycle_bot`
(see `robot_name` in each YAML).
In RViz: *2D Pose Estimate* is preset (AMCL initial pose), then give a *Nav2 Goal*.

### Manual drive (TwistStamped, use sim time)

| Architecture | Topic |
|---|---|
| differential | `/diff_drive_controller/cmd_vel` |
| ackermann | `/ackermann_steering_controller/reference` |
| mecanum | `/mecanum_drive_controller/reference` |
| heterogeneous | `/kin2ros_pseudoinverse_controller/cmd_vel` |

```bash
ros2 topic pub -r 10 --use-sim-time <topic> geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: 0.2}}}"
```

## Heterogeneous layouts

No ros2_controllers plugin matches a layout such as 2 fixed + 2 roller wheels. Kin2ROS therefore
emits the stock `forward_command_controller` (wheel velocities) plus a generated node
`kin2ros_kinematic_bridge.py` that applies φ̇ = ρ⁻¹ J_φ P ξ to Nav2 commands and
ξ̂ = (J_φ P)⁺ ρ φ̇ to `/joint_states` to publish odometry and the `odom → base_footprint` TF
(the estimate is always a feasible twist).
The matrices are stored in `config/controllers.yaml`; nothing is compiled.
Infeasible command components are projected out by P.

### Navigation frame

`base_footprint` is the frame in which Nav2 commands the twist and reads the odometry. The generator places
it at the midpoint of the axle of the fixed wheels when the layout has one (rear axle of `ackermann.yaml` and
`heterogeneous.yaml`: 0.25 m behind the chassis center; wheel axle of `differential.yaml`), and at the chassis
center otherwise (`mecanum.yaml`). Every point of that axle has zero lateral velocity, so feasible twists are
`(v, 0, ω)` in that frame.

This is not a convention. `diff_drive_controller`, `ackermann_steering_controller` and `tricycle_steering_controller`
integrate their odometry at that point (the steering controllers take v from the traction wheels and set
ω = v tan φ / l with no lateral term), and the Dubins curves of Smac Hybrid-A* and the pursuit arcs of the
tracking controller describe the path of that point. With the frame at a distance d from the axle, the
published odometry is wrong by d per radian turned and the body heading stays atan(d / R) away from the path
tangent on an arc of radius R (0.34 rad for d = 0.25 m at R = 0.714 m, more than the goal tolerance).

The optional top-level key `navigation_frame: chassis_center | fixed_axle` overrides the rule. A steering
platform with `chassis_center` does not pass `--validate`.

## Car-like platforms

Six things are derived for a platform of mobility (1,1), and `--validate` checks each of them (item (h) of
the Nav2 consistency check).

| What | Value for `ackermann.yaml` | Why |
|---|---|---|
| Steering joint limit | 0.7716 rad (44.2°) | `MAX_STEER_ANGLE` = 35° is the limit of the equivalent bicycle, hence R_min = l / tan δ_max = 0.714 m. The controller steers the inner wheel to atan(l / (R − e)), e = half the steering track, so each joint needs atan(l / (R_min − e)). With 35° on the joints the inner wheel stops first and the vehicle cannot turn tighter than 0.914 m, while the planner keeps asking for 0.714 m. |
| Footprint | 0.2825 m half-width at the front wheels | A steered wheel is bounded by the circle its corners sweep about the kingpin. |
| Tracking controller | fixed curvature lookahead R_min / 2 = 0.36 m, interpolated after the goal | The vehicle cannot fix its heading on the goal, so the steering carrot is projected past the last pose along the final direction of the path. The heading error on arrival grows with lookahead / R_min; with 0.6 m it sat on the 0.25 rad tolerance. |
| Goal checker | position and heading required together (`stateful: false`) | A stateful checker stops checking the position once it has been within tolerance, which protects a final rotation in place. A car does not rotate in place: for a goal at its own position with another heading the position is latched at once and the goal is reported as reached in the middle of the U-turn (1.6 m away in the closed-loop runs). |
| Planners and trackers | forward first: Dubins + `FollowPath`; Reeds-Shepp + `FollowPathReversing` when no forward path exists | See "Reversing" below. `reversing: false` in the configuration file removes the reversing pair. |
| Behavior tree | replans on events, plans forward first | See below. |

**Replanning on events.** The path is recomputed when the goal changes, when `IsPathValid` reports the current
path blocked, and after every recovery. A timer is not used: a forward-only planner asked again a few
centimetres before the goal, with any lateral error left, can only answer with a full loop, and inside the goal
cell Smac returns a single pose that the controller rejects. The structure is that of the Nav2 tree
`navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml`, without `Spin`.

**Reversing (forward first).** The vehicle drives forward whenever a forward path exists and reverses only when
none does: with its nose at a wall, or towards a goal that can only be entered backwards (reverse parking).

* `planner_server` plans forward paths (Smac Hybrid-A*, Dubins) and `FollowPath` tracks them with
  `allow_reversing: false`.
* `/reversing/planner_server` is a second planner server (Smac Hybrid-A*, Reeds-Shepp) with its own lifecycle
  manager. The behavior tree asks it only when the forward planner fails, and then selects
  `FollowPathReversing` (`allow_reversing: true`, closest-point search bounded to one R_min).
* While a reversing path is followed, the tree asks the forward planner again on every cycle and goes back to
  the forward path as soon as one exists. Leaving a dead end is therefore a short reverse segment followed by
  a forward path.

Why not a single Reeds-Shepp planner: it returns the shortest curve, which reverses whenever that is shorter
(4 m in reverse to a goal behind the vehicle, 0.3 to 0.7 m in reverse into many goals). The pure-pursuit tracker
needs every inversion point to be reached closely, and with `allow_reversing: true` a vehicle that passes the
last pose with the heading out of tolerance is driven back and forth over it until the progress checker gives
up (10 s), instead of creeping forward until the heading converges. In the closed-loop runs (10 goals, 5 runs
each; `results/ackermann_reverse.csv` and `results/ackermann.csv`) that configuration reached 46 of 50 goals
with 87 recoveries; forward-first reached 50 of 50 with 4.

Why two planner servers: `SmacPlannerHybrid` keeps its motion table in static storage, so two instances with
different motion models in one `planner_server` end up planning with the model of the one that planned last.
`--validate` rejects a planner server with two motion models.

`bt_navigator` waits up to 120 s for the second planner server when it loads the tree
(`wait_for_service_timeout`), because that server also precomputes its heuristic table at start-up. While the
vehicle is on a reversing path the forward planner logs `failed to plan ... no valid path found` once per
cycle; that is the probe for a forward path, not an error.

**Recoveries.** They start with a back-up of 0.30 m followed by a new plan, then clearing the costmaps, then
waiting. A car that stands in the goal cell with the heading out of tolerance gets a single-pose plan there;
after moving away it gets a path again.

**Forward-only vehicles.** With the top-level key `reversing: false` there is no second planner server and no
reversing tracker. A forward plan cannot leave a dead end: during a U-turn at R_min the outer front corner
sweeps a circle of radius hypot(R_min + half-width, front) = 1.15 m about the turning center, and a vehicle
stopped with its nose at a wall has only `front` = 0.58 m. The back-up of the recoveries is then the difference
(0.57 m) instead of 0.30 m.

## Experiments (closed-loop navigation, article tables)

With the simulation (terminal 1) and Nav2 (terminal 2) running, in a third terminal:

```bash
source ~/ros2_ws/install/setup.bash
python3 experiments/nav_experiment.py --arch differential   --repeats 5 --out results/differential.csv
python3 experiments/nav_experiment.py --arch mecanum        --repeats 5 --out results/mecanum.csv
python3 experiments/nav_experiment.py --arch ackermann      --repeats 5 --out results/ackermann.csv
python3 experiments/nav_experiment.py --arch heterogeneous  --repeats 5 --out results/heterogeneous.csv
python3 experiments/aggregate_results.py results/*.csv --outdir results     # LaTeX rows + summary
python3 experiments/measure_generation.py --runs 30 --outdir results        # generation-time rows
python3 experiments/scaling.py --outdir results                               # generation time against wheel count (Table "scaling")
python3 experiments/fault_injection.py --outdir results                      # 18 faults, all must be detected (no ROS needed)
python3 experiments/mutation_testing.py --random 50 --outdir results          # false alarms, systematic and kinematic mutations
python3 experiments/parameter_dependency.py --outdir results                  # which parameters depend on the configuration
python3 experiments/make_tables.py --results results --outdir results         # LaTeX rows of the three tables above
```

`nav_experiment.py` also measures contact against the ground truth of the simulator: it bridges the
pose of the robot model from Gazebo (`/world/<world>/dynamic_pose/info`), places the footprint polygon of
the generated Navigation2 parameters at that pose, and computes its distance to every box of the generated
world. The CSV gets the columns `contacts`, `min_clearance_m`, `gt_path_m`, `gt_xy_err_m` and
`gt_yaw_err_rad`. With such files, `aggregate_results.py --gt results/gt_*.csv` writes the rows of the
ground-truth table.

`experiments/v6_third_party.py <checkout>` applies the cross-artifact checks to public robot
configurations (TurtleBot 3 and 4, the Navigation2 tutorial robot, linorobot2); the repositories and the
expansion of their xacro files are described in `docs/Developer_Guide.md`.

Each architecture is run with its own package (relaunch terminals 1 and 2 between architectures).
`goals.yaml` holds the 10 goals (>= 1 m clearance, checked against the generated world). Metrics per run:
success, time to goal (simulated time), travelled path (odometry), first global plan, LiDAR proximity events
(`--collision-range`, default 0.22 m, a proxy), contacts of the footprint with the ground truth, recoveries,
and final pose error.
Copy `results/nav_rows.tex`, `goal_rows.tex`, `gen_rows.tex` next to the article source; it loads them automatically.

`python3 experiments/goal_feasibility.py configs/ackermann.yaml` checks without ROS 2 that every leg of the
experiment has a path for the car-like footprint and R_min when reversing is allowed. With `--forward-only` it
checks forward (Dubins) paths and lists the legs that have none, which are the ones the reversing planner
takes.

Step-by-step check of the Ackermann package: [`docs/VALIDATE_ACKERMANN.md`](docs/VALIDATE_ACKERMANN.md).

Step-by-step check of the heterogeneous layout: [`docs/VALIDATE_HETEROGENEOUS.md`](docs/VALIDATE_HETEROGENEOUS.md).

## Appearance

The robots are drawn with primitives only (no mesh files): a dark base plate that works as a bumper,
a body shell in a color that identifies the platform, a raised deck, pale front lights and red rear
lights that show the heading, tires with a rim and hub cap, a fork on each steerable wheel, wheel
mounts, and a LiDAR on a pedestal.

| Controller | Body color |
|---|---|
| `diff_drive_controller` | blue |
| `mecanum_drive_controller` | orange |
| `ackermann_steering_controller` | red |
| kinematic bridge | green |

`body_color: [r, g, b]` in the configuration file (components between 0 and 1) overrides the color.

Fixed and steerable wheels carry a yellow radial stripe, so that RViz and Gazebo show whether and in
which direction each wheel turns. Roller wheels show their rotation through the rollers.

All of this is visual. Collisions, inertias, joints, frames and the Navigation2 footprint do not depend
on it, the chassis visuals stay inside the chassis collision box, and nothing reaches the scan plane
of the LiDAR.

## Classes that are rejected

The generation map is partial: for the configurations below the generator writes nothing and reports the
reason (`KinematicConfig.rejection_reason()`).

- delta_m = 0 at the stored steering angles (no admissible motion);
- kappa outside the five classes of Campion et al.;
- kappa = (2,1) or (1,2), which include swerve drives: they need a controller that steers several wheels
  in position and keeps their axes on a common center of rotation, and `ros2_controllers` has none;
- a car-like platform with a steering kingpin at or beyond R_min from the axle midpoint;
- topologies for which no controller of the dispatch table exists;
- a footprint whose circumscribed radius does not fit in the spawn area of the world.

kappa follows Campion et al.: `delta_s = rank C1s`, `delta_m = 3 - rank [C1f; C1s]`, with one lateral row
per steering group and a nondimensional rank (relative tolerance 1e-6). It does not depend on the unit of
length or on the residual of a steering linkage. The omnidirectional plugins are selected by delta_m = 3.

## Tests

```bash
python3 -m unittest discover -s tests -v   # generation + validation of all 6 configs, kinematics, bridge numerics, BTs
python3 run_all.py out                     # table: κ, controller, planner, files, time, validation
```

With pytest (`pip install pytest`) in a terminal where ROS 2 is sourced, run
`env -u PYTHONPATH python3 -m pytest -q tests`: otherwise pytest loads the `launch_testing` plugin of ROS 2,
which fails inside the virtual environment (`No module named 'lark'`). The tests do not need ROS 2.

## Validation levels

| Level | What | Status |
|---|---|---|
| L1 | Static: generation + six checks; mutation testing; public configurations | all 6 layouts |
| L2 | Numerical kinematic consistency (round trip, dead reckoning) | all layouts without steering |
| L3 | Gazebo + Nav2 closed-loop navigation | 4 architectures, 50 runs each; 6 layouts, 20 runs each with ground-truth contact (`results/`) |

## Results

Closed-loop navigation of the generated packages, used as generated: 10 goals, 5 runs per goal,
ROS 2 Jazzy, Gazebo Harmonic. The CSV files are in `results/`.

| Architecture | Success | Time to goal (s) | Path / plan | Proximity events | Recoveries |
|---|---|---|---|---|---|
| Differential | 50/50 | 13.8 ± 4.7 | 0.96 ± 0.06 | 0 | 0 |
| Mecanum | 50/50 | 10.6 ± 3.4 | 0.97 ± 0.03 | 0 | 0 |
| Ackermann | 50/50 | 17.5 ± 5.2 | 0.98 ± 0.09 | 0 | 4 |
| Heterogeneous | 50/50 | 13.6 ± 5.2 | 0.92 ± 0.02 | 0 | 0 |

## Documentation

| Document | Content |
|---|---|
| [docs/Architecture.md](docs/Architecture.md) | layers, modules, generated package, runtime layout |
| [docs/Mathematical_model.md](docs/Mathematical_model.md) | the kinematic model and the quantities derived from it |
| [docs/Pipeline.md](docs/Pipeline.md) | configuration file, order of generation, validation, experiments |
| [docs/controller_Generator.md](docs/controller_Generator.md) | controller selection, parameters, topics, kinematic bridge |
| [docs/API.md](docs/API.md) | Python API and command line |
| [docs/UML.md](docs/UML.md) | diagrams |
| [docs/Developer_Guide.md](docs/Developer_Guide.md) | setup, rules, how to extend, debugging |

## Citation

If you use this software, please cite it with the metadata in [`CITATION.cff`](CITATION.cff)
(the "Cite this repository" button on GitHub). The entry will point to the article once it is
published.

## Contributing

See [`CONTRIBUTING.md`](CONTRIBUTING.md) and [`CHANGELOG.md`](CHANGELOG.md).

## License

Apache-2.0 (see `LICENSE`).

# Changelog

All notable changes to this project are documented in this file.
The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the project uses
[Semantic Versioning](https://semver.org/).

## [0.1.0] - Unreleased

First public version, corresponding to the article submission.

### Generator

- Kinematic core without ROS dependency: constraint Jacobians, mobility and steerability degrees,
  feasible projection, wheel command map and twist estimator.
- Controller selection from the mobility degrees and the wheel topology: `diff_drive_controller`,
  `mecanum_drive_controller`, `ackermann_steering_controller`, `tricycle_controller`, and a generated
  kinematic bridge over `forward_command_controller` for layouts without a stock controller.
- Complete `ament_cmake` package: URDF with `ros2_control` and LiDAR, Gazebo Harmonic world and a
  matching occupancy map, Navigation2 parameters, behavior trees, launch files and RViz
  configurations.
- Navigation frame at the midpoint of the fixed (or traction) axle, selected automatically.
- Car-like platforms: steering joint limits that reach the planner radius, footprint that bounds the
  steered wheels, Smac Hybrid-A* with forward-first planning and a second Reeds-Shepp planner server
  as fallback, pursuit controller without rotation in place, event-driven replanning, goal checker
  that requires position and heading together.
- Six static checks on the generated package (`--validate`).
- Appearance built from primitives, visual only: base plate, body shell colored by controller family
  (`body_color` overrides it), deck, front and rear lights, rims, steering forks, wheel mounts and
  LiDAR pedestal.
- Spin marker on fixed and steerable wheels: a stripe that shows the rotation of the wheel in RViz
  and Gazebo.

- Tricycle platforms (two fixed traction wheels, one steerable wheel) use
  `tricycle_steering_controller` and the car-like navigation stack.
- Configurations in which a feasible motion changes no wheel speed are rejected when loaded.
- Static checks: a ninth group of invariants (motion models agree with the lateral mobility of the
  platform); check V2 reads joint names from the keys that name joints; check V6 reports missing
  parameters instead of raising, and uses the Jazzy defaults, so it can be run on hand-written files.
- Spawners wait up to 30 s for the controller switch, which is counted in simulated time.

### Fixed

- Roller axis: the axis makes the angle `alpha` with the wheel plane, as the kinematic model defines
  it. Omni wheels (`alpha = 0`) had rollers along the axle. Mecanum wheels were not affected.

### Evaluation

- Scripts for generation time, scaling with the wheel count, offline goal feasibility, closed-loop
  navigation and aggregation of results.
- `experiments/fault_injection.py`: 18 faults injected into correct packages of the four case
  studies; all must be detected.
- `configs/extra/omni3.yaml` and `configs/extra/tricycle.yaml`: two further layouts.
- Results of 50 closed-loop runs per architecture (differential, Mecanum, Ackermann, heterogeneous)
  on ROS 2 Jazzy and Gazebo Harmonic, in `results/`.

## [0.2.0] - Revision of the article

### Changed

- Mobility and steerability follow Campion et al.: `delta_s = rank C1s` and
  `delta_m = 3 - rank [C1f; C1s]`, with one lateral row per steering group, so that kappa does not
  depend on the residual of an Ackermann linkage.
- Ranks are computed on the nondimensional matrix `M diag(1, 1, 1/ell)` with a relative tolerance
  `RANK_RTOL = 1e-6`; kappa does not depend on the unit of length.
- The omnidirectional navigation plugins (MPPI Omni, AMCL omni model) are selected by
  `delta_m = 3`, not by `delta_m + delta_s = 3`. `planner_class()` returns `omnidirectional`,
  `car_like` or `nonholonomic`.
- Odometry of the kinematic bridge: constrained estimator `E = (J_phi P)^+ rho`, always feasible;
  `E W = P` iff no feasible motion leaves all wheel speeds unchanged. Only the heterogeneous package
  changes; the other generated packages are byte-identical to version 0.1.
- Check V6 covers the invariants I1 to I11: every frame parameter, every costmap (including the
  reversing planner), AMCL scan topic, spawn pose, behavior-server and bridge topics, command
  interfaces, behavior-tree references, controller geometry against the URDF, and the wheel kinematics
  (roller angles included) recovered from the URDF. Every check reports instead of raising.

### Fixed

- The URDF chose the steering interfaces by a rule of its own; a tricycle without a steering group got
  a velocity interface on its steering joint. It now reads the controller selection.
- Error messages of the controller generator in English.

### Added

- `experiments/reproduce_third_party.sh`: clones the public robot repositories at the commits used in
  the article, expands their xacro files, and reruns the checks of public configurations.

- `rejection_reason()`: explicit rejection set of the generation map (`delta_m = 0`, classes outside
  the five of Campion et al., classes (2,1) and (1,2)). Nothing is written for a rejected
  configuration.
- Roller wheels must have `|alpha| < 90 deg`.
- `experiments/nav_experiment.py` measures contacts and clearance between the footprint and the
  obstacles from the Gazebo ground-truth pose; `aggregate_results.py` reports them.
- `experiments/mutation_testing.py` and `experiments/v6_third_party.py`.

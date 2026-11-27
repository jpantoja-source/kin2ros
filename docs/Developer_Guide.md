# Developer guide

How to set up the repository, run the checks, and change the generator without breaking the
agreement between the generated files.

## Setup

```bash
git clone <repository-url> kin2ros
cd kin2ros
python3 -m venv .venv && source .venv/bin/activate
pip install -e ".[dev]"
```

The generator needs Python 3.10 or later, NumPy and PyYAML. ROS 2 is needed only to build and run a
generated package:

| Component | Version used in the evaluation |
|---|---|
| Ubuntu | 24.04 |
| ROS 2 | Jazzy Jalisco |
| Gazebo | Harmonic (Gazebo Sim 8) |
| `ros2_controllers` | 4.42.1 |
| Navigation2 | Jazzy binaries |

Runtime packages: `ros_gz`, `gz_ros2_control`, `ros2_controllers`, `nav2_bringup`, `xacro`, `rviz2`,
`xterm` (teleoperation window).

## Repository layout

```
kin2ros_generator/     the generator (Python package)
configs/               the four wheel-configuration files of the case studies
tests/                 unit tests (no ROS needed)
experiments/           measurement and navigation scripts, goal files
results/               CSV files of the closed-loop runs
docs/                  documentation
run_all.py             generates and validates every configuration
```

## Daily commands

```bash
python -m unittest discover -s tests -v      # or: python -m pytest -q tests
python run_all.py out                        # generate, time and validate the four configurations
python -m kin2ros_generator.cli configs/mecanum.yaml -o out --validate
```

`run_all.py` prints one line per configuration: $\kappa$, controller, planner class, number of files,
generation time and the number of static checks passed. Every line must end in `val=6/6`.

## Rules of the code base

1. **One producer per shared quantity.** Before typing a frame name, a topic, a joint name or a
   dimension, look for the module that owns it and import it (table in
   [Architecture.md](Architecture.md)). If two modules need a new quantity, define it in the one that
   creates the artifact where it first appears.
2. **No ROS imports in the generator.** The generated files may import ROS; the generator may not.
3. **Decide from the model.** Branch on `cfg.mobility()`, `cfg.controller_family()` or the wheel
   types, never on `cfg.name`.
4. **Deterministic output.** No timestamps, no random values, no iteration over unordered sets when
   writing a file.
5. **Fail at generation time.** A configuration that cannot work raises `ValueError` with the robot
   name and the reason. Do not write a package that will fail at launch.
6. **Every rule that the output must satisfy gets a check.** If a change introduces an agreement
   between two files, add it to `check_nav2_consistency()` and add a test.
7. **Other platforms stay identical.** A change made for one mobility class must leave the output of
   the other configurations byte-identical, unless the change is meant for them. Compare before and
   after:

   ```bash
   python run_all.py /tmp/before        # on the main branch
   python run_all.py /tmp/after         # on your branch
   diff -r /tmp/before /tmp/after
   ```

## How to add a wheel type

1. `kinematics.py`: add the label to `WHEEL_TYPES`; decide in `assemble_jacobians()` whether the type
   contributes a rolling row, a lateral row, or none.
2. `urdf_generator.py`: add the link and joint template and the `ros2_control` interfaces
   (velocity for a rolling joint, position for a steering joint).
3. `gazebo_generator.py`: add the friction tags.
4. `nav2_generator._wheel_extent()`: give the extent of the wheel body for the footprint.
5. `validate.check_wheels_touch_ground()`: make sure the contact point is found.
6. Add a configuration that uses the type and a test.

## How to add a controller

See the last section of [controller_Generator.md](controller_Generator.md).

## How to change the navigation stack

All Navigation2 parameters are in `nav2_generator.py`:

| Function | Section of `nav2_params.yaml` |
|---|---|
| `_amcl_parameters` | `amcl` |
| `_costmap_parameters` | `local_costmap`, `global_costmap` |
| `_controller_parameters` | `controller_server` (progress checker, goal checker, tracking controllers) |
| `_planner_parameters` | `planner_server`, and `reversing/planner_server` for car-like platforms |
| `_behavior_parameters` | `behavior_server` |
| `_smoother_parameters`, `_velocity_smoother_parameters` | `smoother_server`, `velocity_smoother` |

Check parameter names against the Navigation2 documentation of the target distribution. Several
defects found during development were Humble names used on Jazzy, which Navigation2 ignores without
a warning.

The behavior trees are in `behavior_tree_generator.py`. Node names and ports must exist in the target
Navigation2 release; an unknown node aborts `bt_navigator` at start.

## How to use another world

```python
from kin2ros_generator.config_loader import load_config
from kin2ros_generator.pipeline import generate_package
from kin2ros_generator.world_generator import WorldSpec

world = WorldSpec(room_x=12.0, room_y=6.0,
                  obstacles=[(3.0, 1.0, 0.5, 0.5), (-3.0, -1.0, 1.0, 0.4)])
generate_package(load_config("configs/differential.yaml"), "out", world=world)
```

The SDF world and the occupancy map come from the same `WorldSpec`. The goals of
`experiments/goals.yaml` are written for the default room.

## Testing in simulation

```bash
python -m kin2ros_generator.cli configs/<robot>.yaml -o ~/ros2_ws/src --validate
cd ~/ros2_ws && colcon build --packages-select <robot>_description && source install/setup.bash

ros2 launch <robot>_description simulation.launch.py       # terminal 1
ros2 launch <robot>_description navigation.launch.py       # terminal 2
python3 experiments/nav_experiment.py --arch <arch> --repeats 5 --out results/<arch>.csv   # terminal 3
```

Keep the complete log of terminal 2 when you investigate a failure:

```bash
ros2 launch <robot>_description navigation.launch.py 2>&1 | tee ~/nav_<robot>.log
```

Let the experiment finish before stopping the other terminals. A `Ctrl-C` in the navigation terminal
during a goal is recorded as an aborted goal.

Step-by-step checks for the two platforms that needed them:
[VALIDATE_ACKERMANN.md](VALIDATE_ACKERMANN.md), [VALIDATE_HETEROGENEOUS.md](VALIDATE_HETEROGENEOUS.md).

## Debugging checklist

| Symptom | Look at |
|---|---|
| Costmaps wait for the `map` frame | AMCL initial pose (`set_initial_pose`), `map → odom` in `ros2 run tf2_tools view_frames` |
| The robot does not move | command topic of the controller (`controller_topics()`), message type `TwistStamped`, `use_sim_time` |
| The scan does not match the walls in RViz | scan frame, odometry frame, navigation frame |
| `Start occupied` | footprint against the inflation radius, spawn pose |
| A car-like robot stops with `collision ahead` | path passing within centimetres of an obstacle; normal next to tight goals |
| `bt_navigator` fails at start | behavior tree node or port not present in the installed Navigation2 |
| A controller fails to load with an ABI error (`undefined symbol`) | versions of `ackermann_steering_controller` or `tricycle_steering_controller` and `steering_controllers_library`: they must come from the same release |
| The second `planner_server` does not activate | start order under load; launch again |

## Reproducing the tables of the article

```bash
python experiments/measure_generation.py --runs 30     # generation time, files, frames, checks
python experiments/scaling.py --runs 15                # generation time against wheel count
python experiments/fault_injection.py                  # 18 injected faults, all must be detected
python experiments/aggregate_results.py results/differential.csv results/mecanum.csv \
       results/ackermann.csv results/heterogeneous.csv --outdir results
```

`results/ackermann_reverse.csv` holds the runs of the alternative reversing policy (a single
Reeds-Shepp planner). It is compared with `results/ackermann.csv` in the article and is not an input
of the main results table.

## Style

* Python: PEP 8, lines up to about 100 characters, type hints on public functions.
* Comments say why a value is what it is, with the source (a formula, a Navigation2 parameter page, a
  file of `ros2_controllers`). They do not repeat the code.
* Commit messages: imperative mood, one subject line, a body that says what changed and why.

## Release checklist

1. `python -m unittest discover -s tests` passes.
2. `python run_all.py out` shows `val=6/6` for every configuration.
3. The four packages build with `colcon build` and launch.
4. `CHANGELOG.md` and the version in `pyproject.toml` and `CITATION.cff` are updated.
5. Tag the commit (`git tag v0.2.0`) and create the GitHub release.

## Checks on public robot configurations

`experiments/v6_third_party.py` reads the URDF, the simulation description and the Navigation2 parameter
file of public robots. The article used these repositories (ROS 2 Jazzy branches) at these commits:

| Repository | Branch | Commit |
|---|---|---|
| ros-navigation/navigation2 | jazzy | c704655 |
| ros-navigation/nav2_minimal_turtlebot_simulation | main | 0ed2e64 |
| ros-navigation/navigation2_tutorials | jazzy | f3bd892 |
| turtlebot/turtlebot4 | jazzy | 7fd29fb |
| linorobot/linorobot2 | jazzy | f6b0bd0 |

The script `experiments/reproduce_third_party.sh [checkout-dir]` does all of the following in one step
(clones at these commits, fakes the ament index, expands the xacro files, runs the checks, and compares
the result with `results/third_party.json`). It needs `git`, `xacro`, and no ROS workspace.

To do it by hand, clone them side by side in one directory `<checkout>` (the directory names `nav2`, `turtlebot4`,
`navigation2_tutorials`, `linorobot2`, `nav2_minimal_turtlebot_simulation`), then expand the xacro
files into `<checkout>/urdf/`:

```bash
cd <checkout>
mkdir -p urdf
xacro nav2_minimal_turtlebot_simulation/nav2_minimal_tb4_description/urdf/standard/turtlebot4.urdf.xacro > urdf/tb4.urdf
cp nav2_minimal_turtlebot_simulation/nav2_minimal_tb3_sim/urdf/turtlebot3_waffle.urdf urdf/tb3.urdf
xacro nav2_minimal_turtlebot_simulation/nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro > urdf/tb3.sdf
xacro navigation2_tutorials/sam_bot_description/src/description/sam_bot_description.urdf > urdf/sam_bot.urdf
xacro navigation2_tutorials/sam_bot_description/src/description/sam_bot_description.sdf > urdf/sam_bot.sdf
xacro linorobot2/linorobot2_description/urdf/robots/2wd.urdf.xacro > urdf/lino_2wd.urdf
xacro linorobot2/linorobot2_description/urdf/robots/mecanum.urdf.xacro > urdf/lino_mecanum.urdf
python3 <kin2ros>/experiments/v6_third_party.py <checkout> --out results/third_party.json
```

`xacro` resolves `$(find <package>)` through the ament index. Without building the packages, an index
can be faked: for every `package.xml` under `<checkout>`, create the empty file
`_index/share/ament_index/resource_index/packages/<name>` and the link `_index/share/<name>` to the
package directory, and prepend `<checkout>/_index` to `AMENT_PREFIX_PATH`.

The drive systems of these robots are Gazebo plugins (`DiffDrive`, `MecanumDrive`), so the script reads the
drive geometry and the odometry frames from the plugin parameters instead of a `controllers.yaml`.

## Mutation testing

`experiments/mutation_testing.py` runs four campaigns without ROS: random correct packages (false
alarms), semantically equivalent rewrites (false alarms), single-parameter mutations of
`nav2_params.yaml` and `controllers.yaml` (detection by category), and kinematic and physical mutations
(a URDF of another wheel layout, friction, mass, a switch timeout). The categories of the parameters and
the rules that label an undetected mutant as admissible or loud are at the top of the script.
`experiments/make_tables.py` turns `results/mutation_summary.json` into the rows of the article tables.

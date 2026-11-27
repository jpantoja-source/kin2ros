# Validating the Ackermann package in ROS 2

Regenerate and rebuild first (the URDF, the Nav2 parameters and the behavior trees changed):

```bash
python3 -m kin2ros_generator.cli configs/ackermann.yaml -o ~/kintoros_ws/src --validate   # 6/6
cd ~/kintoros_ws
rm -rf build/ackermann_bot_description install/ackermann_bot_description
colcon build --symlink-install --packages-select ackermann_bot_description
source install/setup.bash
```

Optional, without ROS 2 (about 1 min): `python3 experiments/goal_feasibility.py configs/ackermann.yaml`
lists the path length of every leg and how much of it is in reverse.

## 1. Steering reaches the planner radius (terminal 1 only)

```bash
ros2 launch ackermann_bot_description simulation.launch.py
```

Command the tightest turn the planner uses, R = v/ω = 0.714 m:

```bash
ros2 topic pub --use-sim-time --rate 10 --times 150 /ackermann_steering_controller/reference \
  geometry_msgs/msg/TwistStamped "{header: auto, twist: {linear: {x: 0.20}, angular: {z: 0.28}}}"
```

| Check | Command | Expected |
|---|---|---|
| Inner and outer wheel | `ros2 topic echo /joint_states --once` (while turning) | `front_left_steer_joint` ≈ 0.77 rad, `front_right_steer_joint` ≈ 0.50 rad |
| Odometry twist | `ros2 topic echo /ackermann_steering_controller/odometry --once` | linear.x ≈ 0.20, angular.z ≈ 0.28 |
| Circle | watch Gazebo for one turn (≈ 22 s) | the rear axle midpoint returns to its start; the circle of that point is 1.43 m across |

If the left joint stops at 0.61 rad the package was not rebuilt (old URDF limit).

## 2. Navigation frame

```bash
ros2 run tf2_ros tf2_echo base_footprint base_link     # translation (0.25, 0, 0.255)
```

In RViz (terminal 2 launched) the footprint polygon must start just behind the rear wheels and be wider at
the front wheels, and the red scan must stay on the walls of the map while the car turns.

## 3. Navigation

```bash
ros2 launch ackermann_bot_description navigation.launch.py 2>&1 | tee ~/nav_ackermann.log    # terminal 2
ros2 param get /planner_server GridBased.motion_model_for_search                 # DUBIN
ros2 param get /reversing/planner_server GridBased.motion_model_for_search       # REEDS_SHEPP
ros2 param get /controller_server FollowPath.allow_reversing                     # False
ros2 param get /controller_server FollowPathReversing.allow_reversing            # True
ros2 param get /controller_server general_goal_checker.stateful                  # False
python3 experiments/nav_experiment.py --arch ackermann --repeats 1 --out results/ackermann.csv
```

Two planner servers start, and each precomputes its heuristic table, so Nav2 takes longer to become active
than with the other robots (three `Managed nodes are active` lines: localization, navigation, reversing). The
experiment script waits for it.

What is normal:

* One plan per leg. `Passing new path to controller` appears when the goal changes, when the path is reported
  blocked, or after a recovery, not every second.
* The car drives forward. To a goal behind it, it turns around instead of reversing.
* It reverses only when there is no forward path. The log then shows `GridBased plugin failed to plan ... no
  valid path found` from `planner_server`, followed by a path from `/reversing/planner_server`. While the car
  is on that path the same message repeats once per second (the tree keeps asking for a forward path) and
  stops when the forward path takes over.
* Zero recoveries in most runs. An occasional one where the path passes within a few centimetres of an
  obstacle (next to the tall obstacle on the way to G4, next to the obstacle at (1.5, -2.5) on the way to G8):
  `detected collision ahead`, `Controller patience exceeded`, costmap cleared, new plan. It costs under a
  second. The turning radius leaves no wider path into those two goals.
* G10 (the start position with the opposite heading) is a full U-turn of about 5 m that ends on the goal. The
  goal checker requires position and heading together (`stateful: false`); with the stateful default the goal
  was reported as reached in the middle of the turn.

## 4. Reversing

The ten goals of the experiment rarely need the reversing planner, because the car stops up to 0.20 m before a
goal and a forward U-turn still fits. The goals in `experiments/goals_reversing.yaml` force it:

```bash
python3 experiments/nav_experiment.py --arch ackermann --repeats 1 \
    --goals experiments/goals_reversing.yaml --out results/ackermann_reversing.csv
```

| Leg | Expected |
|---|---|
| start → A (nose against the east wall) | forward path, the car stops facing the wall |
| A → start | the car backs up about 0.3 m in a straight line, then a forward path takes over and it drives home |
| start → B (back against the east wall) | the car drives forward past the goal and backs into it; it arrives in reverse |
| B → start | forward path |

Both goals succeed with 0 recoveries.

To generate a vehicle that never reverses, add `reversing: false` at the top level of
`configs/ackermann.yaml`, regenerate and rebuild.

Let the script finish before stopping the launch files: a Ctrl-C in terminal 1 or 2 during a goal is recorded
as `ABORTED`. If something fails, send the CSV and `~/nav_ackermann.log`.

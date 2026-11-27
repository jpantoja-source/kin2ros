# Validating the heterogeneous architecture in ROS 2 (Jazzy + Gazebo Harmonic)

Package name: `hetero_bot_description`. Replace `~/ros2_ws` with your workspace.

## 0. Regenerate and rebuild (always after pulling changes)

```bash
cd ~/ros2_ws/src/kin2ros                      # this repository
python -m kin2ros_generator.cli configs/heterogeneous.yaml -o ~/ros2_ws/src --validate   # expect 6/6
cd ~/ros2_ws && rm -rf build/hetero_bot_description install/hetero_bot_description
colcon build --symlink-install --packages-select hetero_bot_description
source install/setup.bash
```

## 1. Simulation (terminal 1)

```bash
ros2 launch hetero_bot_description simulation.launch.py use_rviz:=false
```

Expected in the log: `joint_state_broadcaster` and `kin2ros_pseudoinverse_controller` **activated**, and
`kin2ros_kinematic_bridge` printing `bridge: ... -> /kin2ros_pseudoinverse_controller/commands`.

## 2. Checks, in this order (terminal 2, `source install/setup.bash`)

```bash
ros2 control list_controllers                       # both: active
ros2 control list_hardware_interfaces               # 4 x <wheel>_wheel_joint/velocity [claimed]
ros2 node list | grep kinematic_bridge              # /kin2ros_kinematic_bridge
ros2 topic info /kin2ros_pseudoinverse_controller/cmd_vel     # TwistStamped, 1 subscriber (bridge)
ros2 topic hz /kin2ros_pseudoinverse_controller/odom          # ~ joint_states rate (50 Hz)
ros2 run tf2_ros tf2_echo odom base_footprint                 # transform exists
```

## 3. Motion tests (each for ~3 s; use sim time)

The navigation frame `base_footprint` of this robot is the **midpoint of the rear axle** (0.25 m behind the
chassis center). In that frame the robot is an exact differential drive: the feasible twists are `(v, 0, w)`.

```bash
T=/kin2ros_pseudoinverse_controller/cmd_vel
# a) forward. Expect odom x grows, y ~ 0, four equal wheel speeds (12.5*v rad/s)
ros2 topic pub -r 10 --use-sim-time $T geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: 0.2}}}"
ros2 topic echo --once /kin2ros_pseudoinverse_controller/odom --field twist.twist
# b) curve: v = 0.2, omega = 0.4. Expect odom twist (0.2, 0, 0.4)
ros2 topic pub -r 10 --use-sim-time $T geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: 0.2}, angular: {z: 0.4}}}"
# c) rotation in place: the robot pivots about the rear axle. Expect odom twist (0, 0, 0.4) and
#    wheel commands (-1.0, 1.0, -3.5, 3.5) rad/s for (rl, rr, fl, fr)
ros2 topic pub -r 10 --use-sim-time $T geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {angular: {z: 0.4}}}"
ros2 run tf2_ros tf2_echo odom base_footprint       # translation stays ~constant, yaw changes
# d) lateral command: it is infeasible and is projected to zero, the wheels must not move
ros2 topic pub -r 10 --use-sim-time $T geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {y: 0.2}}}"
# e) timeout: stop publishing; after 0.5 s the commands must return to 0
ros2 topic echo /kin2ros_pseudoinverse_controller/commands
```

Interpretation: (a) to (c) must reproduce the commanded twist in `odom`. In (c) watch Gazebo: the rear
wheels stay in place and the front of the robot swings sideways on its rollers. If instead the whole robot
slides or the front does not move, the roller contact is the problem (see the table of failures).

## 4. Navigation (terminal 3)

```bash
ros2 launch hetero_bot_description navigation.launch.py
```

In RViz send one *Nav2 Goal*. If the robot does not move, run
`ros2 topic info /kin2ros_pseudoinverse_controller/cmd_vel` (publishers should include `controller_server`/smoother) and
`ros2 topic echo /kin2ros_pseudoinverse_controller/commands --once`.

## 5. Typical failures

| Symptom | Cause / fix |
|---|---|
| controller does not activate | `ros2 control list_hardware_interfaces`: joint names must be `<wheel>_wheel_joint` with a velocity command interface |
| wheels spin but the chassis barely moves | roller friction (Gazebo contact model); try `mu1 = mu2 = 1.0` on the roller links in `gazebo_generator.py` |
| odometry drifts while stationary | check `ros2 topic echo /joint_states --field velocity`: noise > 1e-3 rad/s means a physics-step issue |
| scan drifts off the walls in RViz while turning | odometry and motion disagree: repeat test (c) and compare the yaw rate of `odom` with the one seen in Gazebo |

When it works, run the batch experiment (see README, "Experiments") with `--arch heterogeneous`.

"""Behavior trees generated for Nav2 Jazzy.

Three families are produced.

* The plain trees keep the standard Nav2 structure (periodic replanning and
  recovery) and only omit Spin.

* The car-like trees are the ones a platform of mobility (1,1) is launched
  with. They differ from the standard tree in three points, each of them tied
  to a property of a vehicle that cannot turn in place:

  1. Replanning is driven by events, not by a timer. The path is recomputed
     when the goal changes or when IsPathValid reports that the current path
     is blocked, which is the structure of the Nav2 tree
     navigate_w_recovery_and_replanning_only_if_path_becomes_invalid.xml
     ("This will be continuous if a kinematically valid planner is
     selected"). A forward-only planner that is asked again a few
     centimetres before the goal, with any lateral error left, can only
     answer with a full loop back to the goal; and when the vehicle is
     already inside the goal cell Smac returns a single pose, which the
     tracking controller rejects.

  2. Every recovery ends with a new plan from the current pose. The tracking
     controller looks for the closest path point only in the first stretch
     of the path it receives, so a path computed before the vehicle moved
     away must not be sent again.

  3. Spin is omitted and the recovery actions start with the back-up,
     followed by clearing the costmaps and waiting.

* The reversing car-like trees add the forward-first rule on top of those
  three points. The path is asked first to the forward planner (Dubins) and
  followed by the forward tracking controller. Only when no forward path
  exists (the vehicle faces a wall, or the goal can only be entered
  backwards) the path is asked to the reversing planner (Reeds-Shepp), which
  runs as a second planner server, and followed by the tracking controller
  that accepts direction changes. While a reversing path is being followed
  the forward planner is asked again on every cycle, and the vehicle goes
  back to the forward path as soon as one exists.

  The rule comes from the closed-loop experiments. A Reeds-Shepp planner
  alone returns the shortest curve, which reverses whenever that is shorter:
  several metres in reverse towards a goal behind the vehicle, and short
  reverse segments into the goal. The tracking controller needs an inversion
  point to be reached exactly and, with reversing allowed, it cannot correct
  the heading by creeping past the last pose; both cases ended in a stall
  and a recovery. Forward paths do not have either problem.

  Two planner servers are needed because SmacPlannerHybrid keeps its motion
  table in static storage: two instances with different motion models in the
  same process end up sharing the model of the one that planned last.

  The forward-only car-like tree (``reversing: false``) leaves a dead end
  with a back-up long enough to open a forward path
  (nav2_generator.dead_end_backup_distance).
"""

_NAV_TO_POSE = """<?xml version="1.0"?>
<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="6" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        <ControllerSelector selected_controller="{selected_controller}" default_controller="FollowPath" topic_name="controller_selector"/>
        <PlannerSelector selected_planner="{selected_planner}" default_planner="GridBased" topic_name="planner_selector"/>
        <RateController hz="1.0">
          <RecoveryNode number_of_retries="1" name="ComputePathToPose">
            <ComputePathToPose goal="{goal}" path="{path}" planner_id="{selected_planner}" error_code_id="{compute_path_error_code}"/>
            <Sequence>
              <WouldAPlannerRecoveryHelp error_code="{compute_path_error_code}"/>
              <ClearEntireCostmap name="ClearGlobalCostmap-Context" service_name="global_costmap/clear_entirely_global_costmap"/>
            </Sequence>
          </RecoveryNode>
        </RateController>
        <RecoveryNode number_of_retries="1" name="FollowPath">
          <FollowPath path="{path}" controller_id="{selected_controller}" error_code_id="{follow_path_error_code}"/>
          <Sequence>
            <WouldAControllerRecoveryHelp error_code="{follow_path_error_code}"/>
            <ClearEntireCostmap name="ClearLocalCostmap-Context" service_name="local_costmap/clear_entirely_local_costmap"/>
          </Sequence>
        </RecoveryNode>
      </PipelineSequence>
      <Sequence>
        <Fallback>
          <WouldAControllerRecoveryHelp error_code="{follow_path_error_code}"/>
          <WouldAPlannerRecoveryHelp error_code="{compute_path_error_code}"/>
        </Fallback>
        <ReactiveFallback name="RecoveryFallback">
          <GoalUpdated/>
          <RoundRobin name="RecoveryActions">
            <Sequence name="ClearingActions">
              <ClearEntireCostmap name="ClearLocalCostmap-Subtree" service_name="local_costmap/clear_entirely_local_costmap"/>
              <ClearEntireCostmap name="ClearGlobalCostmap-Subtree" service_name="global_costmap/clear_entirely_global_costmap"/>
            </Sequence>
            <Wait wait_duration="5.0"/>
            <BackUp backup_dist="0.30" backup_speed="0.15" error_code_id="{backup_code_id}"/>
          </RoundRobin>
        </ReactiveFallback>
      </Sequence>
    </RecoveryNode>
  </BehaviorTree>
</root>
"""

_NAV_THROUGH_POSES = """<?xml version="1.0"?>
<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="6" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        <ControllerSelector selected_controller="{selected_controller}" default_controller="FollowPath" topic_name="controller_selector"/>
        <PlannerSelector selected_planner="{selected_planner}" default_planner="GridBased" topic_name="planner_selector"/>
        <RateController hz="0.333">
          <RecoveryNode number_of_retries="1" name="ComputePathThroughPoses">
            <ReactiveSequence>
              <RemovePassedGoals input_goals="{goals}" output_goals="{goals}" radius="0.7"/>
              <ComputePathThroughPoses goals="{goals}" path="{path}" planner_id="{selected_planner}" error_code_id="{compute_path_error_code}"/>
            </ReactiveSequence>
            <Sequence>
              <WouldAPlannerRecoveryHelp error_code="{compute_path_error_code}"/>
              <ClearEntireCostmap name="ClearGlobalCostmap-Context" service_name="global_costmap/clear_entirely_global_costmap"/>
            </Sequence>
          </RecoveryNode>
        </RateController>
        <RecoveryNode number_of_retries="1" name="FollowPath">
          <FollowPath path="{path}" controller_id="{selected_controller}" error_code_id="{follow_path_error_code}"/>
          <Sequence>
            <WouldAControllerRecoveryHelp error_code="{follow_path_error_code}"/>
            <ClearEntireCostmap name="ClearLocalCostmap-Context" service_name="local_costmap/clear_entirely_local_costmap"/>
          </Sequence>
        </RecoveryNode>
      </PipelineSequence>
      <Sequence>
        <Fallback>
          <WouldAControllerRecoveryHelp error_code="{follow_path_error_code}"/>
          <WouldAPlannerRecoveryHelp error_code="{compute_path_error_code}"/>
        </Fallback>
        <ReactiveFallback name="RecoveryFallback">
          <GoalUpdated/>
          <RoundRobin name="RecoveryActions">
            <Sequence name="ClearingActions">
              <ClearEntireCostmap name="ClearLocalCostmap-Subtree" service_name="local_costmap/clear_entirely_local_costmap"/>
              <ClearEntireCostmap name="ClearGlobalCostmap-Subtree" service_name="global_costmap/clear_entirely_global_costmap"/>
            </Sequence>
            <Wait wait_duration="5.0"/>
            <BackUp backup_dist="0.30" backup_speed="0.15" error_code_id="{backup_error_code}"/>
          </RoundRobin>
        </ReactiveFallback>
      </Sequence>
    </RecoveryNode>
  </BehaviorTree>
</root>
"""


_PLAN_TO_POSE = ('<ComputePathToPose goal="{goal}" path="{path}" '
                 'planner_id="{selected_planner}" '
                 'error_code_id="{compute_path_error_code}"/>')
_PLAN_THROUGH_POSES = ('<ComputePathThroughPoses goals="{goals}" path="{path}" '
                       'planner_id="{selected_planner}" '
                       'error_code_id="{compute_path_error_code}"/>')

_CAR_LIKE = """<?xml version="1.0"?>
<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <RecoveryNode number_of_retries="6" name="NavigateRecovery">
      <PipelineSequence name="NavigateWithReplanning">
        <ControllerSelector selected_controller="{selected_controller}" default_controller="FollowPath" topic_name="controller_selector"/>
        <PlannerSelector selected_planner="{selected_planner}" default_planner="GridBased" topic_name="planner_selector"/>
        <RateController hz="1.0">
          <RecoveryNode number_of_retries="1" name="ComputePath">
            <Fallback name="ReplanOnlyIfNeeded">
              <ReactiveSequence name="PathStillUsable">
                <Inverter>
                  <GlobalUpdatedGoal/>
                </Inverter>
                <IsPathValid path="{path}"/>
              </ReactiveSequence>
__FIRST_PLAN__
            </Fallback>
            <ClearEntireCostmap name="ClearGlobalCostmap-Context" service_name="global_costmap/clear_entirely_global_costmap"/>
          </RecoveryNode>
        </RateController>
        <RecoveryNode number_of_retries="1" name="FollowPath">
          <FollowPath path="{path}" controller_id="{selected_controller}" error_code_id="{follow_path_error_code}"/>
          <Sequence name="ClearAndReplan">
            <ClearEntireCostmap name="ClearLocalCostmap-Context" service_name="local_costmap/clear_entirely_local_costmap"/>
            __PLAN__
          </Sequence>
        </RecoveryNode>
      </PipelineSequence>
      <ReactiveFallback name="RecoveryFallback">
        <GoalUpdated/>
        <RoundRobin name="RecoveryActions">
          <Sequence name="BackUpAndReplan">
            <BackUp backup_dist="__BACKUP_DIST__" backup_speed="0.15" error_code_id="{__BACKUP_CODE__}"/>
            __PLAN__
          </Sequence>
          <Sequence name="ClearingActions">
            <ClearEntireCostmap name="ClearLocalCostmap-Subtree" service_name="local_costmap/clear_entirely_local_costmap"/>
            <ClearEntireCostmap name="ClearGlobalCostmap-Subtree" service_name="global_costmap/clear_entirely_global_costmap"/>
            __PLAN__
          </Sequence>
          <Sequence name="WaitAndReplan">
            <Wait wait_duration="5.0"/>
            __PLAN__
          </Sequence>
        </RoundRobin>
      </ReactiveFallback>
    </RecoveryNode>
  </BehaviorTree>
</root>
"""

_FIRST_PLAN_TO_POSE = " " * 14 + _PLAN_TO_POSE
_FIRST_PLAN_THROUGH_POSES = """\
              <ReactiveSequence>
                <RemovePassedGoals input_goals="{goals}" output_goals="{goals}" radius="0.7"/>
                """ + _PLAN_THROUGH_POSES + """
              </ReactiveSequence>"""


SHORT_BACKUP = 0.30     # [m] the back-up of the standard Nav2 tree


REVERSING_NAMESPACE = "reversing"          # namespace of the second planner server
FORWARD_CONTROLLER = "FollowPath"
REVERSING_CONTROLLER = "FollowPathReversing"

_SET_FORWARD = ("<Script code=\"reversing:=false; controller:='"
                + FORWARD_CONTROLLER + "'\"/>")
_SET_REVERSING = ("<Script code=\"reversing:=true; controller:='"
                  + REVERSING_CONTROLLER + "'\"/>")

_CAR_LIKE_REVERSING = """<?xml version="1.0"?>
<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <Sequence name="NavigateForwardFirst">
      __SET_FORWARD__
      <RecoveryNode number_of_retries="6" name="NavigateRecovery">
        <PipelineSequence name="NavigateWithReplanning">
          <RateController hz="1.0">
            <RecoveryNode number_of_retries="1" name="ComputePath">
              <Fallback name="ReplanOnlyIfNeeded">
                <Sequence name="LeaveReversing" _failureIf="reversing==false">
                  __PROBE__
                  __FORWARD__
                  __SET_FORWARD__
                </Sequence>
                <ReactiveSequence name="PathStillUsable">
                  <Inverter>
                    <GlobalUpdatedGoal/>
                  </Inverter>
                  <IsPathValid path="{path}"/>
                </ReactiveSequence>
                <Sequence name="ForwardPlan">
__REMOVE_PASSED__                  __FORWARD__
                  __SET_FORWARD__
                </Sequence>
                <Sequence name="ReversingPlan">
                  __REVERSING__
                  __SET_REVERSING__
                </Sequence>
              </Fallback>
              <ClearEntireCostmap name="ClearGlobalCostmap-Context" service_name="global_costmap/clear_entirely_global_costmap"/>
            </RecoveryNode>
          </RateController>
          <RecoveryNode number_of_retries="1" name="FollowPath">
            <FollowPath path="{path}" controller_id="{controller}" error_code_id="{follow_path_error_code}"/>
            <Sequence name="ClearAndReplan">
              <ClearEntireCostmap name="ClearLocalCostmap-Context" service_name="local_costmap/clear_entirely_local_costmap"/>
__PLAN__
            </Sequence>
          </RecoveryNode>
        </PipelineSequence>
        <ReactiveFallback name="RecoveryFallback">
          <GoalUpdated/>
          <RoundRobin name="RecoveryActions">
            <Sequence name="BackUpAndReplan">
              <BackUp backup_dist="__BACKUP_DIST__" backup_speed="0.15" error_code_id="{__BACKUP_CODE__}"/>
__PLAN__
            </Sequence>
            <Sequence name="ClearingActions">
              <ClearEntireCostmap name="ClearLocalCostmap-Subtree" service_name="local_costmap/clear_entirely_local_costmap"/>
              <ClearEntireCostmap name="ClearGlobalCostmap-Subtree" service_name="global_costmap/clear_entirely_global_costmap"/>
__PLAN__
            </Sequence>
            <Sequence name="WaitAndReplan">
              <Wait wait_duration="5.0"/>
__PLAN__
            </Sequence>
          </RoundRobin>
        </ReactiveFallback>
      </RecoveryNode>
    </Sequence>
  </BehaviorTree>
</root>
"""

# A new plan from the current pose: forward if a forward path exists,
# reversing otherwise.
_PLAN_FORWARD_FIRST = """\
              <Fallback name="ForwardFirst">
                <Sequence>
                  __FORWARD__
                  __SET_FORWARD__
                </Sequence>
                <Sequence>
                  __REVERSING__
                  __SET_REVERSING__
                </Sequence>
              </Fallback>"""


def _compute(action: str, target: str, path: str, error: str,
             reversing: bool = False) -> str:
    server = ""
    if reversing:
        name = "compute_path_to_pose" if action == "ComputePathToPose" \
            else "compute_path_through_poses"
        server = f' server_name="{REVERSING_NAMESPACE}/{name}"'
    return (f'<{action} {target} path="{{{path}}}" planner_id="GridBased"'
            f'{server} error_code_id="{{{error}}}"/>')


def _car_like_reversing_tree(action: str, target: str, backup_code: str,
                             remove_passed: str = "") -> str:
    forward = _compute(action, target, "path", "compute_path_error_code")
    probe = _compute(action, target, "forward_probe",
                     "forward_probe_error_code")
    reversing = _compute(action, target, "path", "compute_path_error_code",
                         reversing=True)
    return (_CAR_LIKE_REVERSING
            .replace("__PLAN__", _PLAN_FORWARD_FIRST)
            .replace("__REMOVE_PASSED__", remove_passed)
            .replace("__PROBE__", probe)
            .replace("__FORWARD__", forward)
            .replace("__REVERSING__", reversing)
            .replace("__SET_FORWARD__", _SET_FORWARD)
            .replace("__SET_REVERSING__", _SET_REVERSING)
            .replace("__BACKUP_DIST__", f"{SHORT_BACKUP:.2f}")
            .replace("__BACKUP_CODE__", backup_code))



def _car_like_tree(first_plan: str, plan: str, backup_code: str,
                   dead_end_backup) -> str:
    backup = SHORT_BACKUP if dead_end_backup is None else float(dead_end_backup)
    return (_CAR_LIKE
            .replace("__BACKUP_DIST__", f"{backup:.2f}")
            .replace("__FIRST_PLAN__", first_plan)
            .replace("__PLAN__", plan)
            .replace("__BACKUP_CODE__", backup_code))


def generate_behavior_trees(car_like: bool = False, dead_end_backup=None,
                            reversing: bool = False):
    """Return the two behavior trees of a package.

    ``car_like`` selects the car-like trees. ``reversing`` selects the
    forward-first trees of a car-like platform with a reversing planner.
    ``dead_end_backup`` is the back-up distance [m] of a forward-only
    car-like platform."""
    if not car_like:
        return {
            "navigate_to_pose_w_replanning_and_recovery.xml": _NAV_TO_POSE,
            "navigate_through_poses_w_replanning_and_recovery.xml":
                _NAV_THROUGH_POSES,
        }
    if reversing:
        return {
            "navigate_to_pose_w_replanning_and_recovery.xml":
                _car_like_reversing_tree(
                    "ComputePathToPose", 'goal="{goal}"', "backup_code_id"),
            "navigate_through_poses_w_replanning_and_recovery.xml":
                _car_like_reversing_tree(
                    "ComputePathThroughPoses", 'goals="{goals}"',
                    "backup_error_code",
                    remove_passed=(
                        " " * 18 + '<RemovePassedGoals input_goals="{goals}" '
                        'output_goals="{goals}" radius="0.7"/>\n')),
        }
    return {
        "navigate_to_pose_w_replanning_and_recovery.xml":
            _car_like_tree(_FIRST_PLAN_TO_POSE, _PLAN_TO_POSE,
                           "backup_code_id", dead_end_backup),
        "navigate_through_poses_w_replanning_and_recovery.xml":
            _car_like_tree(_FIRST_PLAN_THROUGH_POSES, _PLAN_THROUGH_POSES,
                           "backup_error_code", dead_end_backup),
    }

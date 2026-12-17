# Migration notes: ROS 1 Noetic to ROS 2 Jazzy

Source: the course install guide (Ubuntu 20.04, ROS Noetic, Gazebo Classic) with
`lynxmotion_al5d_description` and `coro_examples` from the `cognitive-robotics-course` organisation.
Target: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (gz sim 8), in Docker or installed natively (also under WSL 2).

## 1. Command and API mapping

| ROS 1 | ROS 2 here |
|---|---|
| `roscore` | not needed |
| `rosrun pkg node` / `roslaunch pkg f.launch` | `ros2 run pkg node` / `ros2 launch pkg f.launch.py` |
| `rostopic`, `rosservice`, `rosparam` | `ros2 topic`, `ros2 service`, `ros2 param` |
| `catkin_make`, `devel/setup.bash` | `colcon build`, `install/setup.bash` |
| `roscpp` (`ros::NodeHandle`, `Rate`, `spinOnce`) | `rclcpp` (`Node`, `Rate`, `coro_common::spinOnce`) |
| `ros::package::getPath` | `coro_common::packagePath` / `dataDirectory` (ament index) |
| `ServiceClient::call` / `waitForService` | `coro_common::callService` / `waitForService` |
| `.launch` XML, `rosparam`, `robot_description` param | Python launch files, `robot_state_publisher` |
| Gazebo Classic + `gazebo_ros_control` + mimic plugin | gz sim + `gz_ros2_control` + `command_relay` |
| `/gazebo/spawn_sdf_model`, `delete_model`, `model_states` | `/world/al5d/create`, `remove`, `set_pose` (bridged) and `gz_pose_relay` |

### Interfaces that changed

| ROS 1 | ROS 2 |
|---|---|
| `/lynxmotion_al5d/joints_positions/command` | `/lynxmotion_al5d/joints_positions/commands` (same six values) |
| `lynxmotion_al5d_description/SpawnBrick` response `{name}` | adds `success`, `message` (failures are reported instead of dropping the call) |
| `TeleportAbsolute/Relative` empty response | `success`, `message` |
| joint states: gripper first, then joints | joints are looked up **by name** everywhere |
| brick poses from `/gazebo/model_states` | published at 10 Hz on `/lynxmotion_al5d/<name>/pose`, as before |
| `reset` / `clear` | unchanged (`std_srvs/Empty`), `reset` now waits at most 5 s for the controller |

## 2. New components

* **`command_relay`**: Gazebo has no mimic joints (DART lacks mimic constraints, the mimic plugin of
  Classic does not exist, bullet-featherstone cannot load a model with two root trees). The relay turns the six-value
  command into the eight values of the ros2_control controller (adds both finger joints, using the same relations
  as the URDF mimic tags, clamped to the joint limits). The `<mimic>` tags stay in the URDF for RViz and are removed
  only for the simulator (`use_sim:=true`).
* **`gz_pose_relay`**: `ros_gz_bridge` converts `Pose_V` to `TFMessage` but leaves every `child_frame_id` empty
  for this topic, so brick poses could not be matched to bricks. The relay subscribes with `gz-transport` and
  fills in the entity names.
* **`coro_common`**: the ROS 1 idioms the course code relies on, with the behaviour of the originals (see 3a).
* `CORO_DATA_DIR_<PACKAGE>` environment variable to point a program at its own data directory.

## 3. Defects found while migrating (each has a test)

a. **`spin_some` is not `spinOnce`.** ROS 1 `spinOnce()` runs every queued callback; `rclcpp::spin_some()` handles about
   one message per call. A 50 Hz control loop on a 62.5 Hz pose topic fell behind without bound and steered on stale
   poses (turtle oscillating, never arriving). `coro_common::spinOnce` drains the queue (`test_spin`).
b. **Maximum velocity never enforced** in `goToPoseMIMO1` (module 3): the clamp was stored in `msg.linear.x` and then
   overwritten with the unclamped value. Fixed; a simulated Create 2 checks the 0.2 m/s limit.
c. **`robot_support` inertia was not positive definite** (off-diagonal terms larger than the diagonal); Gazebo
   Harmonic refuses such a model. Replaced by the inertia of a box of the same mass (`test_description`, `gz sdf`).
d. **Brick pose subscription per brick** in `manager.cpp` (one subscription per brick, each calling `spinOnce`
   inside its own callback) and an infinite busy-wait for subscribers. Now one subscription, bounded waits, locks.
e. **Brick colours** used `Gazebo/Blue` material scripts that gz sim ignores (bricks rendered grey); now explicit colours.
f. **Unbounded busy-wait** `while (getNumSubscribers() < 1)` in module 4 and 5 arm publishing; now a 10 s bounded wait.
g. `signnum()` fell off the end of a non-void function; `main` without a return type; `%s` into a 13 byte buffer left as is.
h. **`COM4` file in the brick model directory**: a file named like a Windows device made the repository impossible to
   check out on Windows. It only held a stray servo command string and is not shipped.
i. `Media/bricks.png` is named in `cameraInvPerspectiveMonocularInput.txt` but missing from the repository (recorded
   as a known gap in the module 5 test).
j. Programs crashed on Ctrl-C or shutdown (globals destroyed after the ROS context); all mains now release ROS objects
   in order and treat an interrupt as a normal exit.
k. **Module 4 moved for poses that the arm cannot reach**: `move()` ignored whether the inverse kinematics found a
   solution and sent uninitialised joint angles. It now returns false and the programs stop with a message. The same
   happens when a joint would have to turn more than 2 degrees past its range; up to 2 degrees, it stops at its limit.
   The range is that of the model with `SIMULATOR TRUE`, and the pulse widths of the servo controller (500 to 2500 us)
   on a real arm, where it has not been tested yet.

## 4. Simulated grasping

The ROS 1 model could not pick up a brick, for two reasons found by measuring the meshes and by closing the gripper
on a brick in Gazebo:

* **Fingers.** The finger meshes sit 12 to 19 mm outside their joint frames, so the fingertips were still 11 mm apart
  when fully closed (38 mm after an earlier attempt that moved the joint origins outward): they never touched a
  15.8 mm brick. Now each finger frame lies on the inner face of its fingertip, both fingers follow `Gripper` as
  `width/2 - Gripper/2`, so the gap between the fingertips equals the `Gripper` value as the programs assume, and the
  2.5 mm offset of the left finger (which only compensated the misplaced meshes in RViz) is gone. Each fingertip
  collides through a 4 mm box pad with friction 1.5 instead of its mesh. The finger force limit stays at 1 N.
* **Arm.** The model differed from the kinematics of the course programs (module 4 `computeJointAngles`): the
  shoulder axis was 20 mm in front of the base axis and the forearm 181 mm long with a 5 mm offset, instead of
  187 mm. The gripper ended up 7 mm too high and up to 12 mm to the side of where the programs sent it. The base axis
  is now at the world origin with the shoulder on it, and the forearm is 187 mm; the finger positions then match the
  programs' kinematics exactly across the workspace.

The modelled gripper grasps a brick 90 mm below the wrist (its fingertips reach 94 mm), so `robot_simulator_config.txt`
has `EFFECTOR 0 0 90` (the real arms of the course use 85 to 110 mm) and module 11 uses the same length. Verified:
grasp and lift at eight positions and brick orientations across the workspace, and the module 4 `pickAndPlace` test now
checks that the brick is lifted and put down at the place position.

### The CAD model of the arm

The points above are about the model of the ROS 1 package, `lynxmotion_al5d.xacro`. The simulator now loads
`lynxmotion_al5d_pltw.xacro`, made from the CAD design of the PLTW arm; the first model is kept but nothing loads it.
What the programs had to take over from the new model:

* **Dimensions.** Shoulder 71.2 mm high and 11.9 mm in front of the base axis, upper arm 146.3 mm, forearm 180.7 mm,
  gripper 3.4 mm beside the axis of the arm. Module 4 uses them with `SIMULATOR TRUE` only, so nothing changes for the
  real arms. The gripper is longer too: `EFFECTOR 0 0 121`.
* **Joint5 turns the other way round**, and 90 degrees each way instead of 180. The programs change its sign for the
  simulator and turn the gripper by 180 degrees (which is the same for a brick) when it would go too far.
* **The gripper closes to 7 mm**, not to 0. `command_relay` limits every joint to its range, because a joint sent beyond
  its limit can get stuck there in Gazebo.
* **Joint speeds.** The motors have the strength of the real servos, so the joints no longer arrive together. The
  CoraPlex bridge sends every move in small steps; with the target alone the gripper swept the brick away.

Verified: module 4, PyCRAM and CoraPlex each pick up the brick at (-60, 175) and put it down at (60, 175) within 1 mm,
in three to four runs out of as many.

## 5. Not migrated

* The Lisp `module11` does not run any more. Its successors are a new tutorial for CoraPlex (section 7) and a port to
  PyCRAM, file by file (section 9).
* The ROS 1 `rviz` configuration was kept and loads in RViz 2; the dashboard-style display was not redesigned.
* `ros1_bridge` does not exist for Jazzy, so ROS 1 nodes cannot be mixed with this workspace.

## 6. Test isolation (found by running the whole suite in a clean image)

Gazebo discovers its peers by `GZ_PARTITION`, not by `ROS_DOMAIN_ID`. Gazebo takes longer to exit than the launch
system waits (5 s), so a server from one simulation test could still be alive when the next test started and mix
its bricks into the new world (one test saw a brick that another test had spawned). The simulation tests now run
with their own `GZ_PARTITION` and remove leftover servers afterwards. If you run the simulator by hand and see a
brick you did not spawn, stop the old simulator first: `pkill -f "gz sim"`.

## 7. Module 11: rewritten for CoraPlex (the Lisp CRAM is archived)

The ROS 1 `module11` was a Common Lisp package for the original CRAM (`cram2/cram`, archived April 2026, ROS 1
and `roslisp`). Its successor is the Python monorepo `cram2/cognitive_robot_abstract_machine`, whose planning
framework is CoraPlex. It targets Python 3.12 and ROS 2 Jazzy (its workspace script hardcodes
`/opt/ros/jazzy`), so it fits this migration, but the API is new and nothing is source-compatible with the Lisp.

`src/coro_examples/module11` is a new Python tutorial built on CoraPlex (pinned: CRAM 26.11.0, commit `c33fca0`; written
for a development snapshot between 26.07 and 26.10 and moved to 26.11, whose plans are cramph statecharts):
designators and plans for the AL5D (`MoveWristAction`, `PickAction`, `PlaceAction`, `PickAndPlaceAction`,
`DemoAction`), joint goals with a fine tolerance (`motions.joint_goal`), the AL5D kinematics ported from module 4, and a bridge
that replays the steps on the Gazebo simulator. Verified: 39 tests; the plan's joint values match what the C++
`pickAndPlace` sends; the mirrored plan moved the Gazebo arm through all 9 steps of a pick and place.

Findings that shaped it:

* CoraPlex' URDF parser needs an explicit `<axis>` on every moving joint. `right_finger_joint` relied on the URDF
  default, so the axis is now written out in `lynxmotion_al5d.xacro` (same behaviour).
* `MoveJointsMotion` stops when a joint is within 0.01 (rad or m); the gripper travels only 0.032 m, so a 15 mm
  request stopped near 7 mm. The joint goals use a tolerance of 0.001 (0.0002 for the gripper).
* The module 4 inverse kinematics did not check joint limits (it does now, see 3k). For a gripper pointing down the
  wrist pitch exceeds its 90 degree limit above a wrist height of about 200 mm; the Python version raises
  `UnreachablePose`.
* A gripper pointing down is pitch -180 degrees in the C++ code, and the gripper roll is the negative of the
  brick orientation.
* CoraPlex builds a whole plan before it runs the motions, so code inside a plan cannot observe intermediate
  robot states; the bridge therefore runs the steps one at a time.
* The CoraPlex world is kinematic: it has no bricks, so grasping is not simulated there.

## 8. Sliders for the Gazebo arm (new, no ROS 1 counterpart)

`ros2 launch lynxmotion_al5d_description sliders.launch.py` (simulator running) opens a `joint_state_publisher_gui`
window, remapped to `/arm_sliders/joint_states`, plus the node `slider_command`, which turns a slider change into a
six-value command on `/lynxmotion_al5d/joints_positions/commands`. (`display.launch.py` still shows the model in RViz
only; it does not move the Gazebo arm.)

* The window publishes its start values at once and then repeats them every 0.1 s, which would throw the arm to the
  window's zero pose. `SliderMapper` (`slider_mapping.hpp`) treats the first valid message as a baseline and publishes
  only when a joint differs from the previous message.
* Joints are matched by name, values are clamped to the joint ranges, and incomplete or non-finite messages are
  ignored without resetting the baseline.
* The sliders show what was set, not the arm's current pose; after `reset` or a command from another program they
  no longer match the arm.
* Tests: 9 unit tests (`test_slider_mapping`) and `test_10_slider_changes_move_the_arm` in the simulation test. The
  slider window itself was not opened in any test. The simulation test failed once in a run under load and passed on
  two reruns of the same code; the cause of that failure was not found.

## 9. CRAM tutorials with PyCRAM

PyCRAM is the Python version of CRAM from before CoraPlex, with the concepts of the Lisp one: process modules, fluents,
designators and a plan language. Two packages port the Lisp tutorials to it, with one Python module for each Lisp file:

| ROS 1 (Lisp) | ROS 2 here |
|---|---|
| `cram_lynxmotion_al5d_tutorials` | `src/coro_examples/module11_pycram` (41 tests) |
| `cram_beginner_tutorial` (turtlesim) | `src/cram_tutorials/cram_beginner_tutorial_pycram` (7 tests) |

* PyCRAM is pinned to commit `6fc453c5` (2025-11-04), the last one with process modules. It has a Python environment of
  its own, because CoraPlex needs other versions of the same packages.
* `with simulated_robot:` acts in PyCRAM's world model (PyBullet), `with real_robot:` on turtlesim or the Gazebo arm. The
  plans are the same. The choice was made by Prolog rules in Lisp.
* The arm waits until the joint states match the command, where the Lisp version slept for three seconds.
* The Lisp demo slid the gripper at a wrist height of 0.216 m, where Joint4 is slightly past its limit. It is 0.210 m here.
* The world model has no physics: a closed gripper attaches what is between its fingers. `tests/test_gazebo.py` runs the
  same plans with bricks in Gazebo. On the real arm they have not been run.

## 10. MoveIt 2 for the PLTW arm (new, no ROS 1 counterpart)

`al5d_pltw_moveit_config` plans the motions of the arm with MoveIt 2, on mock hardware (`demo.launch.py`) or in Gazebo
(`gazebo.launch.py`). `brick_pick_and_place.py` does the brick task of module 4 with it and measures how far the brick
slips in the gripper. `al5d_moveit_tools` holds its helper nodes. Simulation only: there is no driver for the real arm.

* The arm has five joints and cannot reach every position with every orientation, so the inverse kinematics is for
  positions only.
* A joint that Gazebo holds exactly at its limit can get stuck there. `joint_limits_gz.yaml` keeps MoveIt a little inside
  the limits, and `gz_leave_spawn_limits.py` moves the joints that start at one.
* MoveIt 2 refuses to plan from a joint position that is outside its limit by any amount; MoveIt 1 corrected it.
  `ClampStartStateBounds` does that again, up to 0.002 rad or m.
* Gazebo has no mimic joints (section 2), and MoveIt sends only `Gripper`; `gz_finger_relay` moves the two fingers.

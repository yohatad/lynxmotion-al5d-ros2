# Module 11 with PyCRAM: planning the Lynxmotion AL5D

This tutorial is the Lisp CRAM tutorial of the AL5D (`cram_lynxmotion_al5d_tutorials`) written
in Python with **PyCRAM** on ROS 2 Jazzy. Every Lisp file has a Python module of the same role,
so the two can be read side by side. It covers the planning part: designators, process modules,
plans, failure handling and fluents.

Version used: PyCRAM commit `6fc453c5` (2025-11-04), in `~/cram/ros_ws/src/third_party/pycram`, with its
Python packages in `~/cram/pycram_venv`.

<p align="center">
  <img src="media/pycram.gif" width="640"
       alt="PyCRAM's world model in PyBullet's window: the arm stacks green and blue on red, then puts blue back on the table">
  <br>
  <em>The world model in PyBullet's window: <code>module11-pycram command --gui --say setup
  --say "stack red green blue" --say "put blue on the table"</code></em>
</p>

## Setting up the shell

```bash
source /opt/ros/jazzy/setup.bash
source ~/cram/ros_ws/install/setup.bash       # the AL5D model, PyCRAM and the meshes of its robots
source ~/cram/pycram_venv/bin/activate        # PyCRAM's Python packages
uv pip install -e ~/cram/ros_ws/src/coro_examples/module11_pycram     # once
```

## Running it

```bash
module11-pycram pick-and-place                     # in the world model only
module11-pycram pick-and-place --source -60 175 --source-theta 90 --destination 60 175
module11-pycram demo --gui                         # PyBullet window with the world model
module11-pycram demo --rviz                        # the world model in RViz2
module11-pycram shuttle --times 2                  # there and back, twice
module11-pycram first-reachable                    # failure handling: the next solution
```

Positions are in millimetres, angles in degrees. Each command prints the plan tree with the
status of every node and where the bricks ended up.

* `--gui` opens PyBullet's window (WSLg provides the display).
* `--rviz` publishes the world model as a `MarkerArray` on `/pycram/viz_marker` in frame `map`:
  start `rviz2`, set the fixed frame to `map` and add that topic.
* `--delay S` waits S seconds after each motion in the world model (0.2 with `--gui` or `--rviz`),
  otherwise it finishes before anyone sees it.

**Gazebo or the real arm.** `--real` runs the same plans with the process modules that send the
joint values to `/lynxmotion_al5d/joints_positions/commands` and wait on
`/lynxmotion_al5d/joint_states`:

```bash
ros2 launch lynxmotion_al5d_description sim.launch.py      # in another terminal
ros2 run lynxmotion_al5d_description spawn_brick -c red -x -0.06 -y 0.175 -Y 1.5708
module11-pycram pick-and-place --real
```

The second command puts a brick in Gazebo where the plan picks it up (`-Y` is the angle in radians);
without it the arm moves with an empty gripper. With `--gui`, PyBullet's window shows the world model,
which follows the arm.

## Commands in words

`module11-pycram command` takes sentences such as *put red on blue* and turns each into designators
(`TransportAction`, `FreeLocation`, `GoHomeAction`), checks them against where the bricks are and
performs the plan. With `--real` the bricks and the arm are Gazebo's; without it, the world model's.

```bash
ros2 launch lynxmotion_al5d_description sim.launch.py      # in another terminal
module11-pycram command --real                              # type commands at the al5d> prompt
module11-pycram command --real --say "setup" --say "stack red green blue"   # or give them here
```

| Command | What happens |
|---|---|
| `setup`, `clear`, `list` | red, green and blue bricks in a row; all bricks removed; where they are |
| `add red at -60 160 [turned 0]`, `remove red` | a brick added (named after its colour) or removed |
| `move red to 60 175 [turned 45]` | carried to (60, 175) mm; onto the stack there, if one stands there |
| `put red on blue` | on top of blue's stack, turned like blue |
| `put red left of blue` | 45 mm beside blue: also `right of`, `behind`, `in front of`, `next to` |
| `move red right 30`, `move red 3 cm closer` | moved by that much (40 mm without a number) |
| `turn red 45` | turned where it is |
| `put red on the table` | taken off a stack to a free place (`FreeLocation`) |
| `stack red green blue [at 0 200]`, `stack all` | a tower on the first brick, or at (0, 200) |
| `swap red and green`, `unstack [red]` | through a free place; every brick off its stack |
| `home`, `help`, `quit` | |

Positions are in millimetres, angles in degrees, directions seen from the arm (it looks along +y:
*right* is +x, *behind* is further away). Words such as *the*, *brick*, *please* are ignored and
*onto* or *on top of* mean *on*, so "Please put the blue brick on top of the red one." works too.
A sentence that is none of these gets a hint, and a command that cannot be done as the bricks lie
(out of reach, a brick in the way or on top) is refused before anything moves. Everything runs on
this computer. `--tree` prints the plan tree after every plan.

The bricks are found in Gazebo by their pose topics (`/lynxmotion_al5d/<name>/pose`), and a
brick's colour is read from its name, so other bricks are named as they are (`move brick1 to 0 200`).
`TransportAction` lifts the brick 6 cm above the table before it moves sideways, so the arm passes
over the other bricks.

### Seeing the bricks: `--see`

```bash
ros2 launch lynxmotion_al5d_description sim.launch.py camera_update_rate:=5.0   # in another terminal
module11-pycram command --real --see
```

With `--see` the bricks come from the overhead camera (`/lynxmotion_al5d/external_vision/image_raw`,
25 cm above the table, looking down) instead of Gazebo's pose topics. Before each command the arm
parks out of the camera's view (`ParkAction`: the home position turned 80 degrees aside) and
`perception.py` looks: the pixels in the hue and saturation range of red, green or blue form blobs
(the wooden table stays outside these ranges), `cv2.minAreaRect` gives each blob's centre and the
direction of its long side, and the camera's pinhole model turns the centre into a point on the
table. Measured against Gazebo's poses (35 bricks at random places and angles, some on stacks), a
brick is found 0.4 mm and 0.1 degrees off on average, 0.7 mm and 0.8 degrees at most.

The camera sees only the top brick of a stack, so the program keeps a *belief state*, as CRAM does:
the bricks it believes are on the table. A brick the arm has put somewhere is believed to be there,
and every look corrects the belief: a brick seen elsewhere has moved, a brick that should be visible
but is not seen is gone, an unknown one is added (`green2` if there is a green one already), and a
brick whose support has gone falls onto what is left under it. What changed is printed, for example
`(seen: red has moved to (-50, 220) mm)`.

* The camera publishes once a second by default; at 5 Hz (`camera_update_rate:=5.0`) each look takes
  about a second less.
* The camera sees about 33 x 25 cm of the table around (0, 170) mm. A brick outside stays in the
  belief where it was last seen.
* Bricks are told apart by colour and place only. A stack built while the program was not running
  looks like a single brick on the table: the size of a blob changes too little with its height.
* A brick that does not lie flat (seen narrower than 40 % of its length) is refused.

### When a transport goes wrong

Every `TransportAction` checks what it did, and a failure is a `PlanFailure` that the command
handles as CRAM's `with-failure-handling` and `retry` would: look again, then try again from where
the brick is now.

| Check | Failure (`action_designators.py`) | What the command does then |
|---|---|---|
| after the grasp: is there a brick between the fingers? | `GraspFailed` | looks again; if the brick has not moved it grasps 6 mm further along it, then 6 mm the other way |
| over the destination: is it still held? | `BrickSlipped` | looks again and picks it up where it fell |
| after the place: is the brick where it was put? | `BrickMisplaced` | looks again and carries it from where it is |
| after the place: is the stack under it still there? | `TowerFell` | looks again and plans the whole command anew (once) |

A transport is tried three times at most (`ATTEMPTS` in `commands.py`); then `GaveUp` ends the
command with the reason of the last attempt. A brick grasped off its centre is put down with the same
offset, the other way round when the wrist holds it turned by 180 degrees at the destination
(`gripper_turn`), so that its centre still ends at the planned place.

Whether the gripper holds a brick (`holding_brick` in `process_modules.py`): in Gazebo the gripper is
closed to 15 mm, so a brick (15.8 mm) holds the two fingers 0.4 mm short of where they were sent;
`holding_brick` compares the measured finger joints with the command. In the world model it asks
whether a brick is attached to the gripper. The real AL5D does not report where its fingers are, so
there the check always believes the brick is held.

To see the recovery, move a brick while the arm is on its way to it (in a third terminal):

```bash
module11-pycram command --real --see --say setup --say "move red to 0 215"
ros2 service call /lynxmotion_al5d/red/teleport_absolute lynxmotion_al5d_description/srv/TeleportAbsolute \
  "{pose: {position: {x: -0.06, y: 0.215, z: 0.001}, orientation: {yaw: 1.5708}}}"
```

The grasp closes on nothing, the program prints `nothing in the gripper after the grasp at (-60,
160) mm: looking again (attempt 2 of 3)`, sees red at (-60, 215) mm and takes it from there.

## Files

| Lisp (`cram_lynxmotion_al5d_tutorials/src`) | Python (`module11_pycram/`) | Contents |
|---|---|---|
| `package.lisp`, `misc.lisp` | `robot.py` | the AL5D in PyCRAM's world, its robot description, `HOME`, bricks |
| `robot-control.lisp` | `robot_control.py`, `kinematics.py` | wrist pose to joint angles (module 4's inverse kinematics) |
| `joint-states.lisp`, `position-publisher.lisp` | `joint_states.py` | joint-state fluent, joint commands, wait until arrived |
| `motion-designators.lisp` | `motion_designators.py` | `MovingMotion`, `GraspingMotion` |
| `process-modules.lisp`, `selecting-process-modules.lisp` | `process_modules.py` | simulated and real process modules, `AL5DManager` |
| `location-designators.lisp` | `location_designators.py` | `DemoLocation`: the 13 steps of the demo; `FreeLocation`: a free place on the table |
| `action-designators.lisp`, `high-level-plans.lisp` | `action_designators.py` | approach, pick, place, pick and place, transport, go home, park, demo; the failures of a transport |
| (plan language) | `plans.py` | sequences, next solution on failure, monitors, the plan tree |
| | `pick_and_place.py` | the command-line program |
| | `commands.py` | commands in words: sentences to designators, bricks in Gazebo or the world model, the belief state, retries |
| | `perception.py` | the overhead camera: bricks found by colour, pixels to table points, the belief update |

## Walk-through

Run these in `python` after setting up the shell.

### 1. The world

```python
from module11_pycram.robot import make_world, spawn_brick
world, robot = make_world()                 # make_world(gui=True) for the window
brick = spawn_brick(-0.06, 0.175, theta=1.5708)    # metres and radians
```

PyCRAM always keeps a world model. Plans read the robot's state from it; with `simulated_robot`
they also act in it. `make_world` loads the URDF of `lynxmotion_al5d_description` and registers
the *robot description*: which links form the arm and the gripper, and the named joint states
(park, gripper open and closed).

### 2. Motion designators and process modules

```python
from pycram.process_module import simulated_robot, real_robot
from module11_pycram.motion_designators import MovingMotion, GraspingMotion
from module11_pycram.robot_control import wrist_pose

with simulated_robot:
    MovingMotion(wrist_pose(0.0, 0.2, 0.1)).perform()   # gripper pointing down (pitch pi)
    GraspingMotion(0.02).perform()
```

A motion designator says *what* (move the wrist there); `perform()` hands it to the process
module of the current robot, which decides *how*. `with simulated_robot:` chooses
`AL5DNavigation` (moves the world model); `with real_robot:` chooses `AL5DNavigationReal` (Gazebo
or the arm). That choice is what `selecting-process-modules.lisp` made with Prolog rules.

### 3. Action designators

```python
from module11_pycram.action_designators import PickAndPlaceAction, brick_pose

plan = PickAndPlaceAction.description(brick_pose(-0.06, 0.175, theta=1.5708),
                                      brick_pose(0.06, 0.175))
with simulated_robot:
    plan.perform()
```

`PickAction.plan()` is the Lisp `pick`: open, approach, go down, close, lift. In the world model
there is no physics: closing the gripper *attaches* what lies between the fingers, opening
releases it.

### 4. Plans and failures

```python
from module11_pycram import plans
from module11_pycram.action_designators import PickAction

plans.print_plan(plan)                      # every node with its status

far, near = brick_pose(0.0, 0.4), brick_pose(0.06, 0.175, theta=1.5708)
with simulated_robot:
    plans.perform_next_solution(PickAction.description([far, near]))
```

A description may list several values. Each time its node is performed it resolves to the
next combination, so `perform_next_solution` is the CRAM pattern `with-failure-handling` +
`next-solution` + `retry`: the far brick fails with `PoseUnreachable` (a `PlanFailure`), the
near one is picked.

`plans.interruptible_demo(stop)` puts the demo under a `MonitorPlan`: when the fluent `stop`
becomes true, the remaining motions are skipped (`pursue` in Lisp).

### 5. Location designators

```python
from module11_pycram.location_designators import DemoLocation
DemoLocation(2).ground()                    # the first pose (reference)
list(DemoLocation(2))                       # all 26 poses (next-solution)
```

### 6. Fluents

`joint_states.ArmInterface` keeps the arm's joint states in a `Fluent`. `move_joints` publishes
a command and waits on a second fluent that is true once the joint states match it, where the
Lisp version slept three seconds.

## Exercises

1. Write `StackAction(source_a, source_b, destination)`: put the second brick on the first (a
   brick is 9.6 mm high, so the second grasp is that much higher).
2. Make `PickAction` fail with a `PlanFailure` of its own when the gripper closes on nothing (no
   object attached), and recover by trying the brick turned by 90 degrees:
   `PickAction.description([brick_pose(x, y, theta=t), brick_pose(x, y, theta=t + pi / 2)])`
   with `perform_next_solution`.
3. Monitor the demo with a fluent that becomes true when a brick appears in a forbidden area,
   and go home when it fires.
4. Give `DemoLocation` a validator: leave out the poses `compute_joint_angles` rejects, and print
   how many were dropped at the Lisp slide height of 0.216 m.
5. Run `pick-and-place --real` with Gazebo and compare the joint states the world model received
   with the commands (the `there` fluent in `joint_states.py`).

## Things to know

* **TryInOrder.** PyCRAM's `TryInOrderPlan` performs every child and succeeds if one did; the
  Lisp `try-in-order` stopped at the first success. Use the next solution for alternatives.
* **RepeatPlan and actions.** A repeat performs the same action node again, and the node then
  resolves to its *next* solution: with a single solution the second round fails with
  `StopIteration`. Build repetitions of actions in Python (`plans.shuttle_plan`).
* **Slide height.** The Lisp demo slid the gripper at a wrist height of 0.216 m, where pointing
  straight down needs Joint4 slightly past its limit; the Lisp inverse kinematics did not check
  limits. The demo here slides at 0.210 m (`SLIDE_Z`).
* **Gripper tolerance.** The gripper's whole range is 32 mm, so "arrived" uses 1 mm for it and
  0.02 rad for the arm joints.
* **The demo never takes the brick, except in Gazebo.** As in Lisp, the gripper closes after steps 1
  and 7, both times 5 cm above the brick. If there is a brick at (0, 187) mm in Gazebo, the closed
  fingers (15 mm) are pushed over it (15.8 mm) in step 2 and carry it until they open in step 4: it
  falls about 12 cm to the side. The world model has no physics, so its brick stays where it was.

## Tests

```bash
cd ~/cram/ros_ws/src/coro_examples/module11_pycram && python -m pytest
```

136 tests in about six minutes: kinematics, designators, actions and plans in a headless world model,
the sentences of `command`, their plans and their recovery from failures, the camera model, brick
detection on a saved camera image (`tests/data/`) and the belief state, the real process module against
a fake arm on the ROS 2 topics, and `--real` with real bricks in a headless Gazebo
(`tests/test_gazebo.py`: carrying, building a tower with and without `--see`, and a missed grasp, a
slipped brick and a fallen tower made by teleporting bricks while the arm moves). `-k "not gazebo"`
leaves Gazebo out, then it takes seconds. The Gazebo tests run in ROS domain 58 and a Gazebo
partition of their own; `PYCRAM_TEST_DOMAIN=66` picks another domain.
Without PyCRAM only the kinematics tests are collected.

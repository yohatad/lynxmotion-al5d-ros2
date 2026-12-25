# Module 11: Task-level robot programming with CoraPlex

This tutorial controls the Lynxmotion AL5D arm with **CoraPlex**, the planning framework of the
[cognitive_robot_abstract_machine](https://github.com/cram2/cognitive_robot_abstract_machine)
monorepo. It replaces the ROS 1 tutorial written in Common Lisp for the original CRAM
(`cram_lynxmotion_al5d_tutorials`): the Lisp CRAM repository is archived, and its successor is a
Python rewrite for ROS 2 Jazzy. The ideas are the same (designators, plans, process modules), the
language and the API are not.

Version used: CRAM 26.11.0, commit `c33fca0` (pinned in `docker/Dockerfile.cram`).

<p align="center">
  <img src="media/coraplex.gif" width="800"
       alt="The pick and place in CoraPlex's world in RViz, with the Gazebo arm doing the same next to it">
  <br>
  <em><code>module11-pick-and-place --simulator --rviz</code>: each step runs first in CoraPlex's
  world (left, in RViz), then the Gazebo arm follows it (right)</em>
</p>

## What you learn

1. **Designators**: describe *what* the robot should do (`PickAction(x, y, z)`), and let the
   framework decide *how* at run time.
2. **Motions and actions**: a motion is the lowest level and builds one goal for the motion
   controller; an action builds a plan out of motions and other actions.
3. **Plans**: combine actions with `sequential`, `parallel`, `repeat`, ...; the plan can be inspected
   before it runs.
4. **A world model**: plans run on a model of the robot (loaded from the course's URDF), so you can
   develop without any simulator, then show the same steps in Gazebo.
5. **Kinematics matter**: a pose is only a goal if the arm can reach it within its joint limits.

## From Lisp CRAM to CoraPlex

| Lisp tutorial | This module |
|---|---|
| `(a motion (type moving) (destination ?pose))` | `MoveWristAction(x, y, z, pitch, roll)`, one joint goal (`motions.joint_goal`) |
| `(a motion (type grasping) (distance ?d))` | `SetGripperDistanceAction(distance)` |
| `(an action (type approaching) (at ?pose))` | `ApproachAction(x, y, z, phi)` |
| `(an action (type picking) (from ?pose))` | `PickAction(x, y, z, phi)` |
| `(an action (type placing) (to ?pose))` | `PlaceAction(x, y, z, phi)` |
| `(an action (type picking-and-placing) ...)` | `PickAndPlaceAction(...)` |
| `(an action (type demoing))` | `DemoAction()` |
| process module `lynxmotion_al5d_navigation` publishing to ROS 1 | the world model runs the plan; `ros2_bridge.ArmMirror` forwards it to Gazebo |
| joint-state fluents | `al5d.joint_positions(world)` |

## Files

```
module11/kinematics.py   inverse and forward kinematics of the arm (Python port of module 4)
module11/al5d.py         load the AL5D into a CoraPlex world, make the robot and the plan context
module11/motions.py      the joint goal every action is made of, with its tolerance
module11/actions.py      the action designators and their plans
module11/ros2_bridge.py  send the steps to the Gazebo simulator and wait for the arm
module11/pick_and_place.py  command-line program
tests/                   kinematics, actions and bridge tests
```

## Running it

CoraPlex is large, so it is installed separately. With the Setup Guide's installation, after
`rpp-install-coraplex`:

```bash
coraplex                              # turn on CoraPlex in this terminal
module11-pick-and-place               # pick and place in the CoraPlex world
module11-pick-and-place --simulator   # the same in Gazebo, if sim.launch.py is running
```

From the repository, in its own Docker image:

```bash
docker compose build rpp
docker compose --profile cram build cram          # about 30 minutes, several GB
docker compose --profile cram run --rm cram test       # module 11 tests
docker compose --profile cram run --rm cram tutorial   # pick and place in the CoraPlex world
```

With the Gazebo simulator running (in another terminal:
`docker compose --profile cram run --rm cram sim`), show the same plan on the simulated arm:

```bash
docker compose --profile cram run --rm cram tutorial --simulator
```

Options: `--source X Y Z`, `--destination X Y Z` (millimetres), `--source-phi`, `--destination-phi`
(brick orientation, degrees).

To watch the plan in RViz2, add `--rviz`: the CoraPlex world is published on `/tf` and as the
`MarkerArray` `/semworld/viz_marker`, and the steps run one at a time with a pause (`--delay`,
0.5 s by default). In `rviz2` set the fixed frame to `lynxmotion_al5d/world`, add a MarkerArray
display on that topic and set its durability to Transient Local.

## Walk-through

### 1. A world with the AL5D

```python
from module11.al5d import make_arm, joint_positions, run

world, robot = make_arm()                # parses the URDF of lynxmotion_al5d_description
print(joint_positions(world))            # all zeros: the arm in its model's zero configuration
```

`make_arm()` returns the world and the robot annotation every plan runs on.

### 2. Run a motion

```python
from module11.actions import MoveWristAction

run(MoveWristAction(0, 200, 150), world, robot)
print(joint_positions(world))
```

`MoveWristAction` converts the wrist position into joint angles with the inverse kinematics and
asks the motion controller to move the five joints there.

### 3. Compose a plan

```python
from cramph.composites import Sequence
from module11.actions import PickAction, PlaceAction

plan = Sequence(nodes=[PickAction(-60, 175, 0, phi=90), PlaceAction(60, 175, 0)])
run(plan, world, robot)
```

A plan is a statechart: `Sequence`, `Parallel`, `TryInOrder` and `TryAll` (from
`cramph.composites`) hold actions and other composites. `PickAction` is itself a sequential
action: open the gripper, approach, lower, close, rise. Look at `PickAction(...).steps()` to see
the five steps it consists of.

### 4. Write your own action

An action is a small dataclass. A *goal action* reaches one goal and creates it in
`create_goal()`; `MoveWristAction` is the inverse kinematics plus one joint goal. A *sequential
action* creates its steps in `create_steps()`. Every joint goal (`motions.joint_goal`) has a
tolerance: a joint is "reached" once it is that close. CoraPlex accepts any tolerance, but for the
gripper, whose whole range is 0.032 m, a coarse one such as 0.01 stops a request for 15 mm after
7 mm. Change `DEFAULT_TOLERANCE` in `motions.py` to 0.01 and watch the gripper test fail.

### 5. Show it in Gazebo

`ros2_bridge.run_mirrored` runs the steps one at a time and, after each, sends the joint values to
`/lynxmotion_al5d/joints_positions/commands`, then waits for `/lynxmotion_al5d/joint_states` to
report the arm there. This is what the process module of the Lisp tutorial did.

## Exercises

1. Add `ReturnHomeAction`, which moves the arm to the pose of the home configuration of module 4.
2. Make `PickAction` fail with a clear message when the brick is outside the working envelope, and
   write the test.
3. Stack two bricks: a `StackAction` that picks from two places and puts the second on the first
   (grasp height 5 mm, brick height 9.6 mm).
4. Use `parallel` to open the gripper while the arm approaches. Does the order of the steps still
   hold? Why does `steps()` not describe a parallel plan?
5. Replace the inverse kinematics of `kinematics.py` by one computed numerically (for example
   with the world model's Jacobian) and compare the joint angles with the closed-form ones.

## Things to know

* **Joint limits.** The gripper cannot point straight down when the wrist is higher than about 200 mm:
  the wrist pitch would exceed its limit of 90 degrees. `inverse_kinematics` raises `UnreachablePose`
  with the joint and the angle it would need.
* **Brick orientation.** The gripper roll is the negative of the brick orientation `phi`, as in the
  commands the module 4 program sends.
* **Plan building and execution are separate.** CoraPlex compiles the whole statechart first, then
  runs it, and each action computes its joint targets when it joins the statechart. A step in the
  middle of a plan therefore cannot read the robot state to decide what to do next; run the steps
  separately (as `run_mirrored` does) when you need that.
* **No grasp physics.** The CoraPlex world is a kinematic model: it has no bricks. The Gazebo
  simulator does hold a brick between the fingers; `GRIPPER_LENGTH` (121 mm) is the length of its
  gripper, like the `EFFECTOR` of module 4's `robot_simulator_config.txt`.
* **Parser requirement.** CoraPlex requires an explicit `<axis>` on every moving joint. The URDF of
  `lynxmotion_al5d_description` now states the axis of `right_finger_joint`, which previously
  relied on the URDF default.

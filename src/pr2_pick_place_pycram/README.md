# pr2_pick_place_pycram: the PR2 bottle exercises with PyCRAM

The four bottle exercises of the CRAM pick-and-place tutorial (Common Lisp,
`move-bottle-exercise-1` to `-4`) written with **PyCRAM** on ROS 2 Jazzy. The PR2 looks for a
bottle on the dining table of the apartment, picks it up and puts it on the kitchen island,
recovering from failures on the way.

| Exercise | What it adds |
|---|---|
| 1 | not seen: look left and right; still not seen: search from two other base poses; every grasp with the right arm, then the left arm |
| 2 | the arm on the bottle's side of the robot (`get_preferred_arm`) |
| 3 | the search also changes the torso height (`find_object2`) |
| 4 | look down, detect, pick from the top, put the bottle into the island's sink |

## Setting up the shell

As for module 11 with PyCRAM (`coro_examples/module11_pycram/README.md`), then once:

```bash
uv pip install -e ~/cram/ros_ws/src/pr2_pick_place_pycram
```

## Running it

```bash
pr2-pick-place-pycram 1                 # exercise 1 at its default bottle pose
pr2-pick-place-pycram 2 --bottle 4.85 3.5 0.727
pr2-pick-place-pycram 3 --gui           # PyBullet's window
```

The program prints the recovery messages of the Lisp version ("Perception error happened!
Turning head.", "Grasping failed with right arm and front grasp", ...) and where the bottle ended
up.

## Files

| File | Contents |
|---|---|
| `world.py` | the apartment and the PR2 that PyCRAM ships, `spawn_bottle` |
| `poses.py` | the named poses of the Lisp file, moved to the apartment, and the bottle poses of the exercises |
| `plans.py` | the robot's basic actions, `find_object`, `find_object2`, `find_from_base_poses`, `get_preferred_arm`, `pick_up_object`, `deliver`, the four exercises |
| `__main__.py` | the command line |

## Walk-through

```python
from pycram.process_module import simulated_robot
from pr2_pick_place_pycram import plans, poses
from pr2_pick_place_pycram.world import make_world, spawn_bottle

world, robot = make_world()
bottle = spawn_bottle(poses.EXERCISE_BOTTLE_POSES[2])
with simulated_robot:
    plans.go_near_table_torso_up_and_park()
    plans.find_object(robot)                                  # look until seen
    arm = plans.pick_up_object(robot, bottle, plans.get_preferred_arm(robot, bottle))
    plans.deliver(robot, bottle, arm)
```

The actions are PyCRAM's own: `NavigateActionDescription`, `LookAtActionDescription`,
`DetectActionDescription`, `PickUpActionDescription`, `PlaceActionDescription`, ... Each Lisp
`handle-failure` block is a `try` / `except` around them, and its `retry` the next pass of a loop:

* `find_object` catches `PerceptionObjectNotFound` and turns the head;
* `find_object2` catches `ObjectNowhereToBeFound` and changes the torso height;
* `find_from_base_poses` catches it and drives to the next base pose;
* `pick_up_object` catches the manipulation failures (`IKError`, `ObjectUnreachable`, ...),
  parks the arms and tries the next grasp, then the other arm.

## Exercises

1. Exercise 5: after placing, check with a detection from the counter that the bottle is on the
   island, and try again from the other side of the island if it is not.
2. Put the four exercises into one plan: a `SequentialPlan` of `CodePlan`s, and print its tree.
3. Give `find_object` a fourth look direction (straight ahead) and measure with
   `test_nowhere_to_be_found` how many head turns the search then needs.

## Things to know

* **The world.** The Lisp exercises ran in the IAI kitchen; the poses are moved to the apartment
  PyCRAM ships (`poses.py` lists them). PyCRAM's ontology has no bottle, so the bottle is a
  `Milk`, a drink container.
* **Detection** is performed with `resolve()`: as a plan node, a detection returns None in this
  PyCRAM version. When nothing is seen it returns an empty list, so `detect` raises
  `PerceptionObjectNotFound` itself, as the Lisp perception did.
* **Placing after a side grasp.** The bottle is round, so `deliver` turns it about its axis
  until the gripper points the way the robot faces. Unturned, the arm would have to reach over
  the island sideways, which it cannot.
* **One exercise per program.** After a whole exercise (grasp, carry, release), PyCRAM no longer
  detects objects in that world model; start a new program for the next exercise.

## Tests

```bash
cd ~/cram/ros_ws/src/pr2_pick_place_pycram && python -m pytest
```

7 tests in about 40 seconds: the four exercises (each as its own program), the head turns and
base poses when the bottle is nowhere to be seen, the torso heights, and the choice of arm.

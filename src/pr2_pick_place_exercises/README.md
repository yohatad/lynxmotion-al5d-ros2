# pr2_pick_place_exercises: PR2 bottle exercises on CoraPlex

Port of the four bottle exercises of the CRAM pick-and-place tutorial (Common Lisp,
`move-bottle-exercise-1` to `-4`) to CoraPlex, the Python successor of CRAM
(`cram2/cognitive_robot_abstract_machine`, release 26.11.0 like module 11). The PR2 finds a bottle
on the dining table, picks it up and puts it on the kitchen island, in CoraPlex's kinematic
apartment world.

| Exercise | What it adds |
|---|---|
| 1 | if the bottle is not seen, look left and right; if still not seen, search from other base poses; right arm, every grasp, then the other arm |
| 2 | the arm on the bottle's side of the robot (`get_preferred_arm`) |
| 3 | the search also changes the torso height (`find_object2`) |
| 4 | look down, detect, pick from the top, put the bottle into the island's sink |

At their default bottle poses, exercise 1 sees the bottle only when looking left, and its right
arm cannot reach it, so the left arm picks it up; the bottle of exercise 2 stands to the robot's
right and that of exercise 3 to its left.

## Running

```bash
source ~/cram/venv/bin/activate       # CoraPlex Python environment (ROS sourced by .bashrc)
uv pip install -e ~/cram/ros_ws/src/pr2_pick_place_exercises     # once
python -m pr2_pick_place_exercises 1                  # exercise 1 at its default bottle pose
python -m pr2_pick_place_exercises 2 --bottle 4.85 3.5 0.727
```

The program prints the recovery messages of the Lisp version ("Perception error happened!
Turning head.", ...) and, at the end, every step it took.

Tests: `cd ~/cram/ros_ws/src/pr2_pick_place_exercises && python -m pytest`
(`test_recovery.py`: the failure handling against a scripted robot, in seconds;
`test_exercises.py`: the four exercises in the world model, slow).

## Files

| File | Contents |
|---|---|
| `world.py` | the apartment with the PR2 (`coraplex.testing.setup_world`), `DrinkBottle`, `spawn_bottle` |
| `poses.py` | the named poses of the Lisp file, moved to the apartment, and the exercise bottle poses |
| `plans.py` | `Session` (one method per Lisp action), `find_object`, `find_object2`, `get_preferred_arm`, `pick_up_object`, the four exercises |
| `__main__.py` | command line |

## Differences from the Lisp version

* **World.** The CRAM bullet world had the IAI kitchen; CoraPlex has no copy of it with the same
  coordinates, so the poses are moved to the apartment CoraPlex is tested in (table in Lisp = the
  dining table; counter in Lisp = the kitchen island). The look targets are unchanged: they are
  relative to the robot.
* **Torso.** `(moving-torso (joint-angle 0.3))` becomes the PR2's `HIGH` torso state; the
  0.1 / 0.2 m heights tried by `find-object2` become `LOW` / `MID`.
* **Grasps.** A CoraPlex grasp is a pose in the bottle's frame whose x-axis is the direction the
  gripper approaches along. The Lisp grasps `:left-side :right-side :front :back` become four such
  poses at the widest part of the bottle (`GRASP_YAWS` in `plans.py`), and the top grasp of
  exercise 4 a pose just below the cap, pointing down.
* **Placing.** The bottle is round, so after a side grasp `Session.place` puts it down turned
  about its axis such that the gripper points the way the robot faces. With the gripper pointing
  sideways, the arm cannot reach the top of the island.
* **Top grasp.** The Lisp version needed an extra `(object-type-grasp :bottle :top)` rule in
  `cram_knowrob_pick_place` before placing accepted a top grasp. CoraPlex measures the placing
  grasp from how the bottle is held, so nothing is added. Held from the top, the bottle cannot be
  lifted high enough to stand on the island (0.95 m), so exercise 4 puts it into the island's
  sink instead.
* **Arms.** `:left` / `:right` are the strings `'LEFT'` / `'RIGHT'`; `Session.arm` turns them into
  the PR2's `left_arm` / `right_arm`.
* **Failures.** Each step runs as a plan of its own and a failed plan raises `PlanFailure`, so the
  Lisp `handle-failure` blocks become `try` / `except`. A failed detection is reported as
  `ObjectNotDetected` (`perception-object-not-found`).
* **Perception.** CoraPlex's simulated perception sees an object only when it is within 3 m of
  the robot's base and visible to the head camera, so looking in the wrong direction fails as in
  the bullet world.
* **Bottle mesh.** `Static_CokeBottle.stl` of `iai_objects`, from the CoraPlex ROS workspace
  `~/cram/cram_ws`, which must therefore be sourced (`.bashrc` does it).

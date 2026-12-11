# cram_beginner_tutorial_pycram: the CRAM beginner tutorial with PyCRAM

The CRAM beginner tutorial (turtlesim, Common Lisp, ROS 1) written with **PyCRAM** on ROS 2
Jazzy: motion designators, process modules, fluents and plans. Each Lisp file has a Python
module of the same role.

The turtle exists twice. `with real_robot:` drives turtlesim; `with simulated_robot:` drives
PyCRAM's TurtleBot in the world model, at the same coordinates. The plans are the same.

## Setting up the shell

As for module 11 with PyCRAM (`coro_examples/module11_pycram/README.md`), then once:

```bash
uv pip install -e ~/cram/ros_ws/src/cram_tutorials/cram_beginner_tutorial_pycram
```

The TurtleBot's meshes come from `ros-jazzy-turtlebot3-description` (apt).

## Running it

```bash
ros2 run turtlesim turtlesim_node &          # another terminal
turtle-tutorial-pycram move 8 8
turtle-tutorial-pycram pen 255 0 0 3 0       # r g b width off
turtle-tutorial-pycram square 2
turtle-tutorial-pycram drive 1.0 0.5         # m/s, rad/s, for one second
turtle-tutorial-pycram circles               # until the turtle leaves the box 3..8 m
turtle-tutorial-pycram square 2 --sim --gui  # the TurtleBot in PyBullet's window instead
```

## Files

| Lisp | Python (`cram_beginner_tutorial_pycram/`) | Contents |
|---|---|---|
| `control-turtlesim.lisp` | `control_turtlesim.py` | pose and colour fluents, `send_vel_cmd`, `call_set_pen` |
| `motion-designators.lisp` | `motion_designators.py` | `DrivingMotion`, `MovingMotion`, `SettingPenMotion` |
| `process-modules.lisp` | `process_modules.py` | navigation and pen control, simulated and real; `make_world` |
| `simple-plans.lisp` | `simple_plans.py` | `move_to` (drive until a fluent says reached), square, circles under a monitor |
| | `turtle_tutorial.py` | the command-line program |

## Walk-through

```python
from pycram.process_module import real_robot, simulated_robot
from cram_beginner_tutorial_pycram.process_modules import make_world
from cram_beginner_tutorial_pycram.motion_designators import DrivingMotion, MovingMotion
from cram_beginner_tutorial_pycram import simple_plans

world, robot = make_world()
with real_robot:                          # turtlesim must run
    MovingMotion((8.0, 8.0)).perform()
with simulated_robot:
    simple_plans.square_plan(2.0).perform()
```

* **Motion designators** are dataclasses. Their defaults do what the second and third Lisp
  grounding rules did: `DrivingMotion(speed=1.0)` drives straight, `SettingPenMotion(off=1)`
  lifts the pen.
* **Process modules**: `TurtleManager` gives the navigation and the pen-control process module
  for the execution type. The real navigation calls the plan `move_to`, as the Lisp process
  module did.
* **Fluents**: `Turtle.pose` holds the latest pose. `reached_fluent` derives a fluent from it
  that is true within 10 cm of the goal, and `move_to` drives until it is.
* **Monitors**: `circles_until(stop)` repeats a driving motion under a `MonitorPlan`, which
  skips the remaining ones once the fluent `stop` is true (`pursue` in Lisp).

## Exercises

1. `triangle_plan(size)`, then a plan that draws a house: a square and a triangle, with the pen
   off between them.
2. Make `move_to` fail with `GoalNotReached` when the goal is outside turtlesim's window
   (0 to 11 m), before driving.
3. Use the colour fluent: drive straight until the turtle is on a red line, under a monitor.

## Things to know

* **Monitors need time.** A monitor checks its fluent every 0.1 s, and in the world model a
  motion takes no time: without `ProcessModule.execution_delay` (0.2 s with `--sim`) all motions
  are done before it notices.
* **One turtlesim.** Two turtlesim nodes both publish `/turtle1/pose` and the turtle seems to
  jump. `ros2 run` starts turtlesim_node as a child process; stopping `ros2 run` alone can leave
  it running (`pgrep -x turtlesim_node`).

## Tests

```bash
cd ~/cram/ros_ws/src/cram_tutorials/cram_beginner_tutorial_pycram && python -m pytest
```

7 tests in about 10 seconds: the designators and plans in the world model, and moving, the pen
and driving on a turtlesim started without a window.

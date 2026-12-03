# cram_my_beginner_tutorial: designators, process modules and fluents on turtlesim

Python port of the CRAM beginner tutorial (Common Lisp, ROS 1). The Lisp CRAM is archived;
its successor CoraPlex runs designators only as motions of a robot model, which turtlesim does
not have, so this tutorial keeps the CRAM ideas in plain Python on rclpy. Module 11 and the PR2
exercises use CoraPlex itself.

| Lisp file | Python module | Contents |
|---|---|---|
| `control-turtlesim.lisp` | `control_turtlesim.py` | pose and colour fluents, `send_vel_cmd`, `call_set_pen` |
| `motion-designators.lisp` | `motion_designators.py` | `a_motion(...)`, grounding rules, `reference()` |
| `process-modules.lisp` | `process_modules.py` | navigation and pen process modules, `pm_execute`, `drive`, `move`, `set_pen` |
| `simple-plans.lisp` | `simple_plans.py` | `move_to_dq` with `pursue` and a reached-fluent |
| (`make-fluent`, `wait-for`) | `fluent.py` | `Fluent`, `derive`, `wait_for` |
| (`start-ros-node`) | `runtime.py` | ROS node in a background thread, `start()` / `stop()` |

## Running

```bash
cd ~/cram/ros_ws && colcon build --packages-select cram_my_beginner_tutorial && source install/setup.bash
ros2 run turtlesim turtlesim_node &
ros2 run cram_my_beginner_tutorial turtle_tutorial move 8 8
ros2 run cram_my_beginner_tutorial turtle_tutorial pen 255 0 0 3 0
ros2 run cram_my_beginner_tutorial turtle_tutorial square 2
ros2 run cram_my_beginner_tutorial turtle_tutorial drive 1.0 0.5
```

Interactively (the Lisp REPL workflow):

```python
from cram_my_beginner_tutorial.runtime import start
from cram_my_beginner_tutorial.motion_designators import a_motion, reference
from cram_my_beginner_tutorial.process_modules import (
    TurtlesimNavigation, process_modules_running, pm_execute)

turtle = start('turtle1')
reference(a_motion(type='driving', speed=1.0, angle=0.5))   # ('drive', TurtleMotion(...))
with process_modules_running(TurtlesimNavigation(turtle)):
    pm_execute('turtlesim-navigation', a_motion(type='moving', goal=(2, 2)))
```

Tests: `~/run_tests.sh cram_my_beginner_tutorial` (grounding, fluents and `pursue` without ROS;
driving, moving and the pen against an offscreen turtlesim).

Two changes compared with the Lisp version:

* its navigation process module called `move-to`, but the plan is defined as `move-to-dq`, so a
  `moving` designator failed; here it calls `move_to_dq`;
* `move_to_dq` slows down near the goal (at most twice the distance, in m/s) instead of always
  driving at 3 m/s. At full speed a late pose message lets the turtle drive past the 0.1 m
  circle, and on a busy computer it can keep overshooting until the 60 s timeout.

# TODO

## The physical AL5D

- [ ] PyCRAM (`module11-pycram ... --real`) on the physical arm, once a driver listens on
      `/lynxmotion_al5d/joints_positions/commands`. On Gazebo it is tested with bricks
      (`src/coro_examples/module11_pycram/tests/test_gazebo.py`).
- [ ] Module 4 on the physical arm: since `move()` checks the range of the joints, it stops with a
      message where it used to send the servos a pulse they cannot follow (more than 2 degrees too
      far). Check on the arm that no pose is refused that it can reach.

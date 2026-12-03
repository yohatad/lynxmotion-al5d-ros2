# TODO

## module11_pycram on Gazebo

The tests run the plans in PyCRAM's world model and against a fake arm. On Gazebo, only
`module11-pycram pick-and-place --real` has been run, without a brick in Gazebo. Still to check,
with `ros2 launch lynxmotion_al5d_description sim.launch.py headless:=true` running:

- [ ] Holding a brick: spawn one at the pick position
      (`ros2 run lynxmotion_al5d_description spawn_brick -c red -x -0.06 -y 0.175`), run
      `module11-pycram pick-and-place --real` and check that the gripper holds it while lifting
      and that it ends at the destination (`/lynxmotion_al5d/<name>/pose`).
- [ ] The demo: `module11-pycram demo --real` (178 motions, gripper up and sideways, close to the
      joint limits).
- [ ] The shuttle: `module11-pycram shuttle --real` (40 motions).
- [ ] The physical AL5D, once a driver listens on `/lynxmotion_al5d/joints_positions/commands`.

## Joint limits: the model allows more than the real servos

- [ ] Reject poses outside the servo range in module 4. `computeServoPositions`
      (`src/coro_examples/module4/src/lynxmotionUtilities.cpp`) always returns `true`, and the
      simulator branch of `setJointAngles` does not call it, so neither path checks the range.
      The range depends on each robot's `HOME` and `DEGREE` (`data/robot_N_config.txt`) and the
      pulse range of the servo controller (about 500 to 2500 us). For robot 1, the base reaches
      about -98 to +102 degrees and the wrist roll about -103 to +97, while the model
      (`lynxmotion_al5d.xacro`) allows +-180 for both. So Gazebo accepts poses that the real arm
      cannot reach; there the servo stops at its end. Already so in the ROS 1 version.

## Docker images not built yet

- [ ] `pycram` (`docker/Dockerfile.pycram`): build it and run `docker compose --profile pycram run --rm pycram test`.
- [ ] `cram` with the pinned ROS workspace (`docker/Dockerfile.cram` now runs `scripts/setup_cram_ws.py`):
      build it and run `docker compose --profile cram run --rm cram test`.

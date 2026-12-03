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

## Docker images not built yet

- [ ] `pycram` (`docker/Dockerfile.pycram`): build it and run `docker compose --profile pycram run --rm pycram test`.
- [ ] `cram` with the pinned ROS workspace (`docker/Dockerfile.cram` now runs `scripts/setup_cram_ws.py`):
      build it and run `docker compose --profile cram run --rm cram test`.

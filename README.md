# Lynxmotion AL5D and iRobot Create 2 on ROS 2 Jazzy

<p align="center">
  <img src="docs/media/stacking.gif" width="640"
       alt="The simulated AL5D arm stacks a green and a blue brick on a red one">
  <br>
  <em>The simulated arm doing <code>stack red green blue</code>, typed as a sentence
  (see <a href="#cram-task-level-robot-programming">CRAM</a>)</em>
</p>

Simulation, example programs and tutorials for the Lynxmotion AL5D arm and the iRobot Create 2,
on ROS 2 Jazzy and Gazebo Harmonic, packaged in one Docker image. The tutorials include CRAM, a
framework for programming robots at the level of tasks (see
[CRAM: task-level robot programming](#cram-task-level-robot-programming)).

## The robots

### Lynxmotion AL5D (PLTW version)

<table>
  <tr><th></th><th>In Gazebo</th><th>Real robot</th></tr>
  <tr>
    <td><b>The arm</b></td>
    <td><img src="docs/media/gazebo_table.png" width="360" alt="The simulated AL5D on its wooden table, holding a red brick"></td>
    <td><img src="docs/media/real_al5d.jpg" width="360" alt="The real AL5D arm"></td>
  </tr>
  <tr>
    <td><b>Pick and place</b></td>
    <td><img src="docs/media/stacking.gif" width="360" alt="The simulated arm stacking three bricks"></td>
    <td><img src="docs/media/real_al5d_pick.gif" width="360" alt="The real arm picking up and stacking bricks"></td>
  </tr>
  <tr>
    <td><b>Overhead camera</b><br>(module 5)</td>
    <td><img src="docs/media/gazebo_camera.png" width="360" alt="Three bricks seen by the simulated overhead camera"></td>
    <td><img src="docs/media/camera_setup.jpg" width="360" alt="The overhead camera above the real arm"></td>
  </tr>
</table>

### iRobot Create 2

There is no Gazebo model of the Create 2. Module 3's tests drive a stand-in that moves like the
robot (a unicycle model on `cmd_vel` and `odom`), without pictures.

<table>
  <tr><th>Real robot</th><th>Driving to a goal pose (module 3)</th></tr>
  <tr>
    <td><img src="docs/media/real_create2.jpg" width="360" alt="The real iRobot Create 2"></td>
    <td><img src="docs/media/real_create2_drive.gif" width="360" alt="The Create 2 driving to a goal pose"></td>
  </tr>
</table>

## Packages

| Folder of `src` | Package | Contents |
|---|---|---|
| `al5d/` | `lynxmotion_al5d_description` | AL5D model (xacro), Gazebo world, `ros2_control` setup, Lego-brick services, launch files |
|  | `al5d_pltw_moveit_config` | MoveIt 2 for the PLTW version of the AL5D: demo, Gazebo launch, brick pick-and-place |
|  | `al5d_moveit_tools` | helper nodes of `al5d_pltw_moveit_config` |
|  | `al5d_ssc32_bridge` | drives the real arm from the arm command topic through its SSC-32U servo controller; the slider window for the real arm |
| `coro_examples/` | `coro_common` | small header-only helpers shared by the examples (`packagePath`, `dataDirectory`, `callService`, `spinOnce`) |
|  | `module2` | publisher, subscriber and service examples for `turtlesim` |
|  | `module3` | go-to-position (turtlesim) and go-to-pose (iRobot Create 2) |
|  | `module4` | AL5D inverse kinematics, robot programming and pick-and-place |
|  | `module5` | OpenCV vision examples, camera calibration, simulator camera |
|  | `module11` | CRAM with CoraPlex: a Python tutorial controlling the AL5D; optional image |
|  | `module11_pycram` | CRAM with PyCRAM: the Lisp AL5D tutorial file by file (designators, process modules, plans, failure handling) and commands in words; native, or the optional `pycram` image |
| `cram_tutorials/` | `cram_beginner_tutorial_pycram` | the CRAM beginner tutorial (turtlesim) with PyCRAM; native, or the optional `pycram` image |
| `third_party/` | | packages of other projects, not in this repository: the Create 2 driver `create_robot` (`humble` branch, builds on Jazzy) and, for the optional tutorials, the robots and maps of CoraPlex and PyCRAM |

## Quick start

```bash
docker compose build
docker compose run --rm rpp                 # shell as user rpp (password rpp)
docker compose run --rm test                # build + run the whole test suite
```

Inside the container (every command is `ros2 ...`; there is no `roscore`):

```bash
ros2 launch lynxmotion_al5d_description sim.launch.py                  # Gazebo simulation (GUI)
ros2 launch lynxmotion_al5d_description sim.launch.py headless:=true   # no GUI
ros2 launch lynxmotion_al5d_description display.launch.py              # model in RViz with sliders
ros2 launch lynxmotion_al5d_description sliders.launch.py              # sliders that move the Gazebo arm (sim running)

ros2 run lynxmotion_al5d_description spawn_brick -c red -x 0.1 -y 0.15
ros2 run lynxmotion_al5d_description kill_brick brick1
ros2 service call /lynxmotion_al5d/reset std_srvs/srv/Empty

ros2 run turtlesim turtlesim_node           # module 2 and 3
ros2 run module2 pubvel
ros2 run module3 goToPosition
ros2 run module4 pickAndPlace               # needs the simulator; see below
```

## The simulated arm

### The world

The arm stands on a wooden table whose top is at z = 0 (1.00 × 0.75 m); the floor is 0.75 m
below it, so a brick pushed over the edge falls to the floor. Bricks are 2 × 4 Lego bricks
(31.8 × 15.8 × 9.6 mm). The overhead camera hangs 25 cm above the point (0, 0.17) m and sends
640 × 480 images, once a second unless `camera_update_rate:=` says otherwise. The arm looks
along +y, and in its starting pose the wrist is right below the camera: move the arm aside
before taking a picture of the bricks.

### Driving it

The arm takes six values, `[Joint1 .. Joint5 (rad), Gripper (m)]`:

```bash
ros2 topic pub --once /lynxmotion_al5d/joints_positions/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.5, 1.2, -1.2, 0.3, 0.2, 0.03]}"
```

Joint states are on `/lynxmotion_al5d/joint_states`, the overhead camera on
`/lynxmotion_al5d/external_vision/image_raw`, and every brick publishes its pose on
`/lynxmotion_al5d/<name>/pose`.

### Module 4 programs

`module4` programs run on the real robot unless the configuration file says `SIMULATOR TRUE`.
`robot_simulator_config.txt` is the simulator variant of `robot_1_config.txt`. To use your own files
without editing the installed ones, point `CORO_DATA_DIR_MODULE4` at a directory that holds
`pickAndPlaceInput.txt` and the configuration it names.

## MoveIt 2 for the PLTW arm

On a native install, `scripts/run_clean.sh` runs a command with only ROS and this workspace (no
conda or virtual environment) and with its own `ROS_DOMAIN_ID` (57):

```bash
scripts/run_clean.sh 'ros2 launch al5d_pltw_moveit_config demo.launch.py'      # RViz, no simulator
scripts/run_clean.sh 'ros2 launch al5d_pltw_moveit_config gazebo.launch.py'    # MoveIt drives Gazebo; gz_gui:=true for its window
scripts/run_clean.sh 'ros2 run al5d_pltw_moveit_config brick_pick_and_place.py'  # second terminal; --stress, --fall
scripts/run_clean.sh 'ros2 launch al5d_pltw_moveit_config view_model.launch.py'  # the model in RViz with sliders
```

## CRAM: task-level robot programming

[CRAM](https://ai.uni-bremen.de/research/cram) (Cognitive Robot Abstract Machine) is a framework for programming robots in terms of tasks
instead of joint angles, developed in Michael Beetz's group at the Institute for Artificial
Intelligence, University of Bremen. A CRAM plan says *what* to do with designators: symbolic
descriptions such as "an action: pick up the red brick" or "a location: a free place on the
table". They are turned into concrete poses and motions only while the plan runs, from what the
robot knows and sees at that moment. Process modules connect a plan to a particular robot, so the
same plan can run in a world model, in Gazebo or on the real arm. Plans also deal with failures:
when a grasp misses or a place is out of reach, the plan can try another solution of its
designator instead of stopping.

The [original CRAM](https://github.com/cram2/cram) was written in Common Lisp for ROS 1 and is archived. This
workspace uses its Python successors:

| Package | Framework | What it covers |
|---|---|---|
| `module11_pycram` | [PyCRAM](https://github.com/cram2/pycram) | the Lisp AL5D tutorial, file by file; commands in words for the arm in Gazebo |
| `cram_beginner_tutorial_pycram` | [PyCRAM](https://github.com/cram2/pycram) | the CRAM beginner tutorial with turtlesim |
| `module11` | [CoraPlex](https://github.com/cram2/cognitive_robot_abstract_machine) | the same AL5D ideas on CRAM's newest framework |

More on CRAM: the [project page](https://ai.uni-bremen.de/research/cram) of the Institute for
Artificial Intelligence, University of Bremen, and the
[documentation](https://cram2.github.io/cognitive_robot_abstract_machine/) of its current version.

<p align="center">
  <img src="docs/media/pycram_world.png" width="480"
       alt="The AL5D holding a red brick in PyCRAM's world model">
  <br>
  <em>The arm in PyCRAM's world model, where a plan can run before it runs in Gazebo or on the arm</em>
</p>

### Commands in words

`module11-pycram command` turns sentences such as *put red on blue* or *stack red green blue*
into designators, checks them against where the bricks are and performs the plan. With `--real`
the bricks and the arm are Gazebo's; without it, the world model's.

```bash
ros2 launch lynxmotion_al5d_description sim.launch.py      # first terminal
module11-pycram command --real                              # second terminal: type at the al5d> prompt
module11-pycram command --real --say "setup" --say "stack red green blue"   # or give them here
```

With `--see` the bricks are found by the overhead camera instead of Gazebo's pose topics (start
the simulator with `camera_update_rate:=5.0` for quicker looks). When a grasp misses, a brick
slips or a tower falls, the program looks again and tries again, as a CRAM plan should.

```bash
module11-pycram command --real --see --say setup --say "stack red green blue"
```

The commands it understands are listed in
[module11_pycram/README.md](src/coro_examples/module11_pycram/README.md#commands-in-words).

### PyCRAM: installing it natively

The two `*_pycram` packages run on PyCRAM at commit `6fc453c5` (2025-11-04), on Ubuntu 24.04
with ROS 2 Jazzy. `src/third_party/coraplex` must hold the PR2 and apartment meshes (`iai_pr2` and
`iai_maps`; `scripts/setup_cram_ws.py` fetches them with the other packages of CoraPlex):

```bash
sudo apt install ros-jazzy-turtlesim ros-jazzy-turtlebot3-description
cd ~/cram/ros_ws/src/third_party
git clone https://github.com/cram2/pycram.git && git -C pycram checkout 6fc453c5
source /opt/ros/jazzy/setup.bash
cd ~/cram/ros_ws && colcon build --symlink-install       # PyCRAM as a ROS package
python3 -m venv --system-site-packages ~/cram/pycram_venv
# PyCRAM's requirements are not pinned: resolve them as they were on the commit's date
uv pip install --python ~/cram/pycram_venv/bin/python --exclude-newer 2025-11-05T00:00:00Z \
  -r src/third_party/pycram/requirements.txt -e src/third_party/pycram pytest
uv pip install --python ~/cram/pycram_venv/bin/python --no-deps \
  -e ~/cram/ros_ws/src/coro_examples/module11_pycram \
  -e ~/cram/ros_ws/src/cram_tutorials/cram_beginner_tutorial_pycram
```

In a new shell (after the workspace is sourced):

```bash
source ~/cram/pycram_venv/bin/activate
module11-pycram pick-and-place --gui        # the AL5D in PyBullet's window
turtle-tutorial-pycram square 2             # with ros2 run turtlesim turtlesim_node running
```

Each package's README explains its code and has exercises; `python -m pytest` in a package
directory runs its tests.

### PyCRAM in Docker

An optional image, built on the `rpp` image (so build `rpp` first):

```bash
docker compose --profile pycram build pycram
docker compose --profile pycram run --rm pycram test        # the two packages' tests
docker compose --profile pycram run --rm pycram module11-pycram pick-and-place
```

### CoraPlex (`module11`)

CoraPlex adds several GB of dependencies, so it has its own optional image:

```bash
docker compose --profile cram build cram                   # about 30 minutes
docker compose --profile cram run --rm cram test           # module 11 tests
docker compose --profile cram run --rm cram tutorial       # pick and place in the CoraPlex world
docker compose --profile cram run --rm cram tutorial --simulator   # the same in Gazebo (cram sim running)
```

[module11/README.md](src/coro_examples/module11/README.md) explains the tutorial and the native install.

## Real robots and cameras

* Create 2: `ros2 launch create_bringup create_2.launch` (publishes `odom`, listens on `cmd_vel`;
  module 3 `goToPoseCreate` uses exactly these). The user `rpp` is in the `dialout` group. Without
  a robot attached, the driver starts and keeps retrying `/dev/ttyUSB0`.
* AL5D: `echo "#0P1610S250" > /dev/ttyUSB0` moves joint 0 (an SSC-32 servo command).
* AL5D with the slider window, natively in WSL (attach the board first:
  `usbipd attach --wsl --busid <id>` in a Windows PowerShell):

  ```bash
  ros2 launch al5d_ssc32_bridge real_sliders.launch.py   # config:=robot_3_config.txt port:=/dev/ttyUSB0 speed:=0
  ```

  The bridge turns every command on `/lynxmotion_al5d/joints_positions/commands` into servo
  pulses with module 4's robot configuration (`config`, robot 3 by default), at the configuration's
  `SPEED` unless `speed` says otherwise, and publishes the positions the board reports on
  `/al5d_real/joint_states`. Module 4 programs and the bridge must not use the port at the same
  time. After the board is powered up, the first command for each servo moves it at full speed.
  See [`al5d_ssc32_bridge`](src/al5d/al5d_ssc32_bridge/README.md) for the parameters.
* Linux hosts: pass the devices with `--device /dev/ttyUSB0` / `--device /dev/video0`.
* Windows hosts: Docker Desktop cannot see USB devices. Use `usbipd-win`
  (`usbipd bind --busid <id>`, `usbipd attach --wsl --busid <id>`) and a WSL2 kernel that has the
  FTDI (`ftdi_sio`) and UVC drivers. This was **not** tested here: no robot was available.

## Windows, graphics and terminals

### Graphical programs on Windows

The Gazebo GUI, RViz and the OpenCV windows need an X server. Install VcXsrv, start XLaunch
(multiple windows, display 0, **disable access control**), allow it in the Windows firewall and run
the container with the default `DISPLAY=host.docker.internal:0.0`. Rendering is in software and slow;
for speed run Docker inside WSL2 and use WSLg (`DISPLAY=:0`, mount `/tmp/.X11-unix` and `/mnt/wslg`).
On Linux use `DISPLAY=$DISPLAY` and mount `/tmp/.X11-unix`. All simulation tests run without a display.

### GPU rendering (NVIDIA, optional)

By default the processor draws everything, so Gazebo's window is slow. On WSL 2 (Windows 11, NVIDIA driver installed on
Windows), put `scripts/with-gpu` in front of a program, or use the `rpp-gpu` service from the WSL terminal:

```bash
scripts/with-gpu glxinfo -B | grep "renderer string"       # must name the card, not llvmpipe
scripts/with-gpu ros2 launch lynxmotion_al5d_description sim.launch.py
docker compose --profile gpu run --rm rpp-gpu              # the same in Docker
```

Do not set `GALLIUM_DRIVER=d3d12` on its own: Gazebo then crashes at about every third start with
`glx: failed to create drisw screen`. `scripts/gz_wsl_gpu.rb`, which both of the above load, prevents it.

On an Ubuntu computer, Gazebo uses the NVIDIA driver without further settings. The Docker service for it, `rpp-gpu-linux`
(needs the NVIDIA Container Toolkit), is **not tested**. Docker Desktop on Windows with VcXsrv cannot use the card.

### More terminals in a running container

`docker compose run` gives the container a generated name, so find it first:

```bash
docker exec -it $(docker ps -q --filter ancestor=rpp-jazzy | head -1) bash
```

## Tests

`scripts/run_tests.sh` builds and tests everything (`--no-sim` skips Gazebo; package names select).
Same through `docker compose run --rm test`.

| Level | Where |
|---|---|
| Unit | pose maths, CLI parsing, gripper mapping, slider mapping, Gazebo-pose conversion, kinematics, servo mapping, helpers |
| Component | brick manager against a fake simulator (gtest) and against fake Gazebo bridge services (launch test) |
| Description | xacro expands, URDF/SDF accepted by `gz sdf`, inertias physical, mesh files exist, controller names match, launch files (simulation, display, sliders) build |
| Integration | headless Gazebo: controllers activate, arm/fingers follow commands and sliders, camera streams, bricks spawn, fall, teleport, are removed; `pickAndPlace` moves a brick end to end |
| Programs | module 2 against real turtlesim, module 3 against turtlesim and a simulated Create 2, module 5 programs under a virtual display |
| Static | flake8, pep257, cppcheck, cmake and XML lint on the new code |

## Known limitations

* Physical robot access from Docker on Windows is untested (see above).
* `module11` is a rewrite, not a port: the Lisp CRAM it was written for is archived (see [CRAM](#cram-task-level-robot-programming)).
* `robotCameraModelDataSimulator` of module 5 was already disabled in the original build and is not shipped.

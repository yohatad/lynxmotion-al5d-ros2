# Robotics: Principles and Practice on ROS 2 Jazzy

The course software (iRobot Create 2, Lynxmotion AL5D arm, example programs for modules 2 to 5),
migrated from ROS 1 Noetic / Gazebo Classic to **ROS 2 Jazzy / Gazebo Harmonic** and packaged in
one Docker image. See [MIGRATION.md](MIGRATION.md) for what changed and why.

| Folder of `src` | Package | Contents |
|---|---|---|
| `al5d/` | `lynxmotion_al5d_description` | AL5D model (xacro), Gazebo world, `ros2_control` setup, Lego-brick services, launch files |
|  | `al5d_pltw_moveit_config` | MoveIt 2 for the PLTW version of the AL5D: demo, Gazebo launch, brick pick-and-place |
|  | `al5d_moveit_tools` | helper nodes of `al5d_pltw_moveit_config` |
| `coro_examples/` | `coro_common` | small header-only helpers shared by the examples (`packagePath`, `dataDirectory`, `callService`, `spinOnce`) |
|  | `module2` | publisher, subscriber and service examples for `turtlesim` |
|  | `module3` | go-to-position (turtlesim) and go-to-pose (iRobot Create 2) |
|  | `module4` | AL5D inverse kinematics, robot programming and pick-and-place |
|  | `module5` | OpenCV vision examples, camera calibration, simulator camera |
|  | `module11` | Python tutorial on CoraPlex (successor of CRAM) controlling the AL5D; replaces the Lisp tutorial; optional image |
|  | `module11_pycram` | the Lisp CRAM tutorial of the AL5D with PyCRAM, file by file: designators, process modules, plans, failure handling; native, or the optional `pycram` image |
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

### Driving the simulated arm

The arm takes six values, `[Joint1 .. Joint5 (rad), Gripper (m)]`:

```bash
ros2 topic pub --once /lynxmotion_al5d/joints_positions/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.5, 1.2, -1.2, 0.3, 0.2, 0.03]}"
```

Joint states are on `/lynxmotion_al5d/joint_states`, the overhead camera on
`/lynxmotion_al5d/external_vision/image_raw`, and every brick publishes its pose on
`/lynxmotion_al5d/<name>/pose`.

`module4` programs run on the real robot unless the configuration file says `SIMULATOR TRUE`.
`robot_simulator_config.txt` is the simulator variant of `robot_1_config.txt`. To use your own files
without editing the installed ones, point `CORO_DATA_DIR_MODULE4` at a directory that holds
`pickAndPlaceInput.txt` and the configuration it names.

## MoveIt for the PLTW arm

On a native install, `scripts/run_clean.sh` runs a command with only ROS and this workspace (no
conda or virtual environment) and with its own `ROS_DOMAIN_ID` (57):

```bash
scripts/run_clean.sh 'ros2 launch al5d_pltw_moveit_config demo.launch.py'      # RViz, no simulator
scripts/run_clean.sh 'ros2 launch al5d_pltw_moveit_config gazebo.launch.py'    # MoveIt drives Gazebo; gz_gui:=true for its window
scripts/run_clean.sh 'ros2 run al5d_pltw_moveit_config brick_pick_and_place.py'  # second terminal; --stress, --fall
scripts/run_clean.sh 'ros2 launch al5d_pltw_moveit_config view_model.launch.py'  # the model in RViz with sliders
```

## PyCRAM tutorials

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

In a new shell (after the course workspace is sourced):

```bash
source ~/cram/pycram_venv/bin/activate
module11-pycram pick-and-place --gui        # the AL5D in PyBullet's window
turtle-tutorial-pycram square 2             # with ros2 run turtlesim turtlesim_node running
```

Each package's README explains its code and has exercises; `python -m pytest` in a package
directory runs its tests.

The same in Docker, in an optional image (built on the course image, so build `rpp` first):

```bash
docker compose --profile pycram build pycram
docker compose --profile pycram run --rm pycram test        # the two packages' tests
docker compose --profile pycram run --rm pycram module11-pycram pick-and-place
```

## Graphical programs on Windows

The Gazebo GUI, RViz and the OpenCV windows need an X server. Install VcXsrv, start XLaunch
(multiple windows, display 0, **disable access control**), allow it in the Windows firewall and run
the container with the default `DISPLAY=host.docker.internal:0.0`. Rendering is in software and slow;
for speed run Docker inside WSL2 and use WSLg (`DISPLAY=:0`, mount `/tmp/.X11-unix` and `/mnt/wslg`).
On Linux use `DISPLAY=$DISPLAY` and mount `/tmp/.X11-unix`. All simulation tests run without a display.

## Physical robots and cameras

* Create 2: `ros2 launch create_bringup create_2.launch` (publishes `odom`, listens on `cmd_vel`;
  module 3 `goToPoseCreate` uses exactly these). The user `rpp` is in the `dialout` group. Without
  a robot attached, the driver starts and keeps retrying `/dev/ttyUSB0`.
* AL5D: `echo "#0P1610S250" > /dev/ttyUSB0` moves joint 0, as in the course instructions.
* Linux hosts: pass the devices with `--device /dev/ttyUSB0` / `--device /dev/video0`.
* Windows hosts: Docker Desktop cannot see USB devices. Use `usbipd-win`
  (`usbipd bind --busid <id>`, `usbipd attach --wsl --busid <id>`) and a WSL2 kernel that has the
  FTDI (`ftdi_sio`) and UVC drivers. This was **not** tested here: no robot was available.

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
* `module11` is a rewrite, not a port: the Lisp CRAM it was written for is archived. It is now a Python tutorial on CoraPlex (see `src/coro_examples/module11/README.md`), in its own optional image (`docker compose --profile cram ...`), because CoraPlex adds several GB of dependencies.
* The `pycram` image (`docker/Dockerfile.pycram`) has not been built yet; the PyCRAM tutorials are
  tested on a native install only.
* `robotCameraModelDataSimulator` of module 5 was already disabled in the original build and is not shipped.

## GPU rendering (NVIDIA, optional)

The default service renders in software (`LIBGL_ALWAYS_SOFTWARE=1`), which is slow for Gazebo. The `rpp-gpu`
service uses an NVIDIA GPU. On WSL 2 (Windows 11, NVIDIA RTX 4070 laptop GPU) the renderer was confirmed to be the
NVIDIA GPU through D3D12 (`glxinfo`); the speed of the Gazebo GUI was not measured. The Linux host variant was written
from the Docker documentation and **not tested**. Docker Desktop on Windows with VcXsrv cannot use the GPU for
rendering; use WSL 2 (WSLg) or Linux.

```bash
# Linux host (NVIDIA driver + NVIDIA Container Toolkit)
xhost +local:docker
DISPLAY=$DISPLAY docker compose --profile gpu run --rm rpp-gpu
# WSL 2 on Windows 11 (NVIDIA driver on Windows), run from the WSL terminal.
# Mesa must be told to use the Windows GPU driver (confirmed to give "D3D12 (NVIDIA GeForce RTX 4070 Laptop GPU)"):
export GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
docker compose --profile gpu run --rm rpp-gpu
# inside: check the renderer, then start the simulation with its GUI
glxinfo -B | grep -i renderer      # must not say llvmpipe
ros2 launch lynxmotion_al5d_description sim.launch.py
```

### More terminals in a running container
`docker compose run` gives the container a generated name, so find it first:
```bash
docker exec -it $(docker ps -q --filter ancestor=rpp-jazzy | head -1) bash
```

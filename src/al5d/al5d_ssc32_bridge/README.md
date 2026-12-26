# al5d_ssc32_bridge

Drives the real Lynxmotion AL5D through its SSC-32U servo controller from the arm command topic,
`/lynxmotion_al5d/joints_positions/commands` (`std_msgs/Float64MultiArray`,
`[Joint1 .. Joint5 (rad), Gripper (m)]`): the topic of the simulated arm, the slider window and
module 4 with `SIMULATOR TRUE`. It converts the values to servo pulses with module 4's robot
configuration files, as module 4 does on the real arm.

## Running it

Attach the board's USB device to WSL first (on Linux it is simply `/dev/ttyUSB0`). In a Windows
PowerShell: `usbipd list` shows its bus id; `usbipd bind --busid <id>` once (as administrator),
then `usbipd attach --wsl --busid <id>` after every plug-in or WSL restart. If the attach fails,
run `sudo modprobe vhci_hcd` in WSL; if it times out, allow inbound TCP port 3240 from WSL in the
Windows firewall.

```bash
ros2 launch al5d_ssc32_bridge real_sliders.launch.py                      # slider window + bridge, robot 3
ros2 launch al5d_ssc32_bridge real_sliders.launch.py config:=robot_1_config.txt port:=/dev/ttyUSB1
ros2 launch al5d_ssc32_bridge real_sliders.launch.py sliders:=false       # the bridge only
ros2 run al5d_ssc32_bridge ssc32_bridge --ros-args -p speed:=250          # the bridge only, slower
```

The launch arguments are `config`, `port`, `speed` (as the parameters below) and `sliders`
(`false`: no slider window). It works with or without the Gazebo simulation; if the simulation
runs, the simulated arm follows the same commands. Stopping the bridge stops the launch.

| Parameter | Default | |
|---|---|---|
| `config` | `robot_3_config.txt` | module 4 robot configuration: a file name in module 4's data directory (`share/module4/data`, or `$CORO_DATA_DIR_MODULE4`), or a path |
| `port` | `/dev/ttyUSB0` | serial port of the SSC-32U, opened at the configuration's `BAUD` |
| `speed` | `0` | servo speed in µs per second; `0` takes `SPEED` from the configuration. The gripper moves at twice this speed, as in module 4 |
| `send_rate` | `10.0` | at most this many commands per second: during a slider drag the latest position is sent |
| `joint_states_rate` | `2.0` | how often the servo positions are read back and published; `0`: never |
| `joint_states_topic` | `/al5d_real/joint_states` | where they are published (`sensor_msgs/JointState`, same joint names as the simulated arm) |
| `command_topic` | `/lynxmotion_al5d/joints_positions/commands` | |
| `module4_rounding` | `false` | `true`: the pulses exactly as module 4 computes them, with `HOME/DEGREE` cut to whole degrees, which puts them up to one degree off `HOME` |

## Before you move the arm

* **Only one program may use the port.** While the bridge runs, it holds the port exclusively:
  a module 4 program (`SIMULATOR FALSE`) gets "Device or resource busy". Do not start the bridge
  while a module 4 program is running. When the bridge stops (Ctrl-C included) it puts the port's
  settings back, so module 4 works again afterwards. Only after `kill -9` does the port stay in
  raw mode, in which module 4's commands do nothing: `stty -F /dev/ttyUSB0 sane 9600` repairs it.
* **The first command after power-up moves at full speed.** The board does not know where a servo
  is until it has positioned it once, so it ignores the speed for that servo's first command. The
  bridge asks the board for every servo's position at start and warns about these servos.
* **The first slider change sends all six sliders.** The slider window starts in the home pose
  (base 0, shoulder 90, elbow -90, wrist 0, roll 0 degrees, gripper 30 mm open), so the arm first
  goes to the home pose with that one change. Nothing is sent before.
* Module 4 programs with `SIMULATOR TRUE` compute their joint angles for the simulated arm, whose
  dimensions differ: through the bridge, the real arm would miss their targets by millimetres. Run
  module 4 programs on the real arm with `SIMULATOR FALSE`.

## How the values are converted

Module 4's joint angles are the command's Joint1 to Joint4, minus Joint5 (the simulated wrist rolls
the other way round) and the gripper opening in mm (Gripper × 1000). Module 4 turns them into pulses
like this (`computeServoPositions()` and `grasp()`), and so does the bridge:

| Servo | Pulse (µs) |
|---|---|
| base | `HOME[0] + base * DEGREE[0]` |
| shoulder | `HOME[1] + (shoulder - 90) * DEGREE[1]` |
| elbow | `HOME[2] - (elbow + 90) * DEGREE[2]` |
| wrist pitch | `HOME[3] + pitch * DEGREE[3]` |
| wrist roll | `HOME[4] - roll * DEGREE[4]` (`+` with `WRIST HEAVY`) |
| gripper | `HOME[5] + (30 - opening) * DEGREE[5]` |

The values are first limited to module 4's joint ranges (base, wrist pitch and roll ±90, shoulder
0 to 180, elbow -165 to 0 degrees, gripper 0 to 30 mm), then to the 500 to 2500 µs of the SSC-32U;
every limit applied is logged. Commands that are not six finite numbers are ignored.

Only the servos whose pulse changed are sent, one line per command, in module 4's format:
` #0P1610S500 #5P1600S1000` and a carriage return. The joint states are read with `QP`, which
reports a pulse in steps of 10 µs (about one degree); servos without a position (after power-up)
are left out of the message. While the bridge runs, the port is in raw mode (8N1).

```
include/al5d_ssc32_bridge/robot_config.hpp       reading module 4's robot configuration files
include/al5d_ssc32_bridge/servo_conversion.hpp   command <-> pulses, the move line
include/al5d_ssc32_bridge/serial_port.hpp        raw serial port that restores its settings
src/ssc32_bridge.cpp                             the node
launch/real_sliders.launch.py                    slider window + bridge
test/                                            unit tests, and the node against a fake board
```

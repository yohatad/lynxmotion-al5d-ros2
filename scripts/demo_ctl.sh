#!/bin/bash
# Start or stop a launch in the background (own session, clean ROS env). Log: log/al5d_moveit/<name>.log
# Usage: demo_ctl.sh start    <logname> [launch args...]   MoveIt demo, mock hardware (demo.launch.py)
#        demo_ctl.sh start-gz <logname> [launch args...]   MoveIt + Gazebo (gazebo.launch.py)
#        demo_ctl.sh stop                                  stops those, and sim_pltw.launch.py too
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LAUNCHES='^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch (al5d_pltw_moveit_config|lynxmotion_al5d_description) '
NODES='^/opt/ros/jazzy/lib/(moveit_ros_move_group/move_group|controller_manager/ros2_control_node|robot_state_publisher/robot_state_publisher|rviz2/rviz2|ros_gz_bridge/parameter_bridge|controller_manager/spawner)|^gz sim |/ros_ws/install/(al5d_|lynxmotion_al5d_)'
start() {
  mkdir -p "$WS/log/al5d_moveit"
  setsid -f "$WS/scripts/run_clean.sh" "exec ros2 launch al5d_pltw_moveit_config $1 ${*:3}" \
    > "$WS/log/al5d_moveit/$2.log" 2>&1 < /dev/null
}
case "$1" in
  start)    start demo.launch.py "${@:2}" ;;
  start-gz) start gazebo.launch.py "${@:2}" ;;
  stop)
    # 1. RViz on its own first. Stopped together with move_group it crashed, hung until SIGKILL or
    #    logged rcutils errors (report 11.9); on its own it exits cleanly.
    for pid in $(pgrep -f '^/opt/ros/jazzy/lib/rviz2/rviz2'); do kill -INT "$pid"; done
    for i in $(seq 1 20); do pgrep -f '^/opt/ros/jazzy/lib/rviz2/rviz2' >/dev/null || break; sleep 0.5; done
    # 2. One SIGINT to each launch, like Ctrl-C: ros2 launch forwards one SIGINT to each node.
    for pid in $(pgrep -f "$LAUNCHES"); do kill -INT "$pid"; done
    # 3. sim_pltw.launch.py starts gz sim through ros_gz_sim's gz_sim.launch.py, i.e. through
    #    /bin/sh, which does not pass SIGINT on: signal gz sim itself (gazebo.launch.py needs not).
    sleep 0.5
    for pid in $(pgrep -f '^gz sim '); do
      parent=$(ps -o args= -p "$(ps -o ppid= -p "$pid" | tr -d ' ')" 2>/dev/null)
      case "$parent" in "/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch"*) ;;   # launch signals it
        *) kill -INT "$pid" ;; esac                                             # behind a shell, or orphaned
    done
    for i in $(seq 1 60); do
      pgrep -f "$NODES" >/dev/null || exit 0
      sleep 0.5
    done
    echo "still running after 30 s:"; pgrep -af "$NODES"; exit 1
    ;;
  *) sed -n '3,5p' "$0"; exit 2 ;;
esac

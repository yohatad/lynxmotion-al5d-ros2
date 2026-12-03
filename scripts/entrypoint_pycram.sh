#!/bin/bash
# Entry point of the PyCRAM image.
#   entrypoint_pycram.sh test        run the tests of the three PyCRAM tutorials
#   entrypoint_pycram.sh sim         start the headless Gazebo simulation (for --real)
#   entrypoint_pycram.sh <command>   anything else is executed as given, e.g.
#                                    module11-pycram pick-and-place, pr2-pick-place-pycram 1
set -e
source /opt/ros/jazzy/setup.bash
source /home/rpp/cram/cram_ws/install/setup.bash
source /home/rpp/cram/ros_ws/install/setup.bash
source /home/rpp/cram/pycram_ws/install/setup.bash
source /home/rpp/cram/pycram_venv/bin/activate

case "$1" in
  test)
    shift
    status=0
    for package in coro_examples/module11_pycram cram_beginner_tutorial_pycram pr2_pick_place_pycram; do
      (cd "/home/rpp/cram/ros_ws/src/$package" && python -m pytest "$@") || status=1
    done
    exit $status
    ;;
  sim)
    shift
    exec ros2 launch lynxmotion_al5d_description sim.launch.py headless:=true "$@"
    ;;
  *)
    exec "$@"
    ;;
esac

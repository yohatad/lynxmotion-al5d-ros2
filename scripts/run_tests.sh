#!/bin/bash
# Build and test the whole workspace and print a summary. Exit status is non-zero on any failure.
#
#   run_tests.sh                       run everything (unit, integration, Gazebo simulation, lint)
#   run_tests.sh --no-sim              skip the tests that start Gazebo
#   run_tests.sh module3 module5       only these packages
#
WORKSPACE="${WORKSPACE:-$HOME/cram/ros_ws}"
cd "$WORKSPACE"
source /opt/ros/jazzy/setup.bash

sim=ON
packages=()
for arg in "$@"; do
  case "$arg" in
    --no-sim) sim=OFF ;;
    -*) echo "unknown option $arg" >&2; exit 2 ;;
    *) packages+=("$arg") ;;
  esac
done

select=()
if [ ${#packages[@]} -gt 0 ]; then
  select=(--packages-select "${packages[@]}")
fi

# the packages of other projects are built but not tested
third_party=$(colcon list --names-only --base-paths src/third_party)

colcon build "${select[@]}" --symlink-install --event-handlers console_cohesion- \
  --cmake-args -DBUILD_TESTING=ON -DAL5D_ENABLE_SIM_TESTS=$sim -DMODULE4_ENABLE_SIM_TESTS=$sim || exit 1
source install/setup.bash

# One package at a time, so that the simulations of different packages never overlap.
colcon test "${select[@]}" --packages-skip $third_party --executor sequential --event-handlers console_cohesion- \
  --return-code-on-test-failure
status=$?

colcon test-result --verbose
exit $status

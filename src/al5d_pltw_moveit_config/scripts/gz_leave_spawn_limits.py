#!/usr/bin/env python3
"""Move the joints that Gazebo spawns on a URDF limit off it, then exit. Started by gazebo.launch.py.

    ros2 run al5d_pltw_moveit_config gz_leave_spawn_limits.py [--gripper 0.0317] [--joint Joint5]

In gz sim (DART) a joint that sits exactly on its URDF limit can stay there whatever its controller
commands (report, section 12). Three joints spawn on a limit:
  * Gripper at 31.75 mm, its upper limit. Usually its first move frees it, but not always: once
    MoveIt's first close aborted with the Gripper still at 31.7 mm.
  * both fingers at 0, their lower limit. Commanded to 5.875 mm they had not moved after 20 s; a
    0.01 rad roll of Joint5 freed them within 0.1 s. A gripper close alone does not free them.

So this sends the Gripper to --gripper (MoveIt's upper bound, 0.05 mm inside the limit) and rolls
--joint by --wiggle rad and back, holding the other arm joints. Then it checks that the Gripper is
below its limit and both fingers have left 0 (gz_finger_relay commands 0.05 mm at 31.70 mm). If not,
it tries again with twice the roll, up to --attempts times (0.01 to 0.16 rad): in one of four fresh
starts a finger only came free at 0.04 rad. Exit 0 when every joint is off its limit.
gazebo.launch.py starts move_group after this exits: a trajectory sent here while a MoveIt goal runs
would replace that goal's trajectory.
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM = ['Joint1', 'Joint2', 'Joint3', 'Joint4', 'Joint5']
FINGERS = ['left_finger_joint', 'right_finger_joint']
GRIPPER_LIMIT = 0.03175   # m, URDF upper limit of Gripper = its spawn value
OFF = 0.00002             # m: this far from the limit counts as off it


def trajectory(names, points):
    msg = JointTrajectory(joint_names=names)
    for pos, t in points:
        p = JointTrajectoryPoint(positions=[float(v) for v in pos])
        p.time_from_start.sec, p.time_from_start.nanosec = int(t), int((t % 1) * 1e9)
        msg.points.append(p)
    return msg


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ns', default='/lynxmotion_al5d')
    ap.add_argument('--gripper', type=float, default=0.0317, help='Gripper target [m]')
    ap.add_argument('--joint', default='Joint5', choices=ARM, help='arm joint to roll')
    ap.add_argument('--wiggle', type=float, default=0.01, help='first roll [rad]')
    ap.add_argument('--attempts', type=int, default=5)
    ap.add_argument('--timeout', type=float, default=60.0, help='wait for the controllers [s]')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Node('gz_leave_spawn_limits')
    log = node.get_logger()
    js = {}
    node.create_subscription(JointState, f'{args.ns}/joint_states',
                             lambda m: js.update(zip(m.name, m.position)), 10)
    arm = node.create_publisher(JointTrajectory, f'{args.ns}/arm_controller/joint_trajectory', 10)
    grip = node.create_publisher(JointTrajectory, f'{args.ns}/gripper_controller/joint_trajectory', 10)

    def spin_until(cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not cond():
            rclpy.spin_once(node, timeout_sec=0.02)
        return cond()

    def off_limits():
        return js['Gripper'] < GRIPPER_LIMIT - OFF and all(js[f] > OFF for f in FINGERS)

    def state():
        return (f"Gripper {js['Gripper'] * 1000:.3f} mm, fingers "
                f"{', '.join(f'{js[f] * 1000:.3f}' for f in FINGERS)} mm")

    ready = spin_until(lambda: all(n in js for n in ARM + FINGERS + ['Gripper'])
                       and arm.get_subscription_count() > 0 and grip.get_subscription_count() > 0, args.timeout)
    if not ready:
        log.error('no joint_states or controllers: joints not moved off their spawn limits')
        sys.exit(1)
    log.info(f'at spawn: {state()}')

    wiggle = args.wiggle
    for attempt in range(1, args.attempts + 1):
        grip.publish(trajectory(['Gripper'], [([args.gripper], 0.3)]))
        start = [js[n] for n in ARM]
        away = list(start)
        i = ARM.index(args.joint)
        away[i] += -wiggle if start[i] > 0 else wiggle
        arm.publish(trajectory(ARM, [(away, 0.3), (start, 0.6)]))
        t0 = time.monotonic()
        ok = spin_until(off_limits, 1.5)
        if ok:
            log.info(f'off the limits {time.monotonic() - t0:.2f} s after attempt {attempt} '
                     f'(Gripper to {args.gripper * 1000:.2f} mm, {args.joint} rolled {wiggle} rad and back): {state()}')
            break
        log.warn(f'attempt {attempt} ({args.joint} rolled {wiggle} rad): still on a limit: {state()}')
        wiggle *= 2
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()

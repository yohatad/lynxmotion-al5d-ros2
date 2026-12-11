#!/usr/bin/env python3
"""The ROS 1 pick-and-place task (coro_examples/module4 pickAndPlace) on the AL5D-PLTW in Gazebo,
with MoveIt, and a check whether the brick is dropped. Needs gazebo.launch.py running.

    ros2 run al5d_pltw_moveit_config brick_pick_and_place.py                 # the ROS 1 task
    ros2 run al5d_pltw_moveit_config brick_pick_and_place.py --stress        # also hold and shake it
    ros2 run al5d_pltw_moveit_config brick_pick_and_place.py --grip 18       # negative control: too wide

Same as ROS 1: the red Lego brick (31.8 x 15.8 x 9.6 mm), pick at (-60, 150) mm turned 90 deg,
place at (60, 150) mm turned 0 deg, gripper pointing down, approach and depart in 5 mm steps over
60 mm, gripper opened to 30 mm and closed to 12 mm. Different: the arm is the PLTW one, so this uses
its own inverse kinematics (module4's are for another arm), and MoveIt plans the moves in between.

The brick's pose comes from the simulator (/lynxmotion_al5d/<name>/pose). It is turned into the
gripper's frame with the arm's forward kinematics: a held brick stays where it is in that frame, so
"slip" is how far it has moved there since it was gripped, measured with the arm at rest (brick poses
come at 10 Hz without a time stamp, too coarse to compare with the joints while the arm moves).
Exit code 0 when the brick was held and placed.
"""
import argparse
import json
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import Pose as GeoPose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, PlanningScene, RobotTrajectory)
from moveit_msgs.srv import ApplyPlanningScene, GetMotionPlan, GetStateValidity
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint
from lynxmotion_al5d_description.msg import Pose as BrickPose
from lynxmotion_al5d_description.srv import KillBrick, SpawnBrick

from moveit_smoke_test import ARM, ERROR_NAMES, SmokeTest   # installed next to this script

NS = '/lynxmotion_al5d'
# Arm geometry, from lynxmotion_al5d_pltw.xacro [m]
BASE_Z, SHOULDER = 0.0485, (0.01194, 0.02273)
UPPER, FOREARM = 0.146278, 0.180709
GRIPPER_X, GRIPPER_Y = -0.00336, 0.030107     # gripper frame in wrist_rotate
TIP_Y = 0.08936                               # fingertips in the gripper frame (collision mesh)
LIMITS = {'Joint1': (-1.5697, 1.5697), 'Joint2': (0.001, 3.1405), 'Joint3': (-2.8787, -0.001),
          'Joint4': (-1.5697, 1.5697), 'Joint5': (-1.5697, 1.5697)}
BRICK = (0.0318, 0.0158, 0.0096)
HOME = dict(zip(ARM, (0.0, 1.57, -1.57, 0.0, 0.0)))
DROP = 0.010       # m: more than this from where it was gripped (in the gripper frame) = dropped


def rot(axis, a):
    c, s = math.cos(a), math.sin(a)
    return np.array({'x': [[1, 0, 0], [0, c, -s], [0, s, c]], 'y': [[c, 0, s], [0, 1, 0], [-s, 0, c]],
                     'z': [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])


def fk(js):
    """Rotation and origin of the gripper frame in world."""
    r, p = np.eye(3), np.zeros(3)
    for offset, axis, angle in (((0, 0, BASE_Z), 'z', -js['Joint1']), ((0, *SHOULDER), 'x', js['Joint2']),
                                ((0, UPPER, 0), 'x', js['Joint3']), ((0, FOREARM, 0), 'x', js['Joint4']),
                                ((GRIPPER_X, GRIPPER_Y, 0), 'y', -js['Joint5'])):
        p = p + r @ np.array(offset, float)
        r = r @ rot(axis, angle)
    return r, p


def ik(x, y, tip_z, phi):
    """Joint values [rad]: gripper straight down, fingertips at (x, y, tip_z), closing across a brick
    whose long side points along phi [deg]."""
    reach = math.sqrt(x * x + y * y - GRIPPER_X ** 2)
    j1 = math.pi / 2 + math.atan2(-GRIPPER_X, reach) - math.atan2(y, x)
    dr, dz = reach - SHOULDER[0], tip_z + TIP_Y + GRIPPER_Y - (BASE_Z + SHOULDER[1])
    d2 = dr * dr + dz * dz
    c3 = (d2 - UPPER ** 2 - FOREARM ** 2) / (2 * UPPER * FOREARM)
    if abs(c3) > 1:
        raise ValueError(f'({x:.3f}, {y:.3f}, {tip_z:.3f}) is out of reach')
    j3 = -math.acos(c3)
    j2 = math.atan2(dz, dr) - math.atan2(FOREARM * math.sin(j3), UPPER + FOREARM * math.cos(j3))
    j4 = -math.pi / 2 - j2 - j3
    j5 = (math.radians(phi) + math.pi / 2 + j1 + math.pi / 2) % math.pi - math.pi / 2
    q = dict(zip(ARM, (j1, j2, j3, j4, j5)))
    for name, v in q.items():
        if not LIMITS[name][0] <= v <= LIMITS[name][1]:
            raise ValueError(f'({x:.3f}, {y:.3f}, {tip_z:.3f}): {name} = {math.degrees(v):.1f} deg is past its limit')
    return q


class Task(SmokeTest):
    def __init__(self, args):
        super().__init__(controller_ns=NS, joint_states=f'{NS}/joint_states')
        self.args = args
        self.brick = None
        self.brick_stamp = 0.0
        self.slips = []          # slip at rest [mm], one per report() while the brick is held
        self.attached = False
        self.ref = None          # brick in the gripper frame right after the lift
        self.track = []          # (t, phase, brick xyz in world, brick xyz in the gripper frame)
        self.phase = 'start'
        self.t0 = time.monotonic()
        self.spawn = self.create_client(SpawnBrick, f'{NS}/spawn_brick')
        self.kill = self.create_client(KillBrick, f'{NS}/kill_brick')
        self.create_subscription(BrickPose, f'{NS}/{args.name}/pose', self._on_brick, 10)

    # ------------------------------------------------------------ measuring
    def _on_brick(self, m):
        self.brick = np.array([m.position.x, m.position.y, m.position.z])
        self.brick_yaw = m.orientation.yaw
        self.brick_stamp = time.monotonic()
        if self.js:
            self.track.append((self.brick_stamp - self.t0, self.phase, self.brick.tolist(), self.in_gripper().tolist()))

    def in_gripper(self):
        r, p = fk(self.js)
        return r.T @ (self.brick - p)

    def settle(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def report(self, label):
        self.settle(0.6)
        b, g = self.brick * 1000, self.in_gripper() * 1000
        slip = None if self.ref is None else float(np.linalg.norm(g / 1000 - self.ref) * 1000)
        if slip is not None:
            self.slips.append(slip)
        print(f'  {label:44s} brick at ({b[0]:7.1f}, {b[1]:7.1f}, {b[2]:6.1f}) mm, in gripper '
              f'({g[0]:6.1f}, {g[1]:6.1f}, {g[2]:6.1f}) mm' + ('' if slip is None else f', slip {slip:.2f} mm'), flush=True)
        return slip

    # ------------------------------------------------------------ moving
    def run(self, trajectory, what):
        handle = self.spin_for(self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory)), 30.0)
        result = self.spin_for(handle.get_result_async(), 120.0) if handle and handle.accepted else None
        code = ERROR_NAMES.get(result.result.error_code.val, '?') if result else 'NO_RESULT'
        if code != 'SUCCESS':
            raise RuntimeError(f'{what}: execution {code}')

    def go(self, group, goal, what, speed=0.3):
        req = GetMotionPlan.Request()
        r = req.motion_plan_request
        r.group_name, r.pipeline_id, r.planner_id = group, 'ompl', 'RRTConnectkConfigDefault'
        r.num_planning_attempts, r.allowed_planning_time = 1, 5.0
        r.max_velocity_scaling_factor = r.max_acceleration_scaling_factor = speed
        r.start_state.is_diff = True
        r.goal_constraints = [self.joint_goal(goal)]
        res = self.spin_for(self.plan.call_async(req), 35.0)
        code = ERROR_NAMES.get(res.motion_plan_response.error_code.val, '?') if res else 'TIMEOUT'
        if code != 'SUCCESS':
            raise RuntimeError(f'{what}: planning {code}')
        self.run(res.motion_plan_response.trajectory, what)

    def gripper(self, mm, what):
        self.go('gripper', {'Gripper': mm / 1000}, what, speed=0.5)
        self.settle(1.0)                       # ROS 1: wait(1000)

    def straight(self, poses, what, seconds=3.0):
        """Straight vertical move through IK poses 5 mm apart, as ROS 1 does, smooth in time."""
        js = self.fresh_joint_state(after=time.monotonic())
        path = [{n: js[n] for n in ARM}] + poses
        for q in poses:
            req = GetStateValidity.Request(group_name='arm')
            req.robot_state = self.robot_state(dict(q, Gripper=js['Gripper']))
            req.robot_state.is_diff = True
            res = self.spin_for(self.validity.call_async(req), 10.0)
            if not res.valid:
                pairs = sorted({(c.contact_body_1, c.contact_body_2) for c in res.contacts})
                raise RuntimeError(f'{what}: MoveIt says the path collides: {pairs}')
        n = len(path) - 1
        # minimum-jerk progress s(t), sampled where s = k / n
        grid = np.linspace(0, 1, 4001)
        s = 10 * grid ** 3 - 15 * grid ** 4 + 6 * grid ** 5
        times = [seconds * float(np.interp(k / n, s, grid)) for k in range(n + 1)]
        q = np.array([[p[j] for j in ARM] for p in path])
        v = np.gradient(q, times, axis=0)
        v[0] = v[-1] = 0.0
        traj = RobotTrajectory()
        traj.joint_trajectory.joint_names = list(ARM)
        for k in range(n + 1):
            pt = JointTrajectoryPoint(positions=q[k].tolist(), velocities=v[k].tolist())
            pt.time_from_start.sec, pt.time_from_start.nanosec = int(times[k]), int((times[k] % 1) * 1e9)
            traj.joint_trajectory.points.append(pt)
        self.run(traj, what)

    # ------------------------------------------------------------ planning scene
    def scene(self, objects=(), attached=()):
        ps = PlanningScene(is_diff=True)
        ps.robot_state.is_diff = True
        ps.world.collision_objects = list(objects)
        ps.robot_state.attached_collision_objects = list(attached)
        res = self.spin_for(self.apply_scene.call_async(ApplyPlanningScene.Request(scene=ps)), 10.0)
        if res is None or not res.success:
            raise RuntimeError('planning scene update failed')

    def brick_object(self, op):
        co = CollisionObject(id=self.args.name, operation=op)
        co.header.frame_id = 'world'
        if op == CollisionObject.ADD:
            # 3 mm short at the bottom, so that a brick standing on the table does not collide with it
            co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[BRICK[0], BRICK[1], 0.0084])]
            pose = GeoPose()
            pose.position.x, pose.position.y, pose.position.z = self.brick[0], self.brick[1], self.brick[2] + 0.0072
            pose.orientation.z, pose.orientation.w = math.sin(self.brick_yaw / 2), math.cos(self.brick_yaw / 2)
            co.primitive_poses = [pose]
            co.pose.orientation.w = 1.0
        return co

    def attach(self, on):
        a = AttachedCollisionObject(link_name='gripper', touch_links=['gripper', 'left_finger', 'right_finger'])
        a.object = CollisionObject(id=self.args.name, operation=CollisionObject.ADD if on else CollisionObject.REMOVE)
        self.scene(attached=[a])
        self.attached = on

    # ------------------------------------------------------------ bricks
    def spawn_brick(self, x, y, z, phi):
        if not self.spawn.wait_for_service(timeout_sec=20.0):
            raise RuntimeError('no spawn_brick service')
        req = SpawnBrick.Request(color=self.args.color, name=self.args.name)
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, z
        req.pose.orientation.yaw = math.radians(phi)
        self.brick = None
        res = self.spin_for(self.spawn.call_async(req), 20.0)
        if res is None or not res.success:
            raise RuntimeError(f'spawn failed: {res.message if res else "timeout"}')
        end = time.monotonic() + 15
        while self.brick is None and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.brick is None:
            raise RuntimeError('the simulator publishes no pose for the brick')
        self.settle(1.0)

    def kill_brick(self):
        self.spin_for(self.kill.call_async(KillBrick.Request(name=self.args.name)), 10.0)


def steps(x, y, z_from, z_to, phi):
    n = max(1, round(abs(z_to - z_from) / 0.005))           # ROS 1: delta = 5 mm
    return [ik(x, y, z_from + (z_to - z_from) * k / n, phi) for k in range(1, n + 1)]


def pick_and_place(t, a, out):
    px, py, pphi = a.pick[0] / 1000, a.pick[1] / 1000, a.pick[2]
    qx, qy, qphi = a.place[0] / 1000, a.place[1] / 1000, a.place[2]
    low, high = a.tip / 1000, a.tip / 1000 + 0.060         # ROS 1: approach distance 60 mm

    t.phase = 'fall'
    t.spawn_brick(px, py, 0.10 if a.fall else 0.0, pphi)
    t.settle(2.0)
    t.report('brick spawned' + (' 100 mm up and dropped' if a.fall else ''))
    out['rest_z_mm'] = float(t.brick[2] * 1000)
    if abs(t.brick[2]) > 0.002:
        raise RuntimeError(f'the brick does not rest on the floor: z = {t.brick[2] * 1000:.1f} mm')
    t.scene(objects=[t.brick_object(CollisionObject.ADD)])

    t.phase = 'approach'
    t.gripper(30.0, 'open gripper')
    t.go('arm', ik(px, py, high, pphi), 'move above the brick')
    t.straight(steps(px, py, high, low, pphi), 'down to the brick')
    t.report('gripper around the brick')

    t.phase = 'grip'
    t.attach(True)
    t.gripper(a.grip, 'close gripper')
    js = t.fresh_joint_state(after=time.monotonic())
    out['gripped'] = {k: js[k] * 1000 for k in ('Gripper', 'left_finger_joint', 'right_finger_joint')}
    print('  gripper closed: Gripper {Gripper:.2f} mm, fingers L {left_finger_joint:.3f} R {right_finger_joint:.3f} mm '
          '(a 15.8 mm brick stops them at 7.975)'.format(**out['gripped']), flush=True)
    t.report('gripped')
    before = t.in_gripper()

    t.phase = 'lift'
    t.straight(steps(px, py, low, high, pphi), 'lift')
    t.ref = before
    out['lift_slip_mm'] = t.report('lifted 60 mm')
    out['lifted_to_mm'] = float(t.brick[2] * 1000)
    if out['lifted_to_mm'] < 40:
        raise RuntimeError(f'DROPPED: the brick was not lifted, z = {out["lifted_to_mm"]:.1f} mm')

    if a.stress:
        t.phase = 'stress'
        lifted = ik(px, py, high, pphi)
        level = dict(HOME)
        moves = [('held still 30 s', None)]
        moves += [(f'Joint1 to {d:+d} deg, full speed', dict(lifted, Joint1=math.radians(d))) for d in (60, -60, 60, -60)]
        moves += [(f'Joint5 to {d:+d} deg, full speed', dict(lifted, Joint5=math.radians(d))) for d in (85, -85)]
        moves += [('gripper level', level), ('gripper level, rolled +85 deg', dict(level, Joint5=math.radians(85))),
                  ('gripper level, rolled -85 deg', dict(level, Joint5=math.radians(-85))),
                  ('gripper 60 deg up', dict(level, Joint4=math.radians(60))),
                  ('arm stretched forward', dict(level, Joint2=math.radians(50), Joint3=math.radians(-40))),
                  ('back above the pick position', lifted)]
        out['stress'] = []
        for label, q in moves:
            if q is None:
                t.settle(30.0)
            else:
                t.go('arm', q, label, speed=1.0)
            slip = t.report(label)
            out['stress'].append((label, slip))
            if slip > DROP * 1000:
                raise RuntimeError(f'DROPPED at "{label}": the brick moved {slip:.1f} mm in the gripper')

    t.phase = 'carry'
    t.go('arm', ik(qx, qy, high, qphi), 'move above the place position')
    out['carry_slip_mm'] = t.report('above the place position')
    if out['carry_slip_mm'] > DROP * 1000:
        raise RuntimeError(f'DROPPED on the way: the brick moved {out["carry_slip_mm"]:.1f} mm in the gripper')
    t.straight(steps(qx, qy, high, low, qphi), 'down to the place position')
    out['down_slip_mm'] = t.report('down at the place position')

    out['max_slip_mm'] = max(t.slips)
    t.phase = 'release'
    t.gripper(30.0, 'open gripper')
    t.attach(False)
    t.scene(objects=[t.brick_object(CollisionObject.ADD)])
    t.straight(steps(qx, qy, low, high, qphi), 'up')
    t.ref = None
    t.go('arm', HOME, 'home')
    t.phase = 'placed'
    t.report('placed, arm home')
    b = t.brick
    yaw = math.degrees(t.brick_yaw)
    out['place_error_mm'] = [float((b[0] - qx) * 1000), float((b[1] - qy) * 1000), float(b[2] * 1000)]
    out['place_yaw_error_deg'] = float((yaw - qphi + 90) % 180 - 90)
    if math.hypot(b[0] - qx, b[1] - qy) > 0.010 or abs(b[2]) > 0.002:
        raise RuntimeError('the brick is not at the place position: off by ({:.1f}, {:.1f}, {:.1f}) mm'.format(*out['place_error_mm']))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pick', type=float, nargs=3, default=(-60, 150, 90), metavar=('X', 'Y', 'PHI'), help='mm, mm, deg')
    ap.add_argument('--place', type=float, nargs=3, default=(60, 150, 0), metavar=('X', 'Y', 'PHI'), help='mm, mm, deg')
    ap.add_argument('--grip', type=float, default=12.0, help='Gripper value to close to [mm] (ROS 1: 12)')
    ap.add_argument('--tip', type=float, default=2.0, help='fingertip height when gripping [mm]')
    ap.add_argument('--stress', action='store_true', help='hold the brick 30 s and move it around at full speed')
    ap.add_argument('--fall', action='store_true', help='spawn the brick 100 mm up, so that it falls to the floor first')
    ap.add_argument('--name', default='brick1')
    ap.add_argument('--color', default='red', choices=('red', 'green', 'blue'))
    ap.add_argument('--keep', action='store_true', help='leave the brick in the simulator at the end')
    ap.add_argument('--out', default='', help='write the results to this JSON file')
    a = ap.parse_args(remove_ros_args(sys.argv)[1:])

    rclpy.init()
    t = Task(a)
    out = {'pick': list(a.pick), 'place': list(a.place), 'grip_mm': a.grip, 'result': None}
    ok, _ = t.wait_ready(settle=1.0)
    if not ok:
        print('gazebo.launch.py is not running, or not ready')
        sys.exit(1)
    try:
        pick_and_place(t, a, out)
        out['result'] = 'OK'
        print('RESULT: OK, brick held and placed. Largest slip in the gripper {:.2f} mm (at rest), place error '
              '({:+.1f}, {:+.1f}) mm, {:+.1f} deg'.format(out['max_slip_mm'], *out['place_error_mm'][:2], out['place_yaw_error_deg']), flush=True)
    except (RuntimeError, ValueError) as e:
        out['result'] = str(e)
        print(f'RESULT: FAILED in phase "{t.phase}": {e}', flush=True)
    out['track'] = t.track
    if a.out:
        json.dump(out, open(a.out, 'w'), indent=0)
    # leave a clean scene for the next run
    try:
        t.phase = 'cleanup'
        if t.attached:
            t.attach(False)
        t.scene(objects=[t.brick_object(CollisionObject.REMOVE)])
        if not a.keep:
            t.kill_brick()
        if out['result'] != 'OK':
            t.gripper(30.0, 'open gripper')
            t.go('arm', HOME, 'home')
    except (RuntimeError, TypeError) as e:
        print(f'cleanup: {e}')
    t.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if out['result'] == 'OK' else 1)


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Unattended MoveIt smoke test for the AL5D-PLTW (run against demo.launch.py).

For each goal it plans with move_group's /plan_kinematic_path service (which reports MoveIt's
planning time), executes the returned trajectory with the /execute_trajectory action, then checks
where the (mock) robot actually ended up from /joint_states (joint goals) or /compute_fk
(Cartesian goals). It also asks move_group whether the named
states are in self-collision. Results are printed as a Markdown table and saved as JSON.

    ros2 run al5d_pltw_moveit_config moveit_smoke_test.py [--out results.json]
"""

import argparse
import json
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import Pose, PoseStamped
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint, MotionPlanRequest,
                             MoveItErrorCodes, OrientationConstraint, PlanningScene, PlanningSceneComponents,
                             PositionConstraint, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan, GetPlanningScene, GetPositionFK,
                             GetStateValidity)
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ARM = ['Joint1', 'Joint2', 'Joint3', 'Joint4', 'Joint5']
GRIPPER_OPEN, GRIPPER_CLOSED = 0.03175, 0.007   # URDF limits of 'Gripper' (pad-to-pad opening)
TIP = 'gripper'
# Table surface: the base_link collision hull reaches z = -2.37 mm, so the robot stands on z ~ -2.4 mm.
# Used only when the planning scene has no 'table' yet (demo.launch.py and gazebo.launch.py add one).
FLOOR_TOP = -0.0025
TABLE_ID = 'table'
FRAME = 'world'

ERROR_NAMES = {v: k for k, v in MoveItErrorCodes.__dict__.items()
               if k.isupper() and isinstance(v, int)}


def deg(rad_list):
    return '[' + ', '.join(f'{math.degrees(r):.0f}' for r in rad_list) + '] deg'


class SmokeTest(Node):
    def __init__(self, controller_ns='', joint_states='joint_states'):
        super().__init__('al5d_moveit_smoke_test')
        self.controller_ns = controller_ns.rstrip('/')
        self.plan = self.create_client(GetMotionPlan, 'plan_kinematic_path')
        self.execute = ActionClient(self, ExecuteTrajectory, 'execute_trajectory')
        self.fk = self.create_client(GetPositionFK, 'compute_fk')
        self.validity = self.create_client(GetStateValidity, 'check_state_validity')
        self.apply_scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.get_scene = self.create_client(GetPlanningScene, 'get_planning_scene')
        self.js = None
        self.js_stamp = 0.0
        self.create_subscription(JointState, joint_states, self._on_js, 10)

    # ---------------------------------------------------------------- helpers
    def _on_js(self, msg):
        self.js = dict(zip(msg.name, msg.position))
        self.js_stamp = time.monotonic()

    def spin_for(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        return future.result() if future.done() else None

    def fresh_joint_state(self, after, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.js is not None and self.js_stamp > after:
                return dict(self.js)
        return dict(self.js) if self.js else None

    def wait_ready(self, timeout=120.0, settle=2.0):
        t0 = time.monotonic()
        ok = self.plan.wait_for_service(timeout_sec=timeout)
        ok = ok and self.execute.wait_for_server(timeout_sec=timeout)
        ok = ok and self.fk.wait_for_service(timeout_sec=timeout)
        ok = ok and self.validity.wait_for_service(timeout_sec=timeout)
        # move_group's own action clients to the controllers connect a few seconds after
        # "You can start planning now!"; executing earlier fails with CONTROL_FAILED
        # ("Action client not connected to action server"). Wait until the controller
        # servers are discoverable, then give move_group's clients time to connect too.
        for ctrl in ('arm_controller', 'gripper_controller'):
            name = f'{self.controller_ns}/{ctrl}' if self.controller_ns else ctrl
            client = ActionClient(self, FollowJointTrajectory, f'{name}/follow_joint_trajectory')
            ok = ok and client.wait_for_server(timeout_sec=timeout)
            client.destroy()
        js = self.fresh_joint_state(after=0.0, timeout=timeout)
        time.sleep(settle)
        return ok and js is not None, time.monotonic() - t0

    def robot_state(self, joints):
        rs = RobotState()
        rs.joint_state.name = list(joints.keys())
        rs.joint_state.position = [float(v) for v in joints.values()]
        return rs

    def world_objects(self):
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.WORLD_OBJECT_NAMES
        self.get_scene.wait_for_service(timeout_sec=30.0)
        res = self.spin_for(self.get_scene.call_async(req), 10.0)
        return [] if res is None else [o.id for o in res.scene.world.collision_objects]

    def add_floor(self):
        """Add the table as a 1 m x 1 m box whose top is at FLOOR_TOP in 'world'."""
        co = CollisionObject()
        co.header.frame_id = FRAME
        co.id = TABLE_ID
        co.operation = CollisionObject.ADD
        co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[1.0, 1.0, 0.1])]
        pose = Pose()
        pose.position.z = FLOOR_TOP - 0.05
        pose.orientation.w = 1.0
        co.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [co]
        self.apply_scene.wait_for_service(timeout_sec=30.0)
        res = self.spin_for(self.apply_scene.call_async(ApplyPlanningScene.Request(scene=scene)), 10.0)
        return res is not None and res.success

    def check_validity(self, joints, group):
        req = GetStateValidity.Request()
        req.robot_state = self.robot_state(joints)
        req.group_name = group
        res = self.spin_for(self.validity.call_async(req), 10.0)
        if res is None:
            return None, ['service call timed out']
        pairs = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in res.contacts})
        return res.valid, [f'{a} <-> {b}' for a, b in pairs]

    def forward_kinematics(self, joints):
        req = GetPositionFK.Request()
        req.header.frame_id = FRAME
        req.fk_link_names = [TIP]
        req.robot_state = self.robot_state(joints)
        res = self.spin_for(self.fk.call_async(req), 10.0)
        if res is None or not res.pose_stamped:
            return None
        p = res.pose_stamped[0].pose.position
        return (p.x, p.y, p.z)

    # ---------------------------------------------------------------- goals
    def joint_goal(self, values):
        # Goal tolerance: 0.001 rad (0.057 deg) for revolute joints, 0.1 mm for the gripper.
        c = Constraints()
        for name, v in values.items():
            tol = 0.0001 if name == 'Gripper' else 0.001
            jc = JointConstraint(joint_name=name, position=float(v),
                                 tolerance_above=tol, tolerance_below=tol, weight=1.0)
            c.joint_constraints.append(jc)
        return c

    def position_goal(self, xyz, radius=0.001, orientation=None):
        c = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = FRAME
        pc.link_name = TIP
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[radius])
        pose = PoseStamped().pose
        pose.position.x, pose.position.y, pose.position.z = xyz
        pose.orientation.w = 1.0
        pc.constraint_region = BoundingVolume(primitives=[sphere], primitive_poses=[pose])
        pc.weight = 1.0
        c.position_constraints.append(pc)
        if orientation is not None:
            oc = OrientationConstraint()
            oc.header.frame_id = FRAME
            oc.link_name = TIP
            oc.orientation.x, oc.orientation.y, oc.orientation.z, oc.orientation.w = orientation
            oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = 0.05
            oc.absolute_z_axis_tolerance = 0.05
            oc.weight = 1.0
            c.orientation_constraints.append(oc)
        return c

    def plan_and_execute(self, group, constraints, planning_time=5.0):
        req = GetMotionPlan.Request()
        mpr = req.motion_plan_request
        mpr.group_name = group
        mpr.pipeline_id = 'ompl'
        mpr.planner_id = 'RRTConnectkConfigDefault'
        mpr.num_planning_attempts = 1
        mpr.allowed_planning_time = planning_time
        mpr.max_velocity_scaling_factor = 0.5
        mpr.max_acceleration_scaling_factor = 0.5
        mpr.start_state.is_diff = True
        mpr.goal_constraints = [constraints]
        ws = mpr.workspace_parameters
        ws.header.frame_id = FRAME
        ws.min_corner.x, ws.min_corner.y, ws.min_corner.z = -1.0, -1.0, -1.0
        ws.max_corner.x, ws.max_corner.y, ws.max_corner.z = 1.0, 1.0, 1.0

        out = {'plan': None, 'planning_time': None, 'plan_wall': None, 'exec': None,
               'exec_wall': None, 'points': 0, 'duration': None, 't_done': time.monotonic()}
        t0 = time.monotonic()
        res = self.spin_for(self.plan.call_async(req), planning_time + 30.0)
        out['plan_wall'] = time.monotonic() - t0
        if res is None:
            out['plan'] = 'TIMEOUT'
            return out
        r = res.motion_plan_response
        out['plan'] = ERROR_NAMES.get(r.error_code.val, str(r.error_code.val))
        out['planning_time'] = r.planning_time
        traj = r.trajectory.joint_trajectory
        out['points'] = len(traj.points)
        if traj.points:
            d = traj.points[-1].time_from_start
            out['duration'] = d.sec + d.nanosec * 1e-9
        if out['plan'] != 'SUCCESS':
            return out

        goal = ExecuteTrajectory.Goal()
        goal.trajectory = r.trajectory
        t1 = time.monotonic()
        handle = self.spin_for(self.execute.send_goal_async(goal), 30.0)
        if handle is None or not handle.accepted:
            out['exec'] = 'GOAL_REJECTED'
        else:
            result = self.spin_for(handle.get_result_async(), 120.0)
            out['exec'] = ('TIMEOUT' if result is None else
                           ERROR_NAMES.get(result.result.error_code.val, str(result.result.error_code.val)))
        out['exec_wall'] = time.monotonic() - t1
        out['t_done'] = time.monotonic()
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='moveit_smoke_test_results.json')
    ap.add_argument('--no-floor', action='store_true',
                    help='do not add a table when the planning scene has none')
    ap.add_argument('--controller-ns', default='',
                    help='namespace of the trajectory controllers, e.g. /lynxmotion_al5d for Gazebo')
    ap.add_argument('--joint-states', default='joint_states',
                    help='joint state topic, e.g. /lynxmotion_al5d/joint_states for Gazebo')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = SmokeTest(args.controller_ns, args.joint_states)
    ready, waited = node.wait_ready()
    print(f'move_group services, controller actions and joint_states ready: {ready} '
          f'(waited {waited:.1f} s)', flush=True)
    if not ready:
        sys.exit(1)
    print('Initial joint state:', {k: round(v, 4) for k, v in node.js.items()}, flush=True)

    report = {'validity': [], 'tests': [], 'floor': None}
    if TABLE_ID in node.world_objects():
        report['floor'] = 'already in the planning scene'
        print('table: already in the planning scene (added by the launch file), used as is', flush=True)
    elif not args.no_floor:
        report['floor'] = node.add_floor()
        print(f'table (top at z = {FLOOR_TOP * 1000:.1f} mm) added to the planning scene: {report["floor"]}', flush=True)
    else:
        print('table: none (--no-floor)', flush=True)

    # ---- self-collision checks of the named states (move_group's planning scene + SRDF ACM)
    states = {
        'home + gripper open': dict(zip(ARM, [0.0] * 5), Gripper=GRIPPER_OPEN),
        'home + gripper closed (7.0 mm)': dict(zip(ARM, [0.0] * 5), Gripper=GRIPPER_CLOSED),
        'ready (hardware start pose)': dict(zip(ARM, [0, 1.57, -1.57, 0, 0]), Gripper=GRIPPER_OPEN),
    }
    for name, joints in states.items():
        valid, contacts = node.check_validity(joints, '')   # '' = whole robot
        report['validity'].append({'state': name, 'valid': valid, 'contacts': contacts})
        print(f'[validity] {name}: valid={valid} contacts={contacts}', flush=True)

    # ---- motion tests
    joint_goals = [
        ('joint goal A', [0.5, 1.2, -1.0, 0.3, 0.5]),
        ('joint goal B', [-0.8, 1.4, -1.8, 0.6, -0.7]),   # J2 46 -> 80 deg: the old B put the gripper 12 mm into the table
        ('joint goal C', [1.2, 1.9, -2.2, -0.5, 1.0]),
    ]
    cart_goals = [
        ('Cartesian position 1', (0.12, 0.18, 0.10)),
        ('Cartesian position 2', (-0.10, 0.20, 0.22)),
    ]
    tests = [('home (named state)', 'arm', 'joint', dict(zip(ARM, [0.0] * 5)))]
    tests += [(n, 'arm', 'joint', dict(zip(ARM, v))) for n, v in joint_goals]
    tests += [(n, 'arm', 'cart', p) for n, p in cart_goals]
    tests += [('gripper close (named "closed", Gripper=7.0 mm)', 'gripper', 'joint', {'Gripper': GRIPPER_CLOSED}),
              ('gripper open (named "open", Gripper=31.75 mm)', 'gripper', 'joint', {'Gripper': GRIPPER_OPEN}),
              # Edge case: a script that still sends the old "closed" value, below the URDF limit.
              ('gripper goal 0 mm (below the URDF limit)', 'gripper', 'joint', {'Gripper': 0.0})]
    # Negative test: a full 6-D pose (position + orientation) for the 5-DOF arm.
    tests += [('6-D pose goal (expected to fail on 5 DOF)', 'arm', 'pose',
               ((0.0, 0.25, 0.12), (0.0, 0.0, 0.3826834, 0.9238795)))]
    # Negative test: the previous goal B, which puts the gripper about 12 mm below the table surface.
    if report['floor']:
        tests += [('old joint goal B, into the table (expected to fail)', 'arm', 'joint',
                   dict(zip(ARM, [-0.8, 0.8, -1.8, 0.6, -0.7])))]
    tests += [('home again', 'arm', 'joint', dict(zip(ARM, [0.0] * 5)))]

    for name, group, kind, target in tests:
        if kind == 'joint':
            c = node.joint_goal(target)
            target_txt = (deg(target.values()) if group == 'arm'
                          else f"Gripper={target['Gripper'] * 1000:.2f} mm")
        elif kind == 'cart':
            c = node.position_goal(target)
            target_txt = f'{TIP} at ({target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}) m in {FRAME}'
        else:
            c = node.position_goal(target[0], orientation=target[1])
            target_txt = f'{TIP} at {target[0]} m, orientation q={target[1]}'
        print(f'\n=== {name}: {target_txt}', flush=True)
        res = node.plan_and_execute(group, c)
        js = node.fresh_joint_state(after=res.get('t_done', time.monotonic()))
        check = ''
        ok = res['plan'] == 'SUCCESS' and res['exec'] == 'SUCCESS'
        if ok and js:
            if kind == 'joint':
                err = max(abs(js[j] - max(v, GRIPPER_CLOSED if j == 'Gripper' else v)) for j, v in target.items())
                unit = 'mm' if group == 'gripper' else 'deg'
                err_txt = err * 1000 if group == 'gripper' else math.degrees(err)
                check = f'max joint error {err_txt:.3f} {unit}'
                if group == 'gripper':
                    check += (f"; fingers L={js.get('left_finger_joint', float('nan')) * 1000:.3f} mm"
                              f" R={js.get('right_finger_joint', float('nan')) * 1000:.3f} mm")
                ok = err < (0.0005 if group == 'gripper' else 0.01)   # 0.5 mm / 0.57 deg
            else:
                p = node.forward_kinematics(js)
                e = math.dist(p, target if kind == 'cart' else target[0])
                check = (f'reached ({p[0]:.4f}, {p[1]:.4f}, {p[2]:.4f}), position error {e * 1000:.2f} mm, '
                         f'joints {deg([js[j] for j in ARM])}')
                ok = e < 0.0015
        if res['exec'] == 'SUCCESS' and js:
            valid, contacts = node.check_validity({k: js[k] for k in ARM + ['Gripper']}, '')
            check += f"; end state collision-free: {valid}" + (f" {contacts}" if contacts else '')
            ok = ok and bool(valid)
        row = {'test': name, 'group': group, 'target': target_txt, 'plan': res['plan'],
               'execute': res['exec'], 'verified': ok, 'planning_time_s': res['planning_time'],
               'plan_wall_s': res['plan_wall'], 'exec_wall_s': res['exec_wall'],
               'trajectory_points': res['points'], 'trajectory_duration_s': res['duration'],
               'check': check}
        report['tests'].append(row)
        print(f"plan={res['plan']} planning_time={res['planning_time']} s plan_wall={res['plan_wall']:.3f} s "
              f"execute={res['exec']} exec_wall={res['exec_wall']} s points={res['points']} "
              f"duration={res['duration']} verified={ok} {check}", flush=True)

    with open(args.out, 'w') as f:
        json.dump(report, f, indent=2)

    print('\n| # | Test | Target | Plan | Planning time [s] | Execute | Execution [s] | Verified | Check |')
    print('|---|---|---|---|---|---|---|---|---|')
    for i, r in enumerate(report['tests'], 1):
        pt = '-' if r['planning_time_s'] is None else f"{r['planning_time_s']:.3f}"
        ex = '-' if r['exec_wall_s'] is None else f"{r['exec_wall_s']:.2f}"
        print(f"| {i} | {r['test']} | {r['target']} | {r['plan']} | {pt} | {r['execute'] or '-'} | {ex} "
              f"| {'yes' if r['verified'] else 'no'} | {r['check']} |")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

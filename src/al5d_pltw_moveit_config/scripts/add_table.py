#!/usr/bin/env python3
"""Add the table the AL5D stands on to move_group's planning scene, then exit.

    ros2 run al5d_pltw_moveit_config add_table.py [--top-z -0.0025] [--size 1.0] [--allow-touch base_link]

The table is a box (size x size x 0.1 m) in 'world', centred under the robot, with its top at
--top-z. The default, -2.5 mm, is just below the base: the base_link collision hull reaches
z = -2.37 mm, so in this URDF the real table surface is about 2.4 mm below z = 0.

--allow-touch LINK [LINK ...] allows contact between the table and those links (an entry in the
allowed-collision matrix). Gazebo needs this: its ground plane is at z = 0 and the base sinks
2.4 mm into it, so there the table top is 0 and base_link may touch it.

demo.launch.py and gazebo.launch.py start this after move_group (launch argument table:=true).
"""
import argparse
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Pose
from moveit_msgs.msg import (AllowedCollisionEntry, CollisionObject, PlanningScene,
                             PlanningSceneComponents)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from shape_msgs.msg import SolidPrimitive

TABLE_ID = 'table'
THICKNESS = 0.1


def call(node, client, request, timeout):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--top-z', type=float, default=-0.0025, help='table top height in world [m]')
    ap.add_argument('--size', type=float, default=1.0, help='table length and width [m]')
    ap.add_argument('--frame', default='world')
    ap.add_argument('--allow-touch', nargs='*', default=[], metavar='LINK',
                    help='links allowed to touch the table')
    ap.add_argument('--timeout', type=float, default=60.0, help='wait for move_group [s]')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    node = Node('add_table')
    log = node.get_logger()
    apply = node.create_client(ApplyPlanningScene, 'apply_planning_scene')
    get = node.create_client(GetPlanningScene, 'get_planning_scene')
    if not apply.wait_for_service(timeout_sec=args.timeout):
        log.error('move_group /apply_planning_scene not available, table not added')
        sys.exit(1)

    co = CollisionObject()
    co.header.frame_id = args.frame
    co.id = TABLE_ID
    co.operation = CollisionObject.ADD
    co.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[args.size, args.size, THICKNESS])]
    pose = Pose()
    pose.position.z = args.top_z - THICKNESS / 2
    pose.orientation.w = 1.0
    co.primitive_poses = [pose]
    co.pose.orientation.w = 1.0
    scene = PlanningScene(is_diff=True)
    scene.world.collision_objects = [co]

    if args.allow_touch:
        # A diff that carries an allowed-collision matrix replaces the whole matrix, so start from
        # move_group's current one (it holds the SRDF's disabled pairs) and add the table to it.
        get.wait_for_service(timeout_sec=args.timeout)
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        res = call(node, get, req, 10.0)
        if res is None:
            log.error('get_planning_scene failed, table not added')
            sys.exit(1)
        acm = res.scene.allowed_collision_matrix
        if TABLE_ID not in acm.entry_names:
            for entry in acm.entry_values:
                entry.enabled.append(False)
            acm.entry_names.append(TABLE_ID)
            acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
        t = acm.entry_names.index(TABLE_ID)
        for link in args.allow_touch:
            if link not in acm.entry_names:
                log.error(f'link {link} is not in the allowed-collision matrix')
                sys.exit(1)
            k = acm.entry_names.index(link)
            acm.entry_values[t].enabled[k] = True
            acm.entry_values[k].enabled[t] = True
        scene.allowed_collision_matrix = acm

    res = call(node, apply, ApplyPlanningScene.Request(scene=scene), 10.0)
    ok = res is not None and res.success
    touch = f', may touch: {", ".join(args.allow_touch)}' if args.allow_touch else ''
    if ok:
        log.info(f'table added: {args.size} x {args.size} m, top at z = {args.top_z * 1000:.1f} mm in {args.frame}{touch}')
    else:
        log.error('apply_planning_scene failed, table not added')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()

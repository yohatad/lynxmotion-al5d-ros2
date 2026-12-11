"""Command-line program: perform the turtle's motions and plans on turtlesim or in the world model.

    ros2 run turtlesim turtlesim_node &          # in another terminal
    turtle-tutorial-pycram move 8 8
    turtle-tutorial-pycram pen 255 0 0 3 0
    turtle-tutorial-pycram square 2
    turtle-tutorial-pycram drive 1.0 0.5
    turtle-tutorial-pycram circles               # until the turtle leaves the box (monitor)
    turtle-tutorial-pycram square 2 --sim        # the TurtleBot of the world model instead
"""

import argparse


def build_plan(args, stop_outside):
    from cram_beginner_tutorial_pycram import simple_plans
    from cram_beginner_tutorial_pycram.motion_designators import (DrivingMotion, MovingMotion,
                                                                 SettingPenMotion)
    if args.command == 'move':
        return MovingMotion((args.values[0], args.values[1]))
    if args.command == 'pen':
        r, g, b, width, off = (int(v) for v in args.values)
        return SettingPenMotion(r, g, b, width, off)
    if args.command == 'square':
        return simple_plans.square_plan(args.values[0] if args.values else 2.0)
    if args.command == 'drive':
        return DrivingMotion(args.values[0], args.values[1] if len(args.values) > 1 else 0.0)
    if args.command == 'circles':
        return simple_plans.circles_until(stop_outside, speed=2.0, angle=0.8)
    raise ValueError(args.command)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=['move', 'pen', 'square', 'drive', 'circles'])
    parser.add_argument('values', nargs='*', type=float)
    parser.add_argument('--sim', action='store_true', help='the world model instead of turtlesim')
    parser.add_argument('--gui', action='store_true', help="PyBullet's window (with --sim)")
    args = parser.parse_args(argv)

    from pycram.process_module import real_robot, simulated_robot
    from cram_beginner_tutorial_pycram.process_modules import make_world, turtle_pose_in_world

    world, _ = make_world(gui=args.gui)
    if args.sim:
        # a world-model motion takes no time; 0.2 s lets the eye (and the monitor) follow
        from datetime import timedelta
        from pycram.process_module import ProcessModule
        ProcessModule.execution_delay = timedelta(seconds=0.2)
    try:
        if args.sim:
            def outside():
                x, y, _ = turtle_pose_in_world()
                return True if not (3.0 < x < 8.0 and 3.0 < y < 8.0) else None
        else:
            from cram_beginner_tutorial_pycram.process_modules import _Real

            def outside():
                pose = _Real.get_turtle().pose.get_value()
                return True if not (3.0 < pose.x < 8.0 and 3.0 < pose.y < 8.0) else None
        plan = build_plan(args, outside)
        with (simulated_robot if args.sim else real_robot):
            plan.perform()
        if args.sim:
            x, y, theta = turtle_pose_in_world()
            print(f'turtle in the world model: x {x:.2f}, y {y:.2f}, theta {theta:.2f}')
        else:
            from cram_beginner_tutorial_pycram.process_modules import _Real
            pose = _Real.get_turtle().pose.get_value()
            print(f'turtle: x {pose.x:.2f}, y {pose.y:.2f}, theta {pose.theta:.2f}')
    finally:
        world.exit()


if __name__ == '__main__':
    main()

"""Command line for the tutorial: ``ros2 run cram_my_beginner_tutorial turtle_tutorial ...``.

    turtle_tutorial drive SPEED ANGLE      one driving motion (the turtle moves for about 1 s)
    turtle_tutorial move X Y               drive to (X, Y) with the move-to plan
    turtle_tutorial pen R G B WIDTH OFF    set the pen
    turtle_tutorial square [SIDE]          red square from the current position (pen + moves)
"""

import argparse
import sys


def build_parser():
    parser = argparse.ArgumentParser(prog='turtle_tutorial',
                                     description='CRAM beginner tutorial on turtlesim.')
    parser.add_argument('--turtle', default='turtle1')
    sub = parser.add_subparsers(dest='command', required=True)
    p = sub.add_parser('drive')
    p.add_argument('speed', type=float)
    p.add_argument('angle', type=float)
    p = sub.add_parser('move')
    p.add_argument('x', type=float)
    p.add_argument('y', type=float)
    p = sub.add_parser('pen')
    for name in ('r', 'g', 'b', 'width', 'off'):
        p.add_argument(name, type=int)
    p = sub.add_parser('square')
    p.add_argument('side', type=float, nargs='?', default=2.0)
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)

    from cram_my_beginner_tutorial import runtime
    from cram_my_beginner_tutorial.process_modules import drive, move, set_pen

    turtle = runtime.start(args.turtle)
    try:
        if not runtime.wait_for_pose(turtle):
            print(f'no pose from {args.turtle}: is turtlesim running?', file=sys.stderr)
            return 1
        if args.command == 'drive':
            ok = drive(turtle, args.speed, args.angle)
        elif args.command == 'move':
            ok = move(turtle, args.x, args.y)
        elif args.command == 'pen':
            ok = set_pen(turtle, r=args.r, g=args.g, b=args.b, width=args.width, off=args.off)
        else:
            start = turtle.pose.value
            ok = set_pen(turtle, r=255, g=0, b=0, width=3)
            corners = [(start.x + args.side, start.y), (start.x + args.side, start.y + args.side),
                       (start.x, start.y + args.side), (start.x, start.y)]
            for x, y in corners:
                ok = move(turtle, x, y) and ok
        pose = turtle.pose.value
        print(f'turtle at ({pose.x:.2f}, {pose.y:.2f}), theta {pose.theta:.2f}')
        return 0 if ok else 1
    except KeyboardInterrupt:
        return 0
    finally:
        runtime.stop()


if __name__ == '__main__':
    sys.exit(main())

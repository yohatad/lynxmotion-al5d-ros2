"""``python -m pr2_pick_place_exercises N [--bottle X Y Z]``: run bottle exercise N (1 to 4)."""

import argparse
import sys


def main(argv=None):
    parser = argparse.ArgumentParser(prog='pr2_pick_place_exercises',
                                     description='PR2 bottle exercises on CoraPlex.')
    parser.add_argument('exercise', type=int, choices=(1, 2, 3, 4))
    parser.add_argument('--bottle', type=float, nargs=3, metavar=('X', 'Y', 'Z'),
                        help='bottle position in the world frame (default: the exercise pose)')
    args = parser.parse_args(argv)

    from pr2_pick_place_exercises.plans import EXERCISES
    pose = ((tuple(args.bottle)), (0.0, 0.0, 0.0, 1.0)) if args.bottle else None
    session = EXERCISES[args.exercise](pose)
    print('\nsteps:')
    for kind, value in session.events:
        print(f'  {kind:9s} {value}')
    return 0


if __name__ == '__main__':
    sys.exit(main())

"""Command line: ``pr2-pick-place-pycram 1`` runs exercise 1 (``--bottle X Y Z`` moves the bottle)."""

import argparse


def main(argv=None):
    parser = argparse.ArgumentParser(description='The PR2 bottle exercises with PyCRAM.')
    parser.add_argument('exercise', type=int, choices=[1, 2, 3, 4])
    parser.add_argument('--bottle', nargs=3, type=float, metavar=('X', 'Y', 'Z'),
                        help='bottle position in the world frame (m); default: the exercise pose')
    parser.add_argument('--gui', action='store_true', help="open PyBullet's window")
    args = parser.parse_args(argv)

    from pr2_pick_place_pycram.plans import run
    pose = (tuple(args.bottle), (0.0, 0.0, 0.0, 1.0)) if args.bottle else None
    (x, y, z), arm = run(args.exercise, pose, gui=args.gui)
    print(f'The bottle is at ({x:.2f}, {y:.2f}, {z:.3f}), placed with the {arm.name.lower()} arm.')


if __name__ == '__main__':
    main()

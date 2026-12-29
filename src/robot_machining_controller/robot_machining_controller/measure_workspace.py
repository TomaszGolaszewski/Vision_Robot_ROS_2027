"""Measure the workspace box (workspace_min / workspace_max of robot_controller) on the real robot.

This tool never moves the robot: the operator jogs the flange to each limit (T1, low speed) and presses Enter; the tool
reads the joint angles from the controller web server and computes fanuc_flange in base_link (UTOOL / UFRAME and the
World offset do not matter). At the end it prints the box, reduced by the safety margin on every side.
"""
import argparse

import numpy as np

from robot_machining_controller.calibrate_hand_eye import read_joints, robot_urdf
from robot_machining_controller.pose_math import flange_pose, pendant_to_urdf_joints

LIMITS = ('x_min', 'x_max', 'y_min', 'y_max', 'z_min', 'z_max')


def workspace_box(limits, margin):
    """(min, max) corners from the 6 measured coordinates in LIMITS order, each moved inwards by margin [m]."""
    values = np.array(limits, float).reshape(3, 2)
    low, high = values[:, 0] + margin, values[:, 1] - margin
    if np.any(low >= high):
        raise ValueError(f'empty box: min {low.round(3)}, max {high.round(3)}: wrong limit measured or margin too big')
    return low, high


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--robot-ip', default='192.168.11.101')
    ap.add_argument('--margin', type=float, default=0.1, help='safety margin on every side [m]')
    args = ap.parse_args()
    if args.margin < 0:
        ap.error('--margin must not be negative')
    urdf = robot_urdf()

    def flange():
        return flange_pose(urdf, pendant_to_urdf_joints(read_joints(args.robot_ip)))[0]

    print('fanuc_flange now in base_link [m]:', flange().round(3))
    limits = []
    while len(limits) < len(LIMITS):
        name = LIMITS[len(limits)]
        input(f'jog to {name}, stop, press Enter (Ctrl+C quits) ')
        try:
            p = flange()
        except (OSError, ValueError) as e:
            print(f'cannot read the robot position, try again: {e}')
            continue
        limits.append(p['xyz'.index(name[0])])
        print(f'  {name} = {limits[-1]:.3f}   (flange {p.round(3)})')
    try:
        low, high = workspace_box(limits, args.margin)
    except ValueError as e:
        raise SystemExit(str(e))
    print(f'config/params.yaml and robot_controller.py, margin {args.margin} m included:')
    print(f'workspace_min: {[round(float(v), 3) for v in low]}\nworkspace_max: {[round(float(v), 3) for v in high]}')


if __name__ == '__main__':
    main()

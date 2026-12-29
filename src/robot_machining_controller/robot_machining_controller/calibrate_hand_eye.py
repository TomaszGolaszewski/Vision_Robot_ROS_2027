"""Hand-eye calibration: camera mount fanuc_flange -> camera_optical_frame, with a fixed ChArUco board.

This tool never moves the robot: the operator jogs it, the tool only reads the joint angles from the controller's web
server (HTTP GET MD/CURPOS.DG). The ROS driver must not run. UFRAME / UTOOL do not matter: the flange pose is computed
from the joint angles with the same URDF as the robot TF.
Keys: SPACE save the current view (robot standing still), c calibrate and print the camera_mount value, q quit.
Every view is written to --save-dir (view_NNN.png + view_NNN.txt with J1..J6); --from-dir recomputes from there.
"""
import argparse
import glob
import os
import re
import urllib.request

import cv2
import numpy as np
import xacro
from ament_index_python.packages import get_package_share_directory

from robot_machining_controller.calibrate_camera import CAMERA
from robot_machining_controller.pose_math import (charuco_board, charuco_pose, find_charuco_corners, flange_pose,
                                                  hand_eye, load_camera_info_yaml, pendant_to_urdf_joints,
                                                  rotation_spread_deg)

MIN_CORNERS = 12  # of 24 on the 7x5 board
MIN_VIEWS = 12
MIN_ROTATION_DEG = 8.0  # see rotation_spread_deg
MAX_POSITION_RMS_M = 0.005
MAX_ROTATION_RMS_DEG = 1.0
STILL_DEG = 0.02  # joint change during one view; the controller reports 0.01 deg


def robot_urdf():
    return xacro.process_file(os.path.join(get_package_share_directory('fanuc_crx_description'), 'robot',
                                           'crx10ia_l.urdf.xacro')).toxml()


def parse_joints(text):
    """J1..J6 [deg, pendant values] of motion group 1 from the controller page MD/CURPOS.DG."""
    joints = re.findall(r'Joint\s+([1-6]):\s*(-?\d*\.?\d+)', text)[:6]
    if [n for n, _ in joints] != list('123456'):
        raise ValueError('no joint angles J1..J6 in the controller answer')
    return np.array([float(a) for _, a in joints])


def read_joints(robot_ip):
    with urllib.request.urlopen(f'http://{robot_ip}/MD/CURPOS.DG', timeout=3) as answer:
        return parse_joints(answer.read().decode('latin-1'))


def grab_still(cap, robot_ip):
    """(new frame, joints) with the robot standing still, or None."""
    try:
        before = read_joints(robot_ip)
        for _ in range(6):  # drop the frames buffered before the first joint reading
            ok, frame = cap.read()
        after = read_joints(robot_ip)
    except (OSError, ValueError) as e:
        print(f'not saved: cannot read the robot position: {e}')
        return None
    if not ok or np.abs(after - before).max() > STILL_DEG:
        print('not saved: the robot is moving' if ok else 'not saved: no image')
        return None
    return frame, after


def calibrate(views, urdf):
    """views: [(name, joints_deg, board pose in camera), ...]. Prints the result; True when it is good enough."""
    if len(views) < MIN_VIEWS:
        print(f'need at least {MIN_VIEWS} views, have {len(views)}')
        return False
    flanges = [flange_pose(urdf, pendant_to_urdf_joints(j)) for _, j, _ in views]
    spread = rotation_spread_deg(flanges)
    if spread < MIN_ROTATION_DEG:
        print(f'rotations too similar ({spread:.1f} deg, need {MIN_ROTATION_DEG}): tilt the camera about other axes too')
        return False
    (p, r), pos_err, rot_err = hand_eye(flanges, [b for _, _, b in views])
    for (name, _, _), e, a in zip(views, pos_err, rot_err):
        print(f'{name}: {e * 1000:6.2f} mm {a:6.2f} deg')
    pos_rms, rot_rms = np.sqrt(np.mean(pos_err ** 2)), np.sqrt(np.mean(rot_err ** 2))
    print(f'board position spread RMS {pos_rms * 1000:.2f} mm (max {MAX_POSITION_RMS_M * 1000:.0f}), '
          f'rotation {rot_rms:.2f} deg (max {MAX_ROTATION_RMS_DEG})')
    if pos_rms > MAX_POSITION_RMS_M or rot_rms > MAX_ROTATION_RMS_DEG:
        print('REJECTED: board or camera moved, or a bad view (delete its files and use --from-dir)')
        return False
    mount = ' '.join(f'{v:.5f}' for v in [*p, *r.as_euler('xyz')])
    print(f'camera_mount default for launch/detect_marker.launch.py (x y z roll pitch yaw):\n{mount}')
    return True


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    source = ap.add_mutually_exclusive_group(required=True)
    source.add_argument('--save-dir', help='new directory for the views')
    source.add_argument('--from-dir', help='recompute from saved views, no camera or robot needed')
    ap.add_argument('--calibration', required=True, help='camera intrinsics YAML from calibrate_camera')
    ap.add_argument('--device', default=CAMERA, help='video device path or index')
    ap.add_argument('--robot-ip', default='192.168.11.101')
    ap.add_argument('--squares', type=int, nargs=2, default=[7, 5], metavar=('X', 'Y'), help='board squares')
    ap.add_argument('--square', type=float, default=0.025, help='square side [m], measured on the print')
    ap.add_argument('--marker', type=float, default=0.018, help='marker side [m]')
    ap.add_argument('--dictionary', default='DICT_6X6_250')
    args = ap.parse_args()

    board = charuco_board(*args.squares, args.square, args.marker, args.dictionary)
    K, dist, size = load_camera_info_yaml(args.calibration)
    urdf = robot_urdf()

    def board_pose(frame):
        view = find_charuco_corners(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), board, MIN_CORNERS)
        return view, None if view is None else charuco_pose(view, board, K, dist)

    views = []
    if args.from_dir:
        for path in sorted(glob.glob(os.path.join(args.from_dir, '*.png'))):
            frame = cv2.imread(path)
            if frame.shape[1::-1] != size:
                raise SystemExit(f'{path} is not {size[0]}x{size[1]} as the calibration')
            pose = board_pose(frame)[1]
            if pose is None:
                print(f'{path}: no board')
            else:
                views.append((os.path.basename(path), np.loadtxt(path.removesuffix('.png') + '.txt'), pose))
        raise SystemExit(0 if calibrate(views, urdf) else 1)

    if os.path.exists(args.save_dir):  # views of two sessions (moved board or camera) must not mix
        raise SystemExit(f'{args.save_dir} already exists: pass a new --save-dir for a new session, '
                         f'or --from-dir {args.save_dir} to compute from the views saved there')
    print('robot joints now [deg]:', read_joints(args.robot_ip))  # fail early, before jogging
    os.makedirs(args.save_dir)
    cap = cv2.VideoCapture(int(args.device) if args.device.isdigit() else args.device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
    while True:
        ok, frame = cap.read()
        if not ok:
            raise SystemExit(f'no image from {args.device} (camera disconnected?)')
        if frame.shape[1::-1] != size:
            raise SystemExit(f'camera gives {frame.shape[1]}x{frame.shape[0]}, calibration is {size[0]}x{size[1]}')
        view, pose = board_pose(frame)
        img = frame.copy()
        if pose is not None:
            cv2.aruco.drawDetectedCornersCharuco(img, *view, (0, 255, 0))
        text = f'views {len(views)}/{MIN_VIEWS}  SPACE save  c calibrate  q quit'
        cv2.putText(img, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
        cv2.putText(img, text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        cv2.imshow('calibrate_hand_eye', img)

        key = cv2.waitKey(1) & 0xFF
        if key == ord(' '):
            still = grab_still(cap, args.robot_ip)
            pose = None if still is None else board_pose(still[0])[1]
            if pose is not None:
                name = f'view_{len(views):03d}'
                cv2.imwrite(os.path.join(args.save_dir, name + '.png'), still[0])
                np.savetxt(os.path.join(args.save_dir, name + '.txt'), still[1], fmt='%.2f')
                views.append((name, still[1], pose))
                print(f'{name}: joints {still[1]}, board at {np.linalg.norm(pose[0]) * 1000:.0f} mm')
            elif still is not None:
                print('not saved: board not visible')
        elif key == ord('c'):
            if calibrate(views, urdf):
                break
        elif key == ord('q'):
            break
    cap.release()
    cv2.destroyAllWindows()


if __name__ == '__main__':
    main()

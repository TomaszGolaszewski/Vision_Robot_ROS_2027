import os

import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from robot_machining_controller.pose_math import (charuco_board, charuco_pose, compose, flange_pose, hand_eye, inverse,
                                                  pendant_to_urdf_joints, rotation_spread_deg)

K = np.array([[597.0, 0, 307.5], [0, 598.0, 257.6], [0, 0, 1]])
DIST = np.array([-0.36, 0.21, 0, 0, 0])
MOUNT = np.array([0.03, -0.06, 0.05]), Rotation.from_euler('xyz', [5, -8, 92], degrees=True)
BOARD = np.array([0.8, 0.1, 0.0]), Rotation.from_euler('xyz', [180, 0, 30], degrees=True)  # on a table, z down


def simulated_views(n, tilt_deg, rng):
    """(flange poses, board poses measured with 0.2 px corner noise): camera about 0.35 m from the board."""
    board = charuco_board(7, 5, 0.025, 0.018, 'DICT_6X6_250')
    corners3d = np.asarray(board.chessboardCorners, float)
    flanges, boards = [], []
    for _ in range(n):
        tilt = Rotation.from_euler('xyz', rng.uniform(-1, 1, 3) * tilt_deg, degrees=True)
        # board centre in front of the camera, camera tilted around it
        board_in_cam = compose((np.array([0, 0, 0.35]), tilt), (-corners3d.mean(axis=0), Rotation.identity()))
        px, _ = cv2.projectPoints(corners3d, board_in_cam[1].as_rotvec(), board_in_cam[0], K, DIST)
        px = (px + rng.normal(0, 0.2, px.shape)).astype(np.float32)
        boards.append(charuco_pose((px, np.arange(len(px), dtype=np.int32).reshape(-1, 1)), board, K, DIST))
        flanges.append(compose(compose(BOARD, inverse(board_in_cam)), inverse(MOUNT)))
    return flanges, boards


def test_hand_eye_recovers_mount():
    flanges, boards = simulated_views(15, (35, 35, 60), np.random.default_rng(1))
    assert rotation_spread_deg(flanges) > 8
    (p, r), pos_err, rot_err = hand_eye(flanges, boards)
    assert np.linalg.norm(p - MOUNT[0]) < 0.002
    assert np.degrees((r * MOUNT[1].inv()).magnitude()) < 0.3
    assert pos_err.max() < 0.005 and rot_err.max() < 1.0


def test_moved_board_shows_in_the_errors():
    flanges, boards = simulated_views(15, (35, 35, 60), np.random.default_rng(1))
    boards[4] = boards[4][0] + [0.03, 0, 0], boards[4][1]
    _, pos_err, _ = hand_eye(flanges, boards)
    assert pos_err.argmax() == 4 and pos_err[4] > 0.015


def test_single_axis_rotation_is_detected():
    flanges, _ = simulated_views(15, (0, 0, 60), np.random.default_rng(1))
    assert rotation_spread_deg(flanges) < 1


def test_flange_pose_matches_the_real_controller():
    """One CURPOS.DG reading of the real robot (2026-12-29): UTOOL 1 = (0, 0, 230.04 mm), World 245 mm above base_link."""
    xacro = pytest.importorskip('xacro')
    packages = pytest.importorskip('ament_index_python.packages')
    try:
        share = packages.get_package_share_directory('fanuc_crx_description')
    except packages.PackageNotFoundError:
        pytest.skip('needs the FANUC driver underlay (~/ws_fanuc)')
    urdf = xacro.process_file(os.path.join(share, 'robot', 'crx10ia_l.urdf.xacro')).toxml()
    flange = flange_pose(urdf, pendant_to_urdf_joints([-50.96, 25.03, -39.13, -116.76, -61.17, -14.31]))
    p, r = compose(flange, (np.array([0, 0, 0.23004]), Rotation.identity()))
    assert np.allclose(p - [0, 0, 0.245], [0.84229, -0.44707, 0.19930], atol=2e-4)
    assert np.degrees((r.inv() * Rotation.from_euler('xyz', [-89.80, 60.47, -89.32], degrees=True)).magnitude()) < 0.02


def test_parse_joints():
    pytest.importorskip('xacro')
    from robot_machining_controller.calibrate_hand_eye import parse_joints
    page = 'CURRENT JOINT POSITION:\n' + ''.join(f'Joint   {i}:    -{i}.25\n' for i in range(1, 7)) + 'Frame #:   7'
    assert np.allclose(parse_joints(page), [-1.25, -2.25, -3.25, -4.25, -5.25, -6.25])
    with pytest.raises(ValueError):
        parse_joints('<html>Homepage</html>')


def test_workspace_box_margin():
    pytest.importorskip('xacro')
    from robot_machining_controller.measure_workspace import workspace_box
    low, high = workspace_box([0.3, 1.2, -0.6, 0.6, 0.1, 1.2], 0.1)
    assert np.allclose(low, [0.4, -0.5, 0.2]) and np.allclose(high, [1.1, 0.5, 1.1])
    with pytest.raises(ValueError):
        workspace_box([0.3, 1.2, 0.6, -0.6, 0.1, 1.2], 0.1)  # y limits swapped

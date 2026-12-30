import numpy as np
import pytest
from scipy.spatial.transform import Rotation

fanuc_msgs = pytest.importorskip('fanuc_msgs.msg')  # needs the FANUC driver underlay (~/ws_fanuc)
rclpy = pytest.importorskip('rclpy')

from robot_machining_controller.robot_controller import RobotController  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    n = RobotController()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def ok_status():
    return fanuc_msgs.RobotStatus(motion_possible=True)


def test_status_gate(node):
    now = node.get_clock().now()
    assert 'no connection' in node.robot_problem(now)  # nothing from the driver yet
    node.connection = (fanuc_msgs.ConnectionStatus(is_connected=True), now)
    assert 'no robot status' in node.robot_problem(now)
    for bad in ({'in_error': True}, {'e_stopped': True}, {'tp_enabled': True}, {'motion_possible': False}):
        node.status = (fanuc_msgs.RobotStatus(**{'motion_possible': True, **bad}), now)
        assert 'robot status' in node.robot_problem(now), bad
    node.status = (ok_status(), now)
    assert node.robot_problem(now).startswith('no TF')  # status fine: next gate (Servo frame) reached
    old = now - rclpy.duration.Duration(seconds=1.0)
    node.status = (ok_status(), old)
    assert 'no robot status' in node.robot_problem(now)  # stale status


def test_mock_skips_status_only_while_none_arrives(node):
    node.require_robot_status = False
    now = node.get_clock().now()
    assert node.robot_problem(now).startswith('no TF')  # status skipped
    node.connection = (fanuc_msgs.ConnectionStatus(is_connected=False), now)
    assert 'no connection' in node.robot_problem(now)  # a real driver status is always enforced


def test_braking_stays_inside_workspace(node):
    node.robot_problem = lambda now: None
    node.servo_in_tool = np.zeros(3), Rotation.identity()
    r = Rotation.identity()
    edge = node.workspace_max - [0.001, 0.2, 0.2]  # 1 mm from the x limit, moving towards it at full speed
    node.last_sent, node.velocity = (edge, r), (np.array([0.1, 0, 0]), np.zeros(3))
    for _ in range(round(2 / node.dt)):
        node.target, node.target_time = (edge - [0.05, 0, 0], r), node.get_clock().now()
        node.timer_callback()
        assert np.all(node.last_sent[0] <= node.workspace_max)
    assert node.last_sent[0][0] < edge[0]  # and it turned back


@pytest.mark.parametrize('reason', ['outside', 'lost'])
def test_brakes_and_holds_without_valid_target(node, reason):
    problem = [None]
    node.robot_problem = lambda now: problem[0]
    node.servo_in_tool = np.zeros(3), Rotation.identity()
    r = Rotation.identity()
    middle = (node.workspace_min + node.workspace_max) / 2
    node.last_sent, node.velocity = (middle, r), (np.array([0.1, 0, 0]), np.array([0, 0, 0.1]))
    now = node.get_clock().now()
    node.target = (node.workspace_max + 0.1, r) if reason == 'outside' else (middle + 0.1, r)
    node.target_time = now + rclpy.duration.Duration(seconds=60.0 if reason == 'outside' else -10.0)
    velocities = [node.velocity]
    for _ in range(round(1 / node.dt)):
        node.timer_callback()
        velocities.append(node.velocity)
    for k, accel in ((0, node.max_linear_accel), (1, node.max_angular_accel)):
        v = np.array([x[k] for x in velocities])
        assert np.linalg.norm(np.diff(v, axis=0), axis=1).max() <= accel * node.dt + 1e-12
        assert np.allclose(v[-1], 0)
    stopped = node.last_sent[0]
    assert 0.02 < stopped[0] - middle[0] < 0.03  # braking distance v^2 / (2 a) = 25 mm
    node.timer_callback()
    assert np.allclose(node.last_sent[0], stopped)  # holds the pose
    problem[0] = 'robot status'
    node.timer_callback()
    assert node.last_sent is None  # a robot problem still stops the commands at once

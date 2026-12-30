from pathlib import Path

import pytest
import yaml

CONFIG = Path(__file__).parents[1] / 'config'


def test_servo_scale_matches_limits():
    """Servo's filter cuts its speed cap to 2 / (c + 2); the result must equal the robot_controller limits."""
    servo = yaml.safe_load((CONFIG / 'servo.yaml').read_text())
    limits = yaml.safe_load((CONFIG / 'params.yaml').read_text())['robot_controller']['ros__parameters']
    c = 1.5  # butterworth_filter_coeff default (moveit_core 2.12), not set in robot.launch.py
    ratio = 2 / (c + 2) if servo['use_smoothing'] else 1.0
    assert servo['scale']['linear'] * ratio == pytest.approx(limits['max_linear_speed'])
    assert servo['scale']['rotational'] * ratio == pytest.approx(limits['max_angular_speed'])

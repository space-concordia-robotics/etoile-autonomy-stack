"""Check the TransducerM YAML that the Etoile IMU launch loads at startup."""

from pathlib import Path

import yaml

CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config' / 'transducer.yaml'

REQUIRED_KEYS = (
    'imu_baudrate',
    'imu_port',
    'imu_frame_id',
    'parent_frame_id',
    'timer_period',
    'transform',
    'rpy_roll_sign',
    'rpy_pitch_sign',
    'rpy_yaw_sign',
)


def load_params():
    with CONFIG_PATH.open(encoding='utf-8') as config_file:
        config = yaml.safe_load(config_file)
    return config['tm_imu']['ros__parameters']


def test_transducer_config_has_required_parameters():
    params = load_params()
    for key in REQUIRED_KEYS:
        assert key in params


def test_transducer_serial_defaults_match_the_rover():
    params = load_params()
    assert params['imu_baudrate'] == 115200
    assert params['imu_port'] == '/dev/ttyACM0'
    assert params['imu_frame_id'] == 'imu'
    assert params['timer_period'] == 5
    assert params['transform'] == [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    assert params['rpy_roll_sign'] == 1.0
    assert params['rpy_pitch_sign'] == -1.0
    assert params['rpy_yaw_sign'] == -1.0

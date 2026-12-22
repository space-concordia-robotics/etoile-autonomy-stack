"""Check the Mid-360s JSON that the Livox driver loads at startup."""

import json
from pathlib import Path

CONFIG_PATH = Path(__file__).resolve().parents[1] / 'config' / 'mid360s.json'

LIDAR_PORTS = {
    'cmd_data_port': 56100,
    'push_msg_port': 56200,
    'point_data_port': 56300,
    'imu_data_port': 56400,
    'log_data_port': 56500,
}

HOST_PORTS = {
    'cmd_data_port': 56101,
    'push_msg_port': 56201,
    'point_data_port': 56301,
    'imu_data_port': 56401,
    'log_data_port': 56501,
}


def load_config():
    with CONFIG_PATH.open(encoding='utf-8') as config_file:
        return json.load(config_file)


def test_mid360s_config_has_required_sections():
    config = load_config()
    assert config['lidar_summary_info']['lidar_type'] == 8
    assert 'Mid360s' in config
    assert config['lidar_configs']


def test_mid360s_ports_match_livox_defaults():
    config = load_config()
    lidar_net = config['Mid360s']['lidar_net_info']
    host_net = config['Mid360s']['host_net_info'][0]
    for key, value in LIDAR_PORTS.items():
        assert lidar_net[key] == value
    for key, value in HOST_PORTS.items():
        assert host_net[key] == value


def test_mid360s_host_and_lidar_ips_are_on_the_same_subnet():
    config = load_config()
    host_ip = config['Mid360s']['host_net_info'][0]['host_ip']
    lidar_ip = config['lidar_configs'][0]['ip']
    assert host_ip.count('.') == 3
    assert lidar_ip.count('.') == 3
    assert host_ip.rsplit('.', 1)[0] == lidar_ip.rsplit('.', 1)[0]
    assert host_ip != lidar_ip

"""Host IP selection for the Mid-360s on a laptop, Jetson, or shared switch."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'launch'))
from mid360s_net import select_host_ip


LIDAR_IP = '192.168.1.128'


def test_auto_selects_the_only_address_on_the_lidar_subnet():
    host_ip = select_host_ip(
        LIDAR_IP,
        'auto',
        ['127.0.0.1', '172.31.67.159', '192.168.1.50'],
    )
    assert host_ip == '192.168.1.50'


def test_auto_accepts_a_jetson_address_on_the_same_subnet():
    host_ip = select_host_ip(LIDAR_IP, 'auto', ['192.168.1.5'])
    assert host_ip == '192.168.1.5'


def test_explicit_host_ip_is_kept():
    host_ip = select_host_ip(LIDAR_IP, '192.168.1.20', ['10.0.0.8'])
    assert host_ip == '192.168.1.20'


def test_auto_fails_when_no_lidar_subnet_address_exists():
    with pytest.raises(RuntimeError, match='no local IPv4 address'):
        select_host_ip(LIDAR_IP, 'auto', ['172.31.67.159'])


def test_auto_fails_when_two_lidar_subnet_addresses_exist():
    with pytest.raises(RuntimeError, match='multiple local addresses'):
        select_host_ip(LIDAR_IP, 'auto', ['192.168.1.5', '192.168.1.50'])

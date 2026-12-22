"""Pick the local IPv4 address that can talk to the Mid-360s."""

from __future__ import annotations

import fcntl
import json
import os
import socket
import struct
import tempfile
from pathlib import Path

MAX_INTERFACES = 32
SIOCGIFADDR = 0x8915
AUTO_HOST_IP = 'auto'


def ipv4_subnet_prefix(ip_address):
    parts = ip_address.split('.')
    if len(parts) != 4:
        raise ValueError(f'not an IPv4 address: {ip_address}')
    for part in parts:
        if not part.isdigit() or int(part) > 255:
            raise ValueError(f'not an IPv4 address: {ip_address}')
    return '.'.join(parts[:3])


def interface_ipv4(ifname):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        packed = struct.pack('256s', ifname[:15].encode('utf-8'))
        raw = fcntl.ioctl(sock.fileno(), SIOCGIFADDR, packed)
    except OSError:
        return None
    finally:
        sock.close()
    return socket.inet_ntoa(raw[20:24])


def local_ipv4_addresses():
    names = sorted(os.listdir('/sys/class/net'))
    if len(names) > MAX_INTERFACES:
        names = names[:MAX_INTERFACES]
    addresses = []
    for name in names:
        address = interface_ipv4(name)
        if address is not None:
            addresses.append(address)
    return addresses


def select_host_ip(lidar_ip, requested_host_ip, local_addresses):
    if requested_host_ip != AUTO_HOST_IP:
        ipv4_subnet_prefix(requested_host_ip)
        return requested_host_ip

    prefix = ipv4_subnet_prefix(lidar_ip)
    matches = []
    for address in local_addresses:
        if address == lidar_ip:
            continue
        if ipv4_subnet_prefix(address) == prefix and address not in matches:
            matches.append(address)

    if len(matches) == 1:
        return matches[0]
    if not matches:
        raise RuntimeError(
            f'no local IPv4 address on {prefix}.0/24; '
            'set a static host address on that subnet'
        )
    raise RuntimeError(
        'multiple local addresses on the lidar subnet: ' + ', '.join(matches)
    )


def load_lidar_ip(config_path):
    with Path(config_path).open(encoding='utf-8') as config_file:
        config = json.load(config_file)
    return config['lidar_configs'][0]['ip']


def write_runtime_config(config_path, host_ip):
    with Path(config_path).open(encoding='utf-8') as config_file:
        config = json.load(config_file)
    config['Mid360s']['host_net_info'][0]['host_ip'] = host_ip
    runtime = tempfile.NamedTemporaryFile(
        mode='w',
        encoding='utf-8',
        prefix='mid360s_',
        suffix='.json',
        delete=False,
    )
    with runtime:
        json.dump(config, runtime, indent=2)
        runtime.write('\n')
    return runtime.name

"""Spawn the rover in a named sim_worlds Gazebo world."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import math
import yaml


WORLD_NAMES = (
    'flat_pad',
    'terrain_chassis',
    'obstacle_field',
    'route_hill',
)
SPAWN_KEYS = ('x', 'y', 'z', 'yaw')


def _load_world(world_name):
    if world_name not in WORLD_NAMES:
        raise RuntimeError(
            f'Unknown world {world_name!r}. Choose one of: {", ".join(WORLD_NAMES)}'
        )
    world_dir = Path(get_package_share_directory('sim_worlds')) / 'worlds' / world_name
    metadata_path = world_dir / 'world.yaml'
    if not metadata_path.is_file():
        raise RuntimeError(f'World metadata does not exist: {metadata_path}')
    with metadata_path.open('r', encoding='utf-8') as stream:
        metadata = yaml.safe_load(stream)
    if not isinstance(metadata, dict) or 'spawn' not in metadata or 'world_file' not in metadata:
        raise RuntimeError(f'{metadata_path} must contain world_file and spawn')
    world_file = world_dir / str(metadata['world_file'])
    if not world_file.is_file():
        raise RuntimeError(f'World SDF does not exist: {world_file}')
    spawn = metadata['spawn']
    for key in SPAWN_KEYS:
        if key not in spawn:
            raise RuntimeError(f'{metadata_path} spawn is missing {key}')
        value = float(spawn[key])
        if not math.isfinite(value):
            raise RuntimeError(f'{metadata_path} spawn.{key} is not finite')
    return world_dir, world_file, spawn


def _spawn_world(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    world_dir, world_file, spawn = _load_world(arg('world'))
    pose = {}
    for key in SPAWN_KEYS:
        override = arg(key)
        pose[key] = float(override) if override else float(spawn[key])
        if not math.isfinite(pose[key]):
            raise RuntimeError(f'Spawn {key} is not finite')

    headless = arg('headless').lower() in ('true', '1')
    gz_args = f'-r -s {world_file}' if headless else f'-r {world_file}'
    chassis_launch = os.path.join(
        get_package_share_directory('rover_chassis'),
        'launch',
        'gazebo.launch.py',
    )
    return [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(world_dir)),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(chassis_launch),
            launch_arguments={
                'gz_args': gz_args,
                'drive': arg('drive'),
                'configuration': arg('configuration'),
                'geometry': arg('geometry'),
                'x': str(pose['x']),
                'y': str(pose['y']),
                'z': str(pose['z']),
                'yaw': str(pose['yaw']),
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='flat_pad',
            choices=list(WORLD_NAMES),
            description='World directory under sim_worlds/worlds',
        ),
        DeclareLaunchArgument(
            'drive',
            default_value='ackermann',
            choices=['ackermann', 'diff'],
            description='Forwarded to rover_chassis gazebo.launch.py',
        ),
        DeclareLaunchArgument('configuration', default_value='URC_Autonomy'),
        DeclareLaunchArgument('geometry', default_value='cylinders'),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run the Gazebo server without the GUI',
        ),
        DeclareLaunchArgument('x', default_value='', description='Override spawn x (m)'),
        DeclareLaunchArgument('y', default_value='', description='Override spawn y (m)'),
        DeclareLaunchArgument('z', default_value='', description='Override spawn z (m)'),
        DeclareLaunchArgument('yaw', default_value='', description='Override spawn yaw (rad)'),
        OpaqueFunction(function=_spawn_world),
    ])

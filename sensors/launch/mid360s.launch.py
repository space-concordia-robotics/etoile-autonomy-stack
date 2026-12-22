"""Start the Livox Mid-360s driver and, optionally, RViz."""

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from mid360s_net import (  # noqa: E402
    AUTO_HOST_IP,
    load_lidar_ip,
    local_ipv4_addresses,
    select_host_ip,
    write_runtime_config,
)


def _launch_setup(context, *args, **kwargs):
    config_file = LaunchConfiguration('config_file').perform(context)
    requested_host_ip = LaunchConfiguration('host_ip').perform(context)
    frame_id = LaunchConfiguration('frame_id').perform(context)
    rviz = LaunchConfiguration('rviz')

    lidar_ip = load_lidar_ip(config_file)
    host_ip = select_host_ip(lidar_ip, requested_host_ip, local_ipv4_addresses())
    runtime_config = write_runtime_config(config_file, host_ip)

    sensors_share = get_package_share_directory('sensors')
    default_rviz = os.path.join(sensors_share, 'rviz', 'mid360s.rviz')

    livox_driver = Node(
        package='livox_ros_driver2',
        executable='livox_ros_driver2_node',
        name='livox_lidar_publisher',
        output='screen',
        parameters=[{
            'xfer_format': 0,
            'multi_topic': 0,
            'data_src': 0,
            'publish_freq': 10.0,
            'output_data_type': 0,
            'frame_id': frame_id,
            'lvx_file_path': '/unused.lvx',
            'user_config_path': runtime_config,
            'cmdline_input_bd_code': 'livox0000000001',
        }],
        additional_env={
            'LD_LIBRARY_PATH': ':'.join(filter(None, [
                os.environ.get('LD_LIBRARY_PATH', ''),
                '/usr/local/lib',
                os.path.expanduser('~/.local/lib'),
            ])),
        },
    )

    livox_rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', default_rviz],
        condition=IfCondition(rviz),
    )
    return [livox_driver, livox_rviz]


def generate_launch_description():
    sensors_share = get_package_share_directory('sensors')
    default_config = os.path.join(sensors_share, 'config', 'mid360s.json')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='Livox Mid-360s JSON config with the lidar IP',
        ),
        DeclareLaunchArgument(
            'host_ip',
            default_value=AUTO_HOST_IP,
            description='Host IPv4 on the lidar subnet, or auto to detect it',
        ),
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            description='Open RViz with the Mid-360s point cloud display',
        ),
        DeclareLaunchArgument(
            'frame_id',
            default_value='livox_frame',
            description='TF frame stamped on the point cloud and IMU',
        ),
        OpaqueFunction(function=_launch_setup),
    ])

"""Start the TransducerM IMU driver with the Etoile serial-port config."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sensors_share = get_package_share_directory('sensors')
    default_config = os.path.join(sensors_share, 'config', 'transducer.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='TransducerM YAML with the serial port and frame id',
        ),
        Node(
            package='tm_imu',
            executable='transducer_m_imu',
            name='tm_imu',
            output='screen',
            parameters=[LaunchConfiguration('config_file')],
        ),
    ])

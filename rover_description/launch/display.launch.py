"""Publish the rover URDF and open RViz / joint GUI."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('rover_description')
    xacro_file = os.path.join(pkg, 'robot.urdf.xacro')

    configuration = LaunchConfiguration('configuration')
    mode = LaunchConfiguration('mode')
    geometry = LaunchConfiguration('geometry')

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' configuration:=', configuration,
            ' mode:=', mode,
            ' geometry:=', geometry,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument('configuration', default_value='URC_Autonomy'),
        DeclareLaunchArgument('mode', default_value='preview'),
        DeclareLaunchArgument('geometry', default_value='cylinders'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg, 'rviz', 'rover.rviz')],
        ),
    ])

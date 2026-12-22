"""
Start joy_node and the selected rover teleop controller.

controller:=vkb|ps4
host:=pc|jetson   (PS4 layout file; ignored for VKB)
layout_file:=     optional calibrated PS4 YAML override
launch_joy:=true
use_sim_time:=false
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from operator_control.ps4_layout_io import HOST_JETSON, HOST_PC, layout_filename_for_host


def _launch_setup(context, *args, **kwargs):
    controller = LaunchConfiguration('controller').perform(context)
    host = LaunchConfiguration('host').perform(context)
    layout_file = LaunchConfiguration('layout_file').perform(context)
    joy_device_name = LaunchConfiguration('joy_device_name').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    launch_joy = LaunchConfiguration('launch_joy')

    if controller not in ('vkb', 'ps4'):
        raise ValueError("controller must be 'vkb' or 'ps4'")
    if host not in (HOST_PC, HOST_JETSON):
        raise ValueError("host must be 'pc' or 'jetson'")

    nodes = [
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            condition=IfCondition(launch_joy),
            parameters=[{
                'device_name': joy_device_name,
                'deadzone': 0.05,
                'autorepeat_rate': 20.0,
                'use_sim_time': use_sim_time,
            }],
        ),
    ]

    if controller == 'vkb':
        nodes.append(
            Node(
                package='operator_control',
                executable='rover_vkb',
                name='rover_vkb',
                output='screen',
                parameters=[{'use_sim_time': use_sim_time}],
            )
        )
        return nodes

    if layout_file:
        resolved_layout = str(Path(layout_file).expanduser())
    else:
        share = Path(get_package_share_directory('operator_control'))
        resolved_layout = str(share / 'config' / layout_filename_for_host(host))

    nodes.append(
        Node(
            package='operator_control',
            executable='rover_ps4',
            name='rover_ps4',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'host': host,
                'layout_file': resolved_layout,
            }],
        )
    )
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'controller',
            default_value='vkb',
            description="Teleop device: 'vkb' or 'ps4'.",
        ),
        DeclareLaunchArgument(
            'host',
            default_value='pc',
            description="PS4 layout host: 'pc' or 'jetson'.",
        ),
        DeclareLaunchArgument(
            'layout_file',
            default_value='',
            description='Optional calibrated PS4 YAML. Empty uses the host map.',
        ),
        DeclareLaunchArgument(
            'launch_joy',
            default_value='true',
            description='Start joy_node with the teleop controller.',
        ),
        DeclareLaunchArgument(
            'joy_device_name',
            default_value='',
            description='joy_node device_name. Empty uses device_id 0.',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation time, for Gazebo.',
        ),
        OpaqueFunction(function=_launch_setup),
    ])

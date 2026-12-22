"""Spawn the rover in Gazebo and start differential drive or front Ackermann."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description = get_package_share_directory('rover_description')
    pkg = get_package_share_directory('rover_chassis')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')
    xacro_file = os.path.join(description, 'robot.urdf.xacro')
    chassis_params = os.path.join(pkg, 'config', 'chassis_drive.yaml')

    configuration = LaunchConfiguration('configuration')
    mode = LaunchConfiguration('mode')
    drive = LaunchConfiguration('drive')
    geometry = LaunchConfiguration('geometry')
    gz_args = LaunchConfiguration('gz_args')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')

    robot_description = ParameterValue(
        Command([
            'xacro ', xacro_file,
            ' configuration:=', configuration,
            ' mode:=', mode,
            ' geometry:=', geometry,
        ]),
        value_type=str,
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': gz_args}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            {'robot_description': robot_description},
            {'use_sim_time': True},
        ],
    )

    spawn = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                arguments=[
                    '-name', 'rover',
                    '-topic', 'robot_description',
                    '-x', x, '-y', y, '-z', z, '-Y', yaw,
                ],
            ),
        ],
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    simulation = IfCondition(PythonExpression(["'", mode, "' == 'simulation'"]))
    simulation_diff = IfCondition(PythonExpression([
        "'", mode, "' == 'simulation' and '", drive, "' == 'diff'",
    ]))
    simulation_ackermann = IfCondition(PythonExpression([
        "'", mode, "' == 'simulation' and '", drive, "' == 'ackermann'",
    ]))

    # wheel_velocity_controller owns the drive joints. diff_drive_controller is
    # listed on the model and is left inactive: the left wheel axes point along
    # -y, and chassis_drive applies that sign.
    controllers = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'joint_state_broadcaster',
                    'steering_hold_controller',
                    'wheel_velocity_controller',
                    '--controller-manager', '/controller_manager',
                    '--controller-manager-timeout', '60',
                ],
                output='screen',
                condition=simulation,
            ),
        ],
    )

    chassis = {
        'package': 'rover_chassis',
        'executable': 'chassis_drive',
        'output': 'screen',
    }
    diff_drive = Node(
        **chassis,
        parameters=[chassis_params, {'use_sim_time': True, 'layout': 'diff'}],
        condition=simulation_diff,
    )
    ackermann_drive = Node(
        **chassis,
        parameters=[chassis_params, {'use_sim_time': True, 'layout': 'ackermann'}],
        condition=simulation_ackermann,
    )

    return LaunchDescription([
        DeclareLaunchArgument('configuration', default_value='URC_Autonomy'),
        DeclareLaunchArgument(
            'mode',
            default_value='simulation',
            description='preview (no control plugin) or simulation (gz_ros2_control)',
        ),
        DeclareLaunchArgument(
            'drive',
            default_value='ackermann',
            choices=['ackermann', 'diff'],
            description='ackermann: front steering; diff: skid steer with steering held straight',
        ),
        DeclareLaunchArgument('geometry', default_value='cylinders'),
        DeclareLaunchArgument(
            'gz_args',
            default_value='-r empty.sdf',
            description='Arguments forwarded to gz sim',
        ),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.4'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        gz_sim,
        robot_state_publisher,
        clock_bridge,
        spawn,
        controllers,
        diff_drive,
        ackermann_drive,
    ])

"""Standalone opt-in launch: ros2_control HAL + external UDP SDK bridge + 30 Hz sim camera."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    arm_desc_dir = get_package_share_directory('arm_description')
    arm_hw_dir = get_package_share_directory('arm_hardware')

    xacro_file = os.path.join(arm_desc_dir, 'urdf', 'six_dof_arm.urdf.xacro')
    rviz_file = os.path.join(arm_desc_dir, 'rviz', 'six_dof_arm.rviz')
    controllers_yaml = os.path.join(arm_hw_dir, 'config', 'arm_controllers.yaml')

    gui = LaunchConfiguration('gui')
    enable_sim_camera = LaunchConfiguration('enable_sim_camera')
    enable_interactive_marker = LaunchConfiguration('enable_interactive_marker')
    cmd_port = LaunchConfiguration('cmd_port')
    state_port = LaunchConfiguration('state_port')
    state_rate_hz = LaunchConfiguration('state_rate_hz')
    watchdog_timeout_ms = LaunchConfiguration('watchdog_timeout_ms')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('enable_sim_camera', default_value='true'),
        DeclareLaunchArgument('enable_interactive_marker', default_value='auto'),
        DeclareLaunchArgument('cmd_port', default_value='9000'),
        DeclareLaunchArgument('state_port', default_value='9001'),
        DeclareLaunchArgument('state_rate_hz', default_value='100.0'),
        DeclareLaunchArgument('watchdog_timeout_ms', default_value='500.0'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[controllers_yaml],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
                '--switch-timeout', '30',
                '--service-call-timeout', '30',
            ],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'forward_position_controller',
                '--controller-manager', '/controller_manager',
                '--switch-timeout', '30',
                '--service-call-timeout', '30',
            ],
            output='screen',
        ),
        Node(
            package='external_sdk_bridge',
            executable='external_sdk_bridge_node',
            name='external_sdk_bridge',
            output='screen',
            parameters=[{
                'cmd_port': ParameterValue(cmd_port, value_type=int),
                'state_port': ParameterValue(state_port, value_type=int),
                'state_rate_hz': ParameterValue(state_rate_hz, value_type=float),
                'watchdog_timeout_ms': ParameterValue(watchdog_timeout_ms, value_type=float),
            }],
        ),
        Node(
            package='external_sdk_bridge',
            executable='sim_camera_node',
            name='sim_camera_node',
            condition=IfCondition(enable_sim_camera),
            output='screen',
            parameters=[{'rate_hz': 30.0}],
        ),
        Node(
            package='teleop_core',
            executable='force_feedback_node',
            name='force_feedback_node',
            output='screen',
            parameters=[{'source_mode': 'simulated'}],
        ),
        Node(
            package='teleop_core',
            executable='interactive_ee_marker_node',
            name='interactive_ee_marker_node',
            condition=IfCondition(PythonExpression([
                "'", enable_interactive_marker, "' == 'true' or ('",
                enable_interactive_marker, "' == 'auto' and '", gui, "' == 'true')",
            ])),
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_file],
            condition=IfCondition(gui),
            output='screen',
        ),
    ])

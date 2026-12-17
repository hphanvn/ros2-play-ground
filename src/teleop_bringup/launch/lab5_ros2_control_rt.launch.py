"""Lab 5 launch: ros2_control HAL plugin + 1 kHz lock-free SPSC RT bridge."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.events import matches_action
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def generate_launch_description() -> LaunchDescription:
    arm_desc_dir = get_package_share_directory('arm_description')
    arm_hw_dir = get_package_share_directory('arm_hardware')
    bringup_dir = get_package_share_directory('teleop_bringup')

    xacro_file = os.path.join(arm_desc_dir, 'urdf', 'six_dof_arm.urdf.xacro')
    rviz_file = os.path.join(arm_desc_dir, 'rviz', 'six_dof_arm.rviz')
    controllers_yaml = os.path.join(arm_hw_dir, 'config', 'arm_controllers.yaml')
    safety_params = os.path.join(bringup_dir, 'config', 'safety_params.yaml')

    gui = LaunchConfiguration('gui')
    enable_rt = LaunchConfiguration('enable_rt_priority')
    enable_external_sdk = LaunchConfiguration('enable_external_sdk')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    safety_node = LifecycleNode(
        package='teleop_core',
        executable='safety_controller_node',
        name='safety_controller',
        namespace='',
        output='screen',
        parameters=[safety_params, {'publish_joint_states': False}],
    )
    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(safety_node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    activate_on_inactive = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=safety_node,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(safety_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('enable_rt_priority', default_value='true'),
        DeclareLaunchArgument('enable_external_sdk', default_value='false'),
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
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['forward_position_controller', '--controller-manager', '/controller_manager'],
            output='screen',
        ),
        GroupAction(
            condition=UnlessCondition(enable_external_sdk),
            actions=[
                Node(
                    package='teleop_tools',
                    executable='teleop_operator',
                    name='teleop_operator',
                    output='screen',
                    parameters=[{'mode': 'sine', 'publish_rate_hz': 50.0}],
                ),
                Node(
                    package='teleop_tools',
                    executable='network_fault_injector',
                    name='network_fault_injector',
                    output='screen',
                    parameters=[{'enabled': False}],
                ),
                safety_node,
                activate_on_inactive,
                configure_event,
                Node(
                    package='teleop_core',
                    executable='cartesian_ik_node',
                    name='cartesian_ik_node',
                    output='screen',
                    parameters=[{
                        'damping_lambda': 0.05,
                        'publish_joint_states': False,
                        'publish_forward_cmd': True,
                    }],
                ),
                Node(
                    package='teleop_core',
                    executable='rt_bridge_node',
                    name='rt_bridge_node',
                    output='screen',
                    parameters=[{'enable_rt_priority': ParameterValue(enable_rt, value_type=bool)}],
                ),
            ],
        ),
        GroupAction(
            condition=IfCondition(enable_external_sdk),
            actions=[
                Node(
                    package='external_sdk_bridge',
                    executable='external_sdk_bridge_node',
                    name='external_sdk_bridge',
                    output='screen',
                ),
                Node(
                    package='external_sdk_bridge',
                    executable='sim_camera_node',
                    name='sim_camera_node',
                    output='screen',
                    parameters=[{'rate_hz': 30.0}],
                ),
            ],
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

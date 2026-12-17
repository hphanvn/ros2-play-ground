"""Lab 6 launch: Composable zero-copy nodes, ApproximateTimeSynchronizer, and MCAP stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LifecycleNode, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def _build_zero_copy_container(context, *args, **kwargs):
    del args, kwargs
    use_ipc = LaunchConfiguration('use_intra_process_comms').perform(context).lower() == 'true'
    return [
        ComposableNodeContainer(
            name='teleop_zero_copy_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='teleop_core',
                    plugin='teleop_core::SensorProducerComponent',
                    name='sensor_producer',
                    extra_arguments=[{'use_intra_process_comms': use_ipc}],
                ),
                ComposableNode(
                    package='teleop_core',
                    plugin='teleop_core::ZeroCopyConsumerComponent',
                    name='zero_copy_consumer',
                    extra_arguments=[{'use_intra_process_comms': use_ipc}],
                ),
            ],
            output='screen',
        )
    ]


def generate_launch_description() -> LaunchDescription:
    arm_desc_dir = get_package_share_directory('arm_description')
    bringup_dir = get_package_share_directory('teleop_bringup')
    xacro_file = os.path.join(arm_desc_dir, 'urdf', 'six_dof_arm.urdf.xacro')
    rviz_file = os.path.join(arm_desc_dir, 'rviz', 'six_dof_arm.rviz')
    safety_params = os.path.join(bringup_dir, 'config', 'safety_params.yaml')

    gui = LaunchConfiguration('gui')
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
        DeclareLaunchArgument('use_intra_process_comms', default_value='true'),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),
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
                'publish_joint_states': True,
                'publish_forward_cmd': False,
            }],
        ),
        OpaqueFunction(function=_build_zero_copy_container),
        Node(
            package='teleop_tools',
            executable='time_sync_logger',
            name='time_sync_logger',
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

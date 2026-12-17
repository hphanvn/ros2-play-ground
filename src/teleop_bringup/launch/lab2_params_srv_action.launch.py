"""Lab 2 launch: Parameters, Services, and Actions with auto-activated safety_controller."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, RegisterEventHandler
from launch.events import matches_action
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description() -> LaunchDescription:
    params_file = os.path.join(
        get_package_share_directory('teleop_bringup'),
        'config',
        'safety_params.yaml',
    )

    safety_node = LifecycleNode(
        package='teleop_core',
        executable='safety_controller_node',
        name='safety_controller',
        namespace='',
        output='screen',
        parameters=[params_file],
    )

    # Auto-transition unconfigured -> inactive -> active for Lab 2 so parameters/services/actions
    # are immediately usable.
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
    ])

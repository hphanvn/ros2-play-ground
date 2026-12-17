"""Lab 3 launch: Lifecycle management & teleop safety watchdog (starts unconfigured)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description() -> LaunchDescription:
    params_file = os.path.join(
        get_package_share_directory('teleop_bringup'),
        'config',
        'safety_params.yaml',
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
            parameters=[{
                'enabled': True,
                'blackout_duration_ms': 500.0,
            }],
        ),
        # Starts in 'unconfigured' state so the learner drives configure/activate via CLI.
        LifecycleNode(
            package='teleop_core',
            executable='safety_controller_node',
            name='safety_controller',
            namespace='',
            output='screen',
            parameters=[params_file],
        ),
    ])

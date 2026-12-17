"""Lab 1 launch: Graph, custom interfaces, and DDS QoS experimentation."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    pub_rel = LaunchConfiguration('pub_reliability')
    sub_rel = LaunchConfiguration('sub_reliability')
    latency_ms = LaunchConfiguration('latency_ms')
    jitter_ms = LaunchConfiguration('jitter_ms')
    drop_rate = LaunchConfiguration('drop_rate')
    reorder_rate = LaunchConfiguration('reorder_rate')

    return LaunchDescription([
        DeclareLaunchArgument('pub_reliability', default_value='best_effort'),
        DeclareLaunchArgument('sub_reliability', default_value='best_effort'),
        DeclareLaunchArgument('latency_ms', default_value='0.0'),
        DeclareLaunchArgument('jitter_ms', default_value='0.0'),
        DeclareLaunchArgument('drop_rate', default_value='0.0'),
        DeclareLaunchArgument('reorder_rate', default_value='0.0'),
        Node(
            package='teleop_tools',
            executable='teleop_operator',
            name='teleop_operator',
            output='screen',
            parameters=[{
                'mode': 'sine',
                'publish_rate_hz': 50.0,
                'qos_reliability': pub_rel,
            }],
        ),
        Node(
            package='teleop_tools',
            executable='network_fault_injector',
            name='network_fault_injector',
            output='screen',
            parameters=[{
                'base_latency_ms': ParameterValue(latency_ms, value_type=float),
                'jitter_ms': ParameterValue(jitter_ms, value_type=float),
                'drop_rate': ParameterValue(drop_rate, value_type=float),
                'reorder_rate': ParameterValue(reorder_rate, value_type=float),
                'sub_qos_reliability': pub_rel,
                'pub_qos_reliability': pub_rel,
            }],
        ),
        Node(
            package='teleop_core',
            executable='qos_receiver_node',
            name='qos_receiver',
            output='screen',
            parameters=[{
                'qos_reliability': sub_rel,
            }],
        ),
    ])

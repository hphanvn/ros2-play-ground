"""Full 3D Gazebo Harmonic physics + rendered wrist camera + teleop stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def _launch_gz_sim(context, *args, **kwargs):
    del args, kwargs
    arm_desc_dir = get_package_share_directory('arm_description')
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')
    world_file = os.path.join(arm_desc_dir, 'worlds', 'teleop_arena.sdf')

    gui_enabled = LaunchConfiguration('gui').perform(context).lower() == 'true'
    gz_args = f'-r {world_file}' if gui_enabled else f'-r -s {world_file}'

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': gz_args}.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    arm_desc_dir = get_package_share_directory('arm_description')
    bringup_dir = get_package_share_directory('teleop_bringup')

    xacro_file = os.path.join(arm_desc_dir, 'urdf', 'six_dof_arm.urdf.xacro')
    rviz_file = os.path.join(arm_desc_dir, 'rviz', 'six_dof_arm.rviz')
    safety_params = os.path.join(bringup_dir, 'config', 'safety_params.yaml')

    rviz = LaunchConfiguration('rviz')
    enable_external_sdk = LaunchConfiguration('enable_external_sdk')
    enable_interactive_marker = LaunchConfiguration('enable_interactive_marker')
    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_gazebo:=true']),
        value_type=str,
    )

    safety_node = LifecycleNode(
        package='teleop_core',
        executable='safety_controller_node',
        name='safety_controller',
        namespace='',
        output='screen',
        parameters=[
            safety_params,
            {'publish_joint_states': False, 'use_sim_time': True},
        ],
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
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('enable_external_sdk', default_value='false'),
        DeclareLaunchArgument('enable_interactive_marker', default_value='auto'),
        OpaqueFunction(function=_launch_gz_sim),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': True,
            }],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-topic', 'robot_description', '-name', 'six_dof_arm'],
            output='screen',
        ),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/wrist_cam/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/wrist_cam/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/ee_wrench@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench',
                '/model/target_block_red/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
                '/model/target_cylinder_green/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
                '/model/target_block_blue/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
            ],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=[
                'joint_state_broadcaster',
                '--controller-manager', '/controller_manager',
                '--controller-manager-timeout', '45',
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
                '--controller-manager-timeout', '45',
                '--switch-timeout', '30',
                '--service-call-timeout', '30',
            ],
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
                    parameters=[{
                        'mode': 'sine',
                        'publish_rate_hz': 50.0,
                        'use_sim_time': True,
                    }],
                ),
                Node(
                    package='teleop_tools',
                    executable='network_fault_injector',
                    name='network_fault_injector',
                    output='screen',
                    parameters=[{'enabled': False, 'use_sim_time': True}],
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
                        'use_sim_time': True,
                    }],
                ),
                Node(
                    package='teleop_tools',
                    executable='time_sync_logger',
                    name='time_sync_logger',
                    output='screen',
                    parameters=[{'use_sim_time': True}],
                ),
            ],
        ),
        Node(
            package='external_sdk_bridge',
            executable='external_sdk_bridge_node',
            name='external_sdk_bridge',
            condition=IfCondition(enable_external_sdk),
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='teleop_core',
            executable='force_feedback_node',
            name='force_feedback_node',
            output='screen',
            parameters=[{'source_mode': 'gazebo', 'use_sim_time': True}],
        ),
        Node(
            package='teleop_core',
            executable='gazebo_scene_markers_node',
            name='gazebo_scene_markers_node',
            condition=IfCondition(rviz),
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        Node(
            package='teleop_core',
            executable='interactive_ee_marker_node',
            name='interactive_ee_marker_node',
            condition=IfCondition(PythonExpression([
                "'", enable_external_sdk, "' == 'true' and ('",
                enable_interactive_marker, "' == 'true' or ('",
                enable_interactive_marker, "' == 'auto' and '", rviz, "' == 'true'))",
            ])),
            output='screen',
            parameters=[{'use_sim_time': True, 'enable_soft_stop': False}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_file],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(rviz),
            output='screen',
        ),
    ])

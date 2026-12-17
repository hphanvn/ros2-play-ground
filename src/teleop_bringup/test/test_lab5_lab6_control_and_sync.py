"""Integration test for Labs 5 & 6: ros2_control HAL, 1 kHz RT bridge, zero-copy container, and time sync."""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from teleop_msgs.msg import LoopMetrics


@pytest.mark.launch_test
def generate_test_description():
    arm_desc_dir = get_package_share_directory('arm_description')
    arm_hw_dir = get_package_share_directory('arm_hardware')
    xacro_file = os.path.join(arm_desc_dir, 'urdf', 'six_dof_arm.urdf.xacro')
    controllers_yaml = os.path.join(arm_hw_dir, 'config', 'arm_controllers.yaml')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )
    ros2_control = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[controllers_yaml],
    )
    spawner_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
    )
    spawner_fwd = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['forward_position_controller', '--controller-manager', '/controller_manager'],
    )
    rt_bridge = Node(
        package='teleop_core',
        executable='rt_bridge_node',
        parameters=[{'enable_rt_priority': False}],
    )
    container = ComposableNodeContainer(
        name='test_zero_copy_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        composable_node_descriptions=[
            ComposableNode(
                package='teleop_core',
                plugin='teleop_core::SensorProducerComponent',
                name='sensor_producer',
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='teleop_core',
                plugin='teleop_core::ZeroCopyConsumerComponent',
                name='zero_copy_consumer',
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
    )
    time_sync = Node(
        package='teleop_tools',
        executable='time_sync_logger',
    )

    return LaunchDescription([
        rsp,
        ros2_control,
        spawner_jsb,
        spawner_fwd,
        rt_bridge,
        container,
        time_sync,
        launch_testing.actions.ReadyToTest(),
    ]), {}


class TestLab5Lab6ControlAndSync(unittest.TestCase):

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def _spin_until(self, node, predicate, timeout_sec: float = 15.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def test_ros2_control_rt_bridge_zero_copy_and_sync(self) -> None:
        node = rclpy.create_node('test_lab5_lab6_client')
        joint_states = []
        rt_metrics = []
        tx_ptr_msgs = []
        ptr_msgs = []
        skew_msgs = []

        node.create_subscription(JointState, '/joint_states', joint_states.append, 10)
        node.create_subscription(LoopMetrics, '/rt_bridge/loop_metrics', rt_metrics.append, 10)
        node.create_subscription(String, '/zero_copy/tx_ptr', tx_ptr_msgs.append, 10)
        node.create_subscription(String, '/zero_copy/last_ptr', ptr_msgs.append, 10)
        node.create_subscription(Float64, '/sync/skew_ms', skew_msgs.append, 10)
        fwd_pub = node.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)

        try:
            # 1. Wait for ros2_control joint_state_broadcaster to publish 6 finite joints
            self.assertTrue(
                self._spin_until(
                    node,
                    lambda: any(len(js.position) == 6 for js in joint_states),
                    timeout_sec=25.0,
                ),
                'Expected /joint_states with 6 joints from ros2_control',
            )
            latest_init = joint_states[-1]
            self.assertTrue(
                all(math.isfinite(p) for p in latest_init.position),
                f'Expected finite initial joint positions, got {latest_init.position}',
            )

            # 2. Command joint1 -> 0.45 rad via forward_position_controller and verify motion
            cmd = Float64MultiArray()
            cmd.data = [0.45, 0.25, -0.35, 0.0, 0.55, 0.0]

            def moved_to_target() -> bool:
                fwd_pub.publish(cmd)
                if not joint_states:
                    return False
                latest = joint_states[-1]
                if 'joint1' not in latest.name:
                    return False
                idx = latest.name.index('joint1')
                return latest.position[idx] > 0.20

            self.assertTrue(
                self._spin_until(node, moved_to_target, timeout_sec=10.0),
                'Expected joint1 to move toward 0.45 rad via forward_position_controller',
            )

            # 3. Verify 1 kHz RT bridge metrics
            self.assertTrue(
                self._spin_until(
                    node,
                    lambda: any(
                        m.window_samples > 0 and math.isfinite(m.jitter_p99_us) for m in rt_metrics
                    ),
                    timeout_sec=10.0,
                ),
                'Expected /rt_bridge/loop_metrics with window_samples > 0',
            )

            # 4. Verify zero-copy component pointer equality and time-sync skew
            def _parse_ptr(text: str):
                parts = dict(kv.split('=', 1) for kv in text.split())
                return parts.get('seq'), parts.get('addr')

            def _has_zero_copy_match() -> bool:
                tx_map = dict(_parse_ptr(m.data) for m in tx_ptr_msgs)
                rx_map = dict(_parse_ptr(m.data) for m in ptr_msgs)
                return any(seq in tx_map and tx_map[seq] == addr for seq, addr in rx_map.items())

            self.assertTrue(
                self._spin_until(
                    node,
                    lambda: _has_zero_copy_match() and len(skew_msgs) >= 3,
                    timeout_sec=10.0,
                ),
                'Expected matching zero-copy TX/RX pointer addresses and /sync/skew_ms messages',
            )
            self.assertTrue(all(s.data < 50.0 for s in skew_msgs))
        finally:
            node.destroy_node()


@launch_testing.post_shutdown_test()
class TestLab5Lab6Shutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

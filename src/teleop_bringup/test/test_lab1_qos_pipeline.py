"""Integration test for Lab 1 QoS & fault injection pipeline."""

import time
import unittest

from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from teleop_msgs.msg import LoopMetrics, TeleopCommand


@pytest.mark.launch_test
def generate_test_description():
    operator = Node(
        package='teleop_tools',
        executable='teleop_operator',
        name='teleop_operator',
        parameters=[{
            'mode': 'sine',
            'publish_rate_hz': 50.0,
            'qos_reliability': 'best_effort',
        }],
    )
    injector = Node(
        package='teleop_tools',
        executable='network_fault_injector',
        name='network_fault_injector',
        parameters=[{
            'base_latency_ms': 5.0,
            'jitter_ms': 10.0,
            'drop_rate': 0.05,
            'sub_qos_reliability': 'best_effort',
            'pub_qos_reliability': 'best_effort',
        }],
    )
    receiver = Node(
        package='teleop_core',
        executable='qos_receiver_node',
        name='qos_receiver',
        parameters=[{
            'qos_reliability': 'best_effort',
        }],
    )

    return LaunchDescription([
        operator,
        injector,
        receiver,
        launch_testing.actions.ReadyToTest(),
    ]), {
        'operator': operator,
        'injector': injector,
        'receiver': receiver,
    }


class TestLab1QosPipeline(unittest.TestCase):

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def test_receives_commands_and_metrics(self) -> None:
        node = rclpy.create_node('test_lab1_observer')
        cmds = []
        metrics = []

        qos = rclpy.qos.QoSProfile(
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
        )
        node.create_subscription(TeleopCommand, '/teleop/cmd', cmds.append, qos)
        node.create_subscription(LoopMetrics, '/teleop/loop_metrics', metrics.append, 10)

        try:
            deadline = time.monotonic() + 12.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if len(cmds) >= 10 and any(m.window_samples > 0 for m in metrics):
                    break

            self.assertGreaterEqual(len(cmds), 10, 'Expected >= 10 /teleop/cmd messages')
            self.assertTrue(
                any(m.window_samples > 0 for m in metrics),
                'Expected /teleop/loop_metrics with window_samples > 0',
            )
        finally:
            node.destroy_node()


@launch_testing.post_shutdown_test()
class TestLab1Shutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

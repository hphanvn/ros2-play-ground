"""Headless Gazebo Harmonic + gz_ros2_control integration test."""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from geometry_msgs.msg import WrenchStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


@pytest.mark.launch_test
def generate_test_description():
    arm_desc_dir = get_package_share_directory('arm_description')
    xacro_file = os.path.join(arm_desc_dir, 'urdf', 'six_dof_arm.urdf.xacro')
    world_file = os.path.join(arm_desc_dir, 'worlds', 'teleop_arena.sdf')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_file, ' use_gazebo:=true']),
        value_type=str,
    )

    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-s', world_file],
        output='screen',
    )
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )
    spawn_arm = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'six_dof_arm'],
    )
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/ee_wrench@geometry_msgs/msg/WrenchStamped[gz.msgs.Wrench',
        ],
    )
    spawner_jsb = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '45',
            '--switch-timeout', '30',
            '--service-call-timeout', '30',
        ],
    )
    spawner_fwd = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'forward_position_controller',
            '--controller-manager', '/controller_manager',
            '--controller-manager-timeout', '45',
            '--switch-timeout', '30',
            '--service-call-timeout', '30',
        ],
    )

    return LaunchDescription([
        gz_sim,
        rsp,
        spawn_arm,
        bridge,
        spawner_jsb,
        spawner_fwd,
        launch_testing.actions.ReadyToTest(),
    ]), {}


class TestSimGazebo(unittest.TestCase):

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def _spin_until(self, node, predicate, timeout_sec: float = 25.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def test_gazebo_physics_clock_and_gz_ros2_control(self) -> None:
        node = rclpy.create_node('test_sim_gazebo_client')
        clocks = []
        joint_states = []
        wrenches = []

        node.create_subscription(Clock, '/clock', clocks.append, 10)
        node.create_subscription(JointState, '/joint_states', joint_states.append, 10)
        node.create_subscription(WrenchStamped, '/ee_wrench', wrenches.append, 10)
        fwd_pub = node.create_publisher(Float64MultiArray, '/forward_position_controller/commands', 10)

        try:
            self.assertTrue(
                self._spin_until(node, lambda: len(clocks) >= 3, timeout_sec=45.0),
                'Expected /clock messages from Gazebo Harmonic',
            )
            self.assertTrue(
                self._spin_until(
                    node,
                    lambda: any(len(js.position) == 6 for js in joint_states),
                    timeout_sec=45.0,
                ),
                'Expected /joint_states with 6 joints from gz_ros2_control',
            )
            self.assertTrue(all(math.isfinite(p) for p in joint_states[-1].position))

            cmd = Float64MultiArray()
            cmd.data = [0.40, 0.25, -0.35, 0.0, 0.55, 0.0]

            def moved_in_gazebo() -> bool:
                fwd_pub.publish(cmd)
                latest = joint_states[-1]
                if 'joint1' not in latest.name:
                    return False
                idx = latest.name.index('joint1')
                return latest.position[idx] > 0.15

            self.assertTrue(
                self._spin_until(node, moved_in_gazebo, timeout_sec=15.0),
                'Expected joint1 to actuate toward 0.40 rad inside Gazebo Harmonic',
            )
            self.assertTrue(
                self._spin_until(node, lambda: len(wrenches) >= 2, timeout_sec=10.0),
                'Expected /ee_wrench messages from Gazebo Harmonic ForceTorque sensor',
            )
            latest_w = wrenches[-1].wrench
            self.assertTrue(
                all(math.isfinite(v) for v in (
                    latest_w.force.x, latest_w.force.y, latest_w.force.z,
                    latest_w.torque.x, latest_w.torque.y, latest_w.torque.z,
                )),
                'Expected finite /ee_wrench force and torque values',
            )
        finally:
            node.destroy_node()


@launch_testing.post_shutdown_test()
class TestSimGazeboShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info) -> None:
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])

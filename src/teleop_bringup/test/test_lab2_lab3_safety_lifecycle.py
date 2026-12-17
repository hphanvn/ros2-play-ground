"""End-to-end integration test for Labs 2 & 3: Lifecycle, Watchdog, SetTeleopMode, MoveToHome."""

import math
import time
import unittest

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
import pytest
import rclpy
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from teleop_msgs.action import MoveToHome
from teleop_msgs.msg import LoopMetrics
from teleop_msgs.srv import SetTeleopMode


@pytest.mark.launch_test
def generate_test_description():
    operator = Node(
        package='teleop_tools',
        executable='teleop_operator',
        name='teleop_operator',
        parameters=[{'mode': 'sine', 'publish_rate_hz': 50.0}],
    )
    injector = Node(
        package='teleop_tools',
        executable='network_fault_injector',
        name='network_fault_injector',
        parameters=[{
            'enabled': True,
            'blackout_duration_ms': 600.0,
        }],
    )
    safety = LifecycleNode(
        package='teleop_core',
        executable='safety_controller_node',
        name='safety_controller',
        namespace='',
        parameters=[{'watchdog_timeout_ms': 200}],
    )

    return LaunchDescription([
        operator,
        injector,
        safety,
        launch_testing.actions.ReadyToTest(),
    ]), {
        'operator': operator,
        'injector': injector,
        'safety': safety,
    }


class TestLab2Lab3SafetyLifecycle(unittest.TestCase):

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()

    @classmethod
    def tearDownClass(cls) -> None:
        rclpy.shutdown()

    def _spin_until(self, node, predicate, timeout_sec: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def _call_service(self, node, client, req, timeout_sec: float = 5.0):
        self.assertTrue(client.wait_for_service(timeout_sec=timeout_sec), 'Service not available')
        future = client.call_async(req)
        ok = self._spin_until(node, future.done, timeout_sec=timeout_sec)
        self.assertTrue(ok, 'Service call timed out')
        return future.result()

    def test_lifecycle_watchdog_mode_and_homing(self) -> None:
        node = rclpy.create_node('test_lab2_lab3_client')
        safe_twists = []
        metrics = []

        node.create_subscription(TwistStamped, '/teleop/safe_cmd', safe_twists.append, 10)
        node.create_subscription(LoopMetrics, '/teleop/loop_metrics', metrics.append, 10)

        change_state_cli = node.create_client(ChangeState, '/safety_controller/change_state')
        blackout_cli = node.create_client(Trigger, '/fault_injector/trigger_blackout')
        mode_cli = node.create_client(SetTeleopMode, '/teleop/set_mode')
        home_cli = ActionClient(node, MoveToHome, '/teleop/move_to_home')

        try:
            # 1. Configure and activate safety_controller via lifecycle service
            req_cfg = ChangeState.Request()
            req_cfg.transition.id = Transition.TRANSITION_CONFIGURE
            res_cfg = self._call_service(node, change_state_cli, req_cfg)
            self.assertTrue(res_cfg.success, 'Lifecycle configure failed')

            req_act = ChangeState.Request()
            req_act.transition.id = Transition.TRANSITION_ACTIVATE
            res_act = self._call_service(node, change_state_cli, req_act)
            self.assertTrue(res_act.success, 'Lifecycle activate failed')

            # 2. Confirm /teleop/safe_cmd outputs non-zero twists while healthy
            self.assertTrue(
                self._spin_until(
                    node,
                    lambda: any(
                        math.hypot(t.twist.linear.x, t.twist.linear.y) > 0.01 for t in safe_twists
                    ),
                    timeout_sec=8.0,
                ),
                'Expected non-zero /teleop/safe_cmd while healthy',
            )

            # 3. Trigger network blackout -> watchdog must enter WATCHDOG_SAFE_STOP & ramp to zero
            res_blk = self._call_service(node, blackout_cli, Trigger.Request())
            self.assertTrue(res_blk.success)

            self.assertTrue(
                self._spin_until(
                    node,
                    lambda: any(
                        m.watchdog_state == LoopMetrics.WATCHDOG_SAFE_STOP for m in metrics
                    ),
                    timeout_sec=5.0,
                ),
                'Expected WATCHDOG_SAFE_STOP after blackout',
            )

            # Wait for blackout to expire so incoming commands resume
            time.sleep(0.7)
            safe_twists.clear()
            self._spin_until(node, lambda: len(safe_twists) >= 5, timeout_sec=2.0)

            # 4. Re-clutch and switch to CAUTIOUS mode via /teleop/set_mode
            mode_req = SetTeleopMode.Request()
            mode_req.reset_estop = True
            mode_req.set_clutch = True
            mode_req.clutch_enabled = True
            mode_req.safety_mode = SetTeleopMode.Request.MODE_CAUTIOUS
            mode_res = self._call_service(node, mode_cli, mode_req)
            self.assertTrue(mode_res.success)
            self.assertEqual(mode_res.active_safety_mode, SetTeleopMode.Request.MODE_CAUTIOUS)

            metrics.clear()
            self.assertTrue(
                self._spin_until(
                    node,
                    lambda: any(m.watchdog_state == LoopMetrics.WATCHDOG_OK for m in metrics),
                    timeout_sec=5.0,
                ),
                'Expected WATCHDOG_OK after re-clutch',
            )

            # 5. Send MoveToHome action, verify feedback, cancel mid-motion
            self.assertTrue(home_cli.wait_for_server(timeout_sec=5.0), 'MoveToHome server missing')
            goal_msg = MoveToHome.Goal()
            goal_msg.duration_sec = 2.0
            feedbacks = []
            send_future = home_cli.send_goal_async(
                goal_msg, feedback_callback=lambda fb: feedbacks.append(fb.feedback)
            )
            self.assertTrue(self._spin_until(node, send_future.done, timeout_sec=5.0))
            goal_handle = send_future.result()
            self.assertTrue(goal_handle.accepted, 'MoveToHome goal should be accepted')

            self.assertTrue(
                self._spin_until(node, lambda: len(feedbacks) >= 2, timeout_sec=3.0),
                'Expected MoveToHome feedback before canceling',
            )
            cancel_future = goal_handle.cancel_goal_async()
            self.assertTrue(self._spin_until(node, cancel_future.done, timeout_sec=5.0))
            res_future = goal_handle.get_result_async()
            self.assertTrue(self._spin_until(node, res_future.done, timeout_sec=5.0))
            self.assertEqual(res_future.result().status, GoalStatus.STATUS_CANCELED)

            # 6. Send short MoveToHome and verify completion
            goal_msg2 = MoveToHome.Goal()
            goal_msg2.duration_sec = 0.3
            send_future2 = home_cli.send_goal_async(goal_msg2)
            self.assertTrue(self._spin_until(node, send_future2.done, timeout_sec=5.0))
            goal_handle2 = send_future2.result()
            self.assertTrue(goal_handle2.accepted)
            res_future2 = goal_handle2.get_result_async()
            self.assertTrue(self._spin_until(node, res_future2.done, timeout_sec=5.0))
            self.assertEqual(res_future2.result().status, GoalStatus.STATUS_SUCCEEDED)
            self.assertLess(res_future2.result().result.final_max_joint_error_rad, 1e-3)
        finally:
            node.destroy_node()


@launch_testing.post_shutdown_test()
class TestLab2Lab3Shutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info) -> None:
        launch_testing.asserts.assertExitCodes(proc_info)

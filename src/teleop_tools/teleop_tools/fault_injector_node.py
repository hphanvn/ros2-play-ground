"""ROS 2 network fault injector node sitting between /teleop/raw_cmd and /teleop/cmd."""

from typing import List

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger
from teleop_msgs.msg import TeleopCommand

from teleop_tools.fault_engine import FaultConfig, FaultInjectorEngine
from teleop_tools.qos_utils import make_qos_profile


class NetworkFaultInjectorNode(Node):
    """Simulates WAN latency, jitter, packet loss, reordering, and timed blackouts."""

    def __init__(self) -> None:
        super().__init__('network_fault_injector')

        self.declare_parameter('enabled', True)
        self.declare_parameter('base_latency_ms', 0.0)
        self.declare_parameter('jitter_ms', 0.0)
        self.declare_parameter('drop_rate', 0.0)
        self.declare_parameter('reorder_rate', 0.0)
        self.declare_parameter('blackout_active', False)
        self.declare_parameter('blackout_duration_ms', 500.0)
        self.declare_parameter('seed', 42)
        self.declare_parameter('sub_qos_reliability', 'best_effort')
        self.declare_parameter('pub_qos_reliability', 'best_effort')
        self.declare_parameter('qos_durability', 'volatile')
        self.declare_parameter('qos_depth', 1)

        self._config = FaultConfig(
            enabled=bool(self.get_parameter('enabled').value),
            base_latency_ms=float(self.get_parameter('base_latency_ms').value),
            jitter_ms=float(self.get_parameter('jitter_ms').value),
            drop_rate=float(self.get_parameter('drop_rate').value),
            reorder_rate=float(self.get_parameter('reorder_rate').value),
            blackout_active=bool(self.get_parameter('blackout_active').value),
            blackout_duration_ms=float(self.get_parameter('blackout_duration_ms').value),
            seed=int(self.get_parameter('seed').value),
        )
        self._engine = FaultInjectorEngine(self._config)

        sub_qos = make_qos_profile(
            str(self.get_parameter('sub_qos_reliability').value),
            str(self.get_parameter('qos_durability').value),
            int(self.get_parameter('qos_depth').value),
        )
        pub_qos = make_qos_profile(
            str(self.get_parameter('pub_qos_reliability').value),
            str(self.get_parameter('qos_durability').value),
            int(self.get_parameter('qos_depth').value),
        )

        self._sub = self.create_subscription(TeleopCommand, '/teleop/raw_cmd', self._on_cmd, sub_qos)
        self._pub = self.create_publisher(TeleopCommand, '/teleop/cmd', pub_qos)
        self._blackout_srv = self.create_service(
            Trigger, '/fault_injector/trigger_blackout', self._on_trigger_blackout
        )

        self._param_cb_handle = self.add_on_set_parameters_callback(self._on_params_changed)
        # Drain scheduled packets at 200 Hz so subscription callbacks never sleep/block.
        self._drain_timer = self.create_timer(0.005, self._on_drain_timer)

        self.get_logger().info(
            f"Fault injector ready (latency={self._config.base_latency_ms}ms, "
            f"jitter={self._config.jitter_ms}ms, drop={self._config.drop_rate}, "
            f"pub_qos={self.get_parameter('pub_qos_reliability').value})"
        )

    def _on_params_changed(self, params: List[Parameter]) -> SetParametersResult:
        candidate = FaultConfig(
            enabled=self._config.enabled,
            base_latency_ms=self._config.base_latency_ms,
            jitter_ms=self._config.jitter_ms,
            drop_rate=self._config.drop_rate,
            reorder_rate=self._config.reorder_rate,
            blackout_active=self._config.blackout_active,
            blackout_duration_ms=self._config.blackout_duration_ms,
            seed=self._config.seed,
        )
        for p in params:
            if p.name == 'enabled':
                candidate.enabled = bool(p.value)
            elif p.name == 'base_latency_ms':
                if float(p.value) < 0.0:
                    return SetParametersResult(successful=False, reason='base_latency_ms must be >= 0')
                candidate.base_latency_ms = float(p.value)
            elif p.name == 'jitter_ms':
                if float(p.value) < 0.0:
                    return SetParametersResult(successful=False, reason='jitter_ms must be >= 0')
                candidate.jitter_ms = float(p.value)
            elif p.name == 'drop_rate':
                if not (0.0 <= float(p.value) <= 1.0):
                    return SetParametersResult(successful=False, reason='drop_rate must be in [0.0, 1.0]')
                candidate.drop_rate = float(p.value)
            elif p.name == 'reorder_rate':
                if not (0.0 <= float(p.value) <= 1.0):
                    return SetParametersResult(successful=False, reason='reorder_rate must be in [0.0, 1.0]')
                candidate.reorder_rate = float(p.value)
            elif p.name == 'blackout_active':
                candidate.blackout_active = bool(p.value)
            elif p.name == 'blackout_duration_ms':
                if float(p.value) < 0.0:
                    return SetParametersResult(successful=False, reason='blackout_duration_ms must be >= 0')
                candidate.blackout_duration_ms = float(p.value)
            elif p.name == 'seed':
                candidate.seed = int(p.value)

        self._config = candidate
        self._engine.update_config(candidate)
        return SetParametersResult(successful=True)

    def _on_cmd(self, msg: TeleopCommand) -> None:
        now_ns = self.get_clock().now().nanoseconds
        self._engine.ingest(now_ns, msg)

    def _on_drain_timer(self) -> None:
        now_ns = self.get_clock().now().nanoseconds
        for msg in self._engine.pop_ready(now_ns):
            self._pub.publish(msg)

    def _on_trigger_blackout(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        now_ns = self.get_clock().now().nanoseconds
        self._engine.trigger_blackout(now_ns, self._config.blackout_duration_ms)
        res.success = True
        res.message = f'Triggered {self._config.blackout_duration_ms:.0f} ms network blackout'
        self.get_logger().warn(res.message)
        return res


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NetworkFaultInjectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

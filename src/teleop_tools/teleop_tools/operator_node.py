"""Operator input simulator publishing TeleopCommand on /teleop/raw_cmd."""

import math
import select
import sys
import termios
import tty
from typing import List, Optional

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from teleop_msgs.msg import TeleopCommand

from teleop_tools.qos_utils import make_qos_profile


class TeleopOperatorNode(Node):
    """Generates smooth scripted sine trajectories or non-blocking keyboard commands."""

    def __init__(self) -> None:
        super().__init__('teleop_operator')

        self.declare_parameter('mode', 'sine')
        self.declare_parameter('publish_rate_hz', 50.0)
        self.declare_parameter('clutch_engaged', True)
        self.declare_parameter('amplitude_linear', 0.15)
        self.declare_parameter('amplitude_angular', 0.25)
        self.declare_parameter('sine_freq_hz', 0.25)
        self.declare_parameter('qos_reliability', 'best_effort')
        self.declare_parameter('qos_durability', 'volatile')
        self.declare_parameter('qos_depth', 1)

        self._mode = str(self.get_parameter('mode').value)
        self._rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self._clutch_engaged = bool(self.get_parameter('clutch_engaged').value)
        self._amp_lin = float(self.get_parameter('amplitude_linear').value)
        self._amp_ang = float(self.get_parameter('amplitude_angular').value)
        self._sine_freq = float(self.get_parameter('sine_freq_hz').value)

        qos = make_qos_profile(
            str(self.get_parameter('qos_reliability').value),
            str(self.get_parameter('qos_durability').value),
            int(self.get_parameter('qos_depth').value),
        )

        # Publish to /teleop/raw_cmd so the fault injector can sit inline before /teleop/cmd.
        self._pub = self.create_publisher(TeleopCommand, '/teleop/raw_cmd', qos)

        self._seq = 0
        self._start_ns = self.get_clock().now().nanoseconds
        self._kbd_lin = [0.0, 0.0, 0.0]
        self._kbd_ang_z = 0.0
        self._gripper_cmd = 0.0
        self._termios_attr: Optional[list] = None
        if self._mode == 'keyboard':
            self._enable_cbreak()

        self._param_cb_handle = self.add_on_set_parameters_callback(self._on_params_changed)
        period = 1.0 / max(1.0, self._rate_hz)
        self._timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f"Operator started (mode={self._mode}, rate={self._rate_hz:.1f}Hz, "
            f"qos={self.get_parameter('qos_reliability').value})"
        )

    def _enable_cbreak(self) -> None:
        if sys.stdin.isatty() and self._termios_attr is None:
            fd = sys.stdin.fileno()
            self._termios_attr = termios.tcgetattr(fd)
            tty.setcbreak(fd)

    def restore_terminal(self) -> None:
        if self._termios_attr is not None and sys.stdin.isatty():
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self._termios_attr)
            self._termios_attr = None

    def _on_params_changed(self, params: List[Parameter]) -> SetParametersResult:
        for param in params:
            if param.name == 'mode':
                if param.value not in ('sine', 'keyboard'):
                    return SetParametersResult(successful=False, reason="mode must be 'sine' or 'keyboard'")
                self._mode = str(param.value)
                if self._mode == 'keyboard':
                    self._enable_cbreak()
                else:
                    self.restore_terminal()
            elif param.name == 'clutch_engaged':
                self._clutch_engaged = bool(param.value)
            elif param.name == 'amplitude_linear':
                self._amp_lin = float(param.value)
            elif param.name == 'amplitude_angular':
                self._amp_ang = float(param.value)
            elif param.name == 'sine_freq_hz':
                self._sine_freq = float(param.value)
        return SetParametersResult(successful=True)

    def _poll_keyboard(self) -> None:
        if not sys.stdin.isatty():
            return
        ready, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not ready:
            return
        ch = sys.stdin.read(1).lower()
        step = self._amp_lin
        if ch == 'w':
            self._kbd_lin = [step, 0.0, 0.0]
        elif ch == 's':
            self._kbd_lin = [-step, 0.0, 0.0]
        elif ch == 'a':
            self._kbd_lin = [0.0, step, 0.0]
        elif ch == 'd':
            self._kbd_lin = [0.0, -step, 0.0]
        elif ch == 'q':
            self._kbd_lin = [0.0, 0.0, step]
        elif ch == 'e':
            self._kbd_lin = [0.0, 0.0, -step]
        elif ch == 'j':
            self._kbd_ang_z = self._amp_ang
        elif ch == 'l':
            self._kbd_ang_z = -self._amp_ang
        elif ch == ' ':
            self._clutch_engaged = not self._clutch_engaged
        elif ch == 'g':
            self._gripper_cmd = 1.0 if self._gripper_cmd < 0.5 else 0.0
        elif ch == 'x':
            self._kbd_lin = [0.0, 0.0, 0.0]
            self._kbd_ang_z = 0.0

    def _on_timer(self) -> None:
        now = self.get_clock().now()
        now_ns = now.nanoseconds
        if now_ns <= 0:
            return
        if self._start_ns <= 0:
            self._start_ns = now_ns
        elapsed_s = (now_ns - self._start_ns) * 1e-9

        self._seq += 1
        msg = TeleopCommand()
        msg.seq = self._seq
        msg.stamp = now.to_msg()
        msg.delta_pose.header.stamp = msg.stamp
        msg.delta_pose.header.frame_id = 'base_link'

        if self._mode == 'keyboard':
            self._poll_keyboard()
            msg.delta_pose.twist.linear.x = self._kbd_lin[0]
            msg.delta_pose.twist.linear.y = self._kbd_lin[1]
            msg.delta_pose.twist.linear.z = self._kbd_lin[2]
            msg.delta_pose.twist.angular.z = self._kbd_ang_z
        else:
            omega = 2.0 * math.pi * self._sine_freq
            msg.delta_pose.twist.linear.x = self._amp_lin * math.sin(omega * elapsed_s)
            msg.delta_pose.twist.linear.y = self._amp_lin * math.cos(omega * elapsed_s)
            msg.delta_pose.twist.linear.z = 0.5 * self._amp_lin * math.sin(2.0 * omega * elapsed_s)
            msg.delta_pose.twist.angular.z = self._amp_ang * math.sin(omega * elapsed_s)
            self._gripper_cmd = 0.5 * (1.0 + math.sin(omega * elapsed_s))

        msg.clutch_engaged = self._clutch_engaged
        msg.gripper_cmd = float(self._gripper_cmd)
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TeleopOperatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.restore_terminal()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

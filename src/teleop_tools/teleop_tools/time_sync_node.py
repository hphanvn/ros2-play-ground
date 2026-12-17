"""ApproximateTimeSynchronizer node pairing /wrist_cam/image_raw and /joint_states."""

import message_filters
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64


class TimeSyncLoggerNode(Node):
    """Measures live timestamp alignment skew between wrist camera frames and joint states."""

    def __init__(self) -> None:
        super().__init__('time_sync_logger')
        self.declare_parameter('slop_sec', 0.05)
        self.declare_parameter('queue_size', 20)

        slop = float(self.get_parameter('slop_sec').value)
        qsize = int(self.get_parameter('queue_size').value)

        self._skew_pub = self.create_publisher(Float64, '/sync/skew_ms', 10)
        self._img_sub = message_filters.Subscriber(self, Image, '/wrist_cam/image_raw')
        self._js_sub = message_filters.Subscriber(self, JointState, '/joint_states')

        self._sync = message_filters.ApproximateTimeSynchronizer(
            [self._img_sub, self._js_sub], queue_size=qsize, slop=slop
        )
        self._sync.registerCallback(self._on_synced)
        self._count = 0

        self.get_logger().info(f'TimeSyncLogger ready (slop={slop*1000:.1f} ms, queue={qsize})')

    def _on_synced(self, img: Image, js: JointState) -> None:
        t_img_ns = img.header.stamp.sec * 1_000_000_000 + img.header.stamp.nanosec
        t_js_ns = js.header.stamp.sec * 1_000_000_000 + js.header.stamp.nanosec
        skew_ms = abs(t_img_ns - t_js_ns) * 1e-6

        out = Float64()
        out.data = skew_ms
        self._skew_pub.publish(out)

        self._count += 1
        if self._count % 20 == 1:
            self.get_logger().info(f'Synced pair #{self._count}: skew={skew_ms:.3f} ms')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TimeSyncLoggerNode()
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

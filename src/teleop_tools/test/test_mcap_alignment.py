"""Unit tests for MCAP timestamp alignment computation and rosbag2_py round-trip."""

from pathlib import Path

from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
import rosbag2_py
from sensor_msgs.msg import Image, JointState
from teleop_tools.mcap_inspector import analyze_mcap_alignment, compute_alignment_skew_ms, main as inspector_main


def test_compute_alignment_skew_ms_nearest_neighbor() -> None:
    img_ns = [100_000_000, 150_000_000, 200_000_000]
    js_ns = [98_000_000, 153_000_000, 199_000_000]
    stats = compute_alignment_skew_ms(img_ns, js_ns)
    assert stats['count'] == 3
    assert stats['min_ms'] == 1.0
    assert stats['max_ms'] == 3.0


def test_mcap_writer_and_inspector_round_trip(tmp_path: Path) -> None:
    bag_dir = str(tmp_path / 'test_episode_mcap')
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
        rosbag2_py.ConverterOptions(
            input_serialization_format='cdr', output_serialization_format='cdr'
        ),
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=0, name='/wrist_cam/image_raw', type='sensor_msgs/msg/Image', serialization_format='cdr'
        )
    )
    writer.create_topic(
        rosbag2_py.TopicMetadata(
            id=1, name='/joint_states', type='sensor_msgs/msg/JointState', serialization_format='cdr'
        )
    )

    for i in range(5):
        t_js_ns = 1_000_000_000 + i * 50_000_000
        t_img_ns = t_js_ns + 4_000_000  # 4 ms skew

        js = JointState()
        js.header.stamp = Time(sec=t_js_ns // 1_000_000_000, nanosec=t_js_ns % 1_000_000_000)
        js.name = ['joint1']
        js.position = [0.1 * i]
        writer.write('/joint_states', serialize_message(js), t_js_ns)

        img = Image()
        img.header.stamp = Time(sec=t_img_ns // 1_000_000_000, nanosec=t_img_ns % 1_000_000_000)
        img.width = 4
        img.height = 4
        img.encoding = 'rgb8'
        writer.write('/wrist_cam/image_raw', serialize_message(img), t_img_ns)

    del writer

    stats = analyze_mcap_alignment(bag_dir)
    assert stats['count'] == 5
    assert abs(stats['p50_ms'] - 4.0) < 1e-6
    assert abs(stats['max_ms'] - 4.0) < 1e-6
    assert inspector_main([bag_dir, '--max-skew-ms', '10.0']) == 0
    assert inspector_main([bag_dir, '--max-skew-ms', '1.0']) == 1

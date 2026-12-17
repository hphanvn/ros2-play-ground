"""MCAP bag inspector verifying timestamp alignment between wrist camera and joint states."""

import argparse
from bisect import bisect_left
import sys
from typing import Dict, List

from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message


def compute_alignment_skew_ms(img_stamps_ns: List[int], js_stamps_ns: List[int]) -> Dict[str, float]:
    """Pair each image timestamp with its nearest joint_state timestamp and compute skew stats."""
    if not img_stamps_ns or not js_stamps_ns:
        return {'count': 0, 'min_ms': 0.0, 'p50_ms': 0.0, 'p95_ms': 0.0, 'max_ms': 0.0}

    js_sorted = sorted(js_stamps_ns)
    skews_ms: List[float] = []

    for t_img in img_stamps_ns:
        idx = bisect_left(js_sorted, t_img)
        candidates = []
        if idx < len(js_sorted):
            candidates.append(abs(js_sorted[idx] - t_img))
        if idx > 0:
            candidates.append(abs(js_sorted[idx - 1] - t_img))
        skews_ms.append(min(candidates) * 1e-6)

    skews_ms.sort()
    n = len(skews_ms)
    return {
        'count': n,
        'min_ms': skews_ms[0],
        'p50_ms': skews_ms[int(0.50 * (n - 1))],
        'p95_ms': skews_ms[int(0.95 * (n - 1))],
        'max_ms': skews_ms[-1],
    }


def analyze_mcap_alignment(
    bag_path: str,
    image_topic: str = '/wrist_cam/image_raw',
    joint_topic: str = '/joint_states',
) -> Dict[str, float]:
    """Read an MCAP bag via rosbag2_py and compute header-timestamp alignment skew."""
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='mcap')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr', output_serialization_format='cdr'
    )
    reader.open(storage_options, converter_options)

    type_map = {t.name: t.type for t in reader.get_all_topics_and_types()}
    img_cls = get_message(type_map[image_topic]) if image_topic in type_map else None
    js_cls = get_message(type_map[joint_topic]) if joint_topic in type_map else None

    img_stamps: List[int] = []
    js_stamps: List[int] = []

    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == image_topic and img_cls is not None:
            msg = deserialize_message(data, img_cls)
            img_stamps.append(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)
        elif topic == joint_topic and js_cls is not None:
            msg = deserialize_message(data, js_cls)
            js_stamps.append(msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec)

    return compute_alignment_skew_ms(img_stamps, js_stamps)


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description='Inspect MCAP wrist-camera vs joint-state skew')
    parser.add_argument('bag_path', help='Path to recorded rosbag2 MCAP directory')
    parser.add_argument('--image-topic', default='/wrist_cam/image_raw')
    parser.add_argument('--joint-topic', default='/joint_states')
    parser.add_argument('--max-skew-ms', type=float, default=50.0)
    args = parser.parse_args(argv)

    stats = analyze_mcap_alignment(args.bag_path, args.image_topic, args.joint_topic)
    print(
        f"MCAP alignment ({args.bag_path}): pairs={stats['count']} "
        f"min={stats['min_ms']:.3f}ms p50={stats['p50_ms']:.3f}ms "
        f"p95={stats['p95_ms']:.3f}ms max={stats['max_ms']:.3f}ms"
    )
    if stats['count'] == 0 or stats['p95_ms'] > args.max_skew_ms:
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())

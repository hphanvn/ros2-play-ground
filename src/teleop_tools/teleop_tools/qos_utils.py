"""DDS QoS helper utilities for teleoperation nodes."""

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


def make_qos_profile(
    reliability: str,
    durability: str = 'volatile',
    depth: int = 1,
) -> QoSProfile:
    """Build a QoSProfile from string parameter names.

    Teleop command streams typically prefer BEST_EFFORT + VOLATILE + KEEP_LAST(1)
    so stale packets are never retransmitted after a WAN hiccup (avoiding
    head-of-line blocking and bursty catch-up motion).
    """
    rel_key = reliability.strip().lower()
    if rel_key == 'reliable':
        rel_policy = ReliabilityPolicy.RELIABLE
    elif rel_key == 'best_effort':
        rel_policy = ReliabilityPolicy.BEST_EFFORT
    else:
        raise ValueError(f"Unsupported reliability '{reliability}'; expected 'best_effort' or 'reliable'")

    dur_key = durability.strip().lower()
    if dur_key == 'transient_local':
        dur_policy = DurabilityPolicy.TRANSIENT_LOCAL
    elif dur_key == 'volatile':
        dur_policy = DurabilityPolicy.VOLATILE
    else:
        raise ValueError(f"Unsupported durability '{durability}'; expected 'volatile' or 'transient_local'")

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=max(1, int(depth)),
        reliability=rel_policy,
        durability=dur_policy,
    )

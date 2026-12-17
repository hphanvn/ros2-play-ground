"""Unit tests for the pure-Python FaultInjectorEngine."""

from teleop_tools.fault_engine import FaultConfig, FaultInjectorEngine


def test_passthrough_preserves_order() -> None:
    engine = FaultInjectorEngine(FaultConfig(enabled=False))
    for seq in (1, 2, 3):
        assert engine.ingest(1_000_000 * seq, seq) is True

    ready = engine.pop_ready(10_000_000)
    assert ready == [1, 2, 3]
    assert engine.dropped_count == 0
    assert engine.forwarded_count == 3


def test_drop_rate_full_and_partial() -> None:
    all_drop = FaultInjectorEngine(FaultConfig(drop_rate=1.0, seed=1))
    for seq in range(10):
        assert all_drop.ingest(seq * 1_000_000, seq) is False
    assert all_drop.dropped_count == 10
    assert all_drop.pop_ready(1_000_000_000) == []

    half_drop = FaultInjectorEngine(FaultConfig(drop_rate=0.5, seed=7))
    for seq in range(200):
        half_drop.ingest(seq * 1_000_000, seq)
    assert 60 <= half_drop.dropped_count <= 140


def test_latency_and_jitter_bounds() -> None:
    engine = FaultInjectorEngine(FaultConfig(base_latency_ms=50.0, jitter_ms=20.0, seed=42))
    t0 = 1_000_000_000
    assert engine.ingest(t0, 'pkt') is True

    # Before base_latency_ms, nothing can be released.
    assert engine.pop_ready(t0 + 49_000_000) == []
    # At or after base_latency_ms + jitter_ms, it must be released.
    assert engine.pop_ready(t0 + 70_000_000) == ['pkt']


def test_reordering_can_overtake() -> None:
    engine = FaultInjectorEngine(
        FaultConfig(base_latency_ms=0.0, jitter_ms=0.0, reorder_rate=1.0, seed=42)
    )
    engine.ingest(0, 1)
    engine.update_config(FaultConfig(base_latency_ms=0.0, jitter_ms=0.0, reorder_rate=0.0, seed=42))
    engine.ingest(1_000_000, 2)

    # At 5ms, packet 2 (no extra delay) is ready while packet 1 (delayed >=25ms) is still held.
    assert engine.pop_ready(5_000_000) == [2]
    assert engine.pop_ready(30_000_000) == [1]


def test_timed_blackout_blocks_then_recovers() -> None:
    engine = FaultInjectorEngine(FaultConfig(blackout_duration_ms=200.0))
    t0 = 1_000_000_000
    engine.trigger_blackout(t0)

    assert engine.is_blackout(t0 + 100_000_000) is True
    assert engine.ingest(t0 + 100_000_000, 1) is False

    # After 200ms, blackout automatically expires.
    assert engine.is_blackout(t0 + 200_000_000) is False
    assert engine.ingest(t0 + 200_000_000, 2) is True
    assert engine.pop_ready(t0 + 200_000_000) == [2]

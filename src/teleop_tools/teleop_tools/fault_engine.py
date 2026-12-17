"""Deterministic, pure-Python network fault injection engine (no rclpy dependency)."""

from dataclasses import dataclass
import heapq
import random
from typing import Any, List, Optional, Tuple


@dataclass
class FaultConfig:
    """Configuration for simulated WAN latency, jitter, drops, reordering, and blackouts."""

    enabled: bool = True
    base_latency_ms: float = 0.0
    jitter_ms: float = 0.0
    drop_rate: float = 0.0
    reorder_rate: float = 0.0
    blackout_active: bool = False
    blackout_duration_ms: float = 500.0
    seed: int = 42


class FaultInjectorEngine:
    """Schedules delayed/reordered packets in a min-heap without blocking callers."""

    def __init__(self, config: Optional[FaultConfig] = None) -> None:
        self.config = config if config is not None else FaultConfig()
        self._rng = random.Random(self.config.seed)
        self._heap: List[Tuple[int, int, Any]] = []
        self._tie_breaker = 0
        self._blackout_until_ns: Optional[int] = None

        self.received_count = 0
        self.dropped_count = 0
        self.forwarded_count = 0
        self.reordered_injected_count = 0

    def update_config(self, config: FaultConfig) -> None:
        """Apply updated fault parameters; re-seed RNG only if seed changed."""
        seed_changed = config.seed != self.config.seed
        self.config = config
        if seed_changed:
            self._rng.seed(self.config.seed)

    def trigger_blackout(self, now_ns: int, duration_ms: Optional[float] = None) -> int:
        """Start a timed communication blackout; returns the blackout end timestamp (ns)."""
        dur_ms = self.config.blackout_duration_ms if duration_ms is None else duration_ms
        dur_ns = max(0, int(dur_ms * 1_000_000))
        self._blackout_until_ns = now_ns + dur_ns
        return self._blackout_until_ns

    def clear_blackout(self) -> None:
        """Immediately end any active timed or manual blackout."""
        self._blackout_until_ns = None
        self.config.blackout_active = False

    def is_blackout(self, now_ns: int) -> bool:
        """Return True if manual or timed blackout is currently active."""
        if self.config.blackout_active:
            return True
        if self._blackout_until_ns is not None:
            if now_ns < self._blackout_until_ns:
                return True
            self._blackout_until_ns = None
        return False

    def ingest(self, now_ns: int, payload: Any) -> bool:
        """Accept a packet at `now_ns`; returns False if dropped or blacked out."""
        self.received_count += 1

        if not self.config.enabled:
            self._tie_breaker += 1
            heapq.heappush(self._heap, (now_ns, self._tie_breaker, payload))
            return True

        if self.is_blackout(now_ns):
            self.dropped_count += 1
            return False

        if self.config.drop_rate > 0.0 and self._rng.random() < self.config.drop_rate:
            self.dropped_count += 1
            return False

        base_ms = max(0.0, self.config.base_latency_ms)
        jitter_ms = max(0.0, self.config.jitter_ms)
        delay_ms = base_ms + (self._rng.uniform(0.0, jitter_ms) if jitter_ms > 0.0 else 0.0)

        # Inject reordering by holding this packet slightly longer so subsequent packets overtake it.
        if self.config.reorder_rate > 0.0 and self._rng.random() < self.config.reorder_rate:
            extra_ms = max(25.0, base_ms + jitter_ms + 25.0)
            delay_ms += extra_ms
            self.reordered_injected_count += 1

        release_ns = now_ns + int(delay_ms * 1_000_000)
        self._tie_breaker += 1
        heapq.heappush(self._heap, (release_ns, self._tie_breaker, payload))
        return True

    def pop_ready(self, now_ns: int) -> List[Any]:
        """Pop and return all payloads whose scheduled release time <= `now_ns`."""
        ready: List[Any] = []
        while self._heap and self._heap[0][0] <= now_ns:
            _, _, payload = heapq.heappop(self._heap)
            self.forwarded_count += 1
            ready.append(payload)
        return ready

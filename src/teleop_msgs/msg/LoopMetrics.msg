# Real-time control loop jitter and safety watchdog telemetry.

uint8 WATCHDOG_OK=0
uint8 WATCHDOG_SAFE_STOP=1
uint8 WATCHDOG_ESTOP=2

# Sample window publication timestamp
builtin_interfaces/Time stamp

# Control loop period jitter percentiles (microseconds) over the last window
float64 jitter_p50_us
float64 jitter_p95_us
float64 jitter_p99_us

# Cumulative number of dropped, stale, or out-of-order command packets
uint64 dropped_packet_count

# Current safety watchdog state (WATCHDOG_*)
uint8 watchdog_state

# Number of control loop ticks aggregated in this metrics window
uint32 window_samples

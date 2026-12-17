#!/usr/bin/env python3
"""Zero-ROS standalone UDP smoke test for the external_sdk_bridge interface."""

import argparse
import math
import socket
import struct
import sys
import time

MAGIC = 0x50475344
VERSION = 1
NUM_JOINTS = 6

MODE_IDLE = 0
MODE_EXTERNAL_ACTIVE = 1
MODE_LIMIT_VIOLATION = 2

CMD_HOLD = 0
CMD_POSITION = 1

STATE_FMT = "<IHBBQII6d6d6d"
CMD_FMT = "<IHBBII6d6d"
STATE_SIZE = struct.calcsize(STATE_FMT)
CMD_SIZE = struct.calcsize(CMD_FMT)

assert STATE_SIZE == 168, f"Expected 168B state packet, got {STATE_SIZE}"
assert CMD_SIZE == 112, f"Expected 112B command packet, got {CMD_SIZE}"


def unpack_state(data: bytes):
    unpacked = struct.unpack(STATE_FMT, data)
    magic, version, robot_mode, _res, timestamp_ns, seq_num, _res2 = unpacked[:7]
    q = list(unpacked[7:13])
    dq = list(unpacked[13:19])
    tau = list(unpacked[19:25])
    return magic, version, robot_mode, timestamp_ns, seq_num, q, dq, tau


def pack_cmd(cmd_mode: int, seq_num: int, q_target, dq_target) -> bytes:
    return struct.pack(
        CMD_FMT,
        MAGIC,
        VERSION,
        cmd_mode,
        0,
        seq_num,
        0,
        *q_target,
        *dq_target,
    )


def drain_latest_state(rx_sock: socket.socket, timeout_sec: float = 0.05):
    rx_sock.settimeout(timeout_sec)
    latest = None
    count = 0
    while True:
        try:
            data, _ = rx_sock.recvfrom(512)
        except socket.timeout:
            break
        except BlockingIOError:
            break
        if len(data) == STATE_SIZE:
            pkt = unpack_state(data)
            if pkt[0] == MAGIC and pkt[1] == VERSION:
                latest = pkt
                count += 1
        rx_sock.settimeout(0.0)
    return latest, count


def main() -> int:
    parser = argparse.ArgumentParser(description="Smoke-test external_sdk_bridge UDP interface.")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--cmd-port", type=int, default=9000)
    parser.add_argument("--state-port", type=int, default=9001)
    parser.add_argument("--duration", type=float, default=3.0)
    parser.add_argument("--amplitude", type=float, default=0.25)
    parser.add_argument("--freq-hz", type=float, default=0.5)
    args = parser.parse_args()

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx_sock, \
         socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx_sock:
        rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        rx_sock.bind((args.host, args.state_port))

        print(f"[1/4] Listening on {args.host}:{args.state_port} for 1.0 s to measure rate...")
        t_start = time.monotonic()
        pkt_count = 0
        initial_q = None
        while time.monotonic() - t_start < 1.0:
            pkt, n = drain_latest_state(rx_sock, timeout_sec=0.05)
            pkt_count += n
            if pkt is not None and initial_q is None:
                initial_q = pkt[5]

        if initial_q is None or pkt_count == 0:
            print("FAIL: No RobotStatePacket received from bridge.", file=sys.stderr)
            return 1

        rate_hz = pkt_count / max(1e-6, time.monotonic() - t_start)
        print(
            f"      Received {pkt_count} packets (~{rate_hz:.1f} Hz), "
            f"initial q={[round(v, 3) for v in initial_q]}"
        )
        if rate_hz < 50.0:
            print(f"FAIL: State rate {rate_hz:.1f} Hz below expected >= 50 Hz.", file=sys.stderr)
            return 1

        print(
            f"[2/4] Streaming {args.duration:.1f} s sine wave on joint1 "
            f"(amp={args.amplitude} rad, f={args.freq_hz} Hz) to {args.host}:{args.cmd_port}..."
        )
        seq = 1
        t_motion_start = time.monotonic()
        q_min_seen = initial_q[0]
        q_max_seen = initial_q[0]
        saw_active = False
        zeros = [0.0] * NUM_JOINTS

        while True:
            elapsed = time.monotonic() - t_motion_start
            if elapsed >= args.duration:
                break
            q_cmd = list(initial_q)
            q_cmd[0] = initial_q[0] + args.amplitude * math.sin(2.0 * math.pi * args.freq_hz * elapsed)
            tx_sock.sendto(pack_cmd(CMD_POSITION, seq, q_cmd, zeros), (args.host, args.cmd_port))
            seq += 1

            pkt, _ = drain_latest_state(rx_sock, timeout_sec=0.005)
            if pkt is not None:
                if pkt[2] == MODE_EXTERNAL_ACTIVE:
                    saw_active = True
                q_min_seen = min(q_min_seen, pkt[5][0])
                q_max_seen = max(q_max_seen, pkt[5][0])
            time.sleep(0.01)

        excursion = q_max_seen - q_min_seen
        print(
            f"      Active={saw_active}, joint1 range=[{q_min_seen:.3f}, {q_max_seen:.3f}] "
            f"(excursion={excursion:.3f} rad)"
        )
        if not saw_active or excursion < 0.15:
            print("FAIL: Robot did not enter EXTERNAL_CONTROL_ACTIVE or move joint1.", file=sys.stderr)
            return 2

        print("[3/4] Stopping commands for 0.8 s to verify 500 ms watchdog -> IDLE hold...")
        time.sleep(0.8)
        pkt, _ = drain_latest_state(rx_sock, timeout_sec=0.1)
        if pkt is None:
            print("FAIL: State stream stopped after command timeout.", file=sys.stderr)
            return 3

        final_mode = pkt[2]
        final_q = pkt[5]
        print(f"      Post-watchdog mode={final_mode} (expected 0=IDLE), q={[round(v, 3) for v in final_q]}")
        if final_mode != MODE_IDLE:
            print(f"FAIL: Expected robot_mode=0 (IDLE), got {final_mode}.", file=sys.stderr)
            return 4

        time.sleep(0.15)
        pkt2, _ = drain_latest_state(rx_sock, timeout_sec=0.1)
        if pkt2 is None:
            print("FAIL: State stream stopped during hold verification.", file=sys.stderr)
            return 5
        max_drift = max(abs(a - b) for a, b in zip(final_q, pkt2[5]))
        if max_drift >= 0.01:
            print(f"FAIL: Joint position drifted by {max_drift:.4f} rad while in IDLE hold.", file=sys.stderr)
            return 6

        print("[4/4] PASS: External SDK UDP bridge verified end-to-end.")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())

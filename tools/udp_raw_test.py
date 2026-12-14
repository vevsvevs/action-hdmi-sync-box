#!/usr/bin/env python3
"""Replay the Sync Box local test over UDP and report sender timing."""

import argparse
import secrets
import socket
import struct
import time


FPS = 60
SECOND_NS = 1_000_000_000
FRAME_NS = SECOND_NS // FPS
MIN_TX_GAP_NS = FRAME_NS // 2
LATE_TX_GAP_NS = FRAME_NS + MIN_TX_GAP_NS
SPIN_MARGIN_NS = 1_000_000
HALF_CYCLE = 2 * FPS
PATTERN_FRAMES = 8 * FPS
TOTAL_FRAMES = 2 * PATTERN_FRAMES
MAX_LEVEL = 160
TRAILER = struct.Struct("!4sIIIB")


def rgb_frame(zones, frame):
    """Keep these samples identical to fill_udp_test_rgb in udp_test.h."""
    phase = frame % (2 * HALF_CYCLE)
    ramp = min(phase, 2 * HALF_CYCLE - phase)
    center_zone = (zones - 1) // 2
    if frame < PATTERN_FRAMES:
        level = (MAX_LEVEL * ramp + HALF_CYCLE // 2) // HALF_CYCLE
        levels = [level if abs(zone - center_zone) <= 1 else 0 for zone in range(zones)]
    else:
        spot_center = (zones - 1) * ramp
        levels = [
            (MAX_LEVEL * max(2 * HALF_CYCLE - abs(zone * HALF_CYCLE - spot_center), 0) + HALF_CYCLE)
            // (2 * HALF_CYCLE)
            for zone in range(zones)
        ]
    return bytes(channel for level in levels for channel in (level, level, level))


def wait_until(deadline, spin_ns):
    now = time.perf_counter_ns()
    sleep_until = deadline - spin_ns
    if now < sleep_until:
        time.sleep((sleep_until - now) / SECOND_NS)
        now = time.perf_counter_ns()
        # Leave enough time for a coarse sleeper to wake up before the deadline.
        spin_ns = min(FRAME_NS, max(spin_ns, now - sleep_until + SPIN_MARGIN_NS))
    while now < deadline:
        now = time.perf_counter_ns()
    return now, spin_ns


def send_test(sock, address, zones, raw):
    run = secrets.randbelow(0xFFFFFFFF) + 1
    frames = [rgb_frame(zones, slot) for slot in range(TOTAL_FRAMES)]
    print(f"run={run:08X} target={address[0]}:{address[1]} zones={zones} probe_zone={(zones + 1) // 2}", flush=True)
    print("0–8 s: brightness pulse. 8–16 s: moving white spot.", flush=True)
    print("Mode: plain UDP RAW" if raw else "Mode: tagged UDP RAW", flush=True)

    spin_ns = SPIN_MARGIN_NS
    for _ in range(3):
        _, spin_ns = wait_until(time.perf_counter_ns() + FRAME_NS, spin_ns)

    start = time.perf_counter_ns()
    next_slot = 0
    last_tx = None
    last_report = start
    sent = late = max_gap = 0
    total_sent = total_late = total_max_gap = 0
    reports = []
    while next_slot < TOTAL_FRAMES:
        deadline = start + (next_slot * SECOND_NS + FPS - 1) // FPS
        if last_tx is not None:
            deadline = max(deadline, last_tx + MIN_TX_GAP_NS)
        tx, spin_ns = wait_until(deadline, spin_ns)
        slot = (tx - start) * FPS // SECOND_NS
        if slot >= TOTAL_FRAMES:
            break

        # If a whole slot elapsed during a stall, send the current frame once.
        rgb = frames[slot]
        if not raw:
            rgb += TRAILER.pack(b"SBX1", run, slot, (tx - start) // 1000, (zones - 1) // 2)
        next_slot = slot + 1
        try:
            sock.sendto(rgb, address)
        except BlockingIOError:
            continue

        if last_tx is not None:
            gap = tx - last_tx
            max_gap = max(max_gap, gap)
            late += gap > LATE_TX_GAP_NS
        last_tx = tx
        sent += 1
        total_sent += 1

        if tx - last_report >= 4 * SECOND_NS:
            reports.append(f"seq={slot:3} tx={sent:3} late={late} max_tx_gap={max_gap / 1e6:.2f} ms")
            last_report = tx
            total_late += late
            total_max_gap = max(total_max_gap, max_gap)
            sent = late = max_gap = 0

    reports.append(f"final tx={sent} late={late} max_tx_gap={max_gap / 1e6:.2f} ms")
    total_late += late
    total_max_gap = max(total_max_gap, max_gap)
    skipped = TOTAL_FRAMES - total_sent
    ok = skipped == 0 and total_late == 0
    print(*reports, sep="\n", flush=True)
    print(f"sender={'OK' if ok else 'UNSTABLE'} tx={total_sent}/{TOTAL_FRAMES} skipped_slots={skipped} "
          f"late={total_late} max_tx_gap={total_max_gap / 1e6:.2f} ms", flush=True)
    return ok


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("host", help="Sync Box IPv4 address or hostname")
    parser.add_argument("--port", type=int, default=19446, help="UDP RAW port (default: 19446)")
    parser.add_argument("--zones", type=int, default=28, help="Number of configured RGB zones (default: 28)")
    parser.add_argument("--raw", action="store_true", help="Send plain RGB without test telemetry or priority")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("--port must be between 1 and 65535")
    if not 1 <= args.zones <= 256:
        parser.error("--zones must be between 1 and 256")
    try:
        address = (socket.gethostbyname(args.host), args.port)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setblocking(False)
            if not send_test(sock, address, args.zones, args.raw):
                parser.exit(2)
    except KeyboardInterrupt:
        print("\nTest stopped.")
    except OSError as error:
        parser.exit(1, f"UDP send failed: {error}\n")


if __name__ == "__main__":
    main()

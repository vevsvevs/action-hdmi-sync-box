#!/usr/bin/env python3
"""Replay the Sync Box local test over UDP and report sender timing."""

import argparse
import secrets
import socket
import struct
import time


FPS = 60
SECOND_NS = 1_000_000_000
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


def send_test(sock, address, zones, raw):
    run = secrets.randbelow(0xFFFFFFFF) + 1
    print(f"run={run:08X} target={address[0]}:{address[1]} zones={zones} probe_zone={(zones + 1) // 2}", flush=True)
    print("0–8 s: brightness pulse. 8–16 s: moving white spot.", flush=True)
    print("Mode: plain UDP RAW" if raw else "Mode: tagged UDP RAW", flush=True)

    start = time.monotonic_ns()
    next_slot = 0
    last_tx = None
    last_report = start
    sent = skipped = late = max_gap = 0
    while next_slot < TOTAL_FRAMES:
        deadline = start + (next_slot * SECOND_NS + FPS - 1) // FPS
        now = time.monotonic_ns()
        if now < deadline:
            time.sleep((deadline - now) / SECOND_NS)
            continue

        slot, phase = divmod((now - start) * FPS, SECOND_NS)
        if slot >= TOTAL_FRAMES:
            skipped += TOTAL_FRAMES - next_slot
            break
        # A late wakeup should leave a gap in the report, not a catch-up burst.
        if phase > SECOND_NS // 2:
            skipped += slot + 1 - next_slot
            next_slot = slot + 1
            continue
        skipped += slot - next_slot
        rgb = rgb_frame(zones, slot)
        tx = time.monotonic_ns()
        if not raw:
            rgb += TRAILER.pack(b"SBX1", run, slot, (tx - start) // 1000, (zones - 1) // 2)
        sock.sendto(rgb, address)
        if last_tx is not None:
            gap = tx - last_tx
            max_gap = max(max_gap, gap)
            late += gap * FPS * 2 > SECOND_NS * 3
        last_tx = tx
        sent += 1
        next_slot = slot + 1

        if tx - last_report >= 4 * SECOND_NS:
            print(f"seq={slot:3} tx={sent:3} skipped_slots={skipped} late={late} max_tx_gap={max_gap / 1e6:.2f} ms",
                  flush=True)
            last_report = tx
            sent = skipped = late = max_gap = 0
    print(f"final tx={sent} skipped_slots={skipped} late={late} max_tx_gap={max_gap / 1e6:.2f} ms", flush=True)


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
            send_test(sock, address, args.zones, args.raw)
    except KeyboardInterrupt:
        print("\nTest stopped.")
    except OSError as error:
        parser.exit(1, f"UDP send failed: {error}\n")


if __name__ == "__main__":
    main()

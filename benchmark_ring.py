#!/usr/bin/env python3
"""benchmark_ring.py — ELRS MAVLink ring drain benchmark.

Keeps one CLI session open across two samples so the FC never reboots between
measurements.  Computes actual B/s and slots/s over the sample interval.

Usage:
    python3 tools/benchmark_ring.py [--port /dev/tty.xxx] [--interval 10]

Or via the drone wrapper:
    drone benchmark [--interval 10]

Requires: pyserial

Output columns:
    Bytes produced  — bytes attempted to write to ring (may overflow)
    Bytes drained   — bytes actually sent over ELRS RF
    TLM slots       — number of ELRS downlink callback invocations
    Drop rate       — (produced - drained) / produced × 100
    Ring pending    — bytes currently queued in ring
    Adaptive cap    — current Hz cap (1-25) driven by ring fill EWMA
"""
import argparse
import os
import re
import sys
import time

_TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

try:
    import serial
except ImportError:
    sys.exit("ERROR: pip3 install pyserial")

from lib.serial_utils import BAUD, find_fc_port, wait_for_prompt


def _send(ser: serial.Serial, cmd: str, timeout: float = 4.0) -> str:
    ser.write((cmd + "\r\n").encode())
    raw = wait_for_prompt(ser, timeout)
    text = raw.decode(errors="replace")
    echo = cmd + "\r\n"
    if text.startswith(echo):
        text = text[len(echo):]
    if text.endswith("# "):
        text = text[:-2]
    return text.strip()


def _parse(text: str, key: str) -> int:
    m = re.search(rf"{re.escape(key)}\s*:\s*(\d+)", text)
    return int(m.group(1)) if m else 0


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port",     default=None,  help="FC serial port (auto-detect if omitted)")
    ap.add_argument("--interval", type=float, default=10.0,
                    help="Seconds between samples (default 10)")
    args = ap.parse_args()

    port = args.port or find_fc_port()
    if not port:
        sys.exit("ERROR: No INAV serial port found. Connect FC via USB-C.")

    print(f"=== ELRS Ring Benchmark ({args.interval:.0f}s interval) ===")
    print(f"Port: {port}\n")

    ser = serial.Serial(port, BAUD, timeout=0.1)

    # Enter CLI (two attempts — FC may need a moment)
    ser.write(b"#\r\n")
    wait_for_prompt(ser, 2.0)
    ser.write(b"#\r\n")
    wait_for_prompt(ser, 2.0)

    s1 = _send(ser, "elrs_mavlink")
    t1 = time.monotonic()

    time.sleep(args.interval)

    s2 = _send(ser, "elrs_mavlink")
    t2 = time.monotonic()

    try:
        ser.write(b"exit\r\n")
        time.sleep(0.3)
    except Exception:
        pass
    ser.close()

    dt = t2 - t1

    sent1   = _parse(s1, "bytes sent")
    sent2   = _parse(s2, "bytes sent")
    dl1     = _parse(s1, "dl calls")
    dl2     = _parse(s2, "dl calls")
    cap     = _parse(s2, "adaptive cap")
    oflows  = _parse(s2, "msg overflows")
    pending = _parse(s2, "ring pending")
    tried1  = _parse(s1, "bytes attempted")
    tried2  = _parse(s2, "bytes attempted")

    dsent  = sent2  - sent1
    ddl    = dl2    - dl1
    dtried = tried2 - tried1

    print(f"Interval        : {dt:.2f}s")
    print(f"Bytes produced  : {dtried} B  ({dtried/dt:.1f} B/s)")
    print(f"Bytes drained   : {dsent} B  ({dsent/dt:.1f} B/s)")
    print(f"TLM slots       : {ddl}  ({ddl/dt:.1f} slots/s)")
    if ddl:
        print(f"Bytes/slot      : {dsent/ddl:.2f}")
    else:
        print("Bytes/slot      : n/a")
    drop = 100 * (dtried - dsent) / dtried if dtried else 0
    print(f"Drop rate       : {drop:.1f}%  ({dtried - dsent} B dropped)")
    print(f"Ring pending    : {pending} B")
    print(f"Overflows       : {oflows}")
    print(f"Adaptive cap    : {cap} Hz")
    print()
    print("Reference:")
    print("  250Hz 1:64  →  ~19.5 B/s,  ~4 slots/s  (commands-only, 91% drop expected)")
    print("  250Hz 1:8   → ~156   B/s, ~31 slots/s  (basic telemetry)")
    print("  250Hz 1:4   → ~312   B/s, ~63 slots/s  (full streams)")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Listen on UDP and report incoming MAVLink messages.

Usage: mavlink_test.py [--ip BIND_IP] [--port UDP_PORT]

Defaults: bind all interfaces, port 14550.
Use with WiFi backpack: ensure your Mac and the backpack are on the same
network and the backpack streams MAVLink to UDP 14550 (e.g. Herelink, ELRS
WiFi backpack, or similar).
"""
import socket
import struct
import collections
import time
import sys
import argparse

parser = argparse.ArgumentParser(description="MAVLink UDP sniffer")
parser.add_argument("--ip",   default="",     help="Bind IP (default: all interfaces)")
parser.add_argument("--port", default=14550,  type=int, help="UDP port (default: 14550)")
args = parser.parse_args()

UDP_PORT = args.port
BIND_IP  = args.ip

counts   = collections.Counter()
first    = {}
start    = time.time()

KNOWN = {
    0:   "HEARTBEAT",
    1:   "SYS_STATUS",
    2:   "SYS_STATUS (ext)",
    24:  "GPS_RAW_INT",
    25:  "GPS_STATUS",
    26:  "SCALED_IMU",
    27:  "RAW_IMU",
    29:  "SCALED_PRESSURE",
    30:  "ATTITUDE",
    32:  "LOCAL_POSITION_NED",
    33:  "GLOBAL_POSITION_INT",
    36:  "SERVO_OUTPUT_RAW",
    65:  "RC_CHANNELS",
    74:  "VFR_HUD",
    109: "RADIO_STATUS",
    147: "BATTERY_STATUS",
    193: "EFI_STATUS",
    253: "STATUSTEXT",
    245: "EXTENDED_SYS_STATE",
}

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
sock.bind((BIND_IP, UDP_PORT))
sock.settimeout(0.1)

print(f"Listening on UDP :{UDP_PORT}  (Ctrl-C to stop)\n")

buf = b""
last_print = start

try:
    while True:
        try:
            data, addr = sock.recvfrom(4096)
            buf += data
        except socket.timeout:
            pass

        # Parse all complete MAVLink frames in buffer
        i = 0
        while i < len(buf):
            if buf[i] == 0xFE and len(buf) - i >= 8:   # MAVLink v1
                plen = buf[i+1]
                frame_len = plen + 8
                if len(buf) - i < frame_len:
                    break
                msgid = buf[i+5]
                counts[msgid] += 1
                if msgid not in first:
                    first[msgid] = time.time() - start
                i += frame_len
            elif buf[i] == 0xFD and len(buf) - i >= 12: # MAVLink v2
                plen = buf[i+1]
                frame_len = plen + 12
                if len(buf) - i < frame_len:
                    break
                msgid = buf[i+7] | (buf[i+8] << 8) | (buf[i+9] << 16)
                counts[msgid] += 1
                if msgid not in first:
                    first[msgid] = time.time() - start
                i += frame_len
            else:
                i += 1
        buf = buf[i:]

        now = time.time()
        if now - last_print >= 3.0:
            last_print = now
            elapsed = now - start
            if counts:
                print(f"\n--- {elapsed:.0f}s elapsed ---")
                for mid, cnt in sorted(counts.items()):
                    name = KNOWN.get(mid, f"MSG_{mid}")
                    rate = cnt / elapsed
                    print(f"  {name:<30} count={cnt:<6} rate={rate:.1f} Hz  first={first[mid]:.1f}s")
            else:
                print(f"  {time.time()-start:.0f}s — no MAVLink packets received yet")

except KeyboardInterrupt:
    elapsed = time.time() - start
    print(f"\n=== Final ({elapsed:.0f}s) ===")
    for mid, cnt in sorted(counts.items()):
        name = KNOWN.get(mid, f"MSG_{mid}")
        print(f"  {name}: {cnt} ({cnt/elapsed:.1f} Hz)")
    if not counts:
        print("  No MAVLink received.")

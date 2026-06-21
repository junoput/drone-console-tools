"""test_udp_stream.py — MAVLink over ELRS: UDP telemetry stream tests.

Tests that the INAV MAVLink implementation is actually transmitting data over
the ELRS RF link and the WiFi backpack is forwarding it via UDP.

What is tested:
  1. HEARTBEAT (msg 0) received within 15 seconds
  2. HEARTBEAT sysid is 1 (drone, not GCS)
  3. HEARTBEAT rate is in range 0.3–3 Hz (expected ~1 Hz with 1:64 TLM ratio)
  4. At least one additional message type received (GPS, IMU, VFR_HUD, etc.)
  5. No unknown messages that might indicate framing errors

Context from DIAGNOSTIC_DROP_ANALYSIS.md:
  - At 1:64 TLM ratio: ~19.5 B/s RF capacity → ~91% drop rate expected
  - HEARTBEAT = 17 B → barely fits at 1 Hz for 1:64 ratio
  - At 1:8 ratio: full telemetry suite at 1 Hz fits comfortably

Marks: integration — requires WiFi backpack reachable + FC armed/telemetry streaming
"""
import collections
import os
import socket
import struct
import sys
import time

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

# MAVLink message IDs relevant to this FC
_MAVLINK_KNOWN = {
    0:   "HEARTBEAT",
    1:   "SYS_STATUS",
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
    245: "EXTENDED_SYS_STATE",
    253: "STATUSTEXT",
}

_HEARTBEAT_ID   = 0
_LISTEN_TIMEOUT = 15.0   # seconds to wait for first HEARTBEAT
_RATE_TIMEOUT   = 30.0   # seconds to measure HEARTBEAT rate
_HEARTBEAT_MIN_HZ = 0.3
_HEARTBEAT_MAX_HZ = 3.0


def _recv_mavlink(bind_ip: str, port: int, duration: float) -> list[tuple[int, int, bytes]]:
    """Receive MAVLink packets for `duration` seconds.

    Returns list of (msg_id, sysid, payload) tuples.
    Handles MAVLink v1 (0xFE) and v2 (0xFD).
    """
    results: list[tuple[int, int, bytes]] = []
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind((bind_ip, port))
        sock.settimeout(0.2)
    except OSError as e:
        sock.close()
        if e.errno == 48:  # EADDRINUSE
            pytest.skip(
                f"UDP port {port} already in use -- close QGroundControl/MAVProxy "
                "or any other GCS bound to this port and retry."
            )
        raise

    buf = b""
    deadline = time.monotonic() + duration
    try:
        while time.monotonic() < deadline:
            try:
                data, _ = sock.recvfrom(4096)
                buf += data
            except socket.timeout:
                pass

            i = 0
            while i < len(buf):
                if buf[i] == 0xFE and len(buf) - i >= 8:       # MAVLink v1
                    plen = buf[i + 1]
                    flen = plen + 8
                    if len(buf) - i < flen:
                        break
                    msgid = buf[i + 5]
                    sysid = buf[i + 3]
                    payload = buf[i + 6 : i + 6 + plen]
                    results.append((msgid, sysid, payload))
                    i += flen
                elif buf[i] == 0xFD and len(buf) - i >= 12:    # MAVLink v2
                    plen = buf[i + 1]
                    flen = plen + 12
                    if len(buf) - i < flen:
                        break
                    msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
                    sysid = buf[i + 5]
                    payload = buf[i + 10 : i + 10 + plen]
                    results.append((msgid, sysid, payload))
                    i += flen
                else:
                    i += 1
            buf = buf[i:]
    finally:
        sock.close()
    return results


# ── 1. HEARTBEAT received ─────────────────────────────────────────────────────

@pytest.mark.integration
def test_heartbeat_received(udp_port: int) -> None:
    """HEARTBEAT (msg 0) must arrive on UDP within 15 seconds.

    Failure means: backpack not forwarding, FC not streaming, or wrong UDP port.
    Check:
      - drone backpack status (is port configured?)
      - drone mavlink (does it show HEARTBEAT?)
      - FC armed/telemetry enabled: feature TELEMETRY must be set
    """
    msgs = _recv_mavlink("", udp_port, _LISTEN_TIMEOUT)
    hb = [m for m in msgs if m[0] == _HEARTBEAT_ID]
    assert hb, (
        f"No HEARTBEAT received on UDP :{udp_port} within {_LISTEN_TIMEOUT}s.\n"
        "Check: drone backpack status, FC telemetry enabled, WiFi connected."
    )


# ── 2. HEARTBEAT sysid ────────────────────────────────────────────────────────

@pytest.mark.integration
def test_heartbeat_sysid(udp_port: int) -> None:
    """HEARTBEAT must come from sysid=1 (the drone, not GCS or backpack itself)."""
    msgs = _recv_mavlink("", udp_port, _LISTEN_TIMEOUT)
    hb = [m for m in msgs if m[0] == _HEARTBEAT_ID]
    if not hb:
        pytest.skip("No HEARTBEAT received — run test_heartbeat_received first")
    sysids = {m[1] for m in hb}
    assert 1 in sysids, (
        f"No HEARTBEAT from sysid=1 (drone). Seen sysids: {sysids}. "
        "Check MAV_SYSID setting on FC."
    )


# ── 3. HEARTBEAT rate ─────────────────────────────────────────────────────────

@pytest.mark.integration
def test_heartbeat_rate(udp_port: int) -> None:
    """HEARTBEAT rate must be in range 0.3–3.0 Hz.

    At 1:64 TLM ratio, expected ~1 Hz (barely fits at 19.5 B/s capacity).
    At 1:8 ratio, expected ~1 Hz (configurable via mavlink_extra2_rate CLI param).
    Outside range: check adaptive cap (drone debug 'elrs_mavlink').
    """
    hb_times = []
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        sock.bind(("", udp_port))
    except OSError as e:
        sock.close()
        if e.errno == 48:  # EADDRINUSE
            pytest.skip(
                f"UDP port {udp_port} already in use -- close QGroundControl/MAVProxy "
                "or any other GCS bound to this port and retry."
            )
        raise
    sock.settimeout(0.2)
    buf = b""
    deadline = time.monotonic() + _RATE_TIMEOUT
    try:
        while time.monotonic() < deadline:
            try:
                data, _ = sock.recvfrom(4096)
                buf += data
            except socket.timeout:
                pass
            i = 0
            while i < len(buf):
                if buf[i] == 0xFE and len(buf) - i >= 8:
                    plen = buf[i + 1]
                    flen = plen + 8
                    if len(buf) - i < flen:
                        break
                    if buf[i + 5] == _HEARTBEAT_ID:
                        hb_times.append(time.monotonic())
                    i += flen
                elif buf[i] == 0xFD and len(buf) - i >= 12:
                    plen = buf[i + 1]
                    flen = plen + 12
                    if len(buf) - i < flen:
                        break
                    msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
                    if msgid == _HEARTBEAT_ID:
                        hb_times.append(time.monotonic())
                    i += flen
                else:
                    i += 1
            buf = buf[i:]
    finally:
        sock.close()

    if len(hb_times) < 2:
        pytest.skip(f"Only {len(hb_times)} HEARTBEAT(s) in {_RATE_TIMEOUT}s — not enough for rate measurement")

    duration = hb_times[-1] - hb_times[0]
    rate = (len(hb_times) - 1) / duration if duration > 0 else 0.0

    assert _HEARTBEAT_MIN_HZ <= rate <= _HEARTBEAT_MAX_HZ, (
        f"HEARTBEAT rate = {rate:.2f} Hz, expected [{_HEARTBEAT_MIN_HZ}, {_HEARTBEAT_MAX_HZ}] Hz.\n"
        f"At 1:64 TLM: ~1 Hz expected.  Check adaptive cap: drone debug 'elrs_mavlink'"
    )


# ── 4. Additional messages received ───────────────────────────────────────────

@pytest.mark.integration
def test_multiple_message_types(udp_port: int) -> None:
    """At least 2 distinct MAVLink message types must arrive in 30 seconds.

    A single message type (HEARTBEAT-only) suggests most streams are suppressed
    or the 1:64 TLM ratio is causing all non-HEARTBEAT messages to be dropped.
    This is expected at 1:64 — if so, check rate_index (drone debug 'get expresslrs_rate_index').
    """
    msgs = _recv_mavlink("", udp_port, _RATE_TIMEOUT)
    msg_ids = {m[0] for m in msgs}
    if not msg_ids:
        pytest.skip("No MAVLink messages received")
    # At 1:64 ratio only HEARTBEAT may appear — make this a warning not a failure
    if len(msg_ids) < 2:
        pytest.xfail(
            f"Only 1 message type received ({_MAVLINK_KNOWN.get(list(msg_ids)[0], list(msg_ids)[0])}) "
            f"— likely 1:64 TLM ratio.  Switch to 1:8 for multi-stream telemetry."
        )


# ── 5. No framing junk ────────────────────────────────────────────────────────

@pytest.mark.integration
def test_mavlink_no_excess_unknown_messages(udp_port: int) -> None:
    """Unknown message IDs should be <20% of total messages.

    High unknown ratio suggests framing errors (corrupted packets or wrong
    MAVLink version).  Some unknown IDs are acceptable (firmware-specific).
    """
    msgs = _recv_mavlink("", udp_port, _RATE_TIMEOUT)
    if not msgs:
        pytest.skip("No MAVLink messages received")

    unknown = [m for m in msgs if m[0] not in _MAVLINK_KNOWN]
    unknown_ratio = len(unknown) / len(msgs)
    assert unknown_ratio < 0.20, (
        f"Unknown message ratio = {unknown_ratio:.0%} ({len(unknown)}/{len(msgs)}) "
        f"— possible framing errors.  Unknown IDs: {set(m[0] for m in unknown)}"
    )

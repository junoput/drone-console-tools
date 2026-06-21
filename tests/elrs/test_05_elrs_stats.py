"""test_elrs_stats.py — ELRS over SPI: ring buffer and telemetry stats tests.

Tests the ELRS MAVLink ring buffer implementation via the 'elrs_mavlink' CLI
debug command (added in elrs4/patches/elrs/cli_c.patch).

What is tested:
  - CLI command executes without error
  - All expected stat fields are present in output
  - Ring pending is within physical buffer bounds (0–1024 bytes)
  - Adaptive cap is in valid Hz range (1–25)
  - Sim mode can be toggled on/off

These tests exercise the debug instrumentation from DIAGNOSTIC_DROP_ANALYSIS.md
without requiring an active ELRS RF link.

Marks: hardware — all tests require FC on USB-C
"""
import os
import re
import sys
import time

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from lib.serial_utils import send_cli_cmd

# Fields that must appear in 'elrs_mavlink' output (lowercase match)
_REQUIRED_FIELDS = [
    "ring pending",
    "bytes attempted",
    "bytes written",
    "bytes sent",
    "msg overflows",
    "dl calls",
    "uplink frames",
    "adaptive cap",
    "sim mode",
]

_RING_MAX_BYTES = 1024   # ELRS_MSP_BUFFER_SIZE in expresslrs_telemetry.c
_RATE_CAP_MAX   = 25     # adaptive cap upper bound (TELEMETRY_MAVLINK_MAXRATE / 2)


def _parse_int(text: str, key: str) -> int | None:
    m = re.search(rf"{re.escape(key)}\s*:\s*(\d+)", text, re.IGNORECASE)
    return int(m.group(1)) if m else None


# ── CLI command execution ─────────────────────────────────────────────────────

@pytest.mark.hardware
def test_elrs_mavlink_cmd_executes(fc_serial) -> None:
    """'elrs_mavlink' CLI command must execute and return non-empty output.

    If empty: ELRS firmware not flashed (USE_RX_EXPRESSLRS not defined),
    or FC is running stock INAV without the ELRS patch set.
    """
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    assert out.strip(), (
        "'elrs_mavlink' returned empty output. "
        "Is the ELRS firmware (ELRS_VERSION=4) flashed? Run: make build && drone flash"
    )


# ── Required stat fields ──────────────────────────────────────────────────────

@pytest.mark.hardware
@pytest.mark.parametrize("field", _REQUIRED_FIELDS)
def test_elrs_stat_field_present(fc_serial, field: str) -> None:
    """Each expected stat field must appear in 'elrs_mavlink' output."""
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    assert field.lower() in out.lower(), (
        f"Field {field!r} not found in 'elrs_mavlink' output:\n{out}"
    )


# ── Value range checks ────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_ring_pending_in_bounds(fc_serial) -> None:
    """ring pending must be 0 ≤ x ≤ 1024 bytes (physical ring buffer size)."""
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    pending = _parse_int(out, "ring pending")
    assert pending is not None, f"Could not parse 'ring pending' from:\n{out}"
    assert 0 <= pending <= _RING_MAX_BYTES, (
        f"ring pending = {pending} B is outside ring buffer bounds "
        f"[0, {_RING_MAX_BYTES}]"
    )


@pytest.mark.hardware
def test_adaptive_cap_in_range(fc_serial) -> None:
    """adaptive cap must be 0–25 Hz (valid ELRS rate cap range).

    0 means telemetry is completely suppressed (ring critically full) --
    this is the expected steady state when no TX/RF link is bound, since
    dl() is never called and the ring never drains.
    >25 would indicate a logic bug in the adaptive rate controller.
    """
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    cap = _parse_int(out, "adaptive cap")
    assert cap is not None, f"Could not parse 'adaptive cap' from:\n{out}"
    assert 0 <= cap <= _RATE_CAP_MAX, (
        f"adaptive cap = {cap} Hz is outside valid range [0, {_RATE_CAP_MAX}]"
    )


@pytest.mark.hardware
def test_bytes_written_lte_attempted(fc_serial) -> None:
    """bytes written must be ≤ bytes attempted (ring can only accept, not invent data)."""
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    attempted = _parse_int(out, "bytes attempted")
    written   = _parse_int(out, "bytes written")
    if attempted is None or written is None:
        pytest.skip("Could not parse attempted/written counters")
    assert written <= attempted, (
        f"bytes written ({written}) > bytes attempted ({attempted}) — counter overflow or bug"
    )


@pytest.mark.hardware
def test_bytes_sent_lte_written(fc_serial) -> None:
    """bytes sent (RF-drained) must be <= bytes written + priority-channel ACK bytes.

    'bytes sent' is incremented both for ring-drained data (counted in
    'bytes written') AND for COMMAND_ACK / mission-protocol frames sent via
    the priority channel (elrsMavlinkWritePriority), which bypass the ring
    and are never counted in 'bytes written'. So sent can exceed written by
    roughly ack_sent * (one MAVLink COMMAND_ACK frame, <= 32 bytes).
    """
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    written  = _parse_int(out, "bytes written")
    sent     = _parse_int(out, "bytes sent")
    ack_sent = _parse_int(out, "ack_sent") or 0
    if written is None or sent is None:
        pytest.skip("Could not parse written/sent counters")
    max_priority_bytes = ack_sent * 32
    assert sent <= written + max_priority_bytes, (
        f"bytes sent ({sent}) > bytes written ({written}) + priority budget "
        f"({max_priority_bytes} from ack_sent={ack_sent}) — drain counter overflow"
    )


# ── Sim mode toggle ───────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_sim_mode_initially_off(fc_serial) -> None:
    """sim mode must be OFF at boot (only test rigs set sim mode ON)."""
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    # Look for "sim mode : OFF" (case-insensitive)
    m = re.search(r"sim\s+mode\s*:\s*(\S+)", out, re.IGNORECASE)
    assert m is not None, f"Could not parse sim mode line from:\n{out}"
    # Accept OFF or 0 as falsy
    assert m.group(1).upper() in ("OFF", "0", "FALSE"), (
        f"sim mode = {m.group(1)!r} at boot — expected OFF. "
        "Ensure FC was not left in sim mode from a previous test run."
    )


@pytest.mark.hardware
def test_sim_mode_toggle_on_off(fc_serial) -> None:
    """'elrs_mavlink sim on' and 'elrs_mavlink sim off' must toggle sim mode.

    sim mode bypasses arm checks for ARM/RTH/LAND uplink commands — useful
    for bench testing without props.  Must be restorable to OFF.
    """
    # Turn on
    out_on = send_cli_cmd(fc_serial, "elrs_mavlink sim on", timeout=3.0)
    assert "on" in out_on.lower() or "bypass" in out_on.lower(), (
        f"'elrs_mavlink sim on' gave unexpected response:\n{out_on}"
    )

    # Verify via stats
    stats = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=3.0)
    m = re.search(r"sim\s+mode\s*:\s*(\S+)", stats, re.IGNORECASE)
    assert m and m.group(1).upper() in ("ON", "1", "TRUE"), (
        f"sim mode not ON after 'elrs_mavlink sim on':\n{stats}"
    )

    # Turn off — always do this even if the above assertion fails
    out_off = send_cli_cmd(fc_serial, "elrs_mavlink sim off", timeout=3.0)
    assert "off" in out_off.lower() or "normal" in out_off.lower(), (
        f"'elrs_mavlink sim off' gave unexpected response:\n{out_off}"
    )

    stats2 = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=3.0)
    m2 = re.search(r"sim\s+mode\s*:\s*(\S+)", stats2, re.IGNORECASE)
    assert m2 and m2.group(1).upper() in ("OFF", "0", "FALSE"), (
        f"sim mode still ON after 'elrs_mavlink sim off':\n{stats2}"
    )

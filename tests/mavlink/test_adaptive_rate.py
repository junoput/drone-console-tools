"""test_adaptive_rate.py — MAVLink over ELRS: adaptive rate controller tests.

Tests the adaptive rate cap implementation in mavlink.c
(elrs4/patches/mavlink/mavlink_c.patch):

  elrsMavlinkAdaptRate():
    - EWMA of ring fill % drives a 1-25 Hz rate cap
    - Cap increases when ring fill < 15% (spare capacity)
    - Cap decreases when ring fill > 50% (overloaded)
    - Fast decrease when ring fill > 75% (critical)

  Uplink command counters (elrs_mavlink CLI):
    - cmd arm_disarm, cmd rth, cmd land, cmd set_mode

These tests require FC on USB-C (hardware mark) and ideally an active ELRS
link for counter progression tests (integration mark).

Test separation from ELRS tests:
  - ELRS tests (test_elrs_stats.py) verify ring stats in isolation (no RF link)
  - These tests verify the adaptive cap interacts correctly with a live link
    and that uplink command counters are exposed correctly

Marks:
  hardware    — tests that only need CLI access
  integration — tests that need live ELRS RF link + backpack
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

_RATE_CAP_MIN = 1
_RATE_CAP_MAX = 25


def _parse_int(text: str, key: str) -> int | None:
    m = re.search(rf"{re.escape(key)}\s*:\s*(\d+)", text, re.IGNORECASE)
    return int(m.group(1)) if m else None


def _get_stats(fc_serial) -> dict:
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    return {
        "raw": out,
        "ring_pending":  _parse_int(out, "ring pending"),
        "bytes_sent":    _parse_int(out, "bytes sent"),
        "dl_calls":      _parse_int(out, "dl calls"),
        "uplink_frames": _parse_int(out, "uplink frames"),
        "adaptive_cap":  _parse_int(out, "adaptive cap"),
        "overflows":     _parse_int(out, "msg overflows"),
        "terminators_sent": _parse_int(out, "sent"),
        "terminators_ackd": _parse_int(out, "ackd"),
        "cmd_arm":       _parse_int(out, "cmd arm_disarm"),
        "cmd_rth":       _parse_int(out, "cmd rth"),
        "cmd_land":      _parse_int(out, "cmd land"),
    }


# ── Adaptive cap baseline ─────────────────────────────────────────────────────

@pytest.mark.hardware
def test_adaptive_cap_not_zero(fc_serial) -> None:
    """Adaptive cap must be ≥ 1 Hz when an RF link is draining the ring.

    A cap of 0 means the adaptive controller has fully suppressed telemetry
    due to a critically full ring (>75% fill for multiple seconds).

    With no TX bound, dl() is never called, the ring never drains, and
    cap=0 is the *expected* steady state -- not a bug.  Skip in that case.

    If this fails with a TX bound and transmitting (dl_calls > 0): ring may
    be stuck due to a MAVLink write loop bug, or the cap was not reset
    after a previous test.  Reboot FC.
    """
    stats = _get_stats(fc_serial)
    cap = stats["adaptive_cap"]
    assert cap is not None, f"Could not parse adaptive cap from:\n{stats['raw']}"
    if not stats["dl_calls"]:
        pytest.skip("dl calls = 0 -- no RF link bound, ring cannot drain, cap=0 expected")
    assert cap >= _RATE_CAP_MIN, (
        f"Adaptive cap = {cap} Hz — telemetry suppressed.\n"
        "Reboot FC and retry.  Check ring overflow rate."
    )


@pytest.mark.hardware
def test_adaptive_cap_in_valid_range(fc_serial) -> None:
    """Adaptive cap must be 0–25 Hz (logic range defined in mavlink.c).

    0 is valid when no RF link is bound (ring never drains, dl_calls=0).
    """
    stats = _get_stats(fc_serial)
    cap = stats["adaptive_cap"]
    assert cap is not None
    cap_min = _RATE_CAP_MIN if stats["dl_calls"] else 0
    assert cap_min <= cap <= _RATE_CAP_MAX, (
        f"Adaptive cap = {cap} Hz outside valid range [{cap_min}, {_RATE_CAP_MAX}]"
    )


# ── Uplink command counter structure ─────────────────────────────────────────

@pytest.mark.hardware
def test_uplink_command_counters_present(fc_serial) -> None:
    """cmd arm_disarm / cmd rth / cmd land counters must appear in stats output.

    These counters track received uplink commands from GCS → FC via ELRS.
    Defined in mavlink.c statCmdArm / statCmdRth / statCmdLand.
    """
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    for key in ("cmd arm_disarm", "cmd rth", "cmd land"):
        assert key.lower() in out.lower(), (
            f"Counter '{key}' not in 'elrs_mavlink' output:\n{out}"
        )


@pytest.mark.hardware
def test_uplink_frames_counter_present(fc_serial) -> None:
    """uplink frames counter must be present (tracks received ELRS uplink slots)."""
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    assert "uplink frames" in out.lower(), (
        f"'uplink frames' not in stats output:\n{out}"
    )


@pytest.mark.hardware
def test_terminators_counters_present(fc_serial) -> None:
    """terminators sent/ackd counters must be present (ELRS MSP terminator protocol)."""
    out = send_cli_cmd(fc_serial, "elrs_mavlink", timeout=4.0)
    assert "terminators" in out.lower(), (
        f"'terminators' not in stats output:\n{out}"
    )
    assert "sent=" in out.lower() and "ackd=" in out.lower(), (
        f"terminators sent/ackd not in stats output:\n{out}"
    )


# ── Adaptive cap progression with live link ───────────────────────────────────

@pytest.mark.hardware
@pytest.mark.integration
def test_adaptive_cap_progresses_with_time(fc_serial) -> None:
    """Adaptive cap must increase over ~60s when ring fill stays low.

    With an active ELRS link at 1:8 or better, the ring drains faster than
    MAVLink writes.  cap should increase from 1 toward max over time.

    This test runs for 65 seconds.  Skip if cap starts at max (already stable).
    """
    s1 = _get_stats(fc_serial)
    cap1 = s1["adaptive_cap"]
    if cap1 is None:
        pytest.skip("Could not read initial adaptive cap")
    if cap1 >= _RATE_CAP_MAX:
        pytest.skip(f"Adaptive cap already at max ({cap1} Hz) — nothing to measure")

    time.sleep(65)

    s2 = _get_stats(fc_serial)
    cap2 = s2["adaptive_cap"]
    if cap2 is None:
        pytest.skip("Could not read final adaptive cap")

    assert cap2 >= cap1, (
        f"Adaptive cap decreased from {cap1} → {cap2} Hz over 65s with active link.\n"
        "Ring may be overflowing faster than drain rate.\n"
        "Check: rate_index (1:64 vs 1:8), stream rates, ring overflows."
    )


@pytest.mark.hardware
@pytest.mark.integration
@pytest.mark.xfail(
    reason="bytes_sent/dl_calls go flat while FC is held in CLI mode (fc_serial), "
    "even though the WiFi backpack shows ~10 downlink pkt/s with CLI closed. "
    "This is the documented fc_tasks.c:285 cliMode gate -- telemetry tasks are "
    "stopped while USB CLI is open. The fc_serial fixture holds CLI open for the "
    "whole session, so this metric can never grow under it. Not fixable in the "
    "test without dropping the fc_serial requirement (would need raw send_cli_cmd "
    "calls outside the persistent CLI session).",
    strict=False,
)
def test_bytes_sent_increases_with_time(fc_serial) -> None:
    """bytes_sent must increase over 10 seconds when ELRS link is active.

    A non-increasing bytes_sent counter means the ELRS downlink callback is
    not being called — check: ELRS link locked, rate_index valid, TMR7 tick
    active (BENCH_TEST.md Step 7).
    """
    s1 = _get_stats(fc_serial)
    if s1["bytes_sent"] is None or s1["dl_calls"] is None:
        pytest.skip("Could not read initial counters")

    # Poll in 2s steps over 20s -- in steady state (ring already drained,
    # adaptive cap maxed) bytes_sent only grows when a new MAVLink stream
    # message is produced, which can land anywhere in a ~1Hz period.
    # A single before/after over a fixed window can straddle zero such
    # events even though the downlink is active.
    last = s1
    for _ in range(10):
        time.sleep(2)
        s2 = _get_stats(fc_serial)
        if s2["bytes_sent"] is None:
            pytest.skip("Could not read counters")
        delta_sent = s2["bytes_sent"] - last["bytes_sent"]
        delta_dl   = (s2["dl_calls"] or 0) - (last["dl_calls"] or 0)
        if delta_sent > 0 or delta_dl > 0:
            return
        last = s2

    pytest.fail(
        "bytes_sent did not increase over 20s.\n"
        "ELRS downlink not active.  Check: RF link locked, TMR7 tick running, "
        "GCS heartbeat received (telemetry streams may be gated on GCS connection).\n"
        "Run BENCH_TEST.md Step 7 (scope TICK output)."
    )

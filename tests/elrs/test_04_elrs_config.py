"""test_elrs_config.py — ELRS over SPI: receiver configuration tests.

Validates that the ELRS SPI receiver is correctly configured in INAV EEPROM:
  - receiver_type = EXPRESSLRS
  - All 6 UID bytes are set (non-zero — indicating binding phrase was applied)
  - rate_index is within valid range
  - FEATURE_TELEMETRY enabled (required for MAVLink downlink over ELRS)
  - rssi_source = PROTOCOL (LQ% visible in OSD/configurator)

These tests correspond to BENCH_TEST.md Steps 2-3 and the post-flash restore
procedure defined in drone restore / cmd_restore.

Marks: hardware — all tests require FC on USB-C and CLI access
"""
import os
import sys

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)


# ── helpers ───────────────────────────────────────────────────────────────────

def _get(fc_serial, param: str) -> str:
    from lib.serial_utils import send_cli_cmd
    out = send_cli_cmd(fc_serial, f"get {param}", timeout=3.0)
    for line in out.splitlines():
        line = line.strip()
        if line.lower().startswith(param.lower()):
            parts = line.split("=", 1)
            if len(parts) == 2:
                return parts[1].strip()
    return out  # return raw if not parseable


# ── receiver type ─────────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_receiver_type_is_expresslrs(fc_serial) -> None:
    """receiver_type must be EXPRESSLRS (set by drone restore after reflash).

    If this fails: run 'drone restore' or set via CLI:
        set receiver_type=EXPRESSLRS
        save
    """
    val = _get(fc_serial, "receiver_type")
    assert "EXPRESSLRS" in val.upper(), (
        f"receiver_type = {val!r}, expected EXPRESSLRS. Run: drone restore"
    )


# ── UID bytes ─────────────────────────────────────────────────────────────────

@pytest.mark.hardware
@pytest.mark.parametrize("uid_param", [
    "expresslrs_uid_a",
    "expresslrs_uid_b",
    "expresslrs_uid_c",
    "expresslrs_uid_d",
    "expresslrs_uid_e",
    "expresslrs_uid_f",
])
def test_uid_byte_nonzero(fc_serial, uid_param: str) -> None:
    """Each ELRS UID byte must be non-zero (binding phrase applied).

    All-zero UIDs mean the FC will bind to ANY transmitter — unsafe for
    flight in non-isolated environments.

    If this fails: run 'drone restore' or enter the UID from your binding
    phrase via CLI (use 'python3 tools/elrs_uid.py <phrase>' to compute).
    """
    val = _get(fc_serial, uid_param)
    try:
        byte_val = int(val)
    except ValueError:
        pytest.fail(f"{uid_param} = {val!r} is not an integer")

    assert byte_val != 0, (
        f"{uid_param} = 0 — UID not set. Run: drone restore"
    )
    assert 0 <= byte_val <= 255, (
        f"{uid_param} = {byte_val} out of byte range [0, 255]"
    )


@pytest.mark.hardware
def test_uid_bytes_not_all_same(fc_serial) -> None:
    """UID bytes must not all be identical (e.g. 0x00 or 0xFF = unconfigured)."""
    params = [f"expresslrs_uid_{c}" for c in "abcdef"]
    vals = [int(_get(fc_serial, p)) for p in params]
    assert len(set(vals)) > 1, (
        f"All UID bytes are {vals[0]} — binding phrase not applied. Run: drone restore"
    )


# ── rate index ────────────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_rate_index_valid(fc_serial) -> None:
    """expresslrs_rate_index must be 0-5 (INAV valid range).

    Index 3 = 250Hz (recommended for bench/flight).
    0 = 50Hz, 1 = 100Hz, 2 = 150Hz, 3 = 250Hz, 4 = 500Hz, 5 = FLRC 1000Hz

    If this fails: run 'drone restore' (restores to index 3).
    """
    val = _get(fc_serial, "expresslrs_rate_index")
    try:
        idx = int(val)
    except ValueError:
        pytest.fail(f"expresslrs_rate_index = {val!r} is not an integer")

    assert 0 <= idx <= 5, (
        f"expresslrs_rate_index = {idx} is outside valid range [0, 5]"
    )


# ── telemetry feature ─────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_telemetry_feature_enabled(fc_serial) -> None:
    """FEATURE_TELEMETRY must be set in the feature bitmask.

    Required for MAVLink downlink over ELRS RF.  The feature is compiled into
    config.c as USE_TELEMETRY — verify it appears in 'feature' output.

    If absent: set via CLI 'feature TELEMETRY' + save, or rebuild firmware.
    """
    from lib.serial_utils import send_cli_cmd
    out = send_cli_cmd(fc_serial, "feature", timeout=3.0)
    assert "TELEMETRY" in out.upper(), (
        f"TELEMETRY not in 'feature' output:\n{out}\n"
        "Run: feature TELEMETRY && save"
    )


# ── RSSI source ───────────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_rssi_source_is_protocol(fc_serial) -> None:
    """rssi_source must be PROTOCOL (or AUTO) for LQ% to appear in OSD.

    BENCH_TEST.md Step 3: required so LQ% shows in Receiver tab and OSD.

    AUTO is also accepted: rx.c resolves RSSI_SOURCE_AUTO to RX_PROTOCOL
    whenever no ADC/RX-channel RSSI source is configured, which is the
    case for ELRS-over-SPI -- so AUTO behaves identically to PROTOCOL here.
    """
    val = _get(fc_serial, "rssi_source").upper()
    assert val in ("PROTOCOL", "AUTO"), (
        f"rssi_source = {val!r}, expected PROTOCOL or AUTO. Set via CLI:\n"
        "  set rssi_source=PROTOCOL && save"
    )

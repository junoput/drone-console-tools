"""test_gps_live.py — live GPS checks against a connected FC.

Marks: hardware — requires FC on USB-C. Runs the same config analysis the
'drone gps' command uses, plus a sanity check on MSP_RAW_GPS if the FC
answers it. Works on both INAV and Betaflight.
"""
import os
import sys

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)


@pytest.mark.hardware
def test_gps_config_analysis_runs(fc_serial) -> None:
    """Pull feature/serial/gps_* from the live FC and analyze without error."""
    from drone_gps import analyze_config, parse_config
    from lib.serial_utils import send_cli_cmd

    text = send_cli_cmd(fc_serial, "feature", timeout=3.0) + "\n"
    text += send_cli_cmd(fc_serial, "serial", timeout=3.0) + "\n"
    for p in ("gps_provider", "gps_auto_baud", "gps_sbas_mode"):
        text += send_cli_cmd(fc_serial, f"get {p}", timeout=3.0) + "\n"

    findings = analyze_config(parse_config(text))
    assert findings, "analyze_config returned no findings"
    # surface the diagnosis in -v output for the operator
    for level, msg in findings:
        print(f"[{level}] {msg}")


@pytest.mark.hardware
def test_raw_gps_sane_if_present(fc_port) -> None:
    """If the FC answers MSP_RAW_GPS, sat count must be a plausible value."""
    import serial

    from lib import msp

    try:
        ser = serial.Serial(fc_port, 115200, timeout=0.1)
    except serial.SerialException as e:
        pytest.skip(f"Cannot open {fc_port}: {e}")
    try:
        try:
            payload = msp.msp_query(ser, msp.MSP_RAW_GPS, timeout=1.5)
        except TimeoutError:
            pytest.skip("No MSP_RAW_GPS — FC not in MSP mode or GPS feature off")
        g = msp.parse_raw_gps(payload)
    finally:
        ser.close()

    assert 0 <= g["num_sat"] <= 64, f"implausible sat count: {g['num_sat']}"
    assert g["fix"] in (0, 1, 2), f"unexpected fix value: {g['fix']}"

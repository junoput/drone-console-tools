"""test_gps_config.py — offline GPS config parsing/diagnosis (no hardware).

Exercises drone_gps.parse_config / analyze_config against representative
Betaflight and INAV CLI dumps, plus the misconfiguration cases the tool is
meant to catch (GPS feature off, no UART assigned to GPS).
"""
import os
import sys

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from drone_gps import ERR, OK, analyze_config, parse_config, parse_status_gps

# Betaflight dump excerpt: GPS on UART5 (serial id 4, mask 2) @ 115200.
BF_OK = """
feature -GPS
feature GPS
serial 0 64 115200 57600 0 115200
serial 4 2 115200 115200 0 115200
set gps_provider = UBLOX
set gps_auto_baud = OFF
set gps_sbas_mode = NONE
"""

# INAV-style: function mask 2 (GPS) on UART2, provider UBLOX.
INAV_OK = """
feature GPS
serial 1 2 115200 57600 0 115200
set gps_provider = UBLOX
set gps_auto_baud = ON
"""


def _levels(text):
    return [lvl for lvl, _ in analyze_config(parse_config(text))]


def test_parse_betaflight_ok():
    cfg = parse_config(BF_OK)
    assert cfg["feature_gps"] is True
    assert cfg["gps_serials"] == [{"id": 4, "baud": 115200}]
    assert cfg["settings"]["gps_provider"] == "UBLOX"
    assert ERR not in _levels(BF_OK)


def test_parse_inav_ok():
    cfg = parse_config(INAV_OK)
    assert cfg["feature_gps"] is True
    assert cfg["gps_serials"][0]["id"] == 1
    assert ERR not in _levels(INAV_OK)


def test_feature_gps_off_is_error():
    text = "feature GPS\nfeature -GPS\nserial 4 2 115200 115200 0 115200\n"
    assert parse_config(text)["feature_gps"] is False
    assert ERR in _levels(text)


def test_no_gps_serial_is_error():
    text = "feature GPS\nserial 0 64 115200 57600 0 115200\nset gps_provider = UBLOX\n"
    assert parse_config(text)["gps_serials"] == []
    assert ERR in _levels(text)


def test_feature_last_occurrence_wins():
    assert parse_config("feature -GPS\nfeature GPS\n")["feature_gps"] is True
    assert parse_config("feature GPS\nfeature -GPS\n")["feature_gps"] is False


def test_comments_stripped():
    cfg = parse_config("serial 4 2 115200 115200 0 115200  # GPS on UART5\n")
    assert cfg["gps_serials"] == [{"id": 4, "baud": 115200}]


def test_runtime_feature_enabled_line():
    # `feature` (no args) prints "Enabled: ..." not "feature GPS" lines.
    on = "Enabled: RX_SERIAL GPS TELEMETRY LED_STRIP OSD AIRMODE\n"
    off = "Enabled: RX_SERIAL TELEMETRY LED_STRIP OSD AIRMODE\n"
    assert parse_config(on)["feature_gps"] is True
    assert parse_config(off)["feature_gps"] is False


def test_status_gps_not_connected():
    line = "GPS: NOT CONNECTED, UART5 57600 (set to 115200), NOT CONFIGURED, version =  unknown"
    st = parse_status_gps(f"MCU F722\n{line}\nArming disable flags: CLI\n")
    assert st is not None
    assert st["connected"] is False


def test_status_gps_connected():
    line = "GPS: CONNECTED, UART5 115200, CONFIGURED, version = 30"
    st = parse_status_gps(line)
    assert st["connected"] is True


def test_status_gps_absent():
    assert parse_status_gps("MCU F722\nno gps here\n") is None

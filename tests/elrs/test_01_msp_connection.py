"""test_01_msp_connection.py — ELRS over SPI: FC USB + MSP connectivity.

Most basic tests: confirm the FC is present on USB and responds to MSP.
Must run BEFORE any CLI-mode test (test_03+) — once the FC enters CLI mode
it stops answering MSP requests, and the serial port can only be held open
by one session at a time.

Mirrors BENCH_TEST.md Step 1 + 2.

Marks: hardware — all tests require FC on USB-C
"""
import os
import sys
import time

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from lib.serial_utils import BAUD, _serial_ports
from lib.msp import msp_request, MSP_PROTOCOL_VERSION


# ── 1. USB device visible ─────────────────────────────────────────────────────

@pytest.mark.hardware
def test_fc_usb_port_exists(fc_port: str) -> None:
    """FC serial device node must exist in /dev/."""
    assert os.path.exists(fc_port), (
        f"FC port {fc_port!r} not found. Connect FC via USB-C."
    )


@pytest.mark.hardware
def test_at_least_one_usbmodem_port() -> None:
    """At least one /dev/tty.usbmodem* or /dev/ttyACM* device must be present."""
    ports = _serial_ports()
    assert ports, "No USB-serial devices found. Connect FC via USB-C."


# ── 2. MSP protocol probe ─────────────────────────────────────────────────────

@pytest.mark.hardware
def test_msp_probe(fc_port: str) -> None:
    """FC must respond to MSP_PROTOCOL_VERSION with $M> or $X>.

    Confirms the FC is running INAV and the serial port is functional.
    Run on a freshly booted FC (not left in CLI mode by a previous test run).
    """
    import serial

    with serial.Serial(fc_port, BAUD, timeout=0.1) as ser:
        ser.reset_input_buffer()
        ser.write(msp_request(MSP_PROTOCOL_VERSION))
        deadline = time.monotonic() + 2.0
        buf = b""
        while time.monotonic() < deadline:
            avail = ser.in_waiting
            if avail:
                buf += ser.read(avail)
                if b"$M>" in buf or b"$X>" in buf:
                    break
            else:
                time.sleep(0.01)

    assert b"$M>" in buf or b"$X>" in buf, (
        f"No MSP response from {fc_port}.\n"
        "Check: INAV Configurator closed; FC not left in CLI mode by a\n"
        "previous test run (power-cycle the FC if so)."
    )

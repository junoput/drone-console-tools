"""test_03_cli_connection.py — ELRS over SPI: INAV CLI access tests.

Runs AFTER test_01_msp_connection.py / test_02_spi_flash.py (MSP-mode tests)
and BEFORE test_04_elrs_config.py / test_05_elrs_stats.py (which share the
session-scoped fc_serial CLI fixture).

  1. INAV CLI mode accessible ('# ' prompt received)
  2. INAV version string parseable (build number present)

Mirrors BENCH_TEST.md Step 1 + 2.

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

from lib.serial_utils import BAUD, PROMPT, send_cli_cmd, wait_for_prompt


# ── 1. CLI access ─────────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_cli_prompt(fc_port: str) -> None:
    """FC must enter INAV CLI mode and return '# ' prompt within 3s.

    Validates: USB-CDC comms, INAV running, '#' entry point works.

    Does NOT send 'exit' afterwards — INAV 9 reboots on CLI exit, which
    would drop the USB port for ~10s and break the fc_serial fixture used
    by the next tests.  Leaving the FC in CLI mode is harmless: enter_cli()
    re-sends '#' which simply reprints the prompt.
    """
    import serial

    with serial.Serial(fc_port, BAUD, timeout=0.2) as ser:
        time.sleep(0.3)
        ser.write(b"#\r\n")
        buf = wait_for_prompt(ser, timeout=3.0)
        if PROMPT not in buf:
            ser.write(b"#\r\n")
            buf += wait_for_prompt(ser, timeout=2.0)

    assert PROMPT in buf, (
        f"No CLI prompt ('# ') from {fc_port} within 3s. "
        "FC may be in DFU, or INAV Configurator is holding the port."
    )


# ── 2. INAV version parseable ─────────────────────────────────────────────────

@pytest.mark.hardware
def test_inav_version(fc_serial) -> None:
    """CLI 'version' must return a string containing 'INAV' and a build number.

    Expected format: # INAV/LIONBEE_V2_REVB 9.0.1 ...
    """
    out = send_cli_cmd(fc_serial, "version", timeout=3.0)

    assert "INAV" in out.upper(), (
        f"'version' output does not mention INAV:\n{out}"
    )
    assert re.search(r"\d+\.\d+\.\d+", out), (
        f"No version number (X.Y.Z) in 'version' output:\n{out}"
    )

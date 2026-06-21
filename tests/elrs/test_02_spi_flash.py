"""test_spi_flash.py — ELRS over SPI: SPI flash (M25P16) presence tests.

The LionBee V2 uses an M25P16 16Mbit (2MB) SPI flash for blackbox logging.
These tests query flash geometry via MSP_DATAFLASH_SUMMARY and validate:
  - Flash is detected (totalSize > 0)
  - Reported size is consistent with known hardware (512KB–8192KB range)
  - usedSize <= totalSize (no corruption in flash metadata)

MSP path: FC must be in MSP mode (not CLI).  Use find_port_raw / fc_port
fixture which uses the MSP probe.

Marks: hardware — all tests require FC on USB-C
"""
import os
import struct
import sys
import time

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from lib.msp import (
    MSP_DATAFLASH_SUMMARY,
    msp_request,
    read_msp_response,
)

# LionBee V2 has M25P16 = 2MB but INAV may report up to 8MB (config upper bound)
_FLASH_MIN_KB = 512
_FLASH_MAX_KB = 8192


def _get_flash_info(fc_port: str) -> dict:
    """Query FC flash geometry via MSP.  Returns dict with total/used/sectors."""
    import serial

    with serial.Serial(fc_port, 115200, timeout=0.5) as ser:
        time.sleep(0.3)
        ser.reset_input_buffer()
        ser.write(msp_request(MSP_DATAFLASH_SUMMARY))
        _, payload = read_msp_response(ser, timeout=5.0)

    if len(payload) < 13:
        raise RuntimeError(
            f"Short DATAFLASH_SUMMARY response ({len(payload)} bytes, expected ≥13)"
        )
    flags, sectors, total, used = struct.unpack_from("<BIII", payload, 0)
    return {
        "flags":   flags,
        "sectors": sectors,
        "total_kb": total // 1024,
        "used_kb":  used  // 1024,
        "total_b":  total,
        "used_b":   used,
    }


# ── tests ─────────────────────────────────────────────────────────────────────

@pytest.mark.hardware
def test_spi_flash_detected(fc_port: str) -> None:
    """MSP_DATAFLASH_SUMMARY must return a non-zero totalSize.

    A zero totalSize means the SX1280 SPI flash was not detected.
    Possible causes: SPI2 conflict (OSD/VTX/ELRS share SPI2), CS line not
    toggling, or flashInit() not called — see BENCH_TEST.md SPI2 sanity.
    """
    info = _get_flash_info(fc_port)
    assert info["total_b"] > 0, (
        "SPI flash totalSize = 0 — flash not detected. "
        "Check SPI2 bus, CS (PA8), and flashInit() in target config."
    )


@pytest.mark.hardware
def test_spi_flash_size_plausible(fc_port: str) -> None:
    """Flash total size must be in the expected range for LionBee V2 hardware.

    Expected: M25P16 = 2048 KB, INAV may round to 2048 KB or similar.
    Range check: 512 KB – 8192 KB.
    """
    info = _get_flash_info(fc_port)
    total_kb = info["total_kb"]
    assert _FLASH_MIN_KB <= total_kb <= _FLASH_MAX_KB, (
        f"Flash totalSize = {total_kb} KB is outside expected range "
        f"[{_FLASH_MIN_KB}, {_FLASH_MAX_KB}] KB for LionBee V2 hardware."
    )


@pytest.mark.hardware
def test_spi_flash_used_lte_total(fc_port: str) -> None:
    """usedSize must not exceed totalSize (MSP metadata integrity check)."""
    info = _get_flash_info(fc_port)
    assert info["used_b"] <= info["total_b"], (
        f"Flash usedSize ({info['used_kb']} KB) > totalSize ({info['total_kb']} KB) "
        "— flash metadata may be corrupted. Try: drone blackbox erase"
    )


@pytest.mark.hardware
def test_spi_flash_sectors_nonzero(fc_port: str) -> None:
    """Sector count reported by DATAFLASH_SUMMARY must be non-zero."""
    info = _get_flash_info(fc_port)
    assert info["sectors"] > 0, (
        f"Flash sector count = 0. Flash not initialized or wrong target config."
    )

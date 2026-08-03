"""test_firmware_image.py — Intel HEX conversion and image sanity (no hardware).

Covers what `drone flash` relies on when handed a cloud-build .hex: a correct
flat binary, and a refusal when the result could not boot.
"""
import os
import sys

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from lib.firmware import (FLASH_BASE, FirmwareError, check_image, find_images,
                          hex_to_bin, resolve_flashable)


def _record(rectype: int, offset: int, payload: bytes) -> str:
    body = bytes([len(payload), offset >> 8 & 0xFF, offset & 0xFF, rectype]) + payload
    return ":" + (body + bytes([(-sum(body)) & 0xFF])).hex().upper()


# Minimal image: vector table (SP in SRAM, reset vector in flash) at 0x08000000.
VECTORS = bytes.fromhex("00000120") + bytes.fromhex("95170508")
MINIMAL_HEX = "\n".join([
    _record(0x04, 0, b"\x08\x00"),      # extended linear address -> 0x0800xxxx
    _record(0x00, 0x0000, VECTORS),
    _record(0x01, 0, b""),              # EOF
])


def test_hex_to_bin_roundtrip():
    assert hex_to_bin(MINIMAL_HEX) == VECTORS


def test_hex_to_bin_pads_gaps_with_erased_flash():
    text = "\n".join([
        _record(0x04, 0, b"\x08\x00"),
        _record(0x00, 0x0000, b"\x01\x02"),
        _record(0x00, 0x0008, b"\x03"),   # 6-byte hole
        _record(0x01, 0, b""),
    ])
    blob = hex_to_bin(text)
    assert blob == b"\x01\x02" + b"\xff" * 6 + b"\x03"


def test_hex_to_bin_stops_at_eof_record():
    text = MINIMAL_HEX + "\n" + _record(0x00, 0x0100, b"\xde\xad")
    assert hex_to_bin(text) == VECTORS


def test_hex_to_bin_rejects_bad_checksum():
    broken = MINIMAL_HEX.replace(":020000040800F2", ":020000040800F3")
    with pytest.raises(FirmwareError, match="checksum"):
        hex_to_bin(broken)


def test_hex_to_bin_rejects_non_hex_input():
    with pytest.raises(FirmwareError, match="Intel HEX"):
        hex_to_bin("this is a .bin, not a .hex")


def test_hex_to_bin_rejects_address_below_base():
    text = "\n".join([_record(0x04, 0, b"\x00\x00"),
                      _record(0x00, 0x0000, b"\x01"),
                      _record(0x01, 0, b"")])
    with pytest.raises(FirmwareError, match="below base"):
        hex_to_bin(text)


def test_check_image_accepts_a_real_vector_table():
    assert check_image(VECTORS) == []


def test_check_image_flags_a_reset_vector_outside_flash():
    # Bytes taken from a file that was mistaken for firmware: the stack
    # pointer happens to land in SRAM, but the reset vector gives it away.
    problems = check_image(bytes.fromhex("e9020320") + bytes.fromhex("80f41040"))
    assert problems == ["reset vector 0x4010f480 is not in flash at 0x8000000"]


def test_check_image_flags_both_vectors_when_wrong():
    problems = check_image(b"\x00\x00\x00\x00" + b"\x00\x00\x00\x00")
    assert len(problems) == 2
    assert "stack pointer" in problems[0]
    assert "reset vector" in problems[1]


def test_check_image_flags_a_stub():
    assert check_image(b"\x00") != []


def test_resolve_flashable_converts_hex_and_caches(tmp_path):
    source = tmp_path / "fw.hex"
    source.write_text(MINIMAL_HEX)

    converted = resolve_flashable(source)
    assert converted == tmp_path / "fw.bin"
    assert converted.read_bytes() == VECTORS

    # A second call must not rewrite an up-to-date .bin.
    stamp = converted.stat().st_mtime_ns
    assert resolve_flashable(source) == converted
    assert converted.stat().st_mtime_ns == stamp


def test_resolve_flashable_passes_bin_through(tmp_path):
    source = tmp_path / "fw.bin"
    source.write_bytes(VECTORS)
    assert resolve_flashable(source) == source


def test_resolve_flashable_rejects_unbootable_image(tmp_path):
    source = tmp_path / "fw.bin"
    source.write_bytes(b"\x00" * 64)
    with pytest.raises(FirmwareError, match="bootable"):
        resolve_flashable(source)


def test_resolve_flashable_rejects_unknown_suffix(tmp_path):
    source = tmp_path / "fw.elf"
    source.write_bytes(VECTORS)
    with pytest.raises(FirmwareError, match="unsupported firmware type"):
        resolve_flashable(source)


def test_find_images_newest_first(tmp_path):
    old, new, ignored = (tmp_path / "old.bin", tmp_path / "new.hex",
                         tmp_path / "notes.txt")
    for path in (old, new, ignored):
        path.write_bytes(b"x")
    os.utime(old, (1_000_000, 1_000_000))
    os.utime(new, (2_000_000, 2_000_000))
    assert find_images(tmp_path) == [new, old]


def test_find_images_on_missing_directory(tmp_path):
    assert find_images(tmp_path / "nope") == []


def test_flash_base_is_stm32_internal_flash():
    assert FLASH_BASE == 0x08000000

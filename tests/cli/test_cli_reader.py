"""test_cli_reader.py — CLI response reading and banner parsing (no hardware).

The regression that motivates most of this: every comment line of a
`dump`/`diff` starts with '# ', which is also the CLI prompt, so a reader that
stops at the first '# ' anywhere in the buffer truncates a 1500-line dump to
its first few lines.
"""
import os
import sys

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from lib import serial_utils
from lib.cli import parse_version_banner
from lib.serial_utils import (read_until_idle, send_cli_cmd, wait_for_fc_port,
                              wait_for_prompt)

FAST_SETTLE = 0.01

DUMP_BODY = (
    "# version\r\n"
    "# Betaflight / STM32F7X2 (S7X2) 4.5.2 Mar 20 2025 / 06:58:20 (024f8e13d)\r\n"
    "\r\n"
    "# start the command batch\r\nbatch start\r\n"
    "\r\n# reset configuration to default settings\r\ndefaults nosave\r\n"
    "board_name BLADE_F7\r\n"
    "# feature\r\nfeature GPS\r\n"
    "# save configuration\r\nsave\r\n"
)


class FakeSerial:
    """Serial stub that hands out canned output in chunks, then goes quiet."""

    def __init__(self, chunks):
        self.chunks = list(chunks)
        self.written = b""

    @property
    def in_waiting(self) -> int:
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, size: int = 1) -> bytes:
        if not self.chunks:
            return b""
        chunk = self.chunks.pop(0)
        return chunk[:size]

    def write(self, data: bytes) -> int:
        self.written += data
        return len(data)


def test_wait_for_prompt_reads_past_comment_lines():
    ser = FakeSerial([DUMP_BODY.encode(), b"# "])
    out = wait_for_prompt(ser, timeout=2.0, settle=FAST_SETTLE).decode()
    assert out.endswith("# ")
    assert "board_name BLADE_F7" in out
    assert out.count("\r\n") == DUMP_BODY.count("\r\n")


def test_wait_for_prompt_reassembles_split_chunks():
    chunks = [DUMP_BODY[i:i + 7].encode() for i in range(0, len(DUMP_BODY), 7)]
    ser = FakeSerial(chunks + [b"# "])
    assert wait_for_prompt(ser, 2.0, FAST_SETTLE).decode() == DUMP_BODY + "# "


def test_wait_for_prompt_times_out_without_a_prompt():
    ser = FakeSerial([b"no prompt here\r\n"])
    out = wait_for_prompt(ser, timeout=0.2, settle=FAST_SETTLE)
    assert out == b"no prompt here\r\n"


def test_read_until_idle_returns_everything_sent():
    ser = FakeSerial([b"one\r\n", b"two\r\n", b"# three\r\n"])
    assert read_until_idle(ser, 2.0, FAST_SETTLE) == b"one\r\ntwo\r\n# three\r\n"


def test_send_cli_cmd_strips_echo_and_prompt():
    ser = FakeSerial([b"get gps_provider\r\n", b"gps_provider = UBLOX\r\n", b"# "])
    assert send_cli_cmd(ser, "get gps_provider", 2.0, FAST_SETTLE) \
        == "gps_provider = UBLOX"
    assert ser.written == b"get gps_provider\r\n"


def test_send_cli_cmd_returns_full_dump():
    ser = FakeSerial([b"diff all\r\n", DUMP_BODY.encode(), b"# "])
    out = send_cli_cmd(ser, "diff all", 2.0, FAST_SETTLE)
    assert out.splitlines()[-1] == "save"
    assert "board_name BLADE_F7" in out


def test_wait_for_fc_port_rides_out_a_reboot(monkeypatch):
    # The FC reboots when a CLI session ends, so the port vanishes for a
    # second or two — that must not read as "no FC attached".
    answers = ["", "", "/dev/tty.usbmodem123"]
    monkeypatch.setattr(serial_utils, "find_fc_port", lambda *a, **k: answers.pop(0))
    assert wait_for_fc_port(timeout=5.0, poll=0.01) == "/dev/tty.usbmodem123"
    assert answers == []


def test_wait_for_fc_port_gives_up_when_there_is_no_fc(monkeypatch):
    monkeypatch.setattr(serial_utils, "find_fc_port", lambda *a, **k: "")
    assert wait_for_fc_port(timeout=0.05, poll=0.01) == ""


def test_parse_betaflight_banner():
    banner = (
        "# Betaflight / STM32F7X2 (S7X2) 4.5.2 Mar 20 2025 / 06:58:20 (024f8e13d) MSP API: 1.46\n"
        "# config rev: 0f78778\n"
        "# board: manufacturer_id: RUSH, board_name: BLADE_F7\n"
    )
    assert parse_version_banner(banner) == {
        "variant": "betaflight",
        "firmware": "4.5.2",
        "board_name": "BLADE_F7",
        "manufacturer_id": "RUSH",
        "mcu": "STM32F7X2",
    }


def test_parse_date_versioned_banner():
    banner = "# Betaflight / STM32F7X2 (S7X2) 2026.6.1 Aug 2 2026 / 10:00:00\n"
    parsed = parse_version_banner(banner)
    assert parsed["firmware"] == "2026.6.1"
    assert parsed["variant"] == "betaflight"


def test_parse_inav_banner():
    parsed = parse_version_banner("# INAV/MATEKF722SE 9.0.0 Mar  1 2025")
    assert parsed["variant"] == "inav"
    assert parsed["board_name"] == "MATEKF722SE"
    assert parsed["firmware"] == "9.0.0"


def test_parse_unknown_banner_returns_blanks():
    assert parse_version_banner("garbage") == {
        "variant": "", "firmware": "", "board_name": "",
        "manufacturer_id": "", "mcu": "",
    }

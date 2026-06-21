#!/usr/bin/env python3
"""Send one INAV CLI command via serial and print the response.

Usage:
    drone_debug.py <port> <baud> <command words...>

The command words are joined with spaces and sent as a single CLI line.
Reads back until the CLI prompt '# ' is seen or READ_TIMEOUT expires.
Exit non-zero on port error or timeout with no data.

Called by the 'drone debug <cmd>' wrapper — use that instead of invoking
this script directly.
"""
import sys
import os
import time

# Allow running from tools/ or tools/lib/
_TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

try:
    import serial
except ImportError:
    print("ERROR: pyserial not installed. Run: pip3 install pyserial", file=sys.stderr)
    sys.exit(1)

from lib.serial_utils import PROMPT, wait_for_prompt

READ_TIMEOUT = 4.0
WAKE_TIMEOUT = 2.0
_REBOOT_WORDS = frozenset({"dfu", "save", "defaults", "exit"})


def main() -> None:
    if len(sys.argv) < 4:
        print(f"Usage: {sys.argv[0]} <port> <baud> <command...>", file=sys.stderr)
        sys.exit(1)

    port = sys.argv[1]
    baud = int(sys.argv[2])
    cmd  = " ".join(sys.argv[3:])

    try:
        ser = serial.Serial(port, baud, timeout=0.1)
    except serial.SerialException as e:
        print(f"ERROR: cannot open {port}: {e}", file=sys.stderr)
        sys.exit(1)

    # Enter CLI — INAV requires '#' to switch from MSP to CLI
    ser.write(b"#\r\n")
    wake = wait_for_prompt(ser, WAKE_TIMEOUT)
    if PROMPT not in wake:
        ser.write(b"#\r\n")
        wake = wait_for_prompt(ser, WAKE_TIMEOUT)

    if PROMPT not in wake:
        print("WARNING: no CLI prompt after '#'. FC may not be running INAV.", file=sys.stderr)
        print("  Check: drone status — is port correct?", file=sys.stderr)

    ser.write((cmd + "\r\n").encode())

    is_reboot_cmd = any(
        line.strip().lower() in _REBOOT_WORDS for line in cmd.splitlines()
    )

    try:
        response = wait_for_prompt(ser, READ_TIMEOUT)
    except serial.SerialException:
        if is_reboot_cmd:
            ser.close()
            print(f"[device disconnected — {cmd} sent]")
            sys.exit(0)
        raise

    if not is_reboot_cmd:
        try:
            ser.write(b"exit\r\n")
            time.sleep(0.3)
        except serial.SerialException:
            pass

    ser.close()

    if not response.strip():
        print(f"ERROR: no response within {READ_TIMEOUT}s. FC connected? Try 'drone status'.", file=sys.stderr)
        sys.exit(1)

    text = response.decode(errors="replace")
    cmd_echo = cmd + "\r\n"
    if text.startswith(cmd_echo):
        text = text[len(cmd_echo):]
    if text.endswith("# "):
        text = text[:-2]
    print(text.rstrip())


if __name__ == "__main__":
    main()

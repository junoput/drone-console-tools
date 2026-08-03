"""serial_utils.py — Port discovery and INAV serial helpers.

All tools import from here instead of duplicating port-find logic.

Port detection priority:
  1. Env override: DRONE_FC_PORT / DRONE_TX_PORT
  2. MSP probe: sends MSP v1 cmd=1, checks for $M> / $X>  (FC in MSP mode)
  3. CLI probe: sends '#', checks for '# '               (FC in CLI mode)
  4. First /dev/tty.usbmodem* or /dev/ttyACM*            (fallback)

TX port = first USB-serial that is NOT the FC port.
"""
import glob
import os
import sys
import time

BAUD: int = 115200
PROMPT: bytes = b"# "
# Quiet time that marks the end of a response.  The FC streams a dump in
# bursts, so anything shorter risks cutting a dump short; anything longer just
# slows every command down.
SETTLE: float = 0.3
_MSP_PROBE_CMD: bytes = b"$M<\x00\x01\x01"  # MSP v1 MSP_PROTOCOL_VERSION


def _serial_ports() -> list[str]:
    """Return all candidate USB-serial ports, sorted."""
    return sorted(
        glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/ttyACM*")
    )


def _probe_msp(port: str, baud: int = BAUD) -> bool:
    """Return True if port responds to MSP probe with $M> or $X>.

    Safe for MSP-mode FC (does NOT enter CLI).
    """
    try:
        import serial
    except ImportError:
        return False
    try:
        with serial.Serial(port, baud, timeout=0.1) as s:
            s.write(_MSP_PROBE_CMD)
            time.sleep(0.35)
            avail = s.in_waiting
            buf = s.read(avail) if avail else b""
        return b"$M>" in buf or b"$X>" in buf
    except Exception:
        return False


def _probe_cli(port: str, baud: int = BAUD) -> bool:
    """Return True if port responds to '#' with INAV CLI prompt '# '."""
    try:
        import serial
    except ImportError:
        return False
    try:
        with serial.Serial(port, baud, timeout=0.2) as s:
            s.write(b"#\r\n")
            time.sleep(0.35)
            avail = s.in_waiting
            buf = s.read(avail) if avail else b""
        return PROMPT in buf
    except Exception:
        return False


def find_fc_port(baud: int = BAUD) -> str:
    """Return the FC serial port, or empty string if not found.

    Checks DRONE_FC_PORT env first.  Then probes each USB-serial port
    (MSP probe first, CLI probe second) and returns the first that answers.
    Falls back to the first available port.
    """
    override = os.environ.get("DRONE_FC_PORT", "")
    if override:
        return override

    ports = _serial_ports()
    if not ports:
        return ""

    for p in ports:
        if _probe_msp(p, baud):
            return p
    for p in ports:
        if _probe_cli(p, baud):
            return p
    return ports[0]


def wait_for_fc_port(timeout: float = 15.0, baud: int = BAUD,
                     poll: float = 0.5) -> str:
    """Return the FC port, waiting up to `timeout` for it to appear.

    Both firmwares reboot when a CLI session ends, so the port disappears for
    a couple of seconds after every `drone` command that used the CLI — and
    after a flash.  Anything that runs back-to-back has to wait that out
    instead of concluding there is no FC.
    """
    deadline = time.monotonic() + timeout
    while True:
        port = find_fc_port(baud)
        if port:
            return port
        if time.monotonic() >= deadline:
            return ""
        time.sleep(poll)


def find_tx_port(baud: int = BAUD) -> str:
    """Return the TX (RadioMaster) serial port, or empty string.

    Checks DRONE_TX_PORT env first.  Otherwise returns the first USB-serial
    port that is NOT the FC port.
    """
    override = os.environ.get("DRONE_TX_PORT", "")
    if override:
        return override

    ports = _serial_ports()
    if not ports:
        return ""

    fc = find_fc_port(baud)
    for p in ports:
        if p != fc:
            return p
    return ""


def read_until_idle(ser: "serial.Serial", timeout: float,
                    settle: float = SETTLE) -> bytes:
    """Read from ser until it stops sending for `settle` seconds, or timeout.

    For output whose end cannot be recognised from its content.  Returns all
    bytes read.
    """
    buf = b""
    last = time.monotonic()
    deadline = last + timeout
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
            last = time.monotonic()
        elif buf and time.monotonic() - last >= settle:
            break
    return buf


def wait_for_prompt(ser: "serial.Serial", timeout: float,
                    settle: float = SETTLE) -> bytes:
    """Read from ser until the CLI prompt ('# ') is reached, or timeout.

    The prompt is only recognised at the *end* of the buffer after the FC has
    been quiet for `settle` seconds.  A plain 'is "# " in the buffer' test is
    wrong: every comment line of a `dump`/`diff` starts with '# ', so it stops
    the read on the first comment and truncates the output.

    Uses in_waiting to avoid pyserial blocking on large reads.
    Returns all bytes read (including the prompt).
    """
    buf = b""
    last = time.monotonic()
    deadline = last + timeout
    while time.monotonic() < deadline:
        chunk = ser.read(ser.in_waiting or 1)
        if chunk:
            buf += chunk
            last = time.monotonic()
        elif buf.endswith(PROMPT) and time.monotonic() - last >= settle:
            break
    return buf


def send_cli_cmd(ser: "serial.Serial", cmd: str, timeout: float = 4.0,
                 settle: float = SETTLE) -> str:
    """Send one CLI command, wait for prompt, return decoded response.

    Strips the echoed command and trailing '# ' prompt.
    Assumes CLI mode already active (call enter_cli() first).
    """
    ser.write((cmd + "\r\n").encode())
    raw = wait_for_prompt(ser, timeout, settle)
    text = raw.decode(errors="replace")
    echo = cmd + "\r\n"
    if text.startswith(echo):
        text = text[len(echo):]
    if text.endswith("# "):
        text = text[:-2]
    return text.strip()


def enter_cli(ser: "serial.Serial", retries: int = 2) -> bool:
    """Send '#' to enter INAV CLI mode.

    Returns True if prompt received, False on timeout.
    Does NOT send 'exit' — caller is responsible for leaving CLI.
    """
    for _ in range(retries):
        ser.write(b"#\r\n")
        wake = wait_for_prompt(ser, 2.0)
        if PROMPT in wake:
            return True
    return False

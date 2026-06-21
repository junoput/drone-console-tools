"""cli.py — flight-controller CLI session context manager.

Works with any firmware that exposes the MSP/CLI plumbing — INAV and
Betaflight both use the same '#' prompt and `get`/`set`/`save` grammar.

Usage:
    from lib.cli import FCCli

    with FCCli(port) as cli:
        print(cli.send("version"))
        uid_a = cli.get("expresslrs_uid_a")

FCCli opens the serial port, enters CLI mode (sends '#'), and on __exit__
sends 'exit' so MSP/Configurator can reconnect cleanly.  Reboot commands
(save, dfu, bl, defaults) are detected and the exit is skipped since the FC
disconnects on its own.
"""
import time

from .serial_utils import BAUD, PROMPT, enter_cli, send_cli_cmd, wait_for_prompt

# Commands that drop the USB link: INAV reboots on CLI exit, both firmwares
# reboot on save/defaults, and the bootloader commands (dfu=INAV, bl=Betaflight)
# disconnect immediately.
_REBOOT_CMDS = frozenset({"save", "dfu", "bl", "defaults", "exit"})


class FCCliError(RuntimeError):
    pass


# Back-compat alias — earlier code/tests imported InavCLIError.
InavCLIError = FCCliError


class FCCli:
    """Context manager for a flight-controller CLI serial session.

    Parameters
    ----------
    port : str
        Serial port, e.g. /dev/tty.usbmodem...
    baud : int
        Baud rate (default 115200).
    open_timeout : float
        Seconds to wait for CLI prompt on entry (default 4.0).
    """

    def __init__(self, port: str, baud: int = BAUD, open_timeout: float = 4.0):
        self.port         = port
        self.baud         = baud
        self.open_timeout = open_timeout
        self._ser         = None
        self._in_cli      = False

    def __enter__(self) -> "FCCli":
        try:
            import serial
        except ImportError:
            raise FCCliError("pyserial not installed — run: pip3 install pyserial")

        try:
            self._ser = serial.Serial(self.port, self.baud, timeout=0.1,
                                      dsrdtr=False, rtscts=False)
        except serial.SerialException as e:
            raise FCCliError(f"Cannot open {self.port}: {e}") from e

        time.sleep(0.3)
        self._in_cli = enter_cli(self._ser)
        if not self._in_cli:
            self._ser.close()
            raise FCCliError(
                f"No CLI prompt from {self.port}.  "
                "Check: FC connected, Configurator closed."
            )
        return self

    def __exit__(self, exc_type, exc_val, exc_tb) -> bool:
        if self._ser and self._ser.is_open:
            if self._in_cli:
                try:
                    self._ser.write(b"exit\r\n")
                    time.sleep(0.3)
                except Exception:
                    pass
            try:
                self._ser.close()
            except Exception:
                pass
        return False  # don't suppress exceptions

    # ── Public API ─────────────────────────────────────────────────────────

    def send(self, cmd: str, timeout: float = 4.0) -> str:
        """Send a CLI command and return the response as a string.

        Handles reboot commands (save/dfu/defaults) that disconnect the FC
        mid-read without raising an error.
        """
        import serial as _serial

        is_reboot = any(
            line.strip().lower() in _REBOOT_CMDS
            for line in cmd.splitlines()
        )

        try:
            response = send_cli_cmd(self._ser, cmd, timeout)
        except _serial.SerialException:
            if is_reboot:
                self._in_cli = False
                return f"[FC rebooting after '{cmd}']"
            raise

        if is_reboot:
            self._in_cli = False
        return response

    def get(self, param: str) -> str:
        """Return the value of a single CLI parameter (get <param>).

        Returns the raw value string, e.g. '115200' or 'UBLOX'.
        Raises FCCliError if the parameter is not found.
        """
        out = self.send(f"get {param}")
        # CLI format: "<param> = <value>\n..."
        for line in out.splitlines():
            line = line.strip()
            if line.lower().startswith(param.lower()):
                parts = line.split("=", 1)
                if len(parts) == 2:
                    return parts[1].strip()
        raise FCCliError(f"Parameter '{param}' not found in CLI output:\n{out}")

    def set(self, param: str, value: str) -> str:
        """Set a single CLI parameter and return the FC response."""
        return self.send(f"set {param}={value}")

    def version(self) -> str:
        """Return the firmware version string (INAV or Betaflight)."""
        return self.send("version")

    def variant(self) -> str:
        """Return the firmware family, lower-case: 'inav', 'betaflight', or ''.

        Parsed from the `version` banner, which both firmwares print, e.g.
        '# INAV 9.0.0 ...' or '# Betaflight / STM32F7X2 (S7X2) 4.5.2 ...'.
        """
        banner = self.version().lower()
        if "betaflight" in banner:
            return "betaflight"
        if "inav" in banner:
            return "inav"
        return ""


# Back-compat alias — earlier code/tests imported InavCLI.
InavCLI = FCCli

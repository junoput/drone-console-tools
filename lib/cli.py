"""cli.py — INAV CLI session context manager.

Usage:
    from lib.cli import InavCLI

    with InavCLI(port) as cli:
        print(cli.send("version"))
        uid_a = cli.get("expresslrs_uid_a")

InavCLI opens the serial port, enters CLI mode (sends '#'), and on __exit__
sends 'exit' so MSP/Configurator can reconnect cleanly.  Reboot commands
(save, dfu, defaults) are detected and the exit is skipped since the FC
disconnects on its own.
"""
import time

from .serial_utils import BAUD, PROMPT, enter_cli, send_cli_cmd, wait_for_prompt

_REBOOT_CMDS = frozenset({"save", "dfu", "defaults", "exit"})


class InavCLIError(RuntimeError):
    pass


class InavCLI:
    """Context manager for an INAV CLI serial session.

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

    def __enter__(self) -> "InavCLI":
        try:
            import serial
        except ImportError:
            raise InavCLIError("pyserial not installed — run: pip3 install pyserial")

        try:
            self._ser = serial.Serial(self.port, self.baud, timeout=0.1,
                                      dsrdtr=False, rtscts=False)
        except serial.SerialException as e:
            raise InavCLIError(f"Cannot open {self.port}: {e}") from e

        time.sleep(0.3)
        self._in_cli = enter_cli(self._ser)
        if not self._in_cli:
            self._ser.close()
            raise InavCLIError(
                f"No CLI prompt from {self.port}.  "
                "Check: FC connected, INAV Configurator closed."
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
        """Return the value of a single INAV CLI parameter (get <param>).

        Returns the raw value string, e.g. '115200' or 'EXPRESSLRS'.
        Raises InavCLIError if the parameter is not found.
        """
        out = self.send(f"get {param}")
        # INAV CLI format: "<param> = <value>\n..."
        for line in out.splitlines():
            line = line.strip()
            if line.lower().startswith(param.lower()):
                parts = line.split("=", 1)
                if len(parts) == 2:
                    return parts[1].strip()
        raise InavCLIError(f"Parameter '{param}' not found in CLI output:\n{out}")

    def set(self, param: str, value: str) -> str:
        """Set a single CLI parameter and return the FC response."""
        return self.send(f"set {param}={value}")

    def version(self) -> str:
        """Return the INAV version string."""
        return self.send("version")

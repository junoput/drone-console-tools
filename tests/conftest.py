"""conftest.py — shared fixtures and CLI options for hardware/tools tests.

Test marks
----------
hardware    Requires FC connected via USB-C.  Pass --hardware to run.
integration Requires WiFi backpack reachable at DRONE_BACKPACK_IP.
            Pass --integration to run.

Quick start
-----------
# Unit/offline tests only (no hardware needed):
    pytest tests/

# With FC connected:
    pytest tests/ --hardware

# With FC + WiFi backpack:
    pytest tests/ --hardware --integration

# Override ports/IPs:
    pytest tests/ --hardware --fc-port /dev/tty.usbmodem123
    pytest tests/ --integration --backpack-ip 192.168.4.1
"""
import glob
import os
import sys
import time

import pytest

# Make lib/ importable from test files
_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)


# ── CLI options ──────────────────────────────────────────────────────────────

def pytest_addoption(parser: pytest.Parser) -> None:
    parser.addoption(
        "--hardware", action="store_true", default=False,
        help="Run tests that require FC on USB-C",
    )
    parser.addoption(
        "--integration", action="store_true", default=False,
        help="Run tests that require WiFi backpack reachable",
    )
    parser.addoption(
        "--fc-port", default=None,
        help="Force FC serial port (default: auto-detect)",
    )
    parser.addoption(
        "--backpack-ip", default=os.environ.get("DRONE_BACKPACK_IP", "10.0.0.1"),
        help="ELRS WiFi backpack IP (default: 10.0.0.1 or DRONE_BACKPACK_IP env)",
    )
    parser.addoption(
        "--udp-port", default=14550, type=int,
        help="UDP port to receive MAVLink from backpack (default: 14550)",
    )


def pytest_configure(config: pytest.Config) -> None:
    config.addinivalue_line("markers", "hardware: requires FC on USB-C")
    config.addinivalue_line("markers", "integration: requires WiFi backpack reachable")


def pytest_collection_modifyitems(
    config: pytest.Config, items: list[pytest.Item]
) -> None:
    skip_hw = pytest.mark.skip(reason="Pass --hardware to run FC tests")
    skip_int = pytest.mark.skip(reason="Pass --integration to run backpack tests")

    for item in items:
        if "hardware" in item.keywords and not config.getoption("--hardware"):
            item.add_marker(skip_hw)
        if "integration" in item.keywords and not config.getoption("--integration"):
            item.add_marker(skip_int)


# ── Session-scoped fixtures ──────────────────────────────────────────────────

@pytest.fixture(scope="session")
def fc_port(request: pytest.FixtureRequest) -> str:
    """Return the FC serial port string (auto-detected or from --fc-port)."""
    override = request.config.getoption("--fc-port")
    if override:
        return override
    env = os.environ.get("DRONE_FC_PORT", "")
    if env:
        return env
    from lib.serial_utils import find_fc_port
    port = find_fc_port()
    if not port:
        pytest.skip("No FC serial port found — connect FC via USB-C or pass --fc-port")
    return port


@pytest.fixture(scope="session")
def backpack_ip(request: pytest.FixtureRequest) -> str:
    """Return the ELRS WiFi backpack IP address."""
    return request.config.getoption("--backpack-ip")


@pytest.fixture(scope="session")
def udp_port(request: pytest.FixtureRequest) -> int:
    """Return the UDP port for MAVLink reception."""
    return request.config.getoption("--udp-port")


@pytest.fixture(scope="session")
def fc_serial(fc_port: str):
    """Open a serial connection to the FC for the whole test session.

    Enters CLI mode on open, sends 'exit' on teardown so MSP can reconnect.
    Tests that need CLI share this connection — each test calls send_cli_cmd
    directly via the serial object or uses the InavCLI context manager per test.
    """
    try:
        import serial
    except ImportError:
        pytest.skip("pyserial not installed — pip3 install pyserial")

    from lib.serial_utils import enter_cli, wait_for_prompt

    try:
        ser = serial.Serial(fc_port, 115200, timeout=0.1, dsrdtr=False, rtscts=False)
    except serial.SerialException as e:
        pytest.skip(f"Cannot open {fc_port}: {e}")

    time.sleep(0.3)
    ok = enter_cli(ser)
    if not ok:
        ser.close()
        pytest.skip(f"No CLI prompt from {fc_port} — INAV Configurator open?")

    yield ser

    # Teardown: leave CLI so MSP tools can reconnect
    try:
        ser.write(b"exit\r\n")
        time.sleep(0.3)
        ser.close()
    except Exception:
        pass

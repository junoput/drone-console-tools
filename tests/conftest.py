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
        "--hardware-write", action="store_true", default=False,
        help="Run FC tests that WRITE config (they restore it afterwards). "
             "Implies --hardware.",
    )
    parser.addoption(
        "--network", action="store_true", default=False,
        help="Run tests that call the Betaflight cloud build server",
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
    config.addinivalue_line("markers", "hardware_write: writes FC config, then restores it")
    config.addinivalue_line("markers", "network: calls the Betaflight cloud build server")


def pytest_collection_modifyitems(
    config: pytest.Config, items: list[pytest.Item]
) -> None:
    skip_hw = pytest.mark.skip(reason="Pass --hardware to run FC tests")
    skip_int = pytest.mark.skip(reason="Pass --integration to run backpack tests")
    skip_net = pytest.mark.skip(reason="Pass --network to run build-server tests")
    skip_write = pytest.mark.skip(
        reason="Pass --hardware-write to run tests that write FC config")

    # Writing config is opt-in on its own: --hardware alone must never modify
    # the FC, so a run left half-finished cannot cost someone their tune.
    hardware = config.getoption("--hardware") or config.getoption("--hardware-write")

    for item in items:
        if "hardware" in item.keywords and not hardware:
            item.add_marker(skip_hw)
        if "hardware_write" in item.keywords and not config.getoption("--hardware-write"):
            item.add_marker(skip_write)
        if "integration" in item.keywords and not config.getoption("--integration"):
            item.add_marker(skip_int)
        if "network" in item.keywords and not config.getoption("--network"):
            item.add_marker(skip_net)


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
    # Wait rather than probe once: the FC reboots when a CLI session ends, so
    # a test run that follows any CLI command starts with the port missing.
    from lib.serial_utils import wait_for_fc_port
    port = wait_for_fc_port(20.0)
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

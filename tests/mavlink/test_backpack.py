"""test_backpack.py — MAVLink over ELRS: WiFi backpack HTTP API tests.

Tests the ELRS WiFi backpack (ExpressLRS Backpack / built-in WiFi module) HTTP
API.  The backpack bridges MAVLink from the ELRS RF link to UDP on WiFi.

Backpack HTTP endpoints:
  GET /config   → JSON with firmware version, device info
  GET /mavlink  → JSON with MAVLink port config + counters

Tests:
  1. Backpack HTTP server is reachable (TCP connect)
  2. /config returns valid JSON
  3. /mavlink returns valid JSON with expected keys
  4. MAVLink port config is consistent (send/listen ports are valid)
  5. drops_down counter is accessible (used for DIAGNOSTIC_DROP_ANALYSIS.md)

Context: DIAGNOSTIC_DROP_ANALYSIS.md shows backpack reboots every ~2-3min are
the primary source of bulk drop events (~175 drops/burst).  These tests verify
the API is up and the port config is correct before running stream tests.

Marks: integration — all tests require WiFi backpack reachable at backpack_ip
"""
import json
import os
import sys
import urllib.request
import urllib.error

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

_HTTP_TIMEOUT = 5.0  # seconds


def _get_json(ip: str, path: str) -> dict:
    url = f"http://{ip}{path}"
    try:
        with urllib.request.urlopen(url, timeout=_HTTP_TIMEOUT) as resp:
            raw = resp.read()
        return json.loads(raw)
    except urllib.error.URLError as e:
        raise ConnectionError(f"Cannot reach {url}: {e}") from e
    except json.JSONDecodeError as e:
        raise ValueError(f"Invalid JSON from {url}: {e}") from e


# ── 1. Reachability ───────────────────────────────────────────────────────────

@pytest.mark.integration
def test_backpack_http_reachable(backpack_ip: str) -> None:
    """Backpack HTTP server must respond within 5 seconds.

    If this fails: check WiFi connection to backpack AP, confirm backpack_ip
    (default 10.0.0.1, override with --backpack-ip).
    """
    import socket
    try:
        sock = socket.create_connection((backpack_ip, 80), timeout=_HTTP_TIMEOUT)
        sock.close()
    except OSError as e:
        pytest.fail(
            f"Cannot connect to backpack at {backpack_ip}:80 — {e}\n"
            f"Check: WiFi connected to backpack AP, correct IP (--backpack-ip)."
        )


# ── 2. /config endpoint ───────────────────────────────────────────────────────

@pytest.mark.integration
def test_backpack_config_returns_json(backpack_ip: str) -> None:
    """GET /config must return valid JSON."""
    try:
        data = _get_json(backpack_ip, "/config")
    except ConnectionError as e:
        pytest.fail(str(e))
    except ValueError as e:
        pytest.fail(str(e))
    assert isinstance(data, dict), f"/config did not return a JSON object: {data!r}"


# ── 3. /mavlink endpoint ──────────────────────────────────────────────────────

@pytest.mark.integration
def test_backpack_mavlink_endpoint_returns_json(backpack_ip: str) -> None:
    """GET /mavlink must return valid JSON."""
    try:
        data = _get_json(backpack_ip, "/mavlink")
    except ConnectionError as e:
        pytest.fail(str(e))
    except ValueError as e:
        pytest.fail(str(e))
    assert isinstance(data, dict), f"/mavlink did not return a JSON object: {data!r}"


def _flatten_keys(data: dict) -> set:
    """Return top-level keys plus keys of any nested dict values.

    Current backpack firmware nests port config under "ports" and drop
    counters under "counters", e.g.:
      {"ports": {"listen": 14555, "send": 14550},
       "counters": {"drops_down": 4400, "overflows_down": 0, ...}}
    """
    keys = set(data.keys())
    for v in data.values():
        if isinstance(v, dict):
            keys |= set(v.keys())
    return keys


@pytest.mark.integration
def test_backpack_mavlink_has_expected_keys(backpack_ip: str) -> None:
    """GET /mavlink JSON must contain expected keys.

    Keys observed in backpack firmware (ELRS WiFi backpack), either at the
    top level or nested under "ports" / "counters":
      send, listen (or equivalent port keys), drops_down, overflows_down
    """
    try:
        data = _get_json(backpack_ip, "/mavlink")
    except (ConnectionError, ValueError) as e:
        pytest.fail(str(e))

    keys = _flatten_keys(data)

    # The backpack exposes at least one of these key groups
    port_keys   = {"send", "listen", "port", "udp_port"}
    counter_keys = {"drops_down", "drop", "overflows_down", "overflow"}

    has_port    = bool(keys & port_keys)
    has_counter = bool(keys & counter_keys)

    assert has_port or has_counter, (
        f"Unexpected /mavlink response — missing port and counter keys.\n"
        f"Got: {list(data.keys())}"
    )


# ── 4. Port config sanity ─────────────────────────────────────────────────────

@pytest.mark.integration
def test_backpack_mavlink_ports_valid(backpack_ip: str) -> None:
    """MAVLink UDP ports reported by backpack must be in valid range (1024-65535)."""
    try:
        data = _get_json(backpack_ip, "/mavlink")
    except (ConnectionError, ValueError) as e:
        pytest.fail(str(e))

    ports = data.get("ports", data)
    for key in ("send", "listen"):
        if key in ports:
            port_val = ports[key]
            try:
                port_int = int(port_val)
            except (TypeError, ValueError):
                continue  # skip non-integer entries
            assert 1024 <= port_int <= 65535, (
                f"Backpack MAVLink '{key}' port = {port_int} is out of range [1024, 65535]"
            )


# ── 5. Drop counter accessible ────────────────────────────────────────────────

@pytest.mark.integration
def test_backpack_drops_down_counter_present(backpack_ip: str) -> None:
    """drops_down counter must be accessible in /mavlink JSON.

    Used by DIAGNOSTIC_DROP_ANALYSIS.md to track backpack-side drop bursts.
    A missing counter means the backpack firmware is older than expected.
    """
    try:
        data = _get_json(backpack_ip, "/mavlink")
    except (ConnectionError, ValueError) as e:
        pytest.fail(str(e))

    # Accept any key containing 'drop', at top level or nested
    drop_keys = [k for k in _flatten_keys(data) if "drop" in k.lower()]
    assert drop_keys, (
        f"/mavlink response has no drop counter keys.\n"
        f"Got: {list(data.keys())}\n"
        "Update backpack firmware or check ELRS Backpack version."
    )

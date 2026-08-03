#!/usr/bin/env python3
"""drone_cloudbuild.py — build firmware on the Betaflight cloud build server.

Betaflight since 4.4 ships per-feature builds: a target's firmware only
contains the drivers the build was asked for, so adding a sensor (a compass,
say) means rebuilding, not just reconfiguring.  Configurator does this in its
Firmware Flasher; this does the same over the same public API so a rebuild fits
in the console workflow.

Target, release and build options all default to what the attached FC reports,
so the rebuild keeps the features it already had:

  drone build --add USE_MAG            # current build + magnetometer support
  drone build --release 2026.6.1       # same options, newer firmware

Nothing is flashed here — the image lands in bin/ for `drone flash`.
"""
import argparse
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

from lib.cli import FCCli, FCCliError
from lib.firmware import FirmwareError, default_bin_dir, hex_to_bin, check_image
from lib.serial_utils import BAUD

TOOLS_DIR = Path(__file__).resolve().parent

SERVER = os.environ.get("DRONE_BUILD_SERVER", "https://build.betaflight.com")
# The server rejects anything that does not look like Configurator (HTTP 403),
# so identify as one.  Override if the server tightens this further.
CLIENT_VERSION = os.environ.get("DRONE_BUILD_CLIENT", "10.10.0")

POLL_SECONDS = 5
POLL_LIMIT = 60

# A build option is only visible on a running FC through a setting it brings
# with it.  Used to reconstruct an existing build's options: the build key's
# own option list is not retrievable once the server has expired the build.
# Options missing from this map fall back to the server's defaults.
OPTION_PROBES = {
    "USE_MAG": "mag_hardware",
    "USE_GPS": "gps_provider",
    "USE_ACRO_TRAINER": "acro_trainer_angle_limit",
    "USE_VTX": "vtx_band",
    "USE_LED_STRIP": "ledstrip_profile",
    "USE_PINIO": "pinio_box",
    "USE_CAMERA_CONTROL": "camera_control_mode",
    "USE_SERVOS": "servo_lowpass_hz",
    "USE_DASHBOARD": "dashboard_i2c_bus",
    "USE_RACE_PRO": "race_pro_mode",
    "USE_CHIRP": "chirp_lag_freq_hz",
    "USE_TELEMETRY_SMARTPORT": "smartport_uart_unidir",
    "USE_TELEMETRY_FRSKY_HUB": "frsky_default_lat",
    "USE_TELEMETRY_LTM": "ltm_rate",
    "USE_TELEMETRY_MAVLINK": "mavlink_mah_as_heading_divisor",
    "USE_SERIALRX_CRSF": "crsf_use_negotiated_baud",
    "USE_SERIALRX_SBUS": "sbus_baud_fast",
    "USE_SERIALRX_SPEKTRUM": "spektrum_sat_bind",
    "USE_SERIALRX_GHST": "ghst_ul_lq_as_rssi",
    "USE_DSHOT": "dshot_burst",
}

# Marks a request as a per-feature build rather than the generic core build.
CLOUD_BUILD = "CLOUD_BUILD"


class BuildError(RuntimeError):
    pass


# ── pure helpers (offline-testable) ────────────────────────────────────────

def release_line(version: str) -> str:
    """Leading 'major.minor' of a release, e.g. '4.5.2' -> '4.5'.

    Betaflight uses both '4.5.2' and date-based '2026.6.1'; both split the
    same way, and staying inside a line is what keeps a config diff replayable.
    """
    match = re.match(r"(\d+\.\d+)", version or "")
    return match.group(1) if match else ""


def select_release(releases: list[dict], current: str = "",
                   allow_prerelease: bool = False) -> str:
    """Pick the release to build from a target's release list.

    Prefers the newest usable release in the same line as `current` (so a
    saved config still replays); otherwise the newest usable stable overall.
    Withdrawn releases are skipped — the server refuses to build them.
    """
    usable = [r for r in releases
              if not r.get("withdrawn") and r.get("cloudBuild")
              and (allow_prerelease or r.get("type") == "Stable")]
    if not usable:
        raise BuildError("no buildable releases for this target")

    line = release_line(current)
    same_line = [r for r in usable if release_line(r["release"]) == line]
    return (same_line or usable)[0]["release"]


def merge_options(detected: list[str], add: list[str],
                  remove: list[str]) -> list[str]:
    """Combine probed options with explicit --add/--remove, sorted, unique."""
    options = {CLOUD_BUILD, *detected, *add} - set(remove)
    return sorted(options)


def defaults_from_catalog(catalog: dict) -> list[str]:
    """Options the server marks as default — the Configurator ticks."""
    return sorted(option["value"]
                  for group in catalog.values() for option in group
                  if option.get("default") and option.get("value"))


# ── build server client ────────────────────────────────────────────────────

class BuildServer:
    """Minimal client for the endpoints Configurator's BuildApi uses."""

    def __init__(self, base: str = SERVER, client: str = CLIENT_VERSION):
        self.base = base.rstrip("/")
        self.headers = {
            "Content-Type": "application/json",
            "Accept": "application/json",
            "X-CFG-VER": client,
            "User-Agent": f"betaflight-configurator/{client}",
        }

    def _request(self, path: str, payload: dict | None = None,
                 raw: bool = False, timeout: float = 60):
        url = path if path.startswith("http") else f"{self.base}{path}"
        data = json.dumps(payload).encode() if payload is not None else None
        request = urllib.request.Request(
            url, data=data, headers=self.headers,
            method="POST" if data else "GET")
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                body = response.read()
        except urllib.error.HTTPError as e:
            detail = e.read().decode(errors="replace").strip()
            raise BuildError(f"{url} → HTTP {e.code} {detail}") from e
        except urllib.error.URLError as e:
            raise BuildError(f"{url} unreachable: {e.reason}") from e
        return body if raw else json.loads(body.decode())

    def target(self, name: str) -> dict:
        return self._request(f"/api/targets/{name}")

    def options(self, release: str) -> dict:
        return self._request(f"/api/options/{release}")

    def submit(self, target: str, release: str, options: list[str]) -> dict:
        return self._request("/api/builds", {"target": target,
                                             "release": release,
                                             "options": options})

    def status(self, key: str) -> dict:
        return self._request(f"/api/builds/{key}/status")

    def download(self, url: str) -> bytes:
        return self._request(url, raw=True, timeout=120)

    def wait(self, key: str, poll: int = POLL_SECONDS,
             limit: int = POLL_LIMIT) -> dict:
        """Poll a build until it leaves the queue.  Raises unless it succeeds."""
        status = {}
        for _ in range(limit):
            status = self.status(key)
            state = status.get("status")
            if state != "queued":
                break
            time.sleep(poll)
        if status.get("status") != "success":
            raise BuildError(f"build {key} ended as {status.get('status')}: "
                             f"{status}")
        return status


# ── FC interrogation ───────────────────────────────────────────────────────

def detect_options(cli: FCCli, probes: dict = OPTION_PROBES) -> list[str]:
    """Return the build options the attached FC was compiled with."""
    return [option for option, setting in sorted(probes.items())
            if cli.has(setting)]


def describe_board(cli: FCCli) -> dict:
    board = cli.board()
    if not board["board_name"]:
        raise BuildError(
            "FC did not report a board_name — pass --target explicitly")
    return board


# ── main ───────────────────────────────────────────────────────────────────

def write_artifacts(out_dir: Path, name: str, blob: bytes,
                    meta: dict) -> tuple[Path, Path]:
    """Write the .hex, its converted .bin and the build metadata."""
    out_dir.mkdir(parents=True, exist_ok=True)
    hex_path = out_dir / name
    hex_path.write_bytes(blob)

    binary = hex_to_bin(blob.decode(errors="replace"))
    problems = check_image(binary)
    if problems:
        raise FirmwareError("converted image looks wrong: "
                            + "; ".join(problems))
    bin_path = hex_path.with_suffix(".bin")
    bin_path.write_bytes(binary)

    meta_path = out_dir / f"{hex_path.stem}.buildinfo.json"
    meta_path.write_text(json.dumps(meta, indent=2) + "\n")
    return hex_path, bin_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", nargs="?", default="",
                        help="FC serial port; omit to build from server "
                             "defaults instead of the FC's current options")
    parser.add_argument("baud", nargs="?", type=int, default=BAUD)
    parser.add_argument("--target", default="",
                        help="board name (default: what the FC reports)")
    parser.add_argument("--release", default="",
                        help="firmware release, or 'latest' for the newest "
                             "stable (default: newest in the current line)")
    parser.add_argument("--add", action="append", default=[], metavar="OPTION",
                        help="build option to add, e.g. USE_MAG (repeatable)")
    parser.add_argument("--remove", action="append", default=[],
                        metavar="OPTION", help="build option to drop")
    parser.add_argument("--prerelease", action="store_true",
                        help="consider release candidates and unstable builds")
    parser.add_argument("--out", type=Path, default=None,
                        help="output directory (default: bin/)")
    parser.add_argument("--dry-run", action="store_true",
                        help="print the build request without submitting it")
    args = parser.parse_args(argv)

    server = BuildServer()
    target, current, detected = args.target, "", []

    if args.port:
        try:
            with FCCli(args.port, args.baud) as cli:
                board = describe_board(cli)
                target = target or board["board_name"]
                current = board["firmware"]
                print(f"→ FC: {board['variant']} {current} on {target}")
                print("→ probing compiled-in build options ...")
                detected = detect_options(cli)
                print(f"  found {len(detected)}: {' '.join(detected)}")
        except FCCliError as e:
            print(f"ERROR: {e}", file=sys.stderr)
            return 1
    if not target:
        print("ERROR: no --target given and no FC to ask", file=sys.stderr)
        return 1

    try:
        if args.release and args.release != "latest":
            release = args.release
        else:
            releases = server.target(target).get("releases", [])
            release = select_release(
                releases,
                current="" if args.release == "latest" else current,
                allow_prerelease=args.prerelease)
        print(f"→ release: {release}"
              + (f" (FC runs {current})" if current else ""))

        if not detected:
            print("→ no FC options probed — using server defaults")
            detected = defaults_from_catalog(server.options(release))
        options = merge_options(detected, args.add, args.remove)
        print(f"→ options ({len(options)}): {' '.join(options)}")

        if args.dry_run:
            print(json.dumps({"target": target, "release": release,
                              "options": options}, indent=2))
            return 0

        print("→ submitting build ...")
        response = server.submit(target, release, options)
        key = response.get("key")
        if not key:
            raise BuildError(f"no build key in response: {response}")
        print(f"  key {key}, waiting for the queue ...")
        status = server.wait(key)

        blob = server.download(response["url"])
        name = response.get("file") or f"{target}_{release}_{key[:8]}.hex"
        hex_path, bin_path = write_artifacts(
            args.out or default_bin_dir(TOOLS_DIR), name, blob,
            {"buildKey": key, "target": target, "release": release,
             "options": options, "response": response, "status": status})
    except (BuildError, FirmwareError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1

    print(f"\nwrote {hex_path.name} and {bin_path.name} "
          f"({len(bin_path.read_bytes()) / 1024:.0f} KiB) in {hex_path.parent}")
    print(f"flash with: drone flash {bin_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

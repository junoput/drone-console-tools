"""test_drone_cli.py — the `drone` commands themselves, end to end.

Offline tests run the wrapper as a user would and check the contract that
matters most for a flashing tool: it refuses bad input instead of writing it
to the FC.

Hardware tests (`--hardware`) exercise the read-only commands against a
connected FC. They shell out to `drone`, so they need the serial port free —
run this file on its own rather than alongside the tests that hold a session
connection:

    pytest tests/commands --hardware

Config-writing tests are gated behind `--hardware-write` on top of that: they
take a backup first and put it back, but a half-finished run still rewrites a
tune, so they never run by accident.

    pytest tests/commands --hardware-write
"""
import os
import subprocess
import sys

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from drone_backup import check_backup, replayable_lines
from drone_cloudbuild import OPTION_PROBES, BuildServer, detect_options, select_release
from lib.cli import FCCli
from lib.serial_utils import wait_for_fc_port

DRONE = os.path.join(_TOOLS_DIR, "drone")

MINIMAL_DIFF = """# version
batch start
defaults nosave
board_name BLADE_F7
set craft_name = Test
save
"""


def drone(*args, timeout: int = 180) -> subprocess.CompletedProcess:
    """Run the `drone` wrapper and capture everything."""
    return subprocess.run([DRONE, *args], capture_output=True, text=True,
                          timeout=timeout, cwd=_TOOLS_DIR)


@pytest.fixture
def live_cli(fc_port):
    """A CLI session, opened after any reboot from a previous test settles.

    Every `drone` command that used the CLI leaves the FC rebooting, so the
    port node is briefly gone when the next test starts.
    """
    port = wait_for_fc_port(20.0) or fc_port
    with FCCli(port) as cli:
        yield cli


def dfu_device_present() -> bool:
    try:
        out = subprocess.run(["dfu-util", "--list"], capture_output=True,
                             text=True, timeout=30).stdout
    except (OSError, subprocess.SubprocessError):
        return False
    return "Found DFU" in out


# ── offline: the wrapper's contract ────────────────────────────────────────

def test_help_lists_the_flashing_workflow():
    result = drone("help")
    assert result.returncode == 0
    for command in ("backup", "restore-config", "build", "dfu-status", "flash"):
        assert command in result.stdout


def test_unknown_command_fails_loudly():
    result = drone("definitely-not-a-command")
    assert result.returncode != 0
    assert "Unknown command" in result.stderr


def test_restore_config_dry_run_needs_no_fc(tmp_path):
    backup = tmp_path / "backup.txt"
    backup.write_text(MINIMAL_DIFF)
    result = drone("restore-config", str(backup), "--dry-run")
    assert result.returncode == 0
    assert result.stdout.splitlines() == replayable_lines(MINIMAL_DIFF)


def test_restore_config_rejects_a_missing_file(tmp_path):
    result = drone("restore-config", str(tmp_path / "nope.txt"), "--dry-run")
    assert result.returncode != 0
    assert "Backup not found" in result.stderr


def test_restore_config_without_arguments_explains_itself():
    result = drone("restore-config")
    assert result.returncode != 0
    assert "Usage: drone restore-config" in result.stderr


def test_flash_rejects_a_missing_image(tmp_path):
    result = drone("flash", str(tmp_path / "nope.bin"))
    assert result.returncode != 0
    assert "not found" in result.stderr


def test_flash_rejects_an_unbootable_image(tmp_path):
    if dfu_device_present():
        pytest.skip("a DFU device is attached — refusing to run flash tests")
    image = tmp_path / "garbage.bin"
    image.write_bytes(b"\x00" * 4096)
    result = drone("flash", str(image))
    assert result.returncode != 0
    assert "bootable" in result.stderr
    # The refusal must come from the image check, not from dfu-util.
    assert "dfu-util" not in result.stdout


def test_flash_rejects_an_unsupported_suffix(tmp_path):
    if dfu_device_present():
        pytest.skip("a DFU device is attached — refusing to run flash tests")
    image = tmp_path / "firmware.elf"
    image.write_bytes(b"\x00" * 4096)
    result = drone("flash", str(image))
    assert result.returncode != 0
    assert "unsupported firmware type" in result.stderr


def test_dfu_status_reports_absence_without_rebooting_anything():
    if dfu_device_present():
        pytest.skip("a DFU device is attached")
    result = drone("dfu-status")
    assert result.returncode == 1
    assert "No DFU device" in result.stdout


def test_option_probes_are_real_setting_names():
    # Each probe must be a setting, not a build option name — a typo here
    # silently drops a feature from a rebuild.
    for option, setting in OPTION_PROBES.items():
        assert option.startswith("USE_")
        assert setting == setting.lower()
        assert not setting.startswith("use_")


def test_detect_options_uses_the_probe_table():
    class FakeCli:
        """Reports only the settings a GPS+CRSF build would carry."""

        def __init__(self, known):
            self.known = known
            self.asked = []

        def has(self, param):
            self.asked.append(param)
            return param in self.known

    cli = FakeCli({"gps_provider", "crsf_use_negotiated_baud", "dshot_burst"})
    assert detect_options(cli) == ["USE_DSHOT", "USE_GPS", "USE_SERIALRX_CRSF"]
    assert set(cli.asked) == set(OPTION_PROBES.values())


# ── network: the cloud build server ────────────────────────────────────────

@pytest.mark.network
def test_build_server_lists_releases_for_a_real_target():
    releases = BuildServer().target("BLADE_F7").get("releases", [])
    assert releases, "server returned no releases"
    assert all("release" in r for r in releases)
    chosen = select_release(releases, current="4.5.2")
    assert chosen.startswith("4.5."), f"expected a 4.5.x release, got {chosen}"
    assert not next(r for r in releases if r["release"] == chosen)["withdrawn"]


@pytest.mark.network
def test_build_dry_run_reports_the_request_without_submitting():
    result = drone("build", "--target", "BLADE_F7", "--release", "4.5.5",
                   "--add", "USE_MAG", "--dry-run")
    assert result.returncode == 0, result.stderr
    assert '"target": "BLADE_F7"' in result.stdout
    assert '"release": "4.5.5"' in result.stdout
    assert "USE_MAG" in result.stdout
    assert "submitting build" not in result.stdout


# ── hardware: read-only against a connected FC ─────────────────────────────

@pytest.mark.hardware
def test_info_reports_a_firmware_family(fc_port):
    result = drone("info")
    assert result.returncode == 0, result.stderr
    assert "betaflight" in result.stdout.lower() or "inav" in result.stdout.lower()


@pytest.mark.hardware
def test_backup_writes_a_complete_capture(fc_port, tmp_path):
    result = drone("backup", "--out", str(tmp_path))
    assert result.returncode == 0, result.stdout + result.stderr

    files = sorted(p.name for p in tmp_path.iterdir())
    assert len(files) == 3, files
    diff = next(p for p in tmp_path.iterdir() if p.name.endswith("_diff.txt"))
    dump = next(p for p in tmp_path.iterdir() if p.name.endswith("_dump.txt"))
    info = next(p for p in tmp_path.iterdir() if p.name.endswith("_info.txt"))

    # The truncation bug this suite exists for: a dump that stops at the first
    # '# ' comment line looks like a successful backup.
    assert check_backup(diff.read_text(), dump.read_text()) == []
    assert len(dump.read_text().splitlines()) > 200
    assert replayable_lines(diff.read_text())[-1] == "save"
    assert "board_name" in diff.read_text()
    assert "MCU" in info.read_text()
    assert "restore with: drone restore-config" in result.stdout


@pytest.mark.hardware
def test_backup_filename_matches_the_attached_board(live_cli, tmp_path):
    board = live_cli.board()
    assert drone("backup", "--out", str(tmp_path)).returncode == 0
    name = next(p.name for p in tmp_path.iterdir())
    assert board["board_name"] in name
    assert name.startswith("BTFL_" if board["variant"] == "betaflight" else "INAV_")


@pytest.mark.hardware
def test_detected_options_match_the_running_firmware(live_cli):
    options = detect_options(live_cli)
    # Probing must agree with a direct question about the same setting.
    assert ("USE_GPS" in options) == live_cli.has("gps_provider")
    assert ("USE_MAG" in options) == live_cli.has("mag_hardware")
    assert all(o.startswith("USE_") for o in options)


@pytest.mark.hardware
def test_dfu_status_sees_a_normal_fc_as_not_in_dfu(fc_port):
    result = drone("dfu-status")
    assert result.returncode == 1
    assert "No DFU device" in result.stdout


# ── hardware_write: writes config, then puts it back ───────────────────────

@pytest.mark.hardware
@pytest.mark.hardware_write
def test_restore_config_round_trip_leaves_the_config_unchanged(fc_port, tmp_path):
    """Back up, replay that same backup, and confirm nothing moved."""
    assert drone("backup", "--out", str(tmp_path)).returncode == 0
    backup = next(p for p in tmp_path.iterdir() if p.name.endswith("_diff.txt"))
    before = backup.read_text()

    result = drone("restore-config", str(backup), timeout=300)
    assert result.returncode == 0, result.stdout + result.stderr
    assert "0 rejected" in result.stdout

    # 'save' reboots the FC; give USB time to come back before reading again.
    after_dir = tmp_path / "after"
    for _ in range(10):
        if drone("backup", "--out", str(after_dir)).returncode == 0:
            break
    after = next(p for p in after_dir.iterdir()
                 if p.name.endswith("_diff.txt")).read_text()

    assert replayable_lines(after) == replayable_lines(before)

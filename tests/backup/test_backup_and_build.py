"""test_backup_and_build.py — backup file handling and cloud-build option logic.

All offline: the pure parts of drone_backup.py and drone_cloudbuild.py, which
is where the decisions live (what to name a backup, whether a capture is
complete, which release to build, which options to send).
"""
import os
import sys

import pytest

_TOOLS_DIR = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

from drone_backup import (backup_basename, check_backup, parse_craft_name,
                          replayable_lines)
from drone_cloudbuild import (BuildError, defaults_from_catalog, merge_options,
                              release_line, select_release)

DIFF = """# version
# Betaflight / STM32F7X2 (S7X2) 4.5.2
batch start
defaults nosave
board_name BLADE_F7
manufacturer_id RUSH
feature GPS
serial 4 2 115200 115200 0 115200
aux 0 0 0 1500 2100 0 0
set craft_name = Speedy Bee
set gps_provider = UBLOX
save
"""

DUMP = DIFF + "\n".join(f"set param_{i} = {i}" for i in range(50))

BOARD = {"variant": "betaflight", "board_name": "BLADE_F7",
         "manufacturer_id": "RUSH", "firmware": "4.5.2", "mcu": "STM32F7X2"}


# ── backup ────────────────────────────────────────────────────────────────

def test_replayable_lines_drops_comments_and_blanks():
    assert replayable_lines(DIFF)[0] == "batch start"
    assert not any(ln.startswith("#") for ln in replayable_lines(DIFF))
    assert replayable_lines(DIFF)[-1] == "save"


def test_parse_craft_name_from_diff():
    assert parse_craft_name(DIFF) == "Speedy Bee"


def test_parse_craft_name_falls_back():
    assert parse_craft_name("feature GPS\n", fallback="craft") == "craft"


def test_backup_basename_is_configurator_shaped():
    assert backup_basename(BOARD, "Speedy Bee", "20260803_120000") \
        == "BTFL_cli_Speedy_Bee_20260803_120000_BLADE_F7"


def test_backup_basename_marks_inav_and_survives_gaps():
    board = dict(BOARD, variant="inav", board_name="")
    assert backup_basename(board, "", "20260803_120000") \
        == "INAV_cli_20260803_120000"


def test_check_backup_accepts_a_complete_capture():
    assert check_backup(DIFF, DUMP) == []


def test_check_backup_catches_truncated_dump():
    problems = check_backup(DIFF, "# version\n# board: BLADE_F7\n")
    assert any("dump" in p for p in problems)


def test_check_backup_catches_diff_cut_before_save():
    truncated = DIFF.replace("save\n", "")
    problems = check_backup(truncated, DUMP)
    assert any("save" in p for p in problems)


def test_check_backup_catches_empty_capture():
    problems = check_backup("# version\n", "# version\n")
    assert len(problems) >= 2


# ── cloud build ───────────────────────────────────────────────────────────

RELEASES = [
    {"release": "2026.12.0-alpha", "type": "Unstable", "withdrawn": False, "cloudBuild": True},
    {"release": "2026.6.1", "type": "Stable", "withdrawn": False, "cloudBuild": True},
    {"release": "4.5.5", "type": "Stable", "withdrawn": False, "cloudBuild": True},
    {"release": "4.5.3", "type": "Stable", "withdrawn": False, "cloudBuild": True},
    {"release": "4.5.2", "type": "Stable", "withdrawn": True, "cloudBuild": True},
    {"release": "4.3.2", "type": "Stable", "withdrawn": False, "cloudBuild": False},
]


@pytest.mark.parametrize("version,expected", [
    ("4.5.2", "4.5"), ("2026.6.1", "2026.6"), ("9.0.0", "9.0"), ("", ""),
])
def test_release_line(version, expected):
    assert release_line(version) == expected


def test_select_release_stays_in_the_current_line():
    assert select_release(RELEASES, current="4.5.2") == "4.5.5"


def test_select_release_skips_withdrawn_even_when_it_matches():
    # 4.5.2 is what the FC runs, but the server refuses to build it.
    assert select_release(RELEASES, current="4.5.2") != "4.5.2"


def test_select_release_without_a_current_line_takes_newest_stable():
    assert select_release(RELEASES, current="") == "2026.6.1"


def test_select_release_ignores_prereleases_unless_asked():
    assert select_release(RELEASES, "", allow_prerelease=True) \
        == "2026.12.0-alpha"


def test_select_release_falls_back_when_line_is_gone():
    assert select_release(RELEASES, current="3.5.0") == "2026.6.1"


def test_select_release_raises_when_nothing_is_buildable():
    with pytest.raises(BuildError, match="no buildable releases"):
        select_release([{"release": "4.3.2", "type": "Stable",
                         "withdrawn": False, "cloudBuild": False}])


def test_merge_options_adds_cloud_build_marker_and_sorts():
    assert merge_options(["USE_GPS", "USE_VTX"], ["USE_MAG"], []) \
        == ["CLOUD_BUILD", "USE_GPS", "USE_MAG", "USE_VTX"]


def test_merge_options_deduplicates_and_removes():
    assert merge_options(["USE_GPS", "USE_GPS", "USE_VTX"], ["USE_GPS"],
                         ["USE_VTX"]) == ["CLOUD_BUILD", "USE_GPS"]


def test_defaults_from_catalog_takes_only_ticked_options():
    catalog = {
        "radioProtocols": [{"name": "CRSF", "value": "USE_SERIALRX_CRSF", "default": True},
                           {"name": "SBUS", "value": "USE_SERIALRX_SBUS", "default": False}],
        "telemetryProtocols": [{"name": "[None]", "value": ""}],
        "generalOptions": [{"name": "GPS", "value": "USE_GPS", "default": True},
                           {"name": "Magnetometers", "value": "USE_MAG", "default": False}],
    }
    assert defaults_from_catalog(catalog) == ["USE_GPS", "USE_SERIALRX_CRSF"]

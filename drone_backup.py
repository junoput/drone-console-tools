#!/usr/bin/env python3
"""drone_backup.py — save the FC configuration, and put it back after a flash.

save     `diff all` (restore source) + `dump all` (reference) + version/status,
         named the way Betaflight Configurator names its backups so the files
         drop straight into an existing collection.
restore  replay a saved diff/dump line by line, reporting every line the FC
         rejects (a parameter renamed between firmware versions shows up here).

Invoked through the `drone` wrapper:  drone backup [--out DIR]
                                      drone restore-config <file> [--dry-run]
"""
import argparse
import sys
import time
from pathlib import Path

from lib.cli import FCCli, FCCliError
from lib.serial_utils import BAUD

TOOLS_DIR = Path(__file__).resolve().parent

# Lines a dump replays as-is; comments carry no state.
_COMMENT = "#"
# Ends a replay: the FC reboots and stops answering.
_SAVE = "save"
# Marks a rejected line in a CLI response.
_REJECTIONS = ("INVALID NAME", "ERROR")


def default_backup_dir() -> Path:
    """Where backups go: $DRONE_BACKUP_DIR, else <repo>/backups."""
    import os
    return Path(os.environ.get("DRONE_BACKUP_DIR", TOOLS_DIR / "backups"))


def backup_basename(board: dict, craft: str, stamp: str) -> str:
    """Configurator-style stem: <VARIANT>_cli_<craft>_<stamp>_<board>."""
    prefix = {"betaflight": "BTFL", "inav": "INAV"}.get(board["variant"], "FC")
    craft = "".join(c if c.isalnum() else "_" for c in craft).strip("_")
    parts = [p for p in (craft, stamp, board["board_name"]) if p]
    return f"{prefix}_cli_" + "_".join(parts)


def parse_craft_name(diff: str, fallback: str = "craft") -> str:
    """Craft name out of a diff (`set craft_name = X`), else `fallback`."""
    for line in diff.splitlines():
        line = line.strip()
        if line.startswith("set craft_name"):
            _, _, value = line.partition("=")
            if value.strip():
                return value.strip()
    return fallback


def replayable_lines(text: str) -> list[str]:
    """Commands from a diff/dump: no comments, no blanks."""
    return [ln.strip() for ln in text.splitlines()
            if ln.strip() and not ln.strip().startswith(_COMMENT)]


def check_backup(diff: str, dump: str) -> list[str]:
    """Return problems with a captured backup; empty means it looks complete.

    Guards against the truncation that a naive prompt-detecting reader used to
    produce, where a dump came back as its first few comment lines.
    """
    problems = []
    commands = replayable_lines(diff)
    if len(commands) < 10:
        problems.append(f"diff has only {len(commands)} commands")
    if not any(ln.startswith("board_name") for ln in commands):
        problems.append("diff has no board_name line")
    if commands and commands[-1] != _SAVE:
        problems.append(f"diff does not end in '{_SAVE}' — truncated?")
    if len(replayable_lines(dump)) <= len(commands):
        problems.append("dump is not longer than diff — truncated?")
    return problems


def cmd_save(cli: FCCli, out_dir: Path, stamp: str) -> int:
    board = cli.board()
    status = cli.send("status", timeout=8)
    print(f"→ {board['variant'] or 'unknown'} {board['firmware']} "
          f"on {board['board_name'] or 'unknown board'}")

    print("→ reading 'diff all' ...")
    diff = cli.dump("diff all")
    print("→ reading 'dump all' ...")
    dump = cli.dump("dump all")

    stem = backup_basename(board, parse_craft_name(diff), stamp)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = {
        out_dir / f"{stem}_diff.txt": diff,
        out_dir / f"{stem}_dump.txt": dump,
        out_dir / f"{stem}_info.txt": f"{cli.version()}\n\n{status}",
    }
    for path, body in written.items():
        path.write_text(body.rstrip() + "\n")
        print(f"  {path.name:<52} {len(body.splitlines()):>5} lines")

    problems = check_backup(diff, dump)
    if problems:
        print("\nINCOMPLETE: " + "; ".join(problems), file=sys.stderr)
        return 2
    restore_target = next(p for p in written if p.name.endswith("_diff.txt"))
    print(f"\nOK — restore with: drone restore-config {restore_target}")
    return 0


def cmd_restore(cli: FCCli, path: Path) -> int:
    commands = replayable_lines(path.read_text())
    if not commands:
        print(f"ERROR: no commands in {path}", file=sys.stderr)
        return 1
    print(f"→ replaying {len(commands)} commands from {path.name}")

    rejected = []
    for index, command in enumerate(commands, 1):
        if command == _SAVE:
            print(f"[{index}/{len(commands)}] save — FC reboots")
            cli.send(_SAVE, timeout=6)
            break
        # 'defaults nosave' wipes and re-reads the whole config; it is slow.
        response = cli.send(command, timeout=8 if "defaults" in command else 4)
        if any(marker in response.upper() for marker in _REJECTIONS):
            rejected.append((command, " ".join(response.split())[:120]))
            print(f"[{index}/{len(commands)}] REJECTED {command}\n"
                  f"      {response.strip()}")

    print(f"\n{len(commands)} commands sent, {len(rejected)} rejected")
    for command, response in rejected:
        print(f"  {command}\n    {response}")
    if rejected:
        print("\nRejected lines are usually parameters renamed between "
              "firmware versions — set the equivalents by hand.")
    return 0 if not rejected else 2


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("port", help="FC serial port")
    parser.add_argument("baud", nargs="?", type=int, default=BAUD)
    sub = parser.add_subparsers(dest="action", required=True)

    save = sub.add_parser("save", help="write a config backup")
    save.add_argument("--out", type=Path, default=None,
                      help="output directory (default: $DRONE_BACKUP_DIR "
                           "or <repo>/backups)")

    restore = sub.add_parser("restore", help="replay a saved backup")
    restore.add_argument("file", type=Path)
    restore.add_argument("--dry-run", action="store_true",
                         help="print the commands instead of sending them")

    args = parser.parse_args(argv)

    if args.action == "restore" and args.dry_run:
        for command in replayable_lines(args.file.read_text()):
            print(command)
        return 0

    try:
        with FCCli(args.port, args.baud) as cli:
            if args.action == "save":
                out_dir = args.out or default_backup_dir()
                return cmd_save(cli, out_dir, time.strftime("%Y%m%d_%H%M%S"))
            return cmd_restore(cli, args.file)
    except FCCliError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())

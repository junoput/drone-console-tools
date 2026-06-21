#!/usr/bin/env python3
"""drone_gps.py — GPS diagnostics for INAV / Betaflight flight controllers.

Two modes:

  Live (FC on USB-C):
      drone_gps.py <port> <baud> [--watch N]
    Polls MSP_RAW_GPS for fix/sats/position, then reads the GPS-relevant
    CLI config (feature GPS, serial port assignment, provider, baud) and
    prints a diagnosis.

  Offline (analyse a saved CLI dump/diff, no hardware):
      drone_gps.py --dump <file>

Called by the 'drone gps' wrapper — use that instead of invoking directly.
"""
import argparse
import os
import re
import sys
import time

_TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

# Betaflight/INAV serial function bitmask: FUNCTION_GPS = 1 << 1.
FUNCTION_GPS = 2

OK, WARN, ERR, INFO = "ok", "warn", "err", "info"
_ICON = {OK: "✓", WARN: "!", ERR: "✗", INFO: "·"}


# ── config parsing (pure, offline-testable) ──────────────────────────────────

def parse_config(text: str) -> dict:
    """Extract GPS-relevant settings from a CLI dump/diff.

    Returns: feature_gps(bool), gps_serials(list of {id,baud}), and the
    raw `set` values for the gps_* params we care about.
    """
    feature_gps = False
    gps_serials = []
    settings = {}

    for raw in text.splitlines():
        line = raw.split("#", 1)[0].strip()  # strip trailing comments
        if not line:
            continue

        # feature GPS / feature -GPS — last occurrence wins
        m = re.match(r"^feature\s+(-?)GPS$", line, re.I)
        if m:
            feature_gps = (m.group(1) != "-")
            continue

        # "Enabled: RX_SERIAL GPS TELEMETRY ..." — runtime `feature` output
        m = re.match(r"^enabled:\s*(.*)$", line, re.I)
        if m:
            feature_gps = "GPS" in m.group(1).split()
            continue

        # serial <id> <funcmask> <msp> <gps> <telem> <bbox>
        m = re.match(r"^serial\s+(\d+)\s+(\d+)\s+\d+\s+(\d+)", line)
        if m:
            ser_id, mask, gps_baud = int(m.group(1)), int(m.group(2)), int(m.group(3))
            if mask & FUNCTION_GPS:
                gps_serials.append({"id": ser_id, "baud": gps_baud})
            continue

        # set <param> = <value>
        m = re.match(r"^set\s+([\w]+)\s*=\s*(.+)$", line, re.I)
        if m:
            settings[m.group(1).lower()] = m.group(2).strip()

    return {
        "feature_gps": feature_gps,
        "gps_serials": gps_serials,
        "settings": settings,
    }


def analyze_config(cfg: dict) -> list[tuple[str, str]]:
    """Turn parsed config into a list of (level, message) findings."""
    out = []
    s = cfg["settings"]

    # 1. feature GPS
    if cfg["feature_gps"]:
        out.append((OK, "feature GPS enabled"))
    else:
        out.append((ERR, "feature GPS is OFF — enable it:  feature GPS  &&  save"))

    # 2. serial port assigned to GPS
    if cfg["gps_serials"]:
        for sp in cfg["gps_serials"]:
            out.append((OK, f"UART id {sp['id']} assigned GPS function "
                            f"(baud {sp['baud']})"))
    else:
        out.append((ERR, "No UART has the GPS function — assign one in the "
                         "Ports tab (sensor input = GPS), then save"))

    # 3. provider / baud / auto-baud
    provider = s.get("gps_provider", "").upper()
    if provider:
        out.append((OK if provider in ("UBLOX", "MSP", "NMEA") else WARN,
                    f"gps_provider = {provider or '?'}"))
    auto_baud = s.get("gps_auto_baud", "").upper()
    gps_baud = cfg["gps_serials"][0]["baud"] if cfg["gps_serials"] else None
    if provider == "UBLOX" and auto_baud == "OFF" and gps_baud is not None:
        out.append((INFO,
            f"gps_auto_baud = OFF — FC talks to the module only at {gps_baud} baud. "
            "If there is no fix, confirm the module's baud matches "
            "(HGLRC M-series default 115200), or set gps_auto_baud = ON to scan."))
    elif auto_baud == "ON":
        out.append((OK, "gps_auto_baud = ON (FC scans common bauds)"))

    sbas = s.get("gps_sbas_mode", "")
    if sbas:
        out.append((INFO, f"gps_sbas_mode = {sbas}"))

    return out


def parse_status_gps(text: str) -> dict | None:
    """Extract the GPS line from CLI `status` output, or None if absent.

    Betaflight prints e.g.:
        GPS: NOT CONNECTED, UART5 57600 (set to 115200), NOT CONFIGURED, ...
        GPS: CONNECTED, UART5 115200, CONFIGURED, version = ...
    'connected' tells module-is-talking apart from module-is-silent — which
    MSP_RAW_GPS satellite count alone cannot.
    """
    for raw in text.splitlines():
        line = raw.strip()
        if line.upper().startswith("GPS:"):
            body = line[4:].strip()
            return {
                "line": line,
                "connected": not body.upper().startswith("NOT CONNECTED"),
            }
    return None


# ── live MSP/CLI path ─────────────────────────────────────────────────────────

def _fmt_findings(findings: list[tuple[str, str]]) -> None:
    for level, msg in findings:
        print(f"  [{_ICON[level]}] {msg}")


def live(port: str, baud: int, watch: int) -> int:
    import serial

    from lib import msp
    from lib.cli import FCCli, FCCliError

    try:
        ser = serial.Serial(port, baud, timeout=0.1, dsrdtr=False, rtscts=False)
    except serial.SerialException as e:
        print(f"ERROR: cannot open {port}: {e}", file=sys.stderr)
        return 1

    variant = msp.detect_variant(ser) or "unknown"
    print(f"=== FC: {variant} @ {port} ===\n")

    # ── live GPS fix via MSP_RAW_GPS ──
    print("GPS fix (MSP_RAW_GPS):")
    polls = max(1, watch)
    got_any = False
    last = None
    for i in range(polls):
        try:
            payload = msp.msp_query(ser, msp.MSP_RAW_GPS, timeout=1.5)
            g = msp.parse_raw_gps(payload)
            got_any = True
            last = g
            fixtxt = {0: "NO FIX", 1: "2D", 2: "3D"}.get(g["fix"], f"fix={g['fix']}")
            print(f"  sats={g['num_sat']:>2}  {fixtxt:<7}  "
                  f"lat={g['lat']:.6f} lon={g['lon']:.6f}  "
                  f"alt={g['alt_m']}m  hdop={g['hdop']}")
        except (TimeoutError, ValueError) as e:
            print(f"  no MSP_RAW_GPS response ({e})")
        if i < polls - 1:
            time.sleep(1.0)

    ser.close()

    # ── config + link state via CLI ──
    print("\nGPS config:")
    status = None
    try:
        with FCCli(port, baud) as cli:
            text = cli.send("feature") + "\n"
            text += cli.send("serial") + "\n"
            for p in ("gps_provider", "gps_auto_baud", "gps_sbas_mode",
                      "gps_auto_config"):
                try:
                    text += f"set {p} = {cli.get(p)}\n"
                except FCCliError:
                    pass
            status = parse_status_gps(cli.send("status"))
        cfg = parse_config(text)
        _fmt_findings(analyze_config(cfg))
        if status:
            lvl = OK if status["connected"] else ERR
            _fmt_findings([(lvl, status["line"])])
    except FCCliError as e:
        print(f"  (CLI unavailable: {e})")

    # ── verdict ──
    print("\nVerdict:")
    if status and not status["connected"]:
        print("  GPS module is NOT communicating with the FC (status: NOT "
              "CONNECTED, no UBLOX version). This is a hardware/wiring fault, "
              "not config:\n"
              "    - swap GPS TX<->RX at the FC pads (most common)\n"
              "    - confirm 5V + GND to the module (PWR LED on)\n"
              "    - confirm the GPS is wired to the UART assigned above\n"
              "    - check solder joints / connector for a broken line")
    elif got_any and last and last["num_sat"] > 0:
        print(f"  GPS is talking — {last['num_sat']} sats, "
              f"{'3D fix' if last['fix'] >= 2 else 'no 3D fix yet'}.")
        if last["fix"] < 2:
            print("  Need >=5-6 sats for a 3D fix. Give it clear sky view and "
                  "30-60s (cold start ~29s).")
    elif status and status["connected"]:
        print("  Module is connected but reports 0 satellites — give it clear "
              "sky view and 30-60s (cold start ~29s); antenna up, away from "
              "VTX/motors.")
    else:
        print("  No GPS data — check feature GPS + UART assignment above, and "
              "that the GPS is wired to the assigned UART.")
    return 0


def offline(path: str) -> int:
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            text = fh.read()
    except OSError as e:
        print(f"ERROR: cannot read {path}: {e}", file=sys.stderr)
        return 1
    print(f"=== GPS config analysis: {path} ===\n")
    cfg = parse_config(text)
    _fmt_findings(analyze_config(cfg))
    return 0


def main() -> None:
    ap = argparse.ArgumentParser(description="GPS diagnostics for INAV/Betaflight")
    ap.add_argument("port", nargs="?", help="FC serial port")
    ap.add_argument("baud", nargs="?", type=int, default=115200)
    ap.add_argument("--dump", metavar="FILE",
                    help="analyse a saved CLI dump/diff instead of live FC")
    ap.add_argument("--watch", type=int, default=5,
                    help="number of 1s GPS polls in live mode (default 5)")
    args = ap.parse_args()

    if args.dump:
        sys.exit(offline(args.dump))
    if not args.port:
        ap.error("need a serial port (or --dump FILE)")
    try:
        import serial  # noqa: F401
    except ImportError:
        print("ERROR: pyserial not installed. Run: pip3 install pyserial",
              file=sys.stderr)
        sys.exit(1)
    sys.exit(live(args.port, args.baud, args.watch))


if __name__ == "__main__":
    main()

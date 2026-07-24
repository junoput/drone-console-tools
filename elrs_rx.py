#!/usr/bin/env python3
"""elrs_rx.py — talk to an ExpressLRS receiver/transmitter over its WiFi web API.

When an ELRS RX/TX is in WiFi mode it serves an HTTP config API (default
http://10.0.0.1). This tool reads and changes that config without the web UI.

  elrs_rx.py status                 decode /config (version, bind, protocol, baud)
  elrs_rx.py get                    raw /config JSON
  elrs_rx.py set-protocol <name>    set the RX serial output protocol + verify
  elrs_rx.py backup-target [file]   download the hardware-layout target (/hardware.json)
  elrs_rx.py upload-target <file>   upload a hardware-layout target (/hardware.json)
  elrs_rx.py options                decode /options.json (uid, wifi, flags)
  elrs_rx.py set-uid <a,b,c,d,e,f>  set the 6-byte bind UID directly
  elrs_rx.py set-bindphrase <text>  set the bind UID from a binding phrase (MD5)

Override the address with DRONE_RX_IP (default 10.0.0.1).

The serial output protocol is the usual culprit for "ELRS link is up but the
flight controller sees no channels": Betaflight expects CRSF, so a receiver
left on MAVLink/SBUS/etc. produces an RXLOSS with a perfectly good RF link.
"""
import argparse
import hashlib
import json
import os
import sys
import time
import urllib.error
import urllib.request

RX_IP = os.environ.get("DRONE_RX_IP", "10.0.0.1")

# ELRS eSerialProtocol (rx_main / common.h). Index == value reported by /config.
PROTOCOLS = {
    0: "CRSF",
    1: "Inverted CRSF",
    2: "SBUS",
    3: "Inverted SBUS",
    4: "SUMD",
    5: "DJI RS Pro",
    6: "HoTT Telemetry",
    7: "MAVLink",
}
NAME_TO_ID = {v.upper().replace(" ", ""): k for k, v in PROTOCOLS.items()}
# friendly aliases
NAME_TO_ID.update({"INVCRSF": 1, "INVSBUS": 3, "MAV": 7, "HOTT": 6})


def _url(path: str) -> str:
    return f"http://{RX_IP}{path}"


def _get(path: str, timeout: float = 5.0) -> bytes:
    with urllib.request.urlopen(_url(path), timeout=timeout) as r:
        return r.read()


def _get_json(path: str = "/config") -> dict:
    return json.loads(_get(path).decode("utf-8", errors="replace"))


def _post_json(path: str, obj, timeout: float = 6.0) -> tuple[int, str]:
    """POST a JSON body — the ELRS web UI saves config this way (not form data)."""
    data = json.dumps(obj).encode()
    req = urllib.request.Request(_url(path), data=data, method="POST")
    req.add_header("Content-Type", "application/json")
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read().decode("utf-8", errors="replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", errors="replace")


def _post_raw(path: str, data: bytes, content_type: str = "application/json",
              timeout: float = 12.0) -> tuple[int, str]:
    """POST a raw body. The ELRS /hardware.json upload handler (putFile) writes
    the request body verbatim to the file — no multipart wrapper."""
    req = urllib.request.Request(_url(path), data=data, method="POST")
    req.add_header("Content-Type", content_type)
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return r.status, r.read().decode("utf-8", errors="replace")
    except urllib.error.HTTPError as e:
        return e.code, e.read().decode("utf-8", errors="replace")


def _unreachable(e: Exception) -> int:
    print(f"ERROR: ELRS RX not reachable at {RX_IP} ({e}).", file=sys.stderr)
    print("  Put the RX in WiFi mode and join its AP (or set DRONE_RX_IP).",
          file=sys.stderr)
    return 1


def cmd_status() -> int:
    try:
        j = _get_json()
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)

    s = j.get("settings", {})
    c = j.get("config", {})
    o = j.get("options", {})
    proto_id = c.get("serial-protocol")
    proto = PROTOCOLS.get(proto_id, f"unknown({proto_id})")

    print(f"=== ELRS {s.get('module-type','?')} @ {RX_IP} ===")
    print(f"  product   : {s.get('product_name','?')}")
    print(f"  target    : {s.get('target','?')}")
    print(f"  version   : {s.get('version','?')}  ({s.get('git-commit','?')})")
    print(f"  radio     : {s.get('radio-type','?')}  domain {s.get('reg_domain_high','?')}")
    print(f"  wifi mode : {s.get('mode','?')}")
    print(f"  bind      : {s.get('uidtype','?')}  uid={c.get('uid')}")
    print(f"  model id  : {c.get('modelid')}  (255 = model match off)")
    print(f"  uart baud : {o.get('rcvr-uart-baud','?')}")
    print(f"  serial protocol : {proto}  (id {proto_id})")

    print("\nVerdict:")
    if proto_id == 0:
        print("  Serial protocol is CRSF — correct for Betaflight. If the FC still")
        print("  shows no channels, check the RX TX->FC RX wire and that the FC")
        print("  UART is set to Serial RX / provider CRSF.")
    else:
        print(f"  Serial protocol is {proto}, NOT CRSF. Betaflight (serialrx CRSF)")
        print("  cannot parse this — RF link is up but the FC sees no channels")
        print("  (RXLOSS). Fix:")
        print("    elrs_rx.py set-protocol CRSF")
    return 0


def cmd_get() -> int:
    try:
        print(json.dumps(_get_json(), indent=2))
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)
    return 0


def cmd_set_protocol(name: str) -> int:
    key = name.upper().replace(" ", "").replace("_", "")
    if key not in NAME_TO_ID:
        print(f"ERROR: unknown protocol '{name}'. Options: "
              + ", ".join(PROTOCOLS.values()), file=sys.stderr)
        return 2
    target = NAME_TO_ID[key]

    try:
        cfg = _get_json()["config"]
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)
    before = cfg.get("serial-protocol")

    print(f"serial-protocol: {PROTOCOLS.get(before, before)} -> "
          f"{PROTOCOLS[target]}")
    # The web UI POSTs the full config object as JSON to /config.
    cfg["serial-protocol"] = target
    code, resp = _post_json("/config", cfg)
    print(f"  POST /config -> HTTP {code} {resp.strip()[:80]}")

    # verify
    try:
        after = _get_json()["config"].get("serial-protocol")
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)
    if after == target:
        print(f"  OK — now {PROTOCOLS[target]}. Reboot the RX to apply:  "
              "elrs_rx.py reboot  (or power-cycle / exit WiFi).")
        return 0
    print(f"  NOT changed (still {PROTOCOLS.get(after, after)}). Set it from "
          "the ELRS web UI 'Serial Protocol' dropdown instead.")
    return 1


def cmd_backup_target(path: str | None) -> int:
    """Download /hardware.json — the ELRS 4 hardware-layout 'target' config."""
    try:
        raw = _get("/hardware.json")
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)

    try:
        obj = json.loads(raw.decode("utf-8", errors="replace"))
    except ValueError:
        obj = None  # save it anyway; server returned something non-JSON

    if path is None:
        path = time.strftime("hardware-%Y%m%d-%H%M%S.json")
    try:
        with open(path, "wb") as f:
            f.write(raw)
    except OSError as e:
        print(f"ERROR: cannot write {path}: {e}", file=sys.stderr)
        return 1

    print(f"Saved target -> {path}  ({len(raw)} bytes)")
    if obj is None:
        print("  WARNING: response is not valid JSON — RX may not expose a "
              "hardware layout, or it is in normal (non-WiFi) mode.")
    else:
        print("  top-level keys: " + ", ".join(list(obj)[:12]))
    return 0


def cmd_upload_target(path: str) -> int:
    """Upload a hardware-layout target to /hardware.json (raw body)."""
    try:
        with open(path, "rb") as f:
            raw = f.read()
    except OSError as e:
        print(f"ERROR: cannot read {path}: {e}", file=sys.stderr)
        return 2
    try:
        json.loads(raw.decode("utf-8", errors="replace"))
    except ValueError as e:
        print(f"ERROR: {path} is not valid JSON ({e}). Refusing to upload a "
              "broken hardware layout.", file=sys.stderr)
        return 2

    print(f"Uploading {path} ({len(raw)} bytes) -> {RX_IP}/hardware.json")
    try:
        code, resp = _post_raw("/hardware.json", raw)
    except (urllib.error.URLError, OSError) as e:
        return _unreachable(e)
    print(f"  POST /hardware.json -> HTTP {code} {resp.strip()[:80]}")
    if code == 200:
        print("  OK — written to flash. Reboot the RX to apply the new layout:")
        print("    elrs_rx.py reboot")
        print("  (Wrong pins/inversion here can stop the RX talking to the FC —")
        print("   keep the backup-target file to roll back.)")
        return 0
    return 1


def uid_from_phrase(phrase: str) -> list[int]:
    """ELRS bind UID from a binding phrase — must match the firmware exactly.
    4-6 comma-separated ints (0-255) are used directly (left-padded to 6);
    otherwise MD5 of the build-flag form, first 6 bytes."""
    parts = [p.strip() for p in phrase.split(",")]
    if 4 <= len(parts) <= 6 and all(
            p.isdigit() and 0 <= int(p) <= 255 for p in parts):
        ints = [int(p) for p in parts]
        return [0] * (6 - len(ints)) + ints
    digest = hashlib.md5(('-DMY_BINDING_PHRASE="' + phrase + '"').encode()).digest()
    return list(digest[0:6])


def _apply_uid(uid: list[int]) -> int:
    """GET /options.json, set uid, POST the whole object back, verify."""
    try:
        opts = _get_json("/options.json")
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)
    before = opts.get("uid")
    opts["uid"] = uid
    code, resp = _post_json("/options.json", opts)
    print(f"  POST /options.json -> HTTP {code} {resp.strip()[:80]}")
    try:
        after = _get_json("/options.json").get("uid")
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)
    print(f"  uid: {before} -> {after}")
    if after == uid:
        print("  OK. Reboot RX to apply:  elrs_rx.py reboot  (or power-cycle).")
        print("  TX must use the same UID / binding phrase, or the link won't bind.")
        return 0
    print("  NOT applied (still differs). Set it from the ELRS web UI instead.")
    return 1


def cmd_options() -> int:
    try:
        o = _get_json("/options.json")
    except (urllib.error.URLError, OSError, ValueError) as e:
        return _unreachable(e)
    print(f"=== ELRS options @ {RX_IP} ===")
    print(f"  uid              : {o.get('uid')}")
    print(f"  wifi-on-interval : {o.get('wifi-on-interval')}")
    print(f"  customised       : {o.get('customised')}")
    rest = {k: v for k, v in o.items()
            if k not in ("uid", "wifi-on-interval", "customised")}
    if rest:
        print(f"  other            : {json.dumps(rest)}")
    return 0


def cmd_set_uid(spec: str) -> int:
    parts = [p.strip() for p in spec.split(",") if p.strip() != ""]
    if len(parts) != 6 or not all(
            p.isdigit() and 0 <= int(p) <= 255 for p in parts):
        print(f"ERROR: need 6 comma-separated bytes 0-255, got '{spec}'.",
              file=sys.stderr)
        return 2
    uid = [int(p) for p in parts]
    print(f"set-uid: {uid}")
    return _apply_uid(uid)


def cmd_set_bindphrase(phrase: str) -> int:
    uid = uid_from_phrase(phrase)
    print(f"bindphrase {phrase!r} -> uid {uid}")
    return _apply_uid(uid)


def cmd_reboot() -> int:
    # The web server registers /reboot as GET ("schedules device reboot"); it may
    # drop the connection before replying, so a timeout/URLError is still success.
    try:
        _get("/reboot", timeout=3.0)
        print("GET /reboot -> rebooting")
    except (urllib.error.URLError, OSError) as e:
        print(f"GET /reboot -> connection dropped ({e}) — RX is rebooting")
    return 0


def main() -> None:
    ap = argparse.ArgumentParser(description="ExpressLRS RX/TX WiFi config tool")
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("status", help="decode /config (default)")
    sub.add_parser("get", help="raw /config JSON")
    sp = sub.add_parser("set-protocol", help="set RX serial output protocol")
    sp.add_argument("name", help="CRSF, SBUS, MAVLink, ...")
    bt = sub.add_parser("backup-target", help="download hardware-layout target")
    bt.add_argument("file", nargs="?", help="output file (default: hardware-<ts>.json)")
    ut = sub.add_parser("upload-target", help="upload hardware-layout target")
    ut.add_argument("file", help="hardware.json to upload")
    sub.add_parser("options", help="decode /options.json (uid, wifi, flags)")
    su = sub.add_parser("set-uid", help="set 6-byte bind UID directly")
    su.add_argument("uid", help="a,b,c,d,e,f (each 0-255)")
    sb = sub.add_parser("set-bindphrase", help="set bind UID from a phrase (MD5)")
    sb.add_argument("phrase", help="binding phrase text")
    sub.add_parser("reboot", help="reboot the RX (apply config / exit WiFi)")
    args = ap.parse_args()

    if args.cmd in (None, "status"):
        sys.exit(cmd_status())
    if args.cmd == "get":
        sys.exit(cmd_get())
    if args.cmd == "set-protocol":
        sys.exit(cmd_set_protocol(args.name))
    if args.cmd == "backup-target":
        sys.exit(cmd_backup_target(args.file))
    if args.cmd == "upload-target":
        sys.exit(cmd_upload_target(args.file))
    if args.cmd == "options":
        sys.exit(cmd_options())
    if args.cmd == "set-uid":
        sys.exit(cmd_set_uid(args.uid))
    if args.cmd == "set-bindphrase":
        sys.exit(cmd_set_bindphrase(args.phrase))
    if args.cmd == "reboot":
        sys.exit(cmd_reboot())


if __name__ == "__main__":
    main()

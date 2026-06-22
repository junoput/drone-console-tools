#!/usr/bin/env python3
"""elrs_rx.py — talk to an ExpressLRS receiver/transmitter over its WiFi web API.

When an ELRS RX/TX is in WiFi mode it serves an HTTP config API (default
http://10.0.0.1). This tool reads and changes that config without the web UI.

  elrs_rx.py status                 decode /config (version, bind, protocol, baud)
  elrs_rx.py get                    raw /config JSON
  elrs_rx.py set-protocol <name>    set the RX serial output protocol + verify

Override the address with DRONE_RX_IP (default 10.0.0.1).

The serial output protocol is the usual culprit for "ELRS link is up but the
flight controller sees no channels": Betaflight expects CRSF, so a receiver
left on MAVLink/SBUS/etc. produces an RXLOSS with a perfectly good RF link.
"""
import argparse
import json
import os
import sys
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


def cmd_reboot() -> int:
    code, resp = _post_json("/reboot", {})
    print(f"POST /reboot -> HTTP {code} {resp.strip()[:80]}")
    return 0 if code == 200 else 1


def main() -> None:
    ap = argparse.ArgumentParser(description="ExpressLRS RX/TX WiFi config tool")
    sub = ap.add_subparsers(dest="cmd")
    sub.add_parser("status", help="decode /config (default)")
    sub.add_parser("get", help="raw /config JSON")
    sp = sub.add_parser("set-protocol", help="set RX serial output protocol")
    sp.add_argument("name", help="CRSF, SBUS, MAVLink, ...")
    sub.add_parser("reboot", help="reboot the RX (apply config / exit WiFi)")
    args = ap.parse_args()

    if args.cmd in (None, "status"):
        sys.exit(cmd_status())
    if args.cmd == "get":
        sys.exit(cmd_get())
    if args.cmd == "set-protocol":
        sys.exit(cmd_set_protocol(args.name))
    if args.cmd == "reboot":
        sys.exit(cmd_reboot())


if __name__ == "__main__":
    main()

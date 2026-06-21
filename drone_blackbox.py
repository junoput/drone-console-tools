#!/usr/bin/env python3
"""
Download blackbox log from INAV SPI flash via MSP and optionally plot PID traces.

Usage:
    drone_blackbox.py <port> download [output.bbl]
    drone_blackbox.py <port> plot     [logfile.bbl]
    drone_blackbox.py <port> info

Requires: pyserial, (matplotlib + blackbox_decode for plot)
"""
import sys, struct, time, os, subprocess

try:
    import serial
except ImportError:
    print("ERROR: pip3 install pyserial", file=sys.stderr); sys.exit(1)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lib.msp import (
    MSP_DATAFLASH_SUMMARY,
    MSP_DATAFLASH_READ,
    MSP_DATAFLASH_ERASE,
    msp_request,
    msp2_request,
    read_msp_response as msp_read_response,
)

READ_CHUNK   = 4096   # MSP v2 supports large payloads; 4KB per request
PIPELINE     = 8      # requests in-flight simultaneously

# ── MSP mode ensure ───────────────────────────────────────────────────────────
def ensure_msp_mode(ser: serial.Serial) -> None:
    """
    Ensure FC is in MSP mode.
    If in CLI mode: enter CLI properly, then exit (INAV 9 reboots on exit).
    After reboot, verify MSP responds.
    """
    ser.reset_input_buffer()
    # Quick MSP probe — read only what's actually available to avoid blocking
    ser.write(msp_request(1))
    time.sleep(0.6)
    raw = ser.read(ser.in_waiting or 1)
    if b"$M>" in raw or b"$X>" in raw:
        return   # already MSP mode

    # Likely CLI mode — enter properly via '#' then exit
    print("FC in CLI mode — entering CLI and exiting (triggers reboot)…")
    ser.reset_input_buffer()
    ser.write(b"#\r\n")
    time.sleep(0.8)
    wake = ser.read(ser.in_waiting or 1)
    if b"# " not in wake:
        raise RuntimeError(
            "Cannot enter CLI and FC not responding to MSP.\n"
            "Check: is INAV Configurator open? Close it, then retry."
        )
    ser.write(b"exit\r\n")
    port = ser.port
    try:
        time.sleep(1.0)
        ser.read(512)   # may disconnect before we read
    except (serial.SerialException, OSError):
        pass   # USB disconnect = reboot happening, expected
    finally:
        try: ser.close()
        except Exception: pass
    print("FC rebooting — waiting for USB re-enumerate…")

    deadline = time.monotonic() + 12.0
    while time.monotonic() < deadline:
        time.sleep(1.0)
        if os.path.exists(port):
            break
    else:
        raise RuntimeError(f"Port {port} did not reappear after 12s")

    time.sleep(1.5)
    ser.open()
    time.sleep(0.5)
    ser.reset_input_buffer()

    for _ in range(4):
        ser.write(msp_request(1))
        time.sleep(0.8)
        raw = ser.read(ser.in_waiting or 1)
        if b"$M>" in raw or b"$X>" in raw:
            print("MSP mode confirmed.")
            return
    raise RuntimeError("FC not responding to MSP after reboot")

# ── Flash helpers ─────────────────────────────────────────────────────────────
def flash_info(ser: serial.Serial) -> dict:
    ser.write(msp_request(MSP_DATAFLASH_SUMMARY))
    _, p = msp_read_response(ser)
    # flags(1) sectors(4) totalSize(4) usedSize(4)  [INAV layout]
    if len(p) < 13:
        raise ValueError(f"Short DATAFLASH_SUMMARY response ({len(p)} bytes)")
    flags, sectors, total, used = struct.unpack_from("<BIII", p, 0)
    return {"flags": flags, "sectors": sectors, "total": total, "used": used}

def flash_erase(ser: serial.Serial) -> None:
    ser.write(msp_request(MSP_DATAFLASH_ERASE))
    # FC returns an ACK (empty payload) then takes several seconds to erase
    try:
        msp_read_response(ser, timeout=5.0)
    except TimeoutError:
        pass  # some INAV versions don't ack erase

def flash_read(ser: serial.Serial, address: int, size: int) -> bytes:
    """Single sequential flash read (used for non-download contexts)."""
    ser.reset_input_buffer()
    payload = struct.pack("<IH", address, size)
    ser.write(msp2_request(MSP_DATAFLASH_READ, payload))
    _, p = msp_read_response(ser, timeout=10.0, strict_checksum=False)
    if len(p) < 4:
        return b""
    return p[4:]

# ── Fast pipelined reader for download ────────────────────────────────────────
class _MspStreamReader:
    """Accumulate raw serial bytes and yield complete MSP v1/v2 frames."""

    def __init__(self, ser: serial.Serial):
        self._ser = ser
        self._buf = b""

    def pump(self, timeout_deadline: float) -> None:
        """Read available bytes into internal buffer without blocking on pyserial's size loop.

        Uses in_waiting to read exactly the bytes already in the OS buffer so that
        ser.read(n) returns immediately (n == available → no extra blocking).
        Falls back to a 2 ms sleep when the OS buffer is empty.
        """
        while time.monotonic() < timeout_deadline:
            avail = self._ser.in_waiting
            if avail:
                chunk = self._ser.read(avail)   # returns exactly avail bytes, no wait
                if chunk:
                    self._buf += chunk
                return   # let caller try to parse (or call again if needed)
            time.sleep(0.002)   # 2 ms: wait for next USB CDC delivery
            return              # yield back to caller to check deadline

    def try_parse_v2(self) -> "tuple[int, bytes] | None":
        """Try to extract one MSP v2 frame; return (cmd, payload) or None."""
        buf = self._buf
        idx = buf.find(b"$X>")
        if idx < 0:
            # keep last 2 bytes (incomplete header guard)
            if len(buf) > 2:
                self._buf = buf[-2:]
            return None
        if idx > 0:
            buf = buf[idx:]
        # need 9 bytes for header + size fields
        if len(buf) < 9:
            self._buf = buf
            return None
        size = buf[6] | (buf[7] << 8)
        # Frame layout: $X>(3) flag(1) func(2) size(2) payload(size) crc(1) = 9+size bytes total
        total = 9 + size   # 8-byte header + payload + 1-byte CRC
        if len(buf) < total:
            self._buf = buf
            return None
        rcmd    = buf[4] | (buf[5] << 8)
        payload = buf[8 : 8 + size]
        self._buf = buf[total:]
        return rcmd, payload

    def recv_v2(self, timeout: float = 10.0) -> "tuple[int, bytes]":
        """Block until one MSP v2 frame is available; raise TimeoutError if not."""
        deadline = time.monotonic() + timeout
        while True:
            result = self.try_parse_v2()
            if result is not None:
                return result
            if time.monotonic() >= deadline:
                raise TimeoutError(f"No MSP v2 response within {timeout}s")
            self.pump(deadline)


# ── Download ──────────────────────────────────────────────────────────────────
def cmd_erase(port: str) -> None:
    with serial.Serial(port, 115200, timeout=0.05) as ser:
        time.sleep(0.3)
        ensure_msp_mode(ser)
        info = flash_info(ser)
        used = info["used"]
        if used == 0:
            print("Flash already empty."); return
        print(f"Erasing {used//1024} KB … (takes ~10–30s for 8MB chip)")
        flash_erase(ser)
        # Poll until used == 0
        for i in range(60):
            time.sleep(1)
            print(f"\r  Waiting… {i+1}s", end="", flush=True)
            try:
                info2 = flash_info(ser)
                if info2["used"] == 0:
                    print(f"\nErase complete ({i+1}s).")
                    return
            except Exception:
                pass
        print("\nWARNING: erase timed out — verify with 'drone blackbox info'")


def _send_read_req(ser: serial.Serial, address: int, size: int) -> None:
    ser.write(msp2_request(MSP_DATAFLASH_READ, struct.pack("<IH", address, size)))


def cmd_download(port: str, outfile: str) -> None:
    print(f"Connecting to {port} …")
    # Use blocking reads (timeout=2.0) — far more efficient than 10ms polling
    with serial.Serial(port, 115200, timeout=2.0) as ser:
        time.sleep(0.3)
        ensure_msp_mode(ser)
        info = flash_info(ser)
        used = info["used"]
        if used == 0:
            print("Flash empty — nothing to download."); return
        print(f"Flash used: {used//1024} KB  →  {outfile}")
        print(f"Pipeline depth: {PIPELINE}  chunk: {READ_CHUNK//1024} KB")

        # Build chunk list
        chunks: list[tuple[int, int]] = []
        addr = 0
        while addr < used:
            sz = min(READ_CHUNK, used - addr)
            chunks.append((addr, sz))
            addr += sz
        n = len(chunks)

        reader = _MspStreamReader(ser)
        results: dict[int, bytes] = {}   # addr → data

        idx_send = 0   # next chunk to send
        idx_recv = 0   # next chunk to receive

        start_time = time.monotonic()
        downloaded = 0

        ser.reset_input_buffer()

        # Prime pipeline
        while idx_send < min(PIPELINE, n):
            _send_read_req(ser, *chunks[idx_send])
            idx_send += 1

        with open(outfile, "wb") as f:
            while idx_recv < n:
                # Receive one response
                try:
                    rcmd, p = reader.recv_v2(timeout=15.0)
                except TimeoutError as e:
                    print(f"\nERROR: {e} (received {idx_recv}/{n} chunks)", file=sys.stderr)
                    break

                if len(p) >= 4:
                    resp_addr = struct.unpack_from("<I", p, 0)[0]
                    results[resp_addr] = p[4:]

                idx_recv += 1

                # Send next request to keep pipeline full
                if idx_send < n:
                    _send_read_req(ser, *chunks[idx_send])
                    idx_send += 1

                # INAV responds in-order → write each chunk as it arrives
                chunk_addr, chunk_sz = chunks[idx_recv - 1]
                data = results.pop(chunk_addr, b"")
                if data:
                    f.write(data)
                    downloaded += len(data)
                else:
                    print(f"\nWARN: empty data at addr {chunk_addr}", file=sys.stderr)

                # Progress
                elapsed = time.monotonic() - start_time
                kbps = (downloaded / 1024) / elapsed if elapsed > 0 else 0
                pct = downloaded / used * 100
                bar = "#" * int(pct / 2)
                print(f"\r  [{bar:<50}] {pct:5.1f}%  {downloaded//1024}/{used//1024} KB  {kbps:.1f} KB/s",
                      end="", flush=True)

        elapsed = time.monotonic() - start_time
        kbps = (downloaded / 1024) / elapsed if elapsed > 0 else 0
        print(f"\nSaved {downloaded} bytes → {outfile}  ({kbps:.1f} KB/s avg)")

# ── Info ──────────────────────────────────────────────────────────────────────
def cmd_info(port: str) -> None:
    with serial.Serial(port, 115200, timeout=0.5) as ser:
        time.sleep(0.3)
        ensure_msp_mode(ser)
        info = flash_info(ser)
        total = info["total"]
        used  = info["used"]
        free  = total - used
        print(f"Flash total : {total//1024} KB")
        print(f"Flash used  : {used//1024} KB  ({used/total*100:.1f}%)")
        print(f"Flash free  : {free//1024} KB")

# ── Plot ──────────────────────────────────────────────────────────────────────
def cmd_plot(port: str, bblfile: str) -> None:
    # If given a port instead of a file, download first
    if bblfile is None:
        bblfile = "/tmp/blackbox_latest.bbl"
        cmd_download(port, bblfile)

    # Try blackbox_decode → CSV (check local tools dir first)
    _script_dir = os.path.dirname(os.path.abspath(__file__))
    decode_bin = None
    for candidate in [os.path.join(_script_dir, "blackbox_decode"),
                      "blackbox_decode", "/usr/local/bin/blackbox_decode"]:
        if os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            decode_bin = candidate; break
        if subprocess.run(["which", candidate], capture_output=True).returncode == 0:
            decode_bin = candidate; break

    if decode_bin is None:
        print("blackbox_decode not found. Install:")
        print("  # already bundled — check hardware/tools/blackbox_decode exists")
        print("  # or download from https://github.com/iNavFlight/blackbox-tools/releases")
        print(f"\nLog saved to: {bblfile}")
        print("Open at: https://blackbox.inav.flight/")
        return

    csv_file = bblfile.replace(".bbl", ".csv")
    print(f"Decoding {bblfile} …")
    r = subprocess.run([decode_bin, bblfile, "--stdout"], capture_output=True)
    if r.returncode != 0:
        print("Decode failed:", r.stderr.decode()); return

    with open(csv_file, "wb") as f:
        f.write(r.stdout)
    print(f"CSV: {csv_file}")
    _plot_csv(csv_file)

def _plot_csv(csv_file: str) -> None:
    try:
        import csv
        import matplotlib.pyplot as plt
        import matplotlib.ticker as ticker
    except ImportError:
        print("matplotlib not installed: pip3 install matplotlib")
        return

    cols = {}
    with open(csv_file, newline="") as f:
        reader = csv.DictReader(f)
        headers = reader.fieldnames or []
        wanted = {
            "time": ["loopIteration", "time (us)"],
            "gyro_pitch": ["gyroADC[1]", "gyro[1]"],
            "gyro_roll":  ["gyroADC[0]", "gyro[0]"],
            "axisP_pitch": ["axisP[1]"],
            "axisP_roll":  ["axisP[0]"],
            "axisD_pitch": ["axisD[1]"],
            "axisD_roll":  ["axisD[0]"],
            "rcCommand_pitch": ["rcCommand[1]"],
            "rcCommand_roll":  ["rcCommand[0]"],
        }
        # map wanted keys to actual header names
        key_map = {}
        for key, candidates in wanted.items():
            for c in candidates:
                if c in headers:
                    key_map[key] = c; break

        for k in key_map: cols[k] = []
        for row in reader:
            for k, h in key_map.items():
                try: cols[k].append(float(row[h]))
                except: cols[k].append(0.0)

    t = [v / 1e6 for v in cols.get("time", range(len(cols.get("gyro_pitch", []))))]

    fig, axes = plt.subplots(2, 1, figsize=(14, 8), sharex=True)
    fig.suptitle("Blackbox — Gyro vs P-term", fontsize=13)

    for ax, axis_name, gyro_key, p_key, d_key, rc_key in [
        (axes[0], "Pitch", "gyro_pitch", "axisP_pitch", "axisD_pitch", "rcCommand_pitch"),
        (axes[1], "Roll",  "gyro_roll",  "axisP_roll",  "axisD_roll",  "rcCommand_roll"),
    ]:
        if gyro_key in cols:
            ax.plot(t, cols[gyro_key], label="gyro", linewidth=0.7, color="royalblue")
        if p_key in cols:
            ax.plot(t, cols[p_key],  label="P-term", linewidth=0.7, color="tomato", alpha=0.8)
        if d_key in cols:
            ax.plot(t, cols[d_key],  label="D-term", linewidth=0.7, color="green", alpha=0.7)
        ax.set_ylabel(axis_name)
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(True, alpha=0.3)
        ax.xaxis.set_major_formatter(ticker.FormatStrFormatter("%.1fs"))

    axes[-1].set_xlabel("Time (s)")
    plt.tight_layout()
    out_png = csv_file.replace(".csv", "_pid.png")
    plt.savefig(out_png, dpi=150)
    print(f"Plot saved: {out_png}")
    plt.show()

# ── Main ──────────────────────────────────────────────────────────────────────
def main():
    if len(sys.argv) < 3:
        print(__doc__); sys.exit(1)

    port = sys.argv[1]
    subcmd = sys.argv[2]
    arg3 = sys.argv[3] if len(sys.argv) > 3 else None

    if subcmd == "info":
        cmd_info(port)
    elif subcmd == "erase":
        cmd_erase(port)
    elif subcmd == "download":
        outfile = arg3 or f"blackbox_{int(time.time())}.bbl"
        cmd_download(port, outfile)
    elif subcmd == "plot":
        # arg3 can be a .bbl file to plot directly, or omit to download+plot
        cmd_plot(port, arg3)
    else:
        print(f"Unknown subcommand: {subcmd}"); sys.exit(1)

if __name__ == "__main__":
    main()

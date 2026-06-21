"""msp.py — MSP v1 / v2 frame encoding and decoding.

MSP v1: $M< (request) / $M> (response)  — 8-bit cmd, XOR checksum
MSP v2: $X< (request) / $X> (response)  — 16-bit cmd, CRC8-DVB-S2

Constants used by drone tools that talk to INAV over MSP.
"""
import struct
import time

# ── MSP command IDs ──────────────────────────────────────────────────────────
MSP_PROTOCOL_VERSION  = 1
MSP_IDENT             = 100
MSP_DATAFLASH_SUMMARY = 70
MSP_DATAFLASH_READ    = 71
MSP_DATAFLASH_ERASE   = 72


# ── Checksums ────────────────────────────────────────────────────────────────
def _xor(data: bytes) -> int:
    c = 0
    for b in data:
        c ^= b
    return c


def _crc8_dvb_s2(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


# ── Frame builders ───────────────────────────────────────────────────────────
def msp_request(cmd: int, payload: bytes = b"") -> bytes:
    """Build an MSP v1 request frame ($M<)."""
    hdr = bytes([len(payload), cmd]) + payload
    return b"$M<" + hdr + bytes([_xor(hdr)])


def msp2_request(cmd: int, payload: bytes = b"") -> bytes:
    """Build an MSP v2 request frame ($X<) — supports 16-bit cmd and large payloads."""
    body = struct.pack("<BHH", 0, cmd, len(payload)) + payload
    return b"$X<" + body + bytes([_crc8_dvb_s2(body)])


# ── Frame parsers ────────────────────────────────────────────────────────────
def read_msp_response(
    ser: "serial.Serial",
    timeout: float = 3.0,
    strict_checksum: bool = True,
) -> tuple[int, bytes]:
    """Block until a complete MSP v1 or v2 response frame arrives.

    Returns (cmd_id, payload).  Raises TimeoutError on timeout.

    strict_checksum=False: accept frames with bad XOR (used for MSP_DATAFLASH_READ
    which has a known CRC quirk in INAV).
    """
    deadline = time.monotonic() + timeout
    buf = b""

    while time.monotonic() < deadline:
        avail = ser.in_waiting
        if avail:
            buf += ser.read(avail)
        else:
            time.sleep(0.002)

        # Prefer v2 when it appears first (v2 payload may contain $M> bytes)
        idx_v2 = buf.find(b"$X>")
        idx_v1 = buf.find(b"$M>")

        if idx_v2 >= 0 and (idx_v1 < 0 or idx_v2 <= idx_v1):
            buf = buf[idx_v2:]
            if len(buf) < 9:
                continue
            size = buf[6] | (buf[7] << 8)
            if len(buf) < 9 + size:
                continue
            rcmd    = buf[4] | (buf[5] << 8)
            payload = buf[8 : 8 + size]
            return rcmd, payload

        if idx_v1 >= 0:
            buf = buf[idx_v1:]
            if len(buf) < 6:
                continue
            plen    = buf[3]
            rcmd    = buf[4]
            if len(buf) < 5 + plen + 1:
                continue
            payload  = buf[5 : 5 + plen]
            checksum = buf[5 + plen]
            expected = _xor(bytes([plen, rcmd]) + payload)
            if checksum != expected:
                if not strict_checksum:
                    return rcmd, payload
                buf = buf[1:]
                continue
            return rcmd, payload

    raise TimeoutError(f"No MSP response within {timeout:.1f}s")


def probe_msp(ser: "serial.Serial", timeout: float = 1.0) -> bool:
    """Return True if ser responds to MSP_PROTOCOL_VERSION with $M> or $X>."""
    ser.reset_input_buffer()
    ser.write(msp_request(MSP_PROTOCOL_VERSION))
    deadline = time.monotonic() + timeout
    buf = b""
    while time.monotonic() < deadline:
        avail = ser.in_waiting
        if avail:
            buf += ser.read(avail)
            if b"$M>" in buf or b"$X>" in buf:
                return True
        else:
            time.sleep(0.01)
    return False

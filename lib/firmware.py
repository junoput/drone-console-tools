"""firmware.py — firmware image handling: Intel HEX, images on disk.

The Betaflight cloud build server hands out `.hex`; dfu-util wants a flat
binary at a load address.  Everything needed for that conversion, plus the
sanity checks that catch a bad conversion before it reaches the FC, lives
here.  Pure functions — offline-testable, no serial, no network.
"""
import os
from pathlib import Path

# STM32 (and every FC MCU these tools touch) maps internal flash here.
FLASH_BASE: int = 0x08000000
FILL: int = 0xFF          # value of erased flash, used to pad record gaps
IMAGE_SUFFIXES = (".bin", ".hex")

# Intel HEX record types actually emitted by ARM toolchains.
_REC_DATA = 0x00
_REC_EOF = 0x01
_REC_EXT_LINEAR = 0x04


class FirmwareError(RuntimeError):
    pass


def hex_to_bin(text: str, base: int = FLASH_BASE) -> bytes:
    """Convert Intel HEX to a flat binary starting at `base`.

    Gaps between records are padded with erased-flash bytes so offsets stay
    correct.  Raises FirmwareError on a checksum error, an unsupported record
    type, or data below `base`.
    """
    out = bytearray()
    upper = 0
    for lineno, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        if not line.startswith(":"):
            raise FirmwareError(f"line {lineno}: not an Intel HEX record")
        try:
            raw = bytes.fromhex(line[1:])
        except ValueError as e:
            raise FirmwareError(f"line {lineno}: bad hex digits") from e
        if len(raw) < 5:
            raise FirmwareError(f"line {lineno}: record too short")
        if sum(raw) & 0xFF:
            raise FirmwareError(f"line {lineno}: checksum error")

        count, rectype = raw[0], raw[3]
        offset = (raw[1] << 8) | raw[2]
        payload = raw[4:4 + count]
        if len(payload) != count:
            raise FirmwareError(f"line {lineno}: truncated payload")

        if rectype == _REC_DATA:
            addr = (upper << 16 | offset) - base
            if addr < 0:
                raise FirmwareError(
                    f"line {lineno}: address below base {base:#x}")
            if addr > len(out):
                out.extend(bytes([FILL]) * (addr - len(out)))
            out[addr:addr + count] = payload
        elif rectype == _REC_EXT_LINEAR:
            upper = (payload[0] << 8) | payload[1]
        elif rectype == _REC_EOF:
            break
        else:
            raise FirmwareError(
                f"line {lineno}: unsupported record type {rectype:#04x}")
    if not out:
        raise FirmwareError("no data records in HEX file")
    return bytes(out)


def check_image(blob: bytes, base: int = FLASH_BASE) -> list[str]:
    """Return a list of problems with a firmware binary; empty means sane.

    A Cortex-M image starts with a vector table: word 0 is the initial stack
    pointer (in SRAM), word 1 the reset vector (in flash).  Both being right
    is a cheap, strong check that a conversion produced a bootable image.
    """
    problems = []
    if len(blob) < 8:
        return [f"image is {len(blob)} bytes — far too small"]

    stack_pointer = int.from_bytes(blob[0:4], "little")
    reset_vector = int.from_bytes(blob[4:8], "little")
    if not 0x20000000 <= stack_pointer < 0x20100000:
        problems.append(
            f"initial stack pointer {stack_pointer:#010x} is not in SRAM")
    if not base <= reset_vector < base + 0x00100000:
        problems.append(
            f"reset vector {reset_vector:#010x} is not in flash at {base:#x}")
    return problems


def find_images(directory: Path,
                suffixes: tuple = IMAGE_SUFFIXES) -> list[Path]:
    """Return firmware images in `directory`, newest first."""
    if not directory.is_dir():
        return []
    images = [p for p in directory.iterdir()
              if p.is_file() and p.suffix.lower() in suffixes]
    return sorted(images, key=lambda p: p.stat().st_mtime, reverse=True)


def resolve_flashable(path: Path, base: int = FLASH_BASE) -> Path:
    """Return a dfu-util-ready .bin for `path`, converting a .hex if needed.

    A .hex is converted next to the source (same stem, .bin) and only rewritten
    when it is missing or older than the .hex, so repeated flashes are cheap.
    Raises FirmwareError if the resulting image fails check_image().
    """
    path = Path(path)
    if not path.is_file():
        raise FirmwareError(f"firmware not found: {path}")

    if path.suffix.lower() == ".bin":
        binary = path.read_bytes()
        target = path
    elif path.suffix.lower() == ".hex":
        target = path.with_suffix(".bin")
        if target.is_file() and target.stat().st_mtime >= path.stat().st_mtime:
            binary = target.read_bytes()
        else:
            binary = hex_to_bin(path.read_text(errors="replace"), base)
            target.write_bytes(binary)
    else:
        raise FirmwareError(
            f"unsupported firmware type '{path.suffix}' — expected .bin or .hex")

    problems = check_image(binary, base)
    if problems:
        raise FirmwareError(
            f"{target.name} does not look like a bootable image: "
            + "; ".join(problems))
    return target


def default_bin_dir(tools_dir: Path) -> Path:
    """Where firmware images live: $DRONE_BIN_DIR/bin, else <repo>/bin."""
    return Path(os.environ.get("DRONE_BIN_DIR", tools_dir)) / "bin"

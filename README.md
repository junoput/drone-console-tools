# drone-console-tools

Console tools for accessing and modifying INAV / Betaflight flight
controllers and their remote controllers (RadioMaster / EdgeTX) over a
USB-C serial link — no Configurator needed.

Firmware-agnostic: the serial / MSP / CLI plumbing is identical on INAV and
Betaflight, so `drone status`, `info`, `debug`, `gps`, `blackbox`, etc. work
on either. Firmware family is auto-detected (MSP_FC_VARIANT / `version`
banner) and commands that differ (e.g. the DFU bootloader command) adapt
automatically.

The reference hardware is a **LionBee V2** (INAV 9 + ELRS-over-SPI) paired
with a **RadioMaster Pocket** TX, and a **Speedy Bee** (Betaflight 4.5 +
HGLRC M100-5883 GPS); ELRS/UID defaults are LionBee-specific, but the rest is
generic.

## Why use these

- **Quick FC/TX access** — `drone status`/`info`/`connect`/`debug` and
  `controller status`/`connect`/`cmd` skip manually hunting for serial
  ports and opening `screen` sessions.
- **GPS troubleshooting** — `drone gps` shows live fix (sats / 2D-3D /
  position) and checks the GPS config (feature, UART assignment, provider,
  baud); `drone gps --dump <cli.txt>` audits a saved config offline.
- **Faster build/flash loop** — `drone dfu` + `drone flash` + `drone
  restore` reflash and restore EEPROM config (UID, rate, aux) in one go,
  no Configurator needed.
- **MAVLink/ELRS debugging** — `drone mavlink`, `drone backpack
  status/watch`, `drone benchmark` give live link/ring stats without
  custom scripts.
- **Blackbox + PID workflow** — `drone blackbox download/plot`, `drone
  pid`, and `pid_tuner/` turn a flight log into PID recommendations (experimental).
- **Automated regression testing** — `drone test [--hardware]
  [--integration]` runs the pytest suite (60 tests) against real hardware
  to catch config/firmware regressions.

## Environment setup

These tools need a few Python packages. On macOS, system Python is
"externally managed" (PEP 668) — `pip3 install X` fails with
`error: externally-managed-environment`. Use a repo-local venv:

```sh
git clone <this repo> drone-console-tools
cd drone-console-tools
python3 -m venv .venv
source .venv/bin/activate          # re-run this in every new shell
pip3 install -r requirements.txt
```

Add the repo to your `PATH` (or call the scripts directly) so `drone` /
`controller` resolve:

```sh
export PATH="$PWD:$PATH"           # or: ./drone status
```

Also needed (one-time, system-level):
```sh
brew install dfu-util              # drone dfu / drone flash
```

`screen`, `python3`, `curl` are pre-installed on macOS.

If you see `ERROR: pyserial not installed` after this, check `.venv` is
activated (`which python3` should point into `drone-console-tools/.venv/`).

Firmware images and downloaded blackbox logs live in `bin/` at the repo
root (gitignored). Override with `DRONE_BIN_DIR` to keep them elsewhere.

---

Two entry points, split by which device they talk to:

- **`drone`** — flight controller (FC), connected via USB-C
- **`controller`** — RadioMaster Pocket TX, connected via USB-C

Both auto-detect their serial port and exclude each other (`controller`
won't grab the FC port and vice versa). Override with env vars if
auto-detect picks the wrong device.

```
DRONE_FC_PORT=/dev/tty.usbmodem0DEB1C7008A31   # force FC port
DRONE_TX_PORT=/dev/tty.usbmodem...             # force TX port
DRONE_BACKPACK_IP=10.0.0.1                     # ELRS WiFi backpack IP
```

---

## `drone` — flight controller tool

Run `./drone help` for the full command reference. Summary:

### Serial / CLI
- `drone status` — list USB serial ports, DFU devices, firmware in `bin/`,
  and probe for the FC (MSP or CLI prompt), reporting the firmware family.
- `drone info` — print detected firmware family (INAV / Betaflight) and the
  full `version` banner.
- `drone connect` — open an interactive CLI session via `screen`
  @ 115200. `Ctrl-A` then `k` to exit `screen`.
- `drone debug "<cmd>"` — send one CLI command, print the response, and
  return to MSP mode. Use this for one-shot queries:
  ```
  drone debug "version"
  drone debug "elrs_mavlink"
  drone debug "get rssi_source"
  ```
  **Note:** INAV 9 reboots the FC when the CLI session exits. Each
  `drone debug` call therefore causes a ~5-10s USB re-enumeration after
  it prints its result — expected, not an error. Don't pipe rapid
  back-to-back `drone debug` calls; if you need repeated polling, use
  `drone benchmark` instead (keeps one connection open). Betaflight does
  not reboot on CLI exit, so this delay does not apply there.

### GPS
- `drone gps` — diagnose GPS. Polls `MSP_RAW_GPS` for live fix
  (satellites, 2D/3D, lat/lon/alt, HDOP), reads the GPS-relevant config over
  CLI (feature GPS, which UART has the GPS function + its baud,
  `gps_provider`, `gps_auto_baud`, `gps_sbas_mode`), and parses the `status`
  GPS line for link state. The verdict separates three cases: module **NOT
  CONNECTED** / no UBLOX version (wiring TX↔RX, power, solder), module
  connected but 0 sats (sky view / cold start), and a working fix.
- `drone gps --dump <cli.txt>` — run the same config audit against a saved
  CLI dump/diff, no FC needed. Example:
  ```
  drone gps --dump BTFL_cli_SPEEDY_BEE_*.txt
  ```

### Config backup
- `drone backup [--out DIR]` — save `diff all` (the restore source),
  `dump all` (reference) and `version`/`status` to `$DRONE_BACKUP_DIR`
  (default `backups/`). Files are named the way Configurator names its
  backups, from what the FC reports: `BTFL_cli_<craft>_<stamp>_<board>_*.txt`.
  The capture is checked for completeness before it is called good.
- `drone restore-config <file> [--dry-run]` — replay a saved backup, one
  command at a time, reporting every line the FC rejects (that is where
  parameters renamed between firmware versions show up). `--dry-run` prints
  the commands and needs no FC.

### Flashing
- `drone build [--add OPT] [--remove OPT] [--release R] [--target T]
  [--dry-run]` — rebuild firmware on Betaflight's cloud build server.
  Betaflight ≥ 4.4 compiles per-feature, so adding a sensor means rebuilding:
  `drone build --add USE_MAG` gives the attached FC's current build plus
  magnetometer support. Target, release and options all default to what the
  FC reports — options are recovered by probing the settings each build
  option brings with it, since the server cannot hand back an expired build's
  option list. Release defaults to the newest non-withdrawn one in the same
  line as the running firmware, which keeps a config backup replayable.
  The image lands in `bin/`; nothing is flashed.
- `drone dfu` — reboot FC into DFU bootloader (INAV sends `dfu`, Betaflight
  sends `bl` — chosen from the detected firmware). FC must be running, port
  free. Polls for up to `$DRONE_DFU_TIMEOUT` seconds (20) and, if the
  bootloader never enumerates, explains the BOOT-pad fallback.
- `drone dfu-status` — is a DFU device present? No reboot, no flashing.
- `drone flash [firmware]` — flash via `dfu-util`. A `.hex` (what the cloud
  builder returns) is converted to `.bin` and its vector table checked before
  anything is written. Defaults to the newest image in `bin/`.
- `drone restore` — re-apply ELRS UID + `rate_index` after a reflash
  (LionBee-specific values; for any other craft use `restore-config`).
- `drone mmix-restore` — re-apply the LionBee V2 motor mixer after
  `defaults`.

Typical reflash sequence:
```
drone backup                                  # before anything
drone build --add USE_MAG                     # only when build options change
drone dfu && drone flash
drone restore-config backups/BTFL_cli_*_diff.txt
drone mmix-restore   # LionBee only, and only if 'defaults' was also run
```

Some boards will not enter DFU from software: the FC leaves USB but the ROM
bootloader never enumerates. Short the board's BOOT pads while plugging USB
in, then `drone dfu-status`.

### Telemetry / MAVLink
- `drone mavlink [--ip X] [--port N]` — sniff MAVLink UDP from the ELRS
  WiFi backpack (default `:14550`). Ctrl-C to stop.
- `drone backpack status` — dump backpack `/config` + `/mavlink` JSON
  (drop counters, port config, link state).
- `drone backpack set-ports [send] [rx]` — set the backpack's MAVLink UDP
  ports (default 14550/14555).
- `drone backpack watch` — poll backpack MAVLink counters every 3s
  (drops, overflows, bytes).
- `drone benchmark [--interval N]` — long-running ELRS ring-drain
  benchmark over a single CLI session; needs `DEBUG_INST` `elrs_mavlink`
  firmware. Prints ring pending / bytes attempted / written / sent /
  overflows / adaptive cap on each interval. Ctrl-C to stop.

### Blackbox (SPI dataflash)
- `drone blackbox info` — flash usage via MSP (`MSP_DATAFLASH_SUMMARY`).
- `drone blackbox erase` — erase the SPI flash (~10-30s for 8MB).
- `drone blackbox download [out.bbl]` — pipelined MSP v2 download of the
  blackbox log.
- `drone blackbox plot [file.bbl]` — download (if no file given), decode
  via `blackbox_decode`, and plot gyro/P/D traces with matplotlib.

### PID analysis
- `drone pid [file.bbl|file.csv]` — run `drone_pid.py` on a log (defaults
  to the newest `bin/*.bbl`).
- `drone pid <file> --index N` — analyze one log within a multi-log BBL
  file (INAV appends a new log per arm).

### Tests
- `drone test [--hardware] [--integration]` — run the pytest suite in
  `tests/` (see [Test suite](#test-suite) below). Forwards extra args to
  `pytest`, e.g. `drone test --hardware -k elrs_config`.

### Requirements
```
brew install dfu-util          # drone dfu / drone flash
pip3 install pyserial          # all serial tools
pip3 install matplotlib        # drone blackbox plot
pip3 install pytest            # drone test
```
`screen` and `python3` are pre-installed on macOS.

---

## `elrs_rx.py` — ExpressLRS RX/TX WiFi config tool

When an ELRS receiver (or TX module) is in WiFi mode it serves an HTTP config
API (default `http://10.0.0.1`, override with `DRONE_RX_IP`). This talks to it
directly:

- `elrs_rx.py status` — decode `/config`: product, firmware version, bind
  state, model-match id, UART baud, and the **serial output protocol** — with
  a verdict.
- `elrs_rx.py get` — raw `/config` JSON.
- `elrs_rx.py set-protocol <CRSF|SBUS|MAVLink|...>` — set the RX serial output
  protocol (POSTs the config JSON the web UI uses) and verify.
- `elrs_rx.py reboot` — reboot the RX so a config change takes effect / it
  leaves WiFi mode.

The serial protocol is the usual cause of "ELRS link is up but the flight
controller sees no channels (RXLOSS)": Betaflight expects **CRSF**, so a
receiver left on MAVLink/SBUS produces a good RF link with zero channel data.
`status` flags this; `set-protocol CRSF` fixes it.

## `controller` — RadioMaster Pocket TX tool

Run `./controller help` for the full reference. Summary:

- `controller status` — detect the TX serial port (excludes the FC port
  if both are connected).
- `controller connect` — open an interactive EdgeTX console via `screen`
  @ 420000 baud.
- `controller cmd "<command>"` — send one EdgeTX CLI command, print the
  response (e.g. `controller cmd "ls /"`).
- `controller version` — print EdgeTX firmware version.
- `controller model` — print the active model name.
- `controller logs` — list the `LOGS` directory on the TX SD card.

### Requirements
```
pip3 install pyserial
```
`screen` and `python3` are pre-installed on macOS.

---

## `pid_tuner/` — standalone PID tuning tool

**Experimental** — recommendations not yet validated against real tuning
runs, review before applying.

`pid_tuner/` — frequency-domain PID analysis and recommendation
engine. Requires `numpy scipy matplotlib` (`pip3 install` them);
`blackbox_decode` binary for `.bbl` files.

```sh
# List supported drone classes
./pid_tuner/pid_tuner.py classes

# Full analysis: decode BBL → FFT → step response → PID recommendations → plots
./pid_tuner/pid_tuner.py tune flight.bbl --drone mini --out-dir ./report/

# Text-only analysis (no graphs)
./pid_tuner/pid_tuner.py analyze flight.csv --drone mini

# Live MAVLink capture (requires WiFi backpack, TX Link Mode = MAVLink —
# see elrs4/MAVLINK_OVER_ELRS.md)
./pid_tuner/pid_tuner.py capture --duration 60 --out flight.csv
./pid_tuner/pid_tuner.py tune flight.csv --fmt mavlink --drone mini

# Specify custom drone size (mm diagonal, weight g)
./pid_tuner/pid_tuner.py tune flight.bbl --drone "150 200"

# Pass current PIDs for delta display (JSON)
./pid_tuner/pid_tuner.py tune flight.bbl \
  --drone mini \
  --current-pid '{"roll":{"P":28,"I":78,"D":22,"CD":100},"pitch":{"P":32,"I":91,"D":27,"CD":116},"yaw":{"P":38,"I":82,"D":0,"CD":100}}'
```

### How it works

| Layer | Method | Output |
|---|---|---|
| Spectral | Welch PSD + peak detection | Oscillation frequencies, severity |
| Step response | FOPDT model fit (curve_fit) | K, τ, L system parameters |
| PID calc A | SIMC (Skogestad 2003) | P, I, D from τ, L — high confidence |
| PID calc B | Ziegler-Nichols from oscillation | P, I, D from f_osc — medium confidence |
| PID calc C | Empirical heuristics | Directional adjustments — low confidence |
| Scale | Inertia-ratio scaling | Gains adjusted for drone size/weight |

Plots generated: FFT spectrum, step response overlay, PID terms, altitude,
summary dashboard. Algorithm documentation: `pid_tuner/ALGORITHMS.md`.

### Tuning procedure (recommended order)
1. Fly hover (30-60s, minimal sticks) → gyro noise floor, altitude stability
2. Fly ACRO with sharp roll/pitch stick inputs → step response data for SIMC
3. Fly ACRO hover, no sticks → FFT oscillation data
4. `tune flight.bbl` → apply recommendations
5. Repeat per axis (roll → pitch → yaw)

---

## `lib/` — shared Python modules

Used by `drone_debug.py`, `drone_blackbox.py`, `benchmark_ring.py`, and
the test suite. Not invoked directly.

- **`lib/serial_utils.py`**
  - `find_fc_port()` / `find_tx_port()` — auto-detect FC/TX serial port
    (env override → MSP/CLI probe → first available port).
  - `enter_cli(ser)` — send `#\r\n`, wait for the `# ` prompt (with one
    retry).
  - `wait_for_prompt(ser, timeout, settle)` — read until the buffer *ends*
    with `# ` and the FC has been quiet for `settle` seconds, or timeout.
    The end-anchoring matters: every comment line of a `dump`/`diff` starts
    with `# `, so a plain "contains" test truncates a 1500-line dump to its
    first few lines.
  - `read_until_idle(ser, timeout, settle)` — read until the FC stops
    sending, for output whose end cannot be recognised from its content.
  - `send_cli_cmd(ser, cmd, timeout)` — send a CLI command, return the
    response with the echo and prompt stripped.

- **`lib/msp.py`**
  - `msp_request()` / `msp2_request()` — build MSP v1 (`$M<`, XOR
    checksum) / MSP v2 (`$X<`, CRC8-DVB-S2) request frames.
  - `read_msp_response(ser, timeout, strict_checksum)` — parse one MSP
    v1/v2 response frame, returns `(cmd_id, payload)`.
  - `probe_msp(ser)` — True if the port responds to
    `MSP_PROTOCOL_VERSION`.
  - `msp_query(ser, cmd, payload)` — send one MSP v1 request, return the
    matching response payload.
  - `detect_variant(ser)` — firmware ident via `MSP_FC_VARIANT`
    (`"INAV"`, `"BTFL"`, …).
  - `parse_raw_gps(payload)` — decode `MSP_RAW_GPS` (fix, sats, lat/lon,
    alt, speed, HDOP).
  - Dataflash command IDs: `MSP_DATAFLASH_SUMMARY`, `MSP_DATAFLASH_READ`,
    `MSP_DATAFLASH_ERASE`.

- **`lib/cli.py`**
  - `FCCli` — context manager wrapping a CLI session (works on INAV and
    Betaflight; `InavCLI` is a back-compat alias):
    ```python
    from lib.cli import FCCli
    with FCCli(port) as cli:
        print(cli.variant())          # 'inav' or 'betaflight'
        print(cli.get("gps_provider"))
        cli.set("gps_auto_baud", "ON")
    ```
    `__exit__` sends `exit` and closes the port. `save`, `dfu`, `bl`,
    `defaults`, and `exit` are recognized as reboot-triggering commands —
    the resulting `SerialException` (USB drops on reboot) is swallowed for
    these, re-raised for everything else.
  - `cli.variant()` — firmware family parsed from the `version` banner.
  - `cli.board()` / `parse_version_banner(text)` — board identity from that
    same banner: variant, firmware, `board_name`, `manufacturer_id`, MCU.
  - `cli.dump(cmd)` — bulk output (`dump all`, `diff all`) with a timeout
    that suits thousands of lines.
  - `cli.has(param)` — does the firmware know this setting? A build option
    that was not compiled in takes its settings with it, so this doubles as
    a probe for compiled-in features (`cli.has("mag_hardware")` is False on
    a build without `USE_MAG`).

- **`lib/firmware.py`** — firmware images on disk, no serial or network:
  - `hex_to_bin(text, base)` — Intel HEX → flat binary, padding record gaps
    with erased-flash bytes; raises on checksum errors and stray records.
  - `check_image(blob)` — vector-table sanity (initial stack pointer in
    SRAM, reset vector in flash). Cheap way to catch a bad conversion
    before it reaches the FC.
  - `resolve_flashable(path)` — hand it a `.bin` or `.hex`, get back a
    dfu-util-ready `.bin` (converted next to the source, reused when
    current).
  - `find_images(dir)` / `default_bin_dir(repo)` — image discovery.

---

## Test suite

`tests/` is a pytest suite split by what it exercises, in implementation
order (ELRS-over-SPI came first, MAVLink-over-ELRS second):

```
tests/
├── conftest.py          # fixtures, --hardware/--hardware-write/--network/--integration flags
├── pytest.ini
├── cli/                  # CLI response reading + version-banner parsing (offline)
│   └── test_cli_reader.py      # prompt detection can't be faked by '# ' comment lines
├── firmware/             # firmware images (offline)
│   └── test_firmware_image.py  # Intel HEX → bin, vector-table checks, image discovery
├── backup/               # backup naming/completeness, build option+release logic (offline)
│   └── test_backup_and_build.py
├── commands/             # the `drone` commands end to end (shells out to the wrapper)
│   └── test_drone_cli.py       # offline refusals; --hardware backup/probe; --network build
├── elrs/                 # ELRS-over-SPI implementation
│   ├── test_01_msp_connection.py   # FC port exists, MSP probe responds
│   ├── test_02_spi_flash.py        # MSP_DATAFLASH_SUMMARY sane (size, used<=total)
│   ├── test_03_cli_connection.py   # CLI prompt reachable, 'version' returns INAV x.y.z
│   ├── test_04_elrs_config.py      # receiver_type, UID bytes, rate_index, telemetry feature, rssi_source
│   └── test_05_elrs_stats.py       # elrs_mavlink ring/adaptive-cap counters in range
├── mavlink/               # MAVLink-over-ELRS
│   ├── test_backpack.py        # WiFi backpack /config, /mavlink JSON
│   ├── test_udp_stream.py      # MAVLink v1/v2 frames over UDP :14550 (heartbeat, sysid, rate)
│   └── test_adaptive_rate.py   # adaptive MAVLink rate-cap behavior over time
└── gps/                    # GPS diagnostics (firmware-generic)
    ├── test_gps_config.py      # offline: parse/diagnose CLI config (no hardware)
    └── test_gps_live.py        # hardware: live config audit + MSP_RAW_GPS sanity
```

### Numbered `elrs/` files matter

The FC's serial port can only be open in **one mode at a time** — MSP
(`test_01`, `test_02`) or CLI (`test_03` onward, via the session-scoped
`fc_serial` fixture). The numeric prefixes enforce that MSP-mode tests
run first, before anything switches the FC into CLI mode. Don't reorder
or rename these without preserving that constraint.

`test_03_cli_connection.py::test_cli_prompt` deliberately does **not**
send `exit` — doing so triggers an INAV 9 reboot and would drop the USB
port for ~10s, breaking `fc_serial` for every later test.

### Running

```
./drone test                              # runs everything skippable without hardware
./drone test --hardware                   # + tests needing the FC over USB
./drone test --hardware --integration     # + tests needing the ELRS WiFi backpack
```
or directly:
```
python3 -m pytest tests/ --hardware --integration -v
```

Flags (see `tests/conftest.py`):
- `--hardware` — FC connected via USB-C (required for all `elrs/` tests
  and most `mavlink/` tests). Read-only: `--hardware` alone never writes
  FC config.
- `--hardware-write` — also run the tests that write config (currently the
  `restore-config` round trip). They back the FC up first and put it back,
  but an interrupted run still leaves a rewritten config, so this is opt-in
  on top of `--hardware`.
- `--network` — call the Betaflight cloud build server (`drone build`).
- `--integration` — ELRS WiFi backpack reachable (default `10.0.0.1`,
  override with `--backpack-ip` or `DRONE_BACKPACK_IP`).
- `--fc-port <dev>` — override FC port (else auto-detected).
- `--udp-port <N>` — MAVLink UDP port for `test_udp_stream.py` (default
  14550).

`tests/commands/` shells out to the `drone` wrapper, so it needs the serial
port free — run it on its own rather than alongside the suites that hold a
session-long connection:
```
python3 -m pytest tests/commands --hardware
```

Tests not matching the active flags are auto-skipped, not failed —
`python3 -m pytest tests/ -q` with no flags collects all 60 tests and
skips everything that needs hardware.

### Hardware-dependent results

Some `mavlink/test_adaptive_rate.py` checks only make sense with the TX
bound and transmitting (so the FC's downlink ring actually drains). With
no TX connected, `dl calls = 0` and `adaptive cap = 0` is the *correct*
steady state (full suppression of a ring that never drains) — those
checks are skipped automatically when `dl_calls == 0`.

---

## Removed / superseded

- `benchmark_ring.sh` — removed. Superseded by `benchmark_ring.py` /
  `drone benchmark`, which use a single persistent CLI session instead of
  parsing two separate `drone debug "elrs_mavlink"` snapshots.
- `drone_blackbox.py` — its MSP v1/v2 framing now imports from
  `lib/msp.py` instead of duplicating the checksum/parsing code.

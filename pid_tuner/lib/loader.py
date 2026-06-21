"""
loader.py — Flight data loading and segmentation.

Supports:
  - INAV blackbox CSV (decoded with blackbox_decode --unit-rotation deg/s)
  - MAVLink capture CSV (from pid_tuner.py capture mode)
  - Generic CSV (auto-detect columns)

Returns a FlightData namedtuple with numpy arrays, all in physical units:
  time_s      — seconds
  gyro        — (N,3) deg/s  [roll, pitch, yaw]
  setpoint    — (N,3) deg/s
  P           — (N,3) raw P-term values
  I           — (N,3) raw I-term values
  D           — (N,2) raw D-term values (roll, pitch; INAV has no yaw D)
  throttle    — (N,)  normalised 0..1
  motors      — (N,4) normalised 0..1
  baro_alt_m  — (N,)  metres (NaN where not available)
  sample_rate — Hz (detected from timestamps)
  segments    — dict with 'airborne', 'hover', 'active' boolean masks
"""

import csv
import math
import os
import sys
import subprocess
import tempfile
from collections import namedtuple
from typing import Optional

import numpy as np

# ── FlightData ──────────────────────────────────────────────────────────────
FlightData = namedtuple('FlightData', [
    'time_s', 'gyro', 'setpoint', 'P', 'I', 'D',
    'throttle', 'motors', 'baro_alt_m', 'sample_rate', 'segments', 'source',
    'nav',   # dict of nav arrays, or None if not present
])


# ── Helpers ──────────────────────────────────────────────────────────────────
def _fcol(rows, *names, default=0.0, scale=1.0):
    """Extract a float column, trying candidate names in order."""
    name = None
    for n in names:
        if any(n in r for r in rows[:1]):
            name = n
            break
    if name is None:
        return np.full(len(rows), float(default))
    out = np.empty(len(rows))
    for i, r in enumerate(rows):
        try:
            out[i] = float(r.get(name, default)) * scale
        except (ValueError, TypeError):
            out[i] = float(default)
    return out


def _detect_sample_rate(time_s: np.ndarray) -> float:
    if len(time_s) < 2:
        return 1000.0
    dt = np.diff(time_s)
    dt = dt[dt > 0]
    if len(dt) == 0:
        return 1000.0
    return 1.0 / float(np.median(dt))


def _segment(throttle: np.ndarray, gyro: np.ndarray, sample_rate: float) -> dict:
    """
    Build flight segment boolean masks.
    airborne  — throttle > 20% of usable range
    hover     — airborne + small sticks + mid throttle (30-75%)
    active    — gyro rate > 20 deg/s (some axis) — active flying
    """
    thr_min = np.percentile(throttle[throttle > 0.05], 5) if np.any(throttle > 0.05) else 0.2
    thr_max = np.percentile(throttle, 99)
    thr_range = max(thr_max - thr_min, 0.01)

    thr_norm = np.clip((throttle - thr_min) / thr_range, 0.0, 1.0)

    airborne = thr_norm > 0.20

    # Hover: mid throttle, low gyro rates
    hover_thr = (thr_norm > 0.30) & (thr_norm < 0.75)
    gyro_mag = np.max(np.abs(gyro), axis=1)
    hover = airborne & hover_thr & (gyro_mag < 60.0)  # <60 deg/s → light stick

    # Active flying (stick inputs)
    active = airborne & (gyro_mag > 20.0)

    return {'airborne': airborne, 'hover': hover, 'active': active}


# ── Decode BBL → CSV ─────────────────────────────────────────────────────────
def _decode_bbl(bbl_path: str, index: Optional[int], tools_dir: str) -> list:
    """Run blackbox_decode and return list of (index, csv_path)."""
    decode_bin = os.path.join(tools_dir, 'blackbox_decode')
    if not os.path.isfile(decode_bin):
        # Try PATH
        r = subprocess.run(['which', 'blackbox_decode'], capture_output=True)
        if r.returncode == 0:
            decode_bin = r.stdout.decode().strip()
        else:
            raise FileNotFoundError(
                "blackbox_decode not found.\n"
                "Download from: https://github.com/iNavFlight/blackbox-tools/releases\n"
                f"Expected at: {decode_bin}"
            )

    # Probe for multiple logs — blackbox_decode outputs "Log N of M" per log
    probe = subprocess.run([decode_bin, bbl_path], capture_output=True, text=True)
    probe_out = probe.stdout + probe.stderr

    import re as _re
    log_count_matches = _re.findall(r'Log \d+ of (\d+)', probe_out)
    total_logs = max(int(m) for m in log_count_matches) if log_count_matches else 1

    if index is not None:
        indices = [index]
    elif total_logs > 1:
        indices = list(range(1, total_logs + 1))
        print(f'  Found {total_logs} logs in BBL file')
    else:
        indices = [1]

    results = []
    for idx in indices:
        tmp = tempfile.NamedTemporaryFile(suffix=f'_log{idx}.csv', delete=False)
        tmp.close()
        r = subprocess.run(
            [decode_bin, '--index', str(idx),
             '--unit-rotation', 'deg/s',
             '--stdout', bbl_path],
            capture_output=True
        )
        if r.returncode != 0 or len(r.stdout) < 200:
            os.unlink(tmp.name)
            continue
        with open(tmp.name, 'wb') as f:
            f.write(r.stdout)
        results.append((idx, tmp.name))
    return results


# ── Nav data loader ───────────────────────────────────────────────────────────
def _load_nav(rows: list, airborne: np.ndarray) -> Optional[dict]:
    """
    Extract INAV navigation controller columns from blackbox rows.

    Returns a dict with all nav arrays, or None if nav data absent/all-zero.
    All positions in cm, velocities in cm/s.
    """
    n = len(rows)

    pos_x = _fcol(rows, 'navPos[0]', default=0.0)
    pos_y = _fcol(rows, 'navPos[1]', default=0.0)
    pos_z = _fcol(rows, 'navPos[2]', default=0.0)

    # Early-out: if all zero, no nav data
    if (np.max(np.abs(pos_x)) < 1.0 and
            np.max(np.abs(pos_y)) < 1.0 and
            np.max(np.abs(pos_z)) < 1.0):
        return None

    tgt_pos_x = _fcol(rows, 'navTgtPos[0]', default=0.0)
    tgt_pos_y = _fcol(rows, 'navTgtPos[1]', default=0.0)
    tgt_pos_z = _fcol(rows, 'navTgtPos[2]', default=0.0)

    vel_x = _fcol(rows, 'navVel[0]', default=0.0)
    vel_y = _fcol(rows, 'navVel[1]', default=0.0)
    vel_z = _fcol(rows, 'navVel[2]', default=0.0)

    tgt_vel_x = _fcol(rows, 'navTgtVel[0]', default=0.0)
    tgt_vel_y = _fcol(rows, 'navTgtVel[1]', default=0.0)
    tgt_vel_z = _fcol(rows, 'navTgtVel[2]', default=0.0)

    eph = _fcol(rows, 'navEPH', default=0.0)
    epv = _fcol(rows, 'navEPV', default=0.0)

    baro_cm = _fcol(rows, 'BaroAlt (cm)', 'baroAlt', default=float('nan'))

    # Velocity controller PID terms (N,3) arrays
    vel_P  = np.column_stack([_fcol(rows, f'mcVelAxisP[{i}]')  for i in range(3)])
    vel_I  = np.column_stack([_fcol(rows, f'mcVelAxisI[{i}]')  for i in range(3)])
    vel_D  = np.column_stack([_fcol(rows, f'mcVelAxisD[{i}]')  for i in range(3)])
    vel_FF = np.column_stack([_fcol(rows, f'mcVelAxisFF[{i}]') for i in range(3)])
    vel_out= np.column_stack([_fcol(rows, f'mcVelAxisOut[{i}]')for i in range(3)])

    pos_P  = np.column_stack([_fcol(rows, f'mcPosAxisP[{i}]')  for i in range(3)])

    return {
        'pos_x': pos_x, 'pos_y': pos_y, 'pos_z': pos_z,
        'tgt_pos_x': tgt_pos_x, 'tgt_pos_y': tgt_pos_y, 'tgt_pos_z': tgt_pos_z,
        'vel_x': vel_x, 'vel_y': vel_y, 'vel_z': vel_z,
        'tgt_vel_x': tgt_vel_x, 'tgt_vel_y': tgt_vel_y, 'tgt_vel_z': tgt_vel_z,
        'eph': eph, 'epv': epv,
        'baro_cm': baro_cm,
        'vel_P': vel_P, 'vel_I': vel_I, 'vel_D': vel_D,
        'vel_FF': vel_FF, 'vel_out': vel_out, 'pos_P': pos_P,
        'airborne': airborne,
    }


# ── Blackbox CSV Parser ───────────────────────────────────────────────────────
def _load_blackbox_csv(path: str) -> FlightData:
    rows = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(row)

    if len(rows) < 50:
        raise ValueError(f'Too few rows ({len(rows)}) in {path}')

    # Time
    time_us = _fcol(rows, 'time (us)', 'time')
    time_s = (time_us - time_us[0]) / 1e6

    # Gyro: blackbox_decode with --unit-rotation deg/s uses "(deg/s)" suffix
    gyro = np.column_stack([
        _fcol(rows, 'gyroADC[0] (deg/s)', 'gyroADC[0]'),
        _fcol(rows, 'gyroADC[1] (deg/s)', 'gyroADC[1]'),
        _fcol(rows, 'gyroADC[2] (deg/s)', 'gyroADC[2]'),
    ])

    # Setpoint (deg/s)
    # INAV uses axisRate[N] for the rate setpoint fed to PID controller.
    # Betaflight/generic uses setpoint[N]. rcCommand[N] is raw stick (wrong units).
    setpoint = np.column_stack([
        _fcol(rows, 'axisRate[0]', 'setpoint[0]', 'rcCommand[0]'),
        _fcol(rows, 'axisRate[1]', 'setpoint[1]', 'rcCommand[1]'),
        _fcol(rows, 'axisRate[2]', 'setpoint[2]', 'rcCommand[2]'),
    ])

    # PID terms
    P = np.column_stack([_fcol(rows, f'axisP[{i}]') for i in range(3)])
    I = np.column_stack([_fcol(rows, f'axisI[{i}]') for i in range(3)])
    D = np.column_stack([_fcol(rows, f'axisD[{i}]') for i in range(2)])

    # Throttle (µs → 0..1)
    thr_raw = _fcol(rows, 'rcCommand[3]')
    if np.max(thr_raw) > 2.0:
        throttle = np.clip((thr_raw - 1000.0) / 1000.0, 0.0, 1.0)
    else:
        throttle = np.clip(thr_raw, 0.0, 1.0)

    # Motors (µs → 0..1)
    mots_raw = np.column_stack([_fcol(rows, f'motor[{i}]') for i in range(4)])
    if np.max(mots_raw) > 2.0:
        motors = np.clip((mots_raw - 1000.0) / 1000.0, 0.0, 1.0)
    else:
        motors = np.clip(mots_raw, 0.0, 1.0)

    # Baro altitude (cm → m), NaN if absent
    baro_cm = _fcol(rows, 'BaroAlt (cm)', 'baroAlt', default=float('nan'))
    baro_alt_m = np.where(np.isnan(baro_cm), np.nan, baro_cm / 100.0)

    sr = _detect_sample_rate(time_s)
    segments = _segment(throttle, gyro, sr)

    # Nav data (INAV-specific, all in cm or cm/s)
    nav = _load_nav(rows, segments['airborne'])

    return FlightData(
        time_s=time_s, gyro=gyro, setpoint=setpoint,
        P=P, I=I, D=D, throttle=throttle, motors=motors,
        baro_alt_m=baro_alt_m, sample_rate=sr,
        segments=segments, source='blackbox', nav=nav,
    )


# ── MAVLink Capture CSV Parser ────────────────────────────────────────────────
# Format written by pid_tuner.py capture:
# timestamp_s,roll_dps,pitch_dps,yaw_dps,chan1,chan2,chan3,chan4
def _load_mavlink_csv(path: str) -> FlightData:
    rows = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(row)

    if len(rows) < 50:
        raise ValueError(f'Too few rows ({len(rows)}) in {path}')

    time_s = _fcol(rows, 'timestamp_s')
    time_s = time_s - time_s[0]

    gyro = np.column_stack([
        _fcol(rows, 'roll_dps'),
        _fcol(rows, 'pitch_dps'),
        _fcol(rows, 'yaw_dps'),
    ])

    # RC channels: 1000-2000 µs, convert roll/pitch/yaw to deg/s setpoint (rough)
    ch = np.column_stack([_fcol(rows, f'chan{i}') for i in range(1, 5)])
    rc_norm = (ch - 1500.0) / 500.0  # -1..1
    # Default rates 200 deg/s max (user can override)
    rate_max = 200.0
    setpoint = rc_norm[:, :3] * rate_max

    # No PID terms in MAVLink stream
    n = len(rows)
    P = np.zeros((n, 3))
    I = np.zeros((n, 3))
    D = np.zeros((n, 2))

    thr_raw = _fcol(rows, 'chan4')
    throttle = np.clip((thr_raw - 1000.0) / 1000.0, 0.0, 1.0)
    motors = np.zeros((n, 4))

    baro_alt_m = _fcol(rows, 'alt_m', default=float('nan'))

    sr = _detect_sample_rate(time_s)
    segments = _segment(throttle, gyro, sr)

    return FlightData(
        time_s=time_s, gyro=gyro, setpoint=setpoint,
        P=P, I=I, D=D, throttle=throttle, motors=motors,
        baro_alt_m=baro_alt_m, sample_rate=sr,
        segments=segments, source='mavlink', nav=None,
    )


# ── Auto-detect format ────────────────────────────────────────────────────────
def _detect_format(path: str) -> str:
    with open(path, newline='') as f:
        header = f.readline().lower()
    if 'gyroADC' in header or 'axisp' in header or 'loopiteration' in header:
        return 'blackbox'
    if 'roll_dps' in header or 'pitch_dps' in header:
        return 'mavlink'
    return 'blackbox'  # try blackbox as default


# ── Public API ────────────────────────────────────────────────────────────────
def load_file(path: str, fmt: str = 'auto',
              bbl_index: Optional[int] = None) -> list:
    """
    Load flight data from a file.

    Returns list of FlightData objects (BBL may contain multiple logs).
    Single CSV returns a list with one element.

    Parameters
    ----------
    path : str
        Path to .bbl, .csv, or .txt file.
    fmt : str
        'auto', 'blackbox', 'mavlink'
    bbl_index : int, optional
        Specific log index in a multi-log BBL file.
    """
    path = os.path.abspath(path)
    if not os.path.isfile(path):
        raise FileNotFoundError(f'File not found: {path}')

    ext = os.path.splitext(path)[1].lower()
    # lib/ is one level below pid_tuner/, which is one level below tools/
    tools_dir = os.path.join(os.path.dirname(__file__), '..', '..')

    if ext in ('.bbl', '.txt') or fmt == 'bbl':
        print(f'Decoding {os.path.basename(path)} …')
        csv_files = _decode_bbl(path, bbl_index, tools_dir)
        if not csv_files:
            raise ValueError('No decodable logs in BBL file')
        results = []
        for idx, csv_path in csv_files:
            try:
                fd = _load_blackbox_csv(csv_path)
                print(f'  Log {idx}: {fd.sample_rate:.0f} Hz, '
                      f'{fd.time_s[-1]:.1f}s, '
                      f'{np.sum(fd.segments["airborne"])/fd.sample_rate:.1f}s airborne')
                results.append(fd)
            except Exception as e:
                print(f'  Log {idx}: skipped — {e}', file=sys.stderr)
            finally:
                try:
                    os.unlink(csv_path)
                except OSError:
                    pass
        return results

    elif ext == '.csv':
        if fmt == 'auto':
            fmt = _detect_format(path)
        if fmt == 'mavlink':
            return [_load_mavlink_csv(path)]
        else:
            return [_load_blackbox_csv(path)]

    else:
        raise ValueError(f'Unsupported file extension: {ext}')

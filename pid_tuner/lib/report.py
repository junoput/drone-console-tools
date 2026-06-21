"""
report.py — Terminal report and INAV CLI command generation.

Prints a structured analysis report to stdout with:
  - Flight summary (duration, sample rate, airborne time)
  - Drone class info
  - Gyro noise (from drone_pid.py style analysis, extended)
  - FFT peak summary per axis
  - Step response metrics per axis
  - PID recommendations with confidence
  - INAV CLI commands ready to paste
  - Filter recommendations
"""

import sys
import math
import numpy as np
from typing import Optional


def _bar(value: float, scale: float = 1.0, width: int = 20, char: str = '█') -> str:
    filled = min(width, max(0, int(value / scale * width)))
    return char * filled + '░' * (width - filled)


def _noise_rms(gyro_axis: np.ndarray) -> float:
    if len(gyro_axis) < 2:
        return 0.0
    return float(np.sqrt(np.mean(np.diff(gyro_axis) ** 2)))


def _p_cross_rate(P_term: np.ndarray, sample_rate: float) -> float:
    if len(P_term) < 2:
        return 0.0
    crosses = np.sum((P_term[1:] * P_term[:-1]) < 0)
    duration = len(P_term) / sample_rate
    return crosses / max(duration, 0.001)


def _i_stats(I_term: np.ndarray) -> tuple:
    """(mean, p95_abs)"""
    if len(I_term) == 0:
        return 0.0, 0.0
    m = float(np.mean(I_term))
    p = float(np.percentile(np.abs(I_term), 95))
    return m, p


def _pd_balance(P_term: np.ndarray, D_term: np.ndarray) -> Optional[float]:
    """D/P ratio (None if no P data)."""
    mp = float(np.mean(np.abs(P_term)))
    if mp < 0.1:
        return None
    md = float(np.mean(np.abs(D_term)))
    return md / mp


def _motor_saturation(motors: np.ndarray, ab_mask: np.ndarray) -> tuple:
    """(pct_high, pct_low)"""
    m = motors[ab_mask].flatten() if np.sum(ab_mask) > 0 else motors.flatten()
    if len(m) == 0:
        return 0.0, 0.0
    sat_hi = float(np.sum(m >= 0.98) / len(m) * 100)
    sat_lo = float(np.sum(m <= 0.10) / len(m) * 100)
    return sat_hi, sat_lo


def _horiz_rule(char: str = '─', width: int = 68) -> str:
    return char * width


# ── Main report ───────────────────────────────────────────────────────────────
def print_nav_report(nav_result) -> None:
    """Print navigation PID analysis section."""
    print(_horiz_rule())
    print('  NAV / AUTONOMOUS FLIGHT ANALYSIS')
    print(_horiz_rule())

    if not nav_result.has_nav_data:
        print(f'  {nav_result.summary}')
        print()
        return

    # GPS quality
    if nav_result.gps_quality_note:
        flag = '✓' if 'good' in nav_result.gps_quality_note else \
               '⚠' if 'OK' in nav_result.gps_quality_note else '✗'
        print(f'  GPS    : {nav_result.gps_quality_note} {flag}')

    if not nav_result.segments:
        print(f'  {nav_result.summary}')
        print()
        return

    for seg in nav_result.segments:
        print(f'\n  Mode: {seg.mode.upper()}  ({seg.duration_s:.1f}s)')

        if seg.pos_error_cep50_cm is not None:
            cep50_m = seg.pos_error_cep50_cm / 100.0
            cep95_m = seg.pos_error_cep95_cm / 100.0
            flag = '✓' if cep50_m < 0.8 else '⚠' if cep50_m < 1.5 else '✗'
            print(f'  Pos hold CEP50: {cep50_m:.2f}m  CEP95: {cep95_m:.2f}m  '
                  f'max: {seg.pos_error_max_cm/100:.2f}m  {flag}')

        if seg.alt_error_std_cm is not None:
            flag = '✓' if seg.alt_error_std_cm < 20 else '⚠' if seg.alt_error_std_cm < 40 else '✗'
            print(f'  Alt hold σ: {seg.alt_error_std_cm:.0f}cm  '
                  f'max: {seg.alt_error_max_cm:.0f}cm  {flag}')

        if seg.baro_vs_nav_std_cm is not None:
            flag = '✓' if seg.baro_vs_nav_std_cm < 15 else '⚠'
            print(f'  Baro vs nav σ: {seg.baro_vs_nav_std_cm:.0f}cm  {flag}')

        if seg.vel_xy_error_p95_cms is not None:
            flag = '✓' if seg.vel_xy_error_p95_cms < 60 else '⚠' if seg.vel_xy_error_p95_cms < 100 else '✗'
            print(f'  Vel XY error p95: {seg.vel_xy_error_p95_cms:.0f} cm/s  {flag}')

        if seg.vel_z_error_p95_cms is not None:
            flag = '✓' if seg.vel_z_error_p95_cms < 40 else '⚠' if seg.vel_z_error_p95_cms < 80 else '✗'
            print(f'  Vel Z  error p95: {seg.vel_z_error_p95_cms:.0f} cm/s  {flag}')

    # Velocity PID balance
    if nav_result.pid_balance:
        print(f'\n  VELOCITY CONTROLLER PID BALANCE')
        for b in nav_result.pid_balance:
            ip_flag = '✓' if 0.3 < b.I_over_P < 2.5 else '⚠'
            dp_flag = '✓' if 0.1 < b.D_over_P < 1.5 else '⚠'
            print(f'  Vel-{b.axis.upper()}: |P|={b.mean_P:.1f}  |I|={b.mean_I:.1f}  '
                  f'|D|={b.mean_D:.1f}  I/P={b.I_over_P:.2f}{ip_flag}  '
                  f'D/P={b.D_over_P:.2f}{dp_flag}')

    # Recommendations
    if nav_result.recommendations:
        print(f'\n  NAV PID RECOMMENDATIONS')
        for rec in nav_result.recommendations:
            sym = '↑' if rec.direction == 'increase' else '↓' if rec.direction == 'decrease' else '?'
            conf = f'[{rec.confidence}]'
            print(f'  {sym} {rec.param:35s} {conf}')
            print(f'    {rec.reason}')
    else:
        print('\n  Nav PIDs look reasonable — no changes recommended')

    print()


def print_report(fd, fft_results: dict, step_results: dict,
                 recommendations: dict, drone_class: dict,
                 current_pids: Optional[dict] = None,
                 source_label: str = '',
                 nav_result=None) -> None:
    """
    Print full analysis report to stdout.
    """
    print()
    print('╔' + '═' * 66 + '╗')
    print('║' + '  PID TUNER — INAV Auto-Tuning Analysis'.center(66) + '║')
    print('╚' + '═' * 66 + '╝')
    print()

    # ── Flight summary ────────────────────────────────────────────────────────
    print(_horiz_rule())
    print('  FLIGHT SUMMARY')
    print(_horiz_rule())
    dur = fd.time_s[-1]
    ab_pct = 100 * np.sum(fd.segments['airborne']) / len(fd.time_s)
    hv_pct = 100 * np.sum(fd.segments['hover']) / len(fd.time_s)
    print(f'  Source    : {source_label or fd.source}')
    print(f'  Duration  : {dur:.1f} s   ({int(dur//60)}m {int(dur%60)}s)')
    print(f'  Sample rate: {fd.sample_rate:.0f} Hz   Samples: {len(fd.time_s):,}')
    print(f'  Airborne  : {ab_pct:.0f}%   Hover: {hv_pct:.0f}%')
    print()

    # ── Drone class ───────────────────────────────────────────────────────────
    from .scale import print_class_info
    print(_horiz_rule())
    print('  DRONE CLASS')
    print(_horiz_rule())
    print_class_info(drone_class)
    print()

    # ── Current PIDs (if provided) ────────────────────────────────────────────
    if current_pids:
        print(_horiz_rule())
        print('  CURRENT PIDs (from log header / manual entry)')
        print(_horiz_rule())
        print(f'  {"Axis":6} {"P":>5} {"I":>5} {"D":>5} {"CD":>5}')
        for axis in ['roll', 'pitch', 'yaw']:
            p = current_pids.get(axis, {})
            print(f'  {axis:6} {p.get("P","?"):>5} {p.get("I","?"):>5} '
                  f'{p.get("D","?"):>5} {p.get("CD","?"):>5}')
        print()

    # ── Gyro noise analysis ───────────────────────────────────────────────────
    print(_horiz_rule())
    print('  GYRO NOISE  (diff-RMS in °/s, hover segments)')
    print(_horiz_rule())
    ab_mask = fd.segments['airborne']
    hv_mask = fd.segments['hover']
    seg_mask = hv_mask if np.sum(hv_mask) > 100 else ab_mask
    seg_mask = seg_mask if np.sum(seg_mask) > 100 else np.ones(len(fd.time_s), dtype=bool)

    noise_vals = []
    for i, name in enumerate(['Roll', 'Pitch', 'Yaw']):
        n = _noise_rms(fd.gyro[seg_mask, i])
        noise_vals.append(n)
        warn = ''
        if i < 2:
            warn = ' ⚠ VIBRATION' if n > 5.0 else ' ⚠ HIGH' if n > 3.5 else ' ✓'
        else:
            warn = ' ⚠ HIGH' if n > 4.0 else ' ✓'
        print(f'  {name:6}: {n:5.2f}°/s  {_bar(n, 8.0)}  {warn}')

    vib_ratio = noise_vals[1] / noise_vals[0] if noise_vals[0] > 0.1 else 0
    if vib_ratio > 2.0:
        print(f'  ⚠ Pitch noise {vib_ratio:.1f}× worse than roll — check prop balance / motor screws')
    print()

    # ── P/D balance and I-term ────────────────────────────────────────────────
    has_pid = np.any(np.abs(fd.P) > 0)
    if has_pid:
        print(_horiz_rule())
        print('  PID TERM BALANCE  (airborne mean |P|, |D|, D/P ratio)')
        print(_horiz_rule())
        for i, name in enumerate(['Roll', 'Pitch']):
            p_seg = fd.P[ab_mask, i] if np.sum(ab_mask) > 0 else fd.P[:, i]
            d_seg = fd.D[ab_mask, i] if i < fd.D.shape[1] and np.sum(ab_mask) > 0 else fd.D[:, i] if i < fd.D.shape[1] else np.zeros(1)
            p_m = float(np.mean(np.abs(p_seg)))
            d_m = float(np.mean(np.abs(d_seg)))
            ratio = d_m / p_m if p_m > 0.1 else 0
            flag = '✓' if 0.35 < ratio < 0.95 else '⚠ D/P out of range'
            print(f'  {name:6}: |P|={p_m:6.1f}  |D|={d_m:6.1f}  D/P={ratio:.2f}  {flag}')

        print()
        print('  I-TERM  (airborne, signed mean + p95)')
        for i, name in enumerate(['Roll', 'Pitch', 'Yaw']):
            i_seg = fd.I[ab_mask, i] if np.sum(ab_mask) > 0 else fd.I[:, i]
            m, p95 = _i_stats(i_seg)
            flag = ''
            if abs(m) > 40:
                flag = f'  ⚠ CG/trim bias ({m:+.0f}) — adjust CG'
            print(f'  {name:6}: mean={m:+7.1f}  p95={p95:6.1f}{flag}')

        print()
        print('  P-TERM OSCILLATION  (zero-crossing rate, airborne)')
        for i, name in enumerate(['Roll', 'Pitch']):
            p_seg = fd.P[ab_mask, i] if np.sum(ab_mask) > 0 else fd.P[:, i]
            rate = _p_cross_rate(p_seg, fd.sample_rate)
            flag = '✓' if rate < 50 else '⚠ MILD' if rate < 120 else '✗ HIGH — P too large'
            print(f'  {name:6}: {rate:5.0f}/s  {flag}')
        print()

    # ── Motor saturation ─────────────────────────────────────────────────────
    if np.any(fd.motors > 0):
        print(_horiz_rule())
        print('  MOTOR SATURATION')
        print(_horiz_rule())
        sat_hi, sat_lo = _motor_saturation(fd.motors, ab_mask)
        hi_flag = '⚠ CLIPPING — reduce aggression' if sat_hi > 2 else '✓'
        print(f'  High (≥98%): {sat_hi:.1f}%  {hi_flag}')
        print(f'  Low  (≤10%): {sat_lo:.1f}%')
        print()

    # ── FFT analysis ─────────────────────────────────────────────────────────
    print(_horiz_rule())
    print('  FREQUENCY ANALYSIS  (Welch PSD, hover segments)')
    print(_horiz_rule())
    for axis_name in ['roll', 'pitch', 'yaw']:
        res = fft_results.get(axis_name)
        if res is None:
            continue
        print(f'  {axis_name.capitalize():6}: {res.summary}')
        for peak in res.peaks:
            if peak.severity == 'negligible':
                continue
            icon = '✗' if peak.severity == 'severe' else '⚠' if peak.severity == 'moderate' else '·'
            print(f'    {icon} {peak.freq_hz:5.0f} Hz  {peak.severity:9s}  '
                  f'{peak.classification:12s}  {peak.note}')
        if not any(p.severity != 'negligible' for p in res.peaks):
            print(f'         ✓ clean spectrum')
    print()

    # ── Step response ─────────────────────────────────────────────────────────
    print(_horiz_rule())
    print('  STEP RESPONSE ANALYSIS')
    print(_horiz_rule())
    for axis_name in ['roll', 'pitch', 'yaw']:
        res = step_results.get(axis_name)
        if res is None:
            continue
        print(f'  {axis_name.capitalize():6}: {res.summary}')
        if res.fopdt and res.fopdt.valid:
            print(f'         FOPDT: K={res.fopdt.K:.2f}  '
                  f'τ={res.fopdt.tau_ms:.0f}ms  '
                  f'L={res.fopdt.L_ms:.0f}ms  '
                  f'R²={res.fopdt.r_squared:.2f}')
        if res.diagnosis and res.diagnosis != 'nominal':
            print(f'         → {res.diagnosis}')
    print()

    # ── Altitude ──────────────────────────────────────────────────────────────
    if not np.all(np.isnan(fd.baro_alt_m)):
        print(_horiz_rule())
        print('  ALTITUDE STABILITY  (hover segments)')
        print(_horiz_rule())
        hv = fd.baro_alt_m[hv_mask]
        hv = hv[~np.isnan(hv)]
        if len(hv) > 50:
            sigma_cm = float(np.std(hv) * 100)
            flag = '✓' if sigma_cm < 30 else '⚠' if sigma_cm < 80 else '✗ POOR'
            print(f'  Alt σ: {sigma_cm:.0f} cm  {flag}')
        print()

    # ── PID Recommendations ───────────────────────────────────────────────────
    print('╔' + '═' * 66 + '╗')
    print('║' + '  PID RECOMMENDATIONS'.center(66) + '║')
    print('╚' + '═' * 66 + '╝')
    print()

    any_rec = False
    for axis_name in ['roll', 'pitch', 'yaw']:
        rec = recommendations.get(axis_name)
        if rec is None or rec.method == 'none':
            continue
        any_rec = True
        conf_bar = _bar(rec.confidence_pct, 100.0, 15, '▓')
        print(f'  {axis_name.upper()}  [{rec.method}  {rec.confidence}  {rec.confidence_pct:.0f}%]')
        print(f'  Confidence: {conf_bar} {rec.confidence_pct:.0f}%')
        print(f'         {"":5} {"NEW":>6} {"OLD":>6} {"Δ":>8}')

        def _row(label, new_v, old_v, chg):
            old_s = str(old_v) if old_v is not None else '?'
            chg_s = f'{chg:+.0f}%' if chg is not None else ''
            arrow = '↓' if (chg or 0) < -3 else '↑' if (chg or 0) > 3 else '='
            print(f'  {label:6}: {new_v:>6}  {old_s:>6}  {chg_s:>6} {arrow}')

        _row('P', rec.P, rec.P_cur, rec.P_change_pct)
        _row('I', rec.I, rec.I_cur, rec.I_change_pct)
        _row('D', rec.D, rec.D_cur, rec.D_change_pct)
        _row('CD', rec.CD, rec.CD_cur, None)

        if rec.reasoning:
            print(f'  Reasoning: {rec.reasoning}')
        if rec.filter_note:
            print(f'  ⚠ Filter: {rec.filter_note}')
        print()

    if not any_rec:
        print('  No confident recommendations — need ACRO flight with stick inputs')
        print('  for step response, or clear oscillation in FFT.')
        print()

    # ── Nav analysis ──────────────────────────────────────────────────────────
    if nav_result is not None:
        print_nav_report(nav_result)

    # ── INAV CLI commands ─────────────────────────────────────────────────────
    print(_horiz_rule())
    print('  INAV CLI COMMANDS  (verify before applying)')
    print(_horiz_rule())
    print('  # Apply with: ./tools/drone debug "batch start" then paste lines')
    cli_lines = []
    for axis_name in ['roll', 'pitch', 'yaw']:
        rec = recommendations.get(axis_name)
        if rec is None or rec.method == 'none':
            continue
        for cmd in rec.inav_commands(axis_name):
            cli_lines.append(cmd)
            print(f'  {cmd}')
    if not cli_lines:
        print('  (no changes — current PIDs kept)')
    else:
        print('  save')
    print()


# ── Save CLI commands to file ──────────────────────────────────────────────────
def save_cli_commands(recommendations: dict, out_path: str) -> None:
    """Write INAV CLI commands to a text file."""
    with open(out_path, 'w') as f:
        f.write('# PID Tuner recommendations — paste into INAV CLI\n')
        f.write('# Generated by pid_tuner.py\n\n')
        for axis_name in ['roll', 'pitch', 'yaw']:
            rec = recommendations.get(axis_name)
            if rec is None or rec.method == 'none':
                continue
            f.write(f'# {axis_name.upper()} [{rec.method} {rec.confidence} {rec.confidence_pct:.0f}%]\n')
            if rec.reasoning:
                f.write(f'# Reasoning: {rec.reasoning}\n')
            for cmd in rec.inav_commands(axis_name):
                f.write(f'{cmd}\n')
            f.write('\n')
        f.write('save\n')
    print(f'  CLI commands saved: {out_path}')

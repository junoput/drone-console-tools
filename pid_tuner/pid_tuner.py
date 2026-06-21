#!/usr/bin/env python3
"""
pid_tuner.py — Drone PID Auto-Tuning Analysis Tool
====================================================

Analyzes INAV blackbox logs or live MAVLink telemetry to:
  • Detect oscillations (FFT / Welch PSD)
  • Analyze step response (FOPDT model identification)
  • Calculate PID recommendations (SIMC, Ziegler-Nichols, empirical)
  • Generate plots (FFT spectrum, step response, PID terms, altitude)
  • Output INAV CLI commands

Algorithms documented in: ALGORITHMS.md

Usage
-----
  Analyze a blackbox log:
    pid_tuner.py tune flight.bbl --drone mini --out-dir ./report/

  Analyze a decoded CSV:
    pid_tuner.py tune flight.csv --drone standard

  Live MAVLink capture (needs WiFi backpack):
    pid_tuner.py capture --duration 60 --out capture.csv
    pid_tuner.py tune capture.csv --fmt mavlink

  Just generate plots, no PID calc:
    pid_tuner.py plot flight.bbl --drone mini

  Show available drone classes:
    pid_tuner.py classes

  Quick analysis (no graphs, stdout only):
    pid_tuner.py analyze flight.bbl --drone standard

Input formats
-------------
  .bbl / .txt  — INAV binary blackbox (auto-decoded with blackbox_decode)
  .csv         — Decoded blackbox CSV or MAVLink capture CSV

Requirements
------------
  numpy, scipy, matplotlib (graphs), pyserial (capture mode)
  blackbox_decode binary in tools/ directory for .bbl files

See also
--------
  drone_pid.py    — simpler analysis, no FFT, no PID calc
  drone_blackbox.py — blackbox download from SPI flash
"""

import sys
import os
import argparse
import time
import socket
import struct
import math
import csv as _csv

# Add parent directory so we can find lib/
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, _SCRIPT_DIR)

from lib.loader import load_file
from lib.scale import get_drone_class, DRONE_CLASSES, print_class_info
from lib import fft, steps, calc, report, viz, nav as nav_mod


# ── Argument parsing ──────────────────────────────────────────────────────────
def _parse_args():
    parser = argparse.ArgumentParser(
        prog='pid_tuner.py',
        description='Drone PID auto-tuning analysis tool',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )

    sub = parser.add_subparsers(dest='command', required=True)

    # ── tune / analyze ────────────────────────────────────────────────────────
    def _add_analysis_args(p):
        p.add_argument('file', help='Blackbox .bbl/.csv or MAVLink capture .csv')
        p.add_argument('--fmt', choices=['auto', 'blackbox', 'mavlink'], default='auto',
                       help='Input format (default: auto-detect)')
        p.add_argument('--index', type=int, default=None,
                       help='Log index within multi-log BBL file')
        p.add_argument('--drone', default='standard',
                       help='Drone class: micro|mini|standard|large|heavy '
                            'or "size_mm weight_g" e.g. "150 200" (default: standard)')
        p.add_argument('--motor-kv', type=float, default=None,
                       help='Motor KV (for motor resonance freq estimation)')
        p.add_argument('--voltage', type=float, default=None,
                       help='Battery voltage for motor freq estimation')
        p.add_argument('--motor-poles', type=int, default=14,
                       help='Motor stator poles (default: 14)')
        p.add_argument('--ez-mode', action='store_true',
                       help='Log is in EZ/angle mode (smoothed stick inputs)')
        p.add_argument('--aggressiveness', type=float, default=1.5,
                       help='SIMC τc multiplier: 1=aggressive, 2=moderate, 3=conservative '
                            '(default: 1.5)')
        p.add_argument('--current-pid', type=str, default=None,
                       help='Current PID values as JSON string, e.g. '
                            '"{\\"roll\\":{\\"P\\":28,\\"I\\":78,\\"D\\":22,\\"CD\\":100}}"')

    p_tune = sub.add_parser('tune', help='Full analysis + PID recommendations + plots')
    _add_analysis_args(p_tune)
    p_tune.add_argument('--out-dir', default='./pid_report',
                        help='Output directory for plots and report (default: ./pid_report)')
    p_tune.add_argument('--show', action='store_true',
                        help='Display plots interactively (requires display)')

    p_analyze = sub.add_parser('analyze', help='Text analysis only (no plots)')
    _add_analysis_args(p_analyze)

    p_plot = sub.add_parser('plot', help='Generate plots only (no PID recommendations)')
    _add_analysis_args(p_plot)
    p_plot.add_argument('--out-dir', default='./pid_report')
    p_plot.add_argument('--show', action='store_true')

    # ── capture ───────────────────────────────────────────────────────────────
    p_cap = sub.add_parser('capture', help='Live MAVLink UDP capture to CSV')
    p_cap.add_argument('--ip', default='', help='Bind IP (default: all)')
    p_cap.add_argument('--port', type=int, default=14550, help='UDP port (default: 14550)')
    p_cap.add_argument('--duration', type=float, default=60.0,
                       help='Capture duration in seconds (default: 60)')
    p_cap.add_argument('--out', default=None,
                       help='Output CSV path (default: capture_<timestamp>.csv)')

    # ── classes ───────────────────────────────────────────────────────────────
    sub.add_parser('classes', help='List available drone classes')

    return parser.parse_args()


# ── Drone class resolution ────────────────────────────────────────────────────
def _resolve_drone_class(drone_str: str) -> dict:
    """
    Parse --drone argument.
    Accepts: class name (micro, mini, standard, large, heavy)
             or "size_mm weight_g" (two numbers)
             or "size_mm" (weight auto-estimated)
    """
    parts = drone_str.strip().split()
    if len(parts) == 1 and parts[0] in DRONE_CLASSES:
        return get_drone_class(name=parts[0])
    elif len(parts) == 2:
        try:
            size_mm = float(parts[0])
            weight_g = float(parts[1])
            return get_drone_class(size_mm=size_mm, weight_g=weight_g)
        except ValueError:
            pass
    elif len(parts) == 1:
        try:
            size_mm = float(parts[0])
            return get_drone_class(size_mm=size_mm)
        except ValueError:
            pass
    print(f'Unknown drone class "{drone_str}" — using standard', file=sys.stderr)
    return get_drone_class(name='standard')


# ── Parse current PID from JSON arg ──────────────────────────────────────────
def _parse_current_pids(json_str: str) -> dict:
    """Parse --current-pid JSON string to dict."""
    if not json_str:
        return None
    try:
        import json
        return json.loads(json_str)
    except Exception as e:
        print(f'Warning: cannot parse --current-pid: {e}', file=sys.stderr)
        return None


# ── Core analysis pipeline ────────────────────────────────────────────────────
def run_analysis(fd, drone_class: dict, args) -> tuple:
    """
    Run full analysis pipeline.
    Returns (fft_results, step_results, recommendations, nav_result)
    """
    print(f'\nAnalyzing {len(fd.time_s):,} samples @ {fd.sample_rate:.0f} Hz ...')

    # FFT
    print('  Running FFT analysis ...')
    fft_results = fft.analyze_all(fd, drone_class)

    # Step response
    print('  Analyzing step responses ...')
    ez = getattr(args, 'ez_mode', False)
    step_results = steps.analyze_all(fd, ez_mode=ez)

    # PID calculation
    current_pids = _parse_current_pids(getattr(args, 'current_pid', None))
    tau_c = getattr(args, 'aggressiveness', 1.5)
    print(f'  Calculating PID recommendations (SIMC τc×{tau_c:.1f}) ...')
    recommendations = calc.calculate_all(
        fft_results, step_results, fd, drone_class,
        current_pids=current_pids,
        tau_c_mult=tau_c,
    )

    # Nav analysis
    print('  Analyzing nav / autonomous flight ...')
    nav_result = nav_mod.analyze(fd)

    return fft_results, step_results, recommendations, nav_result


# ── Command: classes ─────────────────────────────────────────────────────────
def cmd_classes():
    print('\nAvailable drone classes:\n')
    for name, cls in DRONE_CLASSES.items():
        print(f'  {name:10s} — {cls["description"]}')
        print(f'             P-osc: {cls["freq_p_osc"][0]}-{cls["freq_p_osc"][1]} Hz  '
              f'D-osc: {cls["freq_d_osc"][0]}-{cls["freq_d_osc"][1]} Hz')
        print()


# ── Command: capture ─────────────────────────────────────────────────────────
def cmd_capture(args):
    """
    Capture MAVLink attitude and RC data from UDP to CSV.

    Parses ATTITUDE (msg 30) and RC_CHANNELS (msg 65) from raw MAVLink UDP.
    No pymavlink dependency — uses raw socket + manual frame parsing.
    """
    out = args.out or f'capture_{int(time.time())}.csv'
    print(f'Listening on UDP :{args.port} for {args.duration:.0f}s → {out}')
    print('Make sure: TX Link Mode = MAVLink, backpack streaming, WiFi connected')
    print('Press Ctrl-C to stop early.\n')

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((args.ip, args.port))
    sock.settimeout(0.1)

    # Latest values (updated per message, written per ATTITUDE frame)
    state = {
        'roll_dps': 0.0,
        'pitch_dps': 0.0,
        'yaw_dps': 0.0,
        'chan1': 1500, 'chan2': 1500, 'chan3': 1000, 'chan4': 1500,
        'alt_m': float('nan'),
    }

    buf = b''
    rows = []
    t_start = time.monotonic()
    t_last_print = t_start
    n_att = 0
    n_rc = 0

    try:
        while True:
            elapsed = time.monotonic() - t_start
            if elapsed >= args.duration:
                break

            try:
                data, _ = sock.recvfrom(4096)
                buf += data
            except socket.timeout:
                pass

            # Parse MAVLink frames from buffer
            i = 0
            while i < len(buf):
                # MAVLink v1: 0xFE header
                if buf[i] == 0xFE and len(buf) - i >= 8:
                    plen = buf[i + 1]
                    frame_len = plen + 8
                    if len(buf) - i < frame_len:
                        break
                    msgid = buf[i + 5]
                    payload = buf[i + 6: i + 6 + plen]

                    if msgid == 30 and plen >= 28:
                        # ATTITUDE: time_boot_ms(4) roll(4) pitch(4) yaw(4)
                        #           rollspeed(4) pitchspeed(4) yawspeed(4)
                        _, roll, pitch, yaw, roll_spd, pitch_spd, yaw_spd = \
                            struct.unpack_from('<Iffffff', payload)
                        state['roll_dps'] = math.degrees(roll_spd)
                        state['pitch_dps'] = math.degrees(pitch_spd)
                        state['yaw_dps'] = math.degrees(yaw_spd)
                        ts = time.monotonic() - t_start
                        rows.append({
                            'timestamp_s': f'{ts:.4f}',
                            'roll_dps':    f'{state["roll_dps"]:.3f}',
                            'pitch_dps':   f'{state["pitch_dps"]:.3f}',
                            'yaw_dps':     f'{state["yaw_dps"]:.3f}',
                            'chan1':        str(state['chan1']),
                            'chan2':        str(state['chan2']),
                            'chan3':        str(state['chan3']),
                            'chan4':        str(state['chan4']),
                            'alt_m':       f'{state["alt_m"]:.2f}',
                        })
                        n_att += 1

                    elif msgid == 65 and plen >= 20:
                        # RC_CHANNELS_RAW or RC_CHANNELS
                        # RC_CHANNELS (65): time_boot_ms(4) chan1..16(2ea) chancount(1) rssi(1)
                        if plen >= 34:
                            chans = struct.unpack_from('<I16H', payload)
                            state['chan1'] = chans[1]
                            state['chan2'] = chans[2]
                            state['chan3'] = chans[3]
                            state['chan4'] = chans[4]
                        n_rc += 1

                    elif msgid == 33 and plen >= 28:
                        # GLOBAL_POSITION_INT: alt in mm (field index 4)
                        # time_boot_ms(4) lat(4) lon(4) alt(4) relative_alt(4) ...
                        fields = struct.unpack_from('<IiiiI', payload)
                        state['alt_m'] = fields[4] / 1000.0  # relative_alt in mm → m

                    i += frame_len

                # MAVLink v2: 0xFD header
                elif buf[i] == 0xFD and len(buf) - i >= 12:
                    plen = buf[i + 1]
                    frame_len = plen + 12
                    if len(buf) - i < frame_len:
                        break
                    msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
                    payload = buf[i + 10: i + 10 + plen]

                    # Same message IDs, same structure in MAVLink v2
                    if msgid == 30 and plen >= 28:
                        _, roll, pitch, yaw, roll_spd, pitch_spd, yaw_spd = \
                            struct.unpack_from('<Iffffff', payload)
                        state['roll_dps'] = math.degrees(roll_spd)
                        state['pitch_dps'] = math.degrees(pitch_spd)
                        state['yaw_dps'] = math.degrees(yaw_spd)
                        ts = time.monotonic() - t_start
                        rows.append({
                            'timestamp_s': f'{ts:.4f}',
                            'roll_dps':    f'{state["roll_dps"]:.3f}',
                            'pitch_dps':   f'{state["pitch_dps"]:.3f}',
                            'yaw_dps':     f'{state["yaw_dps"]:.3f}',
                            'chan1':        str(state['chan1']),
                            'chan2':        str(state['chan2']),
                            'chan3':        str(state['chan3']),
                            'chan4':        str(state['chan4']),
                            'alt_m':       f'{state["alt_m"]:.2f}',
                        })
                        n_att += 1
                    elif msgid == 65 and plen >= 34:
                        chans = struct.unpack_from('<I16H', payload)
                        state['chan1'] = chans[1]
                        state['chan2'] = chans[2]
                        state['chan3'] = chans[3]
                        state['chan4'] = chans[4]
                        n_rc += 1
                    i += frame_len
                else:
                    i += 1

            buf = buf[i:]

            # Progress
            now = time.monotonic()
            if now - t_last_print >= 2.0:
                t_last_print = now
                att_rate = n_att / max(elapsed, 0.001)
                print(f'\r  {elapsed:.0f}s / {args.duration:.0f}s  '
                      f'ATTITUDE: {n_att} ({att_rate:.0f} Hz)  '
                      f'RC: {n_rc}',
                      end='', flush=True)

    except KeyboardInterrupt:
        print('\nCaptured interrupted by user.')
    finally:
        sock.close()

    print(f'\n\nCapture complete: {len(rows)} samples in {elapsed:.1f}s')

    if not rows:
        print('ERROR: no ATTITUDE messages received. Check WiFi backpack and TX Link Mode = MAVLink')
        sys.exit(1)

    with open(out, 'w', newline='') as f:
        writer = _csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(f'Saved: {out}  ({len(rows)} rows, ~{n_att/max(elapsed,1):.0f} Hz)')
    print(f'Analyze with: {sys.argv[0]} tune {out} --fmt mavlink --drone <class>')


# ── Command: tune / analyze / plot ───────────────────────────────────────────
def cmd_tune(args, do_plot: bool = True, do_recommend: bool = True):
    """Core analysis command. Used by 'tune', 'analyze', and 'plot'."""
    drone_class = _resolve_drone_class(args.drone)

    # Motor freq estimation
    kv = getattr(args, 'motor_kv', None)
    voltage = getattr(args, 'voltage', None)
    poles = getattr(args, 'motor_poles', 14)
    if kv and voltage:
        from lib.scale import estimate_motor_freq
        mf = estimate_motor_freq(drone_class, kv, voltage, poles)
        if mf:
            print(f'Motor electrical freq: {mf:.0f} Hz '
                  f'({kv:.0f}KV × {voltage:.1f}V / 60 × {poles//2} pairs)')
            drone_class['_motor_hz'] = mf

    # Load data
    print(f'Loading: {args.file}')
    try:
        flight_data_list = load_file(args.file,
                                     fmt=args.fmt,
                                     bbl_index=getattr(args, 'index', None))
    except Exception as e:
        print(f'ERROR: {e}', file=sys.stderr)
        sys.exit(1)

    if not flight_data_list:
        print('ERROR: no valid flight data loaded', file=sys.stderr)
        sys.exit(1)

    out_dir = getattr(args, 'out_dir', './pid_report')
    show = getattr(args, 'show', False)

    for log_i, fd in enumerate(flight_data_list):
        label = (f'Log {log_i + 1}/{len(flight_data_list)} — {os.path.basename(args.file)}'
                 if len(flight_data_list) > 1 else os.path.basename(args.file))

        fft_results, step_results, recommendations, nav_result = run_analysis(fd, drone_class, args)

        # Always print text report
        current_pids = _parse_current_pids(getattr(args, 'current_pid', None))
        report.print_report(
            fd, fft_results, step_results, recommendations,
            drone_class,
            current_pids=current_pids,
            source_label=label,
            nav_result=nav_result,
        )

        if do_plot:
            log_out_dir = out_dir if len(flight_data_list) == 1 else \
                os.path.join(out_dir, f'log_{log_i + 1}')
            print(f'\nGenerating plots → {log_out_dir}')
            created = viz.generate_all(
                fd, fft_results, step_results, recommendations, drone_class,
                out_dir=log_out_dir, show=show,
                nav_result=nav_result,
            )
            if created:
                report.save_cli_commands(
                    recommendations,
                    os.path.join(log_out_dir, 'inav_cli_commands.txt')
                )

        elif do_recommend:
            # Text-only: still save CLI commands to cwd
            report.save_cli_commands(recommendations, 'inav_cli_commands.txt')


# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    args = _parse_args()

    if args.command == 'classes':
        cmd_classes()

    elif args.command == 'capture':
        cmd_capture(args)

    elif args.command == 'tune':
        cmd_tune(args, do_plot=True, do_recommend=True)

    elif args.command == 'analyze':
        cmd_tune(args, do_plot=False, do_recommend=True)

    elif args.command == 'plot':
        cmd_tune(args, do_plot=True, do_recommend=False)

    else:
        print(f'Unknown command: {args.command}', file=sys.stderr)
        sys.exit(1)


if __name__ == '__main__':
    main()

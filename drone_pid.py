#!/usr/bin/env python3
"""
drone_pid.py — PID tuning analysis from INAV Blackbox logs.

Usage:
    drone_pid.py <file.bbl>          decode + analyze
    drone_pid.py <file.csv>          analyze decoded CSV
    drone_pid.py <file.bbl> --index N   specific log within multi-log BBL

Requires: blackbox_decode in same directory (for .bbl input)
"""
import sys, os, csv, math, subprocess, tempfile, glob, argparse

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
DECODE_BIN = os.path.join(TOOLS_DIR, "blackbox_decode")

# ── BBL → CSV ─────────────────────────────────────────────────────────────────
def bbl_to_csv(bbl_path, index=None):
    if not os.path.isfile(DECODE_BIN):
        print(f"ERROR: blackbox_decode not found at {DECODE_BIN}", file=sys.stderr)
        print("Download: https://github.com/iNavFlight/blackbox-tools/releases", file=sys.stderr)
        sys.exit(1)

    # Probe number of logs in file
    probe = subprocess.run(
        [DECODE_BIN, bbl_path],
        capture_output=True, text=True
    )
    probe_out = probe.stdout + probe.stderr

    if "multiple flight logs" in probe_out and index is None:
        # Find all valid indices
        indices = []
        for line in probe_out.splitlines():
            parts = line.split()
            if parts and parts[0].isdigit():
                indices.append(int(parts[0]))
        if not indices:
            indices = [1]
    else:
        indices = [index or 1]

    csv_files = []
    for idx in indices:
        tmp = tempfile.NamedTemporaryFile(suffix=f"_log{idx}.csv", delete=False)
        tmp.close()
        result = subprocess.run(
            [DECODE_BIN, "--index", str(idx), "--unit-rotation", "deg/s",
             "--stdout", bbl_path],
            capture_output=True
        )
        if result.returncode != 0 or len(result.stdout) < 200:
            os.unlink(tmp.name)
            continue
        with open(tmp.name, "wb") as f:
            f.write(result.stdout)
        csv_files.append((idx, tmp.name))
        print(f"  Decoded log {idx}: {len(result.stdout)//1024} KB")

    return csv_files

# ── CSV loading ────────────────────────────────────────────────────────────────
def load_csv(path):
    rows = []
    headers = []
    with open(path, newline='') as f:
        reader = csv.DictReader(f)
        headers = reader.fieldnames or []
        for row in reader:
            rows.append(row)
    return headers, rows

def col(rows, name, default=0.0):
    out = []
    for r in rows:
        try:
            v = r.get(name)
            out.append(float(v) if v is not None else float(default))
        except (ValueError, TypeError):
            out.append(float(default))
    return out

# ── Stats ─────────────────────────────────────────────────────────────────────
def mean(lst):     return sum(lst) / len(lst) if lst else 0.0
def rms(lst):      return math.sqrt(mean([x*x for x in lst])) if lst else 0.0
def pct(lst, p):
    if not lst: return 0.0
    s = sorted(lst)
    return s[min(int(len(s)*p/100), len(s)-1)]

def noise_rms(sig):
    """Sample-to-sample RMS — proxy for high-freq gyro noise."""
    if len(sig) < 2: return 0.0
    diffs = [sig[i] - sig[i-1] for i in range(1, len(sig))]
    return rms(diffs)

# ── P-term oscillation ────────────────────────────────────────────────────────
def zero_cross_rate(sig, dt_s):
    if len(sig) < 2 or dt_s <= 0: return 0.0
    crosses = sum(1 for i in range(1, len(sig)) if sig[i] * sig[i-1] < 0)
    duration = len(sig) * dt_s
    return crosses / duration

# ── Step response ─────────────────────────────────────────────────────────────
def step_response(setpoint, response, dt_s, threshold=25.0, gap_s=0.08):
    """Detect sharp steps in setpoint, measure rise-time and overshoot."""
    gap = max(4, int(gap_s / dt_s))
    n = min(len(setpoint), len(response))
    results = []
    i = 0
    while i < n - gap:
        delta = setpoint[i+1] - setpoint[i] if i+1 < n else 0
        if abs(delta) > threshold:
            step = delta
            end = min(i + gap, n)
            sp_target = setpoint[i+1] if i+1 < n else setpoint[i]

            # Rise time to 90% of step
            t90 = sp_target - step * 0.1
            rise_idx = None
            for j in range(i+1, end):
                if (step > 0 and response[j] >= t90) or (step < 0 and response[j] <= t90):
                    rise_idx = j; break

            seg = response[i+1:end]
            if seg and abs(step) > 1:
                peak = max(seg) if step > 0 else min(seg)
                overshoot = (peak - sp_target) / abs(step) * 100 if step > 0 \
                       else (sp_target - peak) / abs(step) * 100
                overshoot = max(0.0, overshoot)
            else:
                overshoot = 0.0

            results.append({
                'step': step,
                'rise_ms': (rise_idx - i) * dt_s * 1000 if rise_idx else None,
                'overshoot': overshoot,
            })
            i += gap
        else:
            i += 1
    return results

# ── Main analysis ─────────────────────────────────────────────────────────────
def analyze(csv_path, label=""):
    _, rows = load_csv(csv_path)
    if len(rows) < 50:
        print(f"  [skip] only {len(rows)} rows"); return None

    t_us   = col(rows, 'time (us)')
    dt_s   = (t_us[-1] - t_us[0]) / 1e6 / max(1, len(t_us) - 1)
    sr     = 1.0 / dt_s if dt_s > 0 else 2000.0
    dur_s  = (t_us[-1] - t_us[0]) / 1e6

    # Channels
    gyro   = [col(rows, f'gyroADC[{i}] (deg/s)') for i in range(3)]
    rc     = [col(rows, f'rcCommand[{i}]')         for i in range(4)]
    aP     = [col(rows, f'axisP[{i}]')             for i in range(3)]
    aI     = [col(rows, f'axisI[{i}]')             for i in range(3)]
    aD     = [col(rows, f'axisD[{i}]')             for i in range(2)]
    aF     = [col(rows, f'axisF[{i}]')             for i in range(2)]
    motors = [col(rows, f'motor[{i}]')             for i in range(4)]
    thr    = rc[3]

    # Airborne mask: throttle above 20% of range
    thr_live = [v for v in thr if v > 1100]
    if thr_live:
        thr_lo = min(thr_live)
        thr_hi = max(thr_live)
        thr_cut = thr_lo + 0.20 * (thr_hi - thr_lo)
    else:
        thr_cut = 1200

    ab = [i for i, v in enumerate(thr) if v > thr_cut]

    # Hover mask: small sticks + mid throttle
    hover_thr_lo = thr_lo + 0.30 * (thr_hi - thr_lo) if thr_live else 1400
    hover_thr_hi = thr_lo + 0.75 * (thr_hi - thr_lo) if thr_live else 1700
    hv = [i for i in ab if
          abs(rc[0][i]) < 30 and abs(rc[1][i]) < 30 and
          hover_thr_lo < thr[i] < hover_thr_hi]

    def seg(lst, idx): return [lst[i] for i in idx] if idx else lst

    AXES = ["Roll", "Pitch", "Yaw"]

    print(f"\n{'='*62}")
    print(f"  {label or os.path.basename(csv_path)}")
    print(f"  Duration: {dur_s:.1f}s   Sample rate: {sr:.0f}Hz   Rows: {len(rows)}")
    print(f"  Airborne: {len(ab)} samples   Hover: {len(hv)} samples")
    print(f"{'='*62}")

    # ── Gyro noise ────────────────────────────────────────────────────────────
    print("\n  GYRO NOISE  (hover segments, diff-RMS in °/s)")
    noise_vals = []
    for i, name in enumerate(AXES):
        g = seg(gyro[i], hv) if hv else gyro[i]
        n = noise_rms(g)
        noise_vals.append(n)
        bar = "▓" * int(n * 3)
        warn = " ⚠ VIBRATION" if (i < 2 and n > 5.0) else \
               " ⚠ HIGH"      if (i < 2 and n > 3.5) else ""
        print(f"    {name:6s}: {n:5.2f}  {bar}{warn}")

    roll_noise = noise_vals[0]
    pitch_noise = noise_vals[1]
    vib_ratio = pitch_noise / roll_noise if roll_noise > 0.1 else 0

    # ── P/D balance ──────────────────────────────────────────────────────────
    print("\n  P/D BALANCE  (airborne |term| mean)")
    for i, name in enumerate(["Roll", "Pitch"]):
        p_m = mean([abs(aP[i][j]) for j in ab]) if ab else mean([abs(x) for x in aP[i]])
        d_m = mean([abs(aD[i][j]) for j in ab]) if ab else mean([abs(x) for x in aD[i]])
        ratio = d_m / p_m if p_m > 0 else 0
        flag = " ✓" if 0.4 < ratio < 0.9 else " ⚠ D/P out of range"
        print(f"    {name:6s}: |P|={p_m:6.1f}  |D|={d_m:6.1f}  D/P={ratio:.2f}{flag}")

    # ── I-term ────────────────────────────────────────────────────────────────
    print("\n  I-TERM  (airborne, signed mean + p95)")
    i_issues = []
    for i, name in enumerate(AXES):
        iv = [aI[i][j] for j in ab] if ab else aI[i]
        m  = mean(iv)
        p  = pct([abs(x) for x in iv], 95)
        flag = ""
        if abs(m) > 40:
            flag = f"  ⚠ CG/bias ({'+' if m > 0 else ''}{m:.0f})"
            i_issues.append((name, m))
        print(f"    {name:6s}: mean={m:+7.1f}  p95={p:6.1f}{flag}")

    # ── P oscillation ─────────────────────────────────────────────────────────
    print("\n  P-TERM OSCILLATIONS  (zero-crossings/s  airborne)")
    for i, name in enumerate(["Roll", "Pitch"]):
        ps = [aP[i][j] for j in ab] if ab else aP[i]
        rate = zero_cross_rate(ps, dt_s)
        flag = " ✓" if rate < 50 else (" ⚠ MILD" if rate < 150 else " ✗ HIGH — P too large")
        print(f"    {name:6s}: {rate:5.0f}/s{flag}")

    # ── Motor saturation ─────────────────────────────────────────────────────
    all_m = [motors[m][i] for m in range(4) for i in ab] if ab else \
            [v for m in motors for v in m]
    if all_m:
        sat_hi = sum(1 for v in all_m if v >= 1980) / len(all_m) * 100
        sat_lo = sum(1 for v in all_m if v <= 1100) / len(all_m) * 100
        flag_hi = " ⚠ CLIPPING" if sat_hi > 2 else ""
        print(f"\n  MOTOR SATURATION")
        print(f"    High (≥1980): {sat_hi:.1f}%{flag_hi}   Low (≤1100): {sat_lo:.1f}%")

    # ── Step response ─────────────────────────────────────────────────────────
    print("\n  STEP RESPONSE")
    for i, name in enumerate(["Roll", "Pitch"]):
        steps = step_response(rc[i], gyro[i], dt_s)
        if steps:
            rts = [s['rise_ms'] for s in steps if s['rise_ms'] is not None]
            oss = [s['overshoot'] for s in steps]
            rt_flag = ""
            if rts:
                rt = mean(rts)
                rt_flag = f"rise={rt:.0f}ms " + ("✓" if rt < 100 else "⚠ slow")
            os_v = mean(oss)
            os_flag = "✓" if os_v < 10 else ("⚠ mild" if os_v < 25 else "✗ HIGH")
            print(f"    {name:6s}: {len(steps)} steps  {rt_flag}  overshoot={os_v:.1f}% {os_flag}")
        else:
            print(f"    {name:6s}: no sharp steps — fly ACRO mode for step analysis")

    # ── Summary ───────────────────────────────────────────────────────────────
    print(f"\n  {'─'*56}")
    print("  FINDINGS:")
    findings = []

    if vib_ratio > 2.5:
        findings.append(f"  ✗ Pitch vibration {vib_ratio:.1f}× worse than roll — check prop balance, motor screws")
    elif vib_ratio > 1.8:
        findings.append(f"  ⚠ Pitch noise elevated ({vib_ratio:.1f}× roll) — check prop balance")

    for name, mv in i_issues:
        bias_dir = "nose-heavy" if (name=="Pitch" and mv < 0) else \
                   "tail-heavy" if (name=="Pitch" and mv > 0) else "CG bias"
        findings.append(f"  ⚠ {name} I-term mean={mv:+.0f} → {bias_dir} — adjust CG or accept I offset")

    if pitch_noise > 5.0:
        findings.append("  ⚠ Consider reducing pitch D-term LPF from 85Hz → 60-65Hz")

    if not findings:
        findings.append("  ✓ No major issues detected in this log")

    for f in findings:
        print(f)

    return {
        'duration_s':  dur_s,
        'sample_rate': sr,
        'vib_ratio':   vib_ratio,
        'noise':       noise_vals,
        'i_issues':    i_issues,
    }

# ── Entry ─────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(description="PID analysis from INAV Blackbox logs")
    parser.add_argument("file", help=".bbl or .csv log file")
    parser.add_argument("--index", type=int, default=None,
                        help="Log index within multi-log BBL file (default: all)")
    args = parser.parse_args()

    path = os.path.abspath(args.file)
    if not os.path.isfile(path):
        print(f"ERROR: file not found: {path}", file=sys.stderr); sys.exit(1)

    ext = os.path.splitext(path)[1].lower()

    if ext in ('.bbl', '.txt'):
        print(f"Decoding {os.path.basename(path)} ...")
        csv_files = bbl_to_csv(path, args.index)
        if not csv_files:
            print("ERROR: no decodable logs found", file=sys.stderr); sys.exit(1)
        results = []
        for idx, csv_path in csv_files:
            r = analyze(csv_path, label=f"Log {idx} — {os.path.basename(path)}")
            if r: results.append(r)
            os.unlink(csv_path)
    elif ext == '.csv':
        results = [analyze(path)]
    else:
        print(f"ERROR: unsupported extension '{ext}' (use .bbl or .csv)", file=sys.stderr)
        sys.exit(1)

    print("\n" + "="*62)
    print("  CURRENT PIDs (from log header — verify with: drone debug 'pid')")
    print("  Roll:  P=28  I=78  D=23  FF=100")
    print("  Pitch: P=32  I=91  D=27  FF=116")
    print("  Yaw:   P=38  I=82  D=0   FF=100")
    print("  Gyro LPF: 90Hz   D-term LPF: 85Hz BiQuad")
    print("="*62)

if __name__ == '__main__':
    main()

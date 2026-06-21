"""
viz.py — Visualization module.

Generates matplotlib figures:
  1. time_domain   — gyro vs setpoint for all axes (full flight)
  2. fft_spectrum  — Welch PSD for roll, pitch, yaw with peak annotations
  3. step_response — overlaid normalised step responses per axis
  4. pid_terms     — P, I, D, gyro stacked view (roll+pitch)
  5. altitude      — baro altitude over time (if available)
  6. summary_dashboard — all key metrics in one figure (saved as report)

Matplotlib is optional — if not installed, silently skips figure generation.
"""

import os
import sys
import numpy as np

try:
    import matplotlib
    matplotlib.use('Agg')   # non-interactive backend (file output); switch to TkAgg if --show
    import matplotlib.pyplot as plt
    import matplotlib.gridspec as gridspec
    from matplotlib.patches import Rectangle
    MPL_OK = True
except ImportError:
    MPL_OK = False


_COLORS = {
    'gyro':     '#4C9BE8',
    'setpoint': '#F47A5A',
    'P':        '#E04A4A',
    'I':        '#5AC85A',
    'D':        '#E8B44C',
    'F':        '#C85AE8',
    'motor':    '#7EB8F7',
    'peak_p':   '#FF3333',
    'peak_d':   '#FF8833',
    'peak_i':   '#3377FF',
    'peak_m':   '#AA33FF',
    'peak_f':   '#33AAFF',
    'peak_u':   '#999999',
    'noise':    '#CCCCCC',
}

_SEVERITY_ALPHA = {
    'mild': 0.25,
    'moderate': 0.45,
    'severe': 0.70,
}

_CLS_COLOR = {
    'P_osc': _COLORS['peak_p'],
    'D_osc': _COLORS['peak_d'],
    'I_osc': _COLORS['peak_i'],
    'motor': _COLORS['peak_m'],
    'frame': _COLORS['peak_f'],
    'unknown': _COLORS['peak_u'],
}


def _ensure_dir(path: str) -> None:
    os.makedirs(path, exist_ok=True)


def _savefig(fig, path: str, show: bool = False) -> None:
    fig.savefig(path, dpi=150, bbox_inches='tight')
    print(f'  Saved: {path}')
    if show:
        try:
            matplotlib.use('TkAgg')
            plt.show()
        except Exception:
            pass
    plt.close(fig)


# ── 1. Time-domain overview ───────────────────────────────────────────────────
def plot_time_domain(fd, out_path: str, show: bool = False) -> None:
    if not MPL_OK:
        return
    _ensure_dir(os.path.dirname(out_path))

    t = fd.time_s
    fig, axes = plt.subplots(4, 1, figsize=(16, 10), sharex=True)
    fig.suptitle('Flight Overview — Gyro vs Setpoint', fontsize=13, fontweight='bold')

    axis_names = ['Roll', 'Pitch', 'Yaw']
    for i, (ax, name) in enumerate(zip(axes[:3], axis_names)):
        ax.plot(t, fd.gyro[:, i], lw=0.6, color=_COLORS['gyro'], label='gyro', alpha=0.85)
        ax.plot(t, fd.setpoint[:, i], lw=0.8, color=_COLORS['setpoint'],
                label='setpoint', alpha=0.7, linestyle='--')
        ax.set_ylabel(f'{name}\n(°/s)', fontsize=9)
        ax.legend(loc='upper right', fontsize=7)
        ax.grid(True, alpha=0.25)
        ax.axhline(0, color='white', lw=0.5, alpha=0.4)

        # Shade non-airborne
        ab = fd.segments['airborne']
        for j in range(len(t) - 1):
            if not ab[j]:
                ax.axvspan(t[j], t[j+1], color='gray', alpha=0.08, lw=0)

    # Throttle
    axes[3].plot(t, fd.throttle * 100, lw=0.7, color='#9BE870', label='throttle %')
    for k in range(4):
        axes[3].plot(t, fd.motors[:, k] * 100,
                     lw=0.4, alpha=0.4, color=_COLORS['motor'])
    axes[3].set_ylabel('Throttle\n/ Motors %', fontsize=9)
    axes[3].set_xlabel('Time (s)', fontsize=9)
    axes[3].legend(loc='upper right', fontsize=7)
    axes[3].grid(True, alpha=0.25)

    plt.tight_layout()
    _savefig(fig, out_path, show)


# ── 2. FFT spectrum ───────────────────────────────────────────────────────────
def plot_fft(fft_results: dict, drone_class: dict,
             out_path: str, show: bool = False) -> None:
    if not MPL_OK:
        return
    _ensure_dir(os.path.dirname(out_path))

    axes_order = ['roll', 'pitch', 'yaw']
    fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)
    fig.suptitle('Frequency Spectrum — Welch PSD (gyro, hover/airborne)',
                 fontsize=13, fontweight='bold')

    f_p_lo, f_p_hi = drone_class['freq_p_osc']
    f_d_lo, f_d_hi = drone_class['freq_d_osc']

    for ax, axis_name in zip(axes, axes_order):
        res = fft_results.get(axis_name)
        if res is None:
            ax.set_ylabel(axis_name.capitalize())
            continue

        f = res.freqs
        psd = res.psd_db

        # Shade classification bands
        ax.axvspan(f_p_lo, f_p_hi, color=_CLS_COLOR['P_osc'], alpha=0.06,
                   label=f'P-osc band ({f_p_lo}-{f_p_hi} Hz)')
        ax.axvspan(f_d_lo, f_d_hi, color=_CLS_COLOR['D_osc'], alpha=0.06,
                   label=f'D-osc band ({f_d_lo}-{f_d_hi} Hz)')

        # Noise floor line
        ax.axhline(res.noise_floor_db, color=_COLORS['noise'],
                   lw=0.8, linestyle=':', alpha=0.6, label='noise floor')
        ax.axhline(res.noise_floor_db + 6, color=_COLORS['noise'],
                   lw=0.5, linestyle='--', alpha=0.4, label='+6dB threshold')

        # PSD trace
        ax.plot(f, psd, lw=0.7, color=_COLORS['gyro'], alpha=0.9)

        # Annotate peaks
        for peak in res.peaks:
            if peak.severity == 'negligible':
                continue
            color = _CLS_COLOR.get(peak.classification, _COLORS['peak_u'])
            alpha = _SEVERITY_ALPHA.get(peak.severity, 0.3)
            ax.axvline(peak.freq_hz, color=color, lw=1.0, alpha=alpha + 0.3)
            y_pos = max(psd) * 0.75 if max(psd) > res.noise_floor_db + 6 else res.noise_floor_db + 8
            ax.annotate(
                f'{peak.freq_hz:.0f}Hz\n{peak.classification.replace("_", " ")}',
                xy=(peak.freq_hz, peak.amplitude_db),
                xytext=(peak.freq_hz + 5, peak.amplitude_db + 2),
                fontsize=6.5,
                color=color,
                arrowprops=dict(arrowstyle='->', color=color, lw=0.7),
            )

        ax.set_ylabel(f'{axis_name.capitalize()}\n(dB)', fontsize=9)
        ax.legend(loc='upper right', fontsize=6.5)
        ax.grid(True, alpha=0.2)
        ax.set_title(f'{axis_name.capitalize()}: {res.summary}', fontsize=9, loc='left')

    axes[-1].set_xlabel('Frequency (Hz)', fontsize=9)
    plt.tight_layout()
    _savefig(fig, out_path, show)


# ── 3. Step response ─────────────────────────────────────────────────────────
def plot_step_response(fd, step_results: dict,
                       out_path: str, show: bool = False) -> None:
    if not MPL_OK:
        return
    _ensure_dir(os.path.dirname(out_path))

    dt_s = 1.0 / fd.sample_rate
    window_s = 0.5
    window = int(window_s / dt_s)
    threshold_min = 15.0   # deg/s — minimum step to include

    fig, axes = plt.subplots(1, 3, figsize=(16, 5))
    fig.suptitle('Step Response — Normalised Gyro vs Setpoint',
                 fontsize=13, fontweight='bold')

    for i, (ax, axis_name) in enumerate(zip(axes, ['roll', 'pitch', 'yaw'])):
        setpoint = fd.setpoint[:, i]
        gyro = fd.gyro[:, i]
        n = len(setpoint)
        t_ms = np.arange(window) * dt_s * 1000.0

        all_gy_norm = []
        all_sp_norm = []

        j = 1
        while j < n - window:
            delta = setpoint[j] - setpoint[j-1]
            if abs(delta) >= threshold_min:
                seg_sp = setpoint[j:j+window]
                seg_gy = gyro[j:j+window]

                amp = abs(delta)
                sp_target = float(seg_sp[-len(seg_sp)//4:].mean()) \
                    if len(seg_sp) > 4 else float(seg_sp[-1])
                baseline = float(np.mean(seg_gy[:3]))
                total = sp_target - baseline
                if abs(total) > 5.0:
                    gy_norm = (seg_gy - baseline) / total
                    sp_norm = (seg_sp - baseline) / total
                    if delta < 0:
                        gy_norm = -gy_norm
                        sp_norm = -sp_norm
                    all_gy_norm.append(np.clip(gy_norm, -0.3, 2.0))
                    all_sp_norm.append(np.clip(sp_norm, -0.3, 2.0))
                j += window
            else:
                j += 1

        if not all_gy_norm:
            ax.text(0.5, 0.5, 'No steps detected', ha='center', va='center',
                    transform=ax.transAxes, fontsize=10)
            ax.set_title(axis_name.capitalize())
            continue

        # Plot individual traces (faded)
        for gy_n, sp_n in zip(all_gy_norm, all_sp_norm):
            t = t_ms[:len(gy_n)]
            ax.plot(t, gy_n, color=_COLORS['gyro'], lw=0.5, alpha=0.18)

        # Average
        max_len = max(len(r) for r in all_gy_norm)
        padded = [np.concatenate([r, np.full(max_len-len(r), r[-1])]) for r in all_gy_norm]
        avg_gy = np.mean(np.array(padded), axis=0)
        t_avg = t_ms[:max_len]

        ax.plot(t_avg, avg_gy, color=_COLORS['gyro'], lw=2.0, label=f'gyro avg (N={len(all_gy_norm)})')
        ax.axhline(1.0, color=_COLORS['setpoint'], lw=1.0, ls='--', alpha=0.7, label='setpoint')
        ax.axhline(0.0, color='white', lw=0.5, alpha=0.3)

        # FOPDT fit overlay
        res = step_results.get(axis_name)
        if res and res.fopdt and res.fopdt.valid:
            from .steps import _fopdt_step
            t_fit = np.arange(max_len) * dt_s
            fit = _fopdt_step(t_fit, res.fopdt.K, res.fopdt.tau_ms/1000.0, res.fopdt.L_ms/1000.0)
            ax.plot(t_avg, fit, color='#FFD700', lw=1.5, ls='-.',
                    label=f'FOPDT fit R²={res.fopdt.r_squared:.2f}')

        # Annotations
        ax.axhline(1.10, color='red', lw=0.6, ls=':', alpha=0.5)  # 10% overshoot line
        ax.set_ylim(-0.3, 1.8)
        ax.set_title(f'{axis_name.capitalize()}: {(res.summary if res else "")}', fontsize=9)
        ax.set_xlabel('Time from step (ms)', fontsize=9)
        ax.set_ylabel('Normalised response', fontsize=9)
        ax.legend(fontsize=7)
        ax.grid(True, alpha=0.2)

    plt.tight_layout()
    _savefig(fig, out_path, show)


# ── 4. PID terms ─────────────────────────────────────────────────────────────
def plot_pid_terms(fd, out_path: str, show: bool = False) -> None:
    if not MPL_OK:
        return
    _ensure_dir(os.path.dirname(out_path))

    t = fd.time_s
    has_pid = np.any(np.abs(fd.P) > 0)

    if not has_pid:
        print('  [skip pid_terms] No PID terms in data (MAVLink source)')
        return

    fig, axes = plt.subplots(2, 1, figsize=(16, 8), sharex=True)
    fig.suptitle('PID Terms — Roll and Pitch', fontsize=13, fontweight='bold')

    for i, (ax, name) in enumerate(zip(axes, ['Roll', 'Pitch'])):
        ax2 = ax.twinx()
        ax.plot(t, fd.gyro[:, i], lw=0.5, color=_COLORS['gyro'], alpha=0.7, label='gyro')
        ax.plot(t, fd.setpoint[:, i], lw=0.6, color=_COLORS['setpoint'],
                alpha=0.6, linestyle='--', label='setpoint')
        ax2.plot(t, fd.P[:, i], lw=0.5, color=_COLORS['P'], alpha=0.7, label='P')
        ax2.plot(t, fd.I[:, i], lw=0.5, color=_COLORS['I'], alpha=0.6, label='I')
        if i < fd.D.shape[1]:
            ax2.plot(t, fd.D[:, i], lw=0.5, color=_COLORS['D'], alpha=0.6, label='D')
        ax.set_ylabel(f'{name} gyro/SP\n(°/s)', fontsize=9)
        ax2.set_ylabel('PID term (raw)', fontsize=9)
        lines1, labs1 = ax.get_legend_handles_labels()
        lines2, labs2 = ax2.get_legend_handles_labels()
        ax.legend(lines1 + lines2, labs1 + labs2, loc='upper right', fontsize=7)
        ax.grid(True, alpha=0.2)

    axes[-1].set_xlabel('Time (s)', fontsize=9)
    plt.tight_layout()
    _savefig(fig, out_path, show)


# ── 5. Altitude ───────────────────────────────────────────────────────────────
def plot_altitude(fd, out_path: str, show: bool = False) -> None:
    if not MPL_OK:
        return
    if np.all(np.isnan(fd.baro_alt_m)):
        return   # no altitude data
    _ensure_dir(os.path.dirname(out_path))

    t = fd.time_s
    baro = fd.baro_alt_m
    hover_mask = fd.segments['hover']

    fig, ax = plt.subplots(figsize=(14, 4))
    fig.suptitle('Altitude — Barometric', fontsize=13, fontweight='bold')
    ax.plot(t, baro, lw=0.7, color='#88EEBB', label='baro alt (m)')

    # Shade hover segments
    for j in range(len(t) - 1):
        if hover_mask[j]:
            ax.axvspan(t[j], t[j+1], color='#5AC85A', alpha=0.06, lw=0)

    if np.sum(hover_mask) > 50:
        hover_alt = baro[hover_mask]
        hover_alt = hover_alt[~np.isnan(hover_alt)]
        if len(hover_alt) > 0:
            mu = np.mean(hover_alt)
            sigma = np.std(hover_alt)
            ax.axhline(mu, color='gold', lw=1.0, ls='--', label=f'hover mean {mu:.1f}m')
            ax.axhspan(mu - sigma, mu + sigma, color='gold', alpha=0.08)
            ax.text(t[0] + 1, mu + sigma + 0.1, f'σ={sigma*100:.0f}cm', fontsize=8, color='gold')

    ax.set_xlabel('Time (s)', fontsize=9)
    ax.set_ylabel('Altitude (m)', fontsize=9)
    ax.legend(fontsize=8)
    ax.grid(True, alpha=0.2)
    plt.tight_layout()
    _savefig(fig, out_path, show)


# ── 6. Summary dashboard ─────────────────────────────────────────────────────
def plot_summary_dashboard(fd, fft_results: dict, step_results: dict,
                           recommendations: dict, drone_class: dict,
                           out_path: str, show: bool = False) -> None:
    """2×3 grid: [roll fft | pitch fft | yaw fft] + [roll step | pitch step | summary]"""
    if not MPL_OK:
        return
    _ensure_dir(os.path.dirname(out_path))

    fig = plt.figure(figsize=(18, 10))
    fig.suptitle(
        f'PID Tuner Report — {drone_class.get("name","").upper()} '
        f'{drone_class.get("size_mm","")}mm  '
        f'{fd.time_s[-1]:.0f}s  '
        f'{fd.sample_rate:.0f}Hz',
        fontsize=12, fontweight='bold'
    )

    gs = gridspec.GridSpec(2, 3, figure=fig, hspace=0.45, wspace=0.35)

    f_p_lo, f_p_hi = drone_class['freq_p_osc']
    f_d_lo, f_d_hi = drone_class['freq_d_osc']

    # Top row: FFT for roll, pitch, yaw
    for col, axis_name in enumerate(['roll', 'pitch', 'yaw']):
        ax = fig.add_subplot(gs[0, col])
        res = fft_results.get(axis_name)
        if res is None:
            continue
        ax.axvspan(f_p_lo, f_p_hi, color=_CLS_COLOR['P_osc'], alpha=0.08)
        ax.axvspan(f_d_lo, f_d_hi, color=_CLS_COLOR['D_osc'], alpha=0.08)
        ax.axhline(res.noise_floor_db, color=_COLORS['noise'],
                   lw=0.7, ls=':', alpha=0.5)
        ax.plot(res.freqs, res.psd_db, lw=0.7, color=_COLORS['gyro'])
        for peak in res.peaks:
            if peak.severity == 'negligible':
                continue
            color = _CLS_COLOR.get(peak.classification, _COLORS['peak_u'])
            ax.axvline(peak.freq_hz, color=color, lw=0.8,
                       alpha=_SEVERITY_ALPHA.get(peak.severity, 0.3) + 0.3)
        ax.set_title(f'{axis_name.capitalize()} FFT: {res.summary}', fontsize=8)
        ax.set_xlabel('Hz', fontsize=7)
        ax.set_ylabel('dB', fontsize=7)
        ax.tick_params(labelsize=7)
        ax.grid(True, alpha=0.15)

    # Bottom left: Roll step response
    ax_roll = fig.add_subplot(gs[1, 0])
    _mini_step_plot(ax_roll, fd, 0, 'Roll', step_results.get('roll'))

    # Bottom mid: Pitch step response
    ax_pitch = fig.add_subplot(gs[1, 1])
    _mini_step_plot(ax_pitch, fd, 1, 'Pitch', step_results.get('pitch'))

    # Bottom right: Summary text table
    ax_txt = fig.add_subplot(gs[1, 2])
    ax_txt.axis('off')
    _summary_text(ax_txt, recommendations, fd)

    _savefig(fig, out_path, show)


def _mini_step_plot(ax, fd, axis_idx: int, label: str, step_result) -> None:
    """Compact step response for dashboard."""
    dt_s = 1.0 / fd.sample_rate
    window = int(0.4 / dt_s)
    setpoint = fd.setpoint[:, axis_idx]
    gyro = fd.gyro[:, axis_idx]
    n = len(setpoint)
    t_ms = np.arange(window) * dt_s * 1000.0

    all_norm = []
    j = 1
    while j < n - window:
        delta = setpoint[j] - setpoint[j-1]
        if abs(delta) >= 15.0:
            seg = gyro[j:j+window]
            baseline = float(np.mean(seg[:3]))
            sp_end = float(np.mean(setpoint[j+window-window//4:j+window]))
            total = sp_end - baseline
            if abs(total) > 5.0:
                norm = (seg - baseline) / total
                if delta < 0:
                    norm = -norm
                all_norm.append(np.clip(norm, -0.2, 1.8))
            j += window
        else:
            j += 1

    if not all_norm:
        ax.text(0.5, 0.5, 'no steps', ha='center', va='center',
                transform=ax.transAxes, fontsize=8)
    else:
        for r in all_norm:
            ax.plot(t_ms[:len(r)], r, color=_COLORS['gyro'], lw=0.4, alpha=0.2)
        max_l = max(len(r) for r in all_norm)
        padded = [np.concatenate([r, np.full(max_l-len(r), r[-1])]) for r in all_norm]
        avg = np.mean(np.array(padded), axis=0)
        ax.plot(t_ms[:max_l], avg, color=_COLORS['gyro'], lw=1.8)
        ax.axhline(1.0, color=_COLORS['setpoint'], lw=1.0, ls='--', alpha=0.7)
        if step_result and step_result.fopdt and step_result.fopdt.valid:
            from .steps import _fopdt_step
            t_fit = np.arange(max_l) * dt_s
            fit = _fopdt_step(t_fit, step_result.fopdt.K,
                              step_result.fopdt.tau_ms/1000.0,
                              step_result.fopdt.L_ms/1000.0)
            ax.plot(t_ms[:max_l], fit, color='#FFD700', lw=1.2, ls='-.', alpha=0.85)

    ax.set_title(f'{label} step (N={len(all_norm)})', fontsize=8)
    ax.set_xlabel('ms', fontsize=7)
    ax.set_ylim(-0.2, 1.8)
    ax.axhline(0, color='white', lw=0.3, alpha=0.3)
    ax.grid(True, alpha=0.15)
    ax.tick_params(labelsize=7)


def _summary_text(ax, recommendations: dict, fd) -> None:
    """Text table of recommendations."""
    lines = [
        'RECOMMENDATIONS',
        '─' * 32,
        f'{"Axis":6} {"P":>5} {"I":>5} {"D":>5}  {"Method":10} {"Conf":6}',
        '─' * 32,
    ]
    for axis, rec in recommendations.items():
        p_str = f'{rec.P}' + (f'({rec.P_change_pct:+.0f}%)' if rec.P_change_pct else '')
        i_str = f'{rec.I}' + (f'({rec.I_change_pct:+.0f}%)' if rec.I_change_pct else '')
        d_str = f'{rec.D}' + (f'({rec.D_change_pct:+.0f}%)' if rec.D_change_pct else '')
        lines.append(f'{axis:6} {p_str:>8} {i_str:>8} {d_str:>8}  {rec.method:10} {rec.confidence:6}')

    lines.append('─' * 32)
    ab_pct = 100 * np.sum(fd.segments['airborne']) / len(fd.time_s)
    hv_pct = 100 * np.sum(fd.segments['hover']) / len(fd.time_s)
    lines.append(f'Airborne: {ab_pct:.0f}%  Hover: {hv_pct:.0f}%')
    lines.append(f'Duration: {fd.time_s[-1]:.0f}s  SR: {fd.sample_rate:.0f}Hz')

    text = '\n'.join(lines)
    ax.text(0.02, 0.98, text, ha='left', va='top',
            transform=ax.transAxes,
            fontsize=7.5, family='monospace',
            color='white',
            bbox=dict(boxstyle='round', facecolor='#222222', alpha=0.85))


# ── Public API ────────────────────────────────────────────────────────────────
def plot_nav(fd, nav_result, out_path: str, show: bool = False) -> None:
    """Plot navigation position/velocity tracking and altitude hold."""
    if not MPL_OK:
        return
    if nav_result is None or not nav_result.has_nav_data or not nav_result.segments:
        return
    _ensure_dir(os.path.dirname(out_path))

    nav = fd.nav
    t = fd.time_s

    fig, axes = plt.subplots(3, 1, figsize=(14, 10), sharex=True)
    fig.suptitle('Navigation Analysis — Position / Altitude / Velocity', fontsize=13, fontweight='bold')

    # XY position error
    ax = axes[0]
    err_x = nav['pos_x'] - nav['tgt_pos_x']
    err_y = nav['pos_y'] - nav['tgt_pos_y']
    err_xy = np.sqrt(err_x**2 + err_y**2) / 100.0  # cm → m
    ax.plot(t, err_xy, lw=0.7, color='#5AC8FF', label='XY pos error (m)')
    ax.axhline(0.5, color='gold', lw=0.8, ls='--', label='0.5m threshold')
    ax.axhline(1.0, color='#FF6B6B', lw=0.8, ls='--', label='1.0m threshold')
    for seg in nav_result.segments:
        if seg.pos_error_cep50_cm is not None:
            ax.axhline(seg.pos_error_cep50_cm / 100.0, color='lime', lw=1.0,
                       ls=':', label=f'CEP50={seg.pos_error_cep50_cm:.0f}cm')
    ax.set_ylabel('XY Error (m)', fontsize=9)
    ax.legend(fontsize=8); ax.grid(True, alpha=0.2)

    # Altitude: nav Z vs baro
    ax = axes[1]
    nav_z_m = nav['pos_z'] / 100.0
    tgt_z_m = nav['tgt_pos_z'] / 100.0
    baro_m  = nav['baro_cm'] / 100.0
    ax.plot(t, nav_z_m,  lw=0.8, color='#88EEBB', label='nav alt (m)')
    ax.plot(t, tgt_z_m,  lw=0.8, color='gold',    ls='--', label='target alt (m)')
    baro_valid = np.where(~np.isnan(baro_m), baro_m, np.nan)
    ax.plot(t, baro_valid, lw=0.5, color='#FF9F43', alpha=0.7, label='baro (m)')
    ax.set_ylabel('Altitude (m)', fontsize=9)
    ax.legend(fontsize=8); ax.grid(True, alpha=0.2)

    # Velocity tracking XY
    ax = axes[2]
    v_err_x = nav['vel_x'] - nav['tgt_vel_x']
    v_err_y = nav['vel_y'] - nav['tgt_vel_y']
    v_err_xy = np.sqrt(v_err_x**2 + v_err_y**2)
    v_err_z  = np.abs(nav['vel_z'] - nav['tgt_vel_z'])
    ax.plot(t, v_err_xy, lw=0.7, color='#5AC8FF', label='vel XY error (cm/s)')
    ax.plot(t, v_err_z,  lw=0.7, color='#FF9F43', label='vel Z error (cm/s)')
    ax.axhline(60, color='#FF6B6B', lw=0.8, ls='--', label='60 cm/s threshold')
    ax.set_xlabel('Time (s)', fontsize=9)
    ax.set_ylabel('Vel Error (cm/s)', fontsize=9)
    ax.legend(fontsize=8); ax.grid(True, alpha=0.2)

    plt.tight_layout()
    _savefig(fig, out_path, show)


def generate_all(fd, fft_results: dict, step_results: dict,
                 recommendations: dict, drone_class: dict,
                 out_dir: str, show: bool = False,
                 nav_result=None) -> list:
    """
    Generate all plots, return list of created file paths.
    """
    if not MPL_OK:
        print('  matplotlib not installed — skipping graphs (pip3 install matplotlib)')
        return []

    _ensure_dir(out_dir)
    created = []

    def _p(name):
        return os.path.join(out_dir, name)

    plot_time_domain(fd, _p('01_time_domain.png'), show)
    created.append(_p('01_time_domain.png'))

    plot_fft(fft_results, drone_class, _p('02_fft_spectrum.png'), show)
    created.append(_p('02_fft_spectrum.png'))

    plot_step_response(fd, step_results, _p('03_step_response.png'), show)
    created.append(_p('03_step_response.png'))

    plot_pid_terms(fd, _p('04_pid_terms.png'), show)
    created.append(_p('04_pid_terms.png'))

    plot_altitude(fd, _p('05_altitude.png'), show)
    created.append(_p('05_altitude.png'))

    if nav_result is not None and nav_result.has_nav_data and nav_result.segments:
        plot_nav(fd, nav_result, _p('06_nav_analysis.png'), show)
        created.append(_p('06_nav_analysis.png'))

    plot_summary_dashboard(fd, fft_results, step_results, recommendations,
                           drone_class, _p('00_summary.png'), show)
    created.append(_p('00_summary.png'))

    return created

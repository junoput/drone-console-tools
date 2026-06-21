"""
steps.py — Step response detection and analysis.

Two layers:
1. Simple metrics: rise time, overshoot, settling time, RMSE
   (same approach as drone_pid.py but more complete)

2. FOPDT model fit (scipy.optimize.curve_fit) when enough steps exist:
   G(s) = K * exp(-L*s) / (tau*s + 1)
   Parameters K, tau, L are used by pid_calculator.py for SIMC tuning.

See ALGORITHMS.md §4 for full documentation.
"""

from dataclasses import dataclass, field
from typing import List, Optional
import numpy as np

try:
    from scipy.optimize import curve_fit
    SCIPY_OK = True
except ImportError:
    SCIPY_OK = False


# ── Data types ────────────────────────────────────────────────────────────────
@dataclass
class StepMetrics:
    """Metrics for a single detected step."""
    amplitude_dps: float        # setpoint change magnitude (deg/s)
    direction: int              # +1 or -1
    rise_time_ms: Optional[float]   # 10%→90% rise (ms)
    overshoot_pct: float        # % above setpoint target
    settle_time_ms: Optional[float] # last time |error| > 5% * amplitude (ms)
    rmse_dps: float             # RMSE of gyro vs setpoint over settle window
    steady_error_dps: float     # mean error over last 20% of window


@dataclass
class FOPDTResult:
    """First Order Plus Dead Time model fit result."""
    K: float         # process gain (dimensionless)
    tau_ms: float    # time constant (ms)
    L_ms: float      # dead time / apparent delay (ms)
    r_squared: float # goodness of fit (0..1)
    n_steps: int     # number of steps averaged
    valid: bool      # True if fit meets quality threshold


@dataclass
class StepResult:
    """Full step response analysis for one axis."""
    axis_name: str
    n_steps: int
    steps: List[StepMetrics] = field(default_factory=list)
    mean_rise_ms: Optional[float] = None
    mean_overshoot_pct: float = 0.0
    mean_settle_ms: Optional[float] = None
    mean_rmse_dps: float = 0.0
    fopdt: Optional[FOPDTResult] = None
    diagnosis: str = ''
    summary: str = ''


# ── FOPDT model ───────────────────────────────────────────────────────────────
def _fopdt_step(t: np.ndarray, K: float, tau: float, L: float) -> np.ndarray:
    """
    Unit step response of FOPDT plant:
       y(t) = K * (1 - exp(-(t-L)/tau))  for t > L
       y(t) = 0                           for t <= L
    t, tau, L in same units (seconds).
    """
    y = np.zeros_like(t, dtype=float)
    mask = t > L
    y[mask] = K * (1.0 - np.exp(-(t[mask] - L) / tau))
    return y


def _fit_fopdt(t_norm: np.ndarray, resp_norm: np.ndarray) -> FOPDTResult:
    """
    Fit FOPDT model to normalised step response.

    t_norm   : time from step start (seconds), starting at 0
    resp_norm: response normalised to [0..1] relative to step amplitude
    """
    if not SCIPY_OK:
        return FOPDTResult(K=1.0, tau_ms=100.0, L_ms=15.0, r_squared=0.0,
                           n_steps=0, valid=False)

    # Initial guess
    # Estimate dead time: time to 10% of final
    try:
        idx_l = np.where(resp_norm > 0.10)[0]
        L0 = float(t_norm[idx_l[0]]) if len(idx_l) > 0 else 0.015
    except Exception:
        L0 = 0.015

    # Estimate tau: time from L to 63% of final
    try:
        idx_tau = np.where(resp_norm > 0.63)[0]
        tau0 = float(t_norm[idx_tau[0]]) - L0 if len(idx_tau) > 0 else 0.080
        tau0 = max(0.005, tau0)
    except Exception:
        tau0 = 0.080

    # Final gain
    K0 = float(np.mean(resp_norm[-len(resp_norm)//4:])) if len(resp_norm) > 4 else 1.0
    K0 = max(0.1, K0)

    p0 = [K0, tau0, max(0.001, L0)]
    bounds = ([0.05, 0.001, 0.001], [5.0, 1.0, 0.300])

    try:
        popt, pcov = curve_fit(_fopdt_step, t_norm, resp_norm,
                               p0=p0, bounds=bounds,
                               maxfev=5000, method='trf')
        K, tau, L = popt

        # R² goodness of fit
        y_pred = _fopdt_step(t_norm, K, tau, L)
        ss_res = np.sum((resp_norm - y_pred) ** 2)
        ss_tot = np.sum((resp_norm - np.mean(resp_norm)) ** 2)
        r2 = 1.0 - ss_res / (ss_tot + 1e-12)
        r2 = float(np.clip(r2, 0.0, 1.0))

        return FOPDTResult(
            K=float(K),
            tau_ms=float(tau) * 1000.0,
            L_ms=float(L) * 1000.0,
            r_squared=r2,
            n_steps=1,  # caller updates this
            valid=r2 > 0.75,
        )
    except Exception:
        return FOPDTResult(K=K0, tau_ms=tau0*1000.0, L_ms=L0*1000.0,
                           r_squared=0.0, n_steps=0, valid=False)


# ── Step detection ────────────────────────────────────────────────────────────
_WINDOW_S = 0.5   # analysis window after each step (seconds)
_SETTLE_PCT = 0.05  # settling threshold as fraction of step amplitude


def _extract_steps(setpoint: np.ndarray, gyro: np.ndarray,
                   dt_s: float, threshold_dps: float,
                   gap_s: float = 0.30) -> List[StepMetrics]:
    """
    Detect step inputs in setpoint and compute response metrics.

    Detection uses a 60ms forward-difference window so that INAV's RC-smoothed
    setpoint ramps (which change only ~2 deg/s per 1ms sample) are captured at
    their full amplitude.

    Parameters
    ----------
    setpoint, gyro : (N,) arrays in deg/s
    dt_s : sample period (seconds)
    threshold_dps : minimum setpoint change over det_w window to count as step
    gap_s : minimum time between step detections (avoids double-triggering)
    """
    n = len(setpoint)
    window = max(10, int(_WINDOW_S / dt_s))
    gap = max(4, int(gap_s / dt_s))
    det_w = max(1, int(_DET_WINDOW_S / dt_s))  # forward-difference window
    steps = []

    i = 1
    while i < n - window - det_w:
        # Windowed forward delta: setpoint change over next det_w samples
        delta = setpoint[min(i + det_w, n - 1)] - setpoint[i]
        if abs(delta) >= threshold_dps:
            # Step detected at i — setpoint ramps from setpoint[i] to setpoint[i+det_w]
            step_amp = delta
            pre_level = float(setpoint[i])
            target = float(setpoint[min(i + det_w, n - 1)])  # settled setpoint level

            # Reject micro-corrections: require minimum total setpoint amplitude.
            # Real stick flicks should move setpoint by ≥ 30 deg/s (absolute),
            # or ≥ 60% of p99 of the forward-delta distribution.
            min_amp = max(30.0, threshold_dps * 1.5)
            if abs(step_amp) < min_amp:
                i += 1
                continue

            # Truncate window at stick release: first point after det_w where
            # setpoint returns more than 60% of the way back to pre-level.
            reversal_thresh = target - step_amp * 0.60
            effective_window = window
            sp_look = setpoint[i + det_w: i + window]
            for k, sp_k in enumerate(sp_look):
                if step_amp > 0 and sp_k < reversal_thresh:
                    effective_window = det_w + k
                    break
                elif step_amp < 0 and sp_k > reversal_thresh:
                    effective_window = det_w + k
                    break
            effective_window = max(effective_window, det_w + 5)

            seg_sp = setpoint[i:i + effective_window]
            seg_gy = gyro[i:i + effective_window]
            t_seg = np.arange(len(seg_sp)) * dt_s

            # Rise time: 10% to 90% of step amplitude
            pct10 = target - step_amp * 0.90 if step_amp > 0 else target - step_amp * 0.10
            pct90 = target - step_amp * 0.10 if step_amp > 0 else target - step_amp * 0.90

            rise_start = None
            rise_end = None
            for j in range(len(seg_gy)):
                if step_amp > 0:
                    if rise_start is None and seg_gy[j] >= pct10:
                        rise_start = j
                    if rise_start is not None and seg_gy[j] >= pct90:
                        rise_end = j
                        break
                else:
                    if rise_start is None and seg_gy[j] <= pct10:
                        rise_start = j
                    if rise_start is not None and seg_gy[j] <= pct90:
                        rise_end = j
                        break

            rise_ms = None
            if rise_start is not None and rise_end is not None and rise_end > rise_start:
                rise_ms = (rise_end - rise_start) * dt_s * 1000.0

            # Overshoot
            if step_amp > 0:
                peak = float(np.max(seg_gy))
            else:
                peak = float(np.min(seg_gy))
            overshoot_pct = max(0.0, (peak - target) / abs(step_amp) * 100.0) \
                if step_amp > 0 else max(0.0, (target - peak) / abs(step_amp) * 100.0)

            # Settling time: last sample where |error| > threshold
            error = seg_gy - target
            settle_threshold = abs(step_amp) * _SETTLE_PCT
            settle_idx = np.where(np.abs(error) > settle_threshold)[0]
            settle_ms = None
            if len(settle_idx) > 0:
                settle_ms = float(settle_idx[-1]) * dt_s * 1000.0

            # RMSE over full window
            rmse = float(np.sqrt(np.mean(error ** 2)))

            # Steady-state error (last 20% of window)
            tail_start = int(len(error) * 0.80)
            steady_error = float(np.mean(error[tail_start:]))

            steps.append(StepMetrics(
                amplitude_dps=float(abs(step_amp)),
                direction=1 if step_amp > 0 else -1,
                rise_time_ms=rise_ms,
                overshoot_pct=overshoot_pct,
                settle_time_ms=settle_ms,
                rmse_dps=rmse,
                steady_error_dps=steady_error,
            ))
            i += gap
        else:
            i += 1

    return steps


def _build_averaged_response(setpoint: np.ndarray, gyro: np.ndarray,
                              dt_s: float, threshold_dps: float,
                              gap_s: float = 0.15) -> Optional[tuple]:
    """
    Build an averaged normalised step response for FOPDT fitting.
    Returns (t_s, avg_response_norm) or None if no steps found.
    """
    n = len(setpoint)
    window = max(10, int(_WINDOW_S / dt_s))
    gap = max(4, int(gap_s / dt_s))
    responses = []

    det_w = max(1, int(_DET_WINDOW_S / dt_s))
    i = 1
    while i < n - window - det_w:
        delta = setpoint[min(i + det_w, n - 1)] - setpoint[i]
        if abs(delta) >= threshold_dps:
            seg_sp = setpoint[i:i + window]
            seg_gy = gyro[i:i + window]
            # Normalise to 0..1
            baseline = float(np.mean(seg_gy[:3])) if len(seg_gy) >= 3 else seg_gy[0]
            target = float(setpoint[min(i + det_w, n - 1)])
            total = target - baseline
            if abs(total) > 5.0:  # only if there's actual movement
                norm = (seg_gy - baseline) / total
                # Flip negative steps so they're all positive
                if delta < 0:
                    norm = -norm
                norm = np.clip(norm, -0.5, 2.0)
                responses.append(norm)
            i += gap
        else:
            i += 1

    if not responses:
        return None

    max_len = max(len(r) for r in responses)
    t = np.arange(max_len) * dt_s

    # Pad shorter responses with their last value
    padded = []
    for r in responses:
        if len(r) < max_len:
            r = np.concatenate([r, np.full(max_len - len(r), r[-1])])
        padded.append(r)

    avg = np.mean(np.array(padded), axis=0)
    return t, avg


# ── Main analysis ─────────────────────────────────────────────────────────────
_DET_WINDOW_S = 0.060   # 60ms forward-difference window for step detection
                        # Long enough to capture INAV's RC-smoothed setpoint ramp


def _auto_threshold(setpoint: np.ndarray, dt_s: float, ez_mode: bool) -> float:
    """
    Auto-select step threshold based on stick movement distribution.

    Uses a 60ms forward-difference so that slowly-ramped setpoints (INAV
    RC-smoothing applies ~50ms ramp even to sharp stick inputs) are captured
    at their full amplitude rather than the tiny per-sample change.

    In EZ/angle mode, steps are further smoothed; use a lower threshold.
    """
    det_w = max(1, int(_DET_WINDOW_S / dt_s))
    if len(setpoint) <= det_w:
        return 15.0
    dSP = np.abs(setpoint[det_w:] - setpoint[:-det_w])
    p75 = float(np.percentile(dSP, 75))
    p99 = float(np.percentile(dSP, 99))
    if ez_mode:
        return max(5.0, p75 * 1.5, min(p99 * 0.3, 30.0))
    return max(15.0, p75 * 2.0, min(p99 * 0.4, 120.0))


def analyze_axis(setpoint: np.ndarray, gyro: np.ndarray,
                 dt_s: float, axis_name: str,
                 ez_mode: bool = False) -> StepResult:
    """
    Analyze step response for one axis.

    Parameters
    ----------
    setpoint : (N,) deg/s setpoint array
    gyro : (N,) deg/s actual gyro array
    dt_s : sample period (seconds)
    axis_name : 'roll', 'pitch', or 'yaw'
    ez_mode : True if EZ/angle mode (smoothed sticks)
    """
    threshold = _auto_threshold(setpoint, dt_s, ez_mode)
    steps = _extract_steps(setpoint, gyro, dt_s, threshold)

    if not steps:
        return StepResult(
            axis_name=axis_name, n_steps=0,
            summary='no sharp steps detected — fly ACRO for step analysis',
            diagnosis='insufficient data',
        )

    # Aggregate metrics
    rises = [s.rise_time_ms for s in steps if s.rise_time_ms is not None]
    settles = [s.settle_time_ms for s in steps if s.settle_time_ms is not None]
    overshoots = [s.overshoot_pct for s in steps]
    rmses = [s.rmse_dps for s in steps]

    mean_rise = float(np.mean(rises)) if rises else None
    mean_settle = float(np.mean(settles)) if settles else None
    mean_os = float(np.mean(overshoots))
    mean_rmse = float(np.mean(rmses))

    # FOPDT fit
    fopdt = None
    avg_result = _build_averaged_response(setpoint, gyro, dt_s, threshold, gap_s=0.30)
    if avg_result is not None:
        t, avg_resp = avg_result
        fopdt = _fit_fopdt(t, avg_resp)
        fopdt.n_steps = len(steps)

    # Diagnosis
    diag_parts = []
    if ez_mode:
        diag_parts.append('EZ/angle mode (steps smoothed — rise times biased high)')

    if mean_rise is not None:
        if mean_rise > 200:
            diag_parts.append(f'rise time {mean_rise:.0f}ms — P likely too low')
        elif mean_rise < 30:
            diag_parts.append(f'rise time {mean_rise:.0f}ms — P possibly too high (check overshoot)')
        else:
            diag_parts.append(f'rise time {mean_rise:.0f}ms — OK')

    if mean_os > 25:
        diag_parts.append(f'overshoot {mean_os:.0f}% — P too high and/or D too low')
    elif mean_os > 15:
        diag_parts.append(f'overshoot {mean_os:.0f}% — slight P high')
    elif mean_os < 3 and (mean_rise or 0) > 100:
        diag_parts.append(f'overshoot {mean_os:.0f}% overdamped — can increase P slightly')

    # Check for oscillatory settling
    oscillatory = sum(1 for s in steps
                      if s.settle_time_ms is not None and s.settle_time_ms > 300
                      and s.overshoot_pct > 5)
    if oscillatory > len(steps) * 0.4:
        diag_parts.append('oscillatory settling — D too low and/or P too high')

    # Summary
    os_flag = '✓' if mean_os < 10 else ('⚠' if mean_os < 25 else '✗')
    rt_flag = '✓' if (mean_rise or 0) < 120 else '⚠'
    summary_parts = [f'{len(steps)} steps']
    if mean_rise is not None:
        summary_parts.append(f'rise={mean_rise:.0f}ms {rt_flag}')
    summary_parts.append(f'overshoot={mean_os:.1f}% {os_flag}')
    if mean_settle is not None:
        summary_parts.append(f'settle={mean_settle:.0f}ms')
    if fopdt and fopdt.valid:
        summary_parts.append(f'FOPDT R²={fopdt.r_squared:.2f}')

    return StepResult(
        axis_name=axis_name,
        n_steps=len(steps),
        steps=steps,
        mean_rise_ms=mean_rise,
        mean_overshoot_pct=mean_os,
        mean_settle_ms=mean_settle,
        mean_rmse_dps=mean_rmse,
        fopdt=fopdt,
        diagnosis=' | '.join(diag_parts) if diag_parts else 'nominal',
        summary='  '.join(summary_parts),
    )


def analyze_all(fd, ez_mode: bool = False) -> dict:
    """
    Run step response analysis on roll and pitch (yaw is optional).

    Parameters
    ----------
    fd : FlightData
    ez_mode : bool
        True if flying EZ/angle mode (adjusts thresholds).

    Returns
    -------
    dict with keys 'roll', 'pitch', 'yaw', each a StepResult.
    """
    dt_s = 1.0 / fd.sample_rate
    results = {}
    for i, name in enumerate(['roll', 'pitch', 'yaw']):
        results[name] = analyze_axis(
            fd.setpoint[:, i], fd.gyro[:, i],
            dt_s, name, ez_mode=ez_mode,
        )
    return results

"""
calc.py — PID calculation from flight data analysis.

Three methods, applied in order of confidence:
  A. SIMC    — from FOPDT model fit (requires clean step response data)
  B. Z-N     — from sustained oscillation frequency (requires FFT peak)
  C. Empirical — from noise/overshoot heuristics (fallback, directional)

See ALGORITHMS.md §5 for full algorithm documentation.
"""

from dataclasses import dataclass
from typing import Optional

import numpy as np


# ── INAV PID scale calibration ────────────────────────────────────────────────
# These map from SIMC continuous-time gains (Kp, Ki=Kp/Ti, Kd=Kp*Td) to
# INAV integer PID units.
# Calibrated empirically from reference drone (5" 450g):
#   INAV P=45 → Kp ≈ 0.30  → K_P_SCALE = 45/0.30 = 150
#   INAV I=90 → Ki ≈ 0.015 → K_I_SCALE = 90/0.015 = 6000  (Ki = Kp/Ti)
#   INAV D=35 → Kd ≈ 0.012 → K_D_SCALE = 35/0.012 = 2900  (Kd = Kp*Td)
# These are APPROXIMATE — the true scaling depends on INAV loop rate and
# gyro/setpoint units. Values produce correct order-of-magnitude results.

_K_P_SCALE = 150.0
_K_I_SCALE = 6000.0
_K_D_SCALE = 2900.0


# ── Data types ────────────────────────────────────────────────────────────────
@dataclass
class PIDRecommendation:
    """PID recommendation for one axis."""
    axis_name: str
    method: str           # 'SIMC', 'Z-N', 'empirical', 'none'
    confidence: str       # 'high', 'medium', 'low', 'none'
    confidence_pct: float # 0..100

    # Recommended values (INAV integer units)
    P: int
    I: int
    D: int
    CD: int               # cross-derivative (unchanged by default)

    # Current values (for comparison)
    P_cur: Optional[int] = None
    I_cur: Optional[int] = None
    D_cur: Optional[int] = None
    CD_cur: Optional[int] = None

    # Changes
    P_change_pct: Optional[float] = None
    I_change_pct: Optional[float] = None
    D_change_pct: Optional[float] = None

    reasoning: str = ''
    filter_note: str = ''   # Any notch/LPF filter suggestion

    def inav_commands(self, axis: str = None) -> list:
        """Generate INAV CLI set commands."""
        ax = axis or self.axis_name
        cmds = []
        cmds.append(f'set mc_p_{ax} = {self.P}')
        cmds.append(f'set mc_i_{ax} = {self.I}')
        if self.D > 0:
            cmds.append(f'set mc_d_{ax} = {self.D}')
        return cmds


# ── Method A: SIMC ────────────────────────────────────────────────────────────
def _simc(K: float, tau_s: float, L_s: float,
          tau_c_mult: float = 1.5) -> tuple:
    """
    Skogestad IMC tuning rules (SIMC).
    Returns (Kp, Ti_s, Td_s) in continuous-time units.

    tau_c_mult : aggressiveness (1=aggressive, 2=moderate, 3=conservative)
    """
    tau_c = tau_c_mult * max(L_s, 0.01)
    Kp = (1.0 / K) * (tau_s / (tau_c + L_s))
    Ti = min(tau_s, 4.0 * (tau_c + L_s))
    Td = L_s / 2.0
    return Kp, Ti, Td


def _simc_to_inav(Kp: float, Ti_s: float, Td_s: float) -> tuple:
    """Convert SIMC continuous-time gains to approximate INAV integer values."""
    P_inav = Kp * _K_P_SCALE
    Ki = Kp / Ti_s if Ti_s > 0 else 0.0
    I_inav = Ki * _K_I_SCALE
    Kd = Kp * Td_s
    D_inav = Kd * _K_D_SCALE
    return P_inav, I_inav, D_inav


# ── Method B: Ziegler-Nichols from oscillation ────────────────────────────────
def _zn_from_oscillation(f_osc_hz: float, current_P_inav: int,
                         gain_margin: float = 2.0) -> tuple:
    """
    Estimate Z-N PID from detected oscillation.

    Assumes current oscillation indicates the system is near the stability boundary.
    Ultimate gain Ku ≈ current P × gain_margin.

    Returns (P_inav, I_inav, D_inav) — apply 65% of Z-N result (less aggressive).
    """
    Tu = 1.0 / f_osc_hz   # oscillation period (s)
    Ku = current_P_inav * gain_margin

    # Standard Z-N PID
    Kp_zn = 0.60 * Ku
    Ti_zn = Tu / 2.0
    Td_zn = Tu / 8.0

    # Apply 65% derating (Z-N is deliberately aggressive)
    Kp = 0.65 * Kp_zn
    Ti = Ti_zn / 0.65   # longer Ti = less I action (safer)
    Td = Td_zn

    # Convert to INAV units (Z-N Kp is already in INAV P units approximately)
    P_inav = Kp
    Ki = Kp / (Ti * _K_P_SCALE)
    I_inav = Ki * _K_I_SCALE
    Kd = Kp * Td / _K_P_SCALE
    D_inav = Kd * _K_D_SCALE

    return P_inav, I_inav, D_inav


# ── Method C: Empirical heuristics ────────────────────────────────────────────
def _empirical(current: dict, fft_result, step_result,
               noise_rms: float, p_cross_rate: float) -> tuple:
    """
    Apply directional heuristics to current PID values.
    Returns (P, I, D) adjusted INAV integers and reasoning list.
    """
    P = float(current.get('P', 45))
    I = float(current.get('I', 90))
    D = float(current.get('D', 35))
    reasons = []

    # FFT-based D adjustment
    if fft_result:
        for peak in fft_result.peaks:
            if peak.classification == 'D_osc' and peak.severity in ('moderate', 'severe'):
                D *= 0.85
                reasons.append(f'D-osc at {peak.freq_hz:.0f}Hz → D −15%')
                break
            if peak.classification == 'P_osc' and peak.severity in ('moderate', 'severe'):
                P *= 0.85
                reasons.append(f'P-osc at {peak.freq_hz:.0f}Hz → P −15%')
                break

    # P oscillation from zero-crossing rate
    if p_cross_rate > 150:
        P *= 0.85
        reasons.append(f'P cross-rate {p_cross_rate:.0f}/s → P −15%')
    elif p_cross_rate > 80:
        P *= 0.92
        reasons.append(f'P cross-rate {p_cross_rate:.0f}/s → P −8%')

    # Step response adjustments
    if step_result and step_result.n_steps > 0:
        os_pct = step_result.mean_overshoot_pct
        rise_ms = step_result.mean_rise_ms or 0

        if os_pct > 25:
            P *= 0.88
            D *= 1.12
            reasons.append(f'overshoot {os_pct:.0f}% → P −12%, D +12%')
        elif os_pct > 15:
            P *= 0.92
            reasons.append(f'overshoot {os_pct:.0f}% → P −8%')
        elif os_pct < 3 and rise_ms > 180:
            P *= 1.12
            reasons.append(f'overdamped (rise={rise_ms:.0f}ms, os={os_pct:.0f}%) → P +12%')

        if rise_ms > 250:
            P *= 1.10
            reasons.append(f'slow rise {rise_ms:.0f}ms → P +10%')

    # Noise floor
    if noise_rms > 6.0:
        D *= 0.80
        reasons.append(f'high gyro noise {noise_rms:.1f}°/s → D −20%')
    elif noise_rms > 3.5:
        D *= 0.90
        reasons.append(f'elevated gyro noise {noise_rms:.1f}°/s → D −10%')

    return round(P), round(I), round(D), reasons


# ── Noise metrics (from drone_pid.py approach) ────────────────────────────────
def _noise_rms(gyro_axis: np.ndarray) -> float:
    """Sample-to-sample RMS — high-frequency noise proxy."""
    if len(gyro_axis) < 2:
        return 0.0
    return float(np.sqrt(np.mean(np.diff(gyro_axis) ** 2)))


def _p_cross_rate(P_term: np.ndarray, sample_rate: float) -> float:
    """Zero-crossing rate of P-term (Hz-like but per second)."""
    if len(P_term) < 2:
        return 0.0
    crosses = np.sum((P_term[1:] * P_term[:-1]) < 0)
    duration = len(P_term) / sample_rate
    return crosses / max(duration, 0.001)


# ── Main PID calculation ───────────────────────────────────────────────────────
def calculate(axis_name: str,
              fft_result,
              step_result,
              fd,
              drone_class: dict,
              current_pid: Optional[dict] = None,
              tau_c_mult: float = 1.5) -> PIDRecommendation:
    """
    Calculate PID recommendation for one axis.

    Parameters
    ----------
    axis_name : 'roll', 'pitch', or 'yaw'
    fft_result : FFTResult from fft.py
    step_result : StepResult from steps.py
    fd : FlightData
    drone_class : from scale.py
    current_pid : {'P': int, 'I': int, 'D': int, 'CD': int} if known
    tau_c_mult : SIMC aggressiveness (1.0=aggressive, 2.0=conservative)
    """
    from .scale import scale_pid_recommendation, _REFERENCE

    axis_idx = {'roll': 0, 'pitch': 1, 'yaw': 2}[axis_name]
    ref_pid = _REFERENCE['pid_ref'].get(axis_name, {'P': 45, 'I': 90, 'D': 35, 'CD': 100})

    cur = current_pid or {}
    P_cur = cur.get('P')
    I_cur = cur.get('I')
    D_cur = cur.get('D')
    CD_cur = cur.get('CD', 100)

    # Gyro/P-term for this axis from airborne segment
    ab_mask = fd.segments['airborne']
    if np.sum(ab_mask) < 10:
        ab_mask = np.ones(len(fd.time_s), dtype=bool)

    gyro_axis = fd.gyro[ab_mask, axis_idx]
    P_term = fd.P[ab_mask, axis_idx]

    noise = _noise_rms(gyro_axis)
    cross_rate = _p_cross_rate(P_term, fd.sample_rate)

    method = 'none'
    confidence = 'none'
    confidence_pct = 0.0
    reasoning_parts = []
    filter_note = ''
    P_new = P_cur or ref_pid['P']
    I_new = I_cur or ref_pid['I']
    D_new = D_cur or ref_pid['D']
    CD_new = CD_cur or ref_pid['CD']

    # ── Method A: SIMC from FOPDT ─────────────────────────────────────────────
    fopdt_ok = (step_result and
                step_result.fopdt is not None and
                step_result.fopdt.valid and
                step_result.fopdt.r_squared > 0.75)

    if fopdt_ok:
        fopdt = step_result.fopdt
        K = fopdt.K
        tau_s = fopdt.tau_ms / 1000.0
        L_s = fopdt.L_ms / 1000.0

        Kp, Ti, Td = _simc(K, tau_s, L_s, tau_c_mult)
        P_raw, I_raw, D_raw = _simc_to_inav(Kp, Ti, Td)

        # Scale for drone class and clamp
        scaled = scale_pid_recommendation(P_raw, I_raw, D_raw, CD_new, drone_class, axis_name)

        # Sanity: don't move more than 40% from current in one session
        if P_cur:
            P_raw_clamped = _clamp_change(scaled['P'], P_cur, max_pct=40)
            I_raw_clamped = _clamp_change(scaled['I'], I_cur or scaled['I'], max_pct=40)
            D_raw_clamped = _clamp_change(scaled['D'], D_cur or scaled['D'], max_pct=40)
        else:
            P_raw_clamped, I_raw_clamped, D_raw_clamped = scaled['P'], scaled['I'], scaled['D']

        P_new = P_raw_clamped
        I_new = I_raw_clamped
        D_new = D_raw_clamped if axis_name != 'yaw' else 0

        # Confidence based on R² and step count
        r2 = fopdt.r_squared
        n = step_result.n_steps
        if r2 > 0.90 and n >= 8:
            confidence = 'high'
            confidence_pct = 90.0
        elif r2 > 0.80 and n >= 5:
            confidence = 'medium-high'
            confidence_pct = 75.0
        else:
            confidence = 'medium'
            confidence_pct = 55.0

        method = 'SIMC'
        reasoning_parts.append(
            f'FOPDT: K={K:.2f} τ={fopdt.tau_ms:.0f}ms L={fopdt.L_ms:.0f}ms '
            f'R²={r2:.2f} ({n} steps)'
        )
        reasoning_parts.append(
            f'SIMC (τc×{tau_c_mult}): Kp={Kp:.3f} Ti={Ti*1000:.0f}ms Td={Td*1000:.0f}ms'
        )

    # ── Method B: Z-N from oscillation ────────────────────────────────────────
    elif (fft_result and fft_result.dominant_peak and
          fft_result.dominant_peak.classification == 'P_osc' and
          fft_result.dominant_peak.severity in ('moderate', 'severe') and
          P_cur is not None):

        peak = fft_result.dominant_peak
        P_raw, I_raw, D_raw = _zn_from_oscillation(peak.freq_hz, P_cur)

        scaled = scale_pid_recommendation(P_raw, I_raw, D_raw, CD_new, drone_class, axis_name)
        P_new = _clamp_change(scaled['P'], P_cur, max_pct=35)
        I_new = _clamp_change(scaled['I'], I_cur or scaled['I'], max_pct=35)
        D_new = _clamp_change(scaled['D'], D_cur or scaled['D'], max_pct=35) if axis_name != 'yaw' else 0

        method = 'Z-N'
        confidence = 'medium'
        confidence_pct = 52.0
        reasoning_parts.append(
            f'Z-N from P-osc at {peak.freq_hz:.0f}Hz '
            f'({peak.severity}): Tu={1000/peak.freq_hz:.0f}ms'
        )

    # ── Method C: Empirical heuristics ────────────────────────────────────────
    else:
        if cur:
            emp_P, emp_I, emp_D, emp_reasons = _empirical(
                cur, fft_result, step_result, noise, cross_rate)
            P_new = emp_P
            I_new = emp_I
            D_new = emp_D if axis_name != 'yaw' else 0
            reasoning_parts.extend(emp_reasons)

        method = 'empirical'
        confidence = 'low'
        confidence_pct = 35.0

        if not reasoning_parts:
            reasoning_parts.append('no oscillation or clean step data — current values kept')
            confidence = 'none'
            confidence_pct = 0.0
            P_new = P_cur or ref_pid['P']
            I_new = I_cur or ref_pid['I']
            D_new = D_cur or ref_pid['D']
            method = 'none'

    # ── Filter suggestions from FFT ───────────────────────────────────────────
    if fft_result:
        for peak in fft_result.peaks:
            if peak.classification == 'frame' and peak.severity in ('moderate', 'severe'):
                filter_note = (f'Add notch filter at {peak.freq_hz:.0f} Hz '
                               f'(set dynamic_gyro_notch_min_hz = {int(peak.freq_hz * 0.8)})')
                break
            if peak.classification == 'D_osc' and peak.severity == 'severe':
                filter_note = (f'Severe D-noise at {peak.freq_hz:.0f} Hz — '
                               f'reduce dterm_lpf_hz below {int(peak.freq_hz * 0.6)}')
                break
        # Check if there's motor resonance
        for peak in fft_result.peaks:
            if peak.classification == 'motor' and peak.severity in ('moderate', 'severe'):
                if not filter_note:
                    filter_note = (f'Motor resonance at {peak.freq_hz:.0f} Hz — '
                                   f'add static notch: set dynamic_gyro_notch_min_hz = '
                                   f'{int(peak.freq_hz * 0.85)}')

    # ── Compute change percentages ────────────────────────────────────────────
    P_chg = _pct_change(P_cur, P_new)
    I_chg = _pct_change(I_cur, I_new)
    D_chg = _pct_change(D_cur, D_new)

    return PIDRecommendation(
        axis_name=axis_name,
        method=method,
        confidence=confidence,
        confidence_pct=confidence_pct,
        P=int(round(P_new)),
        I=int(round(I_new)),
        D=int(round(D_new)),
        CD=int(CD_new),
        P_cur=P_cur,
        I_cur=I_cur,
        D_cur=D_cur,
        CD_cur=CD_cur,
        P_change_pct=P_chg,
        I_change_pct=I_chg,
        D_change_pct=D_chg,
        reasoning=' | '.join(reasoning_parts) if reasoning_parts else 'no change',
        filter_note=filter_note,
    )


def _clamp_change(new_val: float, cur_val: float, max_pct: float = 40.0) -> int:
    """Limit change to ±max_pct% of current value."""
    lo = cur_val * (1 - max_pct / 100.0)
    hi = cur_val * (1 + max_pct / 100.0)
    return int(round(max(lo, min(hi, new_val))))


def _pct_change(cur, new) -> Optional[float]:
    if cur is None or cur == 0:
        return None
    return (new - cur) / cur * 100.0


def calculate_all(fft_results: dict, step_results: dict, fd,
                  drone_class: dict,
                  current_pids: Optional[dict] = None,
                  tau_c_mult: float = 1.5) -> dict:
    """
    Calculate recommendations for all axes.

    Returns dict with keys 'roll', 'pitch', 'yaw', each a PIDRecommendation.
    """
    recommendations = {}
    for axis in ['roll', 'pitch', 'yaw']:
        recommendations[axis] = calculate(
            axis_name=axis,
            fft_result=fft_results.get(axis),
            step_result=step_results.get(axis),
            fd=fd,
            drone_class=drone_class,
            current_pid=(current_pids or {}).get(axis),
            tau_c_mult=tau_c_mult,
        )
    return recommendations

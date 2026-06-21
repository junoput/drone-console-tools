"""
nav.py — Navigation PID analysis for INAV autonomous flight.

Analyses logged nav controller data to evaluate:
  1. Position hold precision      (CEP50 / CEP95 in cm)
  2. Altitude hold precision      (std dev in cm)
  3. Velocity controller quality  (tracking lag, overshoot, oscillation)
  4. Nav PID term balance         (P/I/D velocity term ratios)
  5. Sensor agreement             (baro vs GPS altitude)

All nav positions are relative to home, in cm (INAV convention).
Velocities in cm/s. Errors in cm.

See ALGORITHMS.md §5 for full documentation.
"""

from dataclasses import dataclass, field
from typing import Optional, List
import numpy as np


# ── Data types ────────────────────────────────────────────────────────────────

@dataclass
class NavSegmentStats:
    """Stats for a detected nav-active segment."""
    mode: str               # 'poshold', 'althold', 'combined', 'wp'
    duration_s: float
    n_samples: int

    # Position hold (XY)
    pos_error_cep50_cm: Optional[float] = None   # 50th pct XY error
    pos_error_cep95_cm: Optional[float] = None   # 95th pct XY error
    pos_error_max_cm:   Optional[float] = None

    # Altitude hold (Z)
    alt_error_std_cm: Optional[float] = None
    alt_error_max_cm: Optional[float] = None
    baro_vs_nav_std_cm: Optional[float] = None   # baro consistency

    # Velocity tracking (XY)
    vel_xy_error_mean_cms: Optional[float] = None
    vel_xy_error_p95_cms:  Optional[float] = None

    # Velocity tracking (Z)
    vel_z_error_mean_cms:  Optional[float] = None
    vel_z_error_p95_cms:   Optional[float] = None


@dataclass
class NavPIDBalance:
    """Velocity controller PID term magnitudes (like inner PID balance)."""
    axis: str          # 'x', 'y', 'z'
    mean_P: float
    mean_I: float
    mean_D: float
    mean_FF: float
    I_over_P: float    # saturation indicator
    D_over_P: float


@dataclass
class NavRecommendation:
    """Single nav PID recommendation."""
    param: str
    current: Optional[float]
    suggested: Optional[float]
    direction: str        # 'increase', 'decrease', 'check'
    reason: str
    confidence: str       # 'high', 'medium', 'low'


@dataclass
class NavResult:
    """Full nav analysis result."""
    has_nav_data: bool
    segments: List[NavSegmentStats] = field(default_factory=list)
    pid_balance: List[NavPIDBalance] = field(default_factory=list)
    recommendations: List[NavRecommendation] = field(default_factory=list)
    summary: str = ''
    gps_quality_note: str = ''


# ── Segment detection ─────────────────────────────────────────────────────────

def _detect_nav_segments(nav, sample_rate: float):
    """
    Find periods where nav is actively holding a position or altitude.

    A segment is 'poshold' when navTgtPos[XY] stays within 100cm
    for at least 3 seconds (nav is holding, not navigating to new pos).

    A segment is 'althold' when navTgtPos[Z] is non-zero and stable.
    """
    n = len(nav['tgt_pos_x'])
    min_samples = max(10, int(3.0 * sample_rate))
    window = max(10, int(2.0 * sample_rate))   # 2s sliding window
    segments = []

    # Airborne mask: throttle-based or navPos Z non-trivial
    airborne = nav['airborne']

    # ── Poshold detection ──────────────────────────────────────────────────
    # Sliding window: std of navTgtPos[XY] < 50 cm → target is stable → poshold
    tgt_x = nav['tgt_pos_x']
    tgt_y = nav['tgt_pos_y']
    tgt_z = nav['tgt_pos_z']

    poshold_mask = np.zeros(n, dtype=bool)
    althold_mask = np.zeros(n, dtype=bool)

    for i in range(0, n - window, window // 2):
        end = min(i + window, n)
        if not np.any(airborne[i:end]):
            continue
        # XY target stability
        std_tx = float(np.std(tgt_x[i:end]))
        std_ty = float(np.std(tgt_y[i:end]))
        std_tz = float(np.std(tgt_z[i:end]))
        mean_tz = float(np.mean(np.abs(tgt_z[i:end])))

        mean_tz_abs = float(np.mean(np.abs(tgt_z[i:end])))
        # Require navTgtPos[Z] > 50cm — ensures nav is actively commanding
        # an airborne position, not just idling at 0,0,0 (ACRO/disarmed).
        if std_tx < 50.0 and std_ty < 50.0 and mean_tz_abs > 50.0:
            poshold_mask[i:end] = True

        if std_tz < 30.0 and mean_tz > 50.0:   # >50cm off ground, stable target
            althold_mask[i:end] = True

    # Combine into segments (runs of consecutive True)
    def _runs(mask):
        runs = []
        in_run = False
        start = 0
        for i in range(len(mask)):
            if mask[i] and not in_run:
                start = i; in_run = True
            elif not mask[i] and in_run:
                runs.append((start, i)); in_run = False
        if in_run:
            runs.append((start, len(mask)))
        return [(s, e) for s, e in runs if (e - s) >= min_samples]

    ph_runs = _runs(poshold_mask & airborne)
    ah_runs = _runs(althold_mask & airborne)

    for (s, e) in ph_runs:
        combined = poshold_mask[s:e] & althold_mask[s:e]
        mode = 'combined' if np.mean(combined) > 0.7 else 'poshold'
        segments.append((s, e, mode))

    # Althold-only runs not covered by poshold
    for (s, e) in ah_runs:
        # Skip if fully overlapped by poshold run
        if any(ps <= s and pe >= e for ps, pe, _ in segments):
            continue
        segments.append((s, e, 'althold'))

    # Sort by start
    segments.sort(key=lambda x: x[0])
    return segments


# ── Main analysis ─────────────────────────────────────────────────────────────

def analyze(fd) -> NavResult:
    """
    Run full navigation PID analysis.

    Parameters
    ----------
    fd : FlightData (extended with nav fields)

    Returns
    -------
    NavResult
    """
    # Check nav data availability
    nav = getattr(fd, 'nav', None)
    if nav is None:
        return NavResult(has_nav_data=False,
                         summary='No nav data — fly with GPS/nav enabled')

    # Check if any nav data is non-zero (nav might be in flight data but empty)
    has_pos = np.any(np.abs(nav['pos_x']) > 10) or np.any(np.abs(nav['pos_y']) > 10)
    has_vel = np.any(np.abs(nav['vel_x']) > 5) or np.any(np.abs(nav['vel_z']) > 5)
    if not has_pos and not has_vel:
        return NavResult(has_nav_data=False,
                         summary='Nav columns present but all zero — no GPS fix or no nav mode used')

    result = NavResult(has_nav_data=True)
    fs = fd.sample_rate

    # ── Segment detection ──────────────────────────────────────────────────
    segments_raw = _detect_nav_segments(nav, fs)

    # ── GPS quality note ───────────────────────────────────────────────────
    eph = nav['eph']
    epv = nav['epv']
    eph_valid = eph[eph > 0]
    epv_valid = epv[epv > 0]
    if len(eph_valid) > 10:
        eph_med = float(np.median(eph_valid))
        epv_med = float(np.median(epv_valid)) if len(epv_valid) > 10 else 0
        if eph_med < 100:
            gps_note = f'GPS good: EPH={eph_med:.0f}cm EPV={epv_med:.0f}cm'
        elif eph_med < 200:
            gps_note = f'GPS OK: EPH={eph_med:.0f}cm — slight position uncertainty'
        else:
            gps_note = (f'GPS poor: EPH={eph_med:.0f}cm — position hold unreliable, '
                        f'not a PID issue')
        result.gps_quality_note = gps_note
    else:
        result.gps_quality_note = 'GPS EPH not available in log'

    # ── Per-segment analysis ───────────────────────────────────────────────
    for (s, e, mode) in segments_raw:
        dur = (e - s) / fs
        pos_x = nav['pos_x'][s:e]
        pos_y = nav['pos_y'][s:e]
        pos_z = nav['pos_z'][s:e]
        tgt_x = nav['tgt_pos_x'][s:e]
        tgt_y = nav['tgt_pos_y'][s:e]
        tgt_z = nav['tgt_pos_z'][s:e]
        vel_x = nav['vel_x'][s:e]
        vel_y = nav['vel_y'][s:e]
        vel_z = nav['vel_z'][s:e]
        tvx  = nav['tgt_vel_x'][s:e]
        tvy  = nav['tgt_vel_y'][s:e]
        tvz  = nav['tgt_vel_z'][s:e]
        baro = nav['baro_cm'][s:e]

        seg = NavSegmentStats(mode=mode, duration_s=dur, n_samples=e-s)

        # XY position error
        if mode in ('poshold', 'combined'):
            err_x = pos_x - tgt_x
            err_y = pos_y - tgt_y
            err_xy = np.sqrt(err_x**2 + err_y**2)
            seg.pos_error_cep50_cm = float(np.percentile(err_xy, 50))
            seg.pos_error_cep95_cm = float(np.percentile(err_xy, 95))
            seg.pos_error_max_cm   = float(np.max(err_xy))

        # Z / altitude error
        if mode in ('althold', 'combined'):
            err_z = pos_z - tgt_z
            seg.alt_error_std_cm = float(np.std(err_z))
            seg.alt_error_max_cm = float(np.max(np.abs(err_z)))

        # Baro vs nav Z
        valid_baro = baro[~np.isnan(baro) & (np.abs(baro) > 10)]
        if len(valid_baro) > 50:
            nav_z_m = pos_z[:len(valid_baro)] / 100.0 if len(pos_z) >= len(valid_baro) else pos_z / 100.0
            baro_m  = valid_baro / 100.0
            min_len = min(len(nav_z_m), len(baro_m))
            diff = (nav_z_m[:min_len] - nav_z_m[:min_len].mean()) - \
                   (baro_m[:min_len] - baro_m[:min_len].mean())
            seg.baro_vs_nav_std_cm = float(np.std(diff) * 100.0)

        # Velocity tracking XY
        ev_x = vel_x - tvx
        ev_y = vel_y - tvy
        ev_xy = np.sqrt(ev_x**2 + ev_y**2)
        seg.vel_xy_error_mean_cms = float(np.mean(ev_xy))
        seg.vel_xy_error_p95_cms  = float(np.percentile(ev_xy, 95))

        # Velocity tracking Z
        ev_z = vel_z - tvz
        seg.vel_z_error_mean_cms  = float(np.mean(np.abs(ev_z)))
        seg.vel_z_error_p95_cms   = float(np.percentile(np.abs(ev_z), 95))

        result.segments.append(seg)

    # ── Velocity PID term balance ──────────────────────────────────────────
    airborne = nav['airborne']
    axis_names = ['x', 'y', 'z']
    for i, ax in enumerate(axis_names):
        P  = nav['vel_P'][airborne, i]
        Iv = nav['vel_I'][airborne, i]
        D  = nav['vel_D'][airborne, i]
        FF = nav['vel_FF'][airborne, i]
        mp  = float(np.mean(np.abs(P)))
        mi  = float(np.mean(np.abs(Iv)))
        md  = float(np.mean(np.abs(D)))
        mff = float(np.mean(np.abs(FF)))
        if mp < 0.1:
            continue  # axis unused
        result.pid_balance.append(NavPIDBalance(
            axis=ax,
            mean_P=mp, mean_I=mi, mean_D=md, mean_FF=mff,
            I_over_P=mi / (mp + 1e-6),
            D_over_P=md / (mp + 1e-6),
        ))

    # ── Recommendations ────────────────────────────────────────────────────
    recs = result.recommendations

    for seg in result.segments:
        # Position hold precision
        if seg.pos_error_cep50_cm is not None:
            cep50_m = seg.pos_error_cep50_cm / 100.0
            if cep50_m > 1.5:
                recs.append(NavRecommendation(
                    param='nav_mc_pos_p / nav_mc_vel_p',
                    current=None, suggested=None,
                    direction='increase',
                    reason=f'CEP50={cep50_m:.1f}m — position hold drifting too far. '
                           f'Increase nav_mc_pos_p first (+5), then nav_mc_vel_p (+5).',
                    confidence='medium',
                ))
            elif cep50_m > 0.8:
                recs.append(NavRecommendation(
                    param='nav_mc_pos_p',
                    current=None, suggested=None,
                    direction='increase',
                    reason=f'CEP50={cep50_m:.1f}m — could be tighter. '
                           f'Try nav_mc_pos_p +3.',
                    confidence='low',
                ))

        # Altitude hold precision
        if seg.alt_error_std_cm is not None:
            if seg.alt_error_std_cm > 40:
                recs.append(NavRecommendation(
                    param='nav_mc_hovz_p / nav_mc_hovz_i',
                    current=None, suggested=None,
                    direction='increase',
                    reason=f'Alt std={seg.alt_error_std_cm:.0f}cm — altitude drifting. '
                           f'Increase nav_mc_hovz_p (+2). Check baro foam seal.',
                    confidence='medium',
                ))
            elif seg.alt_error_std_cm > 20:
                recs.append(NavRecommendation(
                    param='nav_mc_hovz_p',
                    current=None, suggested=None,
                    direction='check',
                    reason=f'Alt std={seg.alt_error_std_cm:.0f}cm — moderate altitude variation. '
                           f'Verify baro is foam-sealed against prop wash.',
                    confidence='low',
                ))

        # Velocity tracking XY
        if seg.vel_xy_error_p95_cms is not None and seg.vel_xy_error_p95_cms > 100:
            recs.append(NavRecommendation(
                param='nav_mc_vel_p / nav_mc_vel_i',
                current=None, suggested=None,
                direction='increase',
                reason=f'Vel XY p95={seg.vel_xy_error_p95_cms:.0f} cm/s — '
                       f'velocity controller lagging. Increase nav_mc_vel_p (+5).',
                confidence='medium',
            ))

        # Velocity tracking Z
        if seg.vel_z_error_p95_cms is not None and seg.vel_z_error_p95_cms > 80:
            recs.append(NavRecommendation(
                param='nav_mc_hovz_p / nav_mc_hovz_d',
                current=None, suggested=None,
                direction='increase',
                reason=f'Vel Z p95={seg.vel_z_error_p95_cms:.0f} cm/s — '
                       f'vertical velocity controller lagging. Increase nav_mc_hovz_p.',
                confidence='medium',
            ))

    # Velocity PID balance
    for bal in result.pid_balance:
        if bal.I_over_P > 3.0:
            recs.append(NavRecommendation(
                param=f'nav velocity I ({bal.axis})',
                current=None, suggested=None,
                direction='decrease',
                reason=f'Vel-{bal.axis.upper()} I/P={bal.I_over_P:.1f} — I dominant, '
                       f'possible I windup. Reduce nav_mc_vel_i.',
                confidence='low',
            ))

    # GPS quality issues → not tunable
    if 'poor' in result.gps_quality_note:
        recs.append(NavRecommendation(
            param='GPS antenna placement',
            current=None, suggested=None,
            direction='check',
            reason='Poor GPS EPH — check antenna has clear sky view, '
                   'not near ESC/motor wires. Not a PID issue.',
            confidence='high',
        ))

    # ── Summary ────────────────────────────────────────────────────────────
    if not result.segments:
        result.summary = 'No nav-hold segments detected — fly with POSHOLD/ALTHOLD active'
    else:
        parts = []
        for seg in result.segments:
            if seg.pos_error_cep50_cm is not None:
                flag = '✓' if seg.pos_error_cep50_cm < 80 else '⚠' if seg.pos_error_cep50_cm < 150 else '✗'
                parts.append(f'pos CEP50={seg.pos_error_cep50_cm:.0f}cm {flag}')
            if seg.alt_error_std_cm is not None:
                flag = '✓' if seg.alt_error_std_cm < 20 else '⚠' if seg.alt_error_std_cm < 40 else '✗'
                parts.append(f'alt σ={seg.alt_error_std_cm:.0f}cm {flag}')
        result.summary = '  '.join(parts) if parts else 'nav active but metrics unavailable'

    return result

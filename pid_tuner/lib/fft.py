"""
fft.py — Frequency-domain (spectral) analysis of gyro signals.

Algorithm: Welch Power Spectral Density (scipy.signal.welch)
  - Hann window, 50% overlap
  - nperseg auto-selected for the available data length
  - Output in dB (10·log10(Pxx))

Peak detection via scipy.signal.find_peaks with:
  - height threshold: 6 dB above local median (sliding window)
  - minimum prominence: 3 dB
  - minimum inter-peak distance: 5 Hz

See ALGORITHMS.md §3 for full documentation.
"""

from dataclasses import dataclass, field
from typing import List, Optional
import numpy as np

try:
    from scipy.signal import welch, find_peaks, medfilt
    SCIPY_OK = True
except ImportError:
    SCIPY_OK = False

# ── Data types ────────────────────────────────────────────────────────────────
@dataclass
class SpectralPeak:
    freq_hz: float
    amplitude_db: float
    above_noise_db: float     # dB above local noise floor
    severity: str             # 'negligible', 'mild', 'moderate', 'severe'
    classification: str       # 'P_osc', 'D_osc', 'motor', 'I_osc', 'frame', 'unknown'
    note: str = ''


@dataclass
class FFTResult:
    axis_name: str            # 'roll', 'pitch', 'yaw'
    freqs: np.ndarray         # Hz
    psd_db: np.ndarray        # dB relative
    noise_floor_db: float     # estimated noise floor (median)
    peaks: List[SpectralPeak] = field(default_factory=list)
    dominant_peak: Optional[SpectralPeak] = None
    summary: str = ''


# ── Frequency band classification ─────────────────────────────────────────────
def _classify_peak(freq_hz: float, above_db: float,
                   f_p_lo: float, f_p_hi: float,
                   f_d_lo: float, f_d_hi: float,
                   motor_hz: Optional[float] = None) -> tuple:
    """
    Classify a spectral peak.

    Parameters
    ----------
    freq_hz : float
        Peak frequency.
    above_db : float
        Amplitude above local noise floor.
    f_p_lo, f_p_hi : float
        P-oscillation frequency band (Hz) for this drone class.
    f_d_lo, f_d_hi : float
        D-oscillation frequency band (Hz) for this drone class.
    motor_hz : float, optional
        Estimated motor electrical frequency (Hz).

    Returns
    -------
    (classification, note) : (str, str)
    """
    # Severity
    if above_db < 3.0:
        severity = 'negligible'
    elif above_db < 6.0:
        severity = 'mild'
    elif above_db < 12.0:
        severity = 'moderate'
    else:
        severity = 'severe'

    # I-oscillation (very low freq)
    if freq_hz < 15.0:
        if above_db >= 3.0:
            return 'I_osc', f'{severity}: slow oscillation at {freq_hz:.1f} Hz — I-term or mechanical'
        return 'unknown', ''

    # Motor resonance
    if motor_hz and abs(freq_hz - motor_hz) < 0.15 * motor_hz:
        return 'motor', f'{severity}: motor resonance at {freq_hz:.1f} Hz — add notch filter'

    # P oscillation band
    if f_p_lo <= freq_hz <= f_p_hi:
        if above_db >= 3.0:
            return 'P_osc', f'{severity}: P-oscillation at {freq_hz:.1f} Hz — reduce P'
        return 'P_osc', ''

    # D oscillation band
    if f_d_lo <= freq_hz <= f_d_hi:
        if above_db >= 3.0:
            return 'D_osc', f'{severity}: D-noise at {freq_hz:.1f} Hz — reduce D or raise D-LPF'
        return 'D_osc', ''

    # Frame / airframe resonance (between P and D bands)
    if f_p_hi < freq_hz < f_d_lo:
        return 'frame', f'{severity}: airframe resonance at {freq_hz:.1f} Hz — add notch filter'

    return 'unknown', f'{freq_hz:.1f} Hz'


# ── Welch PSD ─────────────────────────────────────────────────────────────────
def _welch_psd(signal: np.ndarray, fs: float) -> tuple:
    """Compute Welch PSD. Returns (freqs, psd_db)."""
    n = len(signal)
    # nperseg: 512 or at most 1/8 of signal length (need several windows)
    nperseg = min(512, max(64, n // 8))
    # Round down to power of 2 for FFT efficiency
    nperseg = 2 ** int(np.log2(nperseg))
    noverlap = nperseg // 2

    f, Pxx = welch(signal - np.mean(signal),
                   fs=fs,
                   window='hann',
                   nperseg=nperseg,
                   noverlap=noverlap,
                   scaling='density')
    Pxx_db = 10.0 * np.log10(Pxx + 1e-12)
    return f, Pxx_db


def _numpy_fallback_psd(signal: np.ndarray, fs: float) -> tuple:
    """Simple FFT PSD fallback when scipy is not available."""
    signal = signal - np.mean(signal)
    n = len(signal)
    # Apply Hann window
    window = 0.5 - 0.5 * np.cos(2 * np.pi * np.arange(n) / n)
    Pxx = np.abs(np.fft.rfft(signal * window)) ** 2 / (n * fs)
    f = np.fft.rfftfreq(n, d=1.0/fs)
    Pxx_db = 10.0 * np.log10(Pxx + 1e-12)
    return f, Pxx_db


# ── Main analysis ─────────────────────────────────────────────────────────────
def analyze_axis(signal: np.ndarray, fs: float, axis_name: str,
                 f_p_lo: float, f_p_hi: float,
                 f_d_lo: float, f_d_hi: float,
                 motor_hz: Optional[float] = None,
                 max_freq_hz: float = 500.0) -> FFTResult:
    """
    Compute Welch PSD and detect/classify peaks for one gyro axis.

    Parameters
    ----------
    signal : np.ndarray
        Gyro time series (deg/s).
    fs : float
        Sample rate (Hz).
    axis_name : str
        'roll', 'pitch', or 'yaw'.
    f_p_lo, f_p_hi : float
        P-oscillation expected frequency range (Hz).
    f_d_lo, f_d_hi : float
        D-oscillation expected frequency range (Hz).
    motor_hz : float, optional
        Estimated motor electrical frequency for notch classification.
    max_freq_hz : float
        Truncate spectrum above this frequency (default 500 Hz).
    """
    if len(signal) < 64:
        return FFTResult(axis_name=axis_name,
                         freqs=np.array([0.0]), psd_db=np.array([-100.0]),
                         noise_floor_db=-100.0, summary='insufficient data')

    # Compute PSD
    if SCIPY_OK:
        f, psd_db = _welch_psd(signal, fs)
    else:
        f, psd_db = _numpy_fallback_psd(signal, fs)

    # Truncate to max_freq_hz
    mask = f <= max_freq_hz
    f = f[mask]
    psd_db = psd_db[mask]

    # Noise floor: median of full spectrum
    noise_floor_db = float(np.median(psd_db))

    # Local noise floor: wide sliding median (covers ~50 Hz at 500Hz sample rate)
    # Wide window avoids raising the threshold inside a broad spectral hump
    if SCIPY_OK:
        # ~50 Hz window: bins = 50/df, rounded up to odd
        bins_50hz = max(21, int(50.0 / df))
        window_size = bins_50hz if bins_50hz % 2 == 1 else bins_50hz + 1
        window_size = min(window_size, len(psd_db) // 2 * 2 - 1)
        window_size = max(11, window_size)
        local_floor = medfilt(psd_db, kernel_size=window_size)
    else:
        # Simple rolling median via convolution proxy (just use global)
        local_floor = np.full_like(psd_db, noise_floor_db)

    threshold_db = local_floor + 6.0  # 6 dB above local floor

    # Minimum Hz between peaks: 15 Hz for cleaner peak separation
    df = f[1] - f[0] if len(f) > 1 else 1.0
    min_distance = max(1, int(15.0 / df))

    if SCIPY_OK:
        peak_idx, peak_props = find_peaks(
            psd_db,
            height=threshold_db,
            prominence=5.0,   # raised from 3 dB to 5 dB — avoids broad-hump false peaks
            distance=min_distance,
        )
    else:
        # Basic peak finding without scipy
        peak_idx = []
        for i in range(1, len(psd_db) - 1):
            if (psd_db[i] > psd_db[i-1] and
                    psd_db[i] > psd_db[i+1] and
                    psd_db[i] > threshold_db[i]):
                peak_idx.append(i)
        peak_idx = np.array(peak_idx)

    # Sort by prominence (above local floor) and keep top 12
    if len(peak_idx) > 0:
        above_floor = psd_db[peak_idx] - local_floor[peak_idx]
        order = np.argsort(above_floor)[::-1]
        peak_idx = peak_idx[order[:12]]

    peaks = []
    for idx in peak_idx:
        freq = float(f[idx])
        # Skip DC and sub-2Hz — these are slow hover drift / stick corrections,
        # not real oscillations. They dominate the PSD after long hover flights.
        if freq < 2.0:
            continue
        amp = float(psd_db[idx])
        above = amp - float(local_floor[idx])

        # Severity
        if above < 3.0:
            sev = 'negligible'
        elif above < 6.0:
            sev = 'mild'
        elif above < 12.0:
            sev = 'moderate'
        else:
            sev = 'severe'

        cls, note = _classify_peak(freq, above,
                                   f_p_lo, f_p_hi,
                                   f_d_lo, f_d_hi,
                                   motor_hz)
        # Skip negligible peaks unless they're in oscillation bands
        if sev == 'negligible' and cls == 'unknown':
            continue

        peaks.append(SpectralPeak(
            freq_hz=freq,
            amplitude_db=amp,
            above_noise_db=above,
            severity=sev,
            classification=cls,
            note=note,
        ))

    # Sort peaks by amplitude (largest first)
    peaks.sort(key=lambda p: p.above_noise_db, reverse=True)

    dominant = peaks[0] if peaks else None

    # Summary
    if not peaks:
        summary = 'clean — no significant oscillation detected'
    else:
        significant = [p for p in peaks if p.severity in ('moderate', 'severe')]
        if significant:
            p = significant[0]
            summary = f'{p.severity} {p.classification.replace("_", " ")} at {p.freq_hz:.0f} Hz'
        else:
            p = peaks[0]
            summary = f'mild peak at {p.freq_hz:.0f} Hz ({p.classification.replace("_", " ")})'

    return FFTResult(
        axis_name=axis_name,
        freqs=f,
        psd_db=psd_db,
        noise_floor_db=noise_floor_db,
        peaks=peaks,
        dominant_peak=dominant,
        summary=summary,
    )


def analyze_all(fd, drone_class: dict) -> dict:
    """
    Run FFT analysis on all gyro axes.

    Parameters
    ----------
    fd : FlightData
        Loaded flight data.
    drone_class : dict
        From scaling.py get_drone_class(). Contains freq_p_osc, freq_d_osc.

    Returns
    -------
    dict with keys 'roll', 'pitch', 'yaw', each a FFTResult.
    """
    from .scale import estimate_motor_freq
    motor_hz = estimate_motor_freq(drone_class)

    # Use hover segments for FFT if available, else airborne
    if np.sum(fd.segments['hover']) > 200:
        mask = fd.segments['hover']
    elif np.sum(fd.segments['airborne']) > 200:
        mask = fd.segments['airborne']
    else:
        mask = np.ones(len(fd.time_s), dtype=bool)

    fs = fd.sample_rate
    f_p_lo, f_p_hi = drone_class['freq_p_osc']
    f_d_lo, f_d_hi = drone_class['freq_d_osc']
    max_f = min(500.0, fs / 2.0)

    results = {}
    for i, name in enumerate(['roll', 'pitch', 'yaw']):
        signal = fd.gyro[mask, i]
        results[name] = analyze_axis(
            signal, fs, name,
            f_p_lo, f_p_hi,
            f_d_lo, f_d_hi,
            motor_hz=motor_hz,
            max_freq_hz=max_f,
        )

    return results

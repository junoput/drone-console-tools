# PID Tuner — Algorithm Reference

Auto-tuning analysis tool for INAV/Betaflight drones.
Extends `drone_pid.py` (gyro noise, step detection, zero-crossings) with
frequency-domain analysis, FOPDT system identification, and SIMC/Z-N PID calculation.

---

## 1. Existing Analysis (drone_pid.py) — Context

| Analysis | Method | Limitation |
|---|---|---|
| Gyro noise | diff-RMS (sample-to-sample) | Time-domain proxy only |
| P/D balance | mean(|P|) vs mean(|D|) | No frequency info |
| I-term bias | signed mean over flight | Good for CG detection |
| P oscillation | zero-crossing rate | Doesn't identify frequency |
| Step response | rise time, overshoot | No FOPDT model, no calc |

This tool adds the frequency-domain and model-based layers.

---

## 2. Data Pipeline

```
BBL (binary) → blackbox_decode --unit-rotation deg/s → CSV
                   or
MAVLink UDP → live capture → CSV
                   or
Generic CSV (user-provided)
                   ↓
FlightData:
  time_s         — seconds (converted from µs)
  gyro[0..2]     — deg/s, axes: [roll, pitch, yaw]
  setpoint[0..2] — deg/s (from rcCommand through rate curves)
  P[0..2]        — P-term raw values
  I[0..2]        — I-term raw values
  D[0..1]        — D-term raw values (roll, pitch only in INAV)
  throttle        — µs (1000-2000) or normalised 0..1
  motors[0..3]   — motor output µs
  baro_alt_cm    — optional barometric altitude
                   ↓
Segmentation:
  airborne mask  — throttle > 20% of flight range
  hover mask     — small sticks (|rc| < 30) + mid throttle (30-75%)
  active mask    — stick movement above threshold
```

---

## 3. FFT / Spectral Analysis

### Algorithm: Welch Power Spectral Density

**Why Welch over plain FFT:**  
Raw FFT of a long signal is noisy (variance = signal power²). Welch's method averages 
multiple overlapping windowed FFTs, trading frequency resolution for variance reduction.
Result is a stable estimate of the noise floor and oscillation peaks.

**Implementation:**
```python
from scipy.signal import welch
f, Pxx = welch(signal, fs=sample_rate,
               window='hann',       # Hann window: minimises spectral leakage
               nperseg=512,         # samples per window (power of 2)
               noverlap=256,        # 50% overlap standard
               scaling='density')   # V²/Hz
Pxx_dB = 10 * log10(Pxx + 1e-12)
```

**Window size selection:**
- Frequency resolution Δf = fs / nperseg
- For fs=2000 Hz, nperseg=512 → Δf = 3.9 Hz (sufficient for oscillation ID)
- Auto-select: nperseg = min(512, len(signal) // 8)

### Peak Detection

```python
from scipy.signal import find_peaks
# Threshold: 6 dB above local median (sliding window)
threshold = median_filter(Pxx_dB, size=21) + 6.0
peaks, props = find_peaks(Pxx_dB,
                          height=threshold,
                          prominence=3.0,   # must stand out from neighbours
                          distance=int(5.0 / df))  # min 5 Hz between peaks
```

### Oscillation Classification

Classification uses the drone class to set expected frequency ranges.
Frequency ranges scale with frame size: larger frame → lower natural frequency.

```
f_natural ≈ 800 / frame_size_mm   [rough empirical heuristic]
```

| Frequency band | Cause | Corrective action |
|---|---|---|
| DC to 5 Hz | Altitude/position oscillation | Nav PID |
| 5–20 Hz | I-term oscillation, mechanical resonance | Reduce I, check frame |
| 20–f_natural×0.8 | Possible P oscillation (low side) | Check P |
| f_natural×0.5 – f_natural×2 | P oscillation zone | Reduce P |
| f_natural×1.5 – f_natural×4 | D oscillation zone | Reduce D or raise D-LPF |
| Motor electrical: KV×V/60×poles | Motor/ESC noise | Notch filter |
| >400 Hz | ESC switching, filtered by gyro LPF | Usually safe to ignore |

**Severity scoring per peak:**
```
amplitude_dB above noise floor:
  < 3 dB  : negligible
  3–6 dB  : mild (monitor)
  6–12 dB : moderate (tune)
  >12 dB  : severe (tune immediately)
```

---

## 4. Step Response Analysis

### Step Detection

```python
# Differentiate setpoint, threshold on magnitude of change
dSP = np.diff(setpoint)
step_idx = np.where(np.abs(dSP) > threshold)[0]
# Merge steps closer than gap_samples (prevent double-triggering)
```

`threshold` defaults to 20 deg/s per sample (acro rate step).
In angle/EZ mode the steps are smoother — lower threshold to 5 deg/s.

### Step Metrics

For each detected step, capture a window from `t_step` to `t_step + 0.5s`:

```
rise_time     — time from 10% to 90% of setpoint (ms)
peak_time     — time to maximum gyro value (ms)
overshoot_pct — (peak_gyro - setpoint_target) / |step_amplitude| × 100
settle_time   — last time |error| > 5% of step_amplitude (ms)
rmse          — √mean(error²) over settle window
steady_error  — mean(error) over last 20% of window
```

### FOPDT Model Fit

When enough step data is available, fit a First Order Plus Dead Time (FOPDT) model:

```
G(s) = K · exp(-L·s) / (τ·s + 1)
```

**Step response formula:**
```python
def fopdt_step(t, K, tau, L):
    """FOPDT unit step response"""
    y = np.zeros_like(t, dtype=float)
    mask = t > L
    y[mask] = K * (1.0 - np.exp(-(t[mask] - L) / tau))
    return y
```

**Parameter estimation:**
```python
from scipy.optimize import curve_fit
p0 = [1.0, 0.080, 0.015]       # K, tau, L initial guess
bounds = ([0.1, 0.005, 0.001], [10.0, 1.0, 0.200])
popt, pcov = curve_fit(fopdt_step, t_norm, resp_norm, p0=p0, bounds=bounds)
K, tau, L = popt
```

**Physical interpretation for drones:**
- `K` — process gain (how much the drone responds per unit PID input). Should be ~1.0.
- `tau` — time constant (ms). Smaller drone → smaller tau. Expected: 50-200 ms.
- `L` — dead time (ms). Sensor delay + computation. Expected: 5-30 ms.

Fit quality check: R² > 0.85 required to use FOPDT results for PID calculation.

---

## 5. PID Calculation

### Method A: SIMC (Skogestad IMC Tuning, 2003)

**Best for:** When a reliable FOPDT model can be fitted from step response data.

```
τc = max(L, 0.1·τ)   [closed-loop time constant — aggressive baseline]
Apply multiplier τc_mult (1.0=aggressive → 3.0=conservative)

Kp = (1/K) · (τ / (τc·τc_mult + L))
Ti = min(τ, 4·(τc·τc_mult + L))      [integral time constant, seconds]
Td = L / 2                             [derivative time constant, seconds]
```

**Convert to INAV gain units:**
INAV PID gains are dimensionless integers scaled to the internal PID loop timing.
```
P_inav = Kp · P_scale_factor
I_inav = Kp / Ti · dt_s · I_scale_factor
D_inav = Kp · Td / dt_s · D_scale_factor
```
Scale factors are empirically calibrated per drone class (see §7).

**Confidence:** HIGH when R² > 0.90 and ≥ 5 steps averaged.

### Method B: Ziegler-Nichols from Oscillation

**Best for:** When sustained oscillation is detected in FFT but no clean step response is available.

```
If oscillation detected at f_osc (Hz):
  Tu = 1 / f_osc               [oscillation period, seconds]
  Ku ≈ current_P · gain_margin  [estimated ultimate gain; gain_margin ≈ 1.5-2.5]

Z-N standard PID formulas:
  Kp = 0.60 · Ku
  Ti = Tu / 2.0
  Td = Tu / 8.0

Z-N gives aggressive tuning — apply 60-70% of values:
  Kp_applied = 0.65 · Kp
```

**Confidence:** MEDIUM. Z-N estimates Ku from ongoing oscillation amplitude, not a
controlled relay test, so the estimate is approximate.

### Method C: Empirical Adjustment (Fallback)

**Best for:** No clean steps, no oscillation — just noise metrics available.

Uses drone_pid.py-style heuristics:
```
D-noise high (diff-RMS > 3×floor) → reduce D by 15%
P-oscillation high (crossing rate > 100/s) → reduce P by 15%
I-bias large (|mean I| > 40) → flag for CG check, not a PID fix
Overshoot > 20% → reduce P by 10%, increase D by 10%
Rise time > 200ms → increase P by 15%
```

**Confidence:** LOW. Direction is likely correct; magnitude is a guess.

---

## 6. Altitude Stability Analysis

For barometric altitude data (`BaroAlt (cm)` column from blackbox, or GPS):

**Hover stability metric:**
```python
# During hover segments (small sticks, mid throttle)
alt_hover = baro_alt[hover_mask]
alt_rmse = sqrt(mean((alt_hover - mean(alt_hover))**2))
# Good: alt_rmse < 30 cm
# Acceptable: < 80 cm
# Poor: > 80 cm (tune navVelP/navVelI)
```

**Altitude oscillation FFT:**
Apply same Welch PSD to `BaroAlt` signal. Peak at 0.5-3 Hz indicates altitude hold
PID oscillation (navVelP or navVelI). Peak at >3 Hz indicates baro noise.

---

## 7. Scale-Aware PID Scaling

Different drone sizes need different gain ranges. The tool normalises recommendations
to the drone's class.

**Drone classes:**

| Class | Size (mm) | Weight (g) | P-osc range | D-osc range |
|---|---|---|---|---|
| micro | ≤120 | ≤100 | 120-350 Hz | 250-600 Hz |
| mini | 120-200 | 100-250 | 70-200 Hz | 150-400 Hz |
| standard | 200-280 | 250-600 | 40-130 Hz | 100-260 Hz |
| large | 280-400 | 600-1500 | 20-80 Hz | 50-150 Hz |
| heavy | >400 | >1500 | 5-40 Hz | 15-70 Hz |

**Custom size interpolation:**
```python
# Moment of inertia scales approximately as size^2 * mass
# Gain scale: larger inertia → higher gains needed for same response
ref = standard class (220mm, 450g)
inertia_ratio = (size_mm/220)**2 * (weight_g/450)
P_scale = inertia_ratio ** 0.5
I_scale = inertia_ratio ** 0.35
D_scale = inertia_ratio ** 0.45
```

**Why these exponents?**
- P scales with sqrt(inertia) rather than linearly because bandwidth also changes
- D has a stronger size dependence than P (high-freq response matters more for large drones)
- I has the weakest scaling (gravity compensation is linear with mass)

**PID reference values (standard 5" quad, 450g):**
```
Roll:  P=45, I=90,  D=35, CD=100
Pitch: P=48, I=95,  D=38, CD=110
Yaw:   P=35, I=80,  D=0,  CD=90
```
Multiply by class scale factors for other sizes.

---

## 8. Confidence Scoring

Final confidence per axis and method:

| Condition | Confidence |
|---|---|
| ≥ 8 steps, R² > 0.90, SIMC | HIGH (85-100%) |
| ≥ 5 steps, R² > 0.80, SIMC | MEDIUM-HIGH (70-85%) |
| < 5 steps or R² < 0.80, SIMC | MEDIUM (50-70%) |
| Z-N from oscillation | MEDIUM (50-65%) |
| Empirical heuristics only | LOW (30-50%) |

Below MEDIUM confidence, recommendations are directional only (±10-15%).
Above MEDIUM-HIGH, absolute values can be applied with one small step first.

---

## 9. Tuning Procedure (Recommended Order)

1. **Fly hover (30-60s, minimal stick inputs)** → gyro noise floor, altitude stability
2. **Fly ACRO, sharp roll and pitch stick inputs** → step response data for SIMC
3. **Fly ACRO, hover with no stick** → FFT of hover oscillation
4. **Run analysis** → `pid_tuner.py tune <logfile.bbl>`
5. **Apply changes one axis at a time** (roll first, then pitch, then yaw)
6. **Apply filter changes first** if FFT shows peaks > 6 dB above noise floor
7. **Repeat after each change** with a new flight

**Apply rule:** Never change more than 15% in one tuning session.

---

## 10. Known Limitations

- **EZ mode / angle mode:** Stick inputs are smoothed/limited. Step response rise times
  are artificially slow (~2-5×). Reduce threshold expectations or fly ACRO for step data.
- **Short logs:** FFT frequency resolution degrades with fewer samples. Need ≥ 2s hover
  for meaningful PSD below 10 Hz.
- **FOPDT fit:** Only valid for single-axis step inputs. Cross-coupled moves (roll+pitch)
  contaminate the model.
- **Z-N Ku estimate:** Based on current gain and observed oscillation — assumes the system
  is close to the stability boundary, which may not be true.
- **Scale factors:** Empirically derived from ~5" freestyle drones. May be off for unconventional
  configurations (coaxial, tricopter, large fixed-pitch heli).
- **Units:** `gyroADC (deg/s)` requires `blackbox_decode --unit-rotation deg/s`. Without this
  flag, gyroADC is raw ADC LSBs and the analysis is only qualitative (shape-correct, not quantitative).

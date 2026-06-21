"""
scale.py — Drone class definitions and PID gain scaling.

Drone classes define:
  - Expected oscillation frequency bands (Hz)
  - PID gain reference ranges
  - Gain scale factors relative to a standard 5" reference quad

See ALGORITHMS.md §7 for the scaling model explanation.
"""

from typing import Optional

# ── Reference drone (standard 5" freestyle quad, ~450g) ──────────────────────
# INAV default-ish PID values for a well-tuned 5" 450g quad
_REFERENCE = {
    'size_mm': 220,
    'weight_g': 450,
    'pid_ref': {
        'roll':  {'P': 45, 'I': 90,  'D': 35, 'CD': 100},
        'pitch': {'P': 48, 'I': 95,  'D': 38, 'CD': 110},
        'yaw':   {'P': 35, 'I': 80,  'D':  0, 'CD':  90},
    },
}

# ── Drone class table ─────────────────────────────────────────────────────────
# freq_p_osc : (lo, hi) Hz — expected P-oscillation frequency band
# freq_d_osc : (lo, hi) Hz — expected D-oscillation frequency band
# pid_ranges  : (lo, hi) for each gain (sanity check)

DRONE_CLASSES = {
    'micro': {
        'size_mm':    85,
        'weight_g':   75,
        'freq_p_osc': (120, 350),
        'freq_d_osc': (250, 600),
        'pid_ranges': {
            'P': (10, 60),
            'I': (20, 100),
            'D': (3,  25),
        },
        'description': 'micro (<120mm, <100g): 1.5-2" props',
    },
    'mini': {
        'size_mm':    150,
        'weight_g':   175,
        'freq_p_osc': (70, 200),
        'freq_d_osc': (150, 400),
        'pid_ranges': {
            'P': (15, 65),
            'I': (30, 110),
            'D': (6,  40),
        },
        'description': 'mini (120-200mm, 100-250g): 3" props',
    },
    'standard': {
        'size_mm':    220,
        'weight_g':   450,
        'freq_p_osc': (40, 130),
        'freq_d_osc': (100, 260),
        'pid_ranges': {
            'P': (20, 65),
            'I': (40, 120),
            'D': (10, 60),
        },
        'description': 'standard (200-280mm, 250-600g): 5" props',
    },
    'large': {
        'size_mm':    330,
        'weight_g':   900,
        'freq_p_osc': (20, 80),
        'freq_d_osc': (50, 150),
        'pid_ranges': {
            'P': (8,  45),
            'I': (20, 90),
            'D': (4,  35),
        },
        'description': 'large (280-400mm, 600-1500g): 7-8" props',
    },
    'heavy': {
        'size_mm':    500,
        'weight_g':   2500,
        'freq_p_osc': (5,  40),
        'freq_d_osc': (15, 70),
        'pid_ranges': {
            'P': (3,  25),
            'I': (8,  60),
            'D': (1,  15),
        },
        'description': 'heavy (>400mm, >1500g): 10"+ props, payload drones',
    },
}


# ── Auto-detect class from size/weight ────────────────────────────────────────
def get_drone_class(name: Optional[str] = None,
                    size_mm: Optional[float] = None,
                    weight_g: Optional[float] = None) -> dict:
    """
    Return drone class configuration.

    Priority: name > size_mm > default (standard).

    For custom size, interpolates between the two nearest classes and
    computes scale factors relative to the reference.
    """
    if name and name in DRONE_CLASSES:
        cls = DRONE_CLASSES[name].copy()
        cls['name'] = name
        cls['scale'] = _compute_scale(cls['size_mm'], cls['weight_g'])
        return cls

    if size_mm is not None:
        # Find closest class by size
        closest = min(DRONE_CLASSES.items(),
                      key=lambda kv: abs(kv[1]['size_mm'] - size_mm))
        cls = closest[1].copy()
        cls['name'] = closest[0]
        # Use actual size/weight for scale factors
        actual_size = size_mm
        actual_weight = weight_g if weight_g else cls['weight_g']
        cls['scale'] = _compute_scale(actual_size, actual_weight)
        cls['size_mm'] = actual_size
        cls['weight_g'] = actual_weight
        return cls

    # Default: standard
    cls = DRONE_CLASSES['standard'].copy()
    cls['name'] = 'standard'
    cls['scale'] = {'P': 1.0, 'I': 1.0, 'D': 1.0}
    return cls


def _compute_scale(size_mm: float, weight_g: float) -> dict:
    """
    Compute gain scale factors relative to the reference 5" 450g quad.

    Moment of inertia ∝ mass × size²
    But gain scaling is not linear with inertia — empirically:
      P_scale ≈ inertia_ratio^0.50
      I_scale ≈ inertia_ratio^0.35
      D_scale ≈ inertia_ratio^0.45
    """
    ref_size = _REFERENCE['size_mm']
    ref_weight = _REFERENCE['weight_g']

    size_ratio = size_mm / ref_size
    weight_ratio = weight_g / ref_weight
    inertia_ratio = (size_ratio ** 2) * weight_ratio

    return {
        'P': inertia_ratio ** 0.50,
        'I': inertia_ratio ** 0.35,
        'D': inertia_ratio ** 0.45,
    }


def scale_pid_recommendation(P: float, I: float, D: float, CD: float,
                              drone_class: dict, axis: str) -> dict:
    """
    Scale raw PID values to drone class ranges.

    If the SIMC/Z-N method gives normalised gains (relative to reference),
    multiply by scale factors to get absolute INAV values.
    If values are already in INAV units, clamp to drone class ranges.
    """
    scale = drone_class.get('scale', {'P': 1.0, 'I': 1.0, 'D': 1.0})
    pid_ranges = drone_class.get('pid_ranges', {'P': (3, 65), 'I': (8, 120), 'D': (1, 60)})

    P_scaled = round(P * scale['P'])
    I_scaled = round(I * scale['I'])
    D_scaled = round(D * scale['D'])
    CD_scaled = round(CD)  # CD (cross-term) not scaled by size

    # Clamp to class ranges
    P_scaled = int(max(pid_ranges['P'][0], min(pid_ranges['P'][1], P_scaled)))
    I_scaled = int(max(pid_ranges['I'][0], min(pid_ranges['I'][1], I_scaled)))
    D_scaled = int(max(pid_ranges['D'][0], min(pid_ranges['D'][1], D_scaled)))

    return {'P': P_scaled, 'I': I_scaled, 'D': D_scaled, 'CD': int(CD_scaled)}


def estimate_motor_freq(drone_class: dict,
                        kv: Optional[float] = None,
                        voltage: Optional[float] = None,
                        poles: int = 14) -> Optional[float]:
    """
    Estimate motor electrical frequency for notch filter classification.

    motor_rpm = kv * voltage
    motor_electrical_hz = motor_rpm / 60 * (poles / 2)

    If kv/voltage not given, returns None.
    """
    if kv is None or voltage is None:
        return None
    rpm = kv * voltage
    return rpm / 60.0 * (poles / 2)


def print_class_info(drone_class: dict) -> None:
    """Print drone class info to stdout."""
    name = drone_class.get('name', 'custom')
    desc = drone_class.get('description', name)
    scale = drone_class.get('scale', {})
    print(f"  Drone class : {name.upper()} — {desc}")
    print(f"  Size        : {drone_class['size_mm']} mm diagonal")
    print(f"  Weight      : {drone_class['weight_g']} g")
    print(f"  P-osc band  : {drone_class['freq_p_osc'][0]}–{drone_class['freq_p_osc'][1]} Hz")
    print(f"  D-osc band  : {drone_class['freq_d_osc'][0]}–{drone_class['freq_d_osc'][1]} Hz")
    if scale:
        print(f"  Gain scale  : P×{scale.get('P',1):.2f}  I×{scale.get('I',1):.2f}  D×{scale.get('D',1):.2f}")

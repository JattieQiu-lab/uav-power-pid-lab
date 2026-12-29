"""Control-system time-domain step metrics and frequency-domain Bode stability analysis."""

from __future__ import annotations

from dataclasses import dataclass
import math

from .pid import PIDConfig
from .quadrotor import QuadrotorParams


@dataclass
class StepMetrics:
    """Standard control engineering step-response performance metrics."""

    rise_time_s: float
    settling_time_2pct_s: float
    overshoot_pct: float
    steady_state_error: float
    peak_value: float
    itae: float


@dataclass
class BodeMetrics:
    """Open-loop frequency-domain stability margins."""

    gain_crossover_hz: float
    phase_margin_deg: float
    phase_crossover_hz: float | None
    gain_margin_db: float
    freqs_hz: list[float]
    mag_db: list[float]
    phase_deg: list[float]


def compute_step_metrics(
    time: list[float],
    ref: list[float],
    resp: list[float],
    step_start_s: float = 0.5,
    window_end_s: float = 2.4,
) -> StepMetrics:
    """Compute Rise Time (10%-90%), 2% Settling Time, Overshoot, Ess, and ITAE."""
    indices = [i for i, t in enumerate(time) if step_start_s <= t <= window_end_s]
    if len(indices) < 5:
        raise ValueError("Insufficient samples in step response window.")

    target = ref[indices[-1]]
    if abs(target) < 1e-9:
        raise ValueError("Target step amplitude must be non-zero.")

    t_seg = [time[i] - step_start_s for i in indices]
    y_seg = [resp[i] for i in indices]

    t10 = None
    t90 = None
    for t_val, y_val in zip(t_seg, y_seg):
        frac = y_val / target
        if t10 is None and frac >= 0.10:
            t10 = t_val
        if t90 is None and frac >= 0.90:
            t90 = t_val
            break

    rise_time = (t90 - t10) if (t10 is not None and t90 is not None) else float("nan")

    peak = max(y_seg) if target > 0 else min(y_seg)
    overshoot = max(0.0, ((peak - target) / abs(target)) * 100.0) if target > 0 else max(
        0.0, ((target - peak) / abs(target)) * 100.0
    )

    band = 0.02 * abs(target)
    settling_time = t_seg[-1]
    for idx in range(len(t_seg) - 1, -1, -1):
        if abs(y_seg[idx] - target) > band:
            settling_time = t_seg[min(idx + 1, len(t_seg) - 1)]
            break

    ess = target - y_seg[-1]

    # Integral of Time-weighted Absolute Error (ITAE)
    itae = 0.0
    for i in range(1, len(t_seg)):
        dt = t_seg[i] - t_seg[i - 1]
        itae += t_seg[i] * abs(target - y_seg[i]) * dt

    return StepMetrics(
        rise_time_s=round(rise_time, 4),
        settling_time_2pct_s=round(settling_time, 4),
        overshoot_pct=round(overshoot, 2),
        steady_state_error=round(ess, 4),
        peak_value=round(peak, 3),
        itae=round(itae, 4),
    )


def compute_bode_metrics(
    plant: QuadrotorParams,
    pid: PIDConfig,
    f_min_hz: float = 0.05,
    f_max_hz: float = 100.0,
    n_points: int = 240,
) -> BodeMetrics:
    """Compute open-loop L(jw) = C(jw) * G_motor(jw) * G_roll(jw) Bode plot and margins."""
    freqs_hz: list[float] = []
    mag_db: list[float] = []
    phase_deg: list[float] = []

    log_min = math.log10(f_min_hz)
    log_max = math.log10(f_max_hz)

    for k in range(n_points):
        f = 10.0 ** (log_min + (log_max - log_min) * k / (n_points - 1))
        w = 2.0 * math.pi * f
        s = complex(0.0, w)

        # PID controller with filtered derivative: Kp + Ki/s + Kd*s/(tau*s + 1)
        c_s = pid.kp + (pid.ki / s) + (pid.kd * s) / (pid.deriv_filter_tau * s + 1.0)
        # Motor + ESC lag: 1 / (tau_m * s + 1)
        g_motor = 1.0 / (plant.motor_tau * s + 1.0)
        # Roll plant: 1 / (Ixx * s^2 + b * s)
        g_roll = 1.0 / (plant.ixx * (s ** 2) + plant.drag_coeff * s)

        loop_tf = c_s * g_motor * g_roll
        mag = abs(loop_tf)
        db = 20.0 * math.log10(max(mag, 1e-12))
        ph = math.degrees(math.atan2(loop_tf.imag, loop_tf.real))
        if ph > 0.0:
            ph -= 360.0

        freqs_hz.append(f)
        mag_db.append(db)
        phase_deg.append(ph)

    # Gain crossover (|L| = 0 dB)
    w_gc = float("nan")
    pm = float("nan")
    for i in range(1, len(mag_db)):
        if mag_db[i - 1] >= 0.0 >= mag_db[i]:
            frac = (0.0 - mag_db[i - 1]) / (mag_db[i] - mag_db[i - 1] - 1e-12)
            w_gc = freqs_hz[i - 1] + frac * (freqs_hz[i] - freqs_hz[i - 1])
            ph_gc = phase_deg[i - 1] + frac * (phase_deg[i] - phase_deg[i - 1])
            pm = 180.0 + ph_gc
            break

    # Phase crossover (angle(L) = -180 deg)
    w_pc: float | None = None
    gm_db = float("inf")
    for i in range(1, len(phase_deg)):
        if phase_deg[i - 1] >= -180.0 >= phase_deg[i]:
            frac = (-180.0 - phase_deg[i - 1]) / (phase_deg[i] - phase_deg[i - 1] - 1e-12)
            w_pc = freqs_hz[i - 1] + frac * (freqs_hz[i] - freqs_hz[i - 1])
            mag_pc = mag_db[i - 1] + frac * (mag_db[i] - mag_db[i - 1])
            gm_db = -mag_pc
            break

    return BodeMetrics(
        gain_crossover_hz=round(w_gc, 3),
        phase_margin_deg=round(pm, 2),
        phase_crossover_hz=round(w_pc, 3) if w_pc is not None else None,
        gain_margin_db=round(gm_db, 2) if math.isfinite(gm_db) else float("inf"),
        freqs_hz=freqs_hz,
        mag_db=mag_db,
        phase_deg=phase_deg,
    )

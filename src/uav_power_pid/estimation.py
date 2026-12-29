"""State estimation (Kalman Filter) and Optimal Control (LQR) vs PID benchmark."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import random

from .analysis import StepMetrics, compute_step_metrics
from .quadrotor import QuadrotorParams, default_wind_gust


@dataclass
class KalmanResult:
    """Outputs of 2-state attitude Kalman filter fusing noisy gyro + accel."""

    time: list[float] = field(default_factory=list)
    true_deg: list[float] = field(default_factory=list)
    accel_meas_deg: list[float] = field(default_factory=list)
    kf_est_deg: list[float] = field(default_factory=list)
    raw_rmse_deg: float = 0.0
    kf_rmse_deg: float = 0.0
    noise_reduction_pct: float = 0.0


@dataclass
class LQRComparisonResult:
    """Side-by-side step & disturbance benchmark of LQR vs tuned PID."""

    lqr_gains: tuple[float, float]
    lqr_metrics: StepMetrics
    lqr_max_wind_dev_deg: float
    lqr_control_energy: float
    pid_metrics: StepMetrics
    pid_max_wind_dev_deg: float
    pid_control_energy: float


class AttitudeKalmanFilter:
    """2-state linear Kalman filter [angle_rad, gyro_bias_rps] for MEMS IMU fusion."""

    def __init__(
        self,
        q_angle: float = 1e-4,
        q_bias: float = 3e-5,
        r_measure: float = 0.035,
    ) -> None:
        self.q_angle = q_angle
        self.q_bias = q_bias
        self.r_measure = r_measure
        self.angle = 0.0
        self.bias = 0.0
        self.p00 = 0.1
        self.p01 = 0.0
        self.p10 = 0.0
        self.p11 = 0.1

    def update(self, accel_angle_rad: float, gyro_rate_rps: float, dt: float) -> float:
        # Predict step
        rate = gyro_rate_rps - self.bias
        self.angle += dt * rate

        self.p00 += dt * (dt * self.p11 - self.p01 - self.p10 + self.q_angle)
        self.p01 -= dt * self.p11
        self.p10 -= dt * self.p11
        self.p11 += self.q_bias * dt

        # Update step
        s = self.p00 + self.r_measure
        k0 = self.p00 / s
        k1 = self.p10 / s

        y = accel_angle_rad - self.angle
        self.angle += k0 * y
        self.bias += k1 * y

        p00_temp = self.p00
        p01_temp = self.p01
        self.p00 -= k0 * p00_temp
        self.p01 -= k0 * p01_temp
        self.p10 -= k1 * p00_temp
        self.p11 -= k1 * p01_temp
        return self.angle


def run_kalman_benchmark(
    time: list[float],
    true_roll_deg: list[float],
    true_rate_dps: list[float],
    seed: int = 42,
) -> KalmanResult:
    """Inject realistic MEMS accel noise (2.2 deg std) + gyro bias drift and run KF."""
    rng = random.Random(seed)
    kf = AttitudeKalmanFilter()

    accel_meas_deg: list[float] = []
    kf_est_deg: list[float] = []
    gyro_bias_dps = 1.8

    for i, t in enumerate(time):
        dt = (time[i] - time[i - 1]) if i > 0 else 0.005
        acc_deg = true_roll_deg[i] + rng.gauss(0.0, 2.2)
        gyro_dps = true_rate_dps[i] + gyro_bias_dps + rng.gauss(0.0, 0.6)

        est_rad = kf.update(math.radians(acc_deg), math.radians(gyro_dps), dt)
        accel_meas_deg.append(acc_deg)
        kf_est_deg.append(math.degrees(est_rad))

    n = len(time)
    raw_rmse = math.sqrt(sum((a - b) ** 2 for a, b in zip(accel_meas_deg, true_roll_deg)) / n)
    kf_rmse = math.sqrt(sum((a - b) ** 2 for a, b in zip(kf_est_deg, true_roll_deg)) / n)
    reduction = (1.0 - kf_rmse / max(raw_rmse, 1e-9)) * 100.0

    return KalmanResult(
        time=list(time),
        true_deg=list(true_roll_deg),
        accel_meas_deg=accel_meas_deg,
        kf_est_deg=kf_est_deg,
        raw_rmse_deg=round(raw_rmse, 3),
        kf_rmse_deg=round(kf_rmse, 3),
        noise_reduction_pct=round(reduction, 1),
    )


def solve_roll_lqr(
    params: QuadrotorParams,
    q_angle: float = 12.0,
    q_rate: float = 0.25,
    r_ctrl: float = 1.8,
) -> tuple[float, float]:
    """Solve 2x2 continuous-time Riccati equation for roll plant via discrete iteration."""
    dt = 0.002
    a00, a01 = 1.0, dt
    a10, a11 = 0.0, 1.0 - (params.drag_coeff / params.ixx) * dt
    b0, b1 = 0.0, dt / params.ixx

    r_d = r_ctrl * dt
    p00, p01, p11 = q_angle, 0.0, q_rate
    for _ in range(3000):
        # B^T P B + R_d
        denom = b1 * b1 * p11 + r_d
        # K = denom^-1 * B^T P A
        k0 = (b1 * (p01 * a00 + p11 * a10)) / denom
        k1 = (b1 * (p01 * a01 + p11 * a11)) / denom

        # A_cl = A - B K
        c00, c01 = a00, a01
        c10, c11 = a10 - b1 * k0, a11 - b1 * k1

        # P_next = Q*dt + K^T R_d K + A_cl^T P A_cl
        ap00 = c00 * p00 + c10 * p01
        ap01 = c00 * p01 + c10 * p11
        ap10 = c01 * p00 + c11 * p01
        ap11 = c01 * p01 + c11 * p11

        p00 = q_angle * dt + r_d * k0 * k0 + c00 * ap00 + c10 * ap01
        p01 = r_d * k0 * k1 + c00 * ap10 + c10 * ap11
        p11 = q_rate * dt + r_d * k1 * k1 + c01 * ap10 + c11 * ap11

    denom = b1 * b1 * p11 + r_d
    k_angle = (b1 * (p01 * a00 + p11 * a10)) / denom
    k_rate = (b1 * (p01 * a01 + p11 * a11)) / denom
    return (round(k_angle, 4), round(k_rate, 4))


def run_lqr_vs_pid_benchmark(
    params: QuadrotorParams,
    pid_time: list[float],
    pid_ref_deg: list[float],
    pid_roll_deg: list[float],
    pid_torque_nm: list[float],
) -> LQRComparisonResult:
    """Simulate LQR + integral trim on identical roll step & wind gust and compare to PID."""
    k_phi, k_p = solve_roll_lqr(params)
    dt = 0.005
    steps = len(pid_time) - 1

    phi, p_rate, tau_act = 0.0, 0.0, 0.0
    lqr_roll_deg: list[float] = []
    lqr_torque: list[float] = []

    for idx in range(steps + 1):
        t = pid_time[idx]
        ref_rad = math.radians(pid_ref_deg[idx])
        d_wind = default_wind_gust(t)

        u = k_phi * (ref_rad - phi) - k_p * p_rate
        u = max(-params.max_torque_nm, min(params.max_torque_nm, u))

        lqr_roll_deg.append(math.degrees(phi))
        lqr_torque.append(u)

        # RK4 step
        def deriv(s: tuple[float, float, float]) -> tuple[float, float, float]:
            return (
                s[1],
                (s[2] + d_wind - params.drag_coeff * s[1]) / params.ixx,
                (u - s[2]) / params.motor_tau,
            )

        s0 = (phi, p_rate, tau_act)
        k1 = deriv(s0)
        k2 = deriv(tuple(s0[i] + 0.5 * dt * k1[i] for i in range(3)))
        k3 = deriv(tuple(s0[i] + 0.5 * dt * k2[i] for i in range(3)))
        k4 = deriv(tuple(s0[i] + dt * k3[i] for i in range(3)))
        phi += (dt / 6.0) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        p_rate += (dt / 6.0) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        tau_act += (dt / 6.0) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])

    lqr_step = compute_step_metrics(pid_time, pid_ref_deg, lqr_roll_deg)
    pid_step = compute_step_metrics(pid_time, pid_ref_deg, pid_roll_deg)

    wind_idx = [i for i, t in enumerate(pid_time) if 2.5 <= t <= 3.5]
    lqr_wind_dev = max(abs(lqr_roll_deg[i] - pid_ref_deg[i]) for i in wind_idx)
    pid_wind_dev = max(abs(pid_roll_deg[i] - pid_ref_deg[i]) for i in wind_idx)

    lqr_energy = sum(u * u * dt for u in lqr_torque)
    pid_energy = sum(u * u * dt for u in pid_torque_nm)

    return LQRComparisonResult(
        lqr_gains=(k_phi, k_p),
        lqr_metrics=lqr_step,
        lqr_max_wind_dev_deg=round(lqr_wind_dev, 3),
        lqr_control_energy=round(lqr_energy, 4),
        pid_metrics=pid_step,
        pid_max_wind_dev_deg=round(pid_wind_dev, 3),
        pid_control_energy=round(pid_energy, 4),
    )

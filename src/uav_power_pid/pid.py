"""Discrete-time PID controller with conditional anti-windup and derivative LPF."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PIDConfig:
    """Configuration parameters for a discrete-time PID controller."""

    kp: float
    ki: float
    kd: float
    out_min: float = -10.0
    out_max: float = 10.0
    deriv_filter_tau: float = 0.02  # Low-pass filter time constant (s)
    anti_windup: bool = True


class PIDController:
    """Industrial-grade discrete PID with derivative-on-measurement and anti-windup."""

    def __init__(self, config: PIDConfig) -> None:
        self.cfg = config
        self.integral: float = 0.0
        self.prev_measurement: float | None = None
        self.deriv_filtered: float = 0.0

    def reset(self) -> None:
        self.integral = 0.0
        self.prev_measurement = None
        self.deriv_filtered = 0.0

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """Compute control effort u(k) given setpoint, measurement, and step dt."""
        if dt <= 0.0:
            raise ValueError("Time step dt must be positive.")

        error = setpoint - measurement

        # Proportional term
        p_term = self.cfg.kp * error

        # Derivative on measurement (avoids derivative kick on setpoint steps)
        if self.prev_measurement is None:
            raw_deriv = 0.0
        else:
            raw_deriv = -(measurement - self.prev_measurement) / dt
        self.prev_measurement = measurement

        # First-order low-pass filter on derivative term
        tau = self.cfg.deriv_filter_tau
        if tau > 0.0:
            alpha = dt / (tau + dt)
            self.deriv_filtered += alpha * (raw_deriv - self.deriv_filtered)
        else:
            self.deriv_filtered = raw_deriv
        d_term = self.cfg.kd * self.deriv_filtered

        # Candidate integral update
        candidate_integral = self.integral + error * dt
        i_term = self.cfg.ki * candidate_integral

        u_unsat = p_term + i_term + d_term
        u_sat = max(self.cfg.out_min, min(self.cfg.out_max, u_unsat))

        # Conditional integration (clamping anti-windup)
        if self.cfg.anti_windup:
            is_saturated_high = u_unsat > self.cfg.out_max and error > 0.0
            is_saturated_low = u_unsat < self.cfg.out_min and error < 0.0
            if not (is_saturated_high or is_saturated_low):
                self.integral = candidate_integral
        else:
            self.integral = candidate_integral

        return u_sat

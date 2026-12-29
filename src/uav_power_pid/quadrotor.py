"""Quadrotor attitude (roll/pitch) & altitude dynamics with RK4 numerical integration."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Callable

from .pid import PIDConfig, PIDController


@dataclass
class QuadrotorParams:
    """Physical parameters of a 450mm-class research quadrotor."""

    mass_kg: float = 1.25          # Total takeoff mass (kg)
    ixx: float = 0.0142            # Roll moment of inertia (kg*m^2)
    arm_length_m: float = 0.225    # Center-to-motor arm length (m)
    drag_coeff: float = 0.08       # Rotational aerodynamic damping (N*m*s/rad)
    linear_drag: float = 0.25      # Vertical aerodynamic drag (N*s/m)
    motor_tau: float = 0.035       # Brushless motor + ESC first-order lag (s)
    max_torque_nm: float = 2.8     # Max roll differential torque (N*m)
    max_thrust_n: float = 28.0     # Max total collective thrust (N)
    hover_power_w: float = 165.0   # Hover electrical power draw (W)
    gravity: float = 9.81          # m/s^2


@dataclass
class SimResult:
    """Time-series outputs from a quadrotor closed-loop simulation."""

    time: list[float] = field(default_factory=list)
    roll_ref_deg: list[float] = field(default_factory=list)
    roll_deg: list[float] = field(default_factory=list)
    roll_rate_dps: list[float] = field(default_factory=list)
    alt_ref_m: list[float] = field(default_factory=list)
    alt_m: list[float] = field(default_factory=list)
    torque_cmd_nm: list[float] = field(default_factory=list)
    thrust_cmd_n: list[float] = field(default_factory=list)
    wind_torque_nm: list[float] = field(default_factory=list)
    total_power_w: list[float] = field(default_factory=list)


def default_wind_gust(t: float) -> float:
    """Deterministic lateral wind-gust torque disturbance (N*m) between 2.5s and 3.1s."""
    if 2.5 <= t <= 3.1:
        phase = (t - 2.5) / 0.6
        return 0.42 * math.sin(math.pi * phase)
    return 0.0


class QuadrotorSim:
    """Closed-loop quadrotor roll & altitude simulator using RK4 integration."""

    def __init__(
        self,
        params: QuadrotorParams | None = None,
        roll_pid: PIDConfig | None = None,
        alt_pid: PIDConfig | None = None,
    ) -> None:
        self.params = params or QuadrotorParams()
        self.roll_ctrl = PIDController(
            roll_pid
            or PIDConfig(
                kp=1.55,
                ki=0.12,
                kd=0.22,
                out_min=-self.params.max_torque_nm,
                out_max=self.params.max_torque_nm,
                deriv_filter_tau=0.012,
            )
        )
        self.alt_ctrl = PIDController(
            alt_pid
            or PIDConfig(
                kp=11.0,
                ki=3.2,
                kd=5.8,
                out_min=-self.params.mass_kg * self.params.gravity,
                out_max=self.params.max_thrust_n - self.params.mass_kg * self.params.gravity,
                deriv_filter_tau=0.02,
            )
        )

    def _derivatives(
        self,
        state: tuple[float, float, float, float, float, float],
        u_torque: float,
        u_thrust: float,
        d_wind: float,
    ) -> tuple[float, float, float, float, float, float]:
        phi, p_rate, tau_act, z, vz, f_act = state
        pr = self.params

        # Attitude dynamics (roll)
        dphi = p_rate
        dp = (tau_act + d_wind - pr.drag_coeff * p_rate) / pr.ixx
        dtau_act = (u_torque - tau_act) / pr.motor_tau

        # Altitude dynamics (coupled with roll tilt cos(phi))
        dz = vz
        dvz = (f_act * math.cos(phi) - pr.mass_kg * pr.gravity - pr.linear_drag * vz) / pr.mass_kg
        df_act = (u_thrust - f_act) / pr.motor_tau

        return (dphi, dp, dtau_act, dz, dvz, df_act)

    def run(
        self,
        duration_s: float = 6.0,
        dt: float = 0.005,
        roll_ref_fn: Callable[[float], float] | None = None,
        alt_ref_fn: Callable[[float], float] | None = None,
        wind_fn: Callable[[float], float] | None = None,
    ) -> SimResult:
        """Run closed-loop simulation and return time-series telemetry."""
        self.roll_ctrl.reset()
        self.alt_ctrl.reset()

        roll_ref = roll_ref_fn or (lambda t: 15.0 if t >= 0.5 else 0.0)
        alt_ref = alt_ref_fn or (lambda t: 2.0 if t >= 0.2 else 0.0)
        wind = wind_fn or default_wind_gust

        hover_thrust = self.params.mass_kg * self.params.gravity
        # State: (phi_rad, roll_rate_rps, act_torque, z_m, vz_mps, act_thrust)
        state = (0.0, 0.0, 0.0, 0.0, 0.0, hover_thrust)

        steps = int(round(duration_s / dt))
        res = SimResult()

        for k in range(steps + 1):
            t = k * dt
            r_ref_deg = roll_ref(t)
            r_ref_rad = math.radians(r_ref_deg)
            z_ref_m = alt_ref(t)
            d_wind = wind(t)

            phi, p_rate, tau_act, z, vz, f_act = state

            u_torque = self.roll_ctrl.update(r_ref_rad, phi, dt)
            u_thrust_delta = self.alt_ctrl.update(z_ref_m, z, dt)
            u_thrust = max(0.0, min(self.params.max_thrust_n, hover_thrust + u_thrust_delta))

            # Estimate electrical power draw: P ~ P_hover * (T / T_hover)^1.5 + differential torque power
            thrust_ratio = max(0.1, f_act / hover_thrust)
            elec_power = self.params.hover_power_w * (thrust_ratio ** 1.5) + 18.0 * abs(tau_act)

            res.time.append(round(t, 5))
            res.roll_ref_deg.append(r_ref_deg)
            res.roll_deg.append(math.degrees(phi))
            res.roll_rate_dps.append(math.degrees(p_rate))
            res.alt_ref_m.append(z_ref_m)
            res.alt_m.append(z)
            res.torque_cmd_nm.append(u_torque)
            res.thrust_cmd_n.append(u_thrust)
            res.wind_torque_nm.append(d_wind)
            res.total_power_w.append(elec_power)

            # RK4 integration step
            k1 = self._derivatives(state, u_torque, u_thrust, d_wind)
            s2 = tuple(state[i] + 0.5 * dt * k1[i] for i in range(6))
            k2 = self._derivatives(s2, u_torque, u_thrust, d_wind)
            s3 = tuple(state[i] + 0.5 * dt * k2[i] for i in range(6))
            k3 = self._derivatives(s3, u_torque, u_thrust, d_wind)
            s4 = tuple(state[i] + dt * k3[i] for i in range(6))
            k4 = self._derivatives(s4, u_torque, u_thrust, d_wind)

            state = tuple(
                state[i] + (dt / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i])
                for i in range(6)
            )

        return res

"""Coupled 4S LiPo battery & synchronous DC-DC Buck converter power-stage model."""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class BuckParams:
    """Parameters for a 4S LiPo -> 5V Avionics Synchronous Buck Converter."""

    v_bat_ocv: float = 15.6        # 4S LiPo open-circuit voltage (V)
    r_bat_internal: float = 0.045  # Battery pack internal resistance (Ohm)
    v_out_ref: float = 5.0         # Target regulated avionics rail (V)
    inductance_h: float = 22e-6    # Main inductor L (22 uH)
    capacitance_f: float = 100e-6  # Output capacitor C (100 uF)
    c_esr_ohm: float = 0.012       # Output capacitor ESR (Ohm)
    l_dcr_ohm: float = 0.014       # Shielded power inductor DCR (Ohm)
    rds_on_high: float = 0.010     # High-side MOSFET Rds(on) (Ohm)
    rds_on_low: float = 0.008      # Low-side sync MOSFET Rds(on) (Ohm)
    f_sw_hz: float = 250_000.0     # Switching frequency (250 kHz)
    t_rise_fall_s: float = 8e-9    # MOSFET switching transition time (8 ns)
    avionics_base_a: float = 1.8   # Flight controller + companion computer base current (A)
    servo_gain_a_per_nm: float = 0.65  # Extra 5V rail load correlated with control effort


@dataclass
class BuckSimResult:
    """Time-series power-stage telemetry synchronized with flight simulation."""

    time: list[float] = field(default_factory=list)
    v_bus_v: list[float] = field(default_factory=list)
    i_bat_a: list[float] = field(default_factory=list)
    duty_cycle: list[float] = field(default_factory=list)
    v_out_v: list[float] = field(default_factory=list)
    i_load_a: list[float] = field(default_factory=list)
    delta_il_a: list[float] = field(default_factory=list)
    delta_vout_mv: list[float] = field(default_factory=list)
    efficiency_pct: list[float] = field(default_factory=list)
    power_loss_w: list[float] = field(default_factory=list)
    mode: list[str] = field(default_factory=list)


def simulate_buck_coupled(
    time: list[float],
    total_propulsion_power_w: list[float],
    torque_cmd_nm: list[float],
    params: BuckParams | None = None,
) -> BuckSimResult:
    """Simulate battery voltage sag and synchronous Buck converter regulation."""
    p = params or BuckParams()
    res = BuckSimResult()

    v_out = p.v_out_ref
    i_l_avg = p.avionics_base_a
    kp_v = 0.14
    ki_v = 32.0
    v_int = 0.0

    for idx, t in enumerate(time):
        dt = (time[idx] - time[idx - 1]) if idx > 0 else 0.005
        p_prop = total_propulsion_power_w[idx]
        tau_abs = abs(torque_cmd_nm[idx])

        # 5V avionics rail load current
        i_load = p.avionics_base_a + p.servo_gain_a_per_nm * tau_abs

        # Battery bus voltage sag due to propulsion + avionics current draw
        # Solve V_bus * (V_ocv - V_bus) / R_bat = P_total via one Newton step from V_ocv
        p_total_est = p_prop + p.v_out_ref * i_load / 0.92
        disc = max(1.0, p.v_bat_ocv ** 2 - 4.0 * p.r_bat_internal * p_total_est)
        v_bus = 0.5 * (p.v_bat_ocv + disc ** 0.5)
        i_bat = (p.v_bat_ocv - v_bus) / p.r_bat_internal

        # Voltage-mode PI compensator for Buck duty cycle
        v_err = p.v_out_ref - v_out
        v_int = max(-0.25, min(0.25, v_int + v_err * dt))
        d_ff = p.v_out_ref / max(v_bus, 1.0)
        duty = max(0.05, min(0.95, d_ff + kp_v * v_err + ki_v * v_int))

        # Steady-state + transient averaged Buck response
        r_path = p.l_dcr_ohm + duty * p.rds_on_high + (1.0 - duty) * p.rds_on_low
        v_out_target = duty * v_bus - i_load * r_path
        # First-order closed-loop LC + compensator tracking at macro timestep
        v_out += (v_out_target - v_out) * min(1.0, dt / 0.0025)
        i_l_avg = i_load

        # Peak-to-peak inductor ripple current: dI_L = (V_bus - V_out) * D / (L * f_sw)
        delta_il = max(0.0, (v_bus - v_out) * duty / (p.inductance_h * p.f_sw_hz))

        # Output voltage ripple (capacitive + ESR contribution)
        dv_cap = delta_il / (8.0 * p.capacitance_f * p.f_sw_hz)
        dv_esr = delta_il * p.c_esr_ohm
        delta_vout_mv = (dv_cap + dv_esr) * 1000.0

        # Power loss breakdown (conduction + switching + quiescent)
        i_rms_sq = i_l_avg ** 2 + (delta_il ** 2) / 12.0
        p_cond_hs = duty * i_rms_sq * p.rds_on_high
        p_cond_ls = (1.0 - duty) * i_rms_sq * p.rds_on_low
        p_cond_l = i_rms_sq * p.l_dcr_ohm
        p_sw = 0.5 * v_bus * i_l_avg * (2.0 * p.t_rise_fall_s) * p.f_sw_hz
        p_quiescent = 0.06  # Gate driver + controller IC quiescent loss (W)
        p_loss = p_cond_hs + p_cond_ls + p_cond_l + p_sw + p_quiescent

        p_out = max(0.01, v_out * i_load)
        eff = 100.0 * p_out / (p_out + p_loss)
        mode = "CCM" if i_l_avg >= 0.5 * delta_il else "DCM"

        res.time.append(t)
        res.v_bus_v.append(v_bus)
        res.i_bat_a.append(i_bat)
        res.duty_cycle.append(duty)
        res.v_out_v.append(v_out)
        res.i_load_a.append(i_load)
        res.delta_il_a.append(delta_il)
        res.delta_vout_mv.append(delta_vout_mv)
        res.efficiency_pct.append(eff)
        res.power_loss_w.append(p_loss)
        res.mode.append(mode)

    return res

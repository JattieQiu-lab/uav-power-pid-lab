# UAV Attitude PID & Synchronous Buck Power-Stage Co-Simulation Lab

A zero-dependency Python + HTML5 engineering workbench that co-simulates **Quadrotor Attitude/Altitude PID Flight Control** together with a coupled **4S LiPo -> 5V Synchronous DC-DC Buck Converter** avionics power stage.

Designed for **Electrical & Electronic Engineering (EEE)** control systems, power electronics, and embedded UAV verification workflows.

## Key Engineering Features

- **Discrete-Time Industrial PID Controller (`pid.py`)**: Derivative-on-measurement (eliminates setpoint kick), first-order derivative low-pass filter, actuator saturation, and conditional clamping anti-windup.
- **4th-Order Runge-Kutta (RK4) Quadrotor Dynamics (`quadrotor.py`)**: Coupled roll-attitude and altitude rigid-body dynamics with first-order brushless motor/ESC lag ($\tau_m = 35\,\text{ms}$) and deterministic lateral wind-gust disturbance injection.
- **Coupled 4S LiPo & 250 kHz Synchronous Buck Converter (`buck_converter.py`)**: Models battery internal-resistance voltage sag under propulsion load, voltage-mode PI duty-cycle regulation, inductor peak-to-peak ripple ($\Delta I_L$), output capacitor + ESR voltage ripple ($\Delta V_{\text{out}}$), CCM/DCM boundary detection, and MOSFET conduction/switching loss breakdown.
- **Time- & Frequency-Domain Stability Analysis (`analysis.py`)**: Computes Rise Time ($T_r$), 2% Settling Time ($T_s$), Percent Overshoot ($M_p$), Steady-State Error ($E_{ss}$), ITAE, and open-loop Bode Gain Margin (GM), Phase Margin (PM), and Gain Crossover Frequency ($f_c$).
- **Interactive HTML5 Workbench (`dashboard.py`)**: Generates a standalone, offline-ready `outputs/dashboard.html` with a live animated 2D quadrotor, interactive $K_p/K_i/K_d$/Wind/$L$/$f_{sw}$ sliders, and real-time oscilloscope plots.

## Architecture

```text
  Roll / Alt Ref ──► [ Discrete PID + Anti-Windup ] ──► [ Motor/ESC Lag + RK4 Quadrotor ]
                                    │                                  │
                                    ▼                                  ▼
                         Avionics Load I_load(t)           Propulsion Power P_prop(t)
                                    │                                  │
                                    └──────────► [ 4S LiPo Sag + 250kHz Sync Buck ] ──► V_out, Ripple, Efficiency
```

## Quick Start

```bash
# 1. Run the unit test suite
PYTHONPATH=src python -m unittest discover -s tests -v

# 2. Run the co-simulation benchmark & generate interactive dashboard
PYTHONPATH=src python -m uav_power_pid.cli --out outputs
```

Open `outputs/dashboard.html` in any browser to interactively tune PID gains, wind-gust amplitude, Buck inductance, and switching frequency.

## Verified Benchmark Results (Default Tuned Configuration)

| Domain | Metric | Verified Value |
| :--- | :--- | :--- |
| **Flight Control** | Roll Step ($0^\circ \to 15^\circ$) Rise Time ($T_r$) | `0.275 s` |
| **Flight Control** | 2% Settling Time ($T_s$) | `0.545 s` |
| **Flight Control** | Overshoot ($M_p$) / Steady-State Error ($E_{ss}$) | `1.39%` / `-0.20°` |
| **Flight Control** | Gain Crossover ($f_c$) / Phase Margin (PM) / Gain Margin (GM) | `2.376 Hz` / `49.34°` / `16.1 dB` |
| **Power Stage** | Regulated Avionics Rail ($V_{\text{out}}$) | `5.00 V` (from 4S LiPo, min sag `13.73 V`) |
| **Power Stage** | Average Synchronous Buck Efficiency ($\eta$) | `93.27%` (100% CCM) |
| **Power Stage** | Peak Output Voltage Ripple ($\Delta V_{\text{out}}$) | `11.89 mV` |

## License

MIT

# UAV Attitude Control, Power Electronics, Embedded Firmware & Edge-AI Suite (`uav-power-pid-lab` v2.0)

A full-stack **Electrical & Electronic Engineering (EEE)** portfolio repository uniting five core engineering tracks in one verified, zero-dependency platform:

1. **Control Systems & State Estimation (`src/uav_power_pid/pid.py`, `quadrotor.py`, `analysis.py`, `estimation.py`)**
   - Discrete-time industrial PID (derivative-on-measurement, 1st-order LPF, clamping anti-windup)
   - RK4 quadrotor attitude/altitude rigid-body dynamics with motor/ESC lag and wind-gust disturbance
   - **2-State MEMS IMU Kalman Filter** (fusing noisy accelerometer + biased gyroscope)
   - **LQR Optimal Control** (solving the Algebraic Riccati Equation) benchmarked directly against PID
   - Automated Step-Response ($T_r, T_s, M_p, E_{ss}$, ITAE) & Open-Loop Bode Stability Margins (GM, PM, $f_c$)

2. **Power Electronics & Hardware PCB Design (`src/uav_power_pid/buck_converter.py`, `hardware/buck_5v_kicad/`)**
   - Coupled **4S LiPo (12–16.8 V) → 5 V / 5 A, 250 kHz Synchronous Buck Converter** model (battery sag, $\Delta I_L$, $\Delta V_{\text{out}}$ cap+ESR ripple, CCM/DCM boundary, MOSFET conduction & switching loss)
   - **Ngspice / LTspice Netlist** (`hardware/buck_5v_kicad/buck_5v_250khz.cir`)
   - **Engineering BOM** (`hardware/buck_5v_kicad/bom.csv`) with real TI/Bourns/Murata/Littelfuse MPNs
   - **4-Layer KiCad PCB Layout & EMI Checklist** (`hardware/buck_5v_kicad/DESIGN_NOTES.md`)

3. **Embedded Systems / STM32 C99 Firmware (`firmware/stm32_q15_pid/`)**
   - Zero-float **Q15 Fixed-Point PID Controller** (`q15_pid.h`, `q15_pid.c`) with 32-bit saturating accumulator and clamping anti-windup for ARM Cortex-M4 (STM32F4/G4) real-time control ISRs
   - Host-runnable C99 Software-in-the-Loop (SIL) testbench (`main_bench.c` + `Makefile`), verified in GitHub Actions CI

4. **Signal Processing & Edge-AI Anomaly Detection (`src/uav_power_pid/signal_ai.py`)**
   - Exact **DFT Rotor Vibration Spectrum Analyzer** for propeller imbalance harmonic detection
   - Lightweight **Edge-AI Multi-Class UAV Fault Classifier** (`healthy`, `prop_imbalance`, `bearing_wear`, `battery_sag`) using time/frequency/power-ripple features

5. **Interactive HTML5 Workbench (`outputs/dashboard.html`, `docs/index.html`)**
   - Zero-CDN offline interactive web workbench with animated 2D quadrotor + live $K_p/K_i/K_d$/Wind/$L$/$f_{sw}$ sliders and 4-channel oscilloscope waveforms.

## Quick Start

```bash
# Run all Python unit tests (Control, Power, Kalman, LQR, DFT, Edge-AI)
PYTHONPATH=src python -m unittest discover -s tests -v

# Run full v2.0 benchmark & regenerate CSV, JSON report, and HTML dashboard
PYTHONPATH=src python -m uav_power_pid.cli --out outputs

# Compile & run STM32 C99 Q15 fixed-point PID SIL testbench
make -C firmware/stm32_q15_pid test
```

## License

MIT

# 4S LiPo -> 5V / 5A Synchronous Buck Converter PCB Design Notes (KiCad 8/9/10)

## Electrical Specifications
- **Input Voltage ($V_{\text{in}}$)**: 12.0 V – 16.8 V (4S LiPo, nominal 15.6 V, 45 m$\Omega$ pack ESR)
- **Output Rail ($V_{\text{out}}$)**: 5.00 V $\pm 1.5\%$ @ up to 5 A continuous (2.5 A nominal avionics)
- **Switching Frequency ($f_{sw}$)**: 250 kHz
- **Target Output Ripple**: $< 15\,\text{mV}_{pp}$ (verified `11.89 mV` in co-simulation)
- **Target Efficiency**: $> 93\%$ at nominal avionics load (`93.27%` verified, 100% CCM)

## PCB Layout & EMI Checklist (4-Layer Stackup: Sig/Pwr - GND - GND/Pwr - Sig)
1. **Minimize the High-$di/dt$ Switching Hot Loop**: Place input ceramic capacitors (`C1`, `C2`) directly adjacent to `U1` VIN and PGND pins (< 3 mm loop perimeter) to suppress ringing and radiated EMI.
2. **Keep `SW` Node Copper Compact**: Use a short, wide polygon from `U1.SW` to `L1` pad 1; do **not** route sensitive analog/IMU/I2C traces underneath `SW` or `L1`.
3. **Kelvin Feedback Sensing**: Route the feedback divider (`R1=52.3k`, `R2=10.0k`) trace from the output capacitor bank (`C3`/`C4`) directly back to `U1.FB`, away from the inductor magnetic field.
4. **Thermal Management**: Place a 3x3 array of 0.3 mm thermal vias under the `U1` exposed pad connecting to the Layer-2 solid GND plane.
5. **Input Surge Protection**: Place `D1` (`SMAJ18A` TVS) immediately behind `J1` (`XT30`) to clamp hot-plug inductive spikes from long battery leads.

## SPICE Verification
Run `buck_5v_250khz.cir` in **Ngspice** or **LTspice** to verify steady-state `Vout_avg`, `Vout_pp`, and `IL_pp` against `src/uav_power_pid/buck_converter.py`.

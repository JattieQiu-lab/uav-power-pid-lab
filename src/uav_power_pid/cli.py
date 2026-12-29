"""Command-line entry point for running UAV + Buck co-simulation and generating artifacts."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from .analysis import compute_bode_metrics, compute_step_metrics
from .buck_converter import BuckParams, simulate_buck_coupled
from .dashboard import generate_dashboard_html
from .pid import PIDConfig
from .quadrotor import QuadrotorParams, QuadrotorSim


def run_benchmark(output_dir: str | Path = "outputs") -> dict:
    """Run default tuned co-simulation and write CSV, JSON report, and HTML dashboard."""
    out_dir = Path(output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    quad_params = QuadrotorParams()
    roll_pid = PIDConfig(kp=1.55, ki=0.12, kd=0.22, out_min=-2.8, out_max=2.8, deriv_filter_tau=0.012)
    sim = QuadrotorSim(params=quad_params, roll_pid=roll_pid)
    flight = sim.run(duration_s=6.0, dt=0.005)

    buck_params = BuckParams()
    buck = simulate_buck_coupled(
        time=flight.time,
        total_propulsion_power_w=flight.total_power_w,
        torque_cmd_nm=flight.torque_cmd_nm,
        params=buck_params,
    )

    step_m = compute_step_metrics(flight.time, flight.roll_ref_deg, flight.roll_deg)
    bode_m = compute_bode_metrics(quad_params, roll_pid)

    # Export telemetry CSV
    csv_path = out_dir / "telemetry.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow([
            "time_s", "roll_ref_deg", "roll_deg", "alt_m", "torque_cmd_nm",
            "wind_torque_nm", "propulsion_power_w", "v_bus_v", "v_out_v",
            "i_load_a", "delta_il_a", "delta_vout_mv", "efficiency_pct", "mode",
        ])
        for i in range(len(flight.time)):
            writer.writerow([
                flight.time[i],
                round(flight.roll_ref_deg[i], 3),
                round(flight.roll_deg[i], 4),
                round(flight.alt_m[i], 4),
                round(flight.torque_cmd_nm[i], 4),
                round(flight.wind_torque_nm[i], 4),
                round(flight.total_power_w[i], 2),
                round(buck.v_bus_v[i], 4),
                round(buck.v_out_v[i], 4),
                round(buck.i_load_a[i], 4),
                round(buck.delta_il_a[i], 4),
                round(buck.delta_vout_mv[i], 3),
                round(buck.efficiency_pct[i], 3),
                buck.mode[i],
            ])

    # Export JSON engineering summary
    report = {
        "flight_control": {
            "rise_time_s": step_m.rise_time_s,
            "settling_time_2pct_s": step_m.settling_time_2pct_s,
            "overshoot_pct": step_m.overshoot_pct,
            "steady_state_error_deg": step_m.steady_state_error,
            "itae": step_m.itae,
            "gain_crossover_hz": bode_m.gain_crossover_hz,
            "phase_margin_deg": bode_m.phase_margin_deg,
            "gain_margin_db": bode_m.gain_margin_db,
        },
        "power_stage": {
            "min_v_bus_v": round(min(buck.v_bus_v), 3),
            "avg_v_out_v": round(sum(buck.v_out_v) / len(buck.v_out_v), 4),
            "max_delta_il_a": round(max(buck.delta_il_a), 4),
            "max_vout_ripple_mv": round(max(buck.delta_vout_mv), 3),
            "avg_efficiency_pct": round(sum(buck.efficiency_pct) / len(buck.efficiency_pct), 2),
            "ccm_ratio_pct": round(100.0 * sum(1 for m in buck.mode if m == "CCM") / len(buck.mode), 1),
        },
    }
    report_path = out_dir / "report.json"
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    # Export interactive HTML5 dashboard
    dash_path = generate_dashboard_html(flight, buck, step_m, bode_m, out_dir / "dashboard.html")

    print("=== UAV Attitude PID & Synchronous Buck Co-Simulation Summary ===")
    print(f"Roll Step (0 -> 15 deg): Tr={step_m.rise_time_s}s | Ts(2%)={step_m.settling_time_2pct_s}s | "
          f"Mp={step_m.overshoot_pct}% | Ess={step_m.steady_state_error} deg")
    print(f"Stability Margins:       fc={bode_m.gain_crossover_hz} Hz | PM={bode_m.phase_margin_deg} deg | "
          f"GM={bode_m.gain_margin_db} dB")
    print(f"4S->5V Buck Power Stage: Avg Eff={report['power_stage']['avg_efficiency_pct']}% | "
          f"Max Vout Ripple={report['power_stage']['max_vout_ripple_mv']} mV | "
          f"Min 4S Bus={report['power_stage']['min_v_bus_v']} V | CCM={report['power_stage']['ccm_ratio_pct']}%")
    print(f"Artifacts written: {csv_path}, {report_path}, {dash_path}")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Run UAV PID + Buck Converter co-simulation.")
    parser.add_argument("--out", default="outputs", help="Output directory for CSV, JSON, and HTML dashboard.")
    args = parser.parse_args()
    run_benchmark(args.out)


if __name__ == "__main__":
    main()

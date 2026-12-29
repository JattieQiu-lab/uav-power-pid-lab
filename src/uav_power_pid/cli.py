"""Command-line entry point for running UAV + Buck + Kalman/LQR + Edge-AI v2.0 suite."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import shutil

from .analysis import compute_bode_metrics, compute_step_metrics
from .buck_converter import BuckParams, simulate_buck_coupled
from .dashboard import generate_dashboard_html
from .estimation import run_kalman_benchmark, run_lqr_vs_pid_benchmark
from .pid import PIDConfig
from .quadrotor import QuadrotorParams, QuadrotorSim
from .signal_ai import run_edge_ai_benchmark


def run_benchmark(output_dir: str | Path = "outputs") -> dict:
    """Run full v2.0 co-simulation suite and write CSV, JSON report, and HTML dashboard."""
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
    kf_m = run_kalman_benchmark(flight.time, flight.roll_deg, flight.roll_rate_dps)
    lqr_m = run_lqr_vs_pid_benchmark(
        quad_params, flight.time, flight.roll_ref_deg, flight.roll_deg, flight.torque_cmd_nm
    )
    ai_m = run_edge_ai_benchmark()

    # Export telemetry CSV
    csv_path = out_dir / "telemetry.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow([
            "time_s", "roll_ref_deg", "roll_deg", "kf_roll_est_deg", "alt_m",
            "torque_cmd_nm", "wind_torque_nm", "propulsion_power_w", "v_bus_v",
            "v_out_v", "i_load_a", "delta_il_a", "delta_vout_mv", "efficiency_pct", "mode",
        ])
        for i in range(len(flight.time)):
            writer.writerow([
                flight.time[i],
                round(flight.roll_ref_deg[i], 3),
                round(flight.roll_deg[i], 4),
                round(kf_m.kf_est_deg[i], 4),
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
        "state_estimation_kalman": {
            "raw_accel_rmse_deg": kf_m.raw_rmse_deg,
            "kalman_rmse_deg": kf_m.kf_rmse_deg,
            "noise_reduction_pct": kf_m.noise_reduction_pct,
        },
        "lqr_vs_pid": {
            "lqr_gains": list(lqr_m.lqr_gains),
            "lqr_settling_time_s": lqr_m.lqr_metrics.settling_time_2pct_s,
            "lqr_overshoot_pct": lqr_m.lqr_metrics.overshoot_pct,
            "lqr_control_energy": lqr_m.lqr_control_energy,
            "pid_control_energy": lqr_m.pid_control_energy,
        },
        "power_stage": {
            "min_v_bus_v": round(min(buck.v_bus_v), 3),
            "avg_v_out_v": round(sum(buck.v_out_v) / len(buck.v_out_v), 4),
            "max_delta_il_a": round(max(buck.delta_il_a), 4),
            "max_vout_ripple_mv": round(max(buck.delta_vout_mv), 3),
            "avg_efficiency_pct": round(sum(buck.efficiency_pct) / len(buck.efficiency_pct), 2),
            "ccm_ratio_pct": round(100.0 * sum(1 for m in buck.mode if m == "CCM") / len(buck.mode), 1),
        },
        "signal_edge_ai": {
            "classes": ai_m.classes,
            "accuracy_pct": ai_m.accuracy_pct,
            "macro_f1_pct": ai_m.macro_f1_pct,
            "per_class_f1": ai_m.per_class_f1,
        },
    }
    report_path = out_dir / "report.json"
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    # Export interactive HTML5 dashboard (and copy to docs/index.html if repo root)
    dash_path = generate_dashboard_html(flight, buck, step_m, bode_m, out_dir / "dashboard.html")
    docs_dir = out_dir.parent / "docs"
    if (out_dir.parent / "pyproject.toml").exists():
        docs_dir.mkdir(parents=True, exist_ok=True)
        shutil.copy2(dash_path, docs_dir / "index.html")

    print("=== UAV Attitude PID & Synchronous Buck Co-Simulation v2.0 Summary ===")
    print(f"Roll PID Step:    Tr={step_m.rise_time_s}s | Ts={step_m.settling_time_2pct_s}s | "
          f"Mp={step_m.overshoot_pct}% | PM={bode_m.phase_margin_deg} deg | GM={bode_m.gain_margin_db} dB")
    print(f"Kalman IMU Fuse:  Raw RMSE={kf_m.raw_rmse_deg} deg -> KF RMSE={kf_m.kf_rmse_deg} deg "
          f"(-{kf_m.noise_reduction_pct}% noise)")
    print(f"LQR Optimal Ctrl: K={lqr_m.lqr_gains} | Ts={lqr_m.lqr_metrics.settling_time_2pct_s}s | "
          f"Mp={lqr_m.lqr_metrics.overshoot_pct}% | Energy={lqr_m.lqr_control_energy} vs PID {lqr_m.pid_control_energy}")
    print(f"4S->5V Sync Buck: Avg Eff={report['power_stage']['avg_efficiency_pct']}% | "
          f"Max Ripple={report['power_stage']['max_vout_ripple_mv']} mV | CCM={report['power_stage']['ccm_ratio_pct']}%")
    print(f"Edge-AI Faults:   Accuracy={ai_m.accuracy_pct}% | Macro-F1={ai_m.macro_f1_pct}% | {ai_m.per_class_f1}")
    return report


def main() -> None:
    parser = argparse.ArgumentParser(description="Run UAV PID + Buck + Kalman/LQR + Edge-AI suite.")
    parser.add_argument("--out", default="outputs", help="Output directory for CSV, JSON, and HTML dashboard.")
    args = parser.parse_args()
    run_benchmark(args.out)


if __name__ == "__main__":
    main()

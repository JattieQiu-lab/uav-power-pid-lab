"""Unit tests for UAV Quadrotor PID and Synchronous Buck Power-Stage co-simulation."""

import tempfile
import unittest
from pathlib import Path

from uav_power_pid import (
    BuckParams,
    PIDConfig,
    PIDController,
    QuadrotorParams,
    QuadrotorSim,
    compute_bode_metrics,
    compute_step_metrics,
    simulate_buck_coupled,
)
from uav_power_pid.cli import run_benchmark


class TestPIDController(unittest.TestCase):
    def test_anti_windup_clamps_integral(self) -> None:
        cfg = PIDConfig(kp=2.0, ki=5.0, kd=0.0, out_min=-1.0, out_max=1.0, anti_windup=True)
        pid = PIDController(cfg)
        for _ in range(100):
            u = pid.update(setpoint=10.0, measurement=0.0, dt=0.01)
            self.assertLessEqual(u, 1.0)
        self.assertAlmostEqual(pid.integral, 0.0, places=6)

    def test_invalid_dt_raises(self) -> None:
        pid = PIDController(PIDConfig(kp=1.0, ki=0.0, kd=0.0))
        with self.assertRaises(ValueError):
            pid.update(1.0, 0.0, 0.0)


class TestQuadrotorAndBuckCoSim(unittest.TestCase):
    def test_closed_loop_tracking_and_stability(self) -> None:
        params = QuadrotorParams()
        pid_cfg = PIDConfig(kp=1.55, ki=0.12, kd=0.22, out_min=-2.8, out_max=2.8, deriv_filter_tau=0.012)
        sim = QuadrotorSim(params=params, roll_pid=pid_cfg)
        res = sim.run(duration_s=5.0, dt=0.005)

        step = compute_step_metrics(res.time, res.roll_ref_deg, res.roll_deg)
        self.assertLess(step.overshoot_pct, 25.0)
        self.assertLess(abs(step.steady_state_error), 0.5)
        self.assertLess(step.settling_time_2pct_s, 1.8)

        bode = compute_bode_metrics(params, pid_cfg)
        self.assertGreater(bode.phase_margin_deg, 30.0)
        self.assertGreater(bode.gain_margin_db, 6.0)

    def test_buck_regulation_and_efficiency(self) -> None:
        sim = QuadrotorSim()
        flight = sim.run(duration_s=3.0, dt=0.005)
        buck = simulate_buck_coupled(
            flight.time, flight.total_power_w, flight.torque_cmd_nm, BuckParams()
        )
        avg_vout = sum(buck.v_out_v) / len(buck.v_out_v)
        avg_eff = sum(buck.efficiency_pct) / len(buck.efficiency_pct)
        self.assertAlmostEqual(avg_vout, 5.0, delta=0.15)
        self.assertGreater(avg_eff, 90.0)
        self.assertLess(max(buck.delta_vout_mv), 40.0)

    def test_cli_generates_all_artifacts(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            report = run_benchmark(tmp)
            self.assertIn("flight_control", report)
            self.assertIn("power_stage", report)
            self.assertTrue((Path(tmp) / "telemetry.csv").exists())
            self.assertTrue((Path(tmp) / "report.json").exists())
            self.assertTrue((Path(tmp) / "dashboard.html").exists())


if __name__ == "__main__":
    unittest.main()

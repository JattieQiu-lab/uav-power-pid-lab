"""Unit tests for v2.0 Full-Stack EEE modules: Kalman, LQR, DFT, Edge-AI, Firmware & Hardware."""

from pathlib import Path
import unittest

from uav_power_pid import (
    QuadrotorParams,
    QuadrotorSim,
    compute_dft_spectrum,
    run_edge_ai_benchmark,
    run_kalman_benchmark,
    run_lqr_vs_pid_benchmark,
    solve_roll_lqr,
)
from uav_power_pid.signal_ai import synthesize_imu_vibration


REPO_ROOT = Path(__file__).resolve().parents[1]


class TestEstimationAndLQR(unittest.TestCase):
    def test_kalman_filter_reduces_imu_noise(self) -> None:
        sim = QuadrotorSim()
        res = sim.run(duration_s=4.0, dt=0.005)
        kf = run_kalman_benchmark(res.time, res.roll_deg, res.roll_rate_dps)
        self.assertLess(kf.kf_rmse_deg, kf.raw_rmse_deg * 0.45)
        self.assertGreater(kf.noise_reduction_pct, 55.0)

    def test_lqr_riccati_and_benchmark(self) -> None:
        params = QuadrotorParams()
        k_phi, k_p = solve_roll_lqr(params)
        self.assertGreater(k_phi, 0.5)
        self.assertGreater(k_p, 0.05)

        sim = QuadrotorSim(params=params)
        res = sim.run(duration_s=5.0, dt=0.005)
        cmp = run_lqr_vs_pid_benchmark(
            params, res.time, res.roll_ref_deg, res.roll_deg, res.torque_cmd_nm
        )
        self.assertLess(cmp.lqr_metrics.overshoot_pct, 15.0)
        self.assertLess(cmp.lqr_metrics.settling_time_2pct_s, 1.5)


class TestSignalAndEdgeAI(unittest.TestCase):
    def test_dft_detects_propeller_imbalance_harmonic(self) -> None:
        sig, _ = synthesize_imu_vibration("prop_imbalance", fs_hz=400.0, n_samples=128)
        spec = compute_dft_spectrum(sig, fs_hz=400.0)
        self.assertAlmostEqual(spec.dominant_freq_hz, 85.0, delta=6.0)

    def test_edge_ai_fault_classifier_accuracy(self) -> None:
        rep = run_edge_ai_benchmark(seed=7)
        self.assertGreaterEqual(rep.accuracy_pct, 90.0)
        self.assertGreaterEqual(rep.macro_f1_pct, 90.0)


class TestFirmwareAndHardwareArtifacts(unittest.TestCase):
    def test_stm32_q15_firmware_files_present(self) -> None:
        fw_dir = REPO_ROOT / "firmware" / "stm32_q15_pid"
        for name in ("q15_pid.h", "q15_pid.c", "main_bench.c", "Makefile"):
            self.assertTrue((fw_dir / name).exists(), f"Missing firmware file: {name}")

    def test_kicad_spice_hardware_files_present(self) -> None:
        hw_dir = REPO_ROOT / "hardware" / "buck_5v_kicad"
        for name in ("buck_5v_250khz.cir", "bom.csv", "DESIGN_NOTES.md"):
            self.assertTrue((hw_dir / name).exists(), f"Missing hardware file: {name}")


if __name__ == "__main__":
    unittest.main()

"""UAV Quadrotor Attitude PID & Synchronous Buck Power-Stage Co-Simulation Lab (v2.0)."""

from .pid import PIDConfig, PIDController
from .quadrotor import QuadrotorParams, QuadrotorSim, SimResult
from .buck_converter import BuckParams, BuckSimResult, simulate_buck_coupled
from .analysis import StepMetrics, BodeMetrics, compute_step_metrics, compute_bode_metrics
from .estimation import (
    AttitudeKalmanFilter,
    KalmanResult,
    LQRComparisonResult,
    run_kalman_benchmark,
    solve_roll_lqr,
    run_lqr_vs_pid_benchmark,
)
from .signal_ai import (
    SpectrumResult,
    EdgeAIReport,
    compute_dft_spectrum,
    extract_health_features,
    run_edge_ai_benchmark,
)

__all__ = [
    "PIDConfig",
    "PIDController",
    "QuadrotorParams",
    "QuadrotorSim",
    "SimResult",
    "BuckParams",
    "BuckSimResult",
    "simulate_buck_coupled",
    "StepMetrics",
    "BodeMetrics",
    "compute_step_metrics",
    "compute_bode_metrics",
    "AttitudeKalmanFilter",
    "KalmanResult",
    "LQRComparisonResult",
    "run_kalman_benchmark",
    "solve_roll_lqr",
    "run_lqr_vs_pid_benchmark",
    "SpectrumResult",
    "EdgeAIReport",
    "compute_dft_spectrum",
    "extract_health_features",
    "run_edge_ai_benchmark",
]
__version__ = "2.0.0"

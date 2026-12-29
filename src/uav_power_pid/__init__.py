"""UAV Quadrotor Attitude PID & Synchronous Buck Power-Stage Co-Simulation Lab."""

from .pid import PIDConfig, PIDController
from .quadrotor import QuadrotorParams, QuadrotorSim, SimResult
from .buck_converter import BuckParams, BuckSimResult, simulate_buck_coupled
from .analysis import StepMetrics, BodeMetrics, compute_step_metrics, compute_bode_metrics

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
]
__version__ = "1.0.0"

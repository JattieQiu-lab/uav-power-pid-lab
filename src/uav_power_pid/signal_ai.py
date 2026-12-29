"""Signal Processing (FFT Vibration Spectrum) & Edge-AI UAV Health Fault Classifier."""

from __future__ import annotations

from dataclasses import dataclass
import math
import random


@dataclass
class SpectrumResult:
    """Discrete Fourier Transform spectrum summary of IMU rotor vibration."""

    freqs_hz: list[float]
    magnitudes: list[float]
    dominant_freq_hz: float
    dominant_mag: float
    rms: float


@dataclass
class EdgeAIReport:
    """Evaluation report of the lightweight Edge-AI UAV fault classifier."""

    classes: list[str]
    train_samples: int
    test_samples: int
    accuracy_pct: float
    macro_f1_pct: float
    per_class_f1: dict[str, float]


def compute_dft_spectrum(signal: list[float], fs_hz: float) -> SpectrumResult:
    """Compute single-sided amplitude spectrum via exact DFT (zero external deps)."""
    n = len(signal)
    if n < 4:
        raise ValueError("Signal must have at least 4 samples.")
    mean_val = sum(signal) / n
    centered = [x - mean_val for x in signal]
    rms = math.sqrt(sum(x * x for x in centered) / n)

    half = n // 2
    freqs: list[float] = []
    mags: list[float] = []
    two_pi_over_n = 2.0 * math.pi / n

    for k in range(1, half):
        re = 0.0
        im = 0.0
        for idx, x in enumerate(centered):
            ang = two_pi_over_n * k * idx
            re += x * math.cos(ang)
            im -= x * math.sin(ang)
        mag = (2.0 / n) * math.hypot(re, im)
        freqs.append(round(k * fs_hz / n, 2))
        mags.append(mag)

    best_idx = max(range(len(mags)), key=lambda i: mags[i])
    return SpectrumResult(
        freqs_hz=freqs,
        magnitudes=mags,
        dominant_freq_hz=freqs[best_idx],
        dominant_mag=round(mags[best_idx], 4),
        rms=round(rms, 4),
    )


def synthesize_imu_vibration(
    fault_mode: str,
    fs_hz: float = 400.0,
    n_samples: int = 128,
    rng: random.Random | None = None,
) -> tuple[list[float], float]:
    """Generate realistic IMU vibration window + Buck ripple (mV) for a UAV fault class."""
    r = rng or random.Random(0)
    sig: list[float] = []
    ripple_mv = 11.5 + r.gauss(0.0, 0.8)

    for i in range(n_samples):
        t = i / fs_hz
        base = 0.18 * math.sin(2 * math.pi * 85.0 * t) + r.gauss(0.0, 0.08)
        if fault_mode == "healthy":
            val = base
        elif fault_mode == "prop_imbalance":
            # Strong 1x rotor shaft harmonic at ~85 Hz + 2x at 170 Hz
            val = base + 1.15 * math.sin(2 * math.pi * 85.0 * t) + 0.35 * math.sin(2 * math.pi * 170.0 * t)
            ripple_mv = 14.0 + r.gauss(0.0, 1.0)
        elif fault_mode == "bearing_wear":
            # High-frequency broadband noise + impulsive spikes
            spike = r.choice([0.0, 0.0, 0.0, 0.0, 1.8]) * r.choice([-1.0, 1.0])
            val = base + 0.65 * math.sin(2 * math.pi * 165.0 * t) + r.gauss(0.0, 0.35) + spike
            ripple_mv = 13.0 + r.gauss(0.0, 1.0)
        elif fault_mode == "battery_sag":
            # Normal vibration but elevated 5V Buck output voltage ripple
            val = base + r.gauss(0.0, 0.05)
            ripple_mv = 29.5 + r.gauss(0.0, 2.2)
        else:
            raise ValueError(f"Unknown fault_mode: {fault_mode}")
        sig.append(val)

    return sig, max(1.0, ripple_mv)


def extract_health_features(signal: list[float], ripple_mv: float, fs_hz: float = 400.0) -> list[float]:
    """Extract 5 compact Edge-AI features: [rms, crest, kurtosis, hf_ratio, ripple_mv]."""
    n = len(signal)
    mean_v = sum(signal) / n
    centered = [x - mean_v for x in signal]
    rms = math.sqrt(sum(x * x for x in centered) / n) + 1e-9
    peak = max(abs(x) for x in centered)
    crest = peak / rms
    kurt = (sum((x / rms) ** 4 for x in centered) / n)

    spec = compute_dft_spectrum(signal, fs_hz)
    low_e = sum(m * m for f, m in zip(spec.freqs_hz, spec.magnitudes) if f < 120.0) + 1e-9
    high_e = sum(m * m for f, m in zip(spec.freqs_hz, spec.magnitudes) if f >= 120.0)
    hf_ratio = high_e / (low_e + high_e)

    return [rms, crest, kurt, hf_ratio, ripple_mv]


def run_edge_ai_benchmark(seed: int = 7) -> EdgeAIReport:
    """Train & evaluate a zero-dependency standardized nearest-centroid Edge-AI classifier."""
    rng = random.Random(seed)
    classes = ["healthy", "prop_imbalance", "bearing_wear", "battery_sag"]

    train_x: list[list[float]] = []
    train_y: list[str] = []
    test_x: list[list[float]] = []
    test_y: list[str] = []

    for cls in classes:
        for _ in range(30):
            sig, rip = synthesize_imu_vibration(cls, rng=rng)
            train_x.append(extract_health_features(sig, rip))
            train_y.append(cls)
        for _ in range(15):
            sig, rip = synthesize_imu_vibration(cls, rng=rng)
            test_x.append(extract_health_features(sig, rip))
            test_y.append(cls)

    # Feature standardization (z-score)
    dim = len(train_x[0])
    means = [sum(row[d] for row in train_x) / len(train_x) for d in range(dim)]
    stds = [
        math.sqrt(sum((row[d] - means[d]) ** 2 for row in train_x) / len(train_x)) + 1e-9
        for d in range(dim)
    ]

    def norm(v: list[float]) -> list[float]:
        return [(v[d] - means[d]) / stds[d] for d in range(dim)]

    # Compute class centroids in standardized feature space
    centroids: dict[str, list[float]] = {}
    for cls in classes:
        rows = [norm(x) for x, y in zip(train_x, train_y) if y == cls]
        centroids[cls] = [sum(r[d] for r in rows) / len(rows) for d in range(dim)]

    # Predict on held-out test set
    preds: list[str] = []
    for x in test_x:
        xn = norm(x)
        best_cls = min(
            classes,
            key=lambda c: sum((xn[d] - centroids[c][d]) ** 2 for d in range(dim)),
        )
        preds.append(best_cls)

    correct = sum(1 for p, y in zip(preds, test_y) if p == y)
    acc = 100.0 * correct / len(test_y)

    per_class_f1: dict[str, float] = {}
    for cls in classes:
        tp = sum(1 for p, y in zip(preds, test_y) if p == cls and y == cls)
        fp = sum(1 for p, y in zip(preds, test_y) if p == cls and y != cls)
        fn = sum(1 for p, y in zip(preds, test_y) if p != cls and y == cls)
        prec = tp / (tp + fp) if (tp + fp) else 0.0
        rec = tp / (tp + fn) if (tp + fn) else 0.0
        f1 = (2 * prec * rec / (prec + rec)) if (prec + rec) else 0.0
        per_class_f1[cls] = round(100.0 * f1, 1)

    macro_f1 = round(sum(per_class_f1.values()) / len(classes), 1)
    return EdgeAIReport(
        classes=classes,
        train_samples=len(train_y),
        test_samples=len(test_y),
        accuracy_pct=round(acc, 1),
        macro_f1_pct=macro_f1,
        per_class_f1=per_class_f1,
    )

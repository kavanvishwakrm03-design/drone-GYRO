"""Physics-informed labelled synthetic IMU dataset generator for drone diagnostics."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np
import pandas as pd

ScenarioKey = Literal[
    "healthy",
    "propeller_imbalance",
    "loose_imu_mounting",
    "motor_bearing_fault",
    "sensor_bias_noise",
]

SCENARIO_LABELS: dict[str, str] = {
    "healthy": "Healthy",
    "propeller_imbalance": "Propeller Imbalance",
    "loose_imu_mounting": "Loose IMU Mounting",
    "motor_bearing_fault": "Motor Bearing Fault",
    "sensor_bias_noise": "Sensor Bias / Noise",
}

SCENARIO_DESCRIPTIONS: dict[str, str] = {
    "healthy": (
        "Nominal hover with minor 1X rotor and blade-pass harmonics, low broadband "
        "MEMS noise, accurate 1g gravity vector, and zero DC gyro bias."
    ),
    "propeller_imbalance": (
        "Dominant narrowband 1X rotor-frequency vibration (RPM/60) in radial "
        "acceleration and roll/pitch gyro rates due to mass/blade imbalance."
    ),
    "loose_imu_mounting": (
        "Elevated sub-rotor structural rocking resonances (12-45 Hz), modulated "
        "chatter, and sidebands caused by delaminated foam or loose standoffs."
    ),
    "motor_bearing_fault": (
        "Periodic impulsive bearing-race impacts exciting high-frequency structural "
        "carrier resonances, driving sharp crest factor and kurtosis spikes."
    ),
    "sensor_bias_noise": (
        "Large uncalibrated gyro/accel DC offsets, gravity-norm error, slow thermal "
        "drift, and elevated broadband white noise across the full spectrum."
    ),
}

_ALIASES: dict[str, str] = {
    "healthy": "healthy",
    "normal": "healthy",
    "propeller imbalance": "propeller_imbalance",
    "propeller_imbalance": "propeller_imbalance",
    "imbalance": "propeller_imbalance",
    "loose imu mounting": "loose_imu_mounting",
    "loose_imu_mounting": "loose_imu_mounting",
    "loose mounting": "loose_imu_mounting",
    "motor bearing fault": "motor_bearing_fault",
    "motor_bearing_fault": "motor_bearing_fault",
    "bearing fault": "motor_bearing_fault",
    "sensor bias/noise": "sensor_bias_noise",
    "sensor bias / noise": "sensor_bias_noise",
    "sensor_bias_noise": "sensor_bias_noise",
    "bias/noise": "sensor_bias_noise",
}


@dataclass(frozen=True)
class SampleDataset:
    """Generated IMU sample dataframe with ground-truth label and metadata."""

    scenario: str
    display_name: str
    description: str
    df: pd.DataFrame
    fs_hz: float
    duration_s: float
    rpm: float
    blade_count: int


def normalize_scenario_name(name: str) -> str:
    """Normalize human-readable or snake_case scenario labels."""
    key = name.strip().lower()
    if key in _ALIASES:
        return _ALIASES[key]
    raise ValueError(
        f"Unknown scenario '{name}'. Expected one of: {list(SCENARIO_LABELS.keys())}"
    )


def _baseline_signals(
    t: np.ndarray,
    rng: np.random.Generator,
    f_rotor: float,
    f_bpf: float,
    nyquist: float,
) -> dict[str, np.ndarray]:
    """Generate clean hover attitude motion + subtle operational tones + MEMS noise."""
    # Slow attitude sway (< 0.6 Hz) removed cleanly by gravity/attitude high-pass filter.
    ax = 0.16 * np.sin(2.0 * np.pi * 0.35 * t)
    ay = 0.14 * np.cos(2.0 * np.pi * 0.42 * t)
    az = 9.80665 + 0.10 * np.sin(2.0 * np.pi * 0.30 * t)

    gx = 1.1 * np.sin(2.0 * np.pi * 0.35 * t)
    gy = 0.95 * np.cos(2.0 * np.pi * 0.42 * t)
    gz = 0.55 * np.sin(2.0 * np.pi * 0.25 * t)

    # Normal tiny rotor & BPF excitation when below Nyquist.
    if f_rotor < 0.95 * nyquist:
        ax = ax + 0.22 * np.sin(2.0 * np.pi * f_rotor * t + 0.2)
        ay = ay + 0.20 * np.cos(2.0 * np.pi * f_rotor * t + 0.5)
        az = az + 0.14 * np.sin(2.0 * np.pi * f_rotor * t + 1.0)
        gx = gx + 0.75 * np.sin(2.0 * np.pi * f_rotor * t)
        gy = gy + 0.70 * np.cos(2.0 * np.pi * f_rotor * t)
        gz = gz + 0.35 * np.sin(2.0 * np.pi * f_rotor * t + 0.4)

    if f_bpf < 0.95 * nyquist:
        ax = ax + 0.12 * np.sin(2.0 * np.pi * f_bpf * t)
        ay = ay + 0.12 * np.cos(2.0 * np.pi * f_bpf * t)
        az = az + 0.20 * np.sin(2.0 * np.pi * f_bpf * t + 0.3)
        gx = gx + 0.45 * np.sin(2.0 * np.pi * f_bpf * t)
        gy = gy + 0.42 * np.cos(2.0 * np.pi * f_bpf * t)

    # Mild aerodynamic/frame background (15-75 Hz) + clean white floor so healthy PSD
    # has natural mechanical roll-off rather than flat white noise.
    for f_air, amp_a, amp_g in [(24.0, 0.10, 0.32), (48.0, 0.08, 0.28), (67.0, 0.06, 0.20)]:
        if f_air < 0.95 * nyquist:
            ph = rng.uniform(0.0, 2.0 * np.pi)
            ax = ax + amp_a * np.sin(2.0 * np.pi * f_air * t + ph)
            ay = ay + amp_a * np.cos(2.0 * np.pi * f_air * t + ph)
            az = az + 0.8 * amp_a * np.sin(2.0 * np.pi * f_air * t + ph + 0.5)
            gx = gx + amp_g * np.sin(2.0 * np.pi * f_air * t + ph)
            gy = gy + amp_g * np.cos(2.0 * np.pi * f_air * t + ph)
            gz = gz + 0.6 * amp_g * np.sin(2.0 * np.pi * f_air * t + ph)

    # Low MEMS sensor white noise
    ax = ax + rng.normal(0.0, 0.12, size=t.size)
    ay = ay + rng.normal(0.0, 0.12, size=t.size)
    az = az + rng.normal(0.0, 0.14, size=t.size)
    gx = gx + rng.normal(0.0, 0.38, size=t.size)
    gy = gy + rng.normal(0.0, 0.38, size=t.size)
    gz = gz + rng.normal(0.0, 0.32, size=t.size)

    return {"gx": gx, "gy": gy, "gz": gz, "ax": ax, "ay": ay, "az": az}


def generate_sample_data(
    scenario: str,
    fs_hz: float = 1000.0,
    duration_s: float = 6.0,
    rpm: float = 6000.0,
    blade_count: int = 3,
    seed: int = 42,
    severity: float = 1.0,
) -> SampleDataset:
    """Generate a labelled synthetic IMU flight segment for a diagnostic scenario."""
    key = normalize_scenario_name(scenario)
    if fs_hz <= 0 or duration_s <= 0:
        raise ValueError("fs_hz and duration_s must be positive.")

    n_samples = int(round(duration_s * fs_hz))
    t = np.arange(n_samples, dtype=float) / float(fs_hz)
    rng = np.random.default_rng(seed)

    f_rotor = float(rpm) / 60.0 if rpm > 0 else 100.0
    f_bpf = f_rotor * max(int(blade_count), 1)
    nyquist = float(fs_hz) / 2.0
    sev = float(max(severity, 0.1))

    sig = _baseline_signals(t, rng, f_rotor, f_bpf, nyquist)

    if key == "healthy":
        pass

    elif key == "propeller_imbalance":
        # Strong 1X imbalance dominating radial accelerometers & roll/pitch gyros.
        f1 = min(f_rotor, 0.85 * nyquist)
        f2 = min(2.0 * f_rotor, 0.90 * nyquist)
        mod = 1.0 + 0.08 * np.sin(2.0 * np.pi * 0.9 * t)
        sig["ax"] += sev * mod * (5.4 * np.sin(2.0 * np.pi * f1 * t) + 0.9 * np.sin(2.0 * np.pi * f2 * t + 0.4))
        sig["ay"] += sev * mod * (5.0 * np.cos(2.0 * np.pi * f1 * t) + 0.8 * np.cos(2.0 * np.pi * f2 * t + 0.2))
        sig["az"] += sev * mod * (1.8 * np.sin(2.0 * np.pi * f1 * t + 0.7))
        sig["gx"] += sev * mod * (18.0 * np.sin(2.0 * np.pi * f1 * t + 0.15) + 2.4 * np.sin(2.0 * np.pi * f2 * t))
        sig["gy"] += sev * mod * (16.5 * np.cos(2.0 * np.pi * f1 * t + 0.15) + 2.1 * np.cos(2.0 * np.pi * f2 * t))
        sig["gz"] += sev * mod * (6.2 * np.sin(2.0 * np.pi * f1 * t + 0.5))

    elif key == "loose_imu_mounting":
        # Sub-rotor rocking modes (16 Hz, 26 Hz, 38 Hz) + amplitude modulation & sidebands.
        f_rock1 = min(16.5, 0.75 * nyquist)
        f_rock2 = min(27.0, 0.80 * nyquist)
        f_rock3 = min(38.5, 0.85 * nyquist)
        chatter = 1.0 + 0.45 * np.sin(2.0 * np.pi * 2.4 * t) + 0.25 * np.cos(2.0 * np.pi * 4.1 * t)
        sig["gx"] += sev * chatter * (
            15.0 * np.sin(2.0 * np.pi * f_rock1 * t)
            + 11.5 * np.sin(2.0 * np.pi * f_rock2 * t + 0.6)
            + 6.5 * np.sin(2.0 * np.pi * f_rock3 * t + 1.1)
        )
        sig["gy"] += sev * chatter * (
            14.0 * np.cos(2.0 * np.pi * f_rock1 * t + 0.3)
            + 10.5 * np.cos(2.0 * np.pi * f_rock2 * t + 0.9)
            + 6.0 * np.cos(2.0 * np.pi * f_rock3 * t + 0.2)
        )
        sig["gz"] += sev * chatter * (
            8.5 * np.sin(2.0 * np.pi * 21.0 * t) + 5.0 * np.sin(2.0 * np.pi * 34.0 * t)
        )
        sig["ax"] += sev * chatter * (
            3.1 * np.sin(2.0 * np.pi * f_rock1 * t + 0.2)
            + 2.4 * np.sin(2.0 * np.pi * f_rock2 * t + 0.8)
        )
        sig["ay"] += sev * chatter * (
            2.9 * np.cos(2.0 * np.pi * f_rock1 * t + 0.5)
            + 2.2 * np.cos(2.0 * np.pi * f_rock2 * t + 1.0)
        )
        sig["az"] += sev * chatter * (2.5 * np.sin(2.0 * np.pi * f_rock2 * t + 0.4))
        # Sidebands around rotor frequency due to loose mechanical coupling
        if f_rotor + 22.0 < 0.92 * nyquist and f_rotor > 30.0:
            sig["gx"] += sev * 4.2 * np.sin(2.0 * np.pi * (f_rotor - 22.0) * t)
            sig["gy"] += sev * 4.0 * np.sin(2.0 * np.pi * (f_rotor + 22.0) * t)

    elif key == "motor_bearing_fault":
        # Periodic impulsive race impacts exciting high-frequency structural carriers.
        f_carrier1 = min(345.0, 0.72 * nyquist)
        f_carrier2 = min(415.0, 0.84 * nyquist)
        impact_rate = min(max(0.43 * f_rotor, 22.0), 65.0)
        period = 1.0 / impact_rate
        tau_decay = 0.0021

        impulse_env = np.zeros_like(t)
        carrier_wave = np.zeros_like(t)
        t_hit = 0.05
        while t_hit < duration_s - 0.02:
            mask = (t >= t_hit) & (t < t_hit + 0.025)
            dt_local = t[mask] - t_hit
            amp_jitter = rng.uniform(0.75, 1.30)
            burst = amp_jitter * np.exp(-dt_local / tau_decay)
            impulse_env[mask] += burst
            carrier_wave[mask] += burst * (
                0.70 * np.sin(2.0 * np.pi * f_carrier1 * dt_local)
                + 0.45 * np.sin(2.0 * np.pi * f_carrier2 * dt_local + 0.7)
            )
            t_hit += period * rng.uniform(0.96, 1.04)

        sig["ax"] += sev * 15.5 * carrier_wave
        sig["ay"] += sev * 13.0 * carrier_wave * 0.92
        sig["az"] += sev * 18.0 * carrier_wave
        sig["gx"] += sev * 42.0 * carrier_wave
        sig["gy"] += sev * 38.0 * carrier_wave * 0.88
        sig["gz"] += sev * 26.0 * carrier_wave

    elif key == "sensor_bias_noise":
        # Large uncalibrated DC offsets, thermal drift, gravity error, and white noise floor.
        sig["gx"] += sev * (18.5 + 1.8 * np.sin(2.0 * np.pi * 0.08 * t)) + rng.normal(
            0.0, sev * 10.5, size=t.size
        )
        sig["gy"] += sev * (-15.2 + 1.4 * np.cos(2.0 * np.pi * 0.06 * t)) + rng.normal(
            0.0, sev * 10.0, size=t.size
        )
        sig["gz"] += sev * (22.0 + 2.0 * np.sin(2.0 * np.pi * 0.05 * t)) + rng.normal(
            0.0, sev * 9.5, size=t.size
        )
        sig["ax"] += sev * 2.3 + rng.normal(0.0, sev * 2.3, size=t.size)
        sig["ay"] += sev * -1.9 + rng.normal(0.0, sev * 2.2, size=t.size)
        sig["az"] += sev * 3.8 + rng.normal(0.0, sev * 2.5, size=t.size)

    df = pd.DataFrame(
        {
            "time_s": np.round(t, 6),
            "gx": np.round(sig["gx"], 5),
            "gy": np.round(sig["gy"], 5),
            "gz": np.round(sig["gz"], 5),
            "ax": np.round(sig["ax"], 5),
            "ay": np.round(sig["ay"], 5),
            "az": np.round(sig["az"], 5),
        }
    )
    return SampleDataset(
        scenario=key,
        display_name=SCENARIO_LABELS[key],
        description=SCENARIO_DESCRIPTIONS[key],
        df=df,
        fs_hz=float(fs_hz),
        duration_s=float(duration_s),
        rpm=float(rpm),
        blade_count=int(blade_count),
    )


def export_all_samples(
    output_dir: str | Path,
    fs_hz: float = 1000.0,
    duration_s: float = 6.0,
    rpm: float = 6000.0,
    blade_count: int = 3,
) -> dict[str, Path]:
    """Generate and save all 5 labelled sample CSV datasets to disk."""
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    paths: dict[str, Path] = {}
    for idx, key in enumerate(SCENARIO_LABELS):
        sample = generate_sample_data(
            scenario=key,
            fs_hz=fs_hz,
            duration_s=duration_s,
            rpm=rpm,
            blade_count=blade_count,
            seed=42 + idx,
        )
        file_path = out / f"{key}.csv"
        sample.df.to_csv(file_path, index=False)
        paths[key] = file_path
    return paths


def generate_hand_tilt_sample(
    fs_hz: float = 200.0,
    duration_s: float = 6.0,
    seed: int = 99,
) -> SampleDataset:
    """Generate manual hand-tilting telemetry (low-frequency attitude swings, no motor spin)."""
    n_samples = int(round(duration_s * fs_hz))
    t = np.arange(n_samples, dtype=float) / float(fs_hz)
    rng = np.random.default_rng(seed)

    # Slow hand tilt ~ 0.4 Hz reaching +/- 28 deg pitch and +/- 22 deg roll
    pitch_rad = np.radians(28.0 * np.sin(2.0 * np.pi * 0.45 * t))
    roll_rad = np.radians(22.0 * np.sin(2.0 * np.pi * 0.30 * t + 0.6))

    gy = np.degrees(np.gradient(pitch_rad, t)) + rng.normal(0.0, 0.35, size=t.size)
    gx = np.degrees(np.gradient(roll_rad, t)) + rng.normal(0.0, 0.35, size=t.size)
    gz = rng.normal(0.0, 0.30, size=t.size)

    g = 9.80665
    ax = g * np.sin(pitch_rad) + rng.normal(0.0, 0.08, size=t.size)
    ay = -g * np.cos(pitch_rad) * np.sin(roll_rad) + rng.normal(0.0, 0.08, size=t.size)
    az = -g * np.cos(pitch_rad) * np.cos(roll_rad) + rng.normal(0.0, 0.08, size=t.size)

    df = pd.DataFrame(
        {
            "time_s": np.round(t, 6),
            "gx": np.round(gx, 5),
            "gy": np.round(gy, 5),
            "gz": np.round(gz, 5),
            "ax": np.round(ax, 5),
            "ay": np.round(ay, 5),
            "az": np.round(az, 5),
        }
    )
    return SampleDataset(
        scenario="hand_tilt",
        display_name="Hand-Tilt (No Motor Spin)",
        description="Manual hand-tilting orientation data without motor vibration (used to verify false-alarm protection).",
        df=df,
        fs_hz=float(fs_hz),
        duration_s=float(duration_s),
        rpm=0.0,
        blade_count=0,
    )

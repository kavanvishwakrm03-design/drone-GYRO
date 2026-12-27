"""Configuration loader and validator for editable diagnostic thresholds."""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
from typing import Any

import yaml

PROJECT_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CONFIG_PATH = PROJECT_ROOT / "config" / "thresholds.yaml"

DEFAULT_CONFIG: dict[str, Any] = {
    "validation": {
        "required_columns": ["time_s", "gx", "gy", "gz", "ax", "ay", "az"],
        "min_samples": 128,
        "min_duration_s": 1.0,
        "min_recommended_fs_hz": 200.0,
        "max_gap_factor": 1.75,
        "max_gap_fraction_warn": 0.02,
        "max_gap_fraction_poor": 0.10,
        "max_jitter_cv_warn": 0.05,
        "max_jitter_cv_poor": 0.15,
        "gravity_expected_mps2": 9.80665,
        "unit_accel_g_suspect_range": [0.60, 1.50],
    },
    "processing": {
        "highpass_cutoff_hz": 1.5,
        "filter_order": 4,
        "welch_segment_s": 1.0,
        "spectrogram_window_s": 0.25,
        "spectrogram_overlap": 0.75,
        "window_s": 0.5,
        "window_overlap": 0.5,
    },
    "mechanical": {
        "nyquist_safety_margin": 0.90,
        "min_freq_resolution_hz": 2.0,
        "rotor_band_tolerance_hz": 5.0,
        "rotor_band_tolerance_pct": 0.06,
        "bpf_band_tolerance_pct": 0.06,
        "sub_rotor_band_hz": [5.0, 55.0],
        "high_freq_band_hz": [220.0, 500.0],
    },
    "thresholds": {
        "accel_rms_warn_mps2": 1.8,
        "accel_rms_crit_mps2": 3.2,
        "gyro_rms_warn_dps": 6.0,
        "gyro_rms_crit_dps": 12.0,
        "accel_peak_warn_mps2": 8.5,
        "accel_peak_crit_mps2": 16.0,
        "gyro_peak_warn_dps": 26.0,
        "gyro_peak_crit_dps": 48.0,
        "crest_factor_warn": 4.8,
        "crest_factor_crit": 6.2,
        "kurtosis_warn": 2.5,
        "kurtosis_crit": 5.0,
        "gyro_bias_warn_dps": 5.0,
        "gyro_bias_crit_dps": 12.0,
        "accel_gravity_err_warn_mps2": 1.5,
        "accel_gravity_err_crit_mps2": 3.0,
        "spectral_flatness_warn": 0.45,
        "spectral_flatness_crit": 0.62,
        "rotor_1x_ratio_warn": 0.38,
        "rotor_1x_ratio_crit": 0.55,
        "bpf_ratio_warn": 0.35,
        "bpf_ratio_crit": 0.50,
        "sub_rotor_ratio_warn": 0.30,
        "sub_rotor_ratio_crit": 0.48,
        "high_freq_ratio_warn": 0.35,
        "high_freq_ratio_crit": 0.52,
    },
    "ai": {
        "n_estimators": 150,
        "contamination": 0.03,
        "random_state": 42,
        "healthy_training_runs": 8,
        "window_anomaly_decision_threshold": 0.0,
        "anomalous_window_fraction_warn": 0.20,
        "anomalous_window_fraction_crit": 0.45,
        "feature_zscore_highlight": 2.5,
    },
    "verdict": {
        "ai_weight": 0.40,
        "rules_weight": 0.60,
        "borderline_score": 0.26,
        "abnormal_score": 0.50,
        "min_confidence_for_normal_or_abnormal": 0.55,
    },
    "hand_tilt": {
        "low_freq_cutoff_hz": 4.0,
        "motor_band_min_hz": 15.0,
        "min_attitude_tilt_deg": 10.0,
        "max_motor_band_accel_rms_mps2": 0.55,
        "max_motor_band_gyro_rms_dps": 3.0,
        "min_low_freq_variance_ratio": 0.65,
    },
    "live_test": {
        "angle_tolerance_deg": 3.0,
        "angle_hold_seconds": 2.0,
        "disconnect_timeout_s": 1.5,
        "calibration_duration_s": 2.0,
        "still_gyro_noise_max_dps": 2.5,
        "still_accel_noise_max_mps2": 0.60,
        "still_gyro_drift_max_dps_per_s": 1.0,
        "still_level_tilt_max_deg": 6.0,
        "still_gravity_error_max_mps2": 1.2,
        "tilt_min_angle_deg": 12.0,
        "tilt_min_rate_dps": 15.0,
        "tilt_cross_axis_max_ratio": 0.55,
        "frozen_std_epsilon": 1.0e-5,
    },
}


def _deep_merge(base: dict[str, Any], override: dict[str, Any]) -> dict[str, Any]:
    merged = deepcopy(base)
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(merged.get(key), dict):
            merged[key] = _deep_merge(merged[key], value)
        else:
            merged[key] = value
    return merged


def parse_config_yaml(yaml_text: str) -> dict[str, Any]:
    """Parse and validate diagnostic configuration from an in-memory YAML string."""
    raw = yaml.safe_load(yaml_text)
    if raw is None:
        raw = {}
    if not isinstance(raw, dict):
        raise ValueError("Config YAML must define a YAML mapping.")

    cfg = _deep_merge(DEFAULT_CONFIG, raw)
    v_cfg = cfg["verdict"]
    ai_w = float(v_cfg["ai_weight"])
    rules_w = float(v_cfg["rules_weight"])
    total_w = ai_w + rules_w
    if total_w <= 0:
        raise ValueError("verdict.ai_weight + verdict.rules_weight must be positive.")
    v_cfg["ai_weight"] = ai_w / total_w
    v_cfg["rules_weight"] = rules_w / total_w
    return cfg


def load_config(config_path: str | Path | None = None) -> dict[str, Any]:
    """Load diagnostic thresholds from YAML and validate structure."""
    path = Path(config_path) if config_path is not None else DEFAULT_CONFIG_PATH
    if not path.exists():
        raise FileNotFoundError(f"Threshold config file not found: {path}")

    return parse_config_yaml(path.read_text(encoding="utf-8"))


def save_config(config: dict[str, Any], config_path: str | Path | None = None) -> Path:
    """Persist diagnostic configuration back to YAML."""
    path = Path(config_path) if config_path is not None else DEFAULT_CONFIG_PATH
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(config, f, sort_keys=False, default_flow_style=False)
    return path

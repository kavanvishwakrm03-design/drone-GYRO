"""Tests for IMU telemetry validation (columns, units, gaps, sampling rate)."""

from __future__ import annotations

import numpy as np
import pandas as pd

from gyrocheck.config_loader import load_config
from gyrocheck.sample_data import generate_sample_data
from gyrocheck.validation import validate_imu_dataframe


def test_valid_healthy_telemetry_passes() -> None:
    cfg = load_config()
    sample = generate_sample_data("healthy", fs_hz=1000.0, duration_s=4.0)
    res = validate_imu_dataframe(sample.df, cfg)

    assert res.is_valid is True
    assert res.data_quality == "good"
    assert res.data_quality_score >= 0.85
    assert abs(res.fs_hz - 1000.0) < 1.0
    assert res.num_gaps == 0
    assert res.errors == []


def test_missing_columns_rejected() -> None:
    cfg = load_config()
    df = pd.DataFrame({"time_s": [0.0, 0.01], "gx": [0.0, 0.1]})
    res = validate_imu_dataframe(df, cfg)

    assert res.is_valid is False
    assert any("Missing required column" in err for err in res.errors)


def test_unit_warning_when_accel_looks_like_g() -> None:
    cfg = load_config()
    sample = generate_sample_data("healthy", fs_hz=500.0, duration_s=3.0)
    df = sample.df.copy()
    df[["ax", "ay", "az"]] = df[["ax", "ay", "az"]] / 9.80665

    res = validate_imu_dataframe(df, cfg)
    assert res.is_valid is True
    assert any("instead of 'm/s^2'" in w for w in res.warnings)
    assert res.data_quality in ("fair", "poor")


def test_gaps_and_jitter_detected_and_resampled() -> None:
    cfg = load_config()
    sample = generate_sample_data("healthy", fs_hz=500.0, duration_s=4.0)
    df = sample.df.copy()
    # Drop 25% of middle timestamps to create a big telemetry gap
    drop_mask = ~((df["time_s"] > 1.2) & (df["time_s"] < 2.2))
    df_gapped = df.loc[drop_mask].reset_index(drop=True)

    res = validate_imu_dataframe(df_gapped, cfg)
    assert res.is_valid is True
    assert res.num_gaps >= 1
    assert res.gap_fraction > 0.15
    assert res.resampled_for_uniformity is True
    assert res.data_quality == "poor"
    assert any("gap" in w.lower() for w in res.warnings)


def test_low_sampling_rate_triggers_warning() -> None:
    cfg = load_config()
    sample = generate_sample_data("healthy", fs_hz=120.0, duration_s=4.0)
    res = validate_imu_dataframe(sample.df, cfg)

    assert res.is_valid is True
    assert abs(res.fs_hz - 120.0) < 1.0
    assert any("below recommended" in w.lower() for w in res.warnings)

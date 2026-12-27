"""Tests for Isolation Forest, engineering rules, root-cause diagnosis, and verdicts."""

from __future__ import annotations

import pytest

from gyrocheck.config_loader import load_config
from gyrocheck.pipeline import analyze_imu_dataframe
from gyrocheck.sample_data import generate_sample_data


@pytest.mark.parametrize(
    ("scenario", "expected_verdict", "expected_cause_substring"),
    [
        ("healthy", "Normal", "Nominal Flight"),
        ("propeller_imbalance", "Abnormal", "Propeller Imbalance"),
        ("loose_imu_mounting", "Abnormal", "Loose IMU Mounting"),
        ("motor_bearing_fault", "Abnormal", "Motor Bearing Fault"),
        ("sensor_bias_noise", "Abnormal", "Sensor Bias"),
    ],
)
def test_all_five_sample_scenarios_end_to_end(
    scenario: str,
    expected_verdict: str,
    expected_cause_substring: str,
) -> None:
    cfg = load_config()
    sample = generate_sample_data(
        scenario=scenario,
        fs_hz=1000.0,
        duration_s=6.0,
        rpm=6000.0,
        blade_count=3,
        seed=42,
    )
    val, report = analyze_imu_dataframe(
        sample.df,
        rpm=sample.rpm,
        blade_count=sample.blade_count,
        config=cfg,
    )

    assert val.is_valid is True
    assert report is not None
    assert report.verdict == expected_verdict
    assert report.likely_causes
    assert expected_cause_substring.lower() in report.likely_causes[0].cause.lower()
    assert 0.0 <= report.confidence_pct <= 100.0

    if scenario == "healthy":
        assert report.ai_score < 0.25
        assert report.rules_score == 0.0
    else:
        assert report.ai_score >= 0.50
        assert report.rules_score >= 0.50
        assert len(report.rule_flags) >= 1
        assert len(report.ai.top_flagged_features) >= 1


def test_fault_attribution_specificity() -> None:
    cfg = load_config()

    bearing = generate_sample_data("motor_bearing_fault", fs_hz=1000.0, duration_s=6.0)
    _, rep_b = analyze_imu_dataframe(bearing.df, rpm=6000.0, blade_count=3, config=cfg)
    assert rep_b is not None
    top_feat_names_b = {f.feature for f in rep_b.ai.top_flagged_features}
    assert top_feat_names_b & {"accel_kurtosis_max", "gyro_kurtosis_max", "accel_crest_max", "high_freq_ratio_max"}

    bias = generate_sample_data("sensor_bias_noise", fs_hz=1000.0, duration_s=6.0)
    _, rep_s = analyze_imu_dataframe(bias.df, rpm=6000.0, blade_count=3, config=cfg)
    assert rep_s is not None
    top_feat_names_s = {f.feature for f in rep_s.ai.top_flagged_features}
    assert top_feat_names_s & {"gyro_bias_norm_dps", "accel_gravity_err_mps2", "accel_spectral_flatness", "gyro_spectral_flatness"}


def test_requires_inspection_on_low_sample_rate_and_poor_data() -> None:
    cfg = load_config()

    # Case 1: Low sampling rate cannot resolve rotor frequency (100 Hz at 150 Hz fs)
    low_fs = generate_sample_data("healthy", fs_hz=150.0, duration_s=6.0, rpm=6000.0, blade_count=3)
    _, rep_low = analyze_imu_dataframe(low_fs.df, rpm=6000.0, blade_count=3, config=cfg)
    assert rep_low is not None
    assert rep_low.verdict == "Requires inspection"
    assert "insufficient" in rep_low.likely_causes[0].cause.lower()

    # Case 2: Poor data with suspected 'g' units instead of m/s^2
    healthy = generate_sample_data("healthy", fs_hz=1000.0, duration_s=6.0)
    df_g = healthy.df.copy()
    df_g[["ax", "ay", "az"]] = df_g[["ax", "ay", "az"]] / 9.80665
    df_g = df_g.iloc[::6].reset_index(drop=True)  # Also degrade fs below 200 Hz -> poor quality
    _, rep_poor = analyze_imu_dataframe(df_g, rpm=6000.0, blade_count=3, config=cfg)
    assert rep_poor is not None
    assert rep_poor.verdict == "Requires inspection"


def test_requires_inspection_on_weak_borderline_evidence() -> None:
    cfg = load_config()
    # Mild imbalance (severity 0.14) stays below engineering amplitude rules while AI detects subtle shift
    mild = generate_sample_data("propeller_imbalance", fs_hz=1000.0, duration_s=6.0, severity=0.14)
    _, rep_mild = analyze_imu_dataframe(mild.df, rpm=6000.0, blade_count=3, config=cfg)
    assert rep_mild is not None
    assert rep_mild.rules_score == 0.0
    assert rep_mild.ai_score > 0.35
    assert rep_mild.verdict == "Requires inspection"

"""Tests for mechanical frequency resolution, rotor 1X / BPF tracking, and config editing."""

from __future__ import annotations

from pathlib import Path

from gyrocheck.config_loader import load_config, save_config
from gyrocheck.mechanical import analyze_mechanical_frequencies
from gyrocheck.sample_data import generate_sample_data
from gyrocheck.signal_processing import process_imu_signals


def test_rotor_and_bpf_markers_and_nyquist_warnings() -> None:
    cfg = load_config()
    # 6000 RPM -> 1X = 100 Hz; 3 blades -> BPF = 300 Hz.
    # At fs = 1000 Hz (Nyquist 500 Hz), both are resolvable.
    sample = generate_sample_data("propeller_imbalance", fs_hz=1000.0, duration_s=4.0, rpm=6000.0, blade_count=3)
    proc = process_imu_signals(sample.df, fs_hz=1000.0, config=cfg)
    mech_ok = analyze_mechanical_frequencies(proc, cfg, rpm=6000.0, blade_count=3)

    assert mech_ok.rotor_freq_hz == 100.0
    assert mech_ok.bpf_hz == 300.0
    assert mech_ok.rotor_resolvable is True
    assert mech_ok.bpf_resolvable is True
    assert (mech_ok.rotor_1x_ratio_accel or 0.0) > 0.55
    assert not mech_ok.warnings

    # At fs = 150 Hz (Nyquist 75 Hz), neither 100 Hz nor 300 Hz can be resolved.
    sample_low = generate_sample_data("healthy", fs_hz=150.0, duration_s=4.0, rpm=6000.0, blade_count=3)
    proc_low = process_imu_signals(sample_low.df, fs_hz=150.0, config=cfg)
    mech_low = analyze_mechanical_frequencies(proc_low, cfg, rpm=6000.0, blade_count=3)

    assert mech_low.rotor_resolvable is False
    assert mech_low.bpf_resolvable is False
    assert len(mech_low.warnings) >= 2
    assert any("too low to resolve rotor frequency" in w.lower() for w in mech_low.warnings)
    assert any("too low to resolve blade-pass frequency" in w.lower() for w in mech_low.warnings)


def test_optional_rpm_and_blade_count_omitted() -> None:
    cfg = load_config()
    sample = generate_sample_data("propeller_imbalance", fs_hz=1000.0, duration_s=4.0)
    proc = process_imu_signals(sample.df, fs_hz=1000.0, config=cfg)
    mech = analyze_mechanical_frequencies(proc, cfg, rpm=None, blade_count=None)

    assert mech.rotor_freq_hz is None
    assert mech.bpf_hz is None
    assert mech.rotor_resolvable is None
    assert mech.bpf_resolvable is None
    assert mech.dominant_narrowband_ratio_accel > 0.55


def test_editable_config_round_trip(tmp_path: Path) -> None:
    cfg = load_config()
    cfg["thresholds"]["accel_rms_warn_mps2"] = 9.99
    custom_path = tmp_path / "custom_thresholds.yaml"
    save_config(cfg, custom_path)

    reloaded = load_config(custom_path)
    assert reloaded["thresholds"]["accel_rms_warn_mps2"] == 9.99

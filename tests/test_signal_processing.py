"""Tests for gravity/bias removal, non-destructive filtering, and per-axis spectral features."""

from __future__ import annotations

import numpy as np
import pandas as pd

from gyrocheck.config_loader import load_config
from gyrocheck.signal_processing import process_imu_signals


def test_gravity_and_bias_removed_without_hiding_fault_bands() -> None:
    cfg = load_config()
    fs_hz = 1000.0
    t = np.arange(0.0, 4.0, 1.0 / fs_hz)

    # 16 Hz loose-mount tone + 100 Hz 1X tone + 340 Hz bearing tone + large static bias + gravity
    az = 9.80665 + 4.0 + 1.5 * np.sin(2.0 * np.pi * 16.0 * t) + 2.0 * np.sin(2.0 * np.pi * 100.0 * t)
    ax = -2.5 + 3.0 * np.sin(2.0 * np.pi * 340.0 * t) + 0.5 * np.sin(2.0 * np.pi * 0.25 * t)
    ay = np.zeros_like(t)
    gx = 15.0 + 10.0 * np.sin(2.0 * np.pi * 100.0 * t)
    gy = np.zeros_like(t)
    gz = np.zeros_like(t)

    df = pd.DataFrame(
        {"time_s": t, "gx": gx, "gy": gy, "gz": gz, "ax": ax, "ay": ay, "az": az}
    )
    proc = process_imu_signals(df, fs_hz=fs_hz, config=cfg)

    # Raw bias/gravity error preserved before filtering
    assert abs(proc.axes["gx"].raw_mean - 15.0) < 0.1
    assert proc.accel_gravity_error_mps2 > 3.5

    # Conditioned signals centered near zero (gravity & DC removed)
    assert abs(float(np.mean(proc.conditioned_signals["az"]))) < 0.05
    assert abs(float(np.mean(proc.conditioned_signals["gx"]))) < 0.05

    # Fault bands at 16 Hz, 100 Hz, and 340 Hz preserved cleanly
    az_fft_f = proc.axes["az"].fft_freqs_hz
    az_fft_a = proc.axes["az"].fft_amplitudes
    amp_16 = float(np.max(az_fft_a[(az_fft_f >= 15.0) & (az_fft_f <= 17.0)]))
    amp_100 = float(np.max(az_fft_a[(az_fft_f >= 99.0) & (az_fft_f <= 101.0)]))
    assert 1.2 < amp_16 < 1.8
    assert 1.7 < amp_100 < 2.3

    ax_fft_f = proc.axes["ax"].fft_freqs_hz
    ax_fft_a = proc.axes["ax"].fft_amplitudes
    amp_340 = float(np.max(ax_fft_a[(ax_fft_f >= 339.0) & (ax_fft_f <= 341.0)]))
    assert 2.6 < amp_340 < 3.4
    assert proc.axes["gx"].dominant_freq_hz > 98.0 and proc.axes["gx"].dominant_freq_hz < 102.0


def test_per_axis_statistics_and_spectral_outputs() -> None:
    cfg = load_config()
    fs_hz = 800.0
    t = np.arange(0.0, 3.0, 1.0 / fs_hz)

    # Pure sine on gx (amplitude 10 -> RMS ~ 7.071, peak ~ 10, crest ~ 1.414, excess kurt ~ -1.5)
    gx = 10.0 * np.sin(2.0 * np.pi * 80.0 * t)
    df = pd.DataFrame(
        {
            "time_s": t,
            "gx": gx,
            "gy": np.zeros_like(t),
            "gz": np.zeros_like(t),
            "ax": np.zeros_like(t),
            "ay": np.zeros_like(t),
            "az": np.full_like(t, 9.80665),
        }
    )
    proc = process_imu_signals(df, fs_hz=fs_hz, config=cfg)
    gx_res = proc.axes["gx"]

    assert 6.7 < gx_res.rms < 7.4
    assert 9.5 < gx_res.peak < 10.5
    assert 1.3 < gx_res.crest_factor < 1.55
    assert gx_res.kurtosis < -1.2
    assert gx_res.psd_freqs_hz.size == gx_res.psd_values.size
    assert gx_res.spec_power_db.shape == (gx_res.spec_freqs_hz.size, gx_res.spec_times_s.size)

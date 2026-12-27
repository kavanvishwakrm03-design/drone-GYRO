"""Signal conditioning and per-axis time/frequency/time-frequency analysis."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
import pandas as pd
from scipy import signal, stats

from gyrocheck.validation import ACCEL_COLUMNS, AXIS_COLUMNS, GYRO_COLUMNS


@dataclass
class AxisAnalysis:
    """Computed time-domain, FFT, PSD, and spectrogram metrics for a single IMU axis."""

    axis: str
    sensor_group: str
    unit: str
    raw_mean: float
    raw_std: float
    drift_slope_per_s: float
    rms: float
    peak: float
    crest_factor: float
    kurtosis: float
    spectral_flatness: float
    dominant_freq_hz: float
    dominant_amp: float
    fft_freqs_hz: np.ndarray
    fft_amplitudes: np.ndarray
    psd_freqs_hz: np.ndarray
    psd_values: np.ndarray
    spec_freqs_hz: np.ndarray
    spec_times_s: np.ndarray
    spec_power_db: np.ndarray


@dataclass
class ProcessedIMU:
    """Full conditioned telemetry and per-axis spectral/statistical analysis."""

    time_s: np.ndarray
    fs_hz: float
    nyquist_hz: float
    highpass_cutoff_hz: float
    raw_signals: dict[str, np.ndarray]
    conditioned_signals: dict[str, np.ndarray]
    axes: dict[str, AxisAnalysis]
    gyro_bias_norm_dps: float
    gyro_max_abs_bias_dps: float
    accel_gravity_error_mps2: float
    welch_df_hz: float


def _spectral_flatness(psd_freqs: np.ndarray, psd_vals: np.ndarray, f_low: float, f_high: float) -> float:
    mask = (psd_freqs >= f_low) & (psd_freqs <= f_high)
    band = psd_vals[mask]
    if band.size < 4:
        band = psd_vals
    eps = 1e-18
    band = np.maximum(band, eps)
    geo_mean = float(np.exp(np.mean(np.log(band))))
    arith_mean = float(np.mean(band))
    if arith_mean <= eps:
        return 0.0
    return float(np.clip(geo_mean / arith_mean, 0.0, 1.0))


def _remove_gravity_and_bias(
    x: np.ndarray,
    fs_hz: float,
    cutoff_hz: float,
    order: int,
) -> tuple[np.ndarray, float]:
    """Remove DC bias/gravity and slow attitude drift while preserving fault bands."""
    centered = x - float(np.mean(x))
    nyquist = 0.5 * fs_hz

    # Ensure cutoff stays safely below Nyquist and effective for the recording length.
    effective_cutoff = min(cutoff_hz, 0.25 * nyquist)
    if effective_cutoff <= 0.05 or len(centered) < 24:
        return signal.detrend(centered, type="linear"), 0.0

    sos_lp = signal.butter(order, effective_cutoff, btype="lowpass", fs=fs_hz, output="sos")
    # Check sosfiltfilt padlen safety; fall back to linear detrend if array too short.
    padlen = 3 * (2 * sos_lp.shape[0] + 1)
    if len(centered) <= padlen + 4:
        return signal.detrend(centered, type="linear"), 0.0

    # Subtracting the zero-phase lowpass baseline removes gravity and slow attitude drift
    # while avoiding edge ringing on high-frequency vibration waves.
    baseline = signal.sosfiltfilt(sos_lp, centered, padtype="odd")
    filtered = centered - baseline
    return filtered, float(effective_cutoff)


def process_imu_signals(
    df_clean: pd.DataFrame,
    fs_hz: float,
    config: dict[str, Any],
) -> ProcessedIMU:
    """Condition all 6 IMU axes and compute statistical, FFT, PSD, and spectrogram features."""
    p_cfg = config["processing"]
    v_cfg = config["validation"]

    t = df_clean["time_s"].to_numpy(dtype=float)
    t_rel = t - t[0]
    nyquist = 0.5 * fs_hz

    cutoff_target = float(p_cfg["highpass_cutoff_hz"])
    filter_order = int(p_cfg["filter_order"])
    welch_seg_s = float(p_cfg["welch_segment_s"])
    spec_win_s = float(p_cfg["spectrogram_window_s"])
    spec_overlap = float(p_cfg["spectrogram_overlap"])
    g_expected = float(v_cfg["gravity_expected_mps2"])

    raw_signals: dict[str, np.ndarray] = {}
    conditioned_signals: dict[str, np.ndarray] = {}
    axes_analysis: dict[str, AxisAnalysis] = {}

    n_samples = len(t_rel)
    nperseg_welch = int(np.clip(round(welch_seg_s * fs_hz), 64, n_samples))
    nfft_welch = max(nperseg_welch, 256 if n_samples >= 256 else nperseg_welch)

    nperseg_spec = int(np.clip(round(spec_win_s * fs_hz), 32, max(32, n_samples // 2)))
    noverlap_spec = int(np.clip(round(nperseg_spec * spec_overlap), 0, nperseg_spec - 1))

    effective_cutoff_used = cutoff_target

    for col in AXIS_COLUMNS:
        raw = df_clean[col].to_numpy(dtype=float)
        raw_signals[col] = raw
        raw_mean = float(np.mean(raw))
        raw_std = float(np.std(raw))

        # Linear drift rate over the recording
        if len(t_rel) >= 4 and (t_rel[-1] - t_rel[0]) > 1e-6:
            slope = float(np.polyfit(t_rel, raw, 1)[0])
        else:
            slope = 0.0

        cond, effective_cutoff_used = _remove_gravity_and_bias(
            raw, fs_hz=fs_hz, cutoff_hz=cutoff_target, order=filter_order
        )
        conditioned_signals[col] = cond

        rms = float(np.sqrt(np.mean(cond**2)))
        peak = float(np.max(np.abs(cond)))
        crest = float(peak / rms) if rms > 1e-12 else 0.0
        kurt = float(stats.kurtosis(cond, fisher=True, bias=False)) if len(cond) >= 4 and rms > 1e-12 else 0.0

        # Single-sided coherent-gain-corrected Hann FFT
        win = np.hanning(n_samples)
        coherent_gain = float(np.sum(win))
        if coherent_gain <= 0:
            coherent_gain = float(n_samples)
        fft_vals = np.fft.rfft(cond * win)
        fft_freqs = np.fft.rfftfreq(n_samples, d=1.0 / fs_hz)
        fft_amp = (2.0 / coherent_gain) * np.abs(fft_vals)
        if fft_amp.size > 0:
            fft_amp[0] *= 0.5
            if n_samples % 2 == 0 and fft_amp.size > 1:
                fft_amp[-1] *= 0.5

        # Dominant frequency peak above highpass cutoff
        valid_fft = fft_freqs >= max(effective_cutoff_used * 1.2, 2.0)
        if np.any(valid_fft):
            idx_local = int(np.argmax(fft_amp[valid_fft]))
            dom_freq = float(fft_freqs[valid_fft][idx_local])
            dom_amp = float(fft_amp[valid_fft][idx_local])
        else:
            dom_freq = 0.0
            dom_amp = 0.0

        # Welch PSD
        psd_freqs, psd_vals = signal.welch(
            cond,
            fs=fs_hz,
            window="hann",
            nperseg=nperseg_welch,
            noverlap=nperseg_welch // 2,
            nfft=nfft_welch,
        )
        flatness = _spectral_flatness(
            psd_freqs, psd_vals, f_low=max(effective_cutoff_used * 1.5, 3.0), f_high=0.95 * nyquist
        )

        # Spectrogram
        spec_freqs, spec_times, sxx = signal.spectrogram(
            cond,
            fs=fs_hz,
            window="hann",
            nperseg=nperseg_spec,
            noverlap=noverlap_spec,
            mode="psd",
        )
        spec_db = 10.0 * np.log10(np.maximum(sxx, 1e-12))

        sensor_group = "gyro" if col in GYRO_COLUMNS else "accel"
        unit = "deg/s" if col in GYRO_COLUMNS else "m/s^2"

        axes_analysis[col] = AxisAnalysis(
            axis=col,
            sensor_group=sensor_group,
            unit=unit,
            raw_mean=raw_mean,
            raw_std=raw_std,
            drift_slope_per_s=slope,
            rms=rms,
            peak=peak,
            crest_factor=crest,
            kurtosis=kurt,
            spectral_flatness=flatness,
            dominant_freq_hz=dom_freq,
            dominant_amp=dom_amp,
            fft_freqs_hz=fft_freqs,
            fft_amplitudes=fft_amp,
            psd_freqs_hz=psd_freqs,
            psd_values=psd_vals,
            spec_freqs_hz=spec_freqs,
            spec_times_s=spec_times,
            spec_power_db=spec_db,
        )

    gyro_means = np.array([axes_analysis[c].raw_mean for c in GYRO_COLUMNS], dtype=float)
    gyro_bias_norm = float(np.linalg.norm(gyro_means))
    gyro_max_abs_bias = float(np.max(np.abs(gyro_means)))

    accel_means = np.array([axes_analysis[c].raw_mean for c in ACCEL_COLUMNS], dtype=float)
    accel_gravity_err = float(abs(np.linalg.norm(accel_means) - g_expected))

    welch_df_hz = float(fs_hz / nfft_welch)

    return ProcessedIMU(
        time_s=t_rel,
        fs_hz=fs_hz,
        nyquist_hz=nyquist,
        highpass_cutoff_hz=effective_cutoff_used,
        raw_signals=raw_signals,
        conditioned_signals=conditioned_signals,
        axes=axes_analysis,
        gyro_bias_norm_dps=gyro_bias_norm,
        gyro_max_abs_bias_dps=gyro_max_abs_bias,
        accel_gravity_error_mps2=accel_gravity_err,
        welch_df_hz=welch_df_hz,
    )

"""Isolation Forest anomaly detection trained on healthy windows with feature attribution."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np
import pandas as pd
from scipy import signal, stats
from sklearn.ensemble import IsolationForest
from sklearn.pipeline import Pipeline
from sklearn.preprocessing import StandardScaler

from gyrocheck.mechanical import MechanicalAnalysis
from gyrocheck.sample_data import generate_sample_data
from gyrocheck.signal_processing import ProcessedIMU, process_imu_signals
from gyrocheck.validation import ACCEL_COLUMNS, GYRO_COLUMNS

FEATURE_NAMES: tuple[str, ...] = (
    "accel_rms_mps2",
    "gyro_rms_dps",
    "accel_peak_mps2",
    "gyro_peak_dps",
    "accel_crest_max",
    "gyro_crest_max",
    "accel_kurtosis_max",
    "gyro_kurtosis_max",
    "gyro_bias_norm_dps",
    "accel_gravity_err_mps2",
    "accel_spectral_flatness",
    "gyro_spectral_flatness",
    "sub_rotor_ratio_max",
    "high_freq_ratio_max",
    "dominant_narrowband_ratio_max",
)

FEATURE_LABELS: dict[str, str] = {
    "accel_rms_mps2": "Accel Vector RMS (m/s²)",
    "gyro_rms_dps": "Gyro Vector RMS (deg/s)",
    "accel_peak_mps2": "Accel Peak Amplitude (m/s²)",
    "gyro_peak_dps": "Gyro Peak Amplitude (deg/s)",
    "accel_crest_max": "Accel Max Crest Factor",
    "gyro_crest_max": "Gyro Max Crest Factor",
    "accel_kurtosis_max": "Accel Max Excess Kurtosis",
    "gyro_kurtosis_max": "Gyro Max Excess Kurtosis",
    "gyro_bias_norm_dps": "Raw Gyro DC Bias Norm (deg/s)",
    "accel_gravity_err_mps2": "Raw Gravity Vector Error (m/s²)",
    "accel_spectral_flatness": "Accel Spectral Flatness",
    "gyro_spectral_flatness": "Gyro Spectral Flatness",
    "sub_rotor_ratio_max": "Sub-Rotor Band Energy Ratio",
    "high_freq_ratio_max": "High-Freq Band Energy Ratio",
    "dominant_narrowband_ratio_max": "Dominant Narrowband Ratio",
}


@dataclass
class FeatureAttribution:
    """Contribution of a single feature to the Isolation Forest anomaly score."""

    feature: str
    label: str
    observed_mean: float
    healthy_mean: float
    healthy_std: float
    z_score: float
    score_contribution: float
    contribution_pct: float


@dataclass
class WindowPrediction:
    """Per-window Isolation Forest decision score and anomalous status."""

    window_index: int
    start_s: float
    end_s: float
    center_s: float
    decision_score: float
    is_anomalous: bool


@dataclass
class AIAnalysisResult:
    """Isolation Forest model output, window timeline, and feature attributions."""

    ai_score: float
    mean_decision_score: float
    min_decision_score: float
    anomalous_window_fraction: float
    n_windows: int
    n_anomalous_windows: int
    n_training_windows: int
    windows: list[WindowPrediction] = field(default_factory=list)
    feature_attributions: list[FeatureAttribution] = field(default_factory=list)
    top_flagged_features: list[FeatureAttribution] = field(default_factory=list)


def _window_band_ratios(
    win_signals: dict[str, np.ndarray],
    fs_hz: float,
    hp_cutoff_hz: float,
    sub_band: tuple[float, float],
    high_band: tuple[float, float],
) -> tuple[float, float, float, float, float]:
    """Compute flatness and band ratios inside a single sliding window."""
    nyquist = 0.5 * fs_hz
    f_min = max(hp_cutoff_hz * 1.3, 2.0)
    f_max = 0.96 * nyquist

    n_win = len(next(iter(win_signals.values())))
    nperseg = min(n_win, max(32, n_win // 2))

    def group_metrics(cols: tuple[str, ...]) -> tuple[float, float, float, float]:
        psd_sum = None
        freqs = None
        flatness_vals = []
        for col in cols:
            f, pxx = signal.welch(
                win_signals[col],
                fs=fs_hz,
                window="hann",
                nperseg=nperseg,
                noverlap=nperseg // 2,
            )
            freqs = f
            psd_sum = pxx if psd_sum is None else psd_sum + pxx

            band_mask = (f >= f_min) & (f <= f_max)
            b = np.maximum(pxx[band_mask] if np.sum(band_mask) >= 4 else pxx, 1e-18)
            geo = float(np.exp(np.mean(np.log(b))))
            arith = float(np.mean(b))
            flatness_vals.append(float(np.clip(geo / arith, 0.0, 1.0)) if arith > 1e-18 else 0.0)

        assert freqs is not None and psd_sum is not None
        trap_fn = getattr(np, "trapezoid", None) or np.trapz
        df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 1.0

        def integrate(lo: float, hi: float) -> float:
            if hi <= lo:
                return 0.0
            m = (freqs >= lo) & (freqs <= hi)
            if np.sum(m) < 2:
                return float(np.sum(psd_sum[m]) * df)
            return float(trap_fn(psd_sum[m], freqs[m]))

        tot = integrate(f_min, f_max)
        if tot <= 1e-12:
            return float(np.mean(flatness_vals)), 0.0, 0.0, 0.0

        sub_r = float(np.clip(integrate(max(f_min, sub_band[0]), min(f_max, sub_band[1])) / tot, 0.0, 1.0))
        if high_band[1] > high_band[0]:
            hf_r = float(np.clip(integrate(high_band[0], min(f_max, high_band[1])) / tot, 0.0, 1.0))
        else:
            hf_r = 0.0

        pk_lo = max(sub_band[1] + 2.0, 56.0) if f_max > 70.0 else f_min
        pk_mask = (freqs >= pk_lo) & (freqs <= f_max)
        if np.any(pk_mask):
            dom_f = float(freqs[pk_mask][int(np.argmax(psd_sum[pk_mask]))])
            tol = max(6.0, 0.07 * dom_f)
            dom_r = float(np.clip(integrate(max(f_min, dom_f - tol), min(f_max, dom_f + tol)) / tot, 0.0, 1.0))
        else:
            dom_r = 0.0

        return float(np.mean(flatness_vals)), sub_r, hf_r, dom_r

    a_flat, a_sub, a_hf, a_dom = group_metrics(ACCEL_COLUMNS)
    g_flat, g_sub, g_hf, g_dom = group_metrics(GYRO_COLUMNS)
    return a_flat, g_flat, max(a_sub, g_sub), max(a_hf, g_hf), max(a_dom, g_dom)


def extract_window_features(
    processed: ProcessedIMU,
    sub_band: tuple[float, float],
    high_band: tuple[float, float],
    window_s: float,
    overlap: float,
    gravity_expected: float,
) -> tuple[np.ndarray, list[tuple[float, float]]]:
    """Segment IMU signals into sliding windows and extract multi-axis feature matrix."""
    t = processed.time_s
    n = len(t)
    fs_hz = processed.fs_hz

    win_len = int(np.clip(round(window_s * fs_hz), 64, n))
    step = max(16, int(round(win_len * (1.0 - np.clip(overlap, 0.0, 0.9)))))

    starts = list(range(0, max(1, n - win_len + 1), step))
    if starts and starts[-1] + win_len < n and (n - starts[-1]) >= win_len // 2:
        starts.append(max(0, n - win_len))
    if not starts:
        starts = [0]

    rows: list[list[float]] = []
    bounds: list[tuple[float, float]] = []

    for s_idx in starts:
        e_idx = min(n, s_idx + win_len)
        cond_win = {k: v[s_idx:e_idx] for k, v in processed.conditioned_signals.items()}
        raw_win = {k: v[s_idx:e_idx] for k, v in processed.raw_signals.items()}

        a_rms_axes = [float(np.sqrt(np.mean(cond_win[c] ** 2))) for c in ACCEL_COLUMNS]
        g_rms_axes = [float(np.sqrt(np.mean(cond_win[c] ** 2))) for c in GYRO_COLUMNS]
        accel_rms = float(np.linalg.norm(a_rms_axes))
        gyro_rms = float(np.linalg.norm(g_rms_axes))

        accel_peak = float(max(np.max(np.abs(cond_win[c])) for c in ACCEL_COLUMNS))
        gyro_peak = float(max(np.max(np.abs(cond_win[c])) for c in GYRO_COLUMNS))

        a_crest = [
            float(np.max(np.abs(cond_win[c])) / r) if r > 1e-12 else 0.0
            for c, r in zip(ACCEL_COLUMNS, a_rms_axes)
        ]
        g_crest = [
            float(np.max(np.abs(cond_win[c])) / r) if r > 1e-12 else 0.0
            for c, r in zip(GYRO_COLUMNS, g_rms_axes)
        ]

        a_kurt = [
            float(stats.kurtosis(cond_win[c], fisher=True, bias=False))
            if len(cond_win[c]) >= 4 and r > 1e-12
            else 0.0
            for c, r in zip(ACCEL_COLUMNS, a_rms_axes)
        ]
        g_kurt = [
            float(stats.kurtosis(cond_win[c], fisher=True, bias=False))
            if len(cond_win[c]) >= 4 and r > 1e-12
            else 0.0
            for c, r in zip(GYRO_COLUMNS, g_rms_axes)
        ]

        raw_g_means = np.array([float(np.mean(raw_win[c])) for c in GYRO_COLUMNS])
        gyro_bias_norm = float(np.linalg.norm(raw_g_means))

        raw_a_means = np.array([float(np.mean(raw_win[c])) for c in ACCEL_COLUMNS])
        accel_grav_err = float(abs(np.linalg.norm(raw_a_means) - gravity_expected))

        a_flat, g_flat, sub_r, hf_r, dom_r = _window_band_ratios(
            cond_win,
            fs_hz=fs_hz,
            hp_cutoff_hz=processed.highpass_cutoff_hz,
            sub_band=sub_band,
            high_band=high_band,
        )

        rows.append(
            [
                accel_rms,
                gyro_rms,
                accel_peak,
                gyro_peak,
                max(a_crest),
                max(g_crest),
                max(a_kurt),
                max(g_kurt),
                gyro_bias_norm,
                accel_grav_err,
                a_flat,
                g_flat,
                sub_r,
                hf_r,
                dom_r,
            ]
        )
        bounds.append((float(t[s_idx]), float(t[e_idx - 1])))

    return np.asarray(rows, dtype=float), bounds


def _build_healthy_training_features(
    fs_hz: float,
    mechanical: MechanicalAnalysis,
    config: dict[str, Any],
) -> np.ndarray:
    """Generate diverse healthy reference windows matched to the telemetry sampling rate."""
    ai_cfg = config["ai"]
    p_cfg = config["processing"]
    v_cfg = config["validation"]

    n_runs = int(ai_cfg["healthy_training_runs"])
    window_s = float(p_cfg["window_s"])
    overlap = float(p_cfg["window_overlap"])
    gravity_expected = float(v_cfg["gravity_expected_mps2"])

    base_rpm = mechanical.rpm if mechanical.rpm is not None else 6000.0
    blades = mechanical.blade_count if mechanical.blade_count is not None else 3
    rpm_scales = np.linspace(0.85, 1.15, max(n_runs, 2))

    feature_blocks: list[np.ndarray] = []
    for idx in range(n_runs):
        sample = generate_sample_data(
            scenario="healthy",
            fs_hz=fs_hz,
            duration_s=max(4.0, 6.0 * window_s),
            rpm=float(base_rpm * rpm_scales[idx % len(rpm_scales)]),
            blade_count=blades,
            seed=1000 + idx * 17,
        )
        proc_h = process_imu_signals(sample.df, fs_hz=fs_hz, config=config)
        X_h, _ = extract_window_features(
            proc_h,
            sub_band=mechanical.sub_rotor_band_hz,
            high_band=mechanical.high_freq_band_hz,
            window_s=window_s,
            overlap=overlap,
            gravity_expected=gravity_expected,
        )
        feature_blocks.append(X_h)

    return np.vstack(feature_blocks)


def run_isolation_forest_analysis(
    processed: ProcessedIMU,
    mechanical: MechanicalAnalysis,
    config: dict[str, Any],
) -> AIAnalysisResult:
    """Fit Isolation Forest on healthy windows, score flight windows, and attribute flags."""
    ai_cfg = config["ai"]
    p_cfg = config["processing"]
    v_cfg = config["validation"]

    window_s = float(p_cfg["window_s"])
    overlap = float(p_cfg["window_overlap"])
    gravity_expected = float(v_cfg["gravity_expected_mps2"])

    X_train = _build_healthy_training_features(processed.fs_hz, mechanical, config)
    X_eval, bounds = extract_window_features(
        processed,
        sub_band=mechanical.sub_rotor_band_hz,
        high_band=mechanical.high_freq_band_hz,
        window_s=window_s,
        overlap=overlap,
        gravity_expected=gravity_expected,
    )

    pipeline = Pipeline(
        [
            ("scaler", StandardScaler()),
            (
                "iforest",
                IsolationForest(
                    n_estimators=int(ai_cfg["n_estimators"]),
                    contamination=float(ai_cfg["contamination"]),
                    random_state=int(ai_cfg["random_state"]),
                ),
            ),
        ]
    )
    pipeline.fit(X_train)

    decision_scores = pipeline.decision_function(X_eval)
    dec_thresh = float(ai_cfg["window_anomaly_decision_threshold"])
    is_anom = decision_scores < dec_thresh

    windows: list[WindowPrediction] = []
    for idx, ((t0, t1), score, flagged) in enumerate(zip(bounds, decision_scores, is_anom)):
        windows.append(
            WindowPrediction(
                window_index=idx,
                start_s=t0,
                end_s=t1,
                center_s=0.5 * (t0 + t1),
                decision_score=float(score),
                is_anomalous=bool(flagged),
            )
        )

    n_windows = len(windows)
    n_anom = int(np.sum(is_anom))
    anom_frac = float(n_anom / max(n_windows, 1))

    # Calibrate AI severity in [0, 1] from anomalous window fraction and negative margin depth.
    neg_margins = np.clip(dec_thresh - decision_scores, 0.0, None)
    mean_neg = float(np.mean(neg_margins))
    depth_component = float(np.tanh(mean_neg / 0.14))
    ai_score = float(np.clip(0.65 * anom_frac + 0.35 * depth_component, 0.0, 1.0))

    # Counterfactual single-feature ablation on flagged windows (or all windows if none flagged).
    X_target = X_eval[is_anom] if n_anom > 0 else X_eval
    healthy_mean = np.mean(X_train, axis=0)
    healthy_median = np.median(X_train, axis=0)
    healthy_std = np.maximum(np.std(X_train, axis=0), 1e-4)

    base_target_score = float(np.mean(pipeline.decision_function(X_target)))
    raw_deltas: list[float] = []
    for j in range(X_eval.shape[1]):
        X_cf = X_target.copy()
        X_cf[:, j] = healthy_median[j]
        cf_score = float(np.mean(pipeline.decision_function(X_cf)))
        raw_deltas.append(max(0.0, cf_score - base_target_score))

    delta_sum = float(sum(raw_deltas))
    z_highlight = float(ai_cfg["feature_zscore_highlight"])

    attributions: list[FeatureAttribution] = []
    for j, feat in enumerate(FEATURE_NAMES):
        obs_mean = float(np.mean(X_target[:, j]))
        h_mean = float(healthy_mean[j])
        h_std = float(healthy_std[j])
        z_val = float((obs_mean - h_mean) / h_std)
        pct = float((100.0 * raw_deltas[j] / delta_sum) if delta_sum > 1e-9 else 0.0)
        attributions.append(
            FeatureAttribution(
                feature=feat,
                label=FEATURE_LABELS[feat],
                observed_mean=obs_mean,
                healthy_mean=h_mean,
                healthy_std=h_std,
                z_score=z_val,
                score_contribution=float(raw_deltas[j]),
                contribution_pct=pct,
            )
        )

    attributions.sort(
        key=lambda a: (a.score_contribution, abs(a.z_score)),
        reverse=True,
    )
    if n_anom > 0:
        top_flagged = [
            a for a in attributions if a.score_contribution > 0.002 or abs(a.z_score) >= z_highlight
        ][:6]
    else:
        top_flagged = []

    return AIAnalysisResult(
        ai_score=ai_score,
        mean_decision_score=float(np.mean(decision_scores)),
        min_decision_score=float(np.min(decision_scores)),
        anomalous_window_fraction=anom_frac,
        n_windows=n_windows,
        n_anomalous_windows=n_anom,
        n_training_windows=int(X_train.shape[0]),
        windows=windows,
        feature_attributions=attributions,
        top_flagged_features=top_flagged,
    )

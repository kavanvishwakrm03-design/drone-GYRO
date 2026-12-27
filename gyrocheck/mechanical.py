"""Mechanical frequency analysis (rotor 1X, blade-pass frequency, Nyquist checks)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np

from gyrocheck.signal_processing import ProcessedIMU
from gyrocheck.validation import ACCEL_COLUMNS, GYRO_COLUMNS


def _integrate_band(freqs: np.ndarray, psd: np.ndarray, f_low: float, f_high: float) -> float:
    if f_high <= f_low:
        return 0.0
    mask = (freqs >= f_low) & (freqs <= f_high)
    if np.sum(mask) < 2:
        # Handle narrow bands by summing bin power * df
        df = float(freqs[1] - freqs[0]) if len(freqs) > 1 else 1.0
        return float(np.sum(psd[mask]) * df)
    trap_fn = getattr(np, "trapezoid", None) or np.trapz
    return float(trap_fn(psd[mask], freqs[mask]))


@dataclass
class MechanicalAnalysis:
    """Rotor & blade-pass spectral metrics, resolution checks, and energy ratios."""

    rpm: float | None
    blade_count: int | None
    rotor_freq_hz: float | None
    rotor_2x_hz: float | None
    bpf_hz: float | None
    nyquist_hz: float
    rotor_resolvable: bool | None
    bpf_resolvable: bool | None
    frequency_resolution_ok: bool
    sub_rotor_band_hz: tuple[float, float]
    high_freq_band_hz: tuple[float, float]
    rotor_1x_ratio_accel: float | None
    rotor_1x_ratio_gyro: float | None
    bpf_ratio_accel: float | None
    bpf_ratio_gyro: float | None
    sub_rotor_ratio_accel: float
    sub_rotor_ratio_gyro: float
    high_freq_ratio_accel: float
    high_freq_ratio_gyro: float
    dominant_narrowband_ratio_accel: float
    dominant_narrowband_ratio_gyro: float
    dominant_freq_accel_hz: float
    dominant_freq_gyro_hz: float
    warnings: list[str] = field(default_factory=list)


def _group_spectral_metrics(
    processed: ProcessedIMU,
    columns: tuple[str, ...],
    rotor_freq_hz: float | None,
    bpf_hz: float | None,
    rotor_tol_hz: float,
    bpf_tol_hz: float,
    sub_band: tuple[float, float],
    high_band: tuple[float, float],
    rotor_resolvable: bool | None,
    bpf_resolvable: bool | None,
) -> dict[str, float | None]:
    nyq = processed.nyquist_hz
    f_min = max(processed.highpass_cutoff_hz * 1.3, 2.0)
    f_max = 0.96 * nyq

    # Sum PSD across the 3 orthogonal axes of the sensor group for orientation-robust power.
    first_ax = processed.axes[columns[0]]
    freqs = first_ax.psd_freqs_hz
    psd_sum = np.zeros_like(first_ax.psd_values)
    for col in columns:
        psd_sum = psd_sum + processed.axes[col].psd_values

    total_power = _integrate_band(freqs, psd_sum, f_min, f_max)
    if total_power <= 1e-12:
        return {
            "rotor_1x_ratio": 0.0 if rotor_resolvable else None,
            "bpf_ratio": 0.0 if bpf_resolvable else None,
            "sub_rotor_ratio": 0.0,
            "high_freq_ratio": 0.0,
            "dominant_narrowband_ratio": 0.0,
            "dominant_freq_hz": 0.0,
        }

    rotor_1x_ratio: float | None = None
    if rotor_freq_hz is not None and rotor_resolvable:
        p_1x = _integrate_band(
            freqs,
            psd_sum,
            max(f_min, rotor_freq_hz - rotor_tol_hz),
            min(f_max, rotor_freq_hz + rotor_tol_hz),
        )
        rotor_1x_ratio = float(np.clip(p_1x / total_power, 0.0, 1.0))

    bpf_ratio: float | None = None
    if bpf_hz is not None and bpf_resolvable:
        p_bpf = _integrate_band(
            freqs,
            psd_sum,
            max(f_min, bpf_hz - bpf_tol_hz),
            min(f_max, bpf_hz + bpf_tol_hz),
        )
        bpf_ratio = float(np.clip(p_bpf / total_power, 0.0, 1.0))

    p_sub = _integrate_band(
        freqs,
        psd_sum,
        max(f_min, sub_band[0]),
        min(f_max, sub_band[1]),
    )
    sub_rotor_ratio = float(np.clip(p_sub / total_power, 0.0, 1.0))

    if high_band[1] > high_band[0]:
        p_high = _integrate_band(freqs, psd_sum, high_band[0], min(f_max, high_band[1]))
        # Avoid counting 1X rotor imbalance as high-frequency bearing energy at very high RPM.
        if rotor_freq_hz is not None and rotor_resolvable and high_band[0] <= rotor_freq_hz <= high_band[1]:
            p_1x_overlap = _integrate_band(
                freqs,
                psd_sum,
                max(high_band[0], rotor_freq_hz - rotor_tol_hz),
                min(high_band[1], rotor_freq_hz + rotor_tol_hz),
            )
            p_high = max(0.0, p_high - p_1x_overlap)
        high_freq_ratio = float(np.clip(p_high / total_power, 0.0, 1.0))
    else:
        high_freq_ratio = 0.0

    # RPM-agnostic narrowband concentration around strongest spectral peak above sub-rotor band.
    peak_search_low = max(sub_band[1] + 2.0, 56.0) if f_max > 70.0 else f_min
    peak_mask = (freqs >= peak_search_low) & (freqs <= f_max)
    if np.any(peak_mask):
        peak_freqs = freqs[peak_mask]
        peak_psd = psd_sum[peak_mask]
        dom_freq = float(peak_freqs[int(np.argmax(peak_psd))])
        tol = max(rotor_tol_hz, 0.06 * dom_freq)
        p_dom = _integrate_band(freqs, psd_sum, max(f_min, dom_freq - tol), min(f_max, dom_freq + tol))
        dom_ratio = float(np.clip(p_dom / total_power, 0.0, 1.0))
    else:
        dom_freq = 0.0
        dom_ratio = 0.0

    return {
        "rotor_1x_ratio": rotor_1x_ratio,
        "bpf_ratio": bpf_ratio,
        "sub_rotor_ratio": sub_rotor_ratio,
        "high_freq_ratio": high_freq_ratio,
        "dominant_narrowband_ratio": dom_ratio,
        "dominant_freq_hz": dom_freq,
    }


def analyze_mechanical_frequencies(
    processed: ProcessedIMU,
    config: dict[str, Any],
    rpm: float | None = None,
    blade_count: int | None = None,
) -> MechanicalAnalysis:
    """Compute rotor/BPF frequencies, Nyquist/resolution warnings, and spectral band ratios."""
    m_cfg = config["mechanical"]
    nyquist = processed.nyquist_hz
    margin = float(m_cfg["nyquist_safety_margin"])
    min_df = float(m_cfg["min_freq_resolution_hz"])
    tol_min = float(m_cfg["rotor_band_tolerance_hz"])
    tol_pct = float(m_cfg["rotor_band_tolerance_pct"])
    bpf_tol_pct = float(m_cfg["bpf_band_tolerance_pct"])

    warnings: list[str] = []

    rpm_clean = float(rpm) if rpm is not None and rpm > 0 else None
    blades_clean = int(blade_count) if blade_count is not None and blade_count > 0 else None

    rotor_freq_hz = (rpm_clean / 60.0) if rpm_clean is not None else None
    rotor_2x_hz = (2.0 * rotor_freq_hz) if rotor_freq_hz is not None else None
    bpf_hz = (rotor_freq_hz * blades_clean) if (rotor_freq_hz is not None and blades_clean is not None) else None

    rotor_resolvable: bool | None = None
    bpf_resolvable: bool | None = None

    if rotor_freq_hz is not None:
        if rotor_freq_hz >= nyquist:
            rotor_resolvable = False
            warnings.append(
                f"Sample rate ({processed.fs_hz:.1f} Hz, Nyquist {nyquist:.1f} Hz) is too low "
                f"to resolve rotor frequency ({rotor_freq_hz:.1f} Hz at {rpm_clean:.0f} RPM); "
                "signal aliasing will mask 1X imbalance."
            )
        elif rotor_freq_hz >= margin * nyquist:
            rotor_resolvable = True
            warnings.append(
                f"Rotor frequency ({rotor_freq_hz:.1f} Hz) sits near Nyquist ({nyquist:.1f} Hz); "
                "spectral amplitude may suffer roll-off."
            )
        else:
            rotor_resolvable = True

    if bpf_hz is not None:
        if bpf_hz >= nyquist:
            bpf_resolvable = False
            warnings.append(
                f"Sample rate ({processed.fs_hz:.1f} Hz, Nyquist {nyquist:.1f} Hz) is too low "
                f"to resolve blade-pass frequency ({bpf_hz:.1f} Hz for {blades_clean} blades); "
                "aerodynamic BPF harmonics cannot be observed."
            )
        elif bpf_hz >= margin * nyquist:
            bpf_resolvable = True
            warnings.append(
                f"Blade-pass frequency ({bpf_hz:.1f} Hz) is close to Nyquist ({nyquist:.1f} Hz); "
                "higher sampling rate (>= "
                f"{2.5 * bpf_hz:.0f} Hz) is recommended."
            )
        else:
            bpf_resolvable = True

    freq_res_ok = processed.welch_df_hz <= min_df
    if not freq_res_ok:
        warnings.append(
            f"Spectral frequency bin spacing ({processed.welch_df_hz:.2f} Hz) exceeds {min_df:.1f} Hz; "
            "closely spaced rotor tones may smear together."
        )

    sub_low, sub_high = [float(v) for v in m_cfg["sub_rotor_band_hz"]]
    if rotor_freq_hz is not None and rotor_freq_hz > 14.0:
        sub_high = min(sub_high, 0.72 * rotor_freq_hz)
    sub_band = (sub_low, max(sub_low + 2.0, sub_high))

    hf_low, hf_high = [float(v) for v in m_cfg["high_freq_band_hz"]]
    if nyquist <= hf_low + 15.0:
        # Low-sample-rate fallback band in upper Nyquist third; note unresolved full bearing band.
        hf_band = (0.0, 0.0)
        warnings.append(
            f"Nyquist ({nyquist:.1f} Hz) is below high-frequency bearing carrier band ({hf_low:.0f} Hz)."
        )
    else:
        hf_band = (hf_low, min(hf_high, 0.96 * nyquist))

    rotor_tol = max(tol_min, tol_pct * rotor_freq_hz) if rotor_freq_hz else tol_min
    bpf_tol = max(tol_min, bpf_tol_pct * bpf_hz) if bpf_hz else tol_min

    accel_m = _group_spectral_metrics(
        processed,
        ACCEL_COLUMNS,
        rotor_freq_hz,
        bpf_hz,
        rotor_tol,
        bpf_tol,
        sub_band,
        hf_band,
        rotor_resolvable,
        bpf_resolvable,
    )
    gyro_m = _group_spectral_metrics(
        processed,
        GYRO_COLUMNS,
        rotor_freq_hz,
        bpf_hz,
        rotor_tol,
        bpf_tol,
        sub_band,
        hf_band,
        rotor_resolvable,
        bpf_resolvable,
    )

    return MechanicalAnalysis(
        rpm=rpm_clean,
        blade_count=blades_clean,
        rotor_freq_hz=rotor_freq_hz,
        rotor_2x_hz=rotor_2x_hz,
        bpf_hz=bpf_hz,
        nyquist_hz=nyquist,
        rotor_resolvable=rotor_resolvable,
        bpf_resolvable=bpf_resolvable,
        frequency_resolution_ok=freq_res_ok,
        sub_rotor_band_hz=sub_band,
        high_freq_band_hz=hf_band,
        rotor_1x_ratio_accel=accel_m["rotor_1x_ratio"],
        rotor_1x_ratio_gyro=gyro_m["rotor_1x_ratio"],
        bpf_ratio_accel=accel_m["bpf_ratio"],
        bpf_ratio_gyro=gyro_m["bpf_ratio"],
        sub_rotor_ratio_accel=float(accel_m["sub_rotor_ratio"] or 0.0),
        sub_rotor_ratio_gyro=float(gyro_m["sub_rotor_ratio"] or 0.0),
        high_freq_ratio_accel=float(accel_m["high_freq_ratio"] or 0.0),
        high_freq_ratio_gyro=float(gyro_m["high_freq_ratio"] or 0.0),
        dominant_narrowband_ratio_accel=float(accel_m["dominant_narrowband_ratio"] or 0.0),
        dominant_narrowband_ratio_gyro=float(gyro_m["dominant_narrowband_ratio"] or 0.0),
        dominant_freq_accel_hz=float(accel_m["dominant_freq_hz"] or 0.0),
        dominant_freq_gyro_hz=float(gyro_m["dominant_freq_hz"] or 0.0),
        warnings=warnings,
    )

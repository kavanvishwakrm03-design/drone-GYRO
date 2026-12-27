"""Input validation for drone IMU CSV telemetry (columns, units, gaps, sampling rate)."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

import numpy as np
import pandas as pd

AXIS_COLUMNS = ("gx", "gy", "gz", "ax", "ay", "az")
GYRO_COLUMNS = ("gx", "gy", "gz")
ACCEL_COLUMNS = ("ax", "ay", "az")


@dataclass
class ValidationResult:
    """Structured output from validating raw IMU CSV telemetry."""

    is_valid: bool
    data_quality: Literal["good", "fair", "poor"]
    data_quality_score: float
    df_clean: pd.DataFrame
    fs_hz: float
    duration_s: float
    n_samples: int
    num_gaps: int
    max_gap_s: float
    gap_fraction: float
    jitter_cv: float
    accel_gravity_norm_mps2: float
    resampled_for_uniformity: bool
    warnings: list[str] = field(default_factory=list)
    errors: list[str] = field(default_factory=list)
    unit_checks: dict[str, str] = field(default_factory=dict)


def validate_imu_dataframe(
    df_raw: pd.DataFrame,
    config: dict[str, Any],
) -> ValidationResult:
    """Validate schema, numeric integrity, physical units, timestamp gaps, and sampling rate."""
    v_cfg = config["validation"]
    required_cols: list[str] = list(v_cfg["required_columns"])

    warnings: list[str] = []
    errors: list[str] = []
    unit_checks: dict[str, str] = {}

    if df_raw is None or not isinstance(df_raw, pd.DataFrame) or df_raw.empty:
        return ValidationResult(
            is_valid=False,
            data_quality="poor",
            data_quality_score=0.0,
            df_clean=pd.DataFrame(columns=required_cols),
            fs_hz=0.0,
            duration_s=0.0,
            n_samples=0,
            num_gaps=0,
            max_gap_s=0.0,
            gap_fraction=1.0,
            jitter_cv=1.0,
            accel_gravity_norm_mps2=0.0,
            resampled_for_uniformity=False,
            warnings=[],
            errors=["Uploaded dataset is empty."],
            unit_checks={},
        )

    df = df_raw.copy()
    df.columns = [str(c).strip() for c in df.columns]

    missing_cols = [c for c in required_cols if c not in df.columns]
    if missing_cols:
        return ValidationResult(
            is_valid=False,
            data_quality="poor",
            data_quality_score=0.0,
            df_clean=pd.DataFrame(columns=required_cols),
            fs_hz=0.0,
            duration_s=0.0,
            n_samples=0,
            num_gaps=0,
            max_gap_s=0.0,
            gap_fraction=1.0,
            jitter_cv=1.0,
            accel_gravity_norm_mps2=0.0,
            resampled_for_uniformity=False,
            warnings=[],
            errors=[
                f"Missing required column(s): {', '.join(missing_cols)}. "
                f"Expected: {', '.join(required_cols)}."
            ],
            unit_checks={},
        )

    df = df[required_cols].copy()
    for col in required_cols:
        df[col] = pd.to_numeric(df[col], errors="coerce")

    finite_mask = np.isfinite(df.to_numpy(dtype=float)).all(axis=1)
    n_bad_rows = int((~finite_mask).sum())
    if n_bad_rows > 0:
        bad_frac = n_bad_rows / max(len(df), 1)
        df = df.loc[finite_mask].reset_index(drop=True)
        if bad_frac > 0.25:
            errors.append(
                f"{n_bad_rows} rows ({bad_frac:.1%}) contained NaN, Inf, or non-numeric values."
            )
        else:
            warnings.append(
                f"Removed {n_bad_rows} row(s) containing NaN, Inf, or non-numeric values."
            )

    min_samples = int(v_cfg["min_samples"])
    if len(df) < min_samples:
        errors.append(
            f"Insufficient samples ({len(df)}). At least {min_samples} valid rows are required."
        )
        return ValidationResult(
            is_valid=False,
            data_quality="poor",
            data_quality_score=0.0,
            df_clean=df,
            fs_hz=0.0,
            duration_s=0.0,
            n_samples=len(df),
            num_gaps=0,
            max_gap_s=0.0,
            gap_fraction=1.0,
            jitter_cv=1.0,
            accel_gravity_norm_mps2=0.0,
            resampled_for_uniformity=False,
            warnings=warnings,
            errors=errors,
            unit_checks={},
        )

    # Check monotonic timestamps & drop duplicate timestamps if isolated.
    t = df["time_s"].to_numpy(dtype=float)
    if np.any(np.diff(t) < 0):
        n_reversals = int(np.sum(np.diff(t) < 0))
        warnings.append(
            f"Detected {n_reversals} out-of-order timestamp step(s); sorting chronologically."
        )
        df = df.sort_values("time_s", kind="mergesort").reset_index(drop=True)
        t = df["time_s"].to_numpy(dtype=float)

    dup_mask = np.concatenate([[True], np.diff(t) > 0])
    n_dups = int((~dup_mask).sum())
    if n_dups > 0:
        warnings.append(f"Dropped {n_dups} duplicate timestamp row(s).")
        df = df.loc[dup_mask].reset_index(drop=True)
        t = df["time_s"].to_numpy(dtype=float)

    if len(df) < min_samples:
        errors.append(
            f"Only {len(df)} unique monotonic timestamps remain (need >= {min_samples})."
        )
        return ValidationResult(
            is_valid=False,
            data_quality="poor",
            data_quality_score=0.0,
            df_clean=df,
            fs_hz=0.0,
            duration_s=0.0,
            n_samples=len(df),
            num_gaps=0,
            max_gap_s=0.0,
            gap_fraction=1.0,
            jitter_cv=1.0,
            accel_gravity_norm_mps2=0.0,
            resampled_for_uniformity=False,
            warnings=warnings,
            errors=errors,
            unit_checks={},
        )

    # Normalize time origin to start cleanly while keeping relative spacing intact.
    dt = np.diff(t)
    median_dt = float(np.median(dt))
    if median_dt <= 0:
        errors.append("Median timestamp increment is non-positive.")
        return ValidationResult(
            is_valid=False,
            data_quality="poor",
            data_quality_score=0.0,
            df_clean=df,
            fs_hz=0.0,
            duration_s=0.0,
            n_samples=len(df),
            num_gaps=0,
            max_gap_s=0.0,
            gap_fraction=1.0,
            jitter_cv=1.0,
            accel_gravity_norm_mps2=0.0,
            resampled_for_uniformity=False,
            warnings=warnings,
            errors=errors,
            unit_checks={},
        )

    fs_hz = 1.0 / median_dt
    duration_s = float(t[-1] - t[0])

    # Gap & jitter analysis
    max_gap_factor = float(v_cfg["max_gap_factor"])
    gap_mask = dt > (max_gap_factor * median_dt)
    num_gaps = int(np.sum(gap_mask))
    max_gap_s = float(np.max(dt[gap_mask])) if num_gaps > 0 else float(np.max(dt))

    lost_time_s = float(np.sum(dt[gap_mask] - median_dt)) if num_gaps > 0 else 0.0
    gap_fraction = float(np.clip(lost_time_s / max(duration_s, median_dt), 0.0, 1.0))

    non_gap_dt = dt[~gap_mask]
    if len(non_gap_dt) >= 3 and np.mean(non_gap_dt) > 0:
        jitter_cv = float(np.std(non_gap_dt) / np.mean(non_gap_dt))
    else:
        jitter_cv = float(np.std(dt) / max(np.mean(dt), 1e-12))

    quality_score = 1.0

    # Time unit sanity & sampling rate checks
    if median_dt > 0.25:
        warnings.append(
            f"Time increment is large ({median_dt:.3f} s, fs={fs_hz:.2f} Hz). "
            "Verify that 'time_s' is in seconds rather than milliseconds or microseconds."
        )
        unit_checks["time_s"] = f"Suspect (fs={fs_hz:.2f} Hz)"
        quality_score = min(quality_score - 0.45, 0.45)
    else:
        unit_checks["time_s"] = f"OK ({fs_hz:.1f} Hz, duration {duration_s:.2f} s)"

    min_fs = float(v_cfg["min_recommended_fs_hz"])
    if fs_hz < min_fs:
        warnings.append(
            f"Sampling rate ({fs_hz:.1f} Hz) is below recommended {min_fs:.0f} Hz; "
            "high-frequency rotor/bearing harmonics may be aliased or unresolved."
        )
        quality_score -= 0.35 if fs_hz < 0.6 * min_fs else 0.20

    min_dur = float(v_cfg["min_duration_s"])
    if duration_s < min_dur:
        warnings.append(
            f"Recording duration ({duration_s:.2f} s) is shorter than {min_dur:.1f} s; "
            "spectral resolution and statistical confidence are reduced."
        )
        quality_score -= 0.25

    if num_gaps > 0:
        warnings.append(
            f"Detected {num_gaps} timestamp gap(s) (max {max_gap_s:.4f} s, "
            f"{gap_fraction:.1%} missing duration)."
        )
        if gap_fraction >= float(v_cfg["max_gap_fraction_poor"]):
            quality_score = min(quality_score - 0.45, 0.45)
        elif gap_fraction >= float(v_cfg["max_gap_fraction_warn"]):
            quality_score -= 0.22
        else:
            quality_score -= 0.08

    if jitter_cv >= float(v_cfg["max_jitter_cv_poor"]):
        warnings.append(
            f"Severe sampling jitter detected (CV={jitter_cv:.1%}); spectral leakage is likely."
        )
        quality_score = min(quality_score - 0.35, 0.45)
    elif jitter_cv >= float(v_cfg["max_jitter_cv_warn"]):
        warnings.append(
            f"Moderate sampling jitter detected (CV={jitter_cv:.1%}); resampled onto uniform grid."
        )
        quality_score -= 0.12

    # Unit plausibility checks for accelerometer (m/s^2) and gyro (deg/s)
    accel_arr = df[list(ACCEL_COLUMNS)].to_numpy(dtype=float)
    accel_norms = np.linalg.norm(accel_arr, axis=1)
    accel_gravity_norm = float(np.median(accel_norms))
    g_low, g_high = v_cfg["unit_accel_g_suspect_range"]
    if g_low <= accel_gravity_norm <= g_high:
        warnings.append(
            f"Median acceleration magnitude is {accel_gravity_norm:.2f} m/s^2; "
            "values appear to be in 'g' instead of 'm/s^2' (expected ~9.81 m/s^2)."
        )
        unit_checks["accel"] = f"Suspect 'g' units ({accel_gravity_norm:.2f})"
        quality_score -= 0.40
    elif accel_gravity_norm < 0.3:
        warnings.append(
            f"Median acceleration magnitude is near zero ({accel_gravity_norm:.2f} m/s^2); "
            "expected ~9.81 m/s^2 including gravity."
        )
        unit_checks["accel"] = f"Low gravity baseline ({accel_gravity_norm:.2f} m/s^2)"
        quality_score -= 0.15
    else:
        unit_checks["accel"] = f"OK (median |a|={accel_gravity_norm:.2f} m/s^2)"

    gyro_arr = df[list(GYRO_COLUMNS)].to_numpy(dtype=float)
    gyro_max = float(np.max(np.abs(gyro_arr)))
    gyro_std_max = float(np.max(np.std(gyro_arr, axis=0)))
    if gyro_max > 0 and gyro_std_max < 0.08 and float(np.max(np.std(accel_arr, axis=0))) > 1.5:
        warnings.append(
            "Gyro standard deviation is extremely low relative to acceleration vibration; "
            "verify gyro units are deg/s rather than rad/s."
        )
        unit_checks["gyro"] = f"Verify units (max |g|={gyro_max:.3f})"
        quality_score -= 0.15
    else:
        unit_checks["gyro"] = f"OK (deg/s, max |g|={gyro_max:.1f})"

    # Uniform resampling when gaps or non-trivial jitter exist.
    resampled = False
    if num_gaps > 0 or jitter_cv > 1e-3:
        n_uniform = int(np.clip(round(duration_s * fs_hz) + 1, len(df), max(len(df) * 4, 120000)))
        t_uniform = np.linspace(t[0], t[-1], n_uniform)
        df_uniform = pd.DataFrame({"time_s": t_uniform})
        for col in AXIS_COLUMNS:
            df_uniform[col] = np.interp(t_uniform, t, df[col].to_numpy(dtype=float))
        df_clean = df_uniform
        fs_hz = float((n_uniform - 1) / max(duration_s, 1e-12))
        resampled = True
    else:
        df_clean = df.reset_index(drop=True)

    quality_score = float(np.clip(quality_score, 0.0, 1.0))
    if quality_score >= 0.78:
        data_quality: Literal["good", "fair", "poor"] = "good"
    elif quality_score >= 0.52:
        data_quality = "fair"
    else:
        data_quality = "poor"

    return ValidationResult(
        is_valid=True,
        data_quality=data_quality,
        data_quality_score=quality_score,
        df_clean=df_clean,
        fs_hz=fs_hz,
        duration_s=duration_s,
        n_samples=len(df_clean),
        num_gaps=num_gaps,
        max_gap_s=max_gap_s,
        gap_fraction=gap_fraction,
        jitter_cv=jitter_cv,
        accel_gravity_norm_mps2=accel_gravity_norm,
        resampled_for_uniformity=resampled,
        warnings=warnings,
        errors=errors,
        unit_checks=unit_checks,
    )

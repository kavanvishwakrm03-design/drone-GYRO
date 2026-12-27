"""End-to-end orchestration pipeline for Drone GyroCheck AI."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pandas as pd

from gyrocheck.ai_engine import run_isolation_forest_analysis
from gyrocheck.config_loader import load_config
from gyrocheck.diagnostics import DiagnosticReportData, run_full_diagnostics
from gyrocheck.mechanical import analyze_mechanical_frequencies
from gyrocheck.signal_processing import process_imu_signals
from gyrocheck.validation import ValidationResult, validate_imu_dataframe


def analyze_imu_dataframe(
    df_raw: pd.DataFrame,
    rpm: float | None = None,
    blade_count: int | None = None,
    config: dict[str, Any] | None = None,
    config_path: str | Path | None = None,
) -> tuple[ValidationResult, DiagnosticReportData | None]:
    """Run validation, signal conditioning, mechanical analysis, AI scoring, and verdict synthesis."""
    cfg = config if config is not None else load_config(config_path)

    validation = validate_imu_dataframe(df_raw, cfg)
    if not validation.is_valid:
        return validation, None

    processed = process_imu_signals(validation.df_clean, fs_hz=validation.fs_hz, config=cfg)
    mechanical = analyze_mechanical_frequencies(
        processed, config=cfg, rpm=rpm, blade_count=blade_count
    )
    ai_res = run_isolation_forest_analysis(processed, mechanical, config=cfg)
    report = run_full_diagnostics(validation, processed, mechanical, ai_res, config=cfg)
    return validation, report

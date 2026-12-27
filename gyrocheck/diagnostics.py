"""Engineering rules engine, root-cause diagnosis, confidence, and verdict logic."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

import numpy as np

from gyrocheck.ai_engine import AIAnalysisResult
from gyrocheck.mechanical import MechanicalAnalysis
from gyrocheck.signal_processing import ProcessedIMU
from gyrocheck.validation import ACCEL_COLUMNS, GYRO_COLUMNS, ValidationResult

VerdictType = Literal["Normal", "Abnormal", "Requires inspection"]


@dataclass
class RuleFlag:
    """Single engineering threshold rule evaluation result."""

    rule_id: str
    title: str
    axis_or_group: str
    feature_name: str
    measured_value: float
    unit: str
    warn_threshold: float
    crit_threshold: float
    severity: Literal["warning", "critical"]
    score: float
    explanation: str


@dataclass
class CauseCandidate:
    """Ranked root-cause hypothesis with likelihood and supporting evidence."""

    cause: str
    likelihood_pct: float
    summary: str
    evidence: list[str] = field(default_factory=list)


@dataclass
class DiagnosticReportData:
    """Complete end-to-end diagnostic output combining validation, physics, rules, and AI."""

    verdict: VerdictType
    confidence_pct: float
    confidence_label: Literal["High", "Medium", "Low"]
    combined_score: float
    rules_score: float
    ai_score: float
    verdict_rationale: str
    validation: ValidationResult
    processed: ProcessedIMU
    mechanical: MechanicalAnalysis
    ai: AIAnalysisResult
    rule_flags: list[RuleFlag] = field(default_factory=list)
    likely_causes: list[CauseCandidate] = field(default_factory=list)
    recommended_checks: list[str] = field(default_factory=list)
    is_hand_tilt: bool = False
    hand_tilt_notice: str = ""


def _ramp_score(value: float, warn: float, crit: float) -> tuple[Literal["ok", "warning", "critical"], float]:
    if value >= crit:
        extra = (value - crit) / max(crit, 1e-6)
        return "critical", float(np.clip(0.75 + 0.25 * np.tanh(extra), 0.75, 1.0))
    if value >= warn:
        frac = (value - warn) / max(crit - warn, 1e-6)
        return "warning", float(np.clip(0.35 + 0.40 * frac, 0.35, 0.75))
    return "ok", 0.0


def evaluate_engineering_rules(
    processed: ProcessedIMU,
    mechanical: MechanicalAnalysis,
    config: dict[str, Any],
) -> tuple[list[RuleFlag], float]:
    """Evaluate editable threshold rules and compute normalized rule severity score."""
    t_cfg = config["thresholds"]
    flags: list[RuleFlag] = []

    def max_axis_metric(cols: tuple[str, ...], attr: str) -> tuple[str, float]:
        best_col = cols[0]
        best_val = float(getattr(processed.axes[best_col], attr))
        for col in cols[1:]:
            val = float(getattr(processed.axes[col], attr))
            if val > best_val:
                best_val = val
                best_col = col
        return best_col, best_val

    def add_flag_if_triggered(
        rule_id: str,
        title: str,
        axis_or_group: str,
        feature_name: str,
        value: float,
        unit: str,
        warn: float,
        crit: float,
        detail: str,
    ) -> None:
        sev, score = _ramp_score(value, warn, crit)
        if sev != "ok":
            flags.append(
                RuleFlag(
                    rule_id=rule_id,
                    title=title,
                    axis_or_group=axis_or_group,
                    feature_name=feature_name,
                    measured_value=value,
                    unit=unit,
                    warn_threshold=warn,
                    crit_threshold=crit,
                    severity=sev,
                    score=score,
                    explanation=f"{detail} (measured {value:.2f} {unit}; warn >= {warn:.2f}, crit >= {crit:.2f}).",
                )
            )

    a_rms_ax, a_rms_val = max_axis_metric(ACCEL_COLUMNS, "rms")
    add_flag_if_triggered(
        "ACCEL_RMS",
        "Elevated Accelerometer Vibration RMS",
        a_rms_ax,
        "rms",
        a_rms_val,
        "m/s^2",
        float(t_cfg["accel_rms_warn_mps2"]),
        float(t_cfg["accel_rms_crit_mps2"]),
        f"Conditioned {a_rms_ax} RMS vibration exceeded threshold",
    )

    g_rms_ax, g_rms_val = max_axis_metric(GYRO_COLUMNS, "rms")
    add_flag_if_triggered(
        "GYRO_RMS",
        "Elevated Gyroscope Rate RMS",
        g_rms_ax,
        "rms",
        g_rms_val,
        "deg/s",
        float(t_cfg["gyro_rms_warn_dps"]),
        float(t_cfg["gyro_rms_crit_dps"]),
        f"Conditioned {g_rms_ax} angular rate RMS exceeded threshold",
    )

    a_pk_ax, a_pk_val = max_axis_metric(ACCEL_COLUMNS, "peak")
    add_flag_if_triggered(
        "ACCEL_PEAK",
        "High Accelerometer Peak Shock",
        a_pk_ax,
        "peak",
        a_pk_val,
        "m/s^2",
        float(t_cfg["accel_peak_warn_mps2"]),
        float(t_cfg["accel_peak_crit_mps2"]),
        f"Peak conditioned acceleration on {a_pk_ax} exceeded limit",
    )

    g_pk_ax, g_pk_val = max_axis_metric(GYRO_COLUMNS, "peak")
    add_flag_if_triggered(
        "GYRO_PEAK",
        "High Gyroscope Peak Spike",
        g_pk_ax,
        "peak",
        g_pk_val,
        "deg/s",
        float(t_cfg["gyro_peak_warn_dps"]),
        float(t_cfg["gyro_peak_crit_dps"]),
        f"Peak conditioned angular rate on {g_pk_ax} exceeded limit",
    )

    cf_ax, cf_val = max_axis_metric(ACCEL_COLUMNS + GYRO_COLUMNS, "crest_factor")
    add_flag_if_triggered(
        "CREST_FACTOR",
        "Impulsive Crest Factor Spike",
        cf_ax,
        "crest_factor",
        cf_val,
        "ratio",
        float(t_cfg["crest_factor_warn"]),
        float(t_cfg["crest_factor_crit"]),
        f"High peak-to-RMS impulsiveness on {cf_ax}",
    )

    kurt_ax, kurt_val = max_axis_metric(ACCEL_COLUMNS + GYRO_COLUMNS, "kurtosis")
    add_flag_if_triggered(
        "EXCESS_KURTOSIS",
        "Impulsive Excess Kurtosis",
        kurt_ax,
        "kurtosis",
        kurt_val,
        "kurt",
        float(t_cfg["kurtosis_warn"]),
        float(t_cfg["kurtosis_crit"]),
        f"Heavy-tailed impulsive distribution detected on {kurt_ax}",
    )

    gyro_bias_axis = max(GYRO_COLUMNS, key=lambda c: abs(processed.axes[c].raw_mean))
    add_flag_if_triggered(
        "GYRO_DC_BIAS",
        "Excessive Raw Gyroscope DC Bias",
        gyro_bias_axis,
        "raw_mean",
        processed.gyro_max_abs_bias_dps,
        "deg/s",
        float(t_cfg["gyro_bias_warn_dps"]),
        float(t_cfg["gyro_bias_crit_dps"]),
        f"Uncalibrated static DC offset on {gyro_bias_axis}",
    )

    add_flag_if_triggered(
        "ACCEL_GRAVITY_ERR",
        "Accelerometer Gravity Magnitude Error",
        "ax,ay,az",
        "accel_gravity_error",
        processed.accel_gravity_error_mps2,
        "m/s^2",
        float(t_cfg["accel_gravity_err_warn_mps2"]),
        float(t_cfg["accel_gravity_err_crit_mps2"]),
        "Mean 3-axis acceleration magnitude deviates from 9.81 m/s^2",
    )

    flat_ax, flat_val = max_axis_metric(ACCEL_COLUMNS + GYRO_COLUMNS, "spectral_flatness")
    noise_or_bias_active = (
        a_rms_val >= 0.50 * float(t_cfg["accel_rms_warn_mps2"])
        or g_rms_val >= 0.50 * float(t_cfg["gyro_rms_warn_dps"])
        or processed.gyro_max_abs_bias_dps >= float(t_cfg["gyro_bias_warn_dps"])
        or processed.accel_gravity_error_mps2 >= float(t_cfg["accel_gravity_err_warn_mps2"])
    )
    if noise_or_bias_active:
        add_flag_if_triggered(
            "SPECTRAL_FLATNESS",
            "Elevated Broadband Noise Floor",
            flat_ax,
            "spectral_flatness",
            flat_val,
            "flatness",
            float(t_cfg["spectral_flatness_warn"]),
            float(t_cfg["spectral_flatness_crit"]),
            f"Flat broadband white-noise spectrum on {flat_ax}",
        )

    vib_active = (
        a_rms_val >= 0.55 * float(t_cfg["accel_rms_warn_mps2"])
        or g_rms_val >= 0.55 * float(t_cfg["gyro_rms_warn_dps"])
    )

    # Rotor 1X imbalance rule (or dominant narrowband peak if RPM is omitted)
    if mechanical.rotor_freq_hz is not None and mechanical.rotor_resolvable:
        r1x_a = mechanical.rotor_1x_ratio_accel or 0.0
        r1x_g = mechanical.rotor_1x_ratio_gyro or 0.0
        r1x_val = max(r1x_a, r1x_g)
        grp = "accel" if r1x_a >= r1x_g else "gyro"
        if vib_active:
            add_flag_if_triggered(
                "ROTOR_1X_RATIO",
                "Dominant 1X Rotor Imbalance Energy",
                grp,
                "rotor_1x_ratio",
                r1x_val,
                "ratio",
                float(t_cfg["rotor_1x_ratio_warn"]),
                float(t_cfg["rotor_1x_ratio_crit"]),
                f"Spectral power concentrated at rotor 1X ({mechanical.rotor_freq_hz:.1f} Hz)",
            )
    else:
        dom_val = max(
            mechanical.dominant_narrowband_ratio_accel,
            mechanical.dominant_narrowband_ratio_gyro,
        )
        dom_freq = (
            mechanical.dominant_freq_accel_hz
            if mechanical.dominant_narrowband_ratio_accel >= mechanical.dominant_narrowband_ratio_gyro
            else mechanical.dominant_freq_gyro_hz
        )
        if vib_active:
            add_flag_if_triggered(
                "DOMINANT_NARROWBAND",
                "Dominant Narrowband Rotor-Band Peak",
                "accel/gyro",
                "dominant_narrowband_ratio",
                dom_val,
                "ratio",
                float(t_cfg["rotor_1x_ratio_warn"]),
                float(t_cfg["rotor_1x_ratio_crit"]),
                f"Narrowband energy concentrated near {dom_freq:.1f} Hz",
            )

    if mechanical.bpf_hz is not None and mechanical.bpf_resolvable and vib_active:
        bpf_a = mechanical.bpf_ratio_accel or 0.0
        bpf_g = mechanical.bpf_ratio_gyro or 0.0
        bpf_val = max(bpf_a, bpf_g)
        grp = "accel" if bpf_a >= bpf_g else "gyro"
        add_flag_if_triggered(
            "BPF_RATIO",
            "Elevated Blade-Pass Frequency Energy",
            grp,
            "bpf_ratio",
            bpf_val,
            "ratio",
            float(t_cfg["bpf_ratio_warn"]),
            float(t_cfg["bpf_ratio_crit"]),
            f"Spectral power elevated at BPF ({mechanical.bpf_hz:.1f} Hz)",
        )

    sub_val = max(mechanical.sub_rotor_ratio_accel, mechanical.sub_rotor_ratio_gyro)
    sub_grp = "accel" if mechanical.sub_rotor_ratio_accel >= mechanical.sub_rotor_ratio_gyro else "gyro"
    if a_rms_val >= 0.65 * float(t_cfg["accel_rms_warn_mps2"]) or g_rms_val >= 0.65 * float(t_cfg["gyro_rms_warn_dps"]):
        add_flag_if_triggered(
            "SUB_ROTOR_RESONANCE",
            "Sub-Rotor Structural Mounting Resonance",
            sub_grp,
            "sub_rotor_ratio",
            sub_val,
            "ratio",
            float(t_cfg["sub_rotor_ratio_warn"]),
            float(t_cfg["sub_rotor_ratio_crit"]),
            f"Energy concentrated in sub-rotor band {mechanical.sub_rotor_band_hz[0]:.0f}-{mechanical.sub_rotor_band_hz[1]:.0f} Hz",
        )

    hf_val = max(mechanical.high_freq_ratio_accel, mechanical.high_freq_ratio_gyro)
    hf_grp = "accel" if mechanical.high_freq_ratio_accel >= mechanical.high_freq_ratio_gyro else "gyro"
    if mechanical.high_freq_band_hz[1] > mechanical.high_freq_band_hz[0] and (
        a_rms_val >= 0.55 * float(t_cfg["accel_rms_warn_mps2"])
        or g_rms_val >= 0.55 * float(t_cfg["gyro_rms_warn_dps"])
        or cf_val >= float(t_cfg["crest_factor_warn"])
        or kurt_val >= float(t_cfg["kurtosis_warn"])
    ):
        add_flag_if_triggered(
            "HIGH_FREQ_CARRIER",
            "High-Frequency Bearing/Impact Carrier Energy",
            hf_grp,
            "high_freq_ratio",
            hf_val,
            "ratio",
            float(t_cfg["high_freq_ratio_warn"]),
            float(t_cfg["high_freq_ratio_crit"]),
            f"High-frequency band {mechanical.high_freq_band_hz[0]:.0f}-{mechanical.high_freq_band_hz[1]:.0f} Hz elevated",
        )

    flags.sort(key=lambda f: f.score, reverse=True)

    if not flags:
        rules_score = 0.0
    else:
        max_s = max(f.score for f in flags)
        top3_mean = float(np.mean([f.score for f in flags[:3]]))
        rules_score = float(np.clip(0.55 * max_s + 0.45 * top3_mean, 0.0, 1.0))

    return flags, rules_score


def _infer_likely_causes(
    validation: ValidationResult,
    processed: ProcessedIMU,
    mechanical: MechanicalAnalysis,
    rule_flags: list[RuleFlag],
    ai: AIAnalysisResult,
    config: dict[str, Any],
) -> list[CauseCandidate]:
    t_cfg = config["thresholds"]
    max_a_rms = max(processed.axes[c].rms for c in ACCEL_COLUMNS)
    max_g_rms = max(processed.axes[c].rms for c in GYRO_COLUMNS)
    max_cf = max(processed.axes[c].crest_factor for c in ACCEL_COLUMNS + GYRO_COLUMNS)
    max_kurt = max(processed.axes[c].kurtosis for c in ACCEL_COLUMNS + GYRO_COLUMNS)
    max_flat = max(processed.axes[c].spectral_flatness for c in ACCEL_COLUMNS + GYRO_COLUMNS)

    amp_active = max(
        max_a_rms / max(float(t_cfg["accel_rms_warn_mps2"]), 1e-6),
        max_g_rms / max(float(t_cfg["gyro_rms_warn_dps"]), 1e-6),
    )

    r1x = max(
        mechanical.rotor_1x_ratio_accel or 0.0,
        mechanical.rotor_1x_ratio_gyro or 0.0,
    )
    dom_r = max(
        mechanical.dominant_narrowband_ratio_accel,
        mechanical.dominant_narrowband_ratio_gyro,
    )
    imbalance_ratio = r1x if (mechanical.rotor_freq_hz is not None and mechanical.rotor_resolvable) else dom_r

    sub_r = max(mechanical.sub_rotor_ratio_accel, mechanical.sub_rotor_ratio_gyro)
    hf_r = max(mechanical.high_freq_ratio_accel, mechanical.high_freq_ratio_gyro)

    # 1) Propeller Imbalance
    imb_raw = 0.0
    imb_ev: list[str] = []
    if amp_active > 0.75 and imbalance_ratio >= 0.25:
        imb_raw += 0.45 * np.clip((imbalance_ratio - 0.20) / 0.40, 0.0, 1.3)
        imb_raw += 0.30 * np.clip((amp_active - 0.8) / 1.2, 0.0, 1.2)
        if max_kurt <= 1.2:
            imb_raw += 0.20
        if max_flat < float(t_cfg["spectral_flatness_warn"]):
            imb_raw += 0.10
        if imbalance_ratio >= float(t_cfg["rotor_1x_ratio_warn"]):
            freq_txt = (
                f"{mechanical.rotor_freq_hz:.1f} Hz (1X)"
                if mechanical.rotor_freq_hz
                else f"{mechanical.dominant_freq_accel_hz:.1f} Hz"
            )
            imb_ev.append(f"Narrowband energy ratio {imbalance_ratio:.1%} concentrated near {freq_txt}.")
        if max_a_rms >= float(t_cfg["accel_rms_warn_mps2"]):
            imb_ev.append(f"Elevated conditioned accel RMS ({max_a_rms:.2f} m/s^2) with quasi-sinusoidal kurtosis ({max_kurt:.2f}).")

    # 2) Loose IMU Mounting
    mnt_raw = 0.0
    mnt_ev: list[str] = []
    if amp_active > 0.70 and sub_r >= 0.18:
        mnt_raw += 0.55 * np.clip((sub_r - 0.18) / 0.40, 0.0, 1.3)
        mnt_raw += 0.25 * np.clip((max_g_rms / float(t_cfg["gyro_rms_warn_dps"]) - 0.8) / 1.4, 0.0, 1.2)
        if imbalance_ratio < float(t_cfg["rotor_1x_ratio_warn"]):
            mnt_raw += 0.15
        if max_kurt < float(t_cfg["kurtosis_crit"]):
            mnt_raw += 0.05
        if sub_r >= float(t_cfg["sub_rotor_ratio_warn"]):
            mnt_ev.append(
                f"Sub-rotor structural band ({mechanical.sub_rotor_band_hz[0]:.0f}-{mechanical.sub_rotor_band_hz[1]:.0f} Hz) holds {sub_r:.1%} of PSD power."
            )
        if max_g_rms >= float(t_cfg["gyro_rms_warn_dps"]):
            mnt_ev.append(f"Elevated rotational rocking rate (gyro RMS {max_g_rms:.1f} deg/s).")

    # 3) Motor Bearing Fault (requires impulsive waveform evidence, not flat Gaussian noise)
    brg_raw = 0.0
    brg_ev: list[str] = []
    if max_kurt >= 1.5 or max_cf >= 4.5:
        kurt_norm = np.clip((max_kurt - 1.5) / max(float(t_cfg["kurtosis_crit"]) - 1.5, 1.0), 0.0, 1.4)
        cf_norm = np.clip((max_cf - 4.0) / max(float(t_cfg["crest_factor_crit"]) - 4.0, 1.0), 0.0, 1.4)
        hf_norm = np.clip((hf_r - 0.22) / 0.40, 0.0, 1.3)
        brg_raw = 0.40 * kurt_norm + 0.35 * cf_norm + 0.30 * hf_norm
        if max_kurt >= float(t_cfg["kurtosis_warn"]):
            brg_ev.append(f"High excess kurtosis ({max_kurt:.2f}) confirms periodic impulsive shocks.")
        if max_cf >= float(t_cfg["crest_factor_warn"]):
            brg_ev.append(f"Elevated crest factor ({max_cf:.2f}) from sharp transient impacts.")
        if hf_r >= float(t_cfg["high_freq_ratio_warn"]):
            brg_ev.append(f"High-frequency structural carrier band holds {hf_r:.1%} of vibration power.")

    # 4) Sensor Bias / Noise (gate spectral flatness by non-trivial amplitude or bias error)
    sns_raw = 0.0
    sns_ev: list[str] = []
    noise_or_bias_active = (
        max_a_rms >= 0.50 * float(t_cfg["accel_rms_warn_mps2"])
        or max_g_rms >= 0.50 * float(t_cfg["gyro_rms_warn_dps"])
        or processed.gyro_max_abs_bias_dps >= float(t_cfg["gyro_bias_warn_dps"])
        or processed.accel_gravity_error_mps2 >= float(t_cfg["accel_gravity_err_warn_mps2"])
    )
    if noise_or_bias_active:
        gb_norm = np.clip(processed.gyro_max_abs_bias_dps / max(float(t_cfg["gyro_bias_crit_dps"]), 1e-6), 0.0, 1.4)
        ag_norm = np.clip(processed.accel_gravity_error_mps2 / max(float(t_cfg["accel_gravity_err_crit_mps2"]), 1e-6), 0.0, 1.4)
        fl_norm = np.clip((max_flat - 0.38) / max(float(t_cfg["spectral_flatness_crit"]) - 0.38, 0.1), 0.0, 1.4)
        sns_raw = 0.38 * gb_norm + 0.32 * ag_norm + 0.35 * fl_norm
        if processed.gyro_max_abs_bias_dps >= float(t_cfg["gyro_bias_warn_dps"]):
            sns_ev.append(f"Uncalibrated static gyro DC bias up to {processed.gyro_max_abs_bias_dps:.1f} deg/s.")
        if processed.accel_gravity_error_mps2 >= float(t_cfg["accel_gravity_err_warn_mps2"]):
            sns_ev.append(f"Static accelerometer gravity vector error of {processed.accel_gravity_error_mps2:.2f} m/s^2.")
        if max_flat >= float(t_cfg["spectral_flatness_warn"]):
            sns_ev.append(f"Broadband white-noise spectral flatness ({max_flat:.2f}) across active bands.")

    raw_candidates = [
        (
            "Propeller Imbalance",
            float(imb_raw),
            "Mass or aerodynamic blade imbalance generating dominant 1X rotor-frequency vibration.",
            imb_ev,
        ),
        (
            "Loose IMU Mounting",
            float(mnt_raw),
            "Compliant foam, loose standoffs, or harness tugging causing low-frequency rocking resonance.",
            mnt_ev,
        ),
        (
            "Motor Bearing Fault",
            float(brg_raw),
            "Worn or pitted motor bearings generating periodic impulsive impacts at high carrier frequencies.",
            brg_ev,
        ),
        (
            "Sensor Bias / Excessive Noise",
            float(sns_raw),
            "Uncalibrated MEMS zero-rate/accel offset, thermal drift, or degraded sensor noise floor.",
            sns_ev,
        ),
    ]

    # Filter out candidates with negligible evidence unless everything is small.
    active = [c for c in raw_candidates if c[1] >= 0.28 and len(c[3]) >= 1]
    if not active and rule_flags:
        best = max(raw_candidates, key=lambda c: c[1])
        if best[1] > 0.12:
            active = [best]

    if not active:
        if mechanical.rotor_resolvable is False or mechanical.bpf_resolvable is False or validation.data_quality == "poor":
            return [
                CauseCandidate(
                    cause="Insufficient Sampling Rate / Telemetry Quality",
                    likelihood_pct=100.0,
                    summary="No high-amplitude fault was detected inside the resolvable bandwidth, but sampling/quality limits prevent clearing higher-frequency rotor or bearing bands.",
                    evidence=list(validation.warnings[:2]) + list(mechanical.warnings[:2]),
                )
            ]
        if ai.ai_score >= 0.30:
            return [
                CauseCandidate(
                    cause="Unclassified Anomaly (Weak / Ambiguous Signature)",
                    likelihood_pct=50.0,
                    summary="Isolation Forest detected multivariate deviation from healthy baseline without a single strong fault pattern.",
                    evidence=[
                        f"{f.label}: observed {f.observed_mean:.2f} vs healthy {f.healthy_mean:.2f} (z={f.z_score:+.1f})"
                        for f in ai.top_flagged_features[:3]
                    ],
                )
            ]
        return [
            CauseCandidate(
                cause="Nominal Flight / Healthy IMU",
                likelihood_pct=92.0,
                summary="Vibration amplitudes, spectral distribution, sensor bias, and AI window scores match healthy baselines.",
                evidence=[
                    f"Max conditioned accel RMS {max_a_rms:.2f} m/s^2 and gyro RMS {max_g_rms:.2f} deg/s remain within healthy limits.",
                    f"AI anomalous window fraction is {ai.anomalous_window_fraction:.1%}.",
                ],
            )
        ]

    total = sum(c[1] for c in active)
    causes = [
        CauseCandidate(
            cause=name,
            likelihood_pct=float(np.round(100.0 * score / max(total, 1e-6), 1)),
            summary=summary,
            evidence=ev if ev else ["Supported by multi-axis feature elevations."],
        )
        for name, score, summary, ev in sorted(active, key=lambda x: x[1], reverse=True)
    ]
    return causes


def _build_recommended_checks(
    verdict: VerdictType,
    causes: list[CauseCandidate],
    validation: ValidationResult,
    mechanical: MechanicalAnalysis,
) -> list[str]:
    checks: list[str] = []

    if validation.data_quality != "good" or mechanical.rotor_resolvable is False or mechanical.bpf_resolvable is False:
        checks.append(
            "Data & Telemetry Quality: Increase IMU logging rate (recommended >= 800-1000 Hz), verify units (deg/s, m/s^2), and eliminate telemetry drops before flight sign-off."
        )

    cause_names = {c.cause for c in causes}
    if "Propeller Imbalance" in cause_names:
        checks.extend(
            [
                "Inspect all propeller blades for nicks, chips, cracks, or asymmetric dirt/moisture buildup.",
                "Verify prop hub seating, prop nut torque, and dynamically balance propellers on a balancer.",
                "Run individual motor spin tests (without props, then with props) to isolate which rotor arm generates the 1X peak.",
            ]
        )
    if "Loose IMU Mounting" in cause_names:
        checks.extend(
            [
                "Inspect flight-controller / IMU isolation dampers, double-sided foam tape, and M2/M3 standoff screws for play or delamination.",
                "Check stiff power/receiver/GPS wiring harnesses touching the FC that can transmit frame chatter.",
                "Confirm arm bolts and top/bottom frame plates have zero structural play.",
            ]
        )
    if "Motor Bearing Fault" in cause_names:
        checks.extend(
            [
                "Spin each motor bell by hand with power disconnected to feel for roughness, notchiness, or axial shaft play.",
                "Check motor bells for bent shafts, magnet rub, or FOD (sand/metal filings) inside the stator gap.",
                "Replace suspect bearings or swap affected motor(s) before the next flight.",
            ]
        )
    if "Sensor Bias / Excessive Noise" in cause_names:
        checks.extend(
            [
                "Perform a flat-surface 6-point accelerometer calibration and stationary gyro bias calibration at operating temperature.",
                "Inspect IMU power rails (3.3V/5V LDO) for switching noise and verify ground/shielding integrity.",
                "Replace the flight-controller/IMU module if broadband noise floor or thermal bias drift persists after recalibration.",
            ]
        )

    if verdict == "Requires inspection" and not any(
        k in cause_names
        for k in (
            "Propeller Imbalance",
            "Loose IMU Mounting",
            "Motor Bearing Fault",
            "Sensor Bias / Excessive Noise",
        )
    ):
        checks.append(
            "Repeat a clean 5-10 s stationary/hover log at >= 800 Hz with verified RPM and perform a physical pre-flight airframe & prop fastener check."
        )

    if verdict == "Normal" and not checks:
        checks.append(
            "No immediate corrective maintenance indicated; continue routine pre-flight visual fastener/prop checks and periodic vibration trend logging."
        )

    # Deduplicate preserving order
    seen: set[str] = set()
    unique: list[str] = []
    for item in checks:
        if item not in seen:
            seen.add(item)
            unique.append(item)
    return unique


def detect_hand_tilt_csv(
    processed: ProcessedIMU,
    config: dict[str, Any],
) -> tuple[bool, str]:
    """
    Detect manual hand-tilting telemetry so no vibration fault diagnosis is made
    when motors are not spinning.
    """
    ht = config.get("hand_tilt", {})
    lf_cut = float(ht.get("low_freq_cutoff_hz", 4.0))
    motor_min = float(ht.get("motor_band_min_hz", 15.0))
    min_tilt_deg = float(ht.get("min_attitude_tilt_deg", 10.0))
    max_motor_a = float(ht.get("max_motor_band_accel_rms_mps2", 0.55))
    max_motor_g = float(ht.get("max_motor_band_gyro_rms_dps", 3.0))
    min_lf_ratio = float(ht.get("min_low_freq_variance_ratio", 0.65))

    raw = processed.raw_signals
    ax, ay, az = raw["ax"], raw["ay"], raw["az"]
    a_norm = np.sqrt(ax * ax + ay * ay + az * az) + 1e-9
    # Orientation-sign-invariant tilt magnitude shifts (handles both +9.81 and -9.81 Z conventions)
    pitch_proxy = np.degrees(np.arcsin(np.clip(ax / a_norm, -1.0, 1.0)))
    roll_proxy = np.degrees(np.arcsin(np.clip(ay / a_norm, -1.0, 1.0)))
    tilt_span_deg = float(max(np.ptp(pitch_proxy), np.ptp(roll_proxy)))

    # Motor-band (>= 15 Hz) conditioned RMS via Welch PSD integration
    nyq = processed.nyquist_hz
    trap_fn = getattr(np, "trapezoid", None) or np.trapz
    motor_a_pow = 0.0
    motor_g_pow = 0.0
    raw_dyn_var = 0.0
    lf_var = 0.0

    from scipy import signal as sp_signal

    for col in ACCEL_COLUMNS:
        ax_obj = processed.axes[col]
        m_mask = (ax_obj.psd_freqs_hz >= motor_min) & (ax_obj.psd_freqs_hz <= 0.96 * nyq)
        if np.sum(m_mask) >= 2:
            motor_a_pow += float(trap_fn(ax_obj.psd_values[m_mask], ax_obj.psd_freqs_hz[m_mask]))
        centered = raw[col] - float(np.mean(raw[col]))
        raw_dyn_var += float(np.var(centered))
        sos_lf = sp_signal.butter(2, min(lf_cut, 0.4 * nyq), btype="lowpass", fs=processed.fs_hz, output="sos")
        if len(centered) > 24:
            lf_sig = sp_signal.sosfiltfilt(sos_lf, centered)
            lf_var += float(np.var(lf_sig))

    for col in GYRO_COLUMNS:
        g_obj = processed.axes[col]
        m_mask = (g_obj.psd_freqs_hz >= motor_min) & (g_obj.psd_freqs_hz <= 0.96 * nyq)
        if np.sum(m_mask) >= 2:
            motor_g_pow += float(trap_fn(g_obj.psd_values[m_mask], g_obj.psd_freqs_hz[m_mask]))

    motor_a_rms = float(np.sqrt(max(motor_a_pow, 0.0)))
    motor_g_rms = float(np.sqrt(max(motor_g_pow, 0.0)))
    lf_ratio = float(lf_var / max(raw_dyn_var, 1e-12))

    is_hand = (
        tilt_span_deg >= min_tilt_deg
        and motor_a_rms <= max_motor_a
        and motor_g_rms <= max_motor_g
        and lf_ratio >= min_lf_ratio
    )
    if not is_hand:
        return False, ""

    notice = (
        f"Hand-tilt / manual orientation motion detected (attitude swing {tilt_span_deg:.1f} deg, "
        f"{lf_ratio:.0%} energy < {lf_cut:.0f} Hz, motor-band RMS {motor_a_rms:.2f} m/s^2 / {motor_g_rms:.1f} deg/s). "
        "No vibration diagnosis was performed because motors do not appear to be spinning."
    )
    return True, notice


def run_full_diagnostics(
    validation: ValidationResult,
    processed: ProcessedIMU,
    mechanical: MechanicalAnalysis,
    ai: AIAnalysisResult,
    config: dict[str, Any],
) -> DiagnosticReportData:
    """Combine engineering rules, AI score, and data-quality gates into final diagnostic report."""
    is_hand_tilt, hand_tilt_notice = detect_hand_tilt_csv(processed, config)
    if is_hand_tilt:
        causes = [
            CauseCandidate(
                cause="Hand-Tilt Data (Vibration Diagnosis Withheld)",
                likelihood_pct=100.0,
                summary="Telemetry reflects slow manual hand-tilting rather than spinning-motor vibration.",
                evidence=[hand_tilt_notice],
            )
        ]
        checks = [
            "For vibration fault diagnosis (prop imbalance, loose mount, bearing fault), record a hover or armed-spin log with motors running.",
            "To verify tilt directions, scaling, and angle tracking on hand-tilted hardware, use Live Test -> Guided Tilt / Angle Test.",
        ]
        return DiagnosticReportData(
            verdict="Requires inspection",
            confidence_pct=float(np.round(validation.data_quality_score * 80.0, 1)),
            confidence_label="Medium",
            combined_score=0.0,
            rules_score=0.0,
            ai_score=0.0,
            verdict_rationale=hand_tilt_notice,
            validation=validation,
            processed=processed,
            mechanical=mechanical,
            ai=ai,
            rule_flags=[],
            likely_causes=causes,
            recommended_checks=checks,
            is_hand_tilt=True,
            hand_tilt_notice=hand_tilt_notice,
        )
    v_cfg = config["verdict"]
    rule_flags, rules_score = evaluate_engineering_rules(processed, mechanical, config)

    ai_w = float(v_cfg["ai_weight"])
    rules_w = float(v_cfg["rules_weight"])
    combined_score = float(np.clip(ai_w * ai.ai_score + rules_w * rules_score, 0.0, 1.0))

    borderline_s = float(v_cfg["borderline_score"])
    abnormal_s = float(v_cfg["abnormal_score"])
    min_conf = float(v_cfg["min_confidence_for_normal_or_abnormal"])

    n_crit = sum(1 for f in rule_flags if f.severity == "critical")
    n_warn = sum(1 for f in rule_flags if f.severity == "warning")

    poor_data = validation.data_quality == "poor"
    unresolvable_rotor = mechanical.rotor_resolvable is False
    unresolvable_bpf = mechanical.bpf_resolvable is False

    # Confidence estimation
    if combined_score >= abnormal_s:
        margin_strength = np.clip((combined_score - abnormal_s) / max(1.0 - abnormal_s, 0.1), 0.0, 1.0)
    elif combined_score <= borderline_s:
        margin_strength = np.clip((borderline_s - combined_score) / max(borderline_s, 0.1), 0.0, 1.0)
    else:
        margin_strength = 0.15

    agreement = 1.0 - abs(ai.ai_score - rules_score)
    raw_conf = 0.48 + 0.32 * margin_strength + 0.20 * agreement
    raw_conf *= 0.40 + 0.60 * validation.data_quality_score
    if unresolvable_rotor:
        raw_conf *= 0.65
    elif unresolvable_bpf:
        raw_conf *= 0.85
    if not mechanical.frequency_resolution_ok:
        raw_conf *= 0.90
    confidence = float(np.clip(raw_conf, 0.10, 0.99))

    # Verdict decision tree with explicit weak-evidence & poor-data safeguards
    if poor_data or unresolvable_rotor:
        verdict: VerdictType = "Requires inspection"
        reasons = []
        if poor_data:
            reasons.append(f"data quality is poor ({validation.data_quality_score:.0%})")
        if unresolvable_rotor:
            reasons.append("sample rate cannot resolve rotor frequency")
        rationale = (
            "Verdict set to Requires inspection because "
            + " and ".join(reasons)
            + "; telemetry cannot reliably clear or confirm mechanical health."
        )
    elif combined_score >= abnormal_s and (n_crit >= 1 or (n_warn >= 1 and ai.ai_score >= 0.25)):
        verdict = "Abnormal"
        rationale = (
            f"Combined anomaly score ({combined_score:.2f} >= {abnormal_s:.2f}) with "
            f"{n_crit} critical and {n_warn} warning rule flags plus {ai.anomalous_window_fraction:.0%} "
            "anomalous AI windows indicates an active IMU or mechanical fault."
        )
    elif (
        combined_score < borderline_s
        and n_crit == 0
        and n_warn == 0
        and not unresolvable_bpf
        and confidence >= min_conf
        and validation.data_quality == "good"
    ):
        verdict = "Normal"
        rationale = (
            f"Combined score ({combined_score:.2f} < {borderline_s:.2f}) with zero rule flags, "
            f"low AI window anomaly fraction ({ai.anomalous_window_fraction:.1%}), and good data quality."
        )
    else:
        verdict = "Requires inspection"
        reasons = []
        if borderline_s <= combined_score < abnormal_s:
            reasons.append(f"combined score ({combined_score:.2f}) is in the borderline band")
        if (ai.ai_score >= 0.35 and len(rule_flags) == 0) or (rules_score >= 0.40 and ai.ai_score < 0.20):
            reasons.append("AI Isolation Forest and engineering rules show weak/partial disagreement")
        if unresolvable_bpf:
            reasons.append("sampling rate cannot resolve blade-pass frequency")
        if validation.data_quality != "good":
            reasons.append(f"data quality is {validation.data_quality}")
        if confidence < min_conf:
            reasons.append(f"diagnostic confidence ({confidence:.0%}) is below threshold")
        if not reasons:
            reasons.append("evidence is subtle or borderline")
        rationale = "Verdict set to Requires inspection because " + "; ".join(reasons) + "."

    if confidence >= 0.78:
        conf_label: Literal["High", "Medium", "Low"] = "High"
    elif confidence >= 0.55:
        conf_label = "Medium"
    else:
        conf_label = "Low"

    causes = _infer_likely_causes(validation, processed, mechanical, rule_flags, ai, config)
    checks = _build_recommended_checks(verdict, causes, validation, mechanical)

    return DiagnosticReportData(
        verdict=verdict,
        confidence_pct=float(np.round(confidence * 100.0, 1)),
        confidence_label=conf_label,
        combined_score=combined_score,
        rules_score=rules_score,
        ai_score=ai.ai_score,
        verdict_rationale=rationale,
        validation=validation,
        processed=processed,
        mechanical=mechanical,
        ai=ai,
        rule_flags=rule_flags,
        likely_causes=causes,
        recommended_checks=checks,
    )

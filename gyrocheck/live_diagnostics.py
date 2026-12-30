"""Live IMU diagnostic evaluators: calibration, guided tilt, angle hold test, and separate gyro/accel verdicts."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Literal

import numpy as np

from gyrocheck.models import (
    BadgeColor,
    CanonicalIMUSample,
    FailureReason,
    SensorCheckOutcome,
)

GRAVITY = 9.80665
TiltDirection = Literal["hover", "front", "back", "left", "right", "cw", "ccw"]
AxisChoice = Literal["roll", "pitch", "yaw"]


def wrap_angle_180(deg: float) -> float:
    return ((deg + 180.0) % 360.0) - 180.0


def accel_to_tilt_deg(ax: float, ay: float, az: float) -> tuple[float, float]:
    """Compute FRD roll and pitch (deg) from specific force vector (level: az ~ -9.81)."""
    roll = math.degrees(math.atan2(-ay, -az if abs(az) > 1e-6 or abs(ay) > 1e-6 else 1.0))
    pitch = math.degrees(math.atan2(ax, math.sqrt(ay * ay + az * az) + 1e-9))
    return roll, pitch


@dataclass
class CalibrationState:
    """Captured zero-rate gyro bias and level accelerometer offsets."""

    calibrated: bool = False
    gyro_bias_dps: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=float))
    accel_roll_offset_deg: float = 0.0
    accel_pitch_offset_deg: float = 0.0
    gravity_norm_mps2: float = GRAVITY
    gyro_outcome: SensorCheckOutcome | None = None
    accel_outcome: SensorCheckOutcome | None = None


def evaluate_calibration(
    samples: list[CanonicalIMUSample],
    config: dict[str, Any],
) -> CalibrationState:
    """Evaluate still-and-level calibration window separately for gyro and accelerometer."""
    lt = config["live_test"]
    eps = float(lt["frozen_std_epsilon"])

    if len(samples) < 15:
        g_out = SensorCheckOutcome("gyro", "grey", "unclear", "Too few samples collected during calibration; hold steady and retry.")
        a_out = SensorCheckOutcome("accelerometer", "grey", "unclear", "Too few samples collected during calibration; hold steady and retry.")
        return CalibrationState(calibrated=False, gyro_outcome=g_out, accel_outcome=a_out)

    t = np.array([s.time_s for s in samples], dtype=float)
    g = np.array([[s.gx, s.gy, s.gz] for s in samples], dtype=float)
    a = np.array([[s.ax, s.ay, s.az] for s in samples], dtype=float)

    g_std = np.std(g, axis=0)
    a_std = np.std(a, axis=0)
    g_mean = np.mean(g, axis=0)
    a_mean = np.mean(a, axis=0)

    # Gyro evaluation
    max_g_std = float(np.max(g_std))
    dt_span = float(t[-1] - t[0])
    if dt_span > 1e-3 and float(np.std(t)) > 1e-6:
        slopes = [abs(float(np.polyfit(t - t[0], g[:, i], 1)[0])) for i in range(3)]
        max_g_slope = max(slopes)
    else:
        max_g_slope = 0.0

    if max_g_std < eps or dt_span <= 1e-6:
        g_out = SensorCheckOutcome(
            "gyro", "red", "frozen", "Gyroscope values are frozen (zero variance).", max_g_std, eps, "deg/s"
        )
    elif max_g_std > float(lt["still_gyro_noise_max_dps"]):
        g_out = SensorCheckOutcome(
            "gyro",
            "red",
            "noise",
            f"Gyro noise/motion too high during still calibration (std={max_g_std:.2f} deg/s).",
            max_g_std,
            float(lt["still_gyro_noise_max_dps"]),
            "deg/s",
        )
    elif max_g_slope > float(lt["still_gyro_drift_max_dps_per_s"]):
        g_out = SensorCheckOutcome(
            "gyro",
            "red",
            "drift",
            f"Excessive gyro bias drift ({max_g_slope:.2f} deg/s^2) while stationary.",
            max_g_slope,
            float(lt["still_gyro_drift_max_dps_per_s"]),
            "deg/s^2",
        )
    else:
        g_out = SensorCheckOutcome(
            "gyro",
            "green",
            "none",
            f"Still gyro calibration passed (bias={g_mean[0]:+.2f}, {g_mean[1]:+.2f}, {g_mean[2]:+.2f} deg/s).",
            max_g_std,
            float(lt["still_gyro_noise_max_dps"]),
            "deg/s",
        )

    # Accelerometer evaluation
    max_a_std = float(np.max(a_std))
    grav_norm = float(np.linalg.norm(a_mean))
    grav_err = abs(grav_norm - GRAVITY)
    r_acc, p_acc = accel_to_tilt_deg(float(a_mean[0]), float(a_mean[1]), float(a_mean[2]))
    max_tilt = max(abs(r_acc), abs(p_acc))

    if max_a_std < eps:
        a_out = SensorCheckOutcome(
            "accelerometer", "red", "frozen", "Accelerometer values are frozen (zero variance).", max_a_std, eps, "m/s^2"
        )
    elif max_a_std > float(lt["still_accel_noise_max_mps2"]):
        a_out = SensorCheckOutcome(
            "accelerometer",
            "red",
            "noise",
            f"Accelerometer noise/vibration too high while still (std={max_a_std:.2f} m/s^2).",
            max_a_std,
            float(lt["still_accel_noise_max_mps2"]),
            "m/s^2",
        )
    elif grav_err > float(lt["still_gravity_error_max_mps2"]):
        a_out = SensorCheckOutcome(
            "accelerometer",
            "red",
            "drift",
            f"Gravity norm error too high ({grav_norm:.2f} vs 9.81 m/s^2).",
            grav_err,
            float(lt["still_gravity_error_max_mps2"]),
            "m/s^2",
        )
    elif max_tilt > float(lt["still_level_tilt_max_deg"]):
        a_out = SensorCheckOutcome(
            "accelerometer",
            "red",
            "wrong_direction",
            f"Drone is not level (roll={r_acc:+.1f} deg, pitch={p_acc:+.1f} deg). Place level and retry.",
            max_tilt,
            float(lt["still_level_tilt_max_deg"]),
            "deg",
        )
    else:
        a_out = SensorCheckOutcome(
            "accelerometer",
            "green",
            "none",
            f"Level accelerometer calibration passed (|g|={grav_norm:.2f} m/s^2, offset r={r_acc:+.1f}, p={p_acc:+.1f} deg).",
            grav_err,
            float(lt["still_gravity_error_max_mps2"]),
            "m/s^2",
        )

    ok = g_out.status == "green" and a_out.status == "green"
    return CalibrationState(
        calibrated=ok,
        gyro_bias_dps=g_mean if g_out.status == "green" else np.zeros(3, dtype=float),
        accel_roll_offset_deg=r_acc if a_out.status == "green" else 0.0,
        accel_pitch_offset_deg=p_acc if a_out.status == "green" else 0.0,
        gravity_norm_mps2=grav_norm,
        gyro_outcome=g_out,
        accel_outcome=a_out,
    )


def evaluate_guided_tilt(
    direction: TiltDirection,
    samples: list[CanonicalIMUSample],
    calibration: CalibrationState,
    config: dict[str, Any],
) -> tuple[SensorCheckOutcome, SensorCheckOutcome]:
    """
    Evaluate a guided check step ('hover', 'forward', 'front', 'back', 'left', 'right', 'cw', 'ccw')
    with separate diagnostics for gyro and accelerometer.
    No movement is PASS only for 'hover'.
    """
    lt = config["live_test"]
    eps = float(lt["frozen_std_epsilon"])
    min_angle = float(lt["tilt_min_angle_deg"])
    min_rate = float(lt["tilt_min_rate_dps"])
    max_cross = float(lt["tilt_cross_axis_max_ratio"])

    if len(samples) < 12:
        msg = "Not enough samples captured for evaluation; retry step."
        return (
            SensorCheckOutcome("gyro", "grey", "unclear", msg),
            SensorCheckOutcome("accelerometer", "grey", "unclear", msg),
        )

    t = np.array([s.time_s for s in samples], dtype=float)
    dt = np.diff(t, prepend=t[0])
    dt[0] = float(np.median(dt[1:])) if len(dt) > 1 else 0.02
    dt = np.clip(dt, 0.001, 0.2)

    g_raw = np.array([[s.gx, s.gy, s.gz] for s in samples], dtype=float)
    g = g_raw - calibration.gyro_bias_dps
    a = np.array([[s.ax, s.ay, s.az] for s in samples], dtype=float)

    g_std = np.std(g_raw, axis=0)
    a_std = np.std(a, axis=0)

    # Special case: Hover (stay still) — PASS only if drift & noise stay within editable limits
    if direction == "hover":
        max_g_noise = float(lt.get("hover_max_gyro_noise_dps", lt["still_gyro_noise_max_dps"]))
        max_g_drift = float(lt.get("hover_max_gyro_drift_dps", 2.0))
        max_a_tilt = float(lt.get("hover_max_accel_tilt_deg", lt["still_level_tilt_max_deg"]))
        g_noise = float(np.max(g_std))
        g_drift = float(np.max(np.abs(np.mean(g, axis=0))))

        if g_noise < eps:
            g_out = SensorCheckOutcome("gyro", "red", "frozen", "Gyro output frozen during Hover check.", g_noise, eps, "deg/s")
        elif g_noise > max_g_noise:
            g_out = SensorCheckOutcome("gyro", "red", "noise", f"Gyro noise too high for Hover (std={g_noise:.2f} > {max_g_noise:.1f} deg/s).", g_noise, max_g_noise, "deg/s")
        elif g_drift > max_g_drift:
            g_out = SensorCheckOutcome("gyro", "red", "drift", f"Gyro drift too high during Hover ({g_drift:.2f} > {max_g_drift:.1f} deg/s).", g_drift, max_g_drift, "deg/s")
        else:
            g_out = SensorCheckOutcome("gyro", "green", "none", f"Hover gyro passed (drift={g_drift:.2f} deg/s, noise={g_noise:.2f} deg/s).", g_drift, max_g_drift, "deg/s")

        a_noise = float(np.max(a_std))
        tilts = np.array([accel_to_tilt_deg(float(row[0]), float(row[1]), float(row[2])) for row in a])
        tilts[:, 0] -= calibration.accel_roll_offset_deg
        tilts[:, 1] -= calibration.accel_pitch_offset_deg
        max_tilt = float(np.max(np.abs(tilts)))
        if a_noise < eps:
            a_out = SensorCheckOutcome("accelerometer", "red", "frozen", "Accelerometer output frozen during Hover check.", a_noise, eps, "m/s^2")
        elif max_tilt > max_a_tilt:
            a_out = SensorCheckOutcome("accelerometer", "red", "drift", f"Drone did not stay level during Hover (max tilt={max_tilt:.1f} deg > {max_a_tilt:.1f} deg).", max_tilt, max_a_tilt, "deg")
        elif a_noise > float(lt["still_accel_noise_max_mps2"]):
            a_out = SensorCheckOutcome("accelerometer", "red", "noise", f"Accelerometer noise too high during Hover (std={a_noise:.2f} m/s^2).", a_noise, float(lt["still_accel_noise_max_mps2"]), "m/s^2")
        else:
            a_out = SensorCheckOutcome("accelerometer", "green", "none", f"Hover accel passed (max tilt={max_tilt:.1f} deg, noise={a_noise:.2f} m/s^2).", max_tilt, max_a_tilt, "deg")
        return g_out, a_out

    # Integrate calibrated gyro around each axis relative to start of guided step
    g_integ = np.cumsum(g * dt[:, None], axis=0)

    # Map direction -> (axis_idx: 0=roll/X, 1=pitch/Y, 2=yaw/Z, expected_sign)
    spec = {
        "front": (1, -1, "Pitch Forward (Nose Down)"),
        "back": (1, +1, "Pitch Back (Nose Up)"),
        "left": (0, -1, "Roll Left"),
        "right": (0, +1, "Roll Right"),
        "cw": (2, +1, "Yaw Clockwise"),
        "ccw": (2, -1, "Yaw Anticlockwise"),
    }[direction]
    axis_idx, exp_sign, label = spec

    # --- GYRO EVALUATION ---
    if float(np.max(g_std)) < eps:
        g_out = SensorCheckOutcome("gyro", "red", "frozen", "Gyro output frozen during tilt.", 0.0, min_rate, "deg/s")
    else:
        signed_disp = float(g_integ[-1, axis_idx])
        peak_disp = float(g_integ[int(np.argmax(np.abs(g_integ[:, axis_idx]))), axis_idx])
        eff_disp = peak_disp if abs(peak_disp) >= abs(signed_disp) else signed_disp

        peak_rate_idx = int(np.argmax(np.abs(g[:, axis_idx])))
        eff_rate = float(g[peak_rate_idx, axis_idx])

        other_disp = max(abs(float(g_integ[-1, i])) for i in range(3) if i != axis_idx)
        noise_level = float(np.median(np.abs(np.diff(g[:, axis_idx]))))

        if noise_level > float(lt["still_gyro_noise_max_dps"]) * 3.0 and abs(eff_disp) < min_angle:
            g_out = SensorCheckOutcome("gyro", "red", "noise", f"Excessive gyro noise masked {label}.", noise_level, min_rate, "deg/s")
        elif abs(eff_disp) < 3.5 and abs(eff_rate) < 4.5:
            g_out = SensorCheckOutcome("gyro", "red", "no_response", f"No gyro response detected for {label}.", eff_disp, exp_sign * min_angle, "deg")
        elif eff_disp * exp_sign < -0.5 * min_angle:
            g_out = SensorCheckOutcome("gyro", "red", "wrong_direction", f"Gyro moved opposite to {label} ({eff_disp:+.1f} deg).", eff_disp, exp_sign * min_angle, "deg")
        elif abs(eff_disp) >= min_angle * 0.8 and (eff_disp * exp_sign) > 0:
            if other_disp > abs(eff_disp) * (1.0 + max_cross) and other_disp > min_angle:
                g_out = SensorCheckOutcome("gyro", "grey", "unclear", f"Strong cross-axis motion ({other_disp:.1f} deg) obscured {label}; retry cleanly.", eff_disp, exp_sign * min_angle, "deg")
            else:
                g_out = SensorCheckOutcome("gyro", "green", "none", f"Gyro responded cleanly for {label} (peak {eff_disp:+.1f} deg, {eff_rate:+.1f} deg/s).", eff_disp, exp_sign * min_angle, "deg")
        else:
            g_out = SensorCheckOutcome("gyro", "grey", "unclear", f"Tilt too small/unclear ({eff_disp:+.1f} deg; need >= {min_angle:.0f} deg). Retry.", eff_disp, exp_sign * min_angle, "deg")

    # --- ACCELEROMETER EVALUATION ---
    if float(np.max(a_std)) < eps:
        a_out = SensorCheckOutcome("accelerometer", "red", "frozen", "Accelerometer output frozen during tilt.", 0.0, 0.1, "m/s^2")
    elif direction in ("cw", "ccw"):
        # Gravity vector doesn't tilt during flat horizontal yaw; verify gravity norm & non-noisy level hold
        a_norms = np.linalg.norm(a, axis=1)
        grav_err = float(np.max(np.abs(a_norms - GRAVITY)))
        a_diff_med = float(np.median(np.linalg.norm(np.diff(a, axis=0), axis=1)))
        if a_diff_med > float(lt["still_accel_noise_max_mps2"]) * 3.0:
            a_out = SensorCheckOutcome("accelerometer", "red", "noise", f"High accelerometer noise during yaw spin ({a_diff_med:.2f} m/s^2).", a_diff_med, 1.0, "m/s^2")
        elif grav_err > float(lt["still_gravity_error_max_mps2"]) * 1.8:
            a_out = SensorCheckOutcome("accelerometer", "grey", "unclear", f"Gravity magnitude varied ({grav_err:.2f} m/s^2); keep flat during yaw.", grav_err, 1.0, "m/s^2")
        else:
            a_out = SensorCheckOutcome("accelerometer", "green", "none", "Accelerometer stayed level & responsive during yaw rotation.", grav_err, 1.0, "m/s^2")
    else:
        tilts = np.array([accel_to_tilt_deg(float(row[0]), float(row[1]), float(row[2])) for row in a])
        tilts[:, 0] -= calibration.accel_roll_offset_deg
        tilts[:, 1] -= calibration.accel_pitch_offset_deg
        # axis_idx 0 -> roll column 0; axis_idx 1 -> pitch column 1
        rel_tilt = tilts[:, axis_idx] - tilts[0, axis_idx]
        pk_idx = int(np.argmax(np.abs(rel_tilt)))
        acc_disp = float(rel_tilt[pk_idx])
        other_acc = float(np.max(np.abs(tilts[:, 1 - axis_idx] - tilts[0, 1 - axis_idx])))

        if abs(acc_disp) < 3.0:
            a_out = SensorCheckOutcome("accelerometer", "red", "no_response", f"No gravity tilt shift detected by accelerometer for {label}.", acc_disp, exp_sign * min_angle, "deg")
        elif acc_disp * exp_sign < -0.5 * min_angle:
            a_out = SensorCheckOutcome("accelerometer", "red", "wrong_direction", f"Accelerometer tilted opposite to {label} ({acc_disp:+.1f} deg).", acc_disp, exp_sign * min_angle, "deg")
        elif abs(acc_disp) >= min_angle * 0.8 and (acc_disp * exp_sign) > 0:
            if other_acc > abs(acc_disp) * (1.0 + max_cross) and other_acc > min_angle:
                a_out = SensorCheckOutcome("accelerometer", "grey", "unclear", f"Off-axis accelerometer tilt ({other_acc:.1f} deg); retry {label}.", acc_disp, exp_sign * min_angle, "deg")
            else:
                a_out = SensorCheckOutcome("accelerometer", "green", "none", f"Accelerometer gravity vector confirmed {label} ({acc_disp:+.1f} deg).", acc_disp, exp_sign * min_angle, "deg")
        else:
            a_out = SensorCheckOutcome("accelerometer", "grey", "unclear", f"Accelerometer tilt too small ({acc_disp:+.1f} deg); tilt further and retry.", acc_disp, exp_sign * min_angle, "deg")

    return g_out, a_out


class AngleHoldTracker:
    """Tracks continuous hold duration within target_deg +/- tolerance_deg for gyro & accel."""

    def __init__(
        self,
        axis: AxisChoice,
        target_deg: float,
        tolerance_deg: float,
        hold_seconds: float,
        calibration: CalibrationState,
        start_sample: CanonicalIMUSample,
        config: dict[str, Any],
    ) -> None:
        self.axis = axis
        self.target_deg = float(target_deg)
        self.tolerance_deg = float(tolerance_deg)
        self.hold_seconds = float(hold_seconds)
        self.calibration = calibration
        self.config = config

        self.start_time_s = start_sample.time_s
        self.last_time_s = start_sample.time_s
        self.start_yaw_deg = start_sample.yaw_deg
        r0, p0 = accel_to_tilt_deg(start_sample.ax, start_sample.ay, start_sample.az)
        self.start_roll_deg = start_sample.roll_deg if start_sample.has_attitude else r0
        self.start_pitch_deg = start_sample.pitch_deg if start_sample.has_attitude else p0

        # Separate sensor estimates: pure integrated calibrated gyro rate vs gravity-vector accel
        self.gyro_rel_deg = 0.0
        self.last_accel_deg: float | None = 0.0 if self.axis in ("roll", "pitch") else None
        self.elapsed_s = 0.0
        self.gyro_hold_elapsed_s = 0.0
        self.accel_hold_elapsed_s = 0.0
        self.gyro_passed = False
        self.accel_passed = False
        self.completed = False
        self.samples: list[CanonicalIMUSample] = [start_sample]

    def update(self, sample: CanonicalIMUSample) -> dict[str, Any]:
        if self.completed:
            return self._snapshot()

        self.samples.append(sample)
        dt = max(0.001, min(0.2, sample.time_s - self.last_time_s))
        self.last_time_s = sample.time_s
        self.elapsed_s = max(0.0, sample.time_s - self.start_time_s)

        g_cal = np.array([sample.gx, sample.gy, sample.gz]) - self.calibration.gyro_bias_dps
        if self.axis == "roll":
            # Pure integrated gyro rate from test start (accumulates drift when Gyro Drift is injected)
            self.gyro_rel_deg = wrap_angle_180(self.gyro_rel_deg + float(g_cal[0]) * dt)
            r_acc, _ = accel_to_tilt_deg(sample.ax, sample.ay, sample.az)
            self.last_accel_deg = wrap_angle_180(r_acc - self.calibration.accel_roll_offset_deg)
        elif self.axis == "pitch":
            self.gyro_rel_deg = max(-90.0, min(90.0, self.gyro_rel_deg + float(g_cal[1]) * dt))
            _, p_acc = accel_to_tilt_deg(sample.ax, sample.ay, sample.az)
            self.last_accel_deg = max(-90.0, min(90.0, p_acc - self.calibration.accel_pitch_offset_deg))
        else:
            # Yaw is strictly relative to test start from gyro; 3-axis accel cannot observe absolute Yaw
            self.gyro_rel_deg = wrap_angle_180(self.gyro_rel_deg + float(g_cal[2]) * dt)
            self.last_accel_deg = None

        if self.axis in ("roll", "yaw"):
            g_err = abs(wrap_angle_180(self.gyro_rel_deg - self.target_deg))
        else:
            g_err = abs(self.gyro_rel_deg - self.target_deg)
        if g_err <= self.tolerance_deg:
            self.gyro_hold_elapsed_s += dt
            if self.gyro_hold_elapsed_s >= self.hold_seconds:
                self.gyro_passed = True
        else:
            self.gyro_hold_elapsed_s = 0.0

        if self.axis in ("roll", "pitch") and self.last_accel_deg is not None:
            a_err = (
                abs(wrap_angle_180(self.last_accel_deg - self.target_deg))
                if self.axis == "roll"
                else abs(self.last_accel_deg - self.target_deg)
            )
            if a_err <= self.tolerance_deg:
                self.accel_hold_elapsed_s += dt
                if self.accel_hold_elapsed_s >= self.hold_seconds:
                    self.accel_passed = True
            else:
                self.accel_hold_elapsed_s = 0.0
        else:
            # For yaw, accel tracks level gravity stability only (never copies yaw angle)
            a_mag = math.sqrt(sample.ax * sample.ax + sample.ay * sample.ay + sample.az * sample.az)
            if abs(a_mag - GRAVITY) <= float(self.config["live_test"]["still_gravity_error_max_mps2"]) * 1.5:
                self.accel_hold_elapsed_s += dt
            else:
                self.accel_hold_elapsed_s = 0.0
            if self.gyro_passed and self.accel_hold_elapsed_s >= self.hold_seconds * 0.8:
                self.accel_passed = True

        # Lock verdict automatically once hold completes:
        # - PASS immediately when held continuously within tolerance for hold_seconds
        # - FAIL immediately at hold_seconds if currently outside tolerance (e.g. Gyro Drift)
        # - Hard cap at hold_seconds + 2.0s if never stabilized
        if self.gyro_passed:
            self.completed = True
        elif self.elapsed_s >= self.hold_seconds and g_err > self.tolerance_deg:
            self.completed = True
        elif self.elapsed_s >= self.hold_seconds + 2.0:
            self.completed = True

        return self._snapshot()

    def _snapshot(self) -> dict[str, Any]:
        gyro_outcome, accel_outcome = self.evaluate_outcomes(in_progress=not self.completed)
        return {
            "axis": self.axis,
            "target_deg": self.target_deg,
            "tolerance_deg": self.tolerance_deg,
            "hold_seconds": self.hold_seconds,
            "elapsed_s": round(self.elapsed_s, 2),
            "completed": self.completed,
            "gyro_measured_deg": round(self.gyro_rel_deg, 2),
            "accel_measured_deg": round(self.last_accel_deg, 2) if self.last_accel_deg is not None else None,
            "accel_observable": self.axis != "yaw",
            "gyro_hold_s": round(self.gyro_hold_elapsed_s, 2),
            "accel_hold_s": round(self.accel_hold_elapsed_s, 2),
            "gyro_passed": self.gyro_passed,
            "accel_passed": self.accel_passed,
            "gyro_outcome": gyro_outcome.to_dict(),
            "accel_outcome": accel_outcome.to_dict(),
        }

    def evaluate_outcomes(self, in_progress: bool = False) -> tuple[SensorCheckOutcome, SensorCheckOutcome]:
        eps = float(self.config["live_test"]["frozen_std_epsilon"])
        g_arr = np.array([[s.gx, s.gy, s.gz] for s in self.samples], dtype=float)
        a_arr = np.array([[s.ax, s.ay, s.az] for s in self.samples], dtype=float)
        g_frozen = len(self.samples) >= 8 and float(np.max(np.std(g_arr, axis=0))) < eps
        a_frozen = len(self.samples) >= 8 and float(np.max(np.std(a_arr, axis=0))) < eps

        finished = (not in_progress) or self.completed

        if g_frozen:
            g_out = SensorCheckOutcome("gyro", "red", "frozen", "Gyroscope frozen during angle test.", self.gyro_rel_deg, self.target_deg, "deg")
        elif self.gyro_passed:
            g_out = SensorCheckOutcome("gyro", "green", "none", f"PASS: Held {self.axis} within {self.target_deg:+.1f} +/- {self.tolerance_deg:.1f} deg for {self.hold_seconds:.1f}s.", self.gyro_rel_deg, self.target_deg, "deg")
        elif finished:
            if abs(self.gyro_rel_deg) < 2.0 and abs(self.target_deg) >= 5.0:
                g_out = SensorCheckOutcome("gyro", "red", "no_response", f"FAIL: No response toward {self.target_deg:+.1f} deg.", self.gyro_rel_deg, self.target_deg, "deg")
            elif self.target_deg != 0 and (self.gyro_rel_deg * self.target_deg) < -abs(self.target_deg) * 0.3:
                g_out = SensorCheckOutcome("gyro", "red", "wrong_direction", f"FAIL: Moved opposite ({self.gyro_rel_deg:+.1f} deg vs {self.target_deg:+.1f} deg).", self.gyro_rel_deg, self.target_deg, "deg")
            else:
                g_out = SensorCheckOutcome("gyro", "red", "drift", f"FAIL: Outside +/-{self.tolerance_deg:.1f} deg tolerance after {self.hold_seconds:.1f}s (measured {self.gyro_rel_deg:+.1f} deg).", self.gyro_rel_deg, self.target_deg, "deg")
        else:
            g_out = SensorCheckOutcome("gyro", "grey", "unclear", f"INCOMPLETE: Hold {self.axis} at {self.target_deg:+.1f} +/- {self.tolerance_deg:.1f} deg ({self.elapsed_s:.1f}/{self.hold_seconds:.1f}s).", self.gyro_rel_deg, self.target_deg, "deg")

        if a_frozen:
            a_out = SensorCheckOutcome("accelerometer", "red", "frozen", "Accelerometer frozen during angle test.", 0.0, self.target_deg, "deg")
        elif self.axis == "yaw":
            # 3-axis accelerometer cannot observe absolute Yaw around gravity
            if finished:
                a_out = SensorCheckOutcome("accelerometer", "grey", "none", "N/A (not observable on 3-axis accel)", 0.0, 0.0, "")
            else:
                a_out = SensorCheckOutcome("accelerometer", "grey", "unclear", "N/A (not observable on 3-axis accel)", 0.0, 0.0, "")
        else:
            r_acc, p_acc = accel_to_tilt_deg(float(self.samples[-1].ax), float(self.samples[-1].ay), float(self.samples[-1].az))
            a_meas = self.last_accel_deg if self.last_accel_deg is not None else ((r_acc - self.calibration.accel_roll_offset_deg) if self.axis == "roll" else (p_acc - self.calibration.accel_pitch_offset_deg))
            if self.accel_passed:
                a_out = SensorCheckOutcome("accelerometer", "green", "none", f"PASS: Accel tilt held within {self.target_deg:+.1f} +/- {self.tolerance_deg:.1f} deg for {self.hold_seconds:.1f}s.", a_meas, self.target_deg, "deg")
            elif finished:
                if abs(a_meas) < 2.0 and abs(self.target_deg) >= 5.0:
                    a_out = SensorCheckOutcome("accelerometer", "red", "no_response", f"FAIL: Accelerometer showed no tilt toward {self.target_deg:+.1f} deg.", a_meas, self.target_deg, "deg")
                elif self.target_deg != 0 and (a_meas * self.target_deg) < -abs(self.target_deg) * 0.3:
                    a_out = SensorCheckOutcome("accelerometer", "red", "wrong_direction", f"FAIL: Accelerometer tilt opposite ({a_meas:+.1f} vs {self.target_deg:+.1f} deg).", a_meas, self.target_deg, "deg")
                else:
                    a_out = SensorCheckOutcome("accelerometer", "red", "drift", f"FAIL: Accel tilt outside +/-{self.tolerance_deg:.1f} deg after {self.hold_seconds:.1f}s (measured {a_meas:+.1f} deg).", a_meas, self.target_deg, "deg")
            else:
                a_out = SensorCheckOutcome("accelerometer", "grey", "unclear", f"INCOMPLETE: Accel hold {self.elapsed_s:.1f}/{self.hold_seconds:.1f}s ({a_meas:+.1f} deg).", a_meas, self.target_deg, "deg")

        return g_out, a_out

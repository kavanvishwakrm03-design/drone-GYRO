"""Physics-based virtual IMU simulator adapter for Stage 1 testing and fault injection."""

from __future__ import annotations

import math
import time
from typing import Literal

import numpy as np

from gyrocheck.adapters.base import FirmwareProbeResult, IMUAdapter, detect_firmware_mismatch
from gyrocheck.models import ArmState, CanonicalIMUSample

SimMotionMode = Literal[
    "still",
    "guided_hover",
    "guided_front",
    "guided_back",
    "guided_left",
    "guided_right",
    "guided_cw",
    "guided_ccw",
    "manual_pose",
]

SimFaultMode = Literal[
    "none",
    "wrong_direction",
    "no_response",
    "frozen",
    "drift",
    "noise",
    "disconnect",
]

GRAVITY = 9.80665


class SimulatorAdapter(IMUAdapter):
    """
    Virtual 6-axis IMU + AHRS simulator outputting canonical FRD samples.

    Supports simulated firmware mismatch checks, guided tilt kinematics,
    target-pose steering, and realistic sensor fault injection (wrong direction,
    no response, frozen output, gyro drift, broadband noise, and disconnect).
    """

    protocol_name = "Virtual Simulator"
    readonly = True

    def __init__(
        self,
        selected_firmware: str = "simulator",
        simulated_firmware_override: str | None = None,
        rate_hz: float = 50.0,
        seed: int = 42,
    ) -> None:
        super().__init__()
        self.selected_firmware = selected_firmware
        self.simulated_firmware_override = simulated_firmware_override
        self.rate_hz = float(max(rate_hz, 5.0))
        self._rng = np.random.default_rng(seed)

        self._t0 = time.monotonic()
        self._last_t = self._t0
        self._motion_mode: SimMotionMode = "still"
        self._motion_start_t = self._t0
        self._fault_mode: SimFaultMode = "none"
        self._arm_mode: ArmState = "disarmed"

        self._roll_deg = 0.0
        self._pitch_deg = 0.0
        self._yaw_deg = 0.0
        self._target_roll_deg = 0.0
        self._target_pitch_deg = 0.0
        self._target_yaw_deg = 0.0

        self._frozen_sample: CanonicalIMUSample | None = None
        self._drift_accum_deg = np.zeros(3, dtype=float)

    def set_motion(
        self,
        mode: SimMotionMode,
        target_roll_deg: float = 0.0,
        target_pitch_deg: float = 0.0,
        target_yaw_deg: float = 0.0,
    ) -> None:
        self._motion_mode = mode
        self._motion_start_t = time.monotonic()
        self._target_roll_deg = float(target_roll_deg)
        self._target_pitch_deg = float(target_pitch_deg)
        self._target_yaw_deg = float(target_yaw_deg)

    def set_fault(self, fault_mode: SimFaultMode) -> None:
        self._fault_mode = fault_mode
        if fault_mode != "frozen":
            self._frozen_sample = None
        if fault_mode != "drift":
            self._drift_accum_deg[:] = 0.0

    def set_arm_mode(self, arm_mode: ArmState) -> None:
        self._arm_mode = arm_mode

    def connect(self) -> FirmwareProbeResult:
        self._t0 = time.monotonic()
        self._last_t = self._t0
        detected = self.simulated_firmware_override or (
            "simulator" if self.selected_firmware == "simulator" else self.selected_firmware
        )
        self.detected_firmware = detected
        matched, msg = detect_firmware_mismatch(self.selected_firmware, detected)
        if not matched:
            self._connected = False
            return FirmwareProbeResult(
                connected=False,
                selected_firmware=self.selected_firmware,
                detected_firmware=detected,
                firmware_matched=False,
                blocked=True,
                protocol=self.protocol_name,
                port_or_endpoint="sim://virtual-imu",
                details=msg,
                errors=[msg],
            )
        self._connected = True
        return FirmwareProbeResult(
            connected=True,
            selected_firmware=self.selected_firmware,
            detected_firmware=detected,
            firmware_matched=True,
            blocked=False,
            protocol=self.protocol_name,
            port_or_endpoint="sim://virtual-imu",
            details=f"Connected to virtual simulator ({msg})",
        )

    def disconnect(self) -> None:
        self._connected = False

    def _desired_pose(self, t_now: float) -> tuple[float, float, float]:
        dt_m = max(0.0, t_now - self._motion_start_t)
        # Smooth ramp up to ~25 deg over ~1.2 s and hold
        ramp = math.sin(min(dt_m / 1.5, 1.0) * math.pi / 2.0)

        if self._motion_mode in ("still", "guided_hover"):
            return 0.0, 0.0, self._yaw_deg
        if self._motion_mode == "guided_front":
            return 0.0, -24.0 * ramp, self._yaw_deg
        if self._motion_mode == "guided_back":
            return 0.0, 24.0 * ramp, self._yaw_deg
        if self._motion_mode == "guided_left":
            return -24.0 * ramp, 0.0, self._yaw_deg
        if self._motion_mode == "guided_right":
            return 24.0 * ramp, 0.0, self._yaw_deg
        if self._motion_mode == "guided_cw":
            return 0.0, 0.0, ((self._yaw_deg + 18.0 * (1.0 / self.rate_hz)) + 180.0) % 360.0 - 180.0
        if self._motion_mode == "guided_ccw":
            return 0.0, 0.0, ((self._yaw_deg - 18.0 * (1.0 / self.rate_hz)) + 180.0) % 360.0 - 180.0
        if self._motion_mode == "manual_pose":
            return self._target_roll_deg, self._target_pitch_deg, self._target_yaw_deg
        return 0.0, 0.0, self._yaw_deg

    @staticmethod
    def _wrap_angle(deg: float) -> float:
        return ((deg + 180.0) % 360.0) - 180.0

    @classmethod
    def _fold_pitch_90(cls, deg: float) -> float:
        w = cls._wrap_angle(deg)
        if w > 90.0:
            return 180.0 - w
        if w < -90.0:
            return -180.0 - w
        return w

    def reset_orientation(self) -> None:
        """Zero simulator orientation and accumulated drift after calibration."""
        self._roll_deg = 0.0
        self._pitch_deg = 0.0
        self._yaw_deg = 0.0
        self._drift_accum_deg[:] = 0.0

    def read_sample(self) -> CanonicalIMUSample | None:
        if not self._connected or self._fault_mode == "disconnect":
            return None

        t_now = time.monotonic()
        dt = max(1.0 / self.rate_hz, min(0.1, t_now - self._last_t))
        self._last_t = t_now
        t_rel = t_now - self._t0

        if self._fault_mode == "frozen" and self._frozen_sample is not None:
            return CanonicalIMUSample(
                time_s=t_rel,
                gx=self._frozen_sample.gx,
                gy=self._frozen_sample.gy,
                gz=self._frozen_sample.gz,
                ax=self._frozen_sample.ax,
                ay=self._frozen_sample.ay,
                az=self._frozen_sample.az,
                roll_deg=self._frozen_sample.roll_deg,
                pitch_deg=self._frozen_sample.pitch_deg,
                yaw_deg=self._frozen_sample.yaw_deg,
                source="simulator",
                has_attitude=True,
            )

        des_r, des_p, des_y = self._desired_pose(t_now)

        if self._fault_mode == "no_response":
            des_r, des_p, des_y = 0.0, 0.0, self._yaw_deg

        # First-order smooth mechanical dynamics
        alpha = min(1.0, dt * 6.0)
        new_r = self._roll_deg + alpha * (des_r - self._roll_deg)
        new_p = self._pitch_deg + alpha * (des_p - self._pitch_deg)
        yaw_err = self._wrap_angle(des_y - self._yaw_deg)
        new_y = self._wrap_angle(self._yaw_deg + alpha * yaw_err)

        gx = (new_r - self._roll_deg) / dt
        gy = (new_p - self._pitch_deg) / dt
        gz = self._wrap_angle(new_y - self._yaw_deg) / dt

        self._roll_deg = new_r
        self._pitch_deg = new_p
        self._yaw_deg = new_y

        if self._fault_mode == "wrong_direction":
            gx, gy, gz = -gx, -gy, -gz
            r_out, p_out, y_out = -new_r, -new_p, self._wrap_angle(-new_y)
        else:
            r_out, p_out, y_out = new_r, new_p, new_y

        # Specific force in canonical FRD: f_x = +g*sin(pitch), f_y = -g*cos(pitch)*sin(roll), f_z = -g*cos(pitch)*cos(roll)
        r_rad = math.radians(r_out)
        p_rad = math.radians(p_out)
        ax = GRAVITY * math.sin(p_rad)
        ay = -GRAVITY * math.cos(p_rad) * math.sin(r_rad)
        az = -GRAVITY * math.cos(p_rad) * math.cos(r_rad)

        gyro_sigma = 0.30
        accel_sigma = 0.08
        if self._fault_mode == "noise":
            gyro_sigma = 11.5
            accel_sigma = 2.8

        if self._fault_mode == "drift":
            # Inject persistent gyro bias drift & normalized attitude wander
            bias = np.array([2.2, -1.8, 3.8])
            self._drift_accum_deg += bias * dt
            gx += bias[0]
            gy += bias[1]
            gz += bias[2]
            r_out = self._wrap_angle(r_out + float(self._drift_accum_deg[0]))
            p_out = self._fold_pitch_90(p_out + float(self._drift_accum_deg[1]))
            y_out = self._wrap_angle(y_out + float(self._drift_accum_deg[2]))
        else:
            r_out = self._wrap_angle(r_out)
            p_out = self._fold_pitch_90(p_out)
            y_out = self._wrap_angle(y_out)

        sample = CanonicalIMUSample(
            time_s=t_rel,
            gx=float(gx + self._rng.normal(0.0, gyro_sigma)),
            gy=float(gy + self._rng.normal(0.0, gyro_sigma)),
            gz=float(gz + self._rng.normal(0.0, gyro_sigma)),
            ax=float(ax + self._rng.normal(0.0, accel_sigma)),
            ay=float(ay + self._rng.normal(0.0, accel_sigma)),
            az=float(az + self._rng.normal(0.0, accel_sigma)),
            roll_deg=float(r_out),
            pitch_deg=float(p_out),
            yaw_deg=float(y_out),
            source="simulator",
            has_attitude=True,
            arm_state=self._arm_mode,
        )

        if self._fault_mode == "frozen":
            self._frozen_sample = sample

        return sample

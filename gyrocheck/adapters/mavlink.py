"""MAVLink read-only adapter supporting ArduPilot and PX4 with verified FRD scaling."""

from __future__ import annotations

import math
import time
from typing import Any

try:
    from pymavlink import mavutil
except ImportError:
    mavutil = None  # type: ignore[assignment]

from gyrocheck.adapters.base import FirmwareProbeResult, IMUAdapter, detect_firmware_mismatch
from gyrocheck.models import ArmState, CanonicalIMUSample, VALID_SETUP_MATRIX

GRAVITY = 9.80665
RAD_TO_DEG = 180.0 / math.pi
MAV_MODE_FLAG_SAFETY_ARMED = 0x80

# MAV_AUTOPILOT IDs per MAVLink common.xml
MAV_AUTOPILOT_ARDUPILOTMEGA = 3
MAV_AUTOPILOT_PX4 = 12


def map_autopilot_to_firmware(autopilot_id: int) -> str:
    """Map MAVLink HEARTBEAT.autopilot enum to canonical firmware identifier."""
    if autopilot_id == MAV_AUTOPILOT_ARDUPILOTMEGA:
        return "ardupilot"
    if autopilot_id == MAV_AUTOPILOT_PX4:
        return "px4"
    return f"other_mavlink_{autopilot_id}"


def decode_heartbeat_arm_state(msg: Any) -> ArmState:
    """Read MAV_MODE_FLAG_SAFETY_ARMED (0x80) from MAVLink HEARTBEAT.base_mode."""
    if not hasattr(msg, "base_mode"):
        return "unknown"
    return "armed" if (int(msg.base_mode) & MAV_MODE_FLAG_SAFETY_ARMED) else "disarmed"


def decode_scaled_imu(msg: Any) -> tuple[float, float, float, float, float, float]:
    """
    Decode MAVLink SCALED_IMU / SCALED_IMU2 / SCALED_IMU3 (FRD body frame).

    Official MAVLink common.xml units:
      - xacc, yacc, zacc: milli-g (mG), level Z = -1000 mG
      - xgyro, ygyro, zgyro: milliradians/s (mrad/s)
    """
    ax = float(msg.xacc) * 0.001 * GRAVITY
    ay = float(msg.yacc) * 0.001 * GRAVITY
    az = float(msg.zacc) * 0.001 * GRAVITY
    gx = float(msg.xgyro) * 0.001 * RAD_TO_DEG
    gy = float(msg.ygyro) * 0.001 * RAD_TO_DEG
    gz = float(msg.zgyro) * 0.001 * RAD_TO_DEG
    return gx, gy, gz, ax, ay, az


def decode_highres_imu(msg: Any) -> tuple[float, float, float, float, float, float]:
    """
    Decode MAVLink HIGHRES_IMU (FRD body frame).

    Official MAVLink common.xml units:
      - xacc, yacc, zacc: m/s^2
      - xgyro, ygyro, zgyro: rad/s
    """
    ax = float(msg.xacc)
    ay = float(msg.yacc)
    az = float(msg.zacc)
    gx = float(msg.xgyro) * RAD_TO_DEG
    gy = float(msg.ygyro) * RAD_TO_DEG
    gz = float(msg.zgyro) * RAD_TO_DEG
    return gx, gy, gz, ax, ay, az


def decode_attitude(msg: Any) -> tuple[float, float, float]:
    """
    Decode MAVLink ATTITUDE (#30) NED->FRD Euler angles from radians to degrees.
      - roll (+ right wing down), pitch (+ nose up), yaw (+ clockwise)
    """
    return (
        float(msg.roll) * RAD_TO_DEG,
        float(msg.pitch) * RAD_TO_DEG,
        ((float(msg.yaw) * RAD_TO_DEG + 180.0) % 360.0) - 180.0,
    )


class MAVLinkAdapter(IMUAdapter):
    """
    Strict read-only MAVLink telemetry adapter for ArduPilot and PX4 over USB serial.

    Safety Invariant: Never sends arming, motor-test, or RC override messages.
    """

    protocol_name = "MAVLink v2"
    readonly = True

    def __init__(
        self,
        port: str,
        baudrate: int | str = "auto",
        selected_firmware: str = "ardupilot",
        heartbeat_timeout_s: float = 2.5,
    ) -> None:
        super().__init__()
        self.port = port
        self.baudrate_spec: int | str = baudrate
        self.baudrate: int = 115200 if str(baudrate).lower() == "auto" else int(baudrate)
        self.selected_firmware = selected_firmware
        self.heartbeat_timeout_s = float(heartbeat_timeout_s)
        self._conn: Any | None = None
        self._t0 = time.monotonic()
        self._last_sample_t = self._t0
        self._latest_imu: tuple[float, float, float, float, float, float] | None = None
        self._latest_att: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._has_att = False
        self._arm_state: ArmState = "unknown"

    def _request_readonly_streams(self) -> None:
        """Ask FC for read-only ATTITUDE & SCALED_IMU/HIGHRES_IMU rates (never commands/arms)."""
        if self._conn is None:
            return
        try:
            # Request MAV_DATA_STREAM_RAW_SENSORS (1) and EXTRA1/ATTITUDE (10) at 50 Hz
            self._conn.mav.request_data_stream_send(
                self._conn.target_system,
                self._conn.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                50,
                1,
            )
            self._conn.mav.request_data_stream_send(
                self._conn.target_system,
                self._conn.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
                50,
                1,
            )
        except Exception:
            pass

    def connect(self) -> FirmwareProbeResult:
        if not self.port:
            msg = "No USB serial port specified for MAVLink connection."
            return FirmwareProbeResult(
                connected=False,
                selected_firmware=self.selected_firmware,
                detected_firmware=None,
                firmware_matched=False,
                blocked=True,
                protocol=self.protocol_name,
                port_or_endpoint="none",
                details=msg,
                errors=[msg],
            )
        if mavutil is None:
            msg = "pymavlink is not installed on the server. Use Browser Web Serial API for USB devices."
            return FirmwareProbeResult(False, self.selected_firmware, None, False, True, self.protocol_name, self.port or "none", msg, [msg])
        try:
            candidates = (
                list(VALID_SETUP_MATRIX.get(self.selected_firmware, {}).get("candidate_bauds", [115200, 57600, 921600]))
                if str(self.baudrate_spec).lower() == "auto"
                else [int(self.baudrate_spec)]
            )
            hb = None
            per_try_timeout = min(self.heartbeat_timeout_s, 1.2) if len(candidates) > 1 else self.heartbeat_timeout_s
            last_exc: Exception | None = None
            for baud in candidates:
                self.baudrate = int(baud)
                try:
                    self._conn = mavutil.mavlink_connection(self.port, baud=self.baudrate)
                    hb = self._conn.wait_heartbeat(timeout=per_try_timeout)
                    if hb is not None:
                        break
                    self.disconnect()
                except Exception as exc:
                    last_exc = exc
                    self.disconnect()
            if hb is None:
                self.disconnect()
                if last_exc is not None:
                    raise last_exc
                msg = f"No MAVLink HEARTBEAT received on {self.port}."
                return FirmwareProbeResult(
                    connected=False,
                    selected_firmware=self.selected_firmware,
                    detected_firmware=None,
                    firmware_matched=False,
                    blocked=True,
                    protocol=self.protocol_name,
                    port_or_endpoint=self.port,
                    details=msg,
                    errors=[msg],
                )
            detected = map_autopilot_to_firmware(int(hb.autopilot))
            self._arm_state = decode_heartbeat_arm_state(hb)
            self.detected_firmware = detected
            matched, msg = detect_firmware_mismatch(self.selected_firmware, detected)
            if not matched:
                self.disconnect()
                return FirmwareProbeResult(
                    connected=False,
                    selected_firmware=self.selected_firmware,
                    detected_firmware=detected,
                    firmware_matched=False,
                    blocked=True,
                    protocol=self.protocol_name,
                    port_or_endpoint=self.port,
                    details=msg,
                    errors=[msg],
                )
            self._t0 = time.monotonic()
            self._last_sample_t = self._t0
            self._request_readonly_streams()
            self._connected = True
            return FirmwareProbeResult(
                connected=True,
                selected_firmware=self.selected_firmware,
                detected_firmware=detected,
                firmware_matched=True,
                blocked=False,
                protocol=self.protocol_name,
                port_or_endpoint=self.port,
                details=f"MAVLink connected on {self.port} @ {self.baudrate} baud ({msg})",
            )
        except Exception as exc:
            self.disconnect()
            msg = f"MAVLink connection error on {self.port}: {exc}"
            return FirmwareProbeResult(
                connected=False,
                selected_firmware=self.selected_firmware,
                detected_firmware=None,
                firmware_matched=False,
                blocked=True,
                protocol=self.protocol_name,
                port_or_endpoint=self.port,
                details=msg,
                errors=[msg],
            )

    def read_sample(self) -> CanonicalIMUSample | None:
        if not self._connected or self._conn is None:
            return None
        try:
            got_new_imu = False
            for _ in range(16):
                msg = self._conn.recv_match(
                    type=["HEARTBEAT", "HIGHRES_IMU", "SCALED_IMU", "SCALED_IMU2", "RAW_IMU", "ATTITUDE"],
                    blocking=False,
                )
                if msg is None:
                    break
                mtype = msg.get_type()
                if mtype == "HEARTBEAT":
                    self._arm_state = decode_heartbeat_arm_state(msg)
                elif mtype == "HIGHRES_IMU":
                    self._latest_imu = decode_highres_imu(msg)
                    got_new_imu = True
                elif mtype in ("SCALED_IMU", "SCALED_IMU2"):
                    self._latest_imu = decode_scaled_imu(msg)
                    got_new_imu = True
                elif mtype == "RAW_IMU" and self._latest_imu is None:
                    # ArduPilot RAW_IMU uses mG & mrad/s on modern Pixhawk targets
                    self._latest_imu = decode_scaled_imu(msg)
                    got_new_imu = True
                elif mtype == "ATTITUDE":
                    self._latest_att = decode_attitude(msg)
                    self._has_att = True

            if not got_new_imu or self._latest_imu is None:
                return None

            now_mono = time.monotonic()
            dt = max(0.002, min(0.2, now_mono - self._last_sample_t))
            self._last_sample_t = now_mono
            gx, gy, gz, ax, ay, az = self._latest_imu
            if not self._has_att:
                r0, p0, y0 = self._latest_att
                r_g = r0 + gx * dt
                p_g = p0 + gy * dt
                y_g = ((y0 + gz * dt + 180.0) % 360.0) - 180.0
                r_acc = math.degrees(math.atan2(-ay, -az))
                p_acc = math.degrees(math.atan2(ax, math.sqrt(ay * ay + az * az) + 1e-9))
                a_mag = math.sqrt(ax * ax + ay * ay + az * az)
                if 0.6 * GRAVITY <= a_mag <= 1.4 * GRAVITY:
                    self._latest_att = (0.96 * r_g + 0.04 * r_acc, 0.96 * p_g + 0.04 * p_acc, y_g)
                else:
                    self._latest_att = (r_g, p_g, y_g)

            roll_deg, pitch_deg, yaw_deg = self._latest_att
            return CanonicalIMUSample(
                time_s=now_mono - self._t0,
                gx=gx,
                gy=gy,
                gz=gz,
                ax=ax,
                ay=ay,
                az=az,
                roll_deg=roll_deg,
                pitch_deg=pitch_deg,
                yaw_deg=yaw_deg,
                source=f"mavlink_{self.detected_firmware or self.selected_firmware}",
                has_attitude=self._has_att,
                arm_state=self._arm_state,
            )
        except Exception:
            return None

    def disconnect(self) -> None:
        self._connected = False
        if self._conn is not None:
            try:
                self._conn.close()
            except Exception:
                pass
            self._conn = None

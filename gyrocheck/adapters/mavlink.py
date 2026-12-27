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
from gyrocheck.models import CanonicalIMUSample

GRAVITY = 9.80665
RAD_TO_DEG = 180.0 / math.pi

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
        baudrate: int = 115200,
        selected_firmware: str = "ardupilot",
        heartbeat_timeout_s: float = 2.5,
    ) -> None:
        super().__init__()
        self.port = port
        self.baudrate = int(baudrate)
        self.selected_firmware = selected_firmware
        self.heartbeat_timeout_s = float(heartbeat_timeout_s)
        self._conn: Any | None = None
        self._t0 = time.monotonic()
        self._latest_imu: tuple[float, float, float, float, float, float] | None = None
        self._latest_att: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._has_att = False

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
            self._conn = mavutil.mavlink_connection(self.port, baud=self.baudrate)
            hb = self._conn.wait_heartbeat(timeout=self.heartbeat_timeout_s)
            if hb is None:
                self.disconnect()
                msg = f"No MAVLink HEARTBEAT received on {self.port} within {self.heartbeat_timeout_s:.1f}s."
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
                details=f"MAVLink connected on {self.port} ({msg})",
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
            for _ in range(12):
                msg = self._conn.recv_match(
                    type=["HIGHRES_IMU", "SCALED_IMU", "SCALED_IMU2", "RAW_IMU", "ATTITUDE"],
                    blocking=False,
                )
                if msg is None:
                    break
                mtype = msg.get_type()
                if mtype == "HIGHRES_IMU":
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

            gx, gy, gz, ax, ay, az = self._latest_imu
            roll_deg, pitch_deg, yaw_deg = self._latest_att
            return CanonicalIMUSample(
                time_s=time.monotonic() - self._t0,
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

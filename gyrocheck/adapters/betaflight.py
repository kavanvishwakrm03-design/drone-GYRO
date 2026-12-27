"""Betaflight MSP v1 read-only adapter with verified scaling and axis signs."""

from __future__ import annotations

import struct
import time
from typing import Any

try:
    import serial
except ImportError:
    serial = None  # type: ignore[assignment]

from gyrocheck.adapters.base import FirmwareProbeResult, IMUAdapter, detect_firmware_mismatch
from gyrocheck.models import ArmState, CanonicalIMUSample, VALID_SETUP_MATRIX

MSP_API_VERSION = 1
MSP_FC_VARIANT = 2
MSP_STATUS = 101
MSP_RAW_IMU = 102
MSP_ATTITUDE = 108

# Strict read-only allowlist (never send MSP_SET_MOTOR=214, MSP_SET_RAW_RC=200, etc.)
ALLOWED_MSP_READ_COMMANDS = frozenset({MSP_API_VERSION, MSP_FC_VARIANT, MSP_STATUS, MSP_RAW_IMU, MSP_ATTITUDE})

GRAVITY = 9.80665
BETAFLIGHT_ACC_LSB_PER_G = 512.0  # Official Betaflight MSP_RAW_IMU convention (512 = 1g)


def build_msp_request(cmd: int) -> bytes:
    """Encode an MSP v1 read-only request frame ('$M<' + len=0 + cmd + crc)."""
    if cmd not in ALLOWED_MSP_READ_COMMANDS:
        raise PermissionError(
            f"Safety block: MSP command {cmd} is not in read-only allowlist {sorted(ALLOWED_MSP_READ_COMMANDS)}."
        )
    length = 0
    crc = length ^ cmd
    return b"$M<" + bytes([length, cmd, crc])


def build_msp_response(cmd: int, payload: bytes) -> bytes:
    """Build an MSP v1 response frame ('$M>' + len + cmd + payload + crc) for testing."""
    length = len(payload)
    crc = length ^ cmd
    for b in payload:
        crc ^= b
    return b"$M>" + bytes([length, cmd]) + payload + bytes([crc & 0xFF])


def parse_msp_frames(buffer: bytearray) -> list[tuple[int, bytes]]:
    """Extract all valid MSP v1 response frames from a mutable byte buffer."""
    frames: list[tuple[int, bytes]] = []
    while True:
        idx = buffer.find(b"$M>")
        if idx < 0:
            if len(buffer) > 2:
                del buffer[:-2]
            break
        if idx > 0:
            del buffer[:idx]
        if len(buffer) < 6:
            break
        length = buffer[3]
        total_len = 6 + length
        if len(buffer) < total_len:
            break
        cmd = buffer[4]
        payload = bytes(buffer[5 : 5 + length])
        crc = buffer[5 + length]
        calc_crc = length ^ cmd
        for b in payload:
            calc_crc ^= b
        del buffer[:total_len]
        if (calc_crc & 0xFF) == crc:
            frames.append((cmd, payload))
    return frames


def decode_msp_fc_variant(payload: bytes) -> str:
    """Map MSP_FC_VARIANT 4-char identifier to canonical firmware key."""
    variant = payload[:4].decode("ascii", errors="ignore").strip().upper()
    if variant == "BTFL":
        return "betaflight"
    if variant == "INAV":
        return "inav"
    if variant == "ARDP":
        return "ardupilot"
    return variant.lower() if variant else "unknown"


def decode_msp_raw_imu(payload: bytes) -> tuple[float, float, float, float, float, float]:
    """
    Decode 18-byte MSP_RAW_IMU payload into canonical FRD (gx, gy, gz [deg/s], ax, ay, az [m/s^2]).

    Verified against Betaflight src/main/msp/msp.c:
      - acc[0..2]: int16 scaled at 512 LSB/g; upright Z = +512 -> negate Z for FRD (-9.80665).
      - gyro[0..2]: int16 deg/s from gyroRateDps(i); Betaflight FD_PITCH (+) is nose-down ->
        negate Y so +pitch/+gy matches canonical nose-up.
    """
    if len(payload) < 12:
        raise ValueError(f"MSP_RAW_IMU payload too short ({len(payload)} bytes)")
    ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw = struct.unpack("<6h", payload[:12])
    acc_scale = GRAVITY / BETAFLIGHT_ACC_LSB_PER_G
    ax = float(ax_raw) * acc_scale
    ay = float(ay_raw) * acc_scale
    az = -float(az_raw) * acc_scale
    gx = float(gx_raw)
    gy = -float(gy_raw)
    gz = float(gz_raw)
    return gx, gy, gz, ax, ay, az


def decode_msp_attitude(payload: bytes) -> tuple[float, float, float]:
    """
    Decode 6-byte MSP_ATTITUDE payload into canonical FRD (roll, pitch, yaw [deg]).

    Verified against Betaflight src/main/msp/msp.c:
      - roll: int16 in decidegrees (0.1 deg), + = right wing down
      - pitch: int16 in decidegrees (0.1 deg), Betaflight + = nose down -> negate for canonical nose up
      - yaw: int16 in degrees (1 deg), + = clockwise
    """
    if len(payload) < 6:
        raise ValueError(f"MSP_ATTITUDE payload too short ({len(payload)} bytes)")
    r_raw, p_raw, y_raw = struct.unpack("<3h", payload[:6])
    roll_deg = float(r_raw) / 10.0
    pitch_deg = -float(p_raw) / 10.0
    yaw_deg = ((float(y_raw) + 180.0) % 360.0) - 180.0
    return roll_deg, pitch_deg, yaw_deg


def decode_msp_status_armed(payload: bytes) -> ArmState:
    """Decode MSP_STATUS (cmd 101) BOXARM bit (bit 0 of 32-bit flightModeFlags at offset 6)."""
    if len(payload) < 10:
        return "unknown"
    (flags,) = struct.unpack("<I", payload[6:10])
    return "armed" if (flags & 0x01) else "disarmed"


class BetaflightMSPAdapter(IMUAdapter):
    """Read-only Betaflight / INAV MSP USB serial adapter."""

    protocol_name = "MSP v1"
    readonly = True

    def __init__(
        self,
        port: str,
        baudrate: int | str = "auto",
        selected_firmware: str = "betaflight",
        timeout_s: float = 0.25,
    ) -> None:
        super().__init__()
        self.port = port
        self.baudrate_spec: int | str = baudrate
        self.baudrate: int = 115200 if str(baudrate).lower() == "auto" else int(baudrate)
        self.selected_firmware = selected_firmware
        self.timeout_s = float(timeout_s)
        self._serial: Any | None = None
        self._buf = bytearray()
        self._t0 = time.monotonic()
        self._arm_state: ArmState = "unknown"
        self._last_status_poll_t = 0.0

    def _query_once(self, cmd: int, wait_s: float = 0.35) -> bytes | None:
        if self._serial is None:
            return None
        self._serial.write(build_msp_request(cmd))
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            waiting = getattr(self._serial, "in_waiting", 0)
            chunk = self._serial.read(waiting or 64)
            if chunk:
                self._buf.extend(chunk)
                for f_cmd, payload in parse_msp_frames(self._buf):
                    if f_cmd == cmd:
                        return payload
            else:
                time.sleep(0.01)
        return None

    def connect(self) -> FirmwareProbeResult:
        if not self.port:
            msg = "No USB serial port specified for Betaflight MSP connection."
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
        if serial is None:
            msg = "pyserial is not installed on the server. Use Browser Web Serial API for USB devices."
            return FirmwareProbeResult(False, self.selected_firmware, None, False, True, self.protocol_name, self.port or "none", msg, [msg])
        try:
            candidates = (
                list(VALID_SETUP_MATRIX.get(self.selected_firmware, {}).get("candidate_bauds", [115200, 57600, 921600]))
                if str(self.baudrate_spec).lower() == "auto"
                else [int(self.baudrate_spec)]
            )
            variant_payload = None
            last_exc: Exception | None = None
            for baud in candidates:
                self.baudrate = int(baud)
                try:
                    self._serial = serial.Serial(self.port, baudrate=self.baudrate, timeout=self.timeout_s)
                    self._buf.clear()
                    self._t0 = time.monotonic()
                    variant_payload = self._query_once(MSP_FC_VARIANT, wait_s=0.45 if len(candidates) > 1 else 0.8)
                    if variant_payload is not None:
                        break
                    self.disconnect()
                except Exception as exc:
                    last_exc = exc
                    self.disconnect()
            if variant_payload is None and last_exc is not None and self._serial is None:
                raise last_exc
            detected = decode_msp_fc_variant(variant_payload) if variant_payload else None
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
            status_payload = self._query_once(MSP_STATUS, wait_s=0.25)
            self._arm_state = decode_msp_status_armed(status_payload) if status_payload else "unknown"
            self._last_status_poll_t = time.monotonic()
            self._connected = True
            return FirmwareProbeResult(
                connected=True,
                selected_firmware=self.selected_firmware,
                detected_firmware=detected,
                firmware_matched=True,
                blocked=False,
                protocol=self.protocol_name,
                port_or_endpoint=self.port,
                details=f"MSP connected on {self.port} @ {self.baudrate} baud ({msg})",
            )
        except Exception as exc:
            self.disconnect()
            msg = f"Failed to open Betaflight MSP serial port {self.port}: {exc}"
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
        if not self._connected or self._serial is None:
            return None
        try:
            now_mono = time.monotonic()
            if now_mono - self._last_status_poll_t >= 0.30:
                self._last_status_poll_t = now_mono
                status_payload = self._query_once(MSP_STATUS, wait_s=0.06)
                if status_payload is not None:
                    self._arm_state = decode_msp_status_armed(status_payload)
            imu_payload = self._query_once(MSP_RAW_IMU, wait_s=0.12)
            att_payload = self._query_once(MSP_ATTITUDE, wait_s=0.12)
            if imu_payload is None or att_payload is None:
                return None
            gx, gy, gz, ax, ay, az = decode_msp_raw_imu(imu_payload)
            roll_deg, pitch_deg, yaw_deg = decode_msp_attitude(att_payload)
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
                source=f"{self.selected_firmware}_msp",
                has_attitude=True,
                arm_state=self._arm_state,
            )
        except Exception:
            return None

    def disconnect(self) -> None:
        self._connected = False
        if self._serial is not None:
            try:
                self._serial.close()
            except Exception:
                pass
            self._serial = None

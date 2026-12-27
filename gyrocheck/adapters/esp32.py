"""Custom ESP32 + MPU6050 adapter (USB Serial and Wi-Fi TCP/UDP JSON/CSV stream)."""

from __future__ import annotations

import json
import math
import socket
import time
from typing import Any

try:
    import serial
except ImportError:
    serial = None  # type: ignore[assignment]

from gyrocheck.adapters.base import FirmwareProbeResult, IMUAdapter, detect_firmware_mismatch
from gyrocheck.models import ArmState, CanonicalIMUSample, VALID_SETUP_MATRIX

GRAVITY = 9.80665

# MPU6050 datasheet LSB sensitivities for AFS_SEL=0 (+-2g) and FS_SEL=1 (+-500 deg/s) or FS_SEL=0 (+-250 deg/s)
MPU6050_ACCEL_LSB_PER_G = {0: 16384.0, 1: 8192.0, 2: 4096.0, 3: 2048.0}
MPU6050_GYRO_LSB_PER_DPS = {0: 131.0, 1: 65.5, 2: 32.8, 3: 16.4}


def decode_mpu6050_raw_to_canonical(
    raw_ax: int,
    raw_ay: int,
    raw_az: int,
    raw_gx: int,
    raw_gy: int,
    raw_gz: int,
    afs_sel: int = 0,
    fs_sel: int = 1,
) -> tuple[float, float, float, float, float, float]:
    """
    Convert raw MPU6050 16-bit registers (chip FLU: X=Fwd, Y=Left, Z=Up)
    to canonical aerospace FRD (X=Fwd, Y=Right, Z=Down) in deg/s and m/s^2.
    """
    a_lsb = MPU6050_ACCEL_LSB_PER_G.get(afs_sel, 16384.0)
    g_lsb = MPU6050_GYRO_LSB_PER_DPS.get(fs_sel, 65.5)

    ax_chip = (float(raw_ax) / a_lsb) * GRAVITY
    ay_chip = (float(raw_ay) / a_lsb) * GRAVITY
    az_chip = (float(raw_az) / a_lsb) * GRAVITY
    gx_chip = float(raw_gx) / g_lsb
    gy_chip = float(raw_gy) / g_lsb
    gz_chip = float(raw_gz) / g_lsb

    # FLU -> FRD: 180-deg rotation around X (x' = x, y' = -y, z' = -z)
    return gx_chip, -gy_chip, -gz_chip, ax_chip, -ay_chip, -az_chip


def parse_esp32_line(
    line: str,
    prev_attitude: tuple[float, float, float] = (0.0, 0.0, 0.0),
    dt_s: float = 0.02,
) -> tuple[str | None, CanonicalIMUSample | None]:
    """
    Parse an ESP32 telemetry line (handshake or IMU JSON/CSV packet).

    Supports:
      - Handshake: 'HELLO:ESP32_GYROCHECK' or '{"firmware":"custom_esp32",...}'
      - Raw JSON: {"raw_ax":..,"raw_ay":..,"raw_az":..,"raw_gx":..,"raw_gy":..,"raw_gz":..,"afs_sel":0,"fs_sel":1}
      - Scaled CSV: 'IMU,t_ms,gx,gy,gz,ax,ay,az' (already converted or raw)
    """
    text = line.strip()
    if not text:
        return None, None

    if text.startswith("HELLO:"):
        fw_tag = text.split(":", 1)[1].strip().upper()
        if "ESP32" in fw_tag:
            return "custom_esp32", None
        if "CUSTOM" in fw_tag or "SERIAL" in fw_tag:
            return "custom_serial", None
        return fw_tag.lower(), None

    if text.startswith("ARMED:"):
        val = text.split(":", 1)[1].strip().upper()
        return None, None  # handled in adapter state if streaming lines; explicit parser checks below

    if text.startswith("{"):
        data = json.loads(text)
        fw = data.get("firmware")
        if fw and "raw_ax" not in data and "gx" not in data:
            return str(fw), None

        if "raw_ax" in data:
            gx, gy, gz, ax, ay, az = decode_mpu6050_raw_to_canonical(
                int(data["raw_ax"]),
                int(data["raw_ay"]),
                int(data["raw_az"]),
                int(data["raw_gx"]),
                int(data["raw_gy"]),
                int(data["raw_gz"]),
                afs_sel=int(data.get("afs_sel", 0)),
                fs_sel=int(data.get("fs_sel", 1)),
            )
        else:
            # Already scaled in chip FLU or canonical FRD if marked frame=='FRD'
            frame = str(data.get("frame", "FLU")).upper()
            gx = float(data["gx"])
            gy = float(data["gy"])
            gz = float(data["gz"])
            ax = float(data["ax"])
            ay = float(data["ay"])
            az = float(data["az"])
            if frame != "FRD":
                gy, gz = -gy, -gz
                ay, az = -ay, -az

        t_s = float(data.get("time_s", float(data.get("t_ms", 0.0)) / 1000.0))
        if "roll_deg" in data and "pitch_deg" in data and "yaw_deg" in data:
            roll_deg = float(data["roll_deg"])
            pitch_deg = float(data["pitch_deg"])
            yaw_deg = float(data["yaw_deg"])
        else:
            roll_deg, pitch_deg, yaw_deg = _complementary_filter(
                prev_attitude, gx, gy, gz, ax, ay, az, dt_s
            )
        arm_val: ArmState = "unknown"
        if "armed" in data:
            arm_val = "armed" if bool(data["armed"]) else "disarmed"

        return fw, CanonicalIMUSample(
            time_s=t_s,
            gx=gx,
            gy=gy,
            gz=gz,
            ax=ax,
            ay=ay,
            az=az,
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            yaw_deg=yaw_deg,
            source="esp32_mpu6050",
            has_attitude=True,
            arm_state=arm_val,
        )

    if text.startswith("IMU,"):
        parts = text.split(",")
        if len(parts) >= 8:
            t_s = float(parts[1]) / 1000.0
            gx, gy, gz, ax, ay, az = decode_mpu6050_raw_to_canonical(
                int(float(parts[2])),
                int(float(parts[3])),
                int(float(parts[4])),
                int(float(parts[5])),
                int(float(parts[6])),
                int(float(parts[7])),
                afs_sel=int(parts[8]) if len(parts) > 8 else 0,
                fs_sel=int(parts[9]) if len(parts) > 9 else 1,
            )
            roll_deg, pitch_deg, yaw_deg = _complementary_filter(
                prev_attitude, gx, gy, gz, ax, ay, az, dt_s
            )
            return "custom_esp32", CanonicalIMUSample(
                time_s=t_s,
                gx=gx,
                gy=gy,
                gz=gz,
                ax=ax,
                ay=ay,
                az=az,
                roll_deg=roll_deg,
                pitch_deg=pitch_deg,
                yaw_deg=yaw_deg,
                source="esp32_mpu6050",
                has_attitude=True,
            )

    return None, None


def _complementary_filter(
    prev: tuple[float, float, float],
    gx: float,
    gy: float,
    gz: float,
    ax: float,
    ay: float,
    az: float,
    dt_s: float,
) -> tuple[float, float, float]:
    """Fuse FRD gyro rates and accel gravity tilt into canonical Euler angles (deg)."""
    prev_r, prev_p, prev_y = prev
    r_gyro = prev_r + gx * dt_s
    p_gyro = prev_p + gy * dt_s
    y_gyro = ((prev_y + gz * dt_s + 180.0) % 360.0) - 180.0

    # FRD gravity tilt angles: roll = atan2(-ay, -az), pitch = atan2(ax, sqrt(ay^2 + az^2))
    r_acc = math.degrees(math.atan2(-ay, -az))
    p_acc = math.degrees(math.atan2(ax, math.sqrt(ay * ay + az * az) + 1e-9))

    a_mag = math.sqrt(ax * ax + ay * ay + az * az)
    if 0.6 * GRAVITY <= a_mag <= 1.4 * GRAVITY:
        roll_deg = 0.96 * r_gyro + 0.04 * r_acc
        pitch_deg = 0.96 * p_gyro + 0.04 * p_acc
    else:
        roll_deg, pitch_deg = r_gyro, p_gyro

    return roll_deg, pitch_deg, y_gyro


class ESP32Adapter(IMUAdapter):
    """Read-only Custom Serial / ESP32 MPU6050 adapter over USB Serial or Wi-Fi TCP stream."""

    protocol_name = "Custom Serial IMU Stream"
    readonly = True

    def __init__(
        self,
        connection_type: str = "usb",
        port: str = "",
        baudrate: int | str = "auto",
        wifi_host: str = "192.168.4.1",
        wifi_port: int = 8765,
        selected_firmware: str = "custom_serial",
    ) -> None:
        super().__init__()
        self.connection_type = connection_type
        self.port = port
        self.baudrate_spec: int | str = baudrate
        self.baudrate: int = 115200 if str(baudrate).lower() == "auto" else int(baudrate)
        self.wifi_host = wifi_host
        self.wifi_port = int(wifi_port)
        self.selected_firmware = selected_firmware
        self._serial: Any | None = None
        self._sock: socket.socket | None = None
        self._rx_buf = bytearray()
        self._last_t = time.monotonic()
        self._att = (0.0, 0.0, 0.0)
        self._arm_state: ArmState = "unknown"

    def _readline(self, timeout_s: float = 0.5) -> str | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            nl = self._rx_buf.find(b"\n")
            if nl >= 0:
                line = bytes(self._rx_buf[:nl]).decode("utf-8", errors="ignore")
                del self._rx_buf[: nl + 1]
                return line
            chunk = b""
            if self._serial is not None:
                chunk = self._serial.read(getattr(self._serial, "in_waiting", 0) or 64)
            elif self._sock is not None:
                try:
                    chunk = self._sock.recv(512)
                except socket.timeout:
                    chunk = b""
            if chunk:
                self._rx_buf.extend(chunk)
            else:
                time.sleep(0.01)
        return None

    def connect(self) -> FirmwareProbeResult:
        endpoint = self.port if self.connection_type == "usb" else f"{self.wifi_host}:{self.wifi_port}"
        try:
            if self.connection_type == "usb":
                if serial is None:
                    msg = "pyserial is not installed on the server. Select USB port directly in the browser."
                    return FirmwareProbeResult(False, self.selected_firmware, None, False, True, self.protocol_name, endpoint, msg, [msg])
                if not self.port:
                    msg = "No USB serial port specified for Custom Serial."
                    return FirmwareProbeResult(False, self.selected_firmware, None, False, True, self.protocol_name, endpoint, msg, [msg])
                candidates = (
                    list(VALID_SETUP_MATRIX.get("custom_serial", {}).get("candidate_bauds", [115200, 921600, 57600, 9600]))
                    if str(self.baudrate_spec).lower() == "auto"
                    else [int(self.baudrate_spec)]
                )
                detected: str | None = None
                for baud in candidates:
                    self.baudrate = int(baud)
                    self._rx_buf.clear()
                    self._serial = serial.Serial(self.port, baudrate=self.baudrate, timeout=0.25)
                    self._serial.write(b"HELLO?\n")
                    for _ in range(6 if len(candidates) > 1 else 10):
                        line = self._readline(timeout_s=0.25)
                        if line is None:
                            continue
                        fw, sample = parse_esp32_line(line, self._att, 0.02)
                        if fw is not None:
                            detected = fw
                            if sample is not None:
                                self._att = (sample.roll_deg, sample.pitch_deg, sample.yaw_deg)
                            break
                    if detected is not None:
                        break
                    self.disconnect()
            elif self.connection_type == "wifi":
                self._sock = socket.create_connection((self.wifi_host, self.wifi_port), timeout=2.0)
                self._sock.settimeout(0.25)
                self._sock.sendall(b"HELLO?\n")
                detected = None
                for _ in range(10):
                    line = self._readline(timeout_s=0.3)
                    if line is None:
                        continue
                    fw, sample = parse_esp32_line(line, self._att, 0.02)
                    if fw is not None:
                        detected = fw
                        if sample is not None:
                            self._att = (sample.roll_deg, sample.pitch_deg, sample.yaw_deg)
                        break
            else:
                msg = f"Unsupported Custom Serial connection type '{self.connection_type}'."
                return FirmwareProbeResult(False, self.selected_firmware, None, False, True, self.protocol_name, endpoint, msg, [msg])

            self.detected_firmware = detected
            matched, msg = detect_firmware_mismatch(self.selected_firmware, detected)
            if not matched:
                self.disconnect()
                return FirmwareProbeResult(False, self.selected_firmware, detected, False, True, self.protocol_name, endpoint, msg, [msg])

            self._connected = True
            self._last_t = time.monotonic()
            return FirmwareProbeResult(
                connected=True,
                selected_firmware=self.selected_firmware,
                detected_firmware=detected,
                firmware_matched=True,
                blocked=False,
                protocol=self.protocol_name,
                port_or_endpoint=endpoint,
                details=f"Custom Serial connected via {self.connection_type.upper()} ({endpoint} @ {self.baudrate} baud)",
            )
        except Exception as exc:
            self.disconnect()
            msg = f"Failed to connect to Custom ESP32 at {endpoint}: {exc}"
            return FirmwareProbeResult(False, self.selected_firmware, None, False, True, self.protocol_name, endpoint, msg, [msg])

    def read_sample(self) -> CanonicalIMUSample | None:
        if not self._connected:
            return None
        line = self._readline(timeout_s=0.05)
        if line is None:
            return None
        now = time.monotonic()
        dt = max(0.002, min(0.2, now - self._last_t))
        self._last_t = now
        try:
            stripped = line.strip()
            if stripped.upper().startswith("ARMED:"):
                v = stripped.split(":", 1)[1].strip().upper()
                self._arm_state = "armed" if v in ("1", "TRUE", "ARMED") else ("disarmed" if v in ("0", "FALSE", "DISARMED") else "unknown")
                return None
            _, sample = parse_esp32_line(line, self._att, dt)
            if sample is not None:
                self._att = (sample.roll_deg, sample.pitch_deg, sample.yaw_deg)
                if sample.arm_state != "unknown":
                    self._arm_state = sample.arm_state
                else:
                    sample.arm_state = self._arm_state
            return sample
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
        if self._sock is not None:
            try:
                self._sock.close()
            except Exception:
                pass
            self._sock = None

"""Stage 3-5 tests: Betaflight MSP, MAVLink (ArduPilot/PX4), and Custom ESP32 MPU6050 adapters."""

from __future__ import annotations

import math
from pathlib import Path
import struct

from pymavlink.dialects.v20 import common as mavlink2
import pytest

from gyrocheck.adapters.base import detect_firmware_mismatch
from gyrocheck.adapters.betaflight import (
    MSP_ATTITUDE,
    MSP_FC_VARIANT,
    MSP_RAW_IMU,
    MSP_STATUS,
    build_msp_request,
    build_msp_response,
    decode_msp_attitude,
    decode_msp_fc_variant,
    decode_msp_raw_imu,
    decode_msp_status_armed,
    parse_msp_frames,
)
from gyrocheck.adapters.esp32 import decode_mpu6050_raw_to_canonical, parse_esp32_line
from gyrocheck.adapters.mavlink import (
    MAV_AUTOPILOT_ARDUPILOTMEGA,
    MAV_AUTOPILOT_PX4,
    decode_attitude,
    decode_heartbeat_arm_state,
    decode_highres_imu,
    decode_scaled_imu,
    map_autopilot_to_firmware,
)
from gyrocheck.config_loader import PROJECT_ROOT


# ---------------- STAGE 3: BETAFLIGHT MSP ----------------
def test_betaflight_msp_readonly_safety_and_decoding() -> None:
    # Read-only allowlist blocks motor/RC commands
    with pytest.raises(PermissionError):
        build_msp_request(214)  # MSP_SET_MOTOR
    with pytest.raises(PermissionError):
        build_msp_request(200)  # MSP_SET_RAW_RC

    req = build_msp_request(MSP_RAW_IMU)
    assert req[:3] == b"$M<"

    # Frame round-trip parsing + variant check
    buf = bytearray(
        build_msp_response(MSP_FC_VARIANT, b"BTFL")
        + build_msp_response(MSP_ATTITUDE, struct.pack("<3h", 155, -200, 90))
        + build_msp_response(MSP_RAW_IMU, struct.pack("<9h", 0, 0, 512, 12, -25, 40, 0, 0, 0))
    )
    frames = parse_msp_frames(buf)
    assert len(frames) == 3
    assert decode_msp_fc_variant(frames[0][1]) == "betaflight"

    # MSP_ATTITUDE: roll=155->+15.5 deg; pitch=-200 (BF nose-up is negative) -> canonical +20.0 deg; yaw=90 deg
    roll, pitch, yaw = decode_msp_attitude(frames[1][1])
    assert roll == 15.5
    assert pitch == 20.0
    assert yaw == 90.0

    # MSP_RAW_IMU: Z=+512 -> FRD -9.80665; BF pitch gyro -25 -> canonical +25.0 deg/s (nose up)
    gx, gy, gz, ax, ay, az = decode_msp_raw_imu(frames[2][1])
    assert gx == 12.0
    assert gy == 25.0
    assert gz == 40.0
    assert abs(az - (-9.80665)) < 1e-4


# ---------------- STAGE 4: MAVLINK (ARDUPILOT & PX4) ----------------
def test_mavlink_autopilot_detection_and_message_scaling() -> None:
    assert map_autopilot_to_firmware(MAV_AUTOPILOT_ARDUPILOTMEGA) == "ardupilot"
    assert map_autopilot_to_firmware(MAV_AUTOPILOT_PX4) == "px4"

    matched, msg = detect_firmware_mismatch("ardupilot", "px4")
    assert matched is False
    assert "mismatch" in msg.lower()

    mav = mavlink2.MAVLink(None)
    scaled_msg = mav.scaled_imu_encode(
        1000,
        0,
        -500,
        -866,
        int(round(math.radians(30.0) * 1000)),
        int(round(math.radians(-15.0) * 1000)),
        int(round(math.radians(45.0) * 1000)),
        0,
        0,
        0,
    )
    gx, gy, gz, ax, ay, az = decode_scaled_imu(scaled_msg)
    assert abs(gx - 30.0) < 0.2
    assert abs(gy - (-15.0)) < 0.2
    assert abs(gz - 45.0) < 0.2
    assert abs(ay - (-0.5 * 9.80665)) < 0.02

    highres_msg = mav.highres_imu_encode(
        1000, 1.5, -2.0, -9.80665,
        math.radians(20.0), math.radians(10.0), math.radians(-5.0),
        0.0, 0.0, 0.0, 1013.25, 0.0, 0.0, 25.0, 0b111111,
    )
    hgx, hgy, hgz, hax, hay, haz = decode_highres_imu(highres_msg)
    assert abs(hgx - 20.0) < 1e-4
    assert abs(hgy - 10.0) < 1e-4
    assert abs(haz - (-9.80665)) < 1e-4

    att_msg = mav.attitude_encode(1000, math.radians(12.0), math.radians(25.0), math.radians(-90.0), 0.0, 0.0, 0.0)
    r, p, y = decode_attitude(att_msg)
    assert abs(r - 12.0) < 1e-4
    assert abs(p - 25.0) < 1e-4
    assert abs(y - (-90.0)) < 1e-4


# ---------------- STAGE 5: CUSTOM ESP32 + MPU6050 ----------------
def test_esp32_mpu6050_scaling_and_firmware_sketch() -> None:
    # Upright level on chip FLU: raw_az = +16384 (AFS_SEL=0) -> canonical FRD az = -9.80665
    # Chip +gy = -655 (FS_SEL=1, 65.5 LSB/(deg/s)) => chip FLU -10 deg/s => canonical FRD +10 deg/s (nose up)
    gx, gy, gz, ax, ay, az = decode_mpu6050_raw_to_canonical(0, 0, 16384, 655, -655, -1310, afs_sel=0, fs_sel=1)
    assert abs(az - (-9.80665)) < 1e-4
    assert abs(gx - 10.0) < 1e-4
    assert abs(gy - 10.0) < 1e-4
    assert abs(gz - 20.0) < 1e-4

    fw, sample = parse_esp32_line("HELLO:ESP32_GYROCHECK")
    assert fw == "custom_esp32" and sample is None

    fw2, s2 = parse_esp32_line("IMU,1500,0,0,16384,655,0,0,0,1")
    assert fw2 == "custom_esp32"
    assert s2 is not None
    assert abs(s2.az - (-9.80665)) < 1e-4
    assert abs(s2.gx - 10.0) < 1e-4

    ino_path: Path = PROJECT_ROOT / "firmware" / "esp32_mpu6050" / "esp32_mpu6050.ino"
    wiring_path: Path = PROJECT_ROOT / "firmware" / "esp32_mpu6050" / "WIRING.md"
    assert ino_path.exists() and wiring_path.exists()
    ino_text = ino_path.read_text(encoding="utf-8")
    assert "HELLO:ESP32_GYROCHECK" in ino_text
    assert "analogWrite" not in ino_text and "ledcWrite" not in ino_text


def test_readonly_arm_state_and_inav_support() -> None:
    # INAV variant + MSP_STATUS armed/disarmed bit decoding
    assert decode_msp_fc_variant(b"INAV") == "inav"
    req_status = build_msp_request(MSP_STATUS)
    assert req_status[:3] == b"$M<"
    armed_payload = struct.pack("<HHHI", 250, 0, 1, 0x00000001)
    disarmed_payload = struct.pack("<HHHI", 250, 0, 1, 0x00000000)
    assert decode_msp_status_armed(armed_payload) == "armed"
    assert decode_msp_status_armed(disarmed_payload) == "disarmed"
    assert decode_msp_status_armed(b"\x00\x01") == "unknown"

    # MAVLink HEARTBEAT arm state flag (0x80)
    mav = mavlink2.MAVLink(None)
    hb_disarmed = mav.heartbeat_encode(2, 3, 0, 0, 3, 3)
    hb_armed = mav.heartbeat_encode(2, 3, 0x80, 0, 3, 3)
    assert decode_heartbeat_arm_state(hb_disarmed) == "disarmed"
    assert decode_heartbeat_arm_state(hb_armed) == "armed"

    # Custom Serial handshake & optional armed field
    fw_cs, _ = parse_esp32_line("HELLO:CUSTOM_SERIAL")
    assert fw_cs == "custom_serial"
    assert detect_firmware_mismatch("custom_serial", "custom_esp32")[0] is True

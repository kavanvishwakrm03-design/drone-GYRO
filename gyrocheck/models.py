"""Canonical IMU telemetry models, Drone Setup validation, and read-only safety contracts."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Literal

from pydantic import BaseModel, Field

FirmwareType = Literal["ardupilot", "px4", "betaflight", "custom_esp32", "simulator"]
BoardType = Literal["stm32", "esp32", "other"]
ConnectionType = Literal["usb", "wifi", "simulator"]
BadgeColor = Literal["green", "red", "grey"]
FailureReason = Literal[
    "none",
    "wrong_direction",
    "no_response",
    "frozen",
    "drift",
    "noise",
    "unclear",
]

FIRMWARE_LABELS: dict[str, str] = {
    "ardupilot": "ArduPilot (MAVLink)",
    "px4": "PX4 (MAVLink)",
    "betaflight": "Betaflight (MSP)",
    "custom_esp32": "Custom ESP32",
    "simulator": "Virtual Simulator",
}

BOARD_LABELS: dict[str, str] = {
    "stm32": "STM32",
    "esp32": "ESP32",
    "other": "Other",
}

CONNECTION_LABELS: dict[str, str] = {
    "usb": "USB Serial",
    "wifi": "Wi-Fi (Custom ESP32 only)",
    "simulator": "Simulated Stream",
}

# Strict setup compatibility matrix
VALID_SETUP_MATRIX: dict[str, dict[str, Any]] = {
    "ardupilot": {
        "boards": ["stm32", "other"],
        "connections": ["usb"],
        "protocol": "MAVLink v2",
    },
    "px4": {
        "boards": ["stm32", "other"],
        "connections": ["usb"],
        "protocol": "MAVLink v2",
    },
    "betaflight": {
        "boards": ["stm32", "other"],
        "connections": ["usb"],
        "protocol": "MSP v1",
    },
    "custom_esp32": {
        "boards": ["esp32"],
        "connections": ["usb", "wifi"],
        "protocol": "ESP32 MPU6050 Stream",
    },
    "simulator": {
        "boards": ["stm32", "esp32", "other"],
        "connections": ["simulator", "usb", "wifi"],
        "protocol": "Virtual Telemetry",
    },
}


@dataclass
class CanonicalIMUSample:
    """
    Unified canonical IMU frame across all protocol adapters.

    Coordinate Frame (FRD - Forward, Right, Down):
      - +X: Forward (nose)
      - +Y: Right (starboard)
      - +Z: Down (belly)
    Units & Sign Conventions:
      - gx, gy, gz (deg/s): +roll right, +pitch nose-up, +yaw clockwise
      - ax, ay, az (m/s^2): specific force; level resting reads (0, 0, -9.80665)
      - roll_deg, pitch_deg, yaw_deg (deg): +roll right down, +pitch nose up, +yaw CW
    """

    time_s: float
    gx: float
    gy: float
    gz: float
    ax: float
    ay: float
    az: float
    roll_deg: float
    pitch_deg: float
    yaw_deg: float
    source: str = "unknown"
    has_attitude: bool = True

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class DroneSetupRequest(BaseModel):
    """Validated user configuration for drone firmware, board, and link."""

    drone_name: str = Field(default="MyQuad-01", min_length=1, max_length=64)
    firmware: FirmwareType = "ardupilot"
    board: BoardType = "stm32"
    connection: ConnectionType = "usb"
    port: str = ""
    baudrate: int = 115200
    wifi_host: str = "192.168.4.1"
    wifi_port: int = 8765
    simulated_firmware_override: str | None = None
    rpm: float | None = 6000.0
    blade_count: int | None = 3


def validate_drone_setup(setup: DroneSetupRequest) -> tuple[bool, str]:
    """Enforce valid firmware / board / connection combinations."""
    rules = VALID_SETUP_MATRIX.get(setup.firmware)
    if rules is None:
        return False, f"Unsupported firmware '{setup.firmware}'."

    if setup.board not in rules["boards"]:
        allowed_b = ", ".join(BOARD_LABELS[b] for b in rules["boards"])
        return (
            False,
            f"{FIRMWARE_LABELS[setup.firmware]} is not valid on board '{BOARD_LABELS.get(setup.board, setup.board)}'. Allowed boards: {allowed_b}.",
        )

    if setup.connection not in rules["connections"]:
        allowed_c = ", ".join(CONNECTION_LABELS[c] for c in rules["connections"])
        return (
            False,
            f"Connection '{CONNECTION_LABELS.get(setup.connection, setup.connection)}' is not allowed for {FIRMWARE_LABELS[setup.firmware]}. Allowed: {allowed_c}.",
        )

    if setup.connection == "wifi" and setup.firmware != "custom_esp32":
        return False, "Wi-Fi connection is supported for Custom ESP32 only."

    return True, "Valid setup combination."


@dataclass
class SensorCheckOutcome:
    """Separate evaluation badge for gyro or accelerometer."""

    sensor: Literal["gyro", "accelerometer"]
    status: BadgeColor
    reason: FailureReason
    message: str
    measured_value: float = 0.0
    expected_value: float = 0.0
    unit: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


@dataclass
class LiveSessionSummary:
    """Persistent summary of live test outcomes for UI & PDF reporting."""

    drone_name: str
    firmware: str
    board: str
    connection: str
    detected_firmware: str | None = None
    calibrated: bool = False
    calibration_gyro: SensorCheckOutcome | None = None
    calibration_accel: SensorCheckOutcome | None = None
    calibration_gyro_bias_dps: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    calibration_accel_offset_deg: list[float] = field(default_factory=lambda: [0.0, 0.0])
    guided_tilt_results: dict[str, dict[str, Any]] = field(default_factory=dict)
    angle_test_results: list[dict[str, Any]] = field(default_factory=list)
    safety_mode: str = "READ-ONLY (Arming & Motor Control Disabled)"

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

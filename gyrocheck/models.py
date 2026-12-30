"""Canonical IMU telemetry models, Drone Setup validation, and read-only safety contracts."""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Any, Literal

from pydantic import BaseModel, Field, field_validator

DroneType = Literal[
    "tricopter",
    "quadcopter",
    "hexacopter",
    "octocopter",
    "y6",
    "x8",
    "vtol_quadplane",
    "tiltrotor",
    "tailsitter",
    "fixed_wing",
    "helicopter",
    "other",
]

FirmwareType = Literal["ardupilot", "px4", "betaflight", "inav", "custom_serial", "custom_esp32", "simulator"]

BoardType = Literal[
    "stm32_f4",
    "stm32_f7",
    "stm32_h7",
    "stm32_g4",
    "stm32",
    "esp32",
    "esp32_s3",
    "rp2040",
    "teensy",
    "arduino",
    "other",
]

ConnectionType = Literal["usb", "wifi", "simulator"]
ArmState = Literal["armed", "disarmed", "unknown"]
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

DRONE_TYPE_LABELS: dict[str, str] = {
    "tricopter": "Tricopter",
    "quadcopter": "Quadcopter",
    "hexacopter": "Hexacopter",
    "octocopter": "Octocopter",
    "y6": "Y6 Coaxial",
    "x8": "X8 Coaxial",
    "vtol_quadplane": "VTOL Quadplane",
    "tiltrotor": "Tiltrotor",
    "tailsitter": "Tailsitter",
    "fixed_wing": "Fixed Wing",
    "helicopter": "Helicopter",
    "other": "Other",
}

FIRMWARE_LABELS: dict[str, str] = {
    "ardupilot": "ArduPilot (MAVLink)",
    "px4": "PX4 (MAVLink)",
    "betaflight": "Betaflight (MSP)",
    "inav": "INAV (MSP)",
    "custom_serial": "Custom Serial",
    "custom_esp32": "Custom Serial (ESP32)",
    "simulator": "Virtual Simulator",
}

BOARD_LABELS: dict[str, str] = {
    "stm32_f4": "STM32 F4",
    "stm32_f7": "STM32 F7",
    "stm32_h7": "STM32 H7",
    "stm32_g4": "STM32 G4",
    "stm32": "STM32 F4/F7/H7/G4",
    "esp32": "ESP32",
    "esp32_s3": "ESP32-S3",
    "rp2040": "RP2040",
    "teensy": "Teensy",
    "arduino": "Arduino",
    "other": "Other",
}

CONNECTION_LABELS: dict[str, str] = {
    "usb": "USB Serial",
    "wifi": "Wi-Fi (ESP32 local network)",
    "simulator": "Simulated Stream",
}

BAUDRATE_OPTIONS: list[int | str] = [
    "auto",
    9600,
    19200,
    38400,
    57600,
    115200,
    230400,
    460800,
    500000,
    921600,
]

ALL_DRONE_TYPES = list(DRONE_TYPE_LABELS.keys())

WIFI_CAPABLE_BOARDS = frozenset({"esp32", "esp32_s3"})

# Strict setup compatibility matrix covering working firmware x board x airframe x connection combinations
VALID_SETUP_MATRIX: dict[str, dict[str, Any]] = {
    "ardupilot": {
        "boards": ["stm32_f4", "stm32_f7", "stm32_h7", "stm32", "esp32", "other"],
        "connections": ["usb"],
        "drone_types": ALL_DRONE_TYPES,
        "protocol": "MAVLink v2",
        "default_baud": "auto",
        "candidate_bauds": [115200, 57600, 921600, 230400, 460800, 38400, 19200, 9600],
    },
    "px4": {
        "boards": ["stm32_f4", "stm32_f7", "stm32_h7", "stm32", "esp32", "other"],
        "connections": ["usb"],
        "drone_types": ALL_DRONE_TYPES,
        "protocol": "MAVLink v2",
        "default_baud": "auto",
        "candidate_bauds": [115200, 57600, 921600, 230400, 460800, 38400, 19200, 9600],
    },
    "betaflight": {
        "boards": ["stm32_f4", "stm32_f7", "stm32_h7", "stm32_g4", "stm32", "esp32", "other"],
        "connections": ["usb"],
        "drone_types": ["tricopter", "quadcopter", "hexacopter", "octocopter", "y6", "x8", "fixed_wing", "other"],
        "protocol": "MSP v1",
        "default_baud": "auto",
        "candidate_bauds": [115200, 250000, 57600, 230400, 460800, 921600, 38400, 19200, 9600],
    },
    "inav": {
        "boards": ["stm32_f4", "stm32_f7", "stm32_h7", "stm32", "esp32", "other"],
        "connections": ["usb"],
        "drone_types": ["tricopter", "quadcopter", "hexacopter", "octocopter", "y6", "x8", "vtol_quadplane", "tailsitter", "fixed_wing", "other"],
        "protocol": "MSP v1",
        "default_baud": "auto",
        "candidate_bauds": [115200, 57600, 230400, 460800, 921600, 38400, 19200, 9600],
    },
    "custom_serial": {
        "boards": ["esp32", "esp32_s3", "rp2040", "teensy", "arduino", "other"],
        "connections": ["usb", "wifi"],
        "wifi_boards": ["esp32", "esp32_s3"],
        "drone_types": ALL_DRONE_TYPES,
        "protocol": "Custom Serial IMU Stream",
        "default_baud": "auto",
        "candidate_bauds": [115200, 921600, 460800, 230400, 57600, 9600],
    },
    "custom_esp32": {
        "boards": ["esp32", "esp32_s3"],
        "connections": ["usb", "wifi"],
        "wifi_boards": ["esp32", "esp32_s3"],
        "drone_types": ALL_DRONE_TYPES,
        "protocol": "Custom Serial (ESP32)",
        "default_baud": "auto",
        "candidate_bauds": [115200, 921600, 460800, 230400, 57600, 9600],
    },
    "simulator": {
        "boards": list(BOARD_LABELS.keys()),
        "connections": ["simulator", "usb", "wifi"],
        "drone_types": ALL_DRONE_TYPES,
        "protocol": "Virtual Telemetry",
        "default_baud": "auto",
        "candidate_bauds": [115200],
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
    arm_state: ArmState = "unknown"

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class DroneSetupRequest(BaseModel):
    """Validated user configuration for company, drone profile, firmware, board, and link."""

    profile_id: str = Field(default="browser", max_length=64)
    company_name: str = Field(default="", max_length=80)
    drone_name: str = Field(default="Drone", min_length=1, max_length=64)
    drone_type: DroneType = "quadcopter"
    other_rotor_count: int | None = Field(default=None, ge=1, le=16)
    firmware: FirmwareType = "ardupilot"
    board: BoardType = "stm32_f4"
    connection: ConnectionType = "usb"
    port: str = ""
    baudrate: Literal["auto"] | int = "auto"
    wifi_host: str = "192.168.4.1"
    wifi_port: int = 8765
    simulated_firmware_override: str | None = None
    rpm: float | None = 6000.0
    blade_count: int | None = 3

    @field_validator("company_name", "drone_name", mode="before")
    @classmethod
    def _sanitize_names(cls, val: Any) -> str:
        s = str(val or "").strip()
        # Strip ASCII control characters to prevent log/PDF/HTML control injection
        return "".join(ch for ch in s if ch >= " " or ch == "\t")

    @field_validator("baudrate", mode="before")
    @classmethod
    def _validate_baudrate(cls, val: Any) -> Literal["auto"] | int:
        if val is None or (isinstance(val, str) and val.strip().lower() in ("", "auto")):
            return "auto"
        try:
            baud = int(val)
        except (TypeError, ValueError) as exc:
            raise ValueError("Baud rate must be 'auto' or an integer between 9600 and 921600.") from exc
        if baud < 9600 or baud > 921600:
            raise ValueError("Baud rate must be between 9600 and 921600 (or 'auto').")
        return baud


def validate_drone_setup(setup: DroneSetupRequest) -> tuple[bool, str]:
    """Enforce valid firmware / board / drone_type / connection combinations."""
    rules = VALID_SETUP_MATRIX.get(setup.firmware)
    if rules is None:
        return False, f"Unsupported firmware '{setup.firmware}'."

    if setup.board not in rules["boards"]:
        allowed_b = ", ".join(BOARD_LABELS.get(b, b) for b in rules["boards"] if b != "stm32")
        return (
            False,
            f"{FIRMWARE_LABELS[setup.firmware]} is not valid on board '{BOARD_LABELS.get(setup.board, setup.board)}'. Allowed boards: {allowed_b}.",
        )

    allowed_dt = rules.get("drone_types", ALL_DRONE_TYPES)
    if setup.drone_type not in allowed_dt:
        allowed_dt_lbls = ", ".join(DRONE_TYPE_LABELS[d] for d in allowed_dt)
        return (
            False,
            f"{FIRMWARE_LABELS[setup.firmware]} does not support '{DRONE_TYPE_LABELS.get(setup.drone_type, setup.drone_type)}'. Allowed: {allowed_dt_lbls}.",
        )

    if setup.connection not in rules["connections"]:
        allowed_c = ", ".join(CONNECTION_LABELS[c] for c in rules["connections"])
        return (
            False,
            f"Connection '{CONNECTION_LABELS.get(setup.connection, setup.connection)}' is not allowed for {FIRMWARE_LABELS[setup.firmware]}. Allowed: {allowed_c}.",
        )

    if setup.connection == "wifi":
        if setup.firmware not in ("custom_serial", "custom_esp32", "simulator"):
            return False, "Wi-Fi connection is supported for Custom Serial (ESP32) only."
        if setup.firmware != "simulator" and setup.board not in WIFI_CAPABLE_BOARDS:
            return False, f"Board '{BOARD_LABELS.get(setup.board, setup.board)}' has no built-in Wi-Fi telemetry; use USB Serial or select ESP32 / ESP32-S3."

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
    company_name: str = ""
    drone_type: str = "quadcopter"
    other_rotor_count: int | None = None
    detected_firmware: str | None = None
    arm_state: str = "unknown"
    safety_status: str = "red"
    sample_mode: bool = False
    injected_fault: str = "None"
    mismatch_enabled: bool = False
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

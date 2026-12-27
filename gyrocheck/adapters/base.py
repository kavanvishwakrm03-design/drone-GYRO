"""Base adapter contracts, USB port auto-discovery, firmware mismatch check, and motorized rig interface stub."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Any

try:
    from serial.tools import list_ports
except ImportError:
    list_ports = None  # type: ignore[assignment]

from gyrocheck.models import CanonicalIMUSample, FIRMWARE_LABELS


@dataclass
class FirmwareProbeResult:
    """Result of connecting to a flight controller or simulator and probing its firmware."""

    connected: bool
    selected_firmware: str
    detected_firmware: str | None
    firmware_matched: bool
    blocked: bool
    protocol: str
    port_or_endpoint: str
    details: str
    errors: list[str] = field(default_factory=list)


def detect_firmware_mismatch(selected_firmware: str, detected_firmware: str | None) -> tuple[bool, str]:
    """Verify detected firmware matches user selection; return (is_match, message)."""
    if selected_firmware == "simulator":
        if detected_firmware and detected_firmware not in ("simulator", selected_firmware):
            sel_lbl = FIRMWARE_LABELS.get(selected_firmware, selected_firmware)
            det_lbl = FIRMWARE_LABELS.get(detected_firmware, detected_firmware)
            return False, f"Firmware mismatch: selected {sel_lbl}, but detected {det_lbl}. Testing blocked."
        return True, "Simulator firmware verified."

    if detected_firmware is None:
        return False, "Could not detect target firmware identity. Testing blocked for safety."

    # Allow custom_serial <-> custom_esp32 handshake equivalence
    custom_aliases = {"custom_serial", "custom_esp32"}
    if selected_firmware in custom_aliases and detected_firmware in custom_aliases:
        return True, f"Verified target firmware: {FIRMWARE_LABELS.get(selected_firmware, selected_firmware)}."

    if detected_firmware != selected_firmware:
        sel_lbl = FIRMWARE_LABELS.get(selected_firmware, selected_firmware)
        det_lbl = FIRMWARE_LABELS.get(detected_firmware, detected_firmware)
        return (
            False,
            f"Firmware mismatch: selected {sel_lbl}, but flight controller reported {det_lbl}. Testing blocked.",
        )

    return True, f"Verified target firmware: {FIRMWARE_LABELS.get(detected_firmware, detected_firmware)}."


def list_serial_ports() -> list[dict[str, str]]:
    """Auto-detect available USB/UART serial ports with friendly hardware descriptors."""
    if list_ports is None:
        return []
    ports = []
    for p in list_ports.comports():
        ports.append(
            {
                "device": p.device,
                "description": p.description or "Serial Device",
                "hwid": p.hwid or "",
                "manufacturer": p.manufacturer or "",
            }
        )
    return ports


class IMUAdapter(ABC):
    """
    Read-only telemetry adapter contract.

    Safety Invariant: Adapters MUST NEVER send arming, motor-test, or actuator commands.
    All adapters output CanonicalIMUSample in FRD coordinates (deg/s, m/s^2, deg).
    """

    protocol_name: str = "base"
    readonly: bool = True

    def __init__(self) -> None:
        self._connected: bool = False
        self.detected_firmware: str | None = None

    @property
    def is_connected(self) -> bool:
        return self._connected

    @abstractmethod
    def connect(self) -> FirmwareProbeResult:
        """Open transport, detect firmware, and validate read-only telemetry stream."""

    @abstractmethod
    def read_sample(self) -> CanonicalIMUSample | None:
        """Read next canonical IMU sample (FRD deg/s and m/s^2), or None if unavailable."""

    @abstractmethod
    def disconnect(self) -> None:
        """Cleanly close serial/network transport."""


# ---------------------------------------------------------------------------
# Future Motorized Rig Interface Stub (DO NOT IMPLEMENT / DO NOT DRIVE MOTORS)
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class MotorizedRigCommand:
    """Future interface descriptor for an external motorized gimbal/spin rig (stub only)."""

    target_roll_deg: float = 0.0
    target_pitch_deg: float = 0.0
    target_yaw_deg: float = 0.0
    target_rpm: float = 0.0
    emergency_stop: bool = True


@dataclass(frozen=True)
class MotorizedRigStatus:
    """Status snapshot for future motorized rig integration."""

    available: bool = False
    armed: bool = False
    safety_interlock_locked: bool = True
    message: str = "Motorized rig interface is a read-only stub; motor control is disabled."


class MotorizedRigInterface(ABC):
    """
    Reserved interface for future automated motorized test rig integration.

    By design, Drone GyroCheck AI remains strictly READ-ONLY with respect to
    drone motors and flight actuators. No concrete motor driver is implemented.
    """

    @abstractmethod
    def get_status(self) -> MotorizedRigStatus:
        """Return rig availability and safety interlock status."""

    @abstractmethod
    def move_to_pose(self, command: MotorizedRigCommand) -> MotorizedRigStatus:
        """Reserved hook for future external gimbal rig (not implemented)."""

    @abstractmethod
    def emergency_stop(self) -> MotorizedRigStatus:
        """Reserved hardware e-stop hook."""

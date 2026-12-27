"""Unified protocol adapters for Drone GyroCheck AI (one adapter per protocol)."""

from gyrocheck.adapters.base import (
    FirmwareProbeResult,
    IMUAdapter,
    MotorizedRigCommand,
    MotorizedRigInterface,
    MotorizedRigStatus,
    detect_firmware_mismatch,
    list_serial_ports,
)
from gyrocheck.adapters.betaflight import BetaflightMSPAdapter
from gyrocheck.adapters.esp32 import ESP32Adapter
from gyrocheck.adapters.mavlink import MAVLinkAdapter
from gyrocheck.adapters.simulator import SimulatorAdapter

__all__ = [
    "BetaflightMSPAdapter",
    "ESP32Adapter",
    "FirmwareProbeResult",
    "IMUAdapter",
    "MAVLinkAdapter",
    "MotorizedRigCommand",
    "MotorizedRigInterface",
    "MotorizedRigStatus",
    "SimulatorAdapter",
    "detect_firmware_mismatch",
    "list_serial_ports",
]

"""Stage 1 tests: setup constraints, firmware mismatch blocker, simulator faults, calibration, tilt, angle hold."""

from __future__ import annotations

import math

from gyrocheck.adapters import MotorizedRigStatus, SimulatorAdapter
from gyrocheck.config_loader import load_config
from gyrocheck.live_diagnostics import (
    AngleHoldTracker,
    CalibrationState,
    evaluate_calibration,
    evaluate_guided_tilt,
)
from gyrocheck.models import CanonicalIMUSample, DroneSetupRequest, validate_drone_setup


def test_valid_and_invalid_drone_setup_combinations() -> None:
    ok_ard, _ = validate_drone_setup(DroneSetupRequest(firmware="ardupilot", board="stm32", connection="usb"))
    assert ok_ard is True

    # Wi-Fi allowed ONLY for custom_esp32
    bad_wifi, msg = validate_drone_setup(DroneSetupRequest(firmware="betaflight", board="stm32", connection="wifi"))
    assert bad_wifi is False
    assert "wi-fi" in msg.lower() or "allowed" in msg.lower()

    bad_board, _ = validate_drone_setup(DroneSetupRequest(firmware="custom_esp32", board="stm32", connection="usb"))
    assert bad_board is False

    ok_esp_wifi, _ = validate_drone_setup(DroneSetupRequest(firmware="custom_esp32", board="esp32", connection="wifi"))
    assert ok_esp_wifi is True


def test_simulator_firmware_mismatch_blocks_testing() -> None:
    sim = SimulatorAdapter(selected_firmware="betaflight", simulated_firmware_override="ardupilot")
    probe = sim.connect()
    assert probe.connected is False
    assert probe.blocked is True
    assert probe.firmware_matched is False
    assert "mismatch" in probe.details.lower()


def test_calibration_pass_and_fault_detection() -> None:
    cfg = load_config()
    # Clean still & level samples
    still = [
        CanonicalIMUSample(
            time_s=i * 0.02,
            gx=0.2 + 0.05 * math.sin(i),
            gy=-0.1 + 0.05 * math.cos(i),
            gz=0.05,
            ax=0.05,
            ay=-0.04,
            az=-9.80665 + 0.02 * math.sin(i),
            roll_deg=0.0,
            pitch_deg=0.0,
            yaw_deg=0.0,
        )
        for i in range(40)
    ]
    cal = evaluate_calibration(still, cfg)
    assert cal.calibrated is True
    assert cal.gyro_outcome.status == "green"
    assert cal.accel_outcome.status == "green"

    # Frozen output -> red frozen on both
    frozen = [still[0] for _ in range(30)]
    cal_f = evaluate_calibration(frozen, cfg)
    assert cal_f.calibrated is False
    assert cal_f.gyro_outcome.status == "red"
    assert cal_f.gyro_outcome.reason == "frozen"
    assert cal_f.accel_outcome.status == "red"
    assert cal_f.accel_outcome.reason == "frozen"


def test_guided_tilt_separate_gyro_and_accel_results() -> None:
    cfg = load_config()
    cal = CalibrationState(calibrated=True)

    # Simulate smooth front tilt (nose down -> pitch decreases to -24 deg, gy < 0, ax < 0)
    front_samples = []
    for i in range(50):
        t = i * 0.02
        pitch = -24.0 * min(1.0, t / 0.8)
        gy = -30.0 if t < 0.8 else 0.0
        ax = 9.80665 * math.sin(math.radians(pitch))
        az = -9.80665 * math.cos(math.radians(pitch))
        front_samples.append(
            CanonicalIMUSample(
                time_s=t, gx=0.1, gy=gy + 0.1 * math.sin(i), gz=0.05,
                ax=ax, ay=0.02 * math.cos(i), az=az,
                roll_deg=0.0, pitch_deg=pitch, yaw_deg=0.0,
            )
        )
    g_out, a_out = evaluate_guided_tilt("front", front_samples, cal, cfg)
    assert g_out.status == "green"
    assert a_out.status == "green"

    # Inverted gyro direction only (wrong_direction on gyro, green on accel)
    inverted_gyro = [
        CanonicalIMUSample(
            time_s=s.time_s, gx=s.gx, gy=-s.gy, gz=s.gz,
            ax=s.ax, ay=s.ay, az=s.az,
            roll_deg=s.roll_deg, pitch_deg=s.pitch_deg, yaw_deg=s.yaw_deg,
        )
        for s in front_samples
    ]
    g_bad, a_ok = evaluate_guided_tilt("front", inverted_gyro, cal, cfg)
    assert g_bad.status == "red"
    assert g_bad.reason == "wrong_direction"
    assert a_ok.status == "green"

    # Partial / small unclear tilt (~6 deg < 12 deg required) -> grey
    partial = []
    for i in range(40):
        t = i * 0.02
        pitch = -6.0 * min(1.0, t / 0.4)
        gy = -15.0 if t < 0.4 else 0.0
        ax = 9.80665 * math.sin(math.radians(pitch))
        az = -9.80665 * math.cos(math.radians(pitch))
        partial.append(
            CanonicalIMUSample(
                time_s=t, gx=0.05 * math.sin(i), gy=gy, gz=0.02,
                ax=ax, ay=0.02 * math.cos(i), az=az,
                roll_deg=0.0, pitch_deg=pitch, yaw_deg=0.0,
            )
        )
    g_unclear, a_unclear = evaluate_guided_tilt("front", partial, cal, cfg)
    assert g_unclear.status == "grey"
    assert g_unclear.reason == "unclear"
    assert a_unclear.status == "grey"


def test_angle_hold_test_relative_yaw_and_two_second_hold() -> None:
    cfg = load_config()
    cal = CalibrationState(calibrated=True)
    # Start yaw at +150 deg; target +45 deg relative => absolute yaw wraps to -165 deg!
    start = CanonicalIMUSample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.80665, 0.0, 0.0, 150.0)
    tracker = AngleHoldTracker(
        axis="yaw", target_deg=45.0, tolerance_deg=3.0, hold_seconds=2.0,
        calibration=cal, start_sample=start, config=cfg,
    )

    last_status = None
    for step in range(1, 130):
        t = step * 0.02
        # Reach +45 deg relative (150 + 45 = 195 -> wrapped -165 deg) within 0.2s, hold for 2.4s
        rel = 45.0 if t >= 0.2 else 45.0 * (t / 0.2)
        gz_rate = (45.0 / 0.2) if t <= 0.2 else 0.05
        abs_yaw = ((150.0 + rel + 180.0) % 360.0) - 180.0
        s = CanonicalIMUSample(
            t, 0.05 * math.sin(step), 0.05 * math.cos(step), gz_rate,
            0.01, -0.01, -9.80665, 0.0, 0.0, abs_yaw,
        )
        last_status = tracker.update(s)

    assert last_status is not None
    assert last_status["gyro_passed"] is True
    assert last_status["accel_observable"] is False
    assert last_status["accel_measured_deg"] is None
    assert abs(last_status["gyro_measured_deg"] - 45.0) < 0.8
    g_out, a_out = tracker.evaluate_outcomes(in_progress=False)
    assert g_out.status == "green"
    assert "N/A" in a_out.message


def test_tc04_gyro_drift_bugs_regression() -> None:
    """Regression covering TC-04 bugs: normalized Euler angles, RED/FAIL Angle Hold, Yaw N/A, fault/mismatch PDF."""
    from gyrocheck.reporting import generate_live_pdf_report

    cfg = load_config()
    sim = SimulatorAdapter(selected_firmware="ardupilot")
    assert sim.connect().connected is True
    sim.set_fault("drift")
    for _ in range(1200):
        s = sim.read_sample()
        assert s is not None
        assert -180.0 <= s.roll_deg <= 180.0
        assert -90.0 <= s.pitch_deg <= 90.0
        assert -180.0 <= s.yaw_deg <= 180.0

    # Calibration reset zeros orientation
    sim.reset_orientation()
    sim.set_fault("none")
    s0 = sim.read_sample()
    assert s0 is not None and abs(s0.roll_deg) < 1.0 and abs(s0.pitch_deg) < 1.0 and abs(s0.yaw_deg) < 1.0

    # Angle Hold under Gyro Drift locks RED/FAIL after 2.0s (never GREY) with Accel N/A on Yaw
    cal = CalibrationState(calibrated=True)
    start = CanonicalIMUSample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0)
    tracker = AngleHoldTracker("yaw", target_deg=0.0, tolerance_deg=3.0, hold_seconds=2.0, calibration=cal, start_sample=start, config=cfg)
    snap = None
    for k in range(1, 110):
        snap = tracker.update(
            CanonicalIMUSample(
                k * 0.02, 0.02 * math.sin(k), 0.02 * math.cos(k), 35.0 + 0.1 * math.sin(k),
                0.02 * math.sin(k), 0.02 * math.cos(k), -9.80665 + 0.01 * math.sin(k),
                0.0, 0.0, 0.0,
            )
        )
    assert snap is not None
    assert snap["completed"] is True
    assert snap["gyro_outcome"]["status"] == "red"
    assert snap["accel_measured_deg"] is None
    assert "N/A" in snap["accel_outcome"]["message"]

    # PDF generation with all 7 guided steps + fault/mismatch metadata succeeds cleanly
    summary = {
        "drone_name": "test-drift-04",
        "firmware": "simulator",
        "board": "stm32_f4",
        "connection": "simulator",
        "injected_fault": "Gyro Drift",
        "mismatch_enabled": False,
        "calibration_gyro": {"status": "green", "message": "Still gyro calibration passed."},
        "calibration_accel": {"status": "green", "message": "Level accel calibration passed."},
        "guided_tilt_results": {
            k: {
                "gyro": {"status": "green", "message": f"{k} gyro ok"},
                "accelerometer": {"status": "green", "message": f"{k} accel ok"},
            }
            for k in ("hover", "front", "back", "left", "right", "cw", "ccw")
        },
        "angle_test_results": [
            {
                "axis": "yaw",
                "target_deg": 0,
                "tolerance_deg": 3,
                "captured_at": "12:00:00",
                "gyro_measured_deg": snap["gyro_measured_deg"],
                "accel_measured_deg": None,
                "gyro_outcome": snap["gyro_outcome"],
                "accel_outcome": snap["accel_outcome"],
            }
        ],
    }
    pdf_bytes = generate_live_pdf_report(summary, samples=[s0.to_dict() for _ in range(10)])
    assert pdf_bytes.startswith(b"%PDF-")
    assert len(pdf_bytes) > 2000


def test_global_angle_hold_shortest_arc_and_cross_sample_pdfs() -> None:
    """Global checks: ±180° shortest-arc tolerance, baseline/fault/mismatch metadata, and long CSV+Live PDF."""
    from gyrocheck.pipeline import analyze_imu_dataframe
    from gyrocheck.reporting import generate_live_pdf_report, generate_pdf_report
    from gyrocheck.sample_data import generate_sample_data

    cfg = load_config()
    cal = CalibrationState(calibrated=True)

    # 1. Shortest-arc wraparound near ±180°: target=+179°, rotate to -179° (error=2° <= 3° tolerance => PASS)
    start = CanonicalIMUSample(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -9.80665, 0.0, 0.0, 0.0)
    tracker = AngleHoldTracker("yaw", target_deg=179.0, tolerance_deg=3.0, hold_seconds=2.0, calibration=cal, start_sample=start, config=cfg)
    snap = None
    for k in range(1, 120):
        t = k * 0.02
        # Rotate +181 deg in 0.2s (wraps to -179 deg), then hold steady
        gz = (181.0 / 0.2) if t <= 0.2 else 0.05 * math.sin(k)
        snap = tracker.update(
            CanonicalIMUSample(t, 0.02 * math.sin(k), 0.02 * math.cos(k), gz, 0.02 * math.sin(k), 0.02 * math.cos(k), -9.80665, 0.0, 0.0, 0.0)
        )
    assert snap is not None
    assert snap["gyro_passed"] is True
    assert snap["gyro_outcome"]["status"] == "green"
    assert snap["accel_measured_deg"] is None

    # 2. Frozen fault + Mismatch=On + Armed metadata renders cleanly in Live PDF
    frozen_pdf = generate_live_pdf_report(
        {
            "drone_name": "safety-check-unit",
            "firmware": "px4",
            "board": "stm32_h7",
            "connection": "usb",
            "arm_state": "armed",
            "safety_status": "red",
            "injected_fault": "Frozen Output",
            "mismatch_enabled": True,
            "guided_tilt_results": {},
            "angle_test_results": [],
        },
        samples=[],
    )
    assert frozen_pdf.startswith(b"%PDF-")

    # 3. Long unified PDF (all 7 guided tilts + populated CSV spectral charts) paginates cleanly
    sample = generate_sample_data("healthy", fs_hz=1000.0, duration_s=4.0, rpm=6000.0, blade_count=3)
    val, report = analyze_imu_dataframe(sample.df, rpm=6000.0, blade_count=3, config=cfg)
    assert val.is_valid and report is not None
    full_pdf = generate_pdf_report(
        report,
        dataset_label="Healthy Hover",
        drone_name="baseline-quad",
        live_summary={
            "drone_name": "baseline-quad",
            "arm_state": "disarmed",
            "injected_fault": "None",
            "mismatch_enabled": False,
            "guided_tilt_results": {
                k: {
                    "gyro": {"status": "green", "message": f"{k} gyro passed cleanly"},
                    "accelerometer": {"status": "green", "message": f"{k} accel passed cleanly"},
                }
                for k in ("hover", "front", "back", "left", "right", "cw", "ccw")
            },
        },
    )
    assert full_pdf.startswith(b"%PDF-")
    assert len(full_pdf) > 20000


def test_motorized_rig_stub_is_readonly_and_disarmed() -> None:
    rig = MotorizedRigStatus()
    assert rig.available is False
    assert rig.armed is False
    assert rig.safety_interlock_locked is True


def test_expanded_setup_matrix_airframes_boards_baud_and_simulator_arm_state() -> None:
    # Working combinations across all firmwares and boards
    ok_cases = [
        ("ardupilot", "stm32_h7", "vtol_quadplane", "usb", "auto"),
        ("px4", "stm32_f7", "tiltrotor", "usb", 921600),
        ("betaflight", "stm32_g4", "hexacopter", "usb", 230400),
        ("inav", "stm32_f4", "fixed_wing", "usb", 115200),
        ("custom_serial", "esp32_s3", "tricopter", "wifi", "auto"),
        ("custom_serial", "rp2040", "tailsitter", "usb", 9600),
        ("custom_serial", "teensy", "x8", "usb", 500000),
        ("custom_serial", "arduino", "y6", "usb", 57600),
    ]
    for fw, bd, dt, conn, baud in ok_cases:
        ok, msg = validate_drone_setup(
            DroneSetupRequest(
                company_name="AeroTest",
                drone_name="UnitAirframe",
                firmware=fw,
                board=bd,
                drone_type=dt,
                connection=conn,
                baudrate=baud,
            )
        )
        assert ok is True, f"Expected valid for {(fw, bd, dt, conn, baud)}: {msg}"

    # Invalid combinations rejected
    assert validate_drone_setup(DroneSetupRequest(firmware="betaflight", board="stm32_f4", drone_type="vtol_quadplane", connection="usb"))[0] is False
    assert validate_drone_setup(DroneSetupRequest(firmware="inav", board="stm32_g4", drone_type="quadcopter", connection="usb"))[0] is False
    assert validate_drone_setup(DroneSetupRequest(firmware="inav", board="stm32_f4", drone_type="helicopter", connection="usb"))[0] is False
    assert validate_drone_setup(DroneSetupRequest(firmware="custom_serial", board="rp2040", drone_type="quadcopter", connection="wifi"))[0] is False
    assert validate_drone_setup(DroneSetupRequest(firmware="custom_serial", board="stm32_f4", drone_type="quadcopter", connection="usb"))[0] is False

    # Baud range check (only 'auto' or 9600..921600)
    import pytest
    with pytest.raises(Exception):
        DroneSetupRequest(baudrate=4800)
    with pytest.raises(Exception):
        DroneSetupRequest(baudrate=1500000)

    # Simulator read-only arm_state propagation
    sim = SimulatorAdapter(selected_firmware="ardupilot")
    assert sim.connect().connected is True
    assert sim.read_sample().arm_state == "disarmed"
    sim.set_arm_mode("armed")
    assert sim.read_sample().arm_state == "armed"
    sim.set_arm_mode("unknown")
    assert sim.read_sample().arm_state == "unknown"

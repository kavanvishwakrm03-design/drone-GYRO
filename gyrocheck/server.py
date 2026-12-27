"""FastAPI + WebSocket backend for Drone GyroCheck AI (http://localhost:8501)."""

from __future__ import annotations

import asyncio
from collections import deque
from contextlib import asynccontextmanager
from dataclasses import asdict
import io
import json
from pathlib import Path
import time
from typing import Any

from fastapi import FastAPI, File, Form, HTTPException, UploadFile, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, HTMLResponse, Response
from fastapi.staticfiles import StaticFiles
import numpy as np
import pandas as pd
from pydantic import BaseModel, Field
import yaml

from gyrocheck.adapters import (
    BetaflightMSPAdapter,
    ESP32Adapter,
    IMUAdapter,
    MAVLinkAdapter,
    MotorizedRigStatus,
    SimulatorAdapter,
    list_serial_ports,
)
from gyrocheck.config_loader import DEFAULT_CONFIG_PATH, PROJECT_ROOT, load_config, save_config
from gyrocheck.diagnostics import DiagnosticReportData
from gyrocheck.live_diagnostics import (
    AngleHoldTracker,
    AxisChoice,
    CalibrationState,
    TiltDirection,
    evaluate_calibration,
    evaluate_guided_tilt,
)
from gyrocheck.models import (
    BOARD_LABELS,
    CONNECTION_LABELS,
    CanonicalIMUSample,
    DroneSetupRequest,
    FIRMWARE_LABELS,
    LiveSessionSummary,
    VALID_SETUP_MATRIX,
    validate_drone_setup,
)
from gyrocheck.pipeline import analyze_imu_dataframe
from gyrocheck.reporting import (
    DISCLAIMER_TEXT,
    build_report_filename,
    generate_live_pdf_report,
    generate_pdf_report,
)
from gyrocheck.sample_data import (
    SCENARIO_DESCRIPTIONS,
    SCENARIO_LABELS,
    generate_hand_tilt_sample,
    generate_sample_data,
)
from gyrocheck.validation import AXIS_COLUMNS

WEB_DIR = PROJECT_ROOT / "web"
PROFILE_PATH = PROJECT_ROOT / "config" / "drone_profile.json"
FIRMWARE_DIR = PROJECT_ROOT / "firmware" / "esp32_mpu6050"


class SimControlRequest(BaseModel):
    motion_mode: str | None = None
    fault_mode: str | None = None
    target_roll_deg: float = 0.0
    target_pitch_deg: float = 0.0
    target_yaw_deg: float = 0.0


class GuidedTiltRequest(BaseModel):
    direction: TiltDirection
    duration_s: float = Field(default=2.2, ge=0.5, le=10.0)


class AngleTestStartRequest(BaseModel):
    axis: AxisChoice
    target_deg: float = Field(ge=-180.0, le=180.0)
    tolerance_deg: float | None = Field(default=None, ge=0.5, le=30.0)
    hold_seconds: float | None = Field(default=None, ge=0.5, le=10.0)


class AppRuntimeState:
    """In-process telemetry buffer, active adapter, and session diagnostic state."""

    def __init__(self) -> None:
        self.setup = self._load_profile()
        self.adapter: IMUAdapter | None = None
        self.mode: str = "simulator"  # "live" or "simulator"
        self.connected: bool = False
        self.firmware_blocked_msg: str | None = None
        self.detected_firmware: str | None = None

        self.sample_buffer: deque[CanonicalIMUSample] = deque(maxlen=4000)
        self.last_sample_wall_t: float = 0.0
        self.disconnect_notified: bool = False

        self.calibration = CalibrationState()
        self.live_summary = LiveSessionSummary(
            drone_name=self.setup.drone_name,
            firmware=self.setup.firmware,
            board=self.setup.board,
            connection=self.setup.connection,
        )
        self.guided_capture_active: bool = False
        self.guided_capture_samples: list[CanonicalIMUSample] = []
        self.angle_tracker: AngleHoldTracker | None = None

        self.last_csv_report: DiagnosticReportData | None = None
        self.last_csv_label: str = ""
        self.last_csv_drone_name: str = self.setup.drone_name

    def _load_profile(self) -> DroneSetupRequest:
        if PROFILE_PATH.exists():
            try:
                data = json.loads(PROFILE_PATH.read_text(encoding="utf-8"))
                return DroneSetupRequest(**data)
            except Exception:
                pass
        return DroneSetupRequest()

    def save_profile(self, setup: DroneSetupRequest) -> None:
        self.setup = setup
        PROFILE_PATH.parent.mkdir(parents=True, exist_ok=True)
        PROFILE_PATH.write_text(setup.model_dump_json(indent=2), encoding="utf-8")

    def reset_live_session(self) -> None:
        self.sample_buffer.clear()
        self.calibration = CalibrationState()
        self.guided_capture_active = False
        self.guided_capture_samples.clear()
        self.angle_tracker = None
        self.disconnect_notified = False
        self.live_summary = LiveSessionSummary(
            drone_name=self.setup.drone_name,
            firmware=self.setup.firmware,
            board=self.setup.board,
            connection=self.setup.connection,
            detected_firmware=self.detected_firmware,
        )


state = AppRuntimeState()


@asynccontextmanager
async def lifespan(_app: FastAPI):
    yield
    if state.adapter is not None:
        state.adapter.disconnect()
        state.adapter = None


app = FastAPI(title="Drone GyroCheck AI", version="2.0.0", lifespan=lifespan)

if WEB_DIR.exists():
    app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")


@app.get("/", response_class=HTMLResponse)
def index() -> FileResponse:
    return FileResponse(WEB_DIR / "index.html")


@app.get("/api/health")
def health() -> dict[str, Any]:
    rig = MotorizedRigStatus()
    return {
        "status": "ok",
        "safety_mode": "READ-ONLY (Never arms or drives motors)",
        "motorized_rig_stub": asdict(rig),
        "connected": state.connected,
        "mode": state.mode,
        "disclaimer": DISCLAIMER_TEXT,
    }


@app.get("/api/ports")
def api_ports() -> dict[str, Any]:
    return {"ports": list_serial_ports()}


@app.get("/api/setup")
def api_get_setup() -> dict[str, Any]:
    return {
        "setup": state.setup.model_dump(),
        "valid_matrix": VALID_SETUP_MATRIX,
        "labels": {
            "firmware": FIRMWARE_LABELS,
            "board": BOARD_LABELS,
            "connection": CONNECTION_LABELS,
        },
        "ports": list_serial_ports(),
    }


@app.post("/api/setup")
def api_save_setup(setup: DroneSetupRequest) -> dict[str, Any]:
    ok, msg = validate_drone_setup(setup)
    if not ok:
        raise HTTPException(status_code=400, detail=msg)
    state.save_profile(setup)
    state.live_summary.drone_name = setup.drone_name
    return {"ok": True, "message": msg, "setup": setup.model_dump()}


@app.get("/api/config")
def api_get_config() -> dict[str, Any]:
    cfg = load_config(DEFAULT_CONFIG_PATH)
    raw_yaml = DEFAULT_CONFIG_PATH.read_text(encoding="utf-8")
    return {"config": cfg, "yaml_text": raw_yaml}


class ConfigUpdateRequest(BaseModel):
    yaml_text: str


@app.post("/api/config")
def api_update_config(req: ConfigUpdateRequest) -> dict[str, Any]:
    try:
        parsed = yaml.safe_load(req.yaml_text)
        if not isinstance(parsed, dict):
            raise ValueError("Config YAML must be a mapping.")
        save_config(parsed, DEFAULT_CONFIG_PATH)
        cfg = load_config(DEFAULT_CONFIG_PATH)
        return {"ok": True, "config": cfg}
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"Invalid YAML configuration: {exc}")


@app.get("/api/esp32/firmware")
def api_esp32_firmware() -> dict[str, str]:
    ino_path = FIRMWARE_DIR / "esp32_mpu6050.ino"
    wiring_path = FIRMWARE_DIR / "WIRING.md"
    return {
        "sketch": ino_path.read_text(encoding="utf-8") if ino_path.exists() else "",
        "wiring_md": wiring_path.read_text(encoding="utf-8") if wiring_path.exists() else "",
    }


class LiveConnectRequest(BaseModel):
    mode: str = "simulator"  # "simulator" or "live"
    setup: DroneSetupRequest | None = None


@app.post("/api/live/connect")
def api_live_connect(req: LiveConnectRequest) -> dict[str, Any]:
    if state.adapter is not None:
        state.adapter.disconnect()
        state.adapter = None

    setup = req.setup if req.setup is not None else state.setup
    if req.mode != "simulator":
        ok, msg = validate_drone_setup(setup)
        if not ok:
            raise HTTPException(status_code=400, detail=msg)
        state.save_profile(setup)
    else:
        state.save_profile(setup)

    state.mode = "simulator" if req.mode == "simulator" else "live"

    if state.mode == "simulator":
        adapter: IMUAdapter = SimulatorAdapter(
            selected_firmware=setup.firmware,
            simulated_firmware_override=setup.simulated_firmware_override,
            rate_hz=50.0,
        )
    elif setup.firmware == "betaflight":
        adapter = BetaflightMSPAdapter(
            port=setup.port,
            baudrate=setup.baudrate,
            selected_firmware="betaflight",
        )
    elif setup.firmware in ("ardupilot", "px4"):
        adapter = MAVLinkAdapter(
            port=setup.port,
            baudrate=setup.baudrate,
            selected_firmware=setup.firmware,
        )
    elif setup.firmware == "custom_esp32":
        adapter = ESP32Adapter(
            connection_type=setup.connection,
            port=setup.port,
            baudrate=setup.baudrate,
            wifi_host=setup.wifi_host,
            wifi_port=setup.wifi_port,
            selected_firmware="custom_esp32",
        )
    else:
        raise HTTPException(status_code=400, detail=f"Unsupported firmware '{setup.firmware}'.")

    probe = adapter.connect()
    state.detected_firmware = probe.detected_firmware
    if not probe.connected or probe.blocked:
        state.connected = False
        state.firmware_blocked_msg = probe.details
        return {
            "connected": False,
            "blocked": True,
            "probe": asdict(probe),
        }

    state.adapter = adapter
    state.connected = True
    state.firmware_blocked_msg = None
    state.last_sample_wall_t = time.monotonic()
    state.reset_live_session()
    return {
        "connected": True,
        "blocked": False,
        "probe": asdict(probe),
        "safety_mode": "READ-ONLY (Arming & Motor Control Disabled)",
    }


@app.post("/api/live/disconnect")
def api_live_disconnect() -> dict[str, Any]:
    if state.adapter is not None:
        state.adapter.disconnect()
        state.adapter = None
    state.connected = False
    return {"connected": False}


@app.post("/api/live/sim-control")
def api_sim_control(req: SimControlRequest) -> dict[str, Any]:
    if not isinstance(state.adapter, SimulatorAdapter):
        raise HTTPException(status_code=400, detail="Simulator controls are only active in Simulator mode.")
    if req.motion_mode is not None:
        state.adapter.set_motion(
            req.motion_mode,  # type: ignore[arg-type]
            target_roll_deg=req.target_roll_deg,
            target_pitch_deg=req.target_pitch_deg,
            target_yaw_deg=req.target_yaw_deg,
        )
    if req.fault_mode is not None:
        state.adapter.set_fault(req.fault_mode)  # type: ignore[arg-type]
        if req.fault_mode != "disconnect":
            state.last_sample_wall_t = time.monotonic()
            state.disconnect_notified = False
    return {"ok": True}


def _collect_samples_blocking(duration_s: float) -> list[CanonicalIMUSample]:
    """Collect fresh samples from active adapter for calibration or guided tilt."""
    if not state.connected or state.adapter is None:
        return []
    collected: list[CanonicalIMUSample] = []
    start = time.monotonic()
    while time.monotonic() - start < duration_s:
        s = state.adapter.read_sample()
        if s is not None:
            collected.append(s)
            state.sample_buffer.append(s)
            state.last_sample_wall_t = time.monotonic()
        time.sleep(0.02)
    return collected


@app.post("/api/live/calibrate")
async def api_live_calibrate() -> dict[str, Any]:
    if not state.connected or state.adapter is None:
        raise HTTPException(status_code=400, detail="Connect to Simulator or Drone IMU first.")
    cfg = load_config(DEFAULT_CONFIG_PATH)
    dur = min(2.5, float(cfg["live_test"]["calibration_duration_s"]))

    # Use recent stationary samples or actively collect fresh window if buffer is small
    recent = list(state.sample_buffer)[-45:]
    if len(recent) < 25:
        recent = await asyncio.to_thread(_collect_samples_blocking, dur)

    cal = evaluate_calibration(recent, cfg)
    state.calibration = cal
    state.live_summary.calibrated = cal.calibrated
    state.live_summary.calibration_gyro = cal.gyro_outcome
    state.live_summary.calibration_accel = cal.accel_outcome
    state.live_summary.calibration_gyro_bias_dps = [round(float(x), 3) for x in cal.gyro_bias_dps]
    state.live_summary.calibration_accel_offset_deg = [
        round(cal.accel_roll_offset_deg, 2),
        round(cal.accel_pitch_offset_deg, 2),
    ]
    return {
        "calibrated": cal.calibrated,
        "gyro": cal.gyro_outcome.to_dict() if cal.gyro_outcome else None,
        "accelerometer": cal.accel_outcome.to_dict() if cal.accel_outcome else None,
        "gyro_bias_dps": state.live_summary.calibration_gyro_bias_dps,
        "accel_offset_deg": state.live_summary.calibration_accel_offset_deg,
    }


@app.post("/api/live/guided-tilt/start")
def api_guided_tilt_start(direction: TiltDirection) -> dict[str, Any]:
    if not state.connected or state.adapter is None:
        raise HTTPException(status_code=400, detail="Connect to Simulator or Drone IMU first.")
    state.guided_capture_samples.clear()
    state.guided_capture_active = True
    if isinstance(state.adapter, SimulatorAdapter):
        state.adapter.set_motion(f"guided_{direction}")  # type: ignore[arg-type]
    return {"ok": True, "direction": direction}


@app.post("/api/live/guided-tilt/evaluate")
def api_guided_tilt_evaluate(req: GuidedTiltRequest) -> dict[str, Any]:
    if not state.connected or state.adapter is None:
        raise HTTPException(status_code=400, detail="Connect to Simulator or Drone IMU first.")
    cfg = load_config(DEFAULT_CONFIG_PATH)
    state.guided_capture_active = False
    samples = list(state.guided_capture_samples)
    if len(samples) < 12:
        samples = list(state.sample_buffer)[-60:]

    g_out, a_out = evaluate_guided_tilt(req.direction, samples, state.calibration, cfg)
    result = {
        "direction": req.direction,
        "gyro": g_out.to_dict(),
        "accelerometer": a_out.to_dict(),
    }
    state.live_summary.guided_tilt_results[req.direction] = result
    if isinstance(state.adapter, SimulatorAdapter):
        state.adapter.set_motion("still")
    return result


@app.post("/api/live/angle-test/start")
def api_angle_test_start(req: AngleTestStartRequest) -> dict[str, Any]:
    if not state.connected or state.adapter is None:
        raise HTTPException(status_code=400, detail="Connect to Simulator or Drone IMU first.")
    cfg = load_config(DEFAULT_CONFIG_PATH)
    tol = float(req.tolerance_deg) if req.tolerance_deg is not None else float(cfg["live_test"]["angle_tolerance_deg"])
    hold = float(req.hold_seconds) if req.hold_seconds is not None else float(cfg["live_test"]["angle_hold_seconds"])

    start_sample = state.sample_buffer[-1] if state.sample_buffer else state.adapter.read_sample()
    if start_sample is None:
        raise HTTPException(status_code=503, detail="No telemetry sample available to start angle test.")

    state.angle_tracker = AngleHoldTracker(
        axis=req.axis,
        target_deg=req.target_deg,
        tolerance_deg=tol,
        hold_seconds=hold,
        calibration=state.calibration,
        start_sample=start_sample,
        config=cfg,
    )
    return {
        "ok": True,
        "axis": req.axis,
        "target_deg": req.target_deg,
        "tolerance_deg": tol,
        "hold_seconds": hold,
        "start_yaw_deg": round(start_sample.yaw_deg, 2),
    }


@app.post("/api/live/angle-test/finish")
def api_angle_test_finish() -> dict[str, Any]:
    if state.angle_tracker is None:
        raise HTTPException(status_code=400, detail="No active angle test.")
    g_out, a_out = state.angle_tracker.evaluate_outcomes(in_progress=False)
    res = {
        "axis": state.angle_tracker.axis,
        "target_deg": state.angle_tracker.target_deg,
        "tolerance_deg": state.angle_tracker.tolerance_deg,
        "hold_seconds": state.angle_tracker.hold_seconds,
        "gyro_measured_deg": round(state.angle_tracker.gyro_rel_deg, 2),
        "accel_measured_deg": round(
            state.angle_tracker.samples[-1].roll_deg if state.angle_tracker.axis == "roll" else state.angle_tracker.samples[-1].pitch_deg,
            2,
        ),
        "gyro_passed": state.angle_tracker.gyro_passed,
        "accel_passed": state.angle_tracker.accel_passed,
        "gyro_outcome": g_out.to_dict(),
        "accel_outcome": a_out.to_dict(),
    }
    state.live_summary.angle_test_results.append(res)
    state.angle_tracker = None
    return res


@app.post("/api/live/report/pdf")
def api_live_pdf_report(drone_name: str | None = None) -> Response:
    summary = state.live_summary.to_dict()
    if drone_name:
        summary["drone_name"] = drone_name
    samples_dicts = [s.to_dict() for s in list(state.sample_buffer)[-400:]]
    pdf_bytes = generate_live_pdf_report(summary, samples=samples_dicts)
    filename = build_report_filename(summary["drone_name"], "live")
    return Response(
        content=pdf_bytes,
        media_type="application/pdf",
        headers={"Content-Disposition": f'attachment; filename="{filename}"'},
    )


@app.websocket("/ws/live")
async def websocket_live(websocket: WebSocket) -> None:
    await websocket.accept()
    cfg = load_config(DEFAULT_CONFIG_PATH)
    disconnect_timeout = float(cfg["live_test"]["disconnect_timeout_s"])

    try:
        while True:
            if state.connected and state.adapter is not None:
                sample = state.adapter.read_sample()
                now = time.monotonic()
                if sample is not None:
                    state.last_sample_wall_t = now
                    state.disconnect_notified = False
                    state.sample_buffer.append(sample)
                    if state.guided_capture_active:
                        state.guided_capture_samples.append(sample)

                    angle_status = None
                    if state.angle_tracker is not None:
                        angle_status = state.angle_tracker.update(sample)

                    payload = {
                        "type": "telemetry",
                        "sample": sample.to_dict(),
                        "angle_test": angle_status,
                        "calibrated": state.calibration.calibrated,
                        "gyro_bias_dps": [round(float(x), 3) for x in state.calibration.gyro_bias_dps],
                    }
                    await websocket.send_json(payload)
                else:
                    elapsed = now - state.last_sample_wall_t
                    if elapsed >= disconnect_timeout and not state.disconnect_notified:
                        state.disconnect_notified = True
                        await websocket.send_json(
                            {
                                "type": "disconnect_warning",
                                "message": f"DISCONNECT WARNING: No telemetry packets received for {elapsed:.1f}s!",
                            }
                        )
            else:
                await websocket.send_json({"type": "idle", "connected": False})

            await asyncio.sleep(0.025)
    except WebSocketDisconnect:
        return


# ---------------------------------------------------------------------------
# Stage 2: CSV Analysis & PDF Reporting Endpoints
# ---------------------------------------------------------------------------


def _downsample_series(x: np.ndarray, y: np.ndarray, max_points: int = 800) -> tuple[list[float], list[float]]:
    if len(x) <= max_points:
        return [round(float(v), 5) for v in x], [round(float(v), 5) for v in y]
    idx = np.linspace(0, len(x) - 1, max_points, dtype=int)
    return [round(float(x[i]), 5) for i in idx], [round(float(y[i]), 5) for i in idx]


def _serialize_csv_report(report: DiagnosticReportData, dataset_label: str) -> dict[str, Any]:
    proc = report.processed
    mech = report.mechanical
    val = report.validation

    t_ds, _ = _downsample_series(proc.time_s, proc.time_s, 600)
    idx = np.linspace(0, len(proc.time_s) - 1, min(len(proc.time_s), 600), dtype=int)

    time_series = {
        "time_s": [round(float(proc.time_s[i]), 4) for i in idx],
        "conditioned": {
            col: [round(float(proc.conditioned_signals[col][i]), 4) for i in idx]
            for col in AXIS_COLUMNS
        },
        "raw": {
            col: [round(float(proc.raw_signals[col][i]), 4) for i in idx]
            for col in AXIS_COLUMNS
        },
    }

    axes_metrics = []
    spectra = {}
    spectrograms = {}
    for col in AXIS_COLUMNS:
        ax = proc.axes[col]
        axes_metrics.append(
            {
                "axis": ax.axis,
                "sensor_group": ax.sensor_group,
                "unit": ax.unit,
                "raw_mean": round(ax.raw_mean, 3),
                "rms": round(ax.rms, 3),
                "peak": round(ax.peak, 3),
                "crest_factor": round(ax.crest_factor, 3),
                "kurtosis": round(ax.kurtosis, 3),
                "spectral_flatness": round(ax.spectral_flatness, 3),
                "dominant_freq_hz": round(ax.dominant_freq_hz, 2),
            }
        )
        f_fft, a_fft = _downsample_series(ax.fft_freqs_hz, ax.fft_amplitudes, 500)
        f_psd, v_psd = _downsample_series(ax.psd_freqs_hz, ax.psd_values, 400)
        spectra[col] = {"fft_f": f_fft, "fft_a": a_fft, "psd_f": f_psd, "psd_v": v_psd}

        # Downsample spectrogram matrix cleanly for browser heatmap
        step_t = max(1, len(ax.spec_times_s) // 60)
        step_f = max(1, len(ax.spec_freqs_hz) // 60)
        spectrograms[col] = {
            "times_s": [round(float(v), 3) for v in ax.spec_times_s[::step_t]],
            "freqs_hz": [round(float(v), 2) for v in ax.spec_freqs_hz[::step_f]],
            "power_db": [
                [round(float(val_db), 2) for val_db in row[::step_t]]
                for row in ax.spec_power_db[::step_f]
            ],
        }

    return {
        "dataset_label": dataset_label,
        "verdict": report.verdict,
        "confidence_pct": report.confidence_pct,
        "confidence_label": report.confidence_label,
        "combined_score": round(report.combined_score, 3),
        "rules_score": round(report.rules_score, 3),
        "ai_score": round(report.ai_score, 3),
        "verdict_rationale": report.verdict_rationale,
        "is_hand_tilt": report.is_hand_tilt,
        "hand_tilt_notice": report.hand_tilt_notice,
        "disclaimer": DISCLAIMER_TEXT,
        "validation": {
            "fs_hz": round(val.fs_hz, 2),
            "nyquist_hz": round(proc.nyquist_hz, 2),
            "duration_s": round(val.duration_s, 2),
            "n_samples": val.n_samples,
            "data_quality": val.data_quality,
            "data_quality_score": round(val.data_quality_score, 3),
            "num_gaps": val.num_gaps,
            "max_gap_s": round(val.max_gap_s, 4),
            "gap_fraction": round(val.gap_fraction, 4),
            "jitter_cv": round(val.jitter_cv, 4),
            "unit_checks": val.unit_checks,
            "warnings": val.warnings,
        },
        "mechanical": {
            "rpm": mech.rpm,
            "blade_count": mech.blade_count,
            "rotor_freq_hz": mech.rotor_freq_hz,
            "rotor_2x_hz": mech.rotor_2x_hz,
            "bpf_hz": mech.bpf_hz,
            "rotor_resolvable": mech.rotor_resolvable,
            "bpf_resolvable": mech.bpf_resolvable,
            "rotor_1x_ratio_accel": mech.rotor_1x_ratio_accel,
            "rotor_1x_ratio_gyro": mech.rotor_1x_ratio_gyro,
            "sub_rotor_ratio": max(mech.sub_rotor_ratio_accel, mech.sub_rotor_ratio_gyro),
            "high_freq_ratio": max(mech.high_freq_ratio_accel, mech.high_freq_ratio_gyro),
            "warnings": mech.warnings,
        },
        "ai": {
            "n_windows": report.ai.n_windows,
            "n_anomalous_windows": report.ai.n_anomalous_windows,
            "anomalous_window_fraction": round(report.ai.anomalous_window_fraction, 3),
            "windows": [
                {
                    "center_s": round(w.center_s, 3),
                    "decision_score": round(w.decision_score, 4),
                    "is_anomalous": w.is_anomalous,
                }
                for w in report.ai.windows
            ],
            "top_flagged_features": [asdict(f) for f in report.ai.top_flagged_features],
            "feature_attributions": [asdict(f) for f in report.ai.feature_attributions[:8]],
        },
        "rule_flags": [asdict(rf) for rf in report.rule_flags],
        "likely_causes": [asdict(c) for c in report.likely_causes],
        "recommended_checks": report.recommended_checks,
        "axes_metrics": axes_metrics,
        "gyro_bias_norm_dps": round(proc.gyro_bias_norm_dps, 3),
        "accel_gravity_error_mps2": round(proc.accel_gravity_error_mps2, 3),
        "time_series": time_series,
        "spectra": spectra,
        "spectrograms": spectrograms,
    }


@app.get("/api/csv/samples")
def api_csv_samples() -> dict[str, Any]:
    items = [
        {"key": k, "label": SCENARIO_LABELS[k], "description": SCENARIO_DESCRIPTIONS[k]}
        for k in SCENARIO_LABELS
    ]
    items.append(
        {
            "key": "hand_tilt",
            "label": "Hand-Tilt (No Motor Spin)",
            "description": "Manual tilting telemetry without spinning motors (verifies vibration false-alarm suppression).",
        }
    )
    return {"samples": items}


@app.get("/api/csv/sample/{scenario}")
def api_csv_download_sample(scenario: str, fs_hz: float = 1000.0) -> Response:
    if scenario == "hand_tilt":
        s = generate_hand_tilt_sample(fs_hz=min(fs_hz, 400.0))
    else:
        s = generate_sample_data(scenario, fs_hz=fs_hz, duration_s=6.0, rpm=6000.0, blade_count=3)
    csv_bytes = s.df.to_csv(index=False).encode("utf-8")
    return Response(
        content=csv_bytes,
        media_type="text/csv",
        headers={"Content-Disposition": f'attachment; filename="{s.scenario}_{int(s.fs_hz)}hz.csv"'},
    )


@app.post("/api/csv/analyze")
async def api_csv_analyze(
    file: UploadFile | None = File(default=None),
    sample_scenario: str | None = Form(default=None),
    fs_hz: float = Form(default=1000.0),
    rpm: float | None = Form(default=None),
    blade_count: int | None = Form(default=None),
    drone_name: str = Form(default="MyQuad-01"),
) -> dict[str, Any]:
    cfg = load_config(DEFAULT_CONFIG_PATH)

    if file is not None:
        raw_bytes = await file.read()
        try:
            df_in = pd.read_csv(io.BytesIO(raw_bytes))
        except Exception as exc:
            raise HTTPException(status_code=400, detail=f"Could not parse CSV file: {exc}")
        dataset_label = f"Uploaded: {file.filename or 'telemetry.csv'}"
    elif sample_scenario:
        if sample_scenario == "hand_tilt":
            s = generate_hand_tilt_sample(fs_hz=min(fs_hz, 400.0))
        else:
            s = generate_sample_data(
                sample_scenario,
                fs_hz=fs_hz,
                duration_s=6.0,
                rpm=float(rpm) if rpm and rpm > 0 else 6000.0,
                blade_count=int(blade_count) if blade_count and blade_count > 0 else 3,
            )
        df_in = s.df
        dataset_label = f"Sample: {s.display_name} ({int(s.fs_hz)} Hz)"
    else:
        raise HTTPException(status_code=400, detail="Provide either a CSV file upload or a sample_scenario.")

    rpm_clean = float(rpm) if rpm is not None and rpm > 0 else None
    blades_clean = int(blade_count) if blade_count is not None and blade_count > 0 else None

    val, report = analyze_imu_dataframe(df_in, rpm=rpm_clean, blade_count=blades_clean, config=cfg)
    if not val.is_valid or report is None:
        raise HTTPException(status_code=400, detail="; ".join(val.errors or ["Invalid IMU CSV telemetry."]))

    state.last_csv_report = report
    state.last_csv_label = dataset_label
    state.last_csv_drone_name = drone_name.strip() or state.setup.drone_name
    return _serialize_csv_report(report, dataset_label)


@app.post("/api/csv/report/pdf")
def api_csv_pdf_report(drone_name: str | None = None) -> Response:
    if state.last_csv_report is None:
        raise HTTPException(status_code=400, detail="Run a CSV analysis before downloading a PDF report.")
    d_name = (drone_name or "").strip() or state.last_csv_drone_name or state.setup.drone_name
    pdf_bytes = generate_pdf_report(
        state.last_csv_report,
        dataset_label=state.last_csv_label,
        drone_name=d_name,
    )
    filename = build_report_filename(d_name, "csv")
    return Response(
        content=pdf_bytes,
        media_type="application/pdf",
        headers={"Content-Disposition": f'attachment; filename="{filename}"'},
    )

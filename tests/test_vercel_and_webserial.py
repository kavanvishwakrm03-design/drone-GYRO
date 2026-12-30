"""Tests for Vercel stateless deployment mode, ESP32 Wi-Fi online guard, and JS Web Serial parsers."""

from __future__ import annotations

import json
import math
from pathlib import Path
import shutil
import struct
import subprocess

from fastapi.testclient import TestClient
from pymavlink.dialects.v20 import common as mavlink2
import pytest

from gyrocheck.adapters.betaflight import (
    MSP_ATTITUDE,
    MSP_FC_VARIANT,
    MSP_RAW_IMU,
    MSP_STATUS,
    build_msp_response,
)
from gyrocheck.config_loader import PROJECT_ROOT
from gyrocheck.server import app, state


def _find_node() -> str | None:
    candidate = Path.home() / "AppData" / "Local" / "Programs" / "nodejs" / "node.exe"
    if candidate.exists():
        return str(candidate)
    found = shutil.which("node.exe") or shutil.which("node")
    return found


def test_requirements_include_python_multipart_and_exclude_heavy_local_only_deps() -> None:
    req_lines = [
        line.strip().lower()
        for line in (PROJECT_ROOT / "requirements.txt").read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    assert any(line.startswith("python-multipart") for line in req_lines)
    for local_only in ("pymavlink", "pyserial", "pytest", "httpx"):
        assert not any(line.startswith(local_only) for line in req_lines)

    dev_lines = [
        line.strip().lower()
        for line in (PROJECT_ROOT / "requirements-dev.txt").read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.strip().startswith("#")
    ]
    for pkg in ("pymavlink", "pyserial", "pytest", "httpx"):
        assert any(line.startswith(pkg) for line in dev_lines)


def test_vercel_mode_stateless_and_wifi_disabled(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("VERCEL", "1")
    client = TestClient(app)

    r_index = client.get("/")
    assert r_index.status_code == 200
    assert "True Axis" in r_index.text
    assert r_index.headers.get("x-content-type-options") == "nosniff"
    assert r_index.headers.get("x-frame-options") == "DENY"
    assert "serial=(self)" in r_index.headers.get("permissions-policy", "")
    assert "content-security-policy" in r_index.headers

    # Public API docs disabled by default
    assert client.get("/openapi.json").status_code == 404
    assert client.get("/docs").status_code == 404
    assert client.get("/redoc").status_code == 404

    r_health = client.get("/api/health")
    assert r_health.status_code == 200
    h = r_health.json()
    assert h["is_vercel"] is True
    assert h["esp32_wifi_allowed"] is False
    assert h["server_serial_available"] is False

    # ESP32 Wi-Fi rejected on Vercel with clear explanation
    r_wifi = client.post(
        "/api/setup",
        json={"drone_name": "LabESP", "firmware": "custom_esp32", "board": "esp32", "connection": "wifi"},
    )
    assert r_wifi.status_code == 400
    assert "disabled online" in r_wifi.json()["detail"].lower()

    # Valid Web Serial USB setup works without writing config/drone_profile.json
    profile_path = PROJECT_ROOT / "config" / "drone_profile.json"
    if profile_path.exists():
        profile_path.unlink()
    r_ok = client.post(
        "/api/setup",
        json={"drone_name": "VercelQuad", "firmware": "betaflight", "board": "stm32", "connection": "usb"},
    )
    assert r_ok.status_code == 200
    assert not profile_path.exists()

    # Config update validates in-memory without failing on read-only FS
    r_cfg = client.post("/api/config", json={"yaml_text": "verdict:\n  abnormal_score: 0.55\n"})
    assert r_cfg.status_code == 200
    assert r_cfg.json()["persisted"] == "browser_only"

    # Server-side /api/live/connect disabled on Vercel (directs to Web Serial)
    r_live = client.post("/api/live/connect", json={"mode": "live"})
    assert r_live.status_code == 400
    assert "web serial" in r_live.json()["detail"].lower()

    # Stateless CSV PDF report works with zero server-cached state
    state.last_csv_report = None
    r_csv_pdf = client.post(
        "/api/csv/report/pdf",
        data={
            "sample_scenario": "propeller_imbalance",
            "fs_hz": "1000",
            "rpm": "6000",
            "blade_count": "3",
            "drone_name": "VercelQuad",
        },
    )
    assert r_csv_pdf.status_code == 200
    assert r_csv_pdf.content.startswith(b"%PDF-")
    assert "GyroCheck_VercelQuad_csv_" in r_csv_pdf.headers["content-disposition"]

    # Stateless Live PDF report accepts browser payload directly
    r_live_pdf = client.post(
        "/api/live/report/pdf",
        json={
            "drone_name": "VercelQuad",
            "live_summary": {
                "drone_name": "VercelQuad",
                "firmware": "betaflight",
                "board": "stm32",
                "connection": "usb",
                "calibration_gyro": {"status": "green", "message": "Calibrated via Web Serial"},
                "calibration_accel": {"status": "green", "message": "Level verified"},
                "guided_tilt_results": {},
                "angle_test_results": [],
            },
            "samples": [
                {"time_s": i * 0.02, "roll_deg": 1.0, "pitch_deg": -2.0, "yaw_deg": 0.0, "gx": 0.1, "gy": -0.2, "gz": 0.0}
                for i in range(25)
            ],
        },
    )
    assert r_live_pdf.status_code == 200
    assert r_live_pdf.content.startswith(b"%PDF-")
    assert "GyroCheck_VercelQuad_live_" in r_live_pdf.headers["content-disposition"]


def test_js_webserial_msp_mavlink_esp32_and_live_engine() -> None:
    node_bin = _find_node()
    if node_bin is None:
        pytest.skip("Node.js binary not found for JS unit test execution.")

    # Generate real binary Betaflight/INAV MSP and MAVLink v2 packets in Python to feed JS parsers
    msp_bytes = list(
        build_msp_response(MSP_FC_VARIANT, b"BTFL")
        + build_msp_response(MSP_ATTITUDE, struct.pack("<3h", 140, -180, 90))
        + build_msp_response(MSP_RAW_IMU, struct.pack("<9h", 0, 0, 512, 15, -20, 35, 0, 0, 0))
        + build_msp_response(MSP_STATUS, struct.pack("<HHHI", 250, 0, 1, 1))
        + build_msp_response(MSP_FC_VARIANT, b"INAV")
    )

    mav = mavlink2.MAVLink(None)
    mav.srcSystem = 1
    mav.srcComponent = 1
    mav_hb_px4 = list(mav.heartbeat_encode(2, 12, 0, 0, 4, 3).pack(mav))
    mav_scaled = list(
        mav.scaled_imu_encode(
            1000, 0, -500, -1000,
            int(round(math.radians(30.0) * 1000)),
            int(round(math.radians(-15.0) * 1000)),
            int(round(math.radians(45.0) * 1000)),
            0, 0, 0,
        ).pack(mav)
    )
    mav_att = list(
        mav.attitude_encode(1000, math.radians(12.0), math.radians(25.0), math.radians(-90.0), 0.0, 0.0, 0.0).pack(mav)
    )

    js_script = f"""
    const assert = require('assert');
    const ws = require({json.dumps(str(PROJECT_ROOT / "web" / "webserial.js"))});
    const eng = require({json.dumps(str(PROJECT_ROOT / "web" / "live_engine.js"))});

    // 1. Read-only safety block on MSP motor/RC commands
    assert.throws(() => ws.buildMspRequest(214), /Safety block/);
    assert.throws(() => ws.buildMspRequest(200), /Safety block/);
    const req = ws.buildMspRequest(102);
    assert.strictEqual(req[0], 0x24);

    // 2. Betaflight & INAV MSP decoding + MSP_STATUS arm bit
    const mspQueue = {json.dumps(msp_bytes)};
    const mspFrames = ws.parseMspFrames(mspQueue);
    assert.strictEqual(mspFrames.length, 5);
    assert.strictEqual(ws.decodeMspFcVariant(mspFrames[0].payload), "betaflight");
    const att = ws.decodeMspAttitude(mspFrames[1].payload);
    assert.strictEqual(att.roll_deg, 14.0);
    assert.strictEqual(att.pitch_deg, 18.0);
    assert.strictEqual(att.yaw_deg, 90.0);
    const raw = ws.decodeMspRawImu(mspFrames[2].payload);
    assert.strictEqual(raw.gx, 15);
    assert.strictEqual(raw.gy, 20);
    assert(Math.abs(raw.az + 9.80665) < 1e-4);
    assert.strictEqual(ws.decodeMspStatusArmed(mspFrames[3].payload), "armed");
    assert.strictEqual(ws.decodeMspFcVariant(mspFrames[4].payload), "inav");

    // 3. MAVLink v2 binary decoding (PX4 heartbeat + arm state, SCALED_IMU, ATTITUDE)
    const mavQueue = {json.dumps(mav_hb_px4 + mav_scaled + mav_att)};
    const mavFrames = ws.parseMavlinkFrames(mavQueue);
    assert.strictEqual(mavFrames.length, 3);
    const hb = ws.decodeMavlinkHeartbeat(mavFrames[0].payload);
    assert.strictEqual(hb.firmware, "px4");
    assert.strictEqual(hb.arm_state, "disarmed");
    assert.strictEqual(ws.detectFirmwareMismatch("ardupilot", hb.firmware).matched, false);

    const sc = ws.decodeMavlinkScaledImu(mavFrames[1].payload);
    assert(Math.abs(sc.gx - 30.0) < 0.2);
    assert(Math.abs(sc.gy + 15.0) < 0.2);
    assert(Math.abs(sc.az + 9.80665) < 0.02);

    const ma = ws.decodeMavlinkAttitude(mavFrames[2].payload);
    assert(Math.abs(ma.roll_deg - 12.0) < 1e-3);
    assert(Math.abs(ma.pitch_deg - 25.0) < 1e-3);
    assert(Math.abs(ma.yaw_deg + 90.0) < 1e-3);

    // 4. ESP32 USB Serial line parser
    assert.strictEqual(ws.parseEsp32Line("HELLO:ESP32_GYROCHECK").firmware, "custom_esp32");
    const esp = ws.parseEsp32Line("IMU,1200,0,0,16384,655,-655,0,0,1");
    assert(Math.abs(esp.sample.az + 9.80665) < 1e-4);
    assert(Math.abs(esp.sample.gx - 10.0) < 1e-3);
    assert(Math.abs(esp.sample.gy - 10.0) < 1e-3);

    // 5. BrowserSimulator & Live Engine calibration + tilt + angle hold
    const sim = new eng.BrowserSimulator("betaflight", null, 50.0);
    assert.strictEqual(sim.connect().connected, true);
    const calSamples = [];
    for (let i = 0; i < 30; i++) {{
      calSamples.push({{
        time_s: i * 0.02, gx: 0.1 * Math.sin(i), gy: 0.1 * Math.cos(i), gz: 0.05,
        ax: 0.02, ay: -0.02, az: -9.80665 + 0.02 * Math.sin(i),
        roll_deg: 0, pitch_deg: 0, yaw_deg: 0, has_attitude: true
      }});
    }}
    const cal = eng.evaluateCalibration(calSamples);
    assert.strictEqual(cal.calibrated, true);
    assert.strictEqual(cal.gyro.status, "green");
    assert.strictEqual(cal.accelerometer.status, "green");

    const yawStart = {{ time_s: 0, gx: 0, gy: 0, gz: 0, ax: 0, ay: 0, az: -9.80665, roll_deg: 0, pitch_deg: 0, yaw_deg: 160, has_attitude: true }};
    const tracker = new eng.AngleHoldTracker("yaw", 30, 3.0, 2.0, cal, yawStart);
    let snap = null;
    for (let k = 1; k <= 120; k++) {{
      const rel = k <= 5 ? k * 6 : 30;
      const gzRate = k <= 5 ? 300 : 0;
      const absYaw = ((160 + rel + 180) % 360) - 180;
      snap = tracker.update({{ time_s: k * 0.02, gx: 0, gy: 0, gz: gzRate, ax: 0, ay: 0, az: -9.80665, roll_deg: 0, pitch_deg: 0, yaw_deg: absYaw, has_attitude: true }});
    }}
    assert.strictEqual(snap.gyro_passed, true);
    assert.strictEqual(snap.completed, true);
    assert.strictEqual(snap.accel_observable, false);
    assert.strictEqual(snap.accel_measured_deg, null);
    console.log("JS_VERIFICATION_OK");
    """

    proc = subprocess.run([node_bin, "-e", js_script], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"Node test failed:\nSTDOUT:{proc.stdout}\nSTDERR:{proc.stderr}"
    assert "JS_VERIFICATION_OK" in proc.stdout


def test_ui_template_has_clean_design_and_required_controls() -> None:
    html = (PROJECT_ROOT / "web" / "index.html").read_text(encoding="utf-8")
    css = (PROJECT_ROOT / "web" / "styles.css").read_text(encoding="utf-8")
    js = (PROJECT_ROOT / "web" / "app.js").read_text(encoding="utf-8")
    assert (PROJECT_ROOT / "web" / "gyrocheck-logo.svg").exists()

    low = html.lower()
    assert "check motors are disarmed" in low
    assert "gyrocheck-logo.svg" in low
    assert ">gc<" not in low
    assert "btnhomenewtest" in low
    assert "btnnavhome" in low
    assert "btnthemetoggle" in low
    assert "btntrysampledrone" in low
    assert "btnclearalldata" in low
    assert "coming soon" in low
    assert 'accept=".csv,text/csv"' in low
    assert "analyse csv" in low
    assert "run sample" in low
    assert "not yet supported" in low
    assert "btnsafetystatus" in low
    assert "true axis" in low
    assert "introscreen" in low
    assert "click to enter" in low
    assert "hover (stay still)" in low
    assert "forward flight" not in low
    assert "btntopnewtest" not in low
    assert "homesketchcanvas" in low
    assert "sketch_drone.js" in low
    assert "no movement detected" in low
    assert "appdialogmodal" in low
    assert "gyrocheck-logo.svg" in low  # favicon only; removed from topbar
    assert 'class="brand-logo"' not in low
    assert "drone gyrocheck ai" not in low
    assert "laboura" not in low
    assert "vercel" not in low
    assert "env:" not in low

    # Profiles stay client-only with zero "Personal Fleet" fallback and zero server default profile
    assert "personal fleet" not in (low + js.lower())
    client = TestClient(app)
    r_setup = client.get("/api/setup")
    assert r_setup.status_code == 200
    setup_json = r_setup.json()
    assert setup_json["setup"] is None
    # Verify ESP32 and Other appear in every major firmware board list
    for fw_key in ("ardupilot", "px4", "betaflight", "inav", "custom_serial"):
        assert "esp32" in setup_json["valid_matrix"][fw_key]["boards"]
        assert "other" in setup_json["valid_matrix"][fw_key]["boards"]

    # Zero browser alert/confirm/prompt pop-ups
    assert "alert(" not in js
    assert "confirm(" not in js
    assert "prompt(" not in js

    # Sora font & Titanium and Orange palette (no decorative blue theme)
    assert "family=Sora" in html
    assert '"Sora"' in css
    assert "setupOtherRotorCount" in html
    css_low = css.lower()
    # Day tokens
    for tok in ("#f2f2f0", "#ffffff", "#17181a", "#5c5f66", "#dadad6", "#e8590c"):
        assert tok in css_low, f"Missing Day token {tok}"
    # Night tokens
    for tok in ("#101113", "#1a1c1f", "#a6a9b0", "#2c2f34", "#ff6b1a"):
        assert tok in css_low, f"Missing Night token {tok}"
    # Old palette removed
    for old_tok in ("#f3ebdd", "#1f3d36", "#c4623f", "#111a18"):
        assert old_tok not in css_low, f"Old palette token {old_tok} still present"
    assert "#0a4fd8" not in css_low and "#eff6ff" in css_low  # safety-blue-soft kept ONLY on safety tokens


def test_all_12_drone_types_geometry_rotor_counts() -> None:
    node_bin = _find_node()
    if node_bin is None:
        pytest.skip("Node.js binary not found for JS unit test execution.")

    js_script = f"""
    const assert = require('assert');
    const d3d = require({json.dumps(str(PROJECT_ROOT / "web" / "drone3d.js"))});
    const spec = d3d.getAircraftGeometrySpec;

    const expected = [
      ["tricopter", 3, 3],
      ["quadcopter", 4, 4],
      ["hexacopter", 6, 6],
      ["octocopter", 8, 8],
      ["y6", 3, 6],
      ["x8", 4, 8],
      ["vtol_quadplane", 4, 5],
      ["tiltrotor", 2, 2],
      ["tailsitter", 0, 2],
      ["fixed_wing", 0, 1],
      ["helicopter", 0, 2],
    ];

    for (const [dtype, expArms, expRotors] of expected) {{
      const s = spec(dtype);
      assert.strictEqual(s.armCount, expArms, `${{dtype}} armCount expected ${{expArms}}, got ${{s.armCount}}`);
      assert.strictEqual(s.rotorCount, expRotors, `${{dtype}} rotorCount expected ${{expRotors}}, got ${{s.rotorCount}}`);
    }}

    // Special structural checks
    assert.strictEqual(spec("y6").coaxial, true);
    assert.strictEqual(spec("x8").coaxial, true);
    assert.strictEqual(spec("vtol_quadplane").pusher, true);
    assert.strictEqual(spec("tiltrotor").tilting, true);
    assert.strictEqual(spec("tailsitter").upright, true);
    assert.strictEqual(spec("helicopter").mainRotor, true);
    assert.strictEqual(spec("helicopter").tailRotor, true);

    // Other dynamic rotor count + bounds clamping
    assert.strictEqual(spec("other", 5).rotorCount, 5);
    assert.strictEqual(spec("other", 5).armCount, 5);
    assert.strictEqual(spec("other", 12).rotorCount, 12);
    assert.strictEqual(spec("other", 0).rotorCount, 1);
    assert.strictEqual(spec("other", "bad").rotorCount, 4);
    assert.strictEqual(spec("other", 20).rotorCount, 16);

    console.log("GEOMETRY_SPEC_OK");
    """

    proc = subprocess.run([node_bin, "-e", js_script], capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"Node geometry test failed:\nSTDOUT:{proc.stdout}\nSTDERR:{proc.stderr}"
    assert "GEOMETRY_SPEC_OK" in proc.stdout

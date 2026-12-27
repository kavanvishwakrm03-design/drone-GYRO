"""Stage 2 tests: Hand-tilt CSV protection, FastAPI REST endpoints, WebSocket streaming, and PDF downloads."""

from __future__ import annotations

from fastapi.testclient import TestClient

from gyrocheck.config_loader import load_config
from gyrocheck.pipeline import analyze_imu_dataframe
from gyrocheck.sample_data import generate_hand_tilt_sample
from gyrocheck.server import app


def test_hand_tilt_csv_does_not_produce_vibration_diagnosis() -> None:
    cfg = load_config()
    ht = generate_hand_tilt_sample(fs_hz=200.0, duration_s=6.0)
    val, rep = analyze_imu_dataframe(ht.df, rpm=6000.0, blade_count=3, config=cfg)

    assert val.is_valid is True
    assert rep is not None
    assert rep.is_hand_tilt is True
    assert rep.verdict == "Requires inspection"
    assert rep.rule_flags == []
    assert "hand-tilt" in rep.likely_causes[0].cause.lower()


def test_fastapi_csv_and_setup_and_pdf_endpoints() -> None:
    client = TestClient(app)

    r_health = client.get("/api/health")
    assert r_health.status_code == 200
    assert "READ-ONLY" in r_health.json()["safety_mode"]

    r_home = client.get("/")
    assert r_home.status_code == 200
    assert "Drone GyroCheck AI" in r_home.text

    # Invalid setup rejected
    r_bad = client.post("/api/setup", json={"drone_name": "Quad", "firmware": "px4", "board": "stm32", "connection": "wifi"})
    assert r_bad.status_code == 400

    # Valid setup remembered
    r_ok = client.post("/api/setup", json={"drone_name": "TestFrame", "firmware": "ardupilot", "board": "stm32", "connection": "usb"})
    assert r_ok.status_code == 200

    # Run all 5 labelled CSV scenarios + hand_tilt via API
    for scen, exp_verdict in [
        ("healthy", "Normal"),
        ("propeller_imbalance", "Abnormal"),
        ("loose_imu_mounting", "Abnormal"),
        ("motor_bearing_fault", "Abnormal"),
        ("sensor_bias_noise", "Abnormal"),
        ("hand_tilt", "Requires inspection"),
    ]:
        resp = client.post(
            "/api/csv/analyze",
            data={"sample_scenario": scen, "fs_hz": "1000", "rpm": "6000", "blade_count": "3", "drone_name": "TestFrame"},
        )
        assert resp.status_code == 200
        payload = resp.json()
        assert payload["verdict"] == exp_verdict

    # Download CSV PDF saved by drone name and date
    r_pdf = client.post("/api/csv/report/pdf?drone_name=TestFrame")
    assert r_pdf.status_code == 200
    assert r_pdf.headers["content-type"] == "application/pdf"
    assert "GyroCheck_TestFrame_csv_" in r_pdf.headers["content-disposition"]
    assert r_pdf.content.startswith(b"%PDF-")


def test_fastapi_simulator_live_flow_and_websocket() -> None:
    client = TestClient(app)

    # Connect in simulator mode
    r_conn = client.post("/api/live/connect", json={"mode": "simulator"})
    assert r_conn.status_code == 200
    assert r_conn.json()["connected"] is True

    # Verify live WebSocket streams telemetry packets
    with client.websocket_connect("/ws/live") as ws:
        msg = ws.receive_json()
        assert msg["type"] == "telemetry"
        assert "gx" in msg["sample"]
        assert "az" in msg["sample"]

    # Run calibration & guided tilt & live PDF report
    r_cal = client.post("/api/live/calibrate")
    assert r_cal.status_code == 200
    assert r_cal.json()["calibrated"] is True

    r_start = client.post("/api/live/guided-tilt/start?direction=right")
    assert r_start.status_code == 200

    r_pdf = client.post("/api/live/report/pdf?drone_name=SimDrone")
    assert r_pdf.status_code == 200
    assert "GyroCheck_SimDrone_live_" in r_pdf.headers["content-disposition"]
    assert r_pdf.content.startswith(b"%PDF-")

    client.post("/api/live/disconnect")

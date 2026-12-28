"""Tests for PDF report generation, drone-name/date filenames, and sample CSV export."""

from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path
import re
import zlib

from gyrocheck.config_loader import load_config
from gyrocheck.pipeline import analyze_imu_dataframe
from gyrocheck.reporting import (
    build_report_filename,
    generate_live_pdf_report,
    generate_pdf_report,
)
from gyrocheck.sample_data import SCENARIO_LABELS, export_all_samples, generate_sample_data


def test_export_all_samples_creates_five_valid_csvs(tmp_path: Path) -> None:
    paths = export_all_samples(tmp_path)
    assert set(paths.keys()) == set(SCENARIO_LABELS.keys())
    for _, path in paths.items():
        assert path.exists()
        assert path.stat().st_size > 1000


def test_report_filename_uses_drone_name_and_date() -> None:
    fn = build_report_filename("Apex 5 Freestyle!", "csv")
    today = datetime.now().strftime("%Y-%m-%d")
    assert fn == f"GyroCheck_Apex_5_Freestyle_csv_{today}.pdf"


def test_pdf_report_generation_includes_disclaimer_and_valid_pdf_bytes() -> None:
    cfg = load_config()
    sample = generate_sample_data("propeller_imbalance", fs_hz=1000.0, duration_s=4.0)
    _, report = analyze_imu_dataframe(sample.df, rpm=sample.rpm, blade_count=sample.blade_count, config=cfg)
    assert report is not None

    pdf_bytes = generate_pdf_report(
        report,
        dataset_label="Sample: Propeller Imbalance",
        drone_name="TestQuad-X",
    )
    assert pdf_bytes.startswith(b"%PDF-")
    assert len(pdf_bytes) > 15000
    assert b"%%EOF" in pdf_bytes[-64:]

    streams = re.findall(rb"stream[\r\n]+(.*?)[\r\n]+endstream", pdf_bytes, flags=re.DOTALL)
    extracted = b""
    for st_bytes in streams:
        try:
            extracted += zlib.decompress(st_bytes)
        except Exception:
            extracted += st_bytes
    assert b"airworthiness certification" in extracted.lower()


def test_live_pdf_report_generation() -> None:
    summary = {
        "drone_name": "CineWhoop-25",
        "firmware": "betaflight",
        "board": "stm32",
        "connection": "usb",
        "safety_mode": "READ-ONLY (Arming & Motor Control Disabled)",
        "calibration_gyro": {"status": "green", "message": "Gyro calibrated"},
        "calibration_accel": {"status": "green", "message": "Accel level"},
        "guided_tilt_results": {
            "front": {
                "gyro": {"status": "green", "message": "Pitch forward ok"},
                "accelerometer": {"status": "green", "message": "Gravity pitch ok"},
            }
        },
        "angle_test_results": [
            {
                "axis": "yaw",
                "target_deg": 45.0,
                "tolerance_deg": 3.0,
                "gyro_measured_deg": 45.2,
                "accel_measured_deg": 0.1,
                "gyro_outcome": {"status": "green"},
                "accel_outcome": {"status": "green"},
            }
        ],
    }
    samples = [
        {"time_s": i * 0.02, "roll_deg": 0.5, "pitch_deg": -2.0, "yaw_deg": float(i), "gx": 0.2, "gy": -1.0, "gz": 12.0}
        for i in range(40)
    ]
    pdf_bytes = generate_live_pdf_report(summary, samples=samples)
    assert pdf_bytes.startswith(b"%PDF-")
    assert len(pdf_bytes) > 10000


def test_pdf_report_thread_safety_across_all_scenarios() -> None:
    cfg = load_config()
    reports = []
    for key in SCENARIO_LABELS:
        sample = generate_sample_data(key, fs_hz=1000.0, duration_s=4.0, rpm=6000.0, blade_count=3)
        _, rep = analyze_imu_dataframe(sample.df, rpm=6000.0, blade_count=3, config=cfg)
        assert rep is not None
        reports.append((key, rep))

    def build_one(item):
        key, rep = item
        return generate_pdf_report(rep, dataset_label=f"Sample: {key}", drone_name="StressQuad")

    with ThreadPoolExecutor(max_workers=5) as pool:
        results = list(pool.map(build_one, reports * 2))

    assert len(results) == 10
    for pdf_bytes in results:
        assert pdf_bytes.startswith(b"%PDF-")
        assert len(pdf_bytes) > 15000


def test_unified_pdf_section_order_not_tested_and_sample_3d_png() -> None:
    import base64
    import zlib
    from gyrocheck.reporting import render_summary_charts

    cfg = load_config()
    sample = generate_sample_data("healthy", fs_hz=1000.0, duration_s=3.0)
    _, rep = analyze_imu_dataframe(sample.df, rpm=6000.0, blade_count=3, config=cfg)
    assert rep is not None
    charts = render_summary_charts(rep)
    assert set(charts.keys()) == {"time", "psd", "fft", "spec", "ai"}

    fake_png_b64 = "data:image/png;base64," + base64.b64encode(charts["time"]).decode("ascii")
    live_pdf = generate_live_pdf_report(
        {
            "company_name": "DesertWing",
            "drone_name": "Sample-Quad",
            "drone_type": "quadcopter",
            "firmware": "simulator",
            "board": "stm32_f4",
            "connection": "simulator",
            "sample_mode": True,
            "safety_status": "green",
            "arm_state": "disarmed",
        },
        samples=[{"time_s": i * 0.02, "roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0, "gx": 0.1, "gy": -0.1, "gz": 0.0} for i in range(15)],
        drone_3d_png=fake_png_b64,
    )
    assert live_pdf.startswith(b"%PDF-")
    streams = re.findall(rb"stream[\r\n]+(.*?)[\r\n]+endstream", live_pdf, flags=re.DOTALL)
    extracted = b"".join(zlib.decompress(st) if st.startswith(b"x") else st for st in streams).decode("latin-1", errors="ignore")
    pos = [extracted.find(sec) for sec in [
        "1. Drone Details",
        "2. Still Calibration & Live Data",
        "3. 3D Aircraft View",
        "4. Guided Tilt Results",
        "5. Angle Hold Verification Test",
        "6. Diagnostic Charts",
        "7. Final Verdict & Recommended Checks",
    ]]
    assert all(p >= 0 for p in pos)
    assert pos == sorted(pos)
    assert "Not tested" in extracted
    assert "SAMPLE REPORT" in extracted

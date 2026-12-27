# Drone GyroCheck AI

**Intelligent IMU Diagnostics and Vibration Monitoring System**

Drone GyroCheck AI runs locally at **http://localhost:8501** using **Python, FastAPI, WebSockets, and a custom web interface** (with 3D drone orientation rendering, live telemetry charts, guided sensor tests, CSV vibration/AI diagnostics, and PDF reporting).

> **Disclaimer:** This tool and all generated PDF reports are diagnostic and maintenance decision-support aids only and do **not** constitute an airworthiness certificate.

## Home Workflows

1. **Live Test** — Connect to real hardware over USB Serial or Wi-Fi (Custom ESP32):
   - **ArduPilot (MAVLink)** on STM32 / Other (`USB`)
   - **PX4 (MAVLink)** on STM32 / Other (`USB`)
   - **Betaflight (MSP)** on STM32 / Other (`USB`)
   - **Custom ESP32 (MPU6050)** on ESP32 (`USB` or `Wi-Fi`)
   - Invalid firmware/board/connection combinations are blocked, detected firmware mismatches block testing, and your Drone Setup choice is persisted across sessions.
2. **Upload CSV** — Analyze `time_s, gx, gy, gz` (deg/s), `ax, ay, az` (m/s²) telemetry:
   - Column, unit, gap, jitter, and sampling-rate validation.
   - Gravity and bias removal without hiding fault bands; per-axis RMS, peak, crest factor, kurtosis, FFT, PSD, and spectrogram.
   - Optional Motor RPM and Blade Count for `1X` (`RPM/60`) and `BPF` markers + Nyquist resolution warnings.
   - Editable `config/thresholds.yaml` + `scikit-learn` Isolation Forest with feature attribution.
   - Hand-tilt protection: detects manual tilting without motor spin and withholds vibration fault diagnoses.
   - Verdicts: **Normal**, **Abnormal**, or **Requires inspection**.
3. **Simulator** — Run the full live 3D drone test suite without physical hardware, including fault injection (`Wrong Direction`, `No Response`, `Frozen`, `Gyro Drift`, `Broadband Noise`, `Disconnect`, and `Firmware Mismatch`).

## Live Test Verification & Safety

- **3D Drone & Live Traces**: Real-time FRD attitude (`roll, pitch, yaw`) + `gx, gy, gz` and `ax, ay, az`.
- **Calibrate Still & Level**: Separate gyro bias/noise/drift and accelerometer gravity/level checks.
- **Guided Tilt**: Front, Back, Left, Right, Clockwise, and Anticlockwise with directional arrows and optional browser voice prompts.
- **Angle Test**: Configurable target angle & axis with editable `±3°` tolerance and `2s` hold requirement (yaw is measured relative to test start).
- **Separate Results**: Independent `Green` (Pass), `Red` (Wrong direction / No response / Frozen / Drift / Noise), and `Grey` (Unclear / Retry) indicators for **Gyroscope** and **Accelerometer**.
- **Disconnect Detection**: Red warning banner triggers automatically if telemetry packets stop arriving.
- **Read-Only Safety**: Adapters never arm or drive motors. A reserved `MotorizedRigInterface` stub exists in `gyrocheck/adapters/base.py` without any motor actuator implementation.

## Verified Official Protocol Scaling & Axes

All adapters normalize into a single canonical aerospace **FRD (Forward, Right, Down)** frame (`gx, gy, gz` in `deg/s`; `ax, ay, az` in `m/s²` where resting level reads `(0, 0, -9.80665)`; `+roll` right down, `+pitch` nose up, `+yaw` clockwise):

- **MAVLink (ArduPilot / PX4)**: `SCALED_IMU` (`mG` -> `m/s²`, `mrad/s` -> `deg/s`), `HIGHRES_IMU` (`m/s²`, `rad/s` -> `deg/s`), `ATTITUDE` (`rad` -> `deg`). Natively FRD.
- **Betaflight (MSP v1)**: `MSP_RAW_IMU` (`512 LSB/g`, upright `accZ = +512` negated to `-9.80665`; `gyroRateDps(1)` pitch negated so nose-up is `+`); `MSP_ATTITUDE` (`roll / 10`, `-pitch / 10`, `yaw`).
- **Custom ESP32 (MPU6050)**: Datasheet `16384 LSB/g` (`±2g`) & `65.5 LSB/(deg/s)` (`±500 deg/s`), converting chip FLU `(X=Fwd, Y=Left, Z=Up)` to canonical FRD `(x, -y, -z)`. Ready-to-flash Arduino sketch and wiring guide are in `firmware/esp32_mpu6050/`.

## Setup, Tests & Launch

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt
pytest -v
python app.py
```

Open **http://localhost:8501** in your browser.

# True Axis

**Intelligent IMU Diagnostics and Vibration Monitoring**

True Axis runs both **online on Vercel** (Python FastAPI + Web Serial API + browser 3D simulator & history) and **locally at http://localhost:8501** (including local USB serial & ESP32 Wi-Fi modes).

> **Disclaimer:** This tool and all generated PDF reports are diagnostic and maintenance decision-support aids only and do **not** constitute an airworthiness certificate.

## Architecture: Vercel Cloud vs. Local Mode

| Capability | Vercel Online Deployment | Local Mode (`python app.py`) |
|---|---|---|
| **USB Hardware Live Test** (`Betaflight MSP`, `ArduPilot MAVLink`, `PX4 MAVLink`, `Custom ESP32 USB`) | **Browser Web Serial API** (`web/webserial.js`, Chrome/Edge HTTPS) — strictly read-only | Browser Web Serial API **or** Local Python `pyserial`/`pymavlink` WebSocket |
| **3D Simulator & Live Checks** | Browser-side 50 Hz FRD kinematics (`web/live_engine.js`) — stateless | Browser Simulator or Local WebSocket Simulator |
| **CSV Analysis & PDF Reports** | Stateless FastAPI endpoints (`/api/csv/analyze`, `/api/csv/report/pdf`, `/api/live/report/pdf`) | Stateless FastAPI endpoints |
| **Custom ESP32 Wi-Fi Mode** | **Disabled online** *(see below)* | Supported via local TCP socket -> `/ws/live` |
| **History & Setup Persistence** | Browser `localStorage` (`gyrocheck_history_v1`, `gyrocheck_setup`) — zero server disk writes | Browser `localStorage` (plus optional local `config/thresholds.yaml` save) |

### Why ESP32 Wi-Fi Mode is Disabled Online
On an online HTTPS Vercel deployment, browsers block mixed-content / raw TCP or unencrypted `ws://` connections to private LAN IPs (`192.168.x.x`), and Vercel serverless functions running in the cloud cannot open sockets to a local device on your Wi-Fi network. Online users can still connect Custom ESP32 over **USB via Web Serial**, or run `python app.py` locally for **ESP32 Wi-Fi** streaming.

## Home Workflows

1. **Live Test**:
   - Read-only **Web Serial API** support for **Betaflight (MSP v1)**, **ArduPilot (MAVLink)**, **PX4 (MAVLink)**, and **Custom ESP32 (MPU6050 USB)**.
   - Valid firmware/board/connection enforcement (including ESP32 and Other), firmware mismatch blocking, 3D drone orientation (all 12 airframes + custom rotor count for Other), still/level calibration, guided checks (**Hover (stay still)** for 5s, **Forward flight attitude** tilt-only, plus 6 directions with countdown, No movement detected Retry/Skip, arrows & optional voice prompts), `±3°` 2-second angle hold test (relative yaw), separate Gyro/Accelerometer `Green`/`Red`/`Grey` diagnostics, and red disconnect alerts.
2. **Upload CSV**:
   - FastAPI spectral & ML analysis (`time_s, gx, gy, gz` in deg/s, `ax, ay, az` in m/s²): validation, gravity/bias conditioning, RMS/peak/crest/kurtosis, FFT, Welch PSD, spectrogram, rotor `1X`/`BPF` markers + Nyquist warnings, editable thresholds, Isolation Forest feature attribution, hand-tilt false-alarm protection, and PDF export saved by drone name and date.
3. **Simulator**:
   - Full 50 Hz 3D live diagnostic testing without hardware, including fault injection (`Wrong Direction`, `No Response`, `Frozen`, `Gyro Drift`, `Broadband Noise`, `Disconnect`, and `Firmware Mismatch`).

## Verified Official Protocol Scaling & Axes

All adapters (Python and browser Web Serial JS) normalize to canonical aerospace **FRD (Forward, Right, Down)** (`gx, gy, gz` in `deg/s`; `ax, ay, az` in `m/s²` where resting upright reads `(0, 0, -9.80665)`; `+roll` right down, `+pitch` nose up, `+yaw` clockwise):

- **MAVLink (`ArduPilot` / `PX4`)**: `SCALED_IMU`/`SCALED_IMU2`/`RAW_IMU` (`mG` -> `m/s²`, `mrad/s` -> `deg/s`), `HIGHRES_IMU` (`m/s²`, `rad/s` -> `deg/s`), `ATTITUDE` (`rad` -> `deg`).
- **Betaflight (`MSP v1`)**: `MSP_RAW_IMU` (`512 LSB/g`, upright `accZ = +512` negated to `-9.80665`; `gyroRateDps(1)` pitch negated so nose-up is `+`); `MSP_ATTITUDE` (`roll / 10`, `-pitch / 10`, `yaw`).
- **Custom ESP32 (`MPU6050`)**: Datasheet `16384 LSB/g` (`±2g`) & `65.5 LSB/(deg/s)` (`±500 deg/s`), converting chip FLU `(X=Fwd, Y=Left, Z=Up)` to canonical FRD `(x, -y, -z)`. Ready-to-flash Arduino sketch and wiring steps are in [firmware/esp32_mpu6050/](firmware/esp32_mpu6050/).

## Local Setup, Tests & Vercel Deployment

```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements-dev.txt
pytest -v
python app.py
```

Open **http://localhost:8501** locally, or deploy directly to Vercel (configured via [vercel.json](vercel.json) with `app.py` as the FastAPI entrypoint and `requirements.txt` containing only the serverless runtime dependencies, keeping the bundle compact and excluding local-only `pyserial`/`pymavlink`/`pytest` packages).

## Security Configuration

Copy [.env.example](.env.example) to `.env` for local overrides (`.env` is gitignored):

- `ENABLE_API_DOCS=0` — Swagger/ReDoc/OpenAPI docs are disabled by default.
- `APP_DEBUG=0` — Debug mode off by default; unhandled errors return friendly messages without tracebacks or server paths.
- `ALLOWED_ORIGINS` — Restricted CORS allowlist (no wildcard `*`).
- `MAX_UPLOAD_BYTES` — CSV upload size limit (default 10 MB).
- `RATE_LIMIT_PER_MIN` — Basic per-IP API rate limit (default 120 req/min).
- Security headers (`X-Content-Type-Options`, `X-Frame-Options`, `Referrer-Policy`, `Permissions-Policy: serial=(self)`, `Content-Security-Policy`) are enabled on all responses while preserving read-only Web Serial hardware access.

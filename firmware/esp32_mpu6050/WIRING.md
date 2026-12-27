# Custom ESP32 + MPU6050 Wiring & Flash Guide

## Wiring Steps (ESP32 DevKit v1 <-> GY-521 MPU6050)

| MPU6050 Pin | ESP32 Pin | Notes |
|---|---|---|
| **VCC** | **3V3** | Use 3.3V (do NOT connect 5V directly to logic) |
| **GND** | **GND** | Common ground |
| **SCL** | **GPIO 22** | I2C Clock (default ESP32 Wire SCL) |
| **SDA** | **GPIO 21** | I2C Data (default ESP32 Wire SDA) |
| **AD0** | **GND** | Sets I2C address to `0x68` |
| **XDA / XCL / INT** | Unconnected | Not required |

## Mounting Orientation
Mount the GY-521 board flat on the airframe with the **+X silkscreen arrow pointing Forward (nose)** and the **chip facing Up (+Z Up)**. The host `ESP32Adapter` converts chip FLU coordinates to canonical FRD (`gx, gy, gz` in deg/s, `ax, ay, az` in m/s²).

## Flashing Steps
1. Open `firmware/esp32_mpu6050/esp32_mpu6050.ino` in Arduino IDE.
2. Select Board: **ESP32 Dev Module** (Install `esp32 by Espressif Systems` via Boards Manager if needed).
3. For USB-only operation, keep `#define ENABLE_WIFI_STREAM 0`. For Wi-Fi TCP telemetry, set `#define ENABLE_WIFI_STREAM 1`, enter your `WIFI_SSID` and `WIFI_PASS`, and check the Serial Monitor for the ESP32 IP address.
4. Click **Upload** (115200 baud).
5. In Drone GyroCheck AI -> **Drone Setup**, select **Custom ESP32** + **ESP32** + **USB** (or **Wi-Fi**).

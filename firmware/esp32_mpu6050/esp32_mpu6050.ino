/*
 * Drone GyroCheck AI - Custom ESP32 + MPU6050 Read-Only Telemetry Firmware
 * -------------------------------------------------------------------------
 * Safety: Strictly READ-ONLY sensor acquisition. Never initializes PWM/ESC/motor pins.
 *
 * Output protocol (USB Serial @ 115200 baud AND optional Wi-Fi TCP Server @ port 8765):
 *   Handshake response to "HELLO?":
 *     HELLO:ESP32_GYROCHECK
 *   Telemetry line (~100 Hz):
 *     IMU,<t_ms>,<raw_ax>,<raw_ay>,<raw_az>,<raw_gx>,<raw_gy>,<raw_gz>,<afs_sel>,<fs_sel>
 *
 * MPU6050 Configuration:
 *   AFS_SEL = 0 -> +-2g   (16384.0 LSB/g)
 *   FS_SEL  = 1 -> +-500 deg/s (65.5 LSB/(deg/s))
 *   Chip axes (FLU: X=Forward, Y=Left, Z=Up) are converted by the host ESP32Adapter to FRD.
 */

#include <Wire.h>
#include <WiFi.h>

// Set to 1 to also enable Wi-Fi TCP telemetry server (or leave 0 for USB-only)
#define ENABLE_WIFI_STREAM 0
const char* WIFI_SSID = "YOUR_WIFI_SSID";
const char* WIFI_PASS = "YOUR_WIFI_PASSWORD";
const uint16_t WIFI_TCP_PORT = 8765;

static const uint8_t MPU6050_ADDR = 0x68;
static const uint8_t REG_PWR_MGMT_1 = 0x6B;
static const uint8_t REG_CONFIG = 0x1A;
static const uint8_t REG_GYRO_CONFIG = 0x1B;
static const uint8_t REG_ACCEL_CONFIG = 0x1C;
static const uint8_t REG_ACCEL_XOUT_H = 0x3B;

static const uint8_t AFS_SEL = 0; // +-2g (16384 LSB/g)
static const uint8_t FS_SEL = 1;  // +-500 deg/s (65.5 LSB/(deg/s))

static const int SDA_PIN = 21;
static const int SCL_PIN = 22;

WiFiServer tcpServer(WIFI_TCP_PORT);
WiFiClient tcpClient;
unsigned long lastSampleUs = 0;
const unsigned long SAMPLE_PERIOD_US = 10000; // 100 Hz

void writeMpuReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

bool readMpuRaw(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU6050_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  ax = (int16_t)((Wire.read() << 8) | Wire.read());
  ay = (int16_t)((Wire.read() << 8) | Wire.read());
  az = (int16_t)((Wire.read() << 8) | Wire.read());
  Wire.read(); Wire.read(); // Skip temperature registers
  gx = (int16_t)((Wire.read() << 8) | Wire.read());
  gy = (int16_t)((Wire.read() << 8) | Wire.read());
  gz = (int16_t)((Wire.read() << 8) | Wire.read());
  return true;
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  // Wake MPU6050 and configure DLPF (~44 Hz), +-500 deg/s, +-2g
  writeMpuReg(REG_PWR_MGMT_1, 0x01);
  delay(20);
  writeMpuReg(REG_CONFIG, 0x03);
  writeMpuReg(REG_GYRO_CONFIG, (uint8_t)(FS_SEL << 3));
  writeMpuReg(REG_ACCEL_CONFIG, (uint8_t)(AFS_SEL << 3));

#if ENABLE_WIFI_STREAM
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  unsigned long tStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - tStart < 10000) {
    delay(250);
  }
  if (WiFi.status() == WL_CONNECTED) {
    tcpServer.begin();
  }
#endif

  Serial.println("HELLO:ESP32_GYROCHECK");
}

void handleCommands() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "HELLO?") {
      Serial.println("HELLO:ESP32_GYROCHECK");
    }
  }
#if ENABLE_WIFI_STREAM
  if (tcpServer.hasClient()) {
    if (!tcpClient || !tcpClient.connected()) {
      tcpClient = tcpServer.available();
      tcpClient.println("HELLO:ESP32_GYROCHECK");
    }
  }
  if (tcpClient && tcpClient.connected() && tcpClient.available()) {
    String cmd = tcpClient.readStringUntil('\n');
    cmd.trim();
    if (cmd == "HELLO?") {
      tcpClient.println("HELLO:ESP32_GYROCHECK");
    }
  }
#endif
}

void loop() {
  handleCommands();

  unsigned long nowUs = micros();
  if (nowUs - lastSampleUs < SAMPLE_PERIOD_US) return;
  lastSampleUs = nowUs;

  int16_t ax, ay, az, gx, gy, gz;
  if (!readMpuRaw(ax, ay, az, gx, gy, gz)) return;

  char line[128];
  snprintf(
    line,
    sizeof(line),
    "IMU,%lu,%d,%d,%d,%d,%d,%d,%u,%u",
    millis(),
    ax, ay, az,
    gx, gy, gz,
    AFS_SEL, FS_SEL
  );

  Serial.println(line);
#if ENABLE_WIFI_STREAM
  if (tcpClient && tcpClient.connected()) {
    tcpClient.println(line);
  }
#endif
}

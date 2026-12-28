/**
 * Browser Web Serial API read-only protocol client for Betaflight MSP,
 * INAV MSP, MAVLink (ArduPilot / PX4), and Custom Serial streams.
 *
 * Uses a single non-overlapping ReadableStream reader loop to prevent
 * stream-lock / auto-baud connection errors across controllers.
 */
(function (root) {
  const GRAVITY = 9.80665;
  const RAD_TO_DEG = 180.0 / Math.PI;

  const MSP_API_VERSION = 1;
  const MSP_FC_VARIANT = 2;
  const MSP_STATUS = 101;
  const MSP_RAW_IMU = 102;
  const MSP_ATTITUDE = 108;
  const ALLOWED_MSP_READ_COMMANDS = new Set([MSP_API_VERSION, MSP_FC_VARIANT, MSP_STATUS, MSP_RAW_IMU, MSP_ATTITUDE]);

  const CANDIDATE_BAUDS = {
    ardupilot: [115200, 57600, 921600, 230400, 460800, 38400, 19200, 9600],
    px4: [115200, 57600, 921600, 230400, 460800, 38400, 19200, 9600],
    betaflight: [115200, 250000, 57600, 230400, 460800, 921600, 38400, 19200, 9600],
    inav: [115200, 57600, 230400, 460800, 921600, 38400, 19200, 9600],
    custom_serial: [115200, 921600, 460800, 230400, 57600, 9600],
    custom_esp32: [115200, 921600, 460800, 230400, 57600, 9600],
  };

  const MAV_CRC_EXTRA = {
    0: 50,
    26: 170,
    27: 144,
    30: 39,
    66: 148,
    105: 93,
    116: 76,
  };

  const MPU_ACCEL_LSB = { 0: 16384.0, 1: 8192.0, 2: 4096.0, 3: 2048.0 };
  const MPU_GYRO_LSB = { 0: 131.0, 1: 65.5, 2: 32.8, 3: 16.4 };

  function wrapAngle180(deg) {
    return ((((deg + 180.0) % 360.0) + 360.0) % 360.0) - 180.0;
  }

  function sleepMs(ms) {
    return new Promise((resolve) => setTimeout(resolve, ms));
  }

  function complementaryStep(prev, gx, gy, gz, ax, ay, az, dtS) {
    const rGyro = prev.roll_deg + gx * dtS;
    const pGyro = prev.pitch_deg + gy * dtS;
    const yGyro = wrapAngle180(prev.yaw_deg + gz * dtS);
    const rAcc = Math.atan2(-ay, -az) * RAD_TO_DEG;
    const pAcc = Math.atan2(ax, Math.sqrt(ay * ay + az * az) + 1e-9) * RAD_TO_DEG;
    const aMag = Math.sqrt(ax * ax + ay * ay + az * az);
    const validG = aMag >= 0.6 * GRAVITY && aMag <= 1.4 * GRAVITY;
    return {
      roll_deg: validG ? 0.96 * rGyro + 0.04 * rAcc : rGyro,
      pitch_deg: validG ? 0.96 * pGyro + 0.04 * pAcc : pGyro,
      yaw_deg: yGyro,
    };
  }

  function detectFirmwareMismatch(selectedFirmware, detectedFirmware) {
    if (!detectedFirmware) {
      return { matched: false, message: "Could not detect target firmware identity. Check wiring, baud rate, or controller power." };
    }
    const customSet = new Set(["custom_serial", "custom_esp32"]);
    if (customSet.has(selectedFirmware) && customSet.has(detectedFirmware)) {
      return { matched: true, message: `Verified target firmware: ${selectedFirmware}.` };
    }
    if (detectedFirmware !== selectedFirmware) {
      return {
        matched: false,
        message: `Firmware mismatch: selected ${selectedFirmware}, but connected controller reported ${detectedFirmware}. Testing blocked.`,
      };
    }
    return { matched: true, message: `Verified target firmware: ${detectedFirmware}.` };
  }

  // ---------------- BETAFLIGHT / INAV MSP v1 (READ-ONLY) ----------------
  function buildMspRequest(cmd) {
    if (!ALLOWED_MSP_READ_COMMANDS.has(cmd)) {
      throw new Error(`Safety block: MSP command ${cmd} is not in the read-only allowlist.`);
    }
    const len = 0;
    const crc = len ^ cmd;
    return new Uint8Array([0x24, 0x4d, 0x3c, len, cmd, crc]);
  }

  function parseMspFrames(byteQueue) {
    const frames = [];
    while (byteQueue.length >= 6) {
      let start = -1;
      for (let i = 0; i <= byteQueue.length - 3; i++) {
        if (byteQueue[i] === 0x24 && byteQueue[i + 1] === 0x4d && byteQueue[i + 2] === 0x3e) {
          start = i;
          break;
        }
      }
      if (start < 0) {
        if (byteQueue.length > 2) byteQueue.splice(0, byteQueue.length - 2);
        break;
      }
      if (start > 0) byteQueue.splice(0, start);
      if (byteQueue.length < 6) break;

      const length = byteQueue[3];
      const totalLen = 6 + length;
      if (byteQueue.length < totalLen) break;

      const cmd = byteQueue[4];
      const payload = new Uint8Array(byteQueue.slice(5, 5 + length));
      const crc = byteQueue[5 + length];
      byteQueue.splice(0, totalLen);

      let calc = length ^ cmd;
      for (let j = 0; j < payload.length; j++) calc ^= payload[j];
      if ((calc & 0xff) === crc) {
        frames.push({ cmd, payload });
      }
    }
    return frames;
  }

  function decodeMspFcVariant(payload) {
    const chars = Array.from(payload.slice(0, 4)).map((b) => String.fromCharCode(b)).join("").trim().toUpperCase();
    if (chars === "BTFL") return "betaflight";
    if (chars === "INAV") return "inav";
    if (chars === "ARDP") return "ardupilot";
    return chars ? chars.toLowerCase() : "unknown";
  }

  function decodeMspStatusArmed(payload) {
    if (!payload || payload.length < 10) return "unknown";
    const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const flags = dv.getUint32(6, true);
    return (flags & 0x01) !== 0 ? "armed" : "disarmed";
  }

  function decodeMspRawImu(payload) {
    if (payload.length < 12) throw new Error("MSP_RAW_IMU payload too short");
    const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const axRaw = dv.getInt16(0, true);
    const ayRaw = dv.getInt16(2, true);
    const azRaw = dv.getInt16(4, true);
    const gxRaw = dv.getInt16(6, true);
    const gyRaw = dv.getInt16(8, true);
    const gzRaw = dv.getInt16(10, true);
    const accScale = GRAVITY / 512.0;
    return {
      gx: gxRaw,
      gy: -gyRaw,
      gz: gzRaw,
      ax: axRaw * accScale,
      ay: ayRaw * accScale,
      az: -azRaw * accScale,
    };
  }

  function decodeMspAttitude(payload) {
    if (payload.length < 6) throw new Error("MSP_ATTITUDE payload too short");
    const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
    const rollRaw = dv.getInt16(0, true);
    const pitchRaw = dv.getInt16(2, true);
    const yawRaw = dv.getInt16(4, true);
    return {
      roll_deg: rollRaw / 10.0,
      pitch_deg: -pitchRaw / 10.0,
      yaw_deg: wrapAngle180(yawRaw),
    };
  }

  // ---------------- MAVLINK v1 & v2 (READ-ONLY) ----------------
  function x25CrcAccumulate(buf, crcInit = 0xffff) {
    let crc = crcInit;
    for (let i = 0; i < buf.length; i++) {
      let tmp = buf[i] ^ (crc & 0xff);
      tmp = (tmp ^ (tmp << 4)) & 0xff;
      crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff;
    }
    return crc;
  }

  function buildMavlinkRequestDataStream(targetSys, targetComp, streamId, rateHz, seq = 0) {
    const payload = new Uint8Array(6);
    const dv = new DataView(payload.buffer);
    dv.setUint16(0, rateHz, true);
    payload[2] = targetSys & 0xff;
    payload[3] = targetComp & 0xff;
    payload[4] = streamId & 0xff;
    payload[5] = 1;

    const header = new Uint8Array([0xfe, 6, seq & 0xff, 255, 190, 66]);
    const crcBuf = new Uint8Array(header.length - 1 + payload.length + 1);
    crcBuf.set(header.slice(1), 0);
    crcBuf.set(payload, header.length - 1);
    crcBuf[crcBuf.length - 1] = MAV_CRC_EXTRA[66];
    const crc = x25CrcAccumulate(crcBuf);

    const frame = new Uint8Array(header.length + payload.length + 2);
    frame.set(header, 0);
    frame.set(payload, header.length);
    frame[frame.length - 2] = crc & 0xff;
    frame[frame.length - 1] = (crc >> 8) & 0xff;
    return frame;
  }

  function parseMavlinkFrames(byteQueue) {
    const frames = [];
    while (byteQueue.length >= 8) {
      let idx = -1;
      for (let i = 0; i < byteQueue.length; i++) {
        if (byteQueue[i] === 0xfe || byteQueue[i] === 0xfd) {
          idx = i;
          break;
        }
      }
      if (idx < 0) {
        byteQueue.length = 0;
        break;
      }
      if (idx > 0) byteQueue.splice(0, idx);
      if (byteQueue.length < 8) break;

      const magic = byteQueue[0];
      const len = byteQueue[1];
      let headerLen = 6;
      let incompatFlags = 0;
      let msgId = 0;
      let sysId = 0;
      let compId = 0;
      let sigLen = 0;

      if (magic === 0xfe) {
        headerLen = 6;
        if (byteQueue.length < headerLen + len + 2) break;
        sysId = byteQueue[3];
        compId = byteQueue[4];
        msgId = byteQueue[5];
      } else {
        headerLen = 10;
        if (byteQueue.length < headerLen + 2) break;
        incompatFlags = byteQueue[2];
        sigLen = (incompatFlags & 0x01) ? 13 : 0;
        if (byteQueue.length < headerLen + len + 2 + sigLen) break;
        sysId = byteQueue[5];
        compId = byteQueue[6];
        msgId = byteQueue[7] | (byteQueue[8] << 8) | (byteQueue[9] << 16);
      }

      const totalLen = headerLen + len + 2 + sigLen;
      const packet = new Uint8Array(byteQueue.slice(0, totalLen));
      byteQueue.splice(0, totalLen);

      const extra = MAV_CRC_EXTRA[msgId];
      if (extra === undefined) continue;

      const crcRegion = new Uint8Array(headerLen - 1 + len + 1);
      crcRegion.set(packet.slice(1, headerLen + len), 0);
      crcRegion[crcRegion.length - 1] = extra;
      const calcCrc = x25CrcAccumulate(crcRegion);
      const pktCrc = packet[headerLen + len] | (packet[headerLen + len + 1] << 8);
      if (calcCrc === pktCrc) {
        frames.push({
          msgId,
          sysId,
          compId,
          payload: packet.slice(headerLen, headerLen + len),
        });
      }
    }
    return frames;
  }

  function paddedView(payload, minBytes) {
    const buf = new Uint8Array(Math.max(minBytes, payload.length));
    buf.set(payload, 0);
    return new DataView(buf.buffer);
  }

  function decodeMavlinkHeartbeat(payload) {
    const dv = paddedView(payload, 9);
    const autopilot = dv.getUint8(5);
    const baseMode = dv.getUint8(6);
    const armed = (baseMode & 0x80) !== 0;
    let fw = `other_mavlink_${autopilot}`;
    if (autopilot === 3) fw = "ardupilot";
    else if (autopilot === 12) fw = "px4";
    return { autopilot, firmware: fw, arm_state: armed ? "armed" : "disarmed" };
  }

  function decodeMavlinkScaledImu(payload) {
    const dv = paddedView(payload, 26);
    const scaleA = 0.001 * GRAVITY;
    const scaleG = 0.001 * RAD_TO_DEG;
    return {
      ax: dv.getInt16(4, true) * scaleA,
      ay: dv.getInt16(6, true) * scaleA,
      az: dv.getInt16(8, true) * scaleA,
      gx: dv.getInt16(10, true) * scaleG,
      gy: dv.getInt16(12, true) * scaleG,
      gz: dv.getInt16(14, true) * scaleG,
    };
  }

  function decodeMavlinkRawImu(payload) {
    const dv = paddedView(payload, 30);
    const scaleA = 0.001 * GRAVITY;
    const scaleG = 0.001 * RAD_TO_DEG;
    return {
      ax: dv.getInt16(8, true) * scaleA,
      ay: dv.getInt16(10, true) * scaleA,
      az: dv.getInt16(12, true) * scaleA,
      gx: dv.getInt16(14, true) * scaleG,
      gy: dv.getInt16(16, true) * scaleG,
      gz: dv.getInt16(18, true) * scaleG,
    };
  }

  function decodeMavlinkHighresImu(payload) {
    const dv = paddedView(payload, 63);
    return {
      ax: dv.getFloat32(8, true),
      ay: dv.getFloat32(12, true),
      az: dv.getFloat32(16, true),
      gx: dv.getFloat32(20, true) * RAD_TO_DEG,
      gy: dv.getFloat32(24, true) * RAD_TO_DEG,
      gz: dv.getFloat32(28, true) * RAD_TO_DEG,
    };
  }

  function decodeMavlinkAttitude(payload) {
    const dv = paddedView(payload, 28);
    return {
      roll_deg: dv.getFloat32(4, true) * RAD_TO_DEG,
      pitch_deg: dv.getFloat32(8, true) * RAD_TO_DEG,
      yaw_deg: wrapAngle180(dv.getFloat32(12, true) * RAD_TO_DEG),
    };
  }

  // ---------------- CUSTOM SERIAL STREAM (USB) ----------------
  function parseEsp32Line(line, prevAtt = { roll_deg: 0, pitch_deg: 0, yaw_deg: 0 }, dtS = 0.02) {
    const text = (line || "").trim();
    if (!text) return { firmware: null, sample: null, armState: null };
    if (text.startsWith("HELLO:")) {
      const tag = text.split(":", 2)[1].trim().toUpperCase();
      const fw = tag.includes("ESP32") ? "custom_esp32" : (tag.includes("CUSTOM") || tag.includes("SERIAL") ? "custom_serial" : tag.toLowerCase());
      return { firmware: fw, sample: null, armState: null };
    }
    if (text.toUpperCase().startsWith("ARMED:")) {
      const val = text.split(":", 2)[1].trim().toUpperCase();
      const armState = ["1", "TRUE", "ARMED"].includes(val) ? "armed" : (["0", "FALSE", "DISARMED"].includes(val) ? "disarmed" : "unknown");
      return { firmware: null, sample: null, armState };
    }
    if (text.startsWith("{")) {
      try {
        const d = JSON.parse(text);
        let imu;
        if ("raw_ax" in d) {
          const aLsb = MPU_ACCEL_LSB[d.afs_sel ?? 0] || 16384.0;
          const gLsb = MPU_GYRO_LSB[d.fs_sel ?? 1] || 65.5;
          imu = {
            gx: Number(d.raw_gx) / gLsb,
            gy: -Number(d.raw_gy) / gLsb,
            gz: -Number(d.raw_gz) / gLsb,
            ax: (Number(d.raw_ax) / aLsb) * GRAVITY,
            ay: -(Number(d.raw_ay) / aLsb) * GRAVITY,
            az: -(Number(d.raw_az) / aLsb) * GRAVITY,
          };
        } else if ("gx" in d) {
          const isFrd = String(d.frame || "FLU").toUpperCase() === "FRD";
          imu = {
            gx: Number(d.gx),
            gy: isFrd ? Number(d.gy) : -Number(d.gy),
            gz: isFrd ? Number(d.gz) : -Number(d.gz),
            ax: Number(d.ax),
            ay: isFrd ? Number(d.ay) : -Number(d.ay),
            az: isFrd ? Number(d.az) : -Number(d.az),
          };
        } else {
          return { firmware: d.firmware || null, sample: null, armState: "armed" in d ? (d.armed ? "armed" : "disarmed") : null };
        }
        const att = ("roll_deg" in d && "pitch_deg" in d && "yaw_deg" in d)
          ? { roll_deg: Number(d.roll_deg), pitch_deg: Number(d.pitch_deg), yaw_deg: Number(d.yaw_deg) }
          : complementaryStep(prevAtt, imu.gx, imu.gy, imu.gz, imu.ax, imu.ay, imu.az, dtS);
        return {
          firmware: d.firmware || "custom_serial",
          armState: "armed" in d ? (d.armed ? "armed" : "disarmed") : null,
          sample: {
            time_s: d.time_s !== undefined ? Number(d.time_s) : (Number(d.t_ms || 0) / 1000.0),
            ...imu,
            ...att,
            source: "custom_serial",
            has_attitude: true,
            arm_state: "armed" in d ? (d.armed ? "armed" : "disarmed") : "unknown",
          },
        };
      } catch (_) {
        return { firmware: null, sample: null, armState: null };
      }
    }
    if (text.startsWith("IMU,")) {
      const p = text.split(",");
      if (p.length >= 8) {
        const afs = p.length > 8 ? parseInt(p[8], 10) : 0;
        const fs = p.length > 9 ? parseInt(p[9], 10) : 1;
        const aLsb = MPU_ACCEL_LSB[afs] || 16384.0;
        const gLsb = MPU_GYRO_LSB[fs] || 65.5;
        const axChip = (parseFloat(p[2]) / aLsb) * GRAVITY;
        const ayChip = (parseFloat(p[3]) / aLsb) * GRAVITY;
        const azChip = (parseFloat(p[4]) / aLsb) * GRAVITY;
        const gxChip = parseFloat(p[5]) / gLsb;
        const gyChip = parseFloat(p[6]) / gLsb;
        const gzChip = parseFloat(p[7]) / gLsb;
        const gx = gxChip, gy = -gyChip, gz = -gzChip;
        const ax = axChip, ay = -ayChip, az = -azChip;
        const att = complementaryStep(prevAtt, gx, gy, gz, ax, ay, az, dtS);
        return {
          firmware: "custom_esp32",
          armState: null,
          sample: {
            time_s: parseFloat(p[1]) / 1000.0,
            gx, gy, gz, ax, ay, az,
            ...att,
            source: "custom_serial",
            has_attitude: true,
            arm_state: "unknown",
          },
        };
      }
    }
    return { firmware: null, sample: null, armState: null };
  }

  // ---------------- BROWSER SERIAL CLIENT (WITH NON-OVERLAPPING READER + AUTO BAUD) ----------------
  class WebSerialIMUClient {
    constructor({ firmware, baudRate = "auto", onSample, onDisconnect }) {
      this.firmware = firmware;
      this.baudRateSpec = baudRate;
      this.baudRate = String(baudRate).toLowerCase() === "auto" ? 115200 : Number(baudRate);
      this.onSample = onSample;
      this.onDisconnect = onDisconnect;
      this.port = null;
      this.reader = null;
      this.writer = null;
      this.running = false;
      this.queue = [];
      this.textBuf = "";
      this.t0 = performance.now();
      this.lastAtt = { roll_deg: 0, pitch_deg: 0, yaw_deg: 0 };
      this.lastImu = null;
      this.hasAtt = false;
      this.armState = "unknown";
      this.lastImuT = performance.now();
      this.lastTextSampleT = performance.now();
      this._pollTimer = null;
      this._onNavDisconnect = null;
      this._pendingRead = null;
    }

    static isSupported() {
      return typeof navigator !== "undefined" && "serial" in navigator;
    }

    _getCandidateBauds() {
      if (String(this.baudRateSpec).toLowerCase() !== "auto") {
        return [Number(this.baudRateSpec) || 115200];
      }
      return CANDIDATE_BAUDS[this.firmware] || [115200, 57600, 921600, 9600];
    }

    async _closeStreamOnly() {
      this._pendingRead = null;
      try { await this.reader?.cancel(); } catch (_) {}
      try { this.reader?.releaseLock(); } catch (_) {}
      try { this.writer?.releaseLock(); } catch (_) {}
      try { await this.port?.close(); } catch (_) {}
      this.reader = null;
      this.writer = null;
    }

    async connect() {
      if (!WebSerialIMUClient.isSupported()) {
        return {
          connected: false,
          blocked: true,
          details: "Direct browser USB port access requires desktop Chrome or Edge.",
        };
      }

      try {
        this.port = await navigator.serial.requestPort();
      } catch (err) {
        return {
          connected: false,
          blocked: true,
          details: `USB port selection cancelled or unavailable: ${err?.message || err}`,
        };
      }

      this._onNavDisconnect = (ev) => {
        if (ev.target === this.port) {
          this.running = false;
          this.onDisconnect?.("DISCONNECT WARNING: USB device unplugged!");
        }
      };
      navigator.serial.addEventListener("disconnect", this._onNavDisconnect);

      const bauds = this._getCandidateBauds();
      const isCustom = this.firmware === "custom_serial" || this.firmware === "custom_esp32";
      const timeoutPerBaud = bauds.length > 1 ? (isCustom ? 1350 : 950) : 2800;
      let probe = { matched: false, detected: null, message: "No telemetry received." };

      for (const b of bauds) {
        this.baudRate = b;
        this.queue = [];
        this.textBuf = "";
        this._pendingRead = null;
        this.running = true;
        try {
          if (this.port.readable || this.port.writable) {
            await this._closeStreamOnly();
            await sleepMs(100);
          }
          await this.port.open({ baudRate: b });
          this.writer = this.port.writable ? this.port.writable.getWriter() : null;
          this.reader = this.port.readable ? this.port.readable.getReader() : null;
        } catch (err) {
          await this._closeStreamOnly();
          probe = { matched: false, detected: null, message: `Port open failed @ ${b}: ${err?.message || err}` };
          await sleepMs(120);
          continue;
        }

        probe = await this._probeFirmware(timeoutPerBaud);
        if (probe.matched) break;

        if (probe.detected) {
          await this.disconnect();
          return {
            connected: false,
            blocked: true,
            detected_firmware: probe.detected,
            details: probe.message,
          };
        }
        await this._closeStreamOnly();
        await sleepMs(120);
      }

      if (!probe.matched) {
        await this.disconnect();
        return {
          connected: false,
          blocked: true,
          detected_firmware: probe.detected,
          details: probe.message,
        };
      }

      this.t0 = performance.now();
      this.lastImuT = this.t0;
      this.lastTextSampleT = this.t0;

      this._startReadLoop();
      if (this.firmware === "betaflight" || this.firmware === "inav") {
        let lastStatusPoll = 0;
        this._pollTimer = setInterval(async () => {
          if (!this.running || !this.writer) return;
          try {
            const now = performance.now();
            if (now - lastStatusPoll >= 300) {
              lastStatusPoll = now;
              await this.writer.write(buildMspRequest(MSP_STATUS));
            }
            await this.writer.write(buildMspRequest(MSP_RAW_IMU));
            await this.writer.write(buildMspRequest(MSP_ATTITUDE));
          } catch (_) {}
        }, 25);
      }

      return {
        connected: true,
        blocked: false,
        detected_firmware: probe.detected,
        baudrate: this.baudRate,
        details: `Connected (${probe.message} @ ${this.baudRate} baud)`,
      };
    }

    async _sendProbeRequest() {
      const isMsp = this.firmware === "betaflight" || this.firmware === "inav";
      if (!this.writer) return;
      try {
        if (isMsp) {
          await this.writer.write(buildMspRequest(MSP_FC_VARIANT));
          await this.writer.write(buildMspRequest(MSP_STATUS));
        } else if (this.firmware === "custom_serial" || this.firmware === "custom_esp32") {
          await this.writer.write(new TextEncoder().encode("HELLO?\n"));
        }
      } catch (_) {}
    }

    async _probeFirmware(timeoutMs) {
      const start = performance.now();
      const deadline = start + timeoutMs;
      let detected = null;
      let reQueried = false;
      const isMsp = this.firmware === "betaflight" || this.firmware === "inav";
      const isMav = this.firmware === "ardupilot" || this.firmware === "px4";

      await this._sendProbeRequest();
      this._pendingRead = null;

      while (performance.now() < deadline && this.running && this.reader) {
        if (!reQueried && performance.now() - start >= Math.min(550, timeoutMs * 0.45)) {
          reQueried = true;
          await this._sendProbeRequest();
        }
        if (!this._pendingRead) {
          this._pendingRead = this.reader.read();
        }
        const rem = Math.max(40, Math.min(200, deadline - performance.now()));
        const res = await Promise.race([
          this._pendingRead.then((v) => ({ kind: "read", v })).catch((err) => ({ kind: "err", err })),
          sleepMs(rem).then(() => ({ kind: "tick" })),
        ]);
        if (res.kind === "tick") continue;
        this._pendingRead = null;
        if (res.kind === "err" || !res.v || res.v.done) break;
        const val = res.v.value;
        if (!val) continue;

        if (isMsp) {
          for (const b of val) this.queue.push(b);
          for (const f of parseMspFrames(this.queue)) {
            if (f.cmd === MSP_FC_VARIANT) detected = decodeMspFcVariant(f.payload);
            else if (f.cmd === MSP_STATUS) this.armState = decodeMspStatusArmed(f.payload);
          }
        } else if (isMav) {
          for (const b of val) this.queue.push(b);
          for (const f of parseMavlinkFrames(this.queue)) {
            if (f.msgId === 0) {
              const hb = decodeMavlinkHeartbeat(f.payload);
              detected = hb.firmware;
              this.armState = hb.arm_state;
              if (this.writer) {
                try {
                  await this.writer.write(buildMavlinkRequestDataStream(f.sysId, f.compId, 1, 50, 0));
                  await this.writer.write(buildMavlinkRequestDataStream(f.sysId, f.compId, 10, 50, 1));
                } catch (_) {}
              }
              break;
            }
          }
        } else {
          this.textBuf += new TextDecoder().decode(val);
          const lines = this.textBuf.split("\n");
          this.textBuf = lines.pop() || "";
          for (const ln of lines) {
            const parsed = parseEsp32Line(ln, this.lastAtt, 0.02);
            if (parsed.armState) this.armState = parsed.armState;
            if (parsed.firmware) {
              detected = parsed.firmware;
              break;
            }
          }
        }
        if (detected) break;
      }

      const check = detectFirmwareMismatch(this.firmware, detected);
      return { matched: check.matched, detected, message: check.message };
    }

    _processChunk(value) {
      const isMsp = this.firmware === "betaflight" || this.firmware === "inav";
      const isMav = this.firmware === "ardupilot" || this.firmware === "px4";

      if (isMsp) {
        for (const b of value) this.queue.push(b);
        for (const f of parseMspFrames(this.queue)) {
          if (f.cmd === MSP_STATUS) this.armState = decodeMspStatusArmed(f.payload);
          else if (f.cmd === MSP_RAW_IMU) this.lastImu = decodeMspRawImu(f.payload);
          else if (f.cmd === MSP_ATTITUDE) { this.lastAtt = decodeMspAttitude(f.payload); this.hasAtt = true; }
          if (this.lastImu && this.hasAtt) {
            this.onSample?.({
              time_s: (performance.now() - this.t0) / 1000.0,
              ...this.lastImu,
              ...this.lastAtt,
              source: `${this.firmware}_msp`,
              has_attitude: true,
              arm_state: this.armState,
            });
          }
        }
      } else if (isMav) {
        for (const b of value) this.queue.push(b);
        for (const f of parseMavlinkFrames(this.queue)) {
          let emit = false;
          if (f.msgId === 0) {
            this.armState = decodeMavlinkHeartbeat(f.payload).arm_state;
          } else if (f.msgId === 105) { this.lastImu = decodeMavlinkHighresImu(f.payload); emit = true; }
          else if (f.msgId === 26 || f.msgId === 116) { this.lastImu = decodeMavlinkScaledImu(f.payload); emit = true; }
          else if (f.msgId === 27 && !this.lastImu) { this.lastImu = decodeMavlinkRawImu(f.payload); emit = true; }
          else if (f.msgId === 30) { this.lastAtt = decodeMavlinkAttitude(f.payload); this.hasAtt = true; }

          if (emit && this.lastImu) {
            const now = performance.now();
            const dt = Math.max(0.002, Math.min(0.2, (now - this.lastImuT) / 1000.0));
            this.lastImuT = now;
            if (!this.hasAtt) {
              this.lastAtt = complementaryStep(
                this.lastAtt, this.lastImu.gx, this.lastImu.gy, this.lastImu.gz,
                this.lastImu.ax, this.lastImu.ay, this.lastImu.az, dt
              );
            }
            this.onSample?.({
              time_s: (now - this.t0) / 1000.0,
              ...this.lastImu,
              ...this.lastAtt,
              source: `mavlink_${this.firmware}`,
              has_attitude: this.hasAtt,
              arm_state: this.armState,
            });
          }
        }
      } else {
        this.textBuf += new TextDecoder().decode(value);
        const lines = this.textBuf.split("\n");
        this.textBuf = lines.pop() || "";
        for (const ln of lines) {
          const now = performance.now();
          const dt = Math.max(0.002, Math.min(0.2, (now - this.lastTextSampleT) / 1000.0));
          const parsed = parseEsp32Line(ln, this.lastAtt, dt);
          if (parsed.armState) this.armState = parsed.armState;
          if (parsed.sample) {
            this.lastTextSampleT = now;
            this.lastAtt = { roll_deg: parsed.sample.roll_deg, pitch_deg: parsed.sample.pitch_deg, yaw_deg: parsed.sample.yaw_deg };
            if (parsed.sample.arm_state === "unknown") parsed.sample.arm_state = this.armState;
            this.onSample?.(parsed.sample);
          }
        }
      }
    }

    async _startReadLoop() {
      try {
        while (this.running && this.reader) {
          const pending = this._pendingRead || this.reader.read();
          this._pendingRead = null;
          const { value, done } = await pending;
          if (done) {
            if (this.running) this.onDisconnect?.("DISCONNECT WARNING: USB serial stream closed.");
            break;
          }
          if (value) this._processChunk(value);
        }
      } catch (err) {
        if (this.running) {
          this.onDisconnect?.(`DISCONNECT WARNING: USB read failure (${err?.message || err}).`);
        }
      }
    }

    async disconnect() {
      this.running = false;
      if (this._pollTimer) { clearInterval(this._pollTimer); this._pollTimer = null; }
      if (this._onNavDisconnect && typeof navigator !== "undefined" && navigator.serial) {
        navigator.serial.removeEventListener("disconnect", this._onNavDisconnect);
      }
      await this._closeStreamOnly();
      this.port = null;
    }
  }

  const exported = {
    ALLOWED_MSP_READ_COMMANDS,
    MSP_STATUS,
    buildMspRequest,
    parseMspFrames,
    decodeMspFcVariant,
    decodeMspStatusArmed,
    decodeMspRawImu,
    decodeMspAttitude,
    buildMavlinkRequestDataStream,
    parseMavlinkFrames,
    decodeMavlinkHeartbeat,
    decodeMavlinkScaledImu,
    decodeMavlinkRawImu,
    decodeMavlinkHighresImu,
    decodeMavlinkAttitude,
    parseEsp32Line,
    detectFirmwareMismatch,
    WebSerialIMUClient,
  };

  if (typeof module !== "undefined" && module.exports) module.exports = exported;
  root.GyroWebSerial = exported;
})(typeof window !== "undefined" ? window : globalThis);

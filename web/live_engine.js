/**
 * Browser-side Simulator + Live IMU Diagnostic Evaluators (Calibration, Guided Tilt, Angle Hold).
 * Mirrors gyrocheck/adapters/simulator.py and gyrocheck/live_diagnostics.py so Simulator and
 * Web Serial USB testing run completely statelessly without server reliance on Vercel.
 */
(function (root) {
  const GRAVITY = 9.80665;
  const RAD_TO_DEG = 180.0 / Math.PI;

  const DEFAULT_LIVE_CFG = {
    angle_tolerance_deg: 3.0,
    angle_hold_seconds: 2.0,
    disconnect_timeout_s: 1.5,
    still_gyro_noise_max_dps: 2.5,
    still_accel_noise_max_mps2: 0.60,
    still_gyro_drift_max_dps_per_s: 1.0,
    still_level_tilt_max_deg: 6.0,
    still_gravity_error_max_mps2: 1.2,
    tilt_min_angle_deg: 12.0,
    tilt_min_rate_dps: 15.0,
    tilt_cross_axis_max_ratio: 0.55,
    frozen_std_epsilon: 1e-5,
    hover_duration_s: 5.0,
    hover_max_gyro_drift_dps: 2.0,
    hover_max_gyro_noise_dps: 2.5,
    hover_max_accel_tilt_deg: 6.0,
    forward_hold_duration_s: 3.0,
    forward_min_pitch_deg: 12.0,
    step_movement_timeout_s: 4.5,
  };

  function wrap180(deg) {
    return ((((deg + 180.0) % 360.0) + 360.0) % 360.0) - 180.0;
  }

  function foldPitch90(deg) {
    const w = wrap180(deg);
    if (w > 90.0) return 180.0 - w;
    if (w < -90.0) return -180.0 - w;
    return w;
  }

  function accelToTiltDeg(ax, ay, az) {
    const denomR = (Math.abs(az) > 1e-6 || Math.abs(ay) > 1e-6) ? -az : 1.0;
    const roll = Math.atan2(-ay, denomR) * RAD_TO_DEG;
    const pitch = Math.atan2(ax, Math.sqrt(ay * ay + az * az) + 1e-9) * RAD_TO_DEG;
    return { roll, pitch };
  }

  function mean(arr) {
    return arr.reduce((a, b) => a + b, 0) / Math.max(arr.length, 1);
  }

  function std(arr) {
    if (arr.length < 2) return 0;
    const m = mean(arr);
    return Math.sqrt(mean(arr.map((x) => (x - m) * (x - m))));
  }

  function slopeAbs(tArr, yArr) {
    if (tArr.length < 2) return 0;
    const t0 = tArr[0];
    const xs = tArr.map((t) => t - t0);
    const xm = mean(xs), ym = mean(yArr);
    let num = 0, den = 0;
    for (let i = 0; i < xs.length; i++) {
      num += (xs[i] - xm) * (yArr[i] - ym);
      den += (xs[i] - xm) * (xs[i] - xm);
    }
    return den > 1e-9 ? Math.abs(num / den) : 0;
  }

  function gaussRandom(sigma) {
    const u1 = Math.max(1e-12, Math.random());
    const u2 = Math.random();
    return sigma * Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
  }

  // ---------------- BROWSER SIMULATOR ----------------
  class BrowserSimulator {
    constructor(selectedFirmware = "simulator", simulatedFirmwareOverride = null, rateHz = 50.0) {
      this.selectedFirmware = selectedFirmware;
      this.simulatedFirmwareOverride = simulatedFirmwareOverride || null;
      this.rateHz = rateHz;
      this.connected = false;
      this.motionMode = "still";
      this.faultMode = "none";
      this.armMode = "disarmed";
      this.targetPose = { roll: 0, pitch: 0, yaw: 0 };
      this.roll = 0; this.pitch = 0; this.yaw = 0;
      this.t0 = performance.now();
      this.lastT = this.t0;
      this.motionStartT = this.t0;
      this.motionStartYaw = 0;
      this.frozenSample = null;
      this.driftAccum = [0, 0, 0];
    }

    connect() {
      this.t0 = performance.now();
      this.lastT = this.t0;
      const detected = this.simulatedFirmwareOverride || this.selectedFirmware;
      if (this.simulatedFirmwareOverride && this.simulatedFirmwareOverride !== this.selectedFirmware && this.selectedFirmware !== "simulator") {
        this.connected = false;
        return {
          connected: false,
          blocked: true,
          detected_firmware: detected,
          details: `Firmware mismatch: selected ${this.selectedFirmware}, but virtual target reported ${detected}. Testing blocked.`,
        };
      }
      this.connected = true;
      return {
        connected: true,
        blocked: false,
        detected_firmware: detected,
        details: `Connected to Browser Simulator (${detected})`,
      };
    }

    disconnect() { this.connected = false; }

    setMotion(mode, pose = {}) {
      this.motionMode = mode;
      this.motionStartT = performance.now();
      this.motionStartYaw = this.yaw;
      if (pose.roll !== undefined) this.targetPose.roll = Number(pose.roll) || 0;
      if (pose.pitch !== undefined) this.targetPose.pitch = Number(pose.pitch) || 0;
      if (pose.yaw !== undefined) this.targetPose.yaw = Number(pose.yaw) || 0;
    }

    setFault(faultMode) {
      this.faultMode = faultMode;
      if (faultMode !== "frozen") this.frozenSample = null;
      if (faultMode !== "drift") this.driftAccum = [0, 0, 0];
    }

    resetOrientation() {
      this.roll = 0;
      this.pitch = 0;
      this.yaw = 0;
      this.driftAccum = [0, 0, 0];
    }

    setArmMode(armMode) {
      this.armMode = armMode || "disarmed";
    }

    _desiredPose(nowMs) {
      const dtM = Math.max(0, (nowMs - this.motionStartT) / 1000.0);
      const ramp = Math.sin(Math.min(dtM / 1.1, 1.0) * (Math.PI / 2.0));
      switch (this.motionMode) {
        case "guided_hover":   return { r: 0, p: 0, y: this.yaw };
        case "guided_front":   return { r: 0, p: -24.0 * ramp, y: this.yaw };
        case "guided_back":    return { r: 0, p: 24.0 * ramp, y: this.yaw };
        case "guided_left":  return { r: -24.0 * ramp, p: 0, y: this.yaw };
        case "guided_right": return { r: 24.0 * ramp, p: 0, y: this.yaw };
        case "guided_cw":    return { r: 0, p: 0, y: wrap180(this.motionStartYaw + 26.0 * dtM) };
        case "guided_ccw":   return { r: 0, p: 0, y: wrap180(this.motionStartYaw - 26.0 * dtM) };
        case "manual_pose":  return { r: this.targetPose.roll, p: this.targetPose.pitch, y: this.targetPose.yaw };
        default:             return { r: 0, p: 0, y: this.yaw };
      }
    }

    readSample() {
      if (!this.connected || this.faultMode === "disconnect") return null;
      const now = performance.now();
      const dt = Math.max(1.0 / this.rateHz, Math.min(0.1, (now - this.lastT) / 1000.0));
      this.lastT = now;
      const tRel = (now - this.t0) / 1000.0;

      if (this.faultMode === "frozen" && this.frozenSample) {
        return { ...this.frozenSample, time_s: tRel };
      }

      let des = this._desiredPose(now);
      if (this.faultMode === "no_response") des = { r: 0, p: 0, y: this.yaw };

      const alpha = Math.min(1.0, dt * 8.0);
      const newR = this.roll + alpha * (des.r - this.roll);
      const newP = this.pitch + alpha * (des.p - this.pitch);
      const newY = wrap180(this.yaw + alpha * wrap180(des.y - this.yaw));

      let gx = (newR - this.roll) / dt;
      let gy = (newP - this.pitch) / dt;
      let gz = wrap180(newY - this.yaw) / dt;

      this.roll = newR; this.pitch = newP; this.yaw = newY;

      let rOut = newR, pOut = newP, yOut = newY;
      if (this.faultMode === "wrong_direction") {
        gx = -gx; gy = -gy; gz = -gz;
        rOut = -newR; pOut = -newP; yOut = wrap180(-newY);
      }

      const rRad = (rOut * Math.PI) / 180.0;
      const pRad = (pOut * Math.PI) / 180.0;
      const ax = GRAVITY * Math.sin(pRad);
      const ay = -GRAVITY * Math.cos(pRad) * Math.sin(rRad);
      const az = -GRAVITY * Math.cos(pRad) * Math.cos(rRad);

      const gSig = this.faultMode === "noise" ? 11.5 : 0.30;
      const aSig = this.faultMode === "noise" ? 2.8 : 0.08;

      if (this.faultMode === "drift") {
        const bias = [2.2, -1.8, 3.8];
        this.driftAccum[0] += bias[0] * dt;
        this.driftAccum[1] += bias[1] * dt;
        this.driftAccum[2] += bias[2] * dt;
        gx += bias[0]; gy += bias[1]; gz += bias[2];
        rOut = wrap180(rOut + this.driftAccum[0]);
        pOut = foldPitch90(pOut + this.driftAccum[1]);
        yOut = wrap180(yOut + this.driftAccum[2]);
      } else {
        rOut = wrap180(rOut);
        pOut = foldPitch90(pOut);
        yOut = wrap180(yOut);
      }

      const sample = {
        time_s: tRel,
        gx: gx + gaussRandom(gSig),
        gy: gy + gaussRandom(gSig),
        gz: gz + gaussRandom(gSig),
        ax: ax + gaussRandom(aSig),
        ay: ay + gaussRandom(aSig),
        az: az + gaussRandom(aSig),
        roll_deg: rOut,
        pitch_deg: pOut,
        yaw_deg: yOut,
        source: "browser_simulator",
        has_attitude: true,
        arm_state: this.armMode,
      };
      if (this.faultMode === "frozen") this.frozenSample = sample;
      return sample;
    }
  }

  // ---------------- LIVE DIAGNOSTIC EVALUATORS ----------------
  function evaluateCalibration(samples, cfg = DEFAULT_LIVE_CFG) {
    const lt = { ...DEFAULT_LIVE_CFG, ...(cfg || {}) };
    if (samples.length < 15) {
      return {
        calibrated: false,
        gyro_bias_dps: [0, 0, 0],
        accel_offset_deg: [0, 0],
        gyro: { sensor: "gyro", status: "grey", reason: "unclear", message: "Too few samples collected; hold steady and retry." },
        accelerometer: { sensor: "accelerometer", status: "grey", reason: "unclear", message: "Too few samples collected; hold steady and retry." },
      };
    }

    const tArr = samples.map((s) => s.time_s);
    const gxA = samples.map((s) => s.gx), gyA = samples.map((s) => s.gy), gzA = samples.map((s) => s.gz);
    const axA = samples.map((s) => s.ax), ayA = samples.map((s) => s.ay), azA = samples.map((s) => s.az);
    const dtSpan = tArr[tArr.length - 1] - tArr[0];

    const gStdMax = Math.max(std(gxA), std(gyA), std(gzA));
    const gSlopeMax = dtSpan > 1e-3 ? Math.max(slopeAbs(tArr, gxA), slopeAbs(tArr, gyA), slopeAbs(tArr, gzA)) : 0;
    const gBias = [mean(gxA), mean(gyA), mean(gzA)];

    let gOut;
    if (gStdMax < lt.frozen_std_epsilon || dtSpan <= 1e-6) {
      gOut = { sensor: "gyro", status: "red", reason: "frozen", message: "Gyroscope values are frozen (zero variance)." };
    } else if (gStdMax > lt.still_gyro_noise_max_dps) {
      gOut = { sensor: "gyro", status: "red", reason: "noise", message: `Gyro noise/motion too high while still (std=${gStdMax.toFixed(2)} deg/s).` };
    } else if (gSlopeMax > lt.still_gyro_drift_max_dps_per_s) {
      gOut = { sensor: "gyro", status: "red", reason: "drift", message: `Excessive gyro bias drift (${gSlopeMax.toFixed(2)} deg/s^2) while stationary.` };
    } else {
      gOut = {
        sensor: "gyro",
        status: "green",
        reason: "none",
        message: `Still gyro calibration passed (bias=${gBias[0].toFixed(2)}, ${gBias[1].toFixed(2)}, ${gBias[2].toFixed(2)} deg/s).`,
      };
    }

    const aStdMax = Math.max(std(axA), std(ayA), std(azA));
    const aMean = [mean(axA), mean(ayA), mean(azA)];
    const gravNorm = Math.sqrt(aMean[0] ** 2 + aMean[1] ** 2 + aMean[2] ** 2);
    const gravErr = Math.abs(gravNorm - GRAVITY);
    const tilt = accelToTiltDeg(aMean[0], aMean[1], aMean[2]);
    const maxTilt = Math.max(Math.abs(tilt.roll), Math.abs(tilt.pitch));

    let aOut;
    if (aStdMax < lt.frozen_std_epsilon) {
      aOut = { sensor: "accelerometer", status: "red", reason: "frozen", message: "Accelerometer values are frozen (zero variance)." };
    } else if (aStdMax > lt.still_accel_noise_max_mps2) {
      aOut = { sensor: "accelerometer", status: "red", reason: "noise", message: `Accelerometer noise too high while still (std=${aStdMax.toFixed(2)} m/s^2).` };
    } else if (gravErr > lt.still_gravity_error_max_mps2) {
      aOut = { sensor: "accelerometer", status: "red", reason: "drift", message: `Gravity norm error (${gravNorm.toFixed(2)} vs 9.81 m/s^2).` };
    } else if (maxTilt > lt.still_level_tilt_max_deg) {
      aOut = { sensor: "accelerometer", status: "red", reason: "wrong_direction", message: `Drone is not level (roll=${tilt.roll.toFixed(1)}°, pitch=${tilt.pitch.toFixed(1)}°).` };
    } else {
      aOut = {
        sensor: "accelerometer",
        status: "green",
        reason: "none",
        message: `Level accelerometer calibration passed (|g|=${gravNorm.toFixed(2)} m/s^2, offset r=${tilt.roll.toFixed(1)}°, p=${tilt.pitch.toFixed(1)}°).`,
      };
    }

    const ok = gOut.status === "green" && aOut.status === "green";
    return {
      calibrated: ok,
      gyro_bias_dps: gOut.status === "green" ? gBias : [0, 0, 0],
      accel_offset_deg: aOut.status === "green" ? [tilt.roll, tilt.pitch] : [0, 0],
      gyro: gOut,
      accelerometer: aOut,
    };
  }

  function evaluateGuidedTilt(direction, samples, cal, cfg = DEFAULT_LIVE_CFG) {
    const lt = { ...DEFAULT_LIVE_CFG, ...(cfg || {}) };
    if (samples.length < 12) {
      const msg = "Not enough samples captured for evaluation; retry step.";
      return {
        direction,
        no_movement: false,
        gyro: { sensor: "gyro", status: "grey", reason: "unclear", message: msg },
        accelerometer: { sensor: "accelerometer", status: "grey", reason: "unclear", message: msg },
      };
    }

    // Hover (stay still): PASS only if drift and noise stay within editable limits
    if (direction === "hover") {
      const bias = (cal && cal.gyro_bias_dps) || [0, 0, 0];
      const aOff = (cal && cal.accel_offset_deg) || [0, 0];
      const gx = samples.map((s) => s.gx - bias[0]);
      const gy = samples.map((s) => s.gy - bias[1]);
      const gz = samples.map((s) => s.gz - bias[2]);
      const gNoise = Math.max(std(samples.map((s) => s.gx)), std(samples.map((s) => s.gy)), std(samples.map((s) => s.gz)));
      const gDrift = Math.max(Math.abs(mean(gx)), Math.abs(mean(gy)), Math.abs(mean(gz)));

      let gOut;
      if (gNoise < lt.frozen_std_epsilon) {
        gOut = { sensor: "gyro", status: "red", reason: "frozen", message: "Gyro output frozen during Hover check." };
      } else if (gNoise > lt.hover_max_gyro_noise_dps) {
        gOut = { sensor: "gyro", status: "red", reason: "noise", message: `Gyro noise too high for Hover (std=${gNoise.toFixed(2)} > ${lt.hover_max_gyro_noise_dps.toFixed(1)} deg/s).` };
      } else if (gDrift > lt.hover_max_gyro_drift_dps) {
        gOut = { sensor: "gyro", status: "red", reason: "drift", message: `Gyro drift too high during Hover (${gDrift.toFixed(2)} > ${lt.hover_max_gyro_drift_dps.toFixed(1)} deg/s).` };
      } else {
        gOut = { sensor: "gyro", status: "green", reason: "none", message: `Hover gyro passed (drift=${gDrift.toFixed(2)} deg/s, noise=${gNoise.toFixed(2)} deg/s).` };
      }

      const aNoise = Math.max(std(samples.map((s) => s.ax)), std(samples.map((s) => s.ay)), std(samples.map((s) => s.az)));
      const maxTilt = Math.max(...samples.map((s) => {
        const t = accelToTiltDeg(s.ax, s.ay, s.az);
        return Math.max(Math.abs(t.roll - aOff[0]), Math.abs(t.pitch - aOff[1]));
      }));
      let aOut;
      if (aNoise < lt.frozen_std_epsilon) {
        aOut = { sensor: "accelerometer", status: "red", reason: "frozen", message: "Accelerometer output frozen during Hover check." };
      } else if (maxTilt > lt.hover_max_accel_tilt_deg) {
        aOut = { sensor: "accelerometer", status: "red", reason: "drift", message: `Drone did not stay level during Hover (max tilt=${maxTilt.toFixed(1)}° > ${lt.hover_max_accel_tilt_deg.toFixed(1)}°).` };
      } else if (aNoise > lt.still_accel_noise_max_mps2) {
        aOut = { sensor: "accelerometer", status: "red", reason: "noise", message: `Accelerometer noise too high during Hover (std=${aNoise.toFixed(2)} m/s²).` };
      } else {
        aOut = { sensor: "accelerometer", status: "green", reason: "none", message: `Hover accel passed (max tilt=${maxTilt.toFixed(1)}°, noise=${aNoise.toFixed(2)} m/s²).` };
      }
      return { direction, no_movement: false, gyro: gOut, accelerometer: aOut };
    }

    const specs = {
      front:   { idx: 1, sign: -1, label: "Pitch Forward (Nose Down)" },
      back:    { idx: 1, sign: +1, label: "Pitch Back (Nose Up)" },
      left:    { idx: 0, sign: -1, label: "Roll Left" },
      right:   { idx: 0, sign: +1, label: "Roll Right" },
      cw:      { idx: 2, sign: +1, label: "Yaw Clockwise" },
      ccw:     { idx: 2, sign: -1, label: "Yaw Anticlockwise" },
    };
    const spec = specs[direction];
    const bias = (cal && cal.gyro_bias_dps) || [0, 0, 0];
    const aOff = (cal && cal.accel_offset_deg) || [0, 0];

    const integ = [0, 0, 0];
    let peakDisp = 0, peakRate = 0;
    const axisRates = [];
    const dispSeries = [];

    for (let i = 0; i < samples.length; i++) {
      const s = samples[i];
      const dt = i === 0 ? 0.02 : Math.max(0.001, Math.min(0.2, s.time_s - samples[i - 1].time_s));
      const gCal = [s.gx - bias[0], s.gy - bias[1], s.gz - bias[2]];
      for (let k = 0; k < 3; k++) integ[k] += gCal[k] * dt;
      axisRates.push(gCal[spec.idx]);
      dispSeries.push(integ[spec.idx]);
      if (Math.abs(integ[spec.idx]) >= Math.abs(peakDisp)) peakDisp = integ[spec.idx];
      if (Math.abs(gCal[spec.idx]) >= Math.abs(peakRate)) peakRate = gCal[spec.idx];
    }

    const gStdMax = Math.max(
      std(samples.map((s) => s.gx)),
      std(samples.map((s) => s.gy)),
      std(samples.map((s) => s.gz))
    );
    const diffs = [];
    for (let i = 1; i < axisRates.length; i++) diffs.push(Math.abs(axisRates[i] - axisRates[i - 1]));
    diffs.sort((a, b) => a - b);
    const noiseLevel = diffs.length ? diffs[Math.floor(diffs.length / 2)] : 0;
    const otherDisp = Math.max(...[0, 1, 2].filter((k) => k !== spec.idx).map((k) => Math.abs(integ[k])));

    let gOut;
    if (gStdMax < lt.frozen_std_epsilon) {
      gOut = { sensor: "gyro", status: "red", reason: "frozen", message: "Gyro output frozen during tilt." };
    } else if (noiseLevel > lt.still_gyro_noise_max_dps * 3.0 && Math.abs(peakDisp) < lt.tilt_min_angle_deg) {
      gOut = { sensor: "gyro", status: "red", reason: "noise", message: `Excessive gyro noise masked ${spec.label}.` };
    } else if (Math.abs(peakDisp) < 3.5 && Math.abs(peakRate) < 4.5) {
      gOut = { sensor: "gyro", status: "red", reason: "no_response", message: `No gyro response detected for ${spec.label}.` };
    } else if (peakDisp * spec.sign < -0.5 * lt.tilt_min_angle_deg) {
      gOut = { sensor: "gyro", status: "red", reason: "wrong_direction", message: `Gyro moved opposite to ${spec.label} (${peakDisp.toFixed(1)}°).` };
    } else if (Math.abs(peakDisp) >= lt.tilt_min_angle_deg * 0.8 && peakDisp * spec.sign > 0) {
      if (otherDisp > Math.abs(peakDisp) * (1.0 + lt.tilt_cross_axis_max_ratio) && otherDisp > lt.tilt_min_angle_deg) {
        gOut = { sensor: "gyro", status: "grey", reason: "unclear", message: `Cross-axis motion (${otherDisp.toFixed(1)}°) obscured ${spec.label}; retry.` };
      } else {
        gOut = { sensor: "gyro", status: "green", reason: "none", message: `Gyro responded cleanly for ${spec.label} (peak ${peakDisp.toFixed(1)}°, ${peakRate.toFixed(1)} deg/s).` };
      }
    } else {
      gOut = { sensor: "gyro", status: "grey", reason: "unclear", message: `Tilt too small/unclear (${peakDisp.toFixed(1)}°; need >= ${lt.tilt_min_angle_deg}°). Retry.` };
    }

    const aStdMax = Math.max(
      std(samples.map((s) => s.ax)),
      std(samples.map((s) => s.ay)),
      std(samples.map((s) => s.az))
    );
    let aOut;
    if (aStdMax < lt.frozen_std_epsilon) {
      aOut = { sensor: "accelerometer", status: "red", reason: "frozen", message: "Accelerometer output frozen during tilt." };
    } else if (direction === "cw" || direction === "ccw") {
      const gravErrs = samples.map((s) => Math.abs(Math.sqrt(s.ax ** 2 + s.ay ** 2 + s.az ** 2) - GRAVITY));
      const maxGravErr = Math.max(...gravErrs);
      if (maxGravErr > lt.still_gravity_error_max_mps2 * 1.8) {
        aOut = { sensor: "accelerometer", status: "grey", reason: "unclear", message: "Gravity magnitude varied; keep drone flat during yaw." };
      } else {
        aOut = { sensor: "accelerometer", status: "green", reason: "none", message: "Accelerometer stayed level & responsive during yaw rotation." };
      }
    } else {
      const tilts = samples.map((s) => {
        const t = accelToTiltDeg(s.ax, s.ay, s.az);
        return [t.roll - aOff[0], t.pitch - aOff[1]];
      });
      const base0 = tilts[0][spec.idx];
      let accDisp = 0, otherAcc = 0;
      for (const row of tilts) {
        const d = row[spec.idx] - base0;
        const od = Math.abs(row[1 - spec.idx] - tilts[0][1 - spec.idx]);
        if (Math.abs(d) >= Math.abs(accDisp)) accDisp = d;
        if (od > otherAcc) otherAcc = od;
      }
      if (Math.abs(accDisp) < 3.0) {
        aOut = { sensor: "accelerometer", status: "red", reason: "no_response", message: `No gravity tilt shift detected by accelerometer for ${spec.label}.` };
      } else if (accDisp * spec.sign < -0.5 * lt.tilt_min_angle_deg) {
        aOut = { sensor: "accelerometer", status: "red", reason: "wrong_direction", message: `Accelerometer tilted opposite to ${spec.label} (${accDisp.toFixed(1)}°).` };
      } else if (Math.abs(accDisp) >= lt.tilt_min_angle_deg * 0.8 && accDisp * spec.sign > 0) {
        if (otherAcc > Math.abs(accDisp) * (1.0 + lt.tilt_cross_axis_max_ratio) && otherAcc > lt.tilt_min_angle_deg) {
          aOut = { sensor: "accelerometer", status: "grey", reason: "unclear", message: `Off-axis accelerometer tilt (${otherAcc.toFixed(1)}°); retry ${spec.label}.` };
        } else {
          aOut = { sensor: "accelerometer", status: "green", reason: "none", message: `Accelerometer gravity vector confirmed ${spec.label} (${accDisp.toFixed(1)}°).` };
        }
      } else {
        aOut = { sensor: "accelerometer", status: "grey", reason: "unclear", message: `Accelerometer tilt too small (${accDisp.toFixed(1)}°); tilt further.` };
      }
    }

    const noMovement = (gOut.reason === "no_response" && (direction === "cw" || direction === "ccw" || aOut.reason === "no_response"))
      || (gOut.reason === "no_response" && direction !== "hover");
    return { direction, no_movement: noMovement, gyro: gOut, accelerometer: aOut };
  }

  class AngleHoldTracker {
    constructor(axis, targetDeg, toleranceDeg, holdSeconds, calibration, startSample, cfg = DEFAULT_LIVE_CFG) {
      this.axis = axis;
      this.targetDeg = Number(targetDeg);
      this.toleranceDeg = Number(toleranceDeg);
      this.holdSeconds = Number(holdSeconds);
      this.calibration = calibration || { gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
      this.cfg = { ...DEFAULT_LIVE_CFG, ...(cfg || {}) };

      this.startTimeS = startSample.time_s;
      this.lastTimeS = startSample.time_s;
      this.startYawDeg = startSample.yaw_deg;
      this.gyroRelDeg = 0;
      this.lastAccelDeg = this.axis === "yaw" ? null : 0;
      this.elapsedS = 0;
      this.gyroHoldS = 0;
      this.accelHoldS = 0;
      this.gyroPassed = false;
      this.accelPassed = false;
      this.completed = false;
      this.capturedAt = null;
      this.samples = [startSample];
    }

    update(sample) {
      if (this.completed) return this.snapshot();

      this.samples.push(sample);
      const dt = Math.max(0.001, Math.min(0.2, sample.time_s - this.lastTimeS));
      this.lastTimeS = sample.time_s;
      this.elapsedS = Math.max(0, sample.time_s - this.startTimeS);

      const bias = this.calibration.gyro_bias_dps || [0, 0, 0];
      const aOff = this.calibration.accel_offset_deg || [0, 0];
      const tilt = accelToTiltDeg(sample.ax, sample.ay, sample.az);

      // Separate sensor estimates: pure integrated calibrated gyro rate vs gravity-vector accel
      if (this.axis === "roll") {
        this.gyroRelDeg = wrap180(this.gyroRelDeg + (sample.gx - bias[0]) * dt);
        this.lastAccelDeg = wrap180(tilt.roll - aOff[0]);
      } else if (this.axis === "pitch") {
        this.gyroRelDeg = foldPitch90(this.gyroRelDeg + (sample.gy - bias[1]) * dt);
        this.lastAccelDeg = foldPitch90(tilt.pitch - aOff[1]);
      } else {
        // Yaw from integrated gyro rate only; 3-axis accelerometer cannot observe absolute Yaw
        this.gyroRelDeg = wrap180(this.gyroRelDeg + (sample.gz - bias[2]) * dt);
        this.lastAccelDeg = null;
      }

      const gErr = (this.axis === "roll" || this.axis === "yaw")
        ? Math.abs(wrap180(this.gyroRelDeg - this.targetDeg))
        : Math.abs(this.gyroRelDeg - this.targetDeg);
      if (gErr <= this.toleranceDeg) {
        this.gyroHoldS += dt;
        if (this.gyroHoldS >= this.holdSeconds) this.gyroPassed = true;
      } else {
        this.gyroHoldS = 0;
      }

      if (this.axis === "yaw") {
        const aMag = Math.sqrt(sample.ax ** 2 + sample.ay ** 2 + sample.az ** 2);
        if (Math.abs(aMag - GRAVITY) <= this.cfg.still_gravity_error_max_mps2 * 1.5) this.accelHoldS += dt;
        else this.accelHoldS = 0;
        if (this.gyroPassed && this.accelHoldS >= this.holdSeconds * 0.8) this.accelPassed = true;
      } else if (this.lastAccelDeg !== null) {
        const aErr = this.axis === "roll"
          ? Math.abs(wrap180(this.lastAccelDeg - this.targetDeg))
          : Math.abs(this.lastAccelDeg - this.targetDeg);
        if (aErr <= this.toleranceDeg) {
          this.accelHoldS += dt;
          if (this.accelHoldS >= this.holdSeconds) this.accelPassed = true;
        } else {
          this.accelHoldS = 0;
        }
      }

      // Lock verdict automatically once hold completes:
      // - PASS immediately when held continuously within tolerance for holdSeconds
      // - FAIL immediately at holdSeconds if currently outside tolerance
      // - Hard cap at holdSeconds + 2.0s if never stabilized
      if (this.gyroPassed || (this.elapsedS >= this.holdSeconds && gErr > this.toleranceDeg) || this.elapsedS >= this.holdSeconds + 2.0) {
        this.completed = true;
        this.capturedAt = new Date().toLocaleTimeString();
      }

      return this.snapshot();
    }

    snapshot() {
      const outcomes = this.evaluateOutcomes(!this.completed, this.lastAccelDeg);
      return {
        axis: this.axis,
        target_deg: this.targetDeg,
        tolerance_deg: this.toleranceDeg,
        hold_seconds: this.holdSeconds,
        elapsed_s: Number(this.elapsedS.toFixed(2)),
        completed: this.completed,
        captured_at: this.capturedAt,
        gyro_measured_deg: Number(this.gyroRelDeg.toFixed(2)),
        accel_measured_deg: this.lastAccelDeg !== null ? Number(this.lastAccelDeg.toFixed(2)) : null,
        accel_observable: this.axis !== "yaw",
        gyro_hold_s: Number(this.gyroHoldS.toFixed(2)),
        accel_hold_s: Number(this.accelHoldS.toFixed(2)),
        gyro_passed: this.gyroPassed,
        accel_passed: this.accelPassed,
        gyro_outcome: outcomes.gyro,
        accel_outcome: outcomes.accelerometer,
      };
    }

    evaluateOutcomes(inProgress = false, lastAccelVal = null) {
      const eps = this.cfg.frozen_std_epsilon;
      const gFrozen = this.samples.length >= 8 && Math.max(
        std(this.samples.map((s) => s.gx)),
        std(this.samples.map((s) => s.gy)),
        std(this.samples.map((s) => s.gz))
      ) < eps;
      const aFrozen = this.samples.length >= 8 && Math.max(
        std(this.samples.map((s) => s.ax)),
        std(this.samples.map((s) => s.ay)),
        std(this.samples.map((s) => s.az))
      ) < eps;

      const finished = (!inProgress) || this.completed;

      let gOut;
      if (gFrozen) gOut = { sensor: "gyro", status: "red", reason: "frozen", message: "FAIL: Gyroscope frozen during angle test." };
      else if (this.gyroPassed) gOut = { sensor: "gyro", status: "green", reason: "none", message: `PASS: Held ${this.axis} within ${this.targetDeg}° ± ${this.toleranceDeg}° for ${this.holdSeconds}s.` };
      else if (finished) {
        if (Math.abs(this.gyroRelDeg) < 2.0 && Math.abs(this.targetDeg) >= 5.0) {
          gOut = { sensor: "gyro", status: "red", reason: "no_response", message: `FAIL: No response toward ${this.targetDeg}°. (measured ${this.gyroRelDeg.toFixed(2)}°)` };
        } else if (this.targetDeg !== 0 && this.gyroRelDeg * this.targetDeg < -Math.abs(this.targetDeg) * 0.3) {
          gOut = { sensor: "gyro", status: "red", reason: "wrong_direction", message: `FAIL: Moved opposite (${this.gyroRelDeg.toFixed(2)}° vs ${this.targetDeg}°).` };
        } else {
          gOut = { sensor: "gyro", status: "red", reason: "drift", message: `FAIL: Outside ±${this.toleranceDeg}° tolerance after ${this.holdSeconds}s (measured ${this.gyroRelDeg.toFixed(2)}°).` };
        }
      } else {
        gOut = { sensor: "gyro", status: "grey", reason: "unclear", message: `INCOMPLETE: Hold ${this.axis} at ${this.targetDeg}° ± ${this.toleranceDeg}° (${this.elapsedS.toFixed(1)}/${this.holdSeconds.toFixed(1)}s).` };
      }

      const lastS = this.samples[this.samples.length - 1];
      const aOff = this.calibration.accel_offset_deg || [0, 0];
      const tNow = accelToTiltDeg(lastS.ax, lastS.ay, lastS.az);
      const aMeas = this.axis === "yaw"
        ? null
        : (lastAccelVal !== null ? lastAccelVal : (this.axis === "roll" ? tNow.roll - aOff[0] : tNow.pitch - aOff[1]));

      let aOut;
      if (aFrozen) aOut = { sensor: "accelerometer", status: "red", reason: "frozen", message: "FAIL: Accelerometer frozen during angle test." };
      else if (this.axis === "yaw") {
        aOut = { sensor: "accelerometer", status: "grey", reason: "none", message: "N/A (not observable on 3-axis accel)" };
      } else if (this.accelPassed) {
        aOut = { sensor: "accelerometer", status: "green", reason: "none", message: `PASS: Accel tilt held within ${this.targetDeg}° ± ${this.toleranceDeg}° for ${this.holdSeconds}s.` };
      } else if (finished) {
        if (Math.abs(aMeas) < 2.0 && Math.abs(this.targetDeg) >= 5.0) {
          aOut = { sensor: "accelerometer", status: "red", reason: "no_response", message: `FAIL: Accelerometer showed no tilt toward ${this.targetDeg}°. (measured ${aMeas.toFixed(2)}°)` };
        } else if (this.targetDeg !== 0 && aMeas * this.targetDeg < -Math.abs(this.targetDeg) * 0.3) {
          aOut = { sensor: "accelerometer", status: "red", reason: "wrong_direction", message: `FAIL: Accelerometer tilt opposite (${aMeas.toFixed(2)}° vs ${this.targetDeg}°).` };
        } else {
          aOut = { sensor: "accelerometer", status: "red", reason: "drift", message: `FAIL: Accel tilt outside ±${this.toleranceDeg}° after ${this.holdSeconds}s (measured ${aMeas.toFixed(2)}°).` };
        }
      } else {
        aOut = { sensor: "accelerometer", status: "grey", reason: "unclear", message: `INCOMPLETE: Accel hold ${this.elapsedS.toFixed(1)}/${this.holdSeconds.toFixed(1)}s (${aMeas.toFixed(2)}°).` };
      }

      return { gyro: gOut, accelerometer: aOut };
    }
  }

  const exported = {
    BrowserSimulator,
    evaluateCalibration,
    evaluateGuidedTilt,
    AngleHoldTracker,
    wrap180,
    foldPitch90,
    DEFAULT_LIVE_CFG,
  };
  if (typeof module !== "undefined" && module.exports) module.exports = exported;
  root.GyroLiveEngine = exported;
})(typeof window !== "undefined" ? window : globalThis);

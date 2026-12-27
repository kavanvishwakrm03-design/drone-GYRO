/**
 * Self-contained 3D perspective aircraft Canvas Renderer (zero CDN dependency).
 * Supports all 12 Drone Types, canonical FRD attitude (+roll right, +pitch nose up, +yaw CW),
 * full 360-degree mouse/touch orbit, scroll wheel zoom, Shift+Arrow rotation, and view reset.
 */
class Drone3DRenderer {
  constructor(canvas, opts = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.droneType = opts.droneType || "quadcopter";

    // Canonical FRD aircraft attitude (deg)
    this.rollDeg = 0;
    this.pitchDeg = 0;
    this.yawDeg = 0;
    this.propAngle = 0;

    // Interactive camera orbit (full 360 deg + zoom)
    this.defaultCam = { yawDeg: -24, pitchDeg: -22, zoom: 1.0 };
    this.camYawDeg = this.defaultCam.yawDeg;
    this.camPitchDeg = this.defaultCam.pitchDeg;
    this.camZoom = this.defaultCam.zoom;

    this._dragging = false;
    this._lastPtr = null;
    this._pinchDist = null;

    this._bindInteractions();
    this._loop = this._loop.bind(this);
    requestAnimationFrame(this._loop);
  }

  setDroneType(droneType) {
    this.droneType = droneType || "quadcopter";
  }

  setAttitude(rollDeg, pitchDeg, yawDeg) {
    this.rollDeg = Number(rollDeg) || 0;
    this.pitchDeg = Number(pitchDeg) || 0;
    this.yawDeg = Number(yawDeg) || 0;
  }

  nudgeCamera(dYawDeg, dPitchDeg) {
    this.camYawDeg = ((this.camYawDeg + dYawDeg + 540) % 360) - 180;
    this.camPitchDeg = ((this.camPitchDeg + dPitchDeg + 540) % 360) - 180;
  }

  adjustZoom(factor) {
    this.camZoom = Math.max(0.45, Math.min(2.8, this.camZoom * factor));
  }

  resetView() {
    this.camYawDeg = this.defaultCam.yawDeg;
    this.camPitchDeg = this.defaultCam.pitchDeg;
    this.camZoom = this.defaultCam.zoom;
  }

  _bindInteractions() {
    const c = this.canvas;
    if (!c) return;
    c.tabIndex = 0;
    c.style.touchAction = "none";

    c.addEventListener("mousedown", (e) => {
      this._dragging = true;
      this._lastPtr = { x: e.clientX, y: e.clientY };
      c.focus();
    });

    window.addEventListener("mousemove", (e) => {
      if (!this._dragging || !this._lastPtr) return;
      const dx = e.clientX - this._lastPtr.x;
      const dy = e.clientY - this._lastPtr.y;
      this._lastPtr = { x: e.clientX, y: e.clientY };
      this.nudgeCamera(dx * 0.55, -dy * 0.45);
    });

    window.addEventListener("mouseup", () => {
      this._dragging = false;
      this._lastPtr = null;
    });

    c.addEventListener("wheel", (e) => {
      e.preventDefault();
      this.adjustZoom(e.deltaY < 0 ? 1.09 : 0.91);
    }, { passive: false });

    c.addEventListener("touchstart", (e) => {
      if (e.touches.length === 1) {
        this._dragging = true;
        this._pinchDist = null;
        this._lastPtr = { x: e.touches[0].clientX, y: e.touches[0].clientY };
      } else if (e.touches.length === 2) {
        this._dragging = false;
        this._pinchDist = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY
        );
      }
    }, { passive: false });

    c.addEventListener("touchmove", (e) => {
      e.preventDefault();
      if (e.touches.length === 1 && this._dragging && this._lastPtr) {
        const dx = e.touches[0].clientX - this._lastPtr.x;
        const dy = e.touches[0].clientY - this._lastPtr.y;
        this._lastPtr = { x: e.touches[0].clientX, y: e.touches[0].clientY };
        this.nudgeCamera(dx * 0.65, -dy * 0.55);
      } else if (e.touches.length === 2 && this._pinchDist) {
        const dist = Math.hypot(
          e.touches[0].clientX - e.touches[1].clientX,
          e.touches[0].clientY - e.touches[1].clientY
        );
        if (dist > 0) this.adjustZoom(dist / this._pinchDist);
        this._pinchDist = dist;
      }
    }, { passive: false });

    c.addEventListener("touchend", () => {
      this._dragging = false;
      this._lastPtr = null;
      this._pinchDist = null;
    });
  }

  _rotateBodyFRD(pt, rDeg, pDeg, yDeg) {
    // 3-2-1 intrinsic aerospace FRD (X=fwd, Y=right, Z=down):
    // +roll = right wing down; +pitch = nose UP (-Z); +yaw = clockwise (+Y from +X)
    const r = (rDeg * Math.PI) / 180;
    const p = (pDeg * Math.PI) / 180;
    const y = (yDeg * Math.PI) / 180;

    const [x, yy, z] = pt;

    // 1. Roll about +X
    const cr = Math.cos(r), sr = Math.sin(r);
    const x1 = x;
    const y1 = yy * cr - z * sr;
    const z1 = yy * sr + z * cr;

    // 2. Pitch about +Y (+pitch rotates +X nose upward toward -Z)
    const cp = Math.cos(p), sp = Math.sin(p);
    const x2 = x1 * cp + z1 * sp;
    const y2 = y1;
    const z2 = -x1 * sp + z1 * cp;

    // 3. Yaw about +Z (+yaw rotates +X nose rightward/CW toward +Y)
    const cy = Math.cos(y), sy = Math.sin(y);
    const x3 = x2 * cy - y2 * sy;
    const y3 = x2 * sy + y2 * cy;
    const z3 = z2;

    return [x3, y3, z3];
  }

  _worldToCamera(pt3) {
    // Rotate world point by interactive camera azimuth (camYaw) and elevation (camPitch)
    const cy = (this.camYawDeg * Math.PI) / 180;
    const cp = (this.camPitchDeg * Math.PI) / 180;
    const [wx, wy, wz] = pt3;

    // Orbit horizontally around +Z
    const cosY = Math.cos(cy), sinY = Math.sin(cy);
    const vx = wx * cosY - wy * sinY;
    const vy = wx * sinY + wy * cosY;
    const vz = wz;

    // Orbit vertically around camera right axis
    const cosP = Math.cos(cp), sinP = Math.sin(cp);
    const cx = vx * cosP - vz * sinP;
    const cz = vx * sinP + vz * cosP;
    return [cx, vy, cz];
  }

  _project(worldPt, w, h) {
    const [cx, vy, cz] = this._worldToCamera(worldPt);
    const baseDist = 4.9 / this.camZoom;
    const dist = Math.max(0.9, baseDist - cx * 0.55);
    const scale = (360 * this.camZoom) / dist;
    return [w / 2 + vy * scale, h / 2 + cz * scale, dist];
  }

  _tfWorld(worldPt, w, h) {
    return this._project(worldPt, w, h);
  }

  _tfBody(bodyPt, w, h) {
    const worldPt = this._rotateBodyFRD(bodyPt, this.rollDeg, this.pitchDeg, this.yawDeg);
    return this._project(worldPt, w, h);
  }

  _drawLine(pA, pB, color, width = 3) {
    const { ctx } = this;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(pA[0], pA[1]);
    ctx.lineTo(pB[0], pB[1]);
    ctx.stroke();
  }

  _drawPolygon(pts, fillColor, strokeColor, lineWidth = 1.5) {
    if (!pts.length) return;
    const { ctx } = this;
    ctx.beginPath();
    pts.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
    ctx.closePath();
    if (fillColor) { ctx.fillStyle = fillColor; ctx.fill(); }
    if (strokeColor) { ctx.strokeStyle = strokeColor; ctx.lineWidth = lineWidth; ctx.stroke(); }
  }

  _drawRotorDisc(centerPt, radius, front = false, normalAxis = "z", w = 520, h = 300, spinSign = 1) {
    const { ctx } = this;
    const ringPts = [];
    for (let k = 0; k <= 18; k++) {
      const a = (k / 18) * Math.PI * 2;
      let dp;
      if (normalAxis === "x") dp = [0, radius * Math.cos(a), radius * Math.sin(a)];
      else if (normalAxis === "y") dp = [radius * Math.cos(a), 0, radius * Math.sin(a)];
      else dp = [radius * Math.cos(a), radius * Math.sin(a), 0];
      ringPts.push(this._tfBody([centerPt[0] + dp[0], centerPt[1] + dp[1], centerPt[2] + dp[2]], w, h));
    }

    ctx.strokeStyle = front ? "rgba(224, 106, 0, 0.72)" : "rgba(10, 79, 216, 0.65)";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ringPts.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
    ctx.stroke();

    const ang = this.propAngle * spinSign;
    let bOff;
    if (normalAxis === "x") bOff = [0, radius * 0.92 * Math.cos(ang), radius * 0.92 * Math.sin(ang)];
    else if (normalAxis === "y") bOff = [radius * 0.92 * Math.cos(ang), 0, radius * 0.92 * Math.sin(ang)];
    else bOff = [radius * 0.92 * Math.cos(ang), radius * 0.92 * Math.sin(ang), 0];

    const p1 = this._tfBody([centerPt[0] + bOff[0], centerPt[1] + bOff[1], centerPt[2] + bOff[2]], w, h);
    const p2 = this._tfBody([centerPt[0] - bOff[0], centerPt[1] - bOff[1], centerPt[2] - bOff[2]], w, h);
    this._drawLine(p1, p2, front ? "#E06A00" : "#0A4FD8", 2.2);

    const hub = this._tfBody(centerPt, w, h);
    ctx.fillStyle = "#111111";
    ctx.beginPath();
    ctx.arc(hub[0], hub[1], 3.8, 0, Math.PI * 2);
    ctx.fill();
  }

  _drawRadialMultirotor(armAnglesDeg, coaxial, w, h) {
    const c = this._tfBody([0, 0, 0], w, h);
    const armLen = armAnglesDeg.length >= 8 ? 0.95 : 0.92;
    const propR = armAnglesDeg.length >= 8 ? 0.27 : (armAnglesDeg.length === 3 ? 0.38 : 0.34);

    const armData = armAnglesDeg.map((deg, idx) => {
      const rad = (deg * Math.PI) / 180;
      const tip = [armLen * Math.cos(rad), armLen * Math.sin(rad), 0];
      const front = Math.cos(rad) > 0.15;
      return { deg, tip, front, idx };
    });

    for (const a of armData) {
      const tipProj = this._tfBody(a.tip, w, h);
      this._drawLine(c, tipProj, a.front ? "#E06A00" : "#334155", armAnglesDeg.length >= 8 ? 4.5 : 5.5);
    }

    for (const a of armData) {
      const spin = a.idx % 2 === 0 ? 1 : -1;
      this._drawRotorDisc([a.tip[0], a.tip[1], -0.08], propR, a.front, "z", w, h, spin);
      if (coaxial) {
        this._drawRotorDisc([a.tip[0], a.tip[1], 0.08], propR * 0.9, a.front, "z", w, h, -spin);
      }
    }
  }

  _drawAircraft(w, h) {
    const t = this.droneType;
    const c = this._tfBody([0, 0, 0], w, h);
    const tf = (pt) => this._tfBody(pt, w, h);

    if (t === "tricopter") {
      const arms = [
        { pt: [0.78, -0.82, 0], front: true },
        { pt: [0.78, 0.82, 0], front: true },
        { pt: [-1.05, 0, 0], front: false },
      ];
      arms.forEach((a) => this._drawLine(c, tf(a.pt), a.front ? "#E06A00" : "#334155", 5.5));
      this._drawRotorDisc([0.78, -0.82, -0.08], 0.36, true, "z", w, h, 1);
      this._drawRotorDisc([0.78, 0.82, -0.08], 0.36, true, "z", w, h, -1);
      this._drawRotorDisc([-1.05, 0, -0.08], 0.36, false, "z", w, h, 1);
    } else if (t === "quadcopter") {
      this._drawRadialMultirotor([-45, 45, 135, -135], false, w, h);
    } else if (t === "hexacopter") {
      this._drawRadialMultirotor([-30, 30, 90, 150, -150, -90], false, w, h);
    } else if (t === "octocopter") {
      this._drawRadialMultirotor([-22.5, 22.5, 67.5, 112.5, 157.5, -157.5, -112.5, -67.5], false, w, h);
    } else if (t === "y6") {
      this._drawRadialMultirotor([-42, 42, 180], true, w, h);
    } else if (t === "x8") {
      this._drawRadialMultirotor([-45, 45, 135, -135], true, w, h);
    } else if (t === "vtol_quadplane") {
      // Main wing + fuselage + twin tail booms + 4 VTOL lift rotors + forward nose cruise prop
      const wingPoly = [tf([0.32, -0.1, 0]), tf([0.1, -1.35, 0.04]), tf([-0.24, -1.35, 0.04]), tf([-0.28, 0, 0]), tf([-0.24, 1.35, 0.04]), tf([0.1, 1.35, 0.04]), tf([0.32, 0.1, 0])];
      this._drawPolygon(wingPoly, "rgba(10, 79, 216, 0.14)", "#0A4FD8", 2.4);
      this._drawLine(tf([1.05, 0, 0]), tf([-0.95, 0, 0]), "#111111", 7);
      this._drawLine(tf([-0.95, -0.5, -0.05]), tf([-0.95, 0.5, -0.05]), "#334155", 4);
      // Lift booms
      this._drawLine(tf([0.7, -0.62, 0]), tf([-0.68, -0.62, 0]), "#475569", 3.5);
      this._drawLine(tf([0.7, 0.62, 0]), tf([-0.68, 0.62, 0]), "#475569", 3.5);
      [[0.7, -0.62, -0.08], [0.7, 0.62, -0.08], [-0.68, -0.62, -0.08], [-0.68, 0.62, -0.08]].forEach((p, i) => {
        this._drawRotorDisc(p, 0.25, p[0] > 0, "z", w, h, i % 2 === 0 ? 1 : -1);
      });
      this._drawRotorDisc([1.08, 0, 0], 0.24, true, "x", w, h, 1);
    } else if (t === "tiltrotor") {
      const wing = [tf([0.22, -1.15, 0]), tf([0.22, 1.15, 0]), tf([-0.18, 1.15, 0.02]), tf([-0.18, -1.15, 0.02])];
      this._drawPolygon(wing, "rgba(224, 106, 0, 0.12)", "#111111", 2.4);
      this._drawLine(tf([0.92, 0, 0]), tf([-0.95, 0, 0]), "#111111", 7);
      this._drawLine(tf([-0.92, 0, 0]), tf([-1.08, -0.45, -0.28]), "#334155", 3.5);
      this._drawLine(tf([-0.92, 0, 0]), tf([-1.08, 0.45, -0.28]), "#334155", 3.5);
      // Wingtip tilt nacelles (slightly forward cant)
      this._drawRotorDisc([0.05, -1.18, -0.14], 0.42, true, "z", w, h, 1);
      this._drawRotorDisc([0.05, 1.18, -0.14], 0.42, true, "z", w, h, -1);
    } else if (t === "tailsitter") {
      // Flying-wing airframe with twin front motors
      const delta = [tf([0.65, 0, -0.05]), tf([-0.35, -1.15, 0.05]), tf([-0.45, 0, 0]), tf([-0.35, 1.15, 0.05])];
      this._drawPolygon(delta, "rgba(224, 106, 0, 0.16)", "#E06A00", 2.6);
      this._drawLine(tf([0.4, 0, -0.05]), tf([-0.45, 0, -0.22]), "#111111", 3.5);
      this._drawRotorDisc([0.28, -0.68, -0.06], 0.34, true, "z", w, h, 1);
      this._drawRotorDisc([0.28, 0.68, -0.06], 0.34, true, "z", w, h, -1);
    } else if (t === "fixed_wing") {
      const wing = [tf([0.28, 0, 0]), tf([-0.15, -1.38, -0.04]), tf([-0.42, -1.38, -0.04]), tf([-0.22, 0, 0]), tf([-0.42, 1.38, -0.04]), tf([-0.15, 1.38, -0.04])];
      this._drawPolygon(wing, "rgba(10, 79, 216, 0.15)", "#0A4FD8", 2.4);
      const tail = [tf([-0.82, 0, 0]), tf([-1.06, -0.48, 0]), tf([-1.14, 0.48, 0])];
      this._drawPolygon(tail, "rgba(10, 79, 216, 0.12)", "#334155", 2);
      this._drawLine(tf([1.08, 0, 0]), tf([-1.12, 0, 0]), "#111111", 7.5);
      this._drawLine(tf([-0.92, 0, 0]), tf([-1.12, 0, -0.34]), "#334155", 3.5);
      this._drawRotorDisc([1.10, 0, 0], 0.28, true, "x", w, h, 1);
    } else if (t === "helicopter") {
      // Pod cabin + tail boom + big main rotor + vertical tail rotor
      const pod = [tf([0.75, 0, 0.02]), tf([0.2, -0.22, 0.06]), tf([-0.3, -0.18, 0.04]), tf([-0.3, 0.18, 0.04]), tf([0.2, 0.22, 0.06])];
      this._drawPolygon(pod, "rgba(17, 17, 17, 0.12)", "#111111", 2.4);
      this._drawLine(tf([-0.2, 0, 0]), tf([-1.32, 0, -0.06]), "#334155", 5);
      this._drawLine(tf([0, 0, 0]), tf([0, 0, -0.24]), "#111111", 4);
      this._drawRotorDisc([0, 0, -0.26], 1.05, true, "z", w, h, 1);
      this._drawRotorDisc([-1.32, -0.06, -0.06], 0.26, false, "y", w, h, 1);
    } else {
      // 'other' — Generic Reference IMU Body + Tri-Axis Frame
      const box = [tf([0.5, -0.5, 0]), tf([0.5, 0.5, 0]), tf([-0.5, 0.5, 0]), tf([-0.5, -0.5, 0])];
      this._drawPolygon(box, "rgba(10, 79, 216, 0.12)", "#111111", 2.5);
      this._drawLine(c, tf([0.95, 0, 0]), "#E06A00", 3.5);
      this._drawLine(c, tf([0, 0.9, 0]), "#0A4FD8", 3.5);
      this._drawLine(c, tf([0, 0, 0.8]), "#059669", 3.5);
    }

    // Center hub + Crisp Nose Vector Arrow
    this.ctx.fillStyle = "#FFFFFF";
    this.ctx.strokeStyle = "#111111";
    this.ctx.lineWidth = 2.5;
    this.ctx.beginPath();
    this.ctx.arc(c[0], c[1], 11, 0, Math.PI * 2);
    this.ctx.fill();
    this.ctx.stroke();

    const noseTip = tf([1.32, 0, 0]);
    this._drawLine(c, noseTip, "#059669", 3);
    this.ctx.fillStyle = "#059669";
    this.ctx.font = "700 11px 'Host Grotesk', 'Segoe UI', sans-serif";
    this.ctx.fillText("NOSE", noseTip[0] + 6, noseTip[1] + 4);
  }

  _loop() {
    this.propAngle += 0.16;
    this.draw();
    requestAnimationFrame(this._loop);
  }

  draw() {
    const { ctx, canvas } = this;
    if (!ctx || !canvas) return;
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    // Subtle porcelain studio gradient backdrop
    const grad = ctx.createRadialGradient(w * 0.55, h * 0.25, 20, w * 0.5, h * 0.5, w * 0.75);
    grad.addColorStop(0, "#FFFFFF");
    grad.addColorStop(1, "#F3F4F6");
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, w, h);

    // Floor reference grid at Z = +1.05
    ctx.strokeStyle = "rgba(15, 23, 42, 0.08)";
    ctx.lineWidth = 1;
    for (let g = -2; g <= 2; g += 0.5) {
      const a = this._tfWorld([g, -2, 1.05], w, h);
      const b = this._tfWorld([g, 2, 1.05], w, h);
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();

      const c = this._tfWorld([-2, g, 1.05], w, h);
      const d = this._tfWorld([2, g, 1.05], w, h);
      ctx.beginPath(); ctx.moveTo(c[0], c[1]); ctx.lineTo(d[0], d[1]); ctx.stroke();
    }

    this._drawAircraft(w, h);

    // Clean top-left attitude pill HUD
    ctx.fillStyle = "rgba(255, 255, 255, 0.9)";
    ctx.strokeStyle = "rgba(17, 17, 17, 0.1)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(12, 12, 235, 28, 999);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = "#111111";
    ctx.font = "600 11.5px ui-monospace, Consolas, monospace";
    ctx.fillText(
      `R:${this.rollDeg.toFixed(1)}°  P:${this.pitchDeg.toFixed(1)}°  Y:${this.yawDeg.toFixed(1)}°`,
      24,
      30
    );

    // Subtle bottom-left camera orbit readout
    ctx.fillStyle = "rgba(74, 74, 74, 0.78)";
    ctx.font = "500 10.5px 'Host Grotesk', 'Segoe UI', sans-serif";
    ctx.fillText(`View ${this.droneType} · Zoom ${this.camZoom.toFixed(1)}x`, 14, h - 12);
  }
}

window.Drone3DRenderer = Drone3DRenderer;

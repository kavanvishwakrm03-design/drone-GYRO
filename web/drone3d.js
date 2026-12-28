/**
 * Self-contained 3D perspective aircraft Canvas Renderer supporting all 12 Drone Types
 * (including configurable rotor count for "other"), canonical FRD attitude (+roll right,
 * +pitch nose up, +yaw CW), full 360° mouse/touch orbit, scroll zoom, Shift+Arrow rotation,
 * Titanium & Orange Day/Night palette sync, and PNG snapshot capture for PDF export.
 */
(function (root) {
  function clampOtherRotors(n) {
    const val = parseInt(n, 10);
    if (!Number.isFinite(val)) return 4;
    return Math.max(1, Math.min(16, val));
  }

  function getAircraftGeometrySpec(droneType, otherRotorCount = 4) {
    const t = String(droneType || "quadcopter").toLowerCase();
    switch (t) {
      case "tricopter":
        return { type: "tricopter", label: "Tricopter", armCount: 3, rotorCount: 3, coaxial: false, armAnglesDeg: [-42, 42, 180] };
      case "quadcopter":
        return { type: "quadcopter", label: "Quadcopter", armCount: 4, rotorCount: 4, coaxial: false, armAnglesDeg: [-45, 45, 135, -135] };
      case "hexacopter":
        return { type: "hexacopter", label: "Hexacopter", armCount: 6, rotorCount: 6, coaxial: false, armAnglesDeg: [-30, 30, 90, 150, -150, -90] };
      case "octocopter":
        return { type: "octocopter", label: "Octocopter", armCount: 8, rotorCount: 8, coaxial: false, armAnglesDeg: [-22.5, 22.5, 67.5, 112.5, 157.5, -157.5, -112.5, -67.5] };
      case "y6":
        return { type: "y6", label: "Y6", armCount: 3, rotorCount: 6, coaxial: true, armAnglesDeg: [-42, 42, 180] };
      case "x8":
        return { type: "x8", label: "X8", armCount: 4, rotorCount: 8, coaxial: true, armAnglesDeg: [-45, 45, 135, -135] };
      case "vtol_quadplane":
        return {
          type: "vtol_quadplane", label: "VTOL Quadplane", armCount: 4, rotorCount: 5, coaxial: false,
          hasWings: true, hasTail: true, pusher: true,
          liftRotors: [[0.7, -0.62, -0.08], [0.7, 0.62, -0.08], [-0.68, -0.62, -0.08], [-0.68, 0.62, -0.08]],
          pusherPos: [-1.10, 0, 0],
        };
      case "tiltrotor":
        return {
          type: "tiltrotor", label: "Tiltrotor", armCount: 2, rotorCount: 2, coaxial: false,
          hasWings: true, hasTail: true, tilting: true,
          tiltRotors: [[0.05, -1.18, -0.14], [0.05, 1.18, -0.14]],
        };
      case "tailsitter":
        return {
          type: "tailsitter", label: "Tailsitter", armCount: 0, rotorCount: 2, coaxial: false,
          hasWings: true, upright: true,
          rotors: [[0, -0.58, -0.45], [0, 0.58, -0.45]],
        };
      case "fixed_wing":
        return {
          type: "fixed_wing", label: "Fixed Wing", armCount: 0, rotorCount: 1, coaxial: false,
          hasWings: true, hasTail: true,
          propPos: [1.10, 0, 0],
        };
      case "helicopter":
        return {
          type: "helicopter", label: "Helicopter", armCount: 0, rotorCount: 2, coaxial: false,
          mainRotor: true, tailRotor: true,
          mainRotorPos: [0, 0, -0.26],
          tailRotorPos: [-1.32, -0.06, -0.06],
        };
      case "other": {
        const n = clampOtherRotors(otherRotorCount);
        const angles = [];
        for (let i = 0; i < n; i++) {
          const offset = n % 2 === 0 ? (180 / n) : 0;
          angles.push(-offset + (i * 360) / n);
        }
        return { type: "other", label: `Other (${n})`, armCount: n, rotorCount: n, coaxial: false, armAnglesDeg: angles };
      }
      default:
        return { type: "quadcopter", label: "Quadcopter", armCount: 4, rotorCount: 4, coaxial: false, armAnglesDeg: [-45, 45, 135, -135] };
    }
  }

  class Drone3DRenderer {
    constructor(canvas, opts = {}) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.droneType = opts.droneType || "quadcopter";
      this.otherRotorCount = clampOtherRotors(opts.otherRotorCount || 4);

      this.rollDeg = 0;
      this.pitchDeg = 0;
      this.yawDeg = 0;
      this.propAngle = 0;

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

    _theme() {
      const night = typeof document !== "undefined" && document.documentElement.dataset.theme === "night";
      if (night) {
        return {
          bgStart: "#1A1C1F",
          bgEnd: "#101113",
          grid: "rgba(242, 242, 240, 0.10)",
          frontArm: "#FF6B1A",
          rearArm: "#A6A9B0",
          frontRing: "rgba(255, 107, 26, 0.80)",
          rearRing: "rgba(166, 169, 176, 0.65)",
          wingFill: "rgba(166, 169, 176, 0.16)",
          wingStroke: "#F2F2F0",
          hubFill: "#1A1C1F",
          hubStroke: "#F2F2F0",
          noseArrow: "#34D399",
          hudBg: "rgba(26, 28, 31, 0.90)",
          hudBorder: "#2C2F34",
          hudText: "#F2F2F0",
          caption: "#A6A9B0",
        };
      }
      return {
        bgStart: "#FFFFFF",
        bgEnd: "#F2F2F0",
        grid: "rgba(23, 24, 26, 0.09)",
        frontArm: "#E8590C",
        rearArm: "#5C5F66",
        frontRing: "rgba(232, 89, 12, 0.80)",
        rearRing: "rgba(92, 95, 102, 0.65)",
        wingFill: "rgba(92, 95, 102, 0.13)",
        wingStroke: "#17181A",
        hubFill: "#FFFFFF",
        hubStroke: "#17181A",
        noseArrow: "#15803D",
        hudBg: "rgba(255, 255, 255, 0.92)",
        hudBorder: "#DADAD6",
        hudText: "#17181A",
        caption: "#5C5F66",
      };
    }

    setDroneType(droneType, otherRotorCount) {
      this.droneType = droneType || "quadcopter";
      if (otherRotorCount !== undefined && otherRotorCount !== null && otherRotorCount !== "") {
        this.otherRotorCount = clampOtherRotors(otherRotorCount);
      }
      this.draw();
    }

    setOtherRotorCount(count) {
      this.otherRotorCount = clampOtherRotors(count);
      this.draw();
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

    capturePngDataUrl() {
      this.draw();
      return this.canvas.toDataURL("image/png");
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
      const r = (rDeg * Math.PI) / 180;
      const p = (pDeg * Math.PI) / 180;
      const y = (yDeg * Math.PI) / 180;
      const [x, yy, z] = pt;

      const cr = Math.cos(r), sr = Math.sin(r);
      const x1 = x;
      const y1 = yy * cr - z * sr;
      const z1 = yy * sr + z * cr;

      const cp = Math.cos(p), sp = Math.sin(p);
      const x2 = x1 * cp + z1 * sp;
      const y2 = y1;
      const z2 = -x1 * sp + z1 * cp;

      const cy = Math.cos(y), sy = Math.sin(y);
      const x3 = x2 * cy - y2 * sy;
      const y3 = x2 * sy + y2 * cy;
      const z3 = z2;

      return [x3, y3, z3];
    }

    _worldToCamera(pt3) {
      const cy = (this.camYawDeg * Math.PI) / 180;
      const cp = (this.camPitchDeg * Math.PI) / 180;
      const [wx, wy, wz] = pt3;

      const cosY = Math.cos(cy), sinY = Math.sin(cy);
      const vx = wx * cosY - wy * sinY;
      const vy = wx * sinY + wy * cosY;
      const vz = wz;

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

    _tfWorld(worldPt, w, h) { return this._project(worldPt, w, h); }
    _tfBody(bodyPt, w, h) {
      return this._project(this._rotateBodyFRD(bodyPt, this.rollDeg, this.pitchDeg, this.yawDeg), w, h);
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

    _drawRotorDisc(centerPt, radius, front = false, normalAxis = "z", w = 560, h = 320, spinSign = 1) {
      const { ctx } = this;
      const th = this._theme();
      const ringPts = [];
      for (let k = 0; k <= 18; k++) {
        const a = (k / 18) * Math.PI * 2;
        let dp;
        if (normalAxis === "x") dp = [0, radius * Math.cos(a), radius * Math.sin(a)];
        else if (normalAxis === "y") dp = [radius * Math.cos(a), 0, radius * Math.sin(a)];
        else dp = [radius * Math.cos(a), radius * Math.sin(a), 0];
        ringPts.push(this._tfBody([centerPt[0] + dp[0], centerPt[1] + dp[1], centerPt[2] + dp[2]], w, h));
      }

      ctx.strokeStyle = front ? th.frontRing : th.rearRing;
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
      this._drawLine(p1, p2, front ? th.frontArm : th.rearArm, 2.2);

      const hub = this._tfBody(centerPt, w, h);
      ctx.fillStyle = th.hubStroke;
      ctx.beginPath();
      ctx.arc(hub[0], hub[1], 3.8, 0, Math.PI * 2);
      ctx.fill();
    }

    _drawRadialMultirotor(armAnglesDeg, coaxial, w, h) {
      const th = this._theme();
      const c = this._tfBody([0, 0, 0], w, h);
      const armLen = armAnglesDeg.length >= 8 ? 0.95 : 0.92;
      const propR = armAnglesDeg.length >= 10 ? 0.22 : (armAnglesDeg.length >= 8 ? 0.27 : (armAnglesDeg.length === 3 ? 0.38 : 0.34));

      const armData = armAnglesDeg.map((deg, idx) => {
        const rad = (deg * Math.PI) / 180;
        const tip = [armLen * Math.cos(rad), armLen * Math.sin(rad), 0];
        const front = Math.cos(rad) > 0.15;
        return { deg, tip, front, idx };
      });

      for (const a of armData) {
        const tipProj = this._tfBody(a.tip, w, h);
        this._drawLine(c, tipProj, a.front ? th.frontArm : th.rearArm, armAnglesDeg.length >= 8 ? 4.5 : 5.5);
      }

      for (const a of armData) {
        const spin = a.idx % 2 === 0 ? 1 : -1;
        if (coaxial) {
          this._drawRotorDisc([a.tip[0], a.tip[1], -0.10], propR, a.front, "z", w, h, spin);
          this._drawRotorDisc([a.tip[0], a.tip[1], 0.10], propR * 0.9, a.front, "z", w, h, -spin);
        } else {
          this._drawRotorDisc([a.tip[0], a.tip[1], -0.08], propR, a.front, "z", w, h, spin);
        }
      }
    }

    _drawAircraft(w, h) {
      const th = this._theme();
      const spec = getAircraftGeometrySpec(this.droneType, this.otherRotorCount);
      const c = this._tfBody([0, 0, 0], w, h);
      const tf = (pt) => this._tfBody(pt, w, h);

      if (spec.armAnglesDeg) {
        this._drawRadialMultirotor(spec.armAnglesDeg, spec.coaxial, w, h);
      } else if (spec.type === "vtol_quadplane") {
        // Wings, tail, 4 lift rotors, 1 rear pusher propeller
        const wingPoly = [tf([0.32, -0.1, 0]), tf([0.1, -1.35, 0.04]), tf([-0.24, -1.35, 0.04]), tf([-0.28, 0, 0]), tf([-0.24, 1.35, 0.04]), tf([0.1, 1.35, 0.04]), tf([0.32, 0.1, 0])];
        this._drawPolygon(wingPoly, th.wingFill, th.wingStroke, 2.4);
        this._drawLine(tf([1.05, 0, 0]), tf([-1.05, 0, 0]), th.rearArm, 7);
        this._drawLine(tf([-0.92, -0.52, -0.05]), tf([-0.92, 0.52, -0.05]), th.rearArm, 4);
        this._drawLine(tf([-0.92, 0, 0]), tf([-1.02, 0, -0.32]), th.rearArm, 3.5);
        this._drawLine(tf([0.7, -0.62, 0]), tf([-0.68, -0.62, 0]), th.frontArm, 3.5);
        this._drawLine(tf([0.7, 0.62, 0]), tf([-0.68, 0.62, 0]), th.frontArm, 3.5);
        spec.liftRotors.forEach((p, i) => {
          this._drawRotorDisc(p, 0.25, p[0] > 0, "z", w, h, i % 2 === 0 ? 1 : -1);
        });
        this._drawRotorDisc(spec.pusherPos, 0.26, true, "x", w, h, 1);
      } else if (spec.type === "tiltrotor") {
        // Wings, fuselage, V-tail, 2 tilting wingtip rotors
        const wing = [tf([0.22, -1.18, 0]), tf([0.22, 1.18, 0]), tf([-0.18, 1.18, 0.02]), tf([-0.18, -1.18, 0.02])];
        this._drawPolygon(wing, th.wingFill, th.wingStroke, 2.4);
        this._drawLine(tf([0.92, 0, 0]), tf([-0.95, 0, 0]), th.rearArm, 7);
        this._drawLine(tf([-0.92, 0, 0]), tf([-1.08, -0.45, -0.28]), th.rearArm, 3.5);
        this._drawLine(tf([-0.92, 0, 0]), tf([-1.08, 0.45, -0.28]), th.rearArm, 3.5);
        // Nacelle pivot pylons
        this._drawLine(tf([0.05, -1.18, 0]), tf([0.05, -1.18, -0.14]), th.frontArm, 4);
        this._drawLine(tf([0.05, 1.18, 0]), tf([0.05, 1.18, -0.14]), th.frontArm, 4);
        this._drawRotorDisc(spec.tiltRotors[0], 0.42, true, "z", w, h, 1);
        this._drawRotorDisc(spec.tiltRotors[1], 0.42, true, "z", w, h, -1);
      } else if (spec.type === "tailsitter") {
        // Upright standing wing with 2 rotors mounted above wing leading edge
        const uprightWing = [
          tf([0.0, 0.0, -0.82]),
          tf([0.0, -1.08, 0.35]),
          tf([0.0, -1.08, 0.62]),
          tf([0.0, 1.08, 0.62]),
          tf([0.0, 1.08, 0.35]),
        ];
        this._drawPolygon(uprightWing, th.wingFill, th.wingStroke, 2.6);
        // Landing legs / fins at base
        this._drawLine(tf([-0.24, -0.58, 0.62]), tf([0.24, -0.58, 0.62]), th.rearArm, 4);
        this._drawLine(tf([-0.24, 0.58, 0.62]), tf([0.24, 0.58, 0.62]), th.rearArm, 4);
        // Two upright rotors spinning horizontally at top of wing
        this._drawRotorDisc(spec.rotors[0], 0.34, true, "z", w, h, 1);
        this._drawRotorDisc(spec.rotors[1], 0.34, true, "z", w, h, -1);
      } else if (spec.type === "fixed_wing") {
        // Fuselage, wings, tail, 1 propeller
        const wing = [tf([0.28, 0, 0]), tf([-0.15, -1.38, -0.04]), tf([-0.42, -1.38, -0.04]), tf([-0.22, 0, 0]), tf([-0.42, 1.38, -0.04]), tf([-0.15, 1.38, -0.04])];
        this._drawPolygon(wing, th.wingFill, th.wingStroke, 2.4);
        const tail = [tf([-0.82, 0, 0]), tf([-1.06, -0.48, 0]), tf([-1.14, 0.48, 0])];
        this._drawPolygon(tail, th.wingFill, th.rearArm, 2);
        this._drawLine(tf([1.08, 0, 0]), tf([-1.12, 0, 0]), th.rearArm, 7.5);
        this._drawLine(tf([-0.92, 0, 0]), tf([-1.12, 0, -0.34]), th.rearArm, 3.5);
        this._drawRotorDisc(spec.propPos, 0.30, true, "x", w, h, 1);
      } else if (spec.type === "helicopter") {
        // Main rotor + tail rotor + cabin pod + landing skids
        const pod = [tf([0.75, 0, 0.02]), tf([0.2, -0.22, 0.06]), tf([-0.3, -0.18, 0.04]), tf([-0.3, 0.18, 0.04]), tf([0.2, 0.22, 0.06])];
        this._drawPolygon(pod, th.wingFill, th.wingStroke, 2.4);
        this._drawLine(tf([-0.2, 0, 0]), tf([-1.32, 0, -0.06]), th.rearArm, 5);
        this._drawLine(tf([0, 0, 0]), tf([0, 0, -0.24]), th.rearArm, 4);
        this._drawLine(tf([-0.1, -0.28, 0.24]), tf([0.45, -0.28, 0.24]), th.rearArm, 3);
        this._drawLine(tf([-0.1, 0.28, 0.24]), tf([0.45, 0.28, 0.24]), th.rearArm, 3);
        this._drawRotorDisc(spec.mainRotorPos, 1.05, true, "z", w, h, 1);
        this._drawRotorDisc(spec.tailRotorPos, 0.26, false, "y", w, h, 1);
      }

      // Center hub + Forward Nose Vector
      this.ctx.fillStyle = th.hubFill;
      this.ctx.strokeStyle = th.hubStroke;
      this.ctx.lineWidth = 2.5;
      this.ctx.beginPath();
      this.ctx.arc(c[0], c[1], 10, 0, Math.PI * 2);
      this.ctx.fill();
      this.ctx.stroke();

      const noseTip = tf([1.32, 0, 0]);
      this._drawLine(c, noseTip, th.noseArrow, 3);
      this.ctx.fillStyle = th.noseArrow;
      this.ctx.font = "700 11px 'Plus Jakarta Sans', 'Segoe UI', sans-serif";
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
      const th = this._theme();
      const spec = getAircraftGeometrySpec(this.droneType, this.otherRotorCount);
      const w = canvas.width;
      const h = canvas.height;
      ctx.clearRect(0, 0, w, h);

      const grad = ctx.createRadialGradient(w * 0.55, h * 0.25, 20, w * 0.5, h * 0.5, w * 0.75);
      grad.addColorStop(0, th.bgStart);
      grad.addColorStop(1, th.bgEnd);
      ctx.fillStyle = grad;
      ctx.fillRect(0, 0, w, h);

      ctx.strokeStyle = th.grid;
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

      ctx.fillStyle = th.hudBg;
      ctx.strokeStyle = th.hudBorder;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.roundRect(12, 12, 238, 28, 999);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = th.hudText;
      ctx.font = "600 11.5px ui-monospace, Consolas, monospace";
      ctx.fillText(
        `R:${this.rollDeg.toFixed(1)}°  P:${this.pitchDeg.toFixed(1)}°  Y:${this.yawDeg.toFixed(1)}°`,
        24,
        30
      );

      ctx.fillStyle = th.caption;
      ctx.font = "500 10.5px 'Plus Jakarta Sans', 'Segoe UI', sans-serif";
      const armTxt = spec.armCount > 0 ? `${spec.armCount} arms, ` : "";
      ctx.fillText(`${spec.label} · ${armTxt}${spec.rotorCount} rotor${spec.rotorCount === 1 ? "" : "s"} · Zoom ${this.camZoom.toFixed(1)}x`, 14, h - 12);
    }
  }

  Drone3DRenderer.getAircraftGeometrySpec = getAircraftGeometrySpec;
  if (typeof module !== "undefined" && module.exports) {
    module.exports = { Drone3DRenderer, getAircraftGeometrySpec };
  }
  root.Drone3DRenderer = Drone3DRenderer;
  root.getAircraftGeometrySpec = getAircraftGeometrySpec;
})(typeof window !== "undefined" ? window : globalThis);

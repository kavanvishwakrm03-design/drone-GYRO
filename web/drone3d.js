/**
 * Self-contained 3D perspective Quadcopter Canvas Renderer (zero external CDN dependency).
 * Renders canonical FRD orientation (roll right +, pitch nose up +, yaw CW +).
 */
class Drone3DRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.rollDeg = 0;
    this.pitchDeg = 0;
    this.yawDeg = 0;
    this.propAngle = 0;
    this._loop = this._loop.bind(this);
    requestAnimationFrame(this._loop);
  }

  setAttitude(rollDeg, pitchDeg, yawDeg) {
    this.rollDeg = Number(rollDeg) || 0;
    this.pitchDeg = Number(pitchDeg) || 0;
    this.yawDeg = Number(yawDeg) || 0;
  }

  _rotateFRD(pt, rDeg, pDeg, yDeg) {
    // 3-2-1 Euler rotation from body FRD (x=fwd, y=right, z=down) to viewer world
    const r = (rDeg * Math.PI) / 180;
    const p = (pDeg * Math.PI) / 180;
    const y = (yDeg * Math.PI) / 180;

    let [x, yy, z] = pt;
    // 1. Roll around +X (right wing down +)
    const cr = Math.cos(r), sr = Math.sin(r);
    let y1 = yy * cr - z * sr;
    let z1 = yy * sr + z * cr;
    let x1 = x;

    // 2. Pitch around +Y (nose up + => lifts -Z up)
    const cp = Math.cos(p), sp = Math.sin(p);
    let x2 = x1 * cp - z1 * sp;
    let z2 = x1 * sp + z1 * cp;
    let y2 = y1;

    // 3. Yaw around +Z (clockwise +)
    const cy = Math.cos(y), sy = Math.sin(y);
    let x3 = x2 * cy - y2 * sy;
    let y3 = x2 * sy + y2 * cy;
    let z3 = z2;

    return [x3, y3, z3];
  }

  _project(pt3, w, h) {
    // Camera sits aft-above looking forward: world X=forward (into screen), Y=right, Z=down
    // Tilt camera slightly down by 24 deg for clear 3D perspective
    const camPitch = -0.42;
    const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
    const [wx, wy, wz] = pt3;
    const cx = wx * cp - wz * sp;
    const cz = wx * sp + wz * cp;
    const dist = 4.6 - cx * 0.55;
    const scale = 340 / Math.max(1.2, dist);
    return [w / 2 + wy * scale, h / 2 + cz * scale, dist];
  }

  _loop() {
    this.propAngle += 0.14;
    this.draw();
    requestAnimationFrame(this._loop);
  }

  draw() {
    const { ctx, canvas } = this;
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    // Subtle ground grid
    ctx.strokeStyle = "rgba(51, 65, 85, 0.45)";
    ctx.lineWidth = 1;
    for (let g = -2; g <= 2; g += 0.5) {
      const a = this._project([g, -2, 1.1], w, h);
      const b = this._project([g, 2, 1.1], w, h);
      ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();

      const c = this._project([-2, g, 1.1], w, h);
      const d = this._project([2, g, 1.1], w, h);
      ctx.beginPath(); ctx.moveTo(c[0], c[1]); ctx.lineTo(d[0], d[1]); ctx.stroke();
    }

    const r = this.rollDeg, p = this.pitchDeg, y = this.yawDeg;
    const tf = (pt) => this._project(this._rotateFRD(pt, r, p, y), w, h);

    // X-frame arm endpoints
    const fl = tf([0.85, -0.85, 0]);
    const fr = tf([0.85, 0.85, 0]);
    const rl = tf([-0.85, -0.85, 0]);
    const rr = tf([-0.85, 0.85, 0]);
    const center = tf([0, 0, 0]);
    const nose = tf([1.15, 0, 0]);

    // Rear arms (cyan/slate)
    ctx.lineWidth = 6;
    ctx.lineCap = "round";
    ctx.strokeStyle = "#64748b";
    ctx.beginPath(); ctx.moveTo(center[0], center[1]); ctx.lineTo(rl[0], rl[1]); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(center[0], center[1]); ctx.lineTo(rr[0], rr[1]); ctx.stroke();

    // Front arms (highlighted orange/blue so front is unmistakable)
    ctx.strokeStyle = "#f97316";
    ctx.beginPath(); ctx.moveTo(center[0], center[1]); ctx.lineTo(fl[0], fl[1]); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(center[0], center[1]); ctx.lineTo(fr[0], fr[1]); ctx.stroke();

    // Prop discs
    const motors = [
      { pt: [0.85, -0.85, -0.08], front: true },
      { pt: [0.85, 0.85, -0.08], front: true },
      { pt: [-0.85, -0.85, -0.08], front: false },
      { pt: [-0.85, 0.85, -0.08], front: false },
    ];
    for (const m of motors) {
      const mP = tf(m.pt);
      ctx.strokeStyle = m.front ? "rgba(251, 146, 60, 0.85)" : "rgba(56, 189, 248, 0.75)";
      ctx.lineWidth = 2;
      ctx.beginPath();
      for (let k = 0; k <= 16; k++) {
        const ang = (k / 16) * Math.PI * 2;
        const rp = tf([m.pt[0] + 0.38 * Math.cos(ang), m.pt[1] + 0.38 * Math.sin(ang), m.pt[2]]);
        if (k === 0) ctx.moveTo(rp[0], rp[1]); else ctx.lineTo(rp[0], rp[1]);
      }
      ctx.stroke();

      // Spinning blade line
      const b1 = tf([m.pt[0] + 0.35 * Math.cos(this.propAngle), m.pt[1] + 0.35 * Math.sin(this.propAngle), m.pt[2]]);
      const b2 = tf([m.pt[0] - 0.35 * Math.cos(this.propAngle), m.pt[1] - 0.35 * Math.sin(this.propAngle), m.pt[2]]);
      ctx.beginPath(); ctx.moveTo(b1[0], b1[1]); ctx.lineTo(b2[0], b2[1]); ctx.stroke();

      ctx.fillStyle = "#e2e8f0";
      ctx.beginPath(); ctx.arc(mP[0], mP[1], 4, 0, Math.PI * 2); ctx.fill();
    }

    // Center hub + Forward Nose Arrow
    ctx.fillStyle = "#1e293b";
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 2;
    ctx.beginPath(); ctx.arc(center[0], center[1], 14, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

    ctx.strokeStyle = "#22c55e";
    ctx.lineWidth = 3;
    ctx.beginPath(); ctx.moveTo(center[0], center[1]); ctx.lineTo(nose[0], nose[1]); ctx.stroke();
    ctx.fillStyle = "#22c55e";
    ctx.font = "bold 12px Segoe UI, sans-serif";
    ctx.fillText("NOSE", nose[0] + 6, nose[1] + 4);

    // HUD readout overlay
    ctx.fillStyle = "rgba(15, 23, 42, 0.78)";
    ctx.fillRect(10, 10, 210, 26);
    ctx.fillStyle = "#cbd5e1";
    ctx.font = "12px Consolas, monospace";
    ctx.fillText(`R:${r.toFixed(1)}°  P:${p.toFixed(1)}°  Y:${y.toFixed(1)}°`, 18, 27);
  }
}
window.Drone3DRenderer = Drone3DRenderer;

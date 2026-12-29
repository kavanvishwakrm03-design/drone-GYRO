/**
 * True Axis - Animated Pencil Sketch Drone (Canvas 2D).
 * Shared by the Intro screen (inside the 3-ring rig) and the Home page background.
 * Uses only the Titanium & Orange palette — NEVER any blue.
 */
(function (root) {
  function jitter(seed, amp) {
    const x = Math.sin(seed * 127.1 + 311.7) * 43758.5453;
    return ((x - Math.floor(x)) - 0.5) * 2 * amp;
  }

  function sketchLine(ctx, x1, y1, x2, y2, seed, color, width = 1.3, passes = 2) {
    ctx.strokeStyle = color;
    ctx.lineCap = "round";
    for (let p = 0; p < passes; p++) {
      ctx.lineWidth = p === 0 ? width : width * 0.65;
      ctx.beginPath();
      const segs = 6;
      for (let i = 0; i <= segs; i++) {
        const u = i / segs;
        const jAmp = p === 0 ? 1.0 : 1.7;
        const px = x1 + (x2 - x1) * u + jitter(seed + i * 3.1 + p * 17, jAmp);
        const py = y1 + (y2 - y1) * u + jitter(seed + i * 5.7 + p * 23, jAmp);
        if (i === 0) ctx.moveTo(px, py);
        else ctx.lineTo(px, py);
      }
      ctx.stroke();
    }
  }

  function sketchEllipse(ctx, cx, cy, rx, ry, seed, color, width = 1.1, dash = null) {
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    const segs = 36;
    for (let i = 0; i <= segs; i++) {
      const th = (i / segs) * Math.PI * 2;
      const px = cx + Math.cos(th) * rx + jitter(seed + i * 1.9, 0.9);
      const py = cy + Math.sin(th) * ry + jitter(seed + i * 2.7, 0.9);
      if (i === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.stroke();
    ctx.restore();
  }

  function rotX(p, a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [p[0], p[1] * c - p[2] * s, p[1] * s + p[2] * c];
  }
  function rotY(p, a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [p[0] * c + p[2] * s, p[1], -p[0] * s + p[2] * c];
  }
  function rotZ(p, a) {
    const c = Math.cos(a), s = Math.sin(a);
    return [p[0] * c - p[1] * s, p[0] * s + p[1] * c, p[2]];
  }

  function project(p, cx, cy, scale, fov) {
    const z = p[2] + fov;
    if (z <= 0.25) return null;
    const f = fov / z;
    return [cx + p[0] * scale * f, cy + p[1] * scale * f, f];
  }

  function getPalette(mode) {
    if (mode === "dark") {
      return {
        pencil: "#F2F2F0",
        pencilMuted: "#A6A9B0",
        accent: "#FF6B1A",
      };
    }
    return {
      pencil: "#17181A",
      pencilMuted: "#5C5F66",
      accent: "#E8590C",
    };
  }

  /**
   * Draw one frame of the animated pencil sketch quadrotor drone.
   * Caller controls canvas opacity (10% visibility recommended).
   */
  function drawSketchDrone(ctx, opts) {
    const {
      cx,
      cy,
      scale,
      fov = 3.2,
      t = 0,
      transformFn = null,
      themeMode = "dark",
    } = opts;

    const pal = getPalette(themeMode);
    const xf = transformFn || ((p) => rotZ(rotX(rotY(p, t * 0.45), Math.sin(t * 0.8) * 0.16 + 0.44), Math.cos(t * 0.6) * 0.12));

    // Slight slow pencil boil quantization so it looks hand-drawn frame-by-frame
    const boil = Math.floor(t * 8) * 1.13;

    const armLen = 0.66;
    const armAngles = [-42, 42, 138, -138];
    const center = project(xf([0, 0, 0]), cx, cy, scale, fov);
    if (!center) return;

    // Cross-hatched technical body box (center fuselage)
    const bw = 0.22, bh = 0.06, bl = 0.28;
    const topCorners = [
      [bl, -bh, -bw], [bl, -bh, bw], [-bl, -bh, bw], [-bl, -bh, -bw],
    ].map((p) => project(xf(p), cx, cy, scale, fov));
    const botCorners = [
      [bl, bh, -bw], [bl, bh, bw], [-bl, bh, bw], [-bl, bh, -bw],
    ].map((p) => project(xf(p), cx, cy, scale, fov));

    for (let i = 0; i < 4; i++) {
      const ni = (i + 1) % 4;
      if (topCorners[i] && topCorners[ni]) {
        sketchLine(ctx, topCorners[i][0], topCorners[i][1], topCorners[ni][0], topCorners[ni][1], boil + i * 7, pal.pencil, 1.5, 2);
      }
      if (botCorners[i] && botCorners[ni]) {
        sketchLine(ctx, botCorners[i][0], botCorners[i][1], botCorners[ni][0], botCorners[ni][1], boil + 40 + i * 7, pal.pencilMuted, 1.1, 1);
      }
      if (topCorners[i] && botCorners[i]) {
        sketchLine(ctx, topCorners[i][0], topCorners[i][1], botCorners[i][0], botCorners[i][1], boil + 80 + i * 5, pal.pencilMuted, 1.0, 1);
      }
    }

    // Center crosshair / nose construction line
    const nose = project(xf([0.48, 0, 0]), cx, cy, scale, fov);
    const tail = project(xf([-0.46, 0, 0]), cx, cy, scale, fov);
    if (nose && tail) {
      sketchLine(ctx, tail[0], tail[1], nose[0], nose[1], boil + 111, pal.accent, 1.1, 1);
      // Small nose arrowhead
      const nL = project(xf([0.38, 0, -0.07]), cx, cy, scale, fov);
      const nR = project(xf([0.38, 0, 0.07]), cx, cy, scale, fov);
      if (nL && nR) {
        sketchLine(ctx, nose[0], nose[1], nL[0], nL[1], boil + 115, pal.accent, 1.2, 1);
        sketchLine(ctx, nose[0], nose[1], nR[0], nR[1], boil + 118, pal.accent, 1.2, 1);
      }
    }

    // Four sketched double-line arms + motor bells + dashed rotor sweeps + spinning blades
    armAngles.forEach((deg, idx) => {
      const rad = (deg * Math.PI) / 180;
      const isFront = idx < 2;
      const armColor = isFront ? pal.accent : pal.pencil;
      const dirX = Math.cos(rad);
      const dirZ = Math.sin(rad);
      const perpX = -dirZ * 0.042;
      const perpZ = dirX * 0.042;

      const s1 = project(xf([dirX * 0.16 + perpX, 0, dirZ * 0.16 + perpZ]), cx, cy, scale, fov);
      const e1 = project(xf([dirX * armLen + perpX, 0, dirZ * armLen + perpZ]), cx, cy, scale, fov);
      const s2 = project(xf([dirX * 0.16 - perpX, 0, dirZ * 0.16 - perpZ]), cx, cy, scale, fov);
      const e2 = project(xf([dirX * armLen - perpX, 0, dirZ * armLen - perpZ]), cx, cy, scale, fov);
      const tip = project(xf([dirX * armLen, -0.05, dirZ * armLen]), cx, cy, scale, fov);

      if (s1 && e1) sketchLine(ctx, s1[0], s1[1], e1[0], e1[1], boil + 200 + idx * 19, armColor, 1.6, 2);
      if (s2 && e2) sketchLine(ctx, s2[0], s2[1], e2[0], e2[1], boil + 230 + idx * 19, armColor, 1.4, 2);

      // Subtle pencil cross-hatch inside arm
      if (tip) {
        const motorRx = 0.065 * scale * tip[2];
        sketchEllipse(ctx, tip[0], tip[1], motorRx, motorRx * 0.55, boil + 300 + idx * 11, pal.pencil, 1.3);

        // Dashed rotor sweep disc
        const rSweep = 0.27 * scale * tip[2];
        sketchEllipse(ctx, tip[0], tip[1] - 4, rSweep, rSweep * 0.42, boil + 340 + idx * 13, isFront ? pal.accent : pal.pencilMuted, 1.0, [5, 5]);

        // Spinning sketched blades
        const spin = t * 14 * (idx % 2 === 0 ? 1 : -1) + idx * 1.1;
        const bx = Math.cos(spin) * 0.25;
        const bz = Math.sin(spin) * 0.25;
        const b1 = project(xf([dirX * armLen + bx, -0.07, dirZ * armLen + bz]), cx, cy, scale, fov);
        const b2 = project(xf([dirX * armLen - bx, -0.07, dirZ * armLen - bz]), cx, cy, scale, fov);
        if (b1 && b2) {
          sketchLine(ctx, b1[0], b1[1], b2[0], b2[1], boil + 400 + idx * 17, pal.pencil, 1.6, 2);
        }
      }
    });
  }

  /**
   * Mount a background animated pencil sketch drone behind the Home page content at 10% opacity.
   */
  function mountHomeBackground(canvas) {
    if (!canvas || !canvas.getContext) return;
    let ctx = null;
    try { ctx = canvas.getContext("2d"); } catch (_) { return; }
    if (!ctx) return;

    const prefersReduced = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
    let t = 0;

    function resize() {
      const dpr = Math.min(window.devicePixelRatio || 1, 2);
      const w = window.innerWidth;
      const h = window.innerHeight;
      canvas.width = Math.max(1, Math.floor(w * dpr));
      canvas.height = Math.max(1, Math.floor(h * dpr));
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
    resize();
    window.addEventListener("resize", resize);

    function tick() {
      const w = window.innerWidth;
      const h = window.innerHeight;
      ctx.clearRect(0, 0, w, h);

      const isNight = document.documentElement.dataset.theme === "night";
      const scale = Math.min(w, h) * 0.44;
      drawSketchDrone(ctx, {
        cx: w / 2,
        cy: h * 0.48,
        scale,
        fov: 3.3,
        t,
        themeMode: isNight ? "dark" : "day",
      });

      if (!prefersReduced) {
        t += 0.008;
        requestAnimationFrame(tick);
      }
    }
    tick();
  }

  root.TrueAxisSketchDrone = { drawSketchDrone, mountHomeBackground };
})(typeof window !== "undefined" ? window : globalThis);

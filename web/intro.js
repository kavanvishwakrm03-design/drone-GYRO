/**
 * True Axis - Full-screen 3D Gyroscopic Rig Intro Screen.
 * Renders an original 3D drone suspended inside three thin rotating rings on a dark titanium canvas.
 * Respects prefers-reduced-motion and degrades gracefully if Canvas 2D is unavailable.
 */
(() => {
  const overlay = document.getElementById("introScreen");
  const enterBtn = document.getElementById("introEnterBtn");
  const canvas = document.getElementById("introCanvas");
  if (!overlay || !enterBtn) return;

  const prefersReduced = window.matchMedia && window.matchMedia("(prefers-reduced-motion: reduce)").matches;
  let dismissed = false;
  let entering = false;
  let zoomProgress = 0; // 0 -> 1 on enter
  let rafId = null;

  function dismissIntro() {
    if (dismissed) return;
    dismissed = true;
    if (rafId) cancelAnimationFrame(rafId);
    overlay.classList.add("intro-hidden");
    overlay.setAttribute("aria-hidden", "true");
    document.body.classList.remove("intro-active");
  }

  function triggerEnter() {
    if (dismissed || entering) return;
    entering = true;
    if (prefersReduced) {
      dismissIntro();
      return;
    }
    overlay.classList.add("intro-exiting");
    setTimeout(dismissIntro, 680);
  }

  enterBtn.addEventListener("click", triggerEnter);
  overlay.addEventListener("click", (e) => {
    if (e.target === overlay || e.target === canvas) triggerEnter();
  });
  window.addEventListener("keydown", (e) => {
    if (!dismissed && (e.key === "Enter" || e.key === " ")) {
      e.preventDefault();
      triggerEnter();
    }
  });

  // Safe Canvas 2D check — if unavailable, text & button remain usable
  let ctx = null;
  try {
    if (canvas && canvas.getContext) ctx = canvas.getContext("2d");
  } catch (_) {
    ctx = null;
  }
  if (!ctx) return;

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
    return [cx + p[0] * scale * f, cy + p[1] * scale * f, f, p[2]];
  }

  function drawRing(radius, transformFn, strokeStyle, lineWidth, cx, cy, scale, fov) {
    const segs = 96;
    ctx.beginPath();
    let started = false;
    for (let i = 0; i <= segs; i++) {
      const th = (i / segs) * Math.PI * 2;
      const pt = transformFn([Math.cos(th) * radius, Math.sin(th) * radius, 0]);
      const pr = project(pt, cx, cy, scale, fov);
      if (!pr) { started = false; continue; }
      if (!started) { ctx.moveTo(pr[0], pr[1]); started = true; }
      else ctx.lineTo(pr[0], pr[1]);
    }
    ctx.strokeStyle = strokeStyle;
    ctx.lineWidth = lineWidth;
    ctx.stroke();
  }

  function drawDrone(transformFn, propAngle, cx, cy, scale, fov) {
    const armLen = 0.56;
    const angles = [-45, 45, 135, -135];
    const centerPr = project(transformFn([0, 0, 0]), cx, cy, scale, fov);
    if (!centerPr) return;

    // Arms & rotors
    angles.forEach((deg, idx) => {
      const rad = (deg * Math.PI) / 180;
      const tip = [Math.cos(rad) * armLen, 0, Math.sin(rad) * armLen];
      const tipPr = project(transformFn(tip), cx, cy, scale, fov);
      if (!tipPr) return;

      const isFront = idx < 2;
      ctx.beginPath();
      ctx.moveTo(centerPr[0], centerPr[1]);
      ctx.lineTo(tipPr[0], tipPr[1]);
      ctx.strokeStyle = isFront ? "rgba(255, 107, 26, 0.90)" : "rgba(166, 169, 176, 0.72)";
      ctx.lineWidth = 3.2;
      ctx.lineCap = "round";
      ctx.stroke();

      // Rotor ring
      ctx.beginPath();
      const rSegs = 28;
      for (let i = 0; i <= rSegs; i++) {
        const th = (i / rSegs) * Math.PI * 2;
        const rp = [tip[0] + Math.cos(th) * 0.21, tip[1] - 0.04, tip[2] + Math.sin(th) * 0.21];
        const rpr = project(transformFn(rp), cx, cy, scale, fov);
        if (!rpr) continue;
        if (i === 0) ctx.moveTo(rpr[0], rpr[1]);
        else ctx.lineTo(rpr[0], rpr[1]);
      }
      ctx.strokeStyle = isFront ? "rgba(255, 107, 26, 0.52)" : "rgba(242, 242, 240, 0.28)";
      ctx.lineWidth = 1.2;
      ctx.stroke();

      // Spinning blade pair
      const spin = propAngle * (idx % 2 === 0 ? 1 : -1) + idx * 0.9;
      const b1 = [tip[0] + Math.cos(spin) * 0.18, tip[1] - 0.04, tip[2] + Math.sin(spin) * 0.18];
      const b2 = [tip[0] - Math.cos(spin) * 0.18, tip[1] - 0.04, tip[2] - Math.sin(spin) * 0.18];
      const bp1 = project(transformFn(b1), cx, cy, scale, fov);
      const bp2 = project(transformFn(b2), cx, cy, scale, fov);
      if (bp1 && bp2) {
        ctx.beginPath();
        ctx.moveTo(bp1[0], bp1[1]);
        ctx.lineTo(bp2[0], bp2[1]);
        ctx.strokeStyle = "rgba(242, 242, 240, 0.55)";
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }
    });

    // Center hub
    ctx.beginPath();
    ctx.arc(centerPr[0], centerPr[1], 7 * centerPr[2], 0, Math.PI * 2);
    ctx.fillStyle = "#1A1C1F";
    ctx.fill();
    ctx.strokeStyle = "#F2F2F0";
    ctx.lineWidth = 1.6;
    ctx.stroke();
  }

  let t = 0;
  function frame() {
    if (dismissed) return;
    const w = window.innerWidth;
    const h = window.innerHeight;
    const cx = w / 2;
    const cy = h / 2;
    const baseScale = Math.min(w, h) * 0.30;

    if (entering) {
      zoomProgress = Math.min(1, zoomProgress + 0.042);
    }
    const ease = zoomProgress * zoomProgress * (3 - 2 * zoomProgress);
    const scale = baseScale * (1 + ease * 3.8);
    const fov = 3.2;

    ctx.clearRect(0, 0, w, h);

    // Subtle radial titanium glow
    const grad = ctx.createRadialGradient(cx, cy, 10, cx, cy, Math.max(w, h) * 0.55);
    grad.addColorStop(0, "rgba(255, 107, 26, 0.08)");
    grad.addColorStop(0.45, "rgba(26, 28, 31, 0.35)");
    grad.addColorStop(1, "rgba(16, 17, 19, 1)");
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, w, h);

    if (!prefersReduced) t += 0.008;

    // Three thin concentric test-rig rings rotating on distinct axes
    const rOuter = (p) => rotZ(rotY(rotX(p, t * 0.55 + 0.35), t * 0.35), t * 0.12);
    const rMid   = (p) => rotX(rotZ(rotY(p, -t * 0.72 + 0.6), t * 0.45), 0.75);
    const rInner = (p) => rotY(rotX(rotZ(p, t * 0.90), -t * 0.52 + 0.25), -0.4);
    const dXf    = (p) => rotZ(rotX(rotY(p, t * 0.65), Math.sin(t * 0.9) * 0.22 + 0.42), Math.cos(t * 0.7) * 0.16);

    drawRing(1.22, rOuter, "rgba(242, 242, 240, 0.24)", 1.3, cx, cy, scale, fov);
    drawRing(1.02, rMid,   "rgba(255, 107, 26, 0.48)", 1.4, cx, cy, scale, fov);
    drawRing(0.84, rInner, "rgba(166, 169, 176, 0.36)", 1.15, cx, cy, scale, fov);

    // Replace ONLY the background drone with the animated pencil sketch drone at 10% visibility
    if (window.TrueAxisSketchDrone) {
      ctx.save();
      ctx.globalAlpha = 0.10;
      window.TrueAxisSketchDrone.drawSketchDrone(ctx, {
        cx,
        cy,
        scale,
        fov,
        t,
        transformFn: dXf,
        themeMode: "dark",
      });
      ctx.restore();
    } else {
      ctx.save();
      ctx.globalAlpha = 0.10;
      drawDrone(dXf, t * 18, cx, cy, scale, fov);
      ctx.restore();
    }

    if (!prefersReduced || entering) {
      rafId = requestAnimationFrame(frame);
    }
  }

  document.body.classList.add("intro-active");
  frame();
})();

/**
 * Lightweight high-DPI HTML5 Canvas plotters using Titanium & Orange Day/Night palettes.
 * Safety/pass/fail markers use green and red; orange is strictly for highlights/markers.
 */
function isNightTheme() {
  return typeof document !== "undefined" && document.documentElement.dataset.theme === "night";
}

function chartPalette() {
  if (isNightTheme()) {
    return {
      bg: "#1A1C1F",
      bgAlt: "#101113",
      grid: "#2C2F34",
      text: "#F2F2F0",
      muted: "#A6A9B0",
      markerMain: "#F2F2F0",
      markerBpf: "#FF6B1A",
      marker2x: "#A6A9B0",
      axes: {
        ax: "#F2F2F0",
        ay: "#059669",
        az: "#FF6B1A",
        gx: "#EF4444",
        gy: "#A6A9B0",
        gz: "#737882",
      },
    };
  }
  return {
    bg: "#FFFFFF",
    bgAlt: "#F2F2F0",
    grid: "#DADAD6",
    text: "#17181A",
    muted: "#5C5F66",
    markerMain: "#17181A",
    markerBpf: "#E8590C",
    marker2x: "#5C5F66",
    axes: {
      ax: "#17181A",
      ay: "#059669",
      az: "#E8590C",
      gx: "#DC2626",
      gy: "#5C5F66",
      gz: "#8C9099",
    },
  };
}

function drawLiveSparkline(canvas, history) {
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  const pal = chartPalette();
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = pal.bgAlt;
  ctx.fillRect(0, 0, w, h);

  if (history.length < 2) {
    ctx.fillStyle = pal.muted;
    ctx.font = "500 12px 'Plus Jakarta Sans', 'Segoe UI', sans-serif";
    ctx.fillText("Waiting for live IMU telemetry...", 18, h / 2);
    return;
  }

  const pad = { l: 46, r: 14, t: 22, b: 22 };
  const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;

  ctx.strokeStyle = pal.grid;
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(pad.l, pad.t + ph / 2);
  ctx.lineTo(w - pad.r, pad.t + ph / 2);
  ctx.stroke();

  const keys = ["gx", "gy", "gz"];
  let maxAbs = 20;
  for (const pt of history) {
    for (const k of keys) maxAbs = Math.max(maxAbs, Math.abs(pt[k]));
  }

  for (const k of keys) {
    ctx.strokeStyle = pal.axes[k];
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    history.forEach((pt, i) => {
      const x = pad.l + (i / (history.length - 1)) * pw;
      const y = pad.t + ph / 2 - (pt[k] / maxAbs) * (ph / 2 - 4);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }

  ctx.fillStyle = pal.text;
  ctx.font = "600 11.5px 'Plus Jakarta Sans', 'Segoe UI', sans-serif";
  ctx.fillText(`Live Gyro Rates (±${maxAbs.toFixed(0)} deg/s)`, pad.l, 15);
  ctx.fillStyle = pal.axes.gx; ctx.fillText("gx", w - 88, 15);
  ctx.fillStyle = pal.axes.gy; ctx.fillText("gy", w - 60, 15);
  ctx.fillStyle = pal.axes.gz; ctx.fillText("gz", w - 32, 15);
}

function drawMultiAxisPlot(canvas, xArr, seriesMap, title, yLabel, opts = {}) {
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  const pal = chartPalette();
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = pal.bg;
  ctx.fillRect(0, 0, w, h);

  const pad = { l: 64, r: 22, t: 36, b: 36 };
  const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;

  const keys = Object.keys(seriesMap);
  if (!xArr.length || !keys.length) return;

  const xMin = xArr[0], xMax = xArr[xArr.length - 1] || 1;
  let yMin = Infinity, yMax = -Infinity;
  const logY = Boolean(opts.logY);

  for (const k of keys) {
    for (const rawV of seriesMap[k]) {
      const v = logY ? Math.log10(Math.max(rawV, 1e-8)) : rawV;
      if (v < yMin) yMin = v;
      if (v > yMax) yMax = v;
    }
  }
  if (!Number.isFinite(yMin) || yMax <= yMin) { yMin = -1; yMax = 1; }
  const ySpan = yMax - yMin;
  yMin -= ySpan * 0.06;
  yMax += ySpan * 0.08;

  ctx.strokeStyle = pal.grid;
  ctx.lineWidth = 1;
  for (let i = 0; i <= 4; i++) {
    const gy = pad.t + (i / 4) * ph;
    ctx.beginPath(); ctx.moveTo(pad.l, gy); ctx.lineTo(w - pad.r, gy); ctx.stroke();
    const val = yMax - (i / 4) * (yMax - yMin);
    const lbl = logY ? `1e${val.toFixed(1)}` : val.toFixed(1);
    ctx.fillStyle = pal.muted;
    ctx.font = "11px ui-monospace, Consolas, monospace";
    ctx.fillText(lbl, 8, gy + 4);
  }

  for (let i = 0; i <= 5; i++) {
    const gx = pad.l + (i / 5) * pw;
    ctx.beginPath(); ctx.moveTo(gx, pad.t); ctx.lineTo(gx, h - pad.b); ctx.stroke();
    const xVal = xMin + (i / 5) * (xMax - xMin);
    ctx.fillStyle = pal.muted;
    ctx.fillText(xVal.toFixed(1), gx - 10, h - 14);
  }

  for (const k of keys) {
    const vals = seriesMap[k];
    ctx.strokeStyle = pal.axes[k] || pal.markerMain;
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    for (let i = 0; i < xArr.length; i++) {
      const px = pad.l + ((xArr[i] - xMin) / Math.max(xMax - xMin, 1e-9)) * pw;
      const v = logY ? Math.log10(Math.max(vals[i], 1e-8)) : vals[i];
      const py = pad.t + (1 - (v - yMin) / (yMax - yMin)) * ph;
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    }
    ctx.stroke();
  }

  if (opts.markers) {
    for (const m of opts.markers) {
      if (m.x >= xMin && m.x <= xMax) {
        const mx = pad.l + ((m.x - xMin) / Math.max(xMax - xMin, 1e-9)) * pw;
        const mColor = m.label.startsWith("BPF") ? pal.markerBpf : (m.label.startsWith("2X") ? pal.marker2x : pal.markerMain);
        ctx.save();
        ctx.strokeStyle = mColor;
        ctx.setLineDash([5, 4]);
        ctx.lineWidth = 1.6;
        ctx.beginPath(); ctx.moveTo(mx, pad.t); ctx.lineTo(mx, h - pad.b); ctx.stroke();
        ctx.fillStyle = mColor;
        ctx.font = "700 11px 'Plus Jakarta Sans', 'Segoe UI', sans-serif";
        ctx.fillText(m.label, Math.min(mx + 4, w - 105), m.yOffset || pad.t + 16);
        ctx.restore();
      }
    }
  }

  ctx.fillStyle = pal.text;
  ctx.font = "700 13px 'Fraunces', Georgia, serif";
  ctx.fillText(`${title} (${yLabel})`, pad.l, 20);

  let lx = w - pad.r - keys.length * 36;
  ctx.font = "600 11px 'Plus Jakarta Sans', 'Segoe UI', sans-serif";
  for (const k of keys) {
    ctx.fillStyle = pal.axes[k] || pal.markerMain;
    ctx.fillText(k, lx, 20);
    lx += 34;
  }
}

function drawSpectrogram(canvas, specData, axisName, markers = []) {
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  const pal = chartPalette();
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = pal.bg;
  ctx.fillRect(0, 0, w, h);

  const { times_s, freqs_hz, power_db } = specData;
  if (!times_s.length || !freqs_hz.length || !power_db.length) return;

  const pad = { l: 58, r: 22, t: 32, b: 32 };
  const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;

  let zMin = Infinity, zMax = -Infinity;
  for (const row of power_db) {
    for (const v of row) {
      if (v < zMin) zMin = v;
      if (v > zMax) zMax = v;
    }
  }
  if (zMax <= zMin) zMax = zMin + 1;

  const rows = power_db.length;
  const cols = power_db[0].length;
  const cw = pw / cols;
  const ch = ph / rows;

  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const norm = Math.max(0, Math.min(1, (power_db[r][c] - zMin) / (zMax - zMin)));
      // Titanium grey -> warm orange intensity heatmap
      const sat = Math.round(norm * 88);
      const light = Math.round(14 + norm * 50);
      ctx.fillStyle = `hsl(21, ${sat}%, ${light}%)`;
      const x = pad.l + c * cw;
      const y = pad.t + ph - (r + 1) * ch;
      ctx.fillRect(x, y, Math.ceil(cw), Math.ceil(ch));
    }
  }

  const fMin = freqs_hz[0], fMax = freqs_hz[freqs_hz.length - 1] || 1;
  for (const m of markers) {
    if (m.x >= fMin && m.x <= fMax) {
      const my = pad.t + ph - ((m.x - fMin) / (fMax - fMin)) * ph;
      ctx.save();
      ctx.strokeStyle = "#F2F2F0";
      ctx.setLineDash([5, 4]);
      ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.moveTo(pad.l, my); ctx.lineTo(w - pad.r, my); ctx.stroke();
      ctx.fillStyle = "#F2F2F0";
      ctx.font = "700 11px 'Plus Jakarta Sans', 'Segoe UI', sans-serif";
      ctx.fillText(m.label, pad.l + 8, Math.max(pad.t + 12, my - 4));
      ctx.restore();
    }
  }

  ctx.fillStyle = pal.text;
  ctx.font = "700 13px 'Fraunces', Georgia, serif";
  ctx.fillText(`STFT Spectrogram — ${axisName} (dB)`, pad.l, 20);

  ctx.fillStyle = pal.muted;
  ctx.font = "11px ui-monospace, Consolas, monospace";
  ctx.fillText(`${fMax.toFixed(0)} Hz`, 8, pad.t + 10);
  ctx.fillText(`${fMin.toFixed(0)} Hz`, 8, pad.t + ph);
  ctx.fillText(`${times_s[0].toFixed(1)}s`, pad.l, h - 10);
  ctx.fillText(`${times_s[times_s.length - 1].toFixed(1)}s`, w - pad.r - 32, h - 10);
}

function drawAiTimeline(canvas, windows) {
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  const pal = chartPalette();
  ctx.clearRect(0, 0, w, h);
  ctx.fillStyle = pal.bg;
  ctx.fillRect(0, 0, w, h);
  if (!windows.length) return;

  const pad = { l: 58, r: 22, t: 32, b: 32 };
  const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;

  const tMin = windows[0].center_s, tMax = windows[windows.length - 1].center_s || 1;
  let sMin = -0.25, sMax = 0.25;
  for (const win of windows) {
    sMin = Math.min(sMin, win.decision_score - 0.03);
    sMax = Math.max(sMax, win.decision_score + 0.03);
  }

  const yZero = pad.t + (1 - (0 - sMin) / (sMax - sMin)) * ph;
  ctx.strokeStyle = "#DC2626";
  ctx.setLineDash([5, 4]);
  ctx.beginPath(); ctx.moveTo(pad.l, yZero); ctx.lineTo(w - pad.r, yZero); ctx.stroke();
  ctx.setLineDash([]);

  ctx.strokeStyle = pal.muted;
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  windows.forEach((win, i) => {
    const px = pad.l + ((win.center_s - tMin) / Math.max(tMax - tMin, 1e-9)) * pw;
    const py = pad.t + (1 - (win.decision_score - sMin) / (sMax - sMin)) * ph;
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  });
  ctx.stroke();

  for (const win of windows) {
    const px = pad.l + ((win.center_s - tMin) / Math.max(tMax - tMin, 1e-9)) * pw;
    const py = pad.t + (1 - (win.decision_score - sMin) / (sMax - sMin)) * ph;
    ctx.fillStyle = win.is_anomalous ? "#DC2626" : "#059669";
    ctx.beginPath(); ctx.arc(px, py, 5, 0, Math.PI * 2); ctx.fill();
  }

  ctx.fillStyle = pal.text;
  ctx.font = "700 13px 'Fraunces', Georgia, serif";
  ctx.fillText("Isolation Forest Window Decision Scores (< 0 = Anomalous)", pad.l, 20);
}

window.GyroCharts = { drawLiveSparkline, drawMultiAxisPlot, drawSpectrogram, drawAiTimeline };

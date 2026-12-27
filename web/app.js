(() => {
  const TILT_INFO = {
    front: { label: "Tilt Front (Nose Down)", hint: "Pitch nose down smoothly ~25 deg.", arrow: "M27 8 L27 44 M15 32 L27 44 L39 32" },
    back:  { label: "Tilt Back (Nose Up)",   hint: "Pitch nose up smoothly ~25 deg.",   arrow: "M27 46 L27 10 M15 22 L27 10 L39 22" },
    left:  { label: "Tilt Left (Left Wing Down)", hint: "Roll left wing down ~25 deg.", arrow: "M46 27 L10 27 M22 15 L10 27 L22 39" },
    right: { label: "Tilt Right (Right Wing Down)", hint: "Roll right wing down ~25 deg.", arrow: "M8 27 L44 27 M32 15 L44 27 L32 39" },
    cw:    { label: "Yaw Clockwise",         hint: "Rotate clockwise from top ~30 deg.", arrow: "M16 18 A14 14 0 1 1 18 38 M35 14 L41 21 L32 22" },
    ccw:   { label: "Yaw Anticlockwise",     hint: "Rotate anticlockwise from top ~30 deg.", arrow: "M38 18 A14 14 0 1 0 36 38 M19 14 L13 21 L22 22" },
  };

  let setupMeta = null;
  let activeMode = "home"; // home | live | simulator | csv
  let liveWs = null;
  let isConnected = false;
  let selectedTiltDir = "front";
  let liveHistory = [];
  let lastCsvReport = null;

  const drone3d = new window.Drone3DRenderer(document.getElementById("drone3dCanvas"));

  function $(id) { return document.getElementById(id); }

  function setBadge(el, status, customText) {
    el.className = "badge " + (status === "green" ? "badge-green" : status === "red" ? "badge-red" : "badge-grey");
    el.textContent = customText || status.toUpperCase();
  }

  function showView(name) {
    activeMode = name;
    document.querySelectorAll(".view").forEach(v => v.classList.remove("active"));
    if (name === "home") $("viewHome").classList.add("active");
    else if (name === "csv") $("viewCsv").classList.add("active");
    else {
      $("viewLive").classList.add("active");
      const isSim = name === "simulator";
      $("liveViewTitle").textContent = isSim ? "Virtual Simulator — Live 3D IMU Test" : "Live Hardware IMU Test";
      $("simControlsPanel").classList.toggle("hidden", !isSim);
    }
  }

  // ---------------- SETUP & VALID COMBINATIONS ----------------
  async function loadSetup() {
    const res = await fetch("/api/setup");
    setupMeta = await res.json();
    const localSaved = localStorage.getItem("gyrocheck_setup");
    let setup = setupMeta.setup;
    if (localSaved) {
      try {
        setup = { ...setup, ...JSON.parse(localSaved) };
      } catch (_) {}
    }
    populateSetupModal(setup);
    updateSetupSummary(setup);
    populatePortList(setupMeta.ports, setup.port);
  }

  function populatePortList(ports, selectedPort) {
    const sel = $("setupPortSelect");
    sel.innerHTML = "";
    const optNone = document.createElement("option");
    optNone.value = "";
    optNone.textContent = ports.length ? "-- Select Auto-Detected Port --" : "No USB serial ports detected";
    sel.appendChild(optNone);
    for (const p of ports) {
      const opt = document.createElement("option");
      opt.value = p.device;
      opt.textContent = `${p.device} — ${p.description}`;
      if (p.device === selectedPort) opt.selected = true;
      sel.appendChild(opt);
    }
    if (selectedPort && !ports.some(p => p.device === selectedPort)) {
      $("setupPortManual").value = selectedPort;
    }
  }

  function applyValidSetupConstraints() {
    if (!setupMeta) return;
    const fw = $("setupFirmware").value;
    const rules = setupMeta.valid_matrix[fw];
    const boardSel = $("setupBoard");
    const connSel = $("setupConnection");

    for (const opt of boardSel.options) {
      opt.disabled = !rules.boards.includes(opt.value);
    }
    if (!rules.boards.includes(boardSel.value)) {
      boardSel.value = rules.boards[0];
    }

    for (const opt of connSel.options) {
      opt.disabled = !rules.connections.includes(opt.value);
    }
    if (!rules.connections.includes(connSel.value)) {
      connSel.value = rules.connections[0];
    }

    const isWifi = connSel.value === "wifi";
    $("setupUsbBlock").classList.toggle("hidden", isWifi);
    $("setupWifiBlock").classList.toggle("hidden", !isWifi);

    const isEsp32 = fw === "custom_esp32";
    $("esp32DocsBox").classList.toggle("hidden", !isEsp32);
    if (isEsp32) loadEsp32FirmwareDocs();
    $("setupValidationMsg").classList.add("hidden");
  }

  async function loadEsp32FirmwareDocs() {
    const res = await fetch("/api/esp32/firmware");
    const data = await res.json();
    $("esp32WiringText").textContent = data.wiring_md;
    $("esp32SketchText").textContent = data.sketch;
  }

  function populateSetupModal(setup) {
    $("setupDroneName").value = setup.drone_name || "MyQuad-01";
    $("setupFirmware").value = setup.firmware === "simulator" ? "ardupilot" : (setup.firmware || "ardupilot");
    $("setupBoard").value = setup.board || "stm32";
    $("setupConnection").value = setup.connection === "simulator" ? "usb" : (setup.connection || "usb");
    $("setupBaudrate").value = setup.baudrate || 115200;
    $("setupWifiHost").value = setup.wifi_host || "192.168.4.1";
    $("setupWifiPort").value = setup.wifi_port || 8765;
    applyValidSetupConstraints();
  }

  function gatherSetupFromModal() {
    const manualPort = $("setupPortManual").value.trim();
    const selPort = $("setupPortSelect").value.trim();
    return {
      drone_name: $("setupDroneName").value.trim() || "MyQuad-01",
      firmware: $("setupFirmware").value,
      board: $("setupBoard").value,
      connection: $("setupConnection").value,
      port: manualPort || selPort,
      baudrate: Number($("setupBaudrate").value) || 115200,
      wifi_host: $("setupWifiHost").value.trim() || "192.168.4.1",
      wifi_port: Number($("setupWifiPort").value) || 8765,
      simulated_firmware_override: $("simFwOverride").value || null,
    };
  }

  function updateSetupSummary(setup) {
    const fwLbl = setupMeta?.labels?.firmware?.[setup.firmware] || setup.firmware;
    const bLbl = setupMeta?.labels?.board?.[setup.board] || setup.board;
    const cLbl = setupMeta?.labels?.connection?.[setup.connection] || setup.connection;
    const ep = setup.connection === "wifi" ? `${setup.wifi_host}:${setup.wifi_port}` : (setup.port || "Auto/Manual USB");
    $("homeSetupSummary").textContent = `${setup.drone_name} | ${fwLbl} | ${bLbl} | ${cLbl} (${ep})`;
  }

  async function saveSetupFromModal() {
    const setup = gatherSetupFromModal();
    const res = await fetch("/api/setup", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(setup),
    });
    const data = await res.json();
    if (!res.ok) {
      $("setupValidationMsg").textContent = data.detail || "Invalid setup combination.";
      $("setupValidationMsg").classList.remove("hidden");
      return false;
    }
    localStorage.setItem("gyrocheck_setup", JSON.stringify(data.setup));
    updateSetupSummary(data.setup);
    $("setupModal").classList.add("hidden");
    return true;
  }

  // ---------------- LIVE & SIMULATOR WEBSOCKET ----------------
  function startLiveWebSocket() {
    if (liveWs) { try { liveWs.close(); } catch (_) {} }
    const proto = location.protocol === "https:" ? "wss" : "ws";
    liveWs = new WebSocket(`${proto}://${location.host}/ws/live`);

    liveWs.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.type === "telemetry") {
        $("disconnectBanner").classList.add("hidden");
        setBadge($("wsLiveIndicator"), "green", "Streaming");
        const s = msg.sample;
        drone3d.setAttitude(s.roll_deg, s.pitch_deg, s.yaw_deg);
        $("valRoll").textContent = `${s.roll_deg.toFixed(1)}°`;
        $("valPitch").textContent = `${s.pitch_deg.toFixed(1)}°`;
        $("valYaw").textContent = `${s.yaw_deg.toFixed(1)}°`;
        $("valGyro").textContent = `${s.gx.toFixed(1)}, ${s.gy.toFixed(1)}, ${s.gz.toFixed(1)}`;
        $("valAccel").textContent = `${s.ax.toFixed(2)}, ${s.ay.toFixed(2)}, ${s.az.toFixed(2)}`;

        liveHistory.push(s);
        if (liveHistory.length > 180) liveHistory.shift();
        window.GyroCharts.drawLiveSparkline($("liveSparkCanvas"), liveHistory);

        if (msg.angle_test) {
          const at = msg.angle_test;
          const pct = Math.min(100, (at.gyro_hold_s / at.hold_seconds) * 100);
          $("angleHoldBar").style.width = `${pct}%`;
          $("angleMeasuredLive").textContent = `Gyro: ${at.gyro_measured_deg}° | Accel: ${at.accel_measured_deg}°`;
          $("angleHoldStatus").textContent = at.gyro_passed
            ? "HOLD TARGET REACHED! Press Finish / Check or let verify."
            : `Hold ${at.axis} at ${at.target_deg}° ± ${at.tolerance_deg}° (${at.gyro_hold_s.toFixed(1)}/${at.hold_seconds.toFixed(1)}s)`;
          setBadge($("angleGyroBadge"), at.gyro_outcome.status);
          $("angleGyroMsg").textContent = at.gyro_outcome.message;
          setBadge($("angleAccelBadge"), at.accel_outcome.status);
          $("angleAccelMsg").textContent = at.accel_outcome.message;
        }
      } else if (msg.type === "disconnect_warning") {
        $("disconnectText").textContent = msg.message;
        $("disconnectBanner").classList.remove("hidden");
        setBadge($("wsLiveIndicator"), "red", "Disconnected");
      }
    };

    liveWs.onclose = () => {
      if (isConnected) {
        $("disconnectText").textContent = "DISCONNECT WARNING: WebSocket connection to backend lost.";
        $("disconnectBanner").classList.remove("hidden");
        setBadge($("wsLiveIndicator"), "red", "WS Lost");
      }
    };
  }

  async function connectLive() {
    $("mismatchBanner").classList.add("hidden");
    $("disconnectBanner").classList.add("hidden");
    const setup = gatherSetupFromModal();
    const res = await fetch("/api/live/connect", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode: activeMode === "simulator" ? "simulator" : "live", setup }),
    });
    const data = await res.json();
    if (!res.ok || data.blocked || !data.connected) {
      isConnected = false;
      const errMsg = data.detail || data.probe?.details || "Connection blocked.";
      $("mismatchText").textContent = errMsg;
      $("mismatchBanner").classList.remove("hidden");
      $("liveConnectionStatus").textContent = `Blocked: ${errMsg}`;
      setBadge($("wsLiveIndicator"), "red", "Blocked");
      return;
    }

    isConnected = true;
    liveHistory = [];
    $("liveConnectionStatus").textContent = data.probe.details;
    $("btnLiveConnect").classList.add("hidden");
    $("btnLiveDisconnect").classList.remove("hidden");
    startLiveWebSocket();
  }

  async function disconnectLive() {
    await fetch("/api/live/disconnect", { method: "POST" });
    isConnected = false;
    if (liveWs) { try { liveWs.close(); } catch (_) {} liveWs = null; }
    $("btnLiveConnect").classList.remove("hidden");
    $("btnLiveDisconnect").classList.add("hidden");
    $("liveConnectionStatus").textContent = "Disconnected";
    setBadge($("wsLiveIndicator"), "grey", "Idle");
  }

  async function pushSimControl() {
    if (activeMode !== "simulator" || !isConnected) return;
    await fetch("/api/live/sim-control", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        motion_mode: $("simMotionSelect").value,
        fault_mode: $("simFaultSelect").value,
        target_roll_deg: Number($("simPoseRoll").value) || 0,
        target_pitch_deg: Number($("simPosePitch").value) || 0,
        target_yaw_deg: Number($("simPoseYaw").value) || 0,
      }),
    });
  }

  function renderGuidedPrompt(dir) {
    selectedTiltDir = dir;
    document.querySelectorAll(".dir-btn").forEach(b => b.classList.toggle("active", b.dataset.dir === dir));
    const info = TILT_INFO[dir];
    $("guidedStepLabel").textContent = info.label;
    $("guidedStepHint").textContent = info.hint;
    $("guidedArrowSvg").innerHTML = `<svg width="44" height="44" viewBox="0 0 54 54"><path d="${info.arrow}" fill="none" stroke="#38bdf8" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/></svg>`;
  }

  function speak(text) {
    if ($("chkVoicePrompts").checked && "speechSynthesis" in window) {
      window.speechSynthesis.cancel();
      window.speechSynthesis.speak(new SpeechSynthesisUtterance(text));
    }
  }

  // ---------------- CSV ANALYSIS ----------------
  async function runCsvAnalysis(useSample) {
    const fd = new FormData();
    const droneName = $("setupDroneName").value.trim() || "MyQuad-01";
    fd.append("drone_name", droneName);
    const rpm = Number($("csvRpm").value);
    const blades = Number($("csvBlades").value);
    if (rpm > 0) fd.append("rpm", String(rpm));
    if (blades > 0) fd.append("blade_count", String(blades));

    if (useSample) {
      fd.append("sample_scenario", $("csvSampleSelect").value);
      fd.append("fs_hz", $("csvSampleFs").value);
    } else {
      const f = $("csvFileInput").files[0];
      if (!f) { alert("Please select a CSV file or click 'Run Sample'."); return; }
      fd.append("file", f);
    }

    const res = await fetch("/api/csv/analyze", { method: "POST", body: fd });
    const data = await res.json();
    if (!res.ok) { alert(data.detail || "CSV analysis failed."); return; }

    lastCsvReport = data;
    renderCsvReport(data);
  }

  function renderCsvReport(d) {
    $("csvResultsArea").classList.remove("hidden");
    $("btnDownloadCsvPdf").classList.remove("hidden");

    const vCard = $("csvVerdictBox");
    vCard.className = "verdict-card " + (d.verdict === "Abnormal" ? "abnormal" : d.verdict === "Requires inspection" ? "inspect" : "");
    $("csvVerdictMeta").textContent = `DIAGNOSTIC VERDICT — ${d.dataset_label}`;
    $("csvVerdictTitle").textContent = d.verdict;
    $("csvVerdictRationale").textContent = d.verdict_rationale;

    const htBanner = $("csvHandTiltBanner");
    if (d.is_hand_tilt) {
      htBanner.textContent = d.hand_tilt_notice;
      htBanner.classList.remove("hidden");
    } else {
      htBanner.classList.add("hidden");
    }

    const allWarn = [...(d.validation.warnings || []), ...(d.mechanical.warnings || [])];
    const wBox = $("csvWarningsBox");
    wBox.innerHTML = "";
    if (allWarn.length) {
      wBox.classList.remove("hidden");
      for (const w of allWarn) {
        const div = document.createElement("div");
        div.className = "warn-item";
        div.textContent = `⚠ ${w}`;
        wBox.appendChild(div);
      }
    } else {
      wBox.classList.add("hidden");
    }

    $("kpiConf").textContent = `${d.confidence_pct}% (${d.confidence_label})`;
    $("kpiFs").textContent = `${d.validation.fs_hz} Hz / ${d.validation.nyquist_hz} Hz`;
    $("kpiQual").textContent = `${d.validation.data_quality.toUpperCase()} (${Math.round(d.validation.data_quality_score * 100)}%)`;
    $("kpiScores").textContent = `${d.combined_score} / ${d.rules_score} / ${d.ai_score}`;
    $("kpiMech").textContent = d.mechanical.rotor_freq_hz
      ? `${d.mechanical.rotor_freq_hz.toFixed(1)} Hz / ${d.mechanical.bpf_hz ? d.mechanical.bpf_hz.toFixed(1) + " Hz" : "N/A"}`
      : "Not specified";

    $("csvCausesList").innerHTML = d.likely_causes.map(c => `
      <div class="cause-item">
        <strong>${c.cause}</strong> — <code>${c.likelihood_pct}%</code>
        <p class="muted">${c.summary}</p>
        <ul>${c.evidence.map(e => `<li>${e}</li>`).join("")}</ul>
      </div>
    `).join("");

    $("csvChecksList").innerHTML = d.recommended_checks.map(chk => `<li>${chk}</li>`).join("");

    $("csvAxesTable").innerHTML = `
      <tr><th>Axis</th><th>Unit</th><th>Raw Mean</th><th>RMS</th><th>Peak</th><th>Crest</th><th>Kurtosis</th><th>Flatness</th><th>Dom Hz</th></tr>
      ${d.axes_metrics.map(a => `
        <tr><td><strong>${a.axis}</strong></td><td>${a.unit}</td><td>${a.raw_mean}</td><td>${a.rms}</td><td>${a.peak}</td><td>${a.crest_factor}</td><td>${a.kurtosis}</td><td>${a.spectral_flatness}</td><td>${a.dominant_freq_hz}</td></tr>
      `).join("")}
    `;

    $("csvAttrTable").innerHTML = `
      <tr><th>Feature</th><th>Observed</th><th>Healthy</th><th>Z-Score</th><th>IF %</th></tr>
      ${d.ai.feature_attributions.map(f => `
        <tr><td>${f.label}</td><td>${f.observed_mean.toFixed(2)}</td><td>${f.healthy_mean.toFixed(2)}</td><td>${f.z_score.toFixed(2)}</td><td>${f.contribution_pct.toFixed(1)}%</td></tr>
      `).join("")}
    `;

    $("csvRulesTable").innerHTML = d.rule_flags.length
      ? `<tr><th>Severity</th><th>Rule</th><th>Axis</th><th>Value</th></tr>` + d.rule_flags.map(r => `
          <tr><td><span class="badge ${r.severity === "critical" ? "badge-red" : "badge-grey"}">${r.severity}</span></td><td>${r.title}</td><td>${r.axis_or_group}</td><td>${r.measured_value.toFixed(2)} ${r.unit}</td></tr>
        `).join("")
      : `<tr><td>No engineering threshold rules triggered.</td></tr>`;

    $("csvBiasSummary").textContent = `Raw Gyro Bias Norm: ${d.gyro_bias_norm_dps} deg/s | Gravity Error: ${d.accel_gravity_error_mps2} m/s²`;
    redrawCsvCharts();
  }

  function redrawCsvCharts() {
    if (!lastCsvReport) return;
    const d = lastCsvReport;
    const markers = [];
    if (d.mechanical.rotor_freq_hz) markers.push({ x: d.mechanical.rotor_freq_hz, label: `1X (${d.mechanical.rotor_freq_hz.toFixed(1)}Hz)`, color: "#f8fafc", yOffset: 48 });
    if (d.mechanical.rotor_2x_hz) markers.push({ x: d.mechanical.rotor_2x_hz, label: `2X (${d.mechanical.rotor_2x_hz.toFixed(1)}Hz)`, color: "#94a3b8", yOffset: 76 });
    if (d.mechanical.bpf_hz) markers.push({ x: d.mechanical.bpf_hz, label: `BPF (${d.mechanical.bpf_hz.toFixed(1)}Hz)`, color: "#f472b6", yOffset: 48 });

    const mode = document.querySelector('input[name="specMode"]:checked').value;
    const logY = $("chkLogScale").checked;
    const fKey = mode === "psd" ? "psd_f" : "fft_f";
    const vKey = mode === "psd" ? "psd_v" : "fft_a";
    window.GyroCharts.drawMultiAxisPlot(
      $("csvSpectrumCanvas"),
      d.spectra.ax[fKey],
      {
        ax: d.spectra.ax[vKey], ay: d.spectra.ay[vKey], az: d.spectra.az[vKey],
        gx: d.spectra.gx[vKey], gy: d.spectra.gy[vKey], gz: d.spectra.gz[vKey],
      },
      mode === "psd" ? "Welch PSD" : "FFT Amplitude",
      mode === "psd" ? "Power/Hz" : "Amp",
      { logY, markers }
    );

    const tsSrc = $("chkCsvShowRaw").checked ? d.time_series.raw : d.time_series.conditioned;
    window.GyroCharts.drawMultiAxisPlot(
      $("csvTimeCanvas"),
      d.time_series.time_s,
      tsSrc,
      $("chkCsvShowRaw").checked ? "Raw IMU Signals" : "Conditioned Signals (Gravity & Bias Removed)",
      "deg/s | m/s²"
    );

    const specAx = $("csvSpecAxis").value;
    window.GyroCharts.drawSpectrogram($("csvSpecCanvas"), d.spectrograms[specAx], specAx, markers);
    window.GyroCharts.drawAiTimeline($("csvAiCanvas"), d.ai.windows);
  }

  async function downloadPdf(endpoint) {
    const droneName = encodeURIComponent($("setupDroneName").value.trim() || "MyQuad-01");
    const res = await fetch(`${endpoint}?drone_name=${droneName}`, { method: "POST" });
    if (!res.ok) {
      const err = await res.json();
      alert(err.detail || "Could not generate PDF.");
      return;
    }
    const blob = await res.blob();
    const disp = res.headers.get("Content-Disposition") || "";
    const match = /filename="([^"]+)"/.exec(disp);
    const filename = match ? match[1] : "GyroCheck_Report.pdf";
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  }

  // ---------------- EVENT WIRING ----------------
  $("btnNavHome").onclick = () => showView("home");
  $("cardLiveTest").onclick = () => showView("live");
  $("cardUploadCsv").onclick = () => showView("csv");
  $("cardSimulator").onclick = () => showView("simulator");

  $("btnOpenSetup").onclick = () => $("setupModal").classList.remove("hidden");
  $("btnHomeChangeSetup").onclick = () => $("setupModal").classList.remove("hidden");
  $("btnCloseSetup").onclick = () => $("setupModal").classList.add("hidden");
  $("setupFirmware").onchange = applyValidSetupConstraints;
  $("setupConnection").onchange = applyValidSetupConstraints;
  $("btnRefreshPorts").onclick = async () => {
    const res = await fetch("/api/ports");
    const d = await res.json();
    populatePortList(d.ports, $("setupPortSelect").value);
  };
  $("btnSaveSetup").onclick = saveSetupFromModal;
  $("btnCopySketch").onclick = () => navigator.clipboard?.writeText($("esp32SketchText").textContent);

  $("btnLiveConnect").onclick = connectLive;
  $("btnLiveDisconnect").onclick = disconnectLive;
  $("simMotionSelect").onchange = pushSimControl;
  $("simFaultSelect").onchange = pushSimControl;
  ["simPoseRoll", "simPosePitch", "simPoseYaw"].forEach(id => {
    $(id).onchange = () => {
      $("simMotionSelect").value = "manual_pose";
      pushSimControl();
    };
  });

  $("btnCalibrate").onclick = async () => {
    const res = await fetch("/api/live/calibrate", { method: "POST" });
    const d = await res.json();
    if (!res.ok) { alert(d.detail); return; }
    setBadge($("calGyroBadge"), d.gyro.status);
    $("calGyroMsg").textContent = d.gyro.message;
    setBadge($("calAccelBadge"), d.accelerometer.status);
    $("calAccelMsg").textContent = d.accelerometer.message;
  };

  document.querySelectorAll(".dir-btn").forEach(btn => {
    btn.onclick = () => renderGuidedPrompt(btn.dataset.dir);
  });

  $("btnStartTiltStep").onclick = async () => {
    const res = await fetch(`/api/live/guided-tilt/start?direction=${selectedTiltDir}`, { method: "POST" });
    if (!res.ok) { alert((await res.json()).detail); return; }
    $("btnEvalTiltStep").disabled = false;
    speak(TILT_INFO[selectedTiltDir].label);
  };

  $("btnEvalTiltStep").onclick = async () => {
    const res = await fetch("/api/live/guided-tilt/evaluate", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ direction: selectedTiltDir }),
    });
    const d = await res.json();
    if (!res.ok) { alert(d.detail); return; }
    setBadge($("tiltGyroBadge"), d.gyro.status);
    $("tiltGyroMsg").textContent = d.gyro.message;
    setBadge($("tiltAccelBadge"), d.accelerometer.status);
    $("tiltAccelMsg").textContent = d.accelerometer.message;
    $("btnEvalTiltStep").disabled = true;

    const existing = $("tiltSummaryGrid").querySelector(`[data-dir="${d.direction}"]`);
    const chip = existing || document.createElement("span");
    chip.className = "tilt-chip";
    chip.dataset.dir = d.direction;
    chip.innerHTML = `<strong>${d.direction.toUpperCase()}</strong>: G=<span class="badge badge-${d.gyro.status}">${d.gyro.status}</span> A=<span class="badge badge-${d.accelerometer.status}">${d.accelerometer.status}</span>`;
    if (!existing) $("tiltSummaryGrid").appendChild(chip);
  };

  $("btnStartAngleTest").onclick = async () => {
    const res = await fetch("/api/live/angle-test/start", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        axis: $("angleAxis").value,
        target_deg: Number($("angleTarget").value),
        tolerance_deg: Number($("angleTolerance").value),
      }),
    });
    const d = await res.json();
    if (!res.ok) { alert(d.detail); return; }
    $("btnFinishAngleTest").disabled = false;
    $("angleHoldBar").style.width = "0%";
    speak(`Rotate ${d.axis} to ${d.target_deg} degrees and hold for 2 seconds`);
  };

  $("btnFinishAngleTest").onclick = async () => {
    const res = await fetch("/api/live/angle-test/finish", { method: "POST" });
    const d = await res.json();
    if (!res.ok) { alert(d.detail); return; }
    $("btnFinishAngleTest").disabled = true;
    setBadge($("angleGyroBadge"), d.gyro_outcome.status);
    $("angleGyroMsg").textContent = d.gyro_outcome.message;
    setBadge($("angleAccelBadge"), d.accel_outcome.status);
    $("angleAccelMsg").textContent = d.accel_outcome.message;
  };

  $("btnDownloadLivePdf").onclick = () => downloadPdf("/api/live/report/pdf");
  $("btnDownloadCsvPdf").onclick = () => downloadPdf("/api/csv/report/pdf");

  $("btnAnalyzeCsv").onclick = () => runCsvAnalysis(false);
  $("btnAnalyzeSample").onclick = () => runCsvAnalysis(true);

  $("btnToggleThresholds").onclick = async () => {
    const p = $("thresholdsEditorPanel");
    p.classList.toggle("hidden");
    if (!p.classList.contains("hidden")) {
      const res = await fetch("/api/config");
      const d = await res.json();
      $("thresholdsYamlText").value = d.yaml_text;
    }
  };

  $("btnSaveThresholds").onclick = async () => {
    const res = await fetch("/api/config", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ yaml_text: $("thresholdsYamlText").value }),
    });
    const d = await res.json();
    $("thresholdsSaveStatus").textContent = res.ok ? "Saved thresholds.yaml successfully." : (d.detail || "Save failed");
  };

  document.querySelectorAll(".tab-btn").forEach(btn => {
    btn.onclick = () => {
      document.querySelectorAll(".tab-btn").forEach(b => b.classList.remove("active"));
      document.querySelectorAll(".tab-pane").forEach(p => p.classList.remove("active"));
      btn.classList.add("active");
      const map = { spectrum: "tabSpectrum", time: "tabTime", spec: "tabSpec", ai: "tabAi" };
      $(map[btn.dataset.tab]).classList.add("active");
      redrawCsvCharts();
    };
  });

  document.querySelectorAll('input[name="specMode"]').forEach(r => r.onchange = redrawCsvCharts);
  $("chkLogScale").onchange = redrawCsvCharts;
  $("chkCsvShowRaw").onchange = redrawCsvCharts;
  $("csvSpecAxis").onchange = redrawCsvCharts;

  renderGuidedPrompt("front");
  loadSetup();
})();

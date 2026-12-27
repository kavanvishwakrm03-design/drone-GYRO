(() => {
  const TILT_INFO = {
    front: { label: "Tilt Front (Nose Down)", hint: "Pitch nose down smoothly ~25 deg.", arrow: "M27 8 L27 44 M15 32 L27 44 L39 32" },
    back:  { label: "Tilt Back (Nose Up)",   hint: "Pitch nose up smoothly ~25 deg.",   arrow: "M27 46 L27 10 M15 22 L27 10 L39 22" },
    left:  { label: "Tilt Left (Left Wing Down)", hint: "Roll left wing down ~25 deg.", arrow: "M46 27 L10 27 M22 15 L10 27 L22 39" },
    right: { label: "Tilt Right (Right Wing Down)", hint: "Roll right wing down ~25 deg.", arrow: "M8 27 L44 27 M32 15 L44 27 L32 39" },
    cw:    { label: "Yaw Clockwise",         hint: "Rotate clockwise from top ~30 deg.", arrow: "M16 18 A14 14 0 1 1 18 38 M35 14 L41 21 L32 22" },
    ccw:   { label: "Yaw Anticlockwise",     hint: "Rotate anticlockwise from top ~30 deg.", arrow: "M38 18 A14 14 0 1 0 36 38 M19 14 L13 21 L22 22" },
  };

  const HISTORY_KEY = "gyrocheck_history_v1";
  const SETUP_KEY = "gyrocheck_setup";
  const THRESHOLDS_KEY = "gyrocheck_thresholds_yaml";

  let setupMeta = null;
  let activeMode = "home"; // home | live | simulator | csv
  let activeEngine = "browser_sim"; // browser_sim | webserial | local_ws
  let isConnected = false;
  let isVercelOnline = false;
  let esp32WifiAllowed = true;
  let esp32WifiReason = "";

  let liveWs = null;
  let webSerialClient = null;
  let browserSim = null;
  let browserSimTimer = null;
  let watchdogTimer = null;
  let lastSampleWallMs = 0;
  let disconnectNotified = false;

  let selectedTiltDir = "front";
  let liveHistory = [];
  let guidedCaptureActive = false;
  let guidedCaptureSamples = [];
  let browserCalibration = { calibrated: false, gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
  let browserAngleTracker = null;
  let liveSessionSummary = null;

  let lastCsvReport = null;
  let lastCsvRequestState = null; // { useSample, sample_scenario, fs_hz, rpm, blade_count, drone_name }

  const drone3d = new window.Drone3DRenderer(document.getElementById("drone3dCanvas"));

  function $(id) { return document.getElementById(id); }

  function setBadge(el, status, customText) {
    el.className = "badge " + (status === "green" ? "badge-green" : status === "red" ? "badge-red" : "badge-grey");
    el.textContent = customText || status.toUpperCase();
  }

  function isLocalHost() {
    const h = window.location.hostname;
    return h === "localhost" || h === "127.0.0.1" || h === "[::1]";
  }

  function createEmptyLiveSummary(setup) {
    return {
      drone_name: setup?.drone_name || "MyQuad-01",
      firmware: activeMode === "simulator" ? "simulator" : (setup?.firmware || "betaflight"),
      board: setup?.board || "stm32",
      connection: activeMode === "simulator" ? "simulator" : (setup?.connection || "usb"),
      safety_mode: "READ-ONLY (Arming & Motor Control Disabled)",
      calibration_gyro: null,
      calibration_accel: null,
      guided_tilt_results: {},
      angle_test_results: [],
    };
  }

  // ---------------- BROWSER HISTORY (NO SERVER FILE STORAGE) ----------------
  function loadBrowserHistory() {
    try {
      return JSON.parse(localStorage.getItem(HISTORY_KEY) || "[]");
    } catch (_) {
      return [];
    }
  }

  function saveBrowserHistoryItem(item) {
    const items = loadBrowserHistory();
    items.unshift(item);
    localStorage.setItem(HISTORY_KEY, JSON.stringify(items.slice(0, 20)));
    renderBrowserHistory();
  }

  function renderBrowserHistory() {
    const container = $("historyList");
    const items = loadBrowserHistory();
    if (!items.length) {
      container.innerHTML = `<p class="muted">No diagnostics recorded yet in this browser. Run a CSV analysis or Live/Simulator test to save history locally.</p>`;
      return;
    }
    container.innerHTML = items.map((it, idx) => `
      <div class="history-row">
        <div class="history-meta">
          <strong>${it.drone_name}</strong> · <code>${it.kind.toUpperCase()}</code> · ${it.summary}
          <div class="muted">${it.timestamp} · ${it.detail}</div>
        </div>
        <div class="btn-row">
          ${it.kind === "live" && it.live_summary ? `<button class="btn btn-secondary btn-sm" data-history-pdf="${idx}">PDF</button>` : ""}
        </div>
      </div>
    `).join("");

    container.querySelectorAll("[data-history-pdf]").forEach((btn) => {
      btn.onclick = async () => {
        const entry = items[Number(btn.dataset.historyPdf)];
        if (!entry) return;
        await downloadLivePdfPayload(entry.live_summary, entry.samples || []);
      };
    });
  }

  function showView(name) {
    activeMode = name;
    document.querySelectorAll(".view").forEach(v => v.classList.remove("active"));
    if (name === "home") {
      $("viewHome").classList.add("active");
      renderBrowserHistory();
    } else if (name === "csv") {
      $("viewCsv").classList.add("active");
    } else {
      $("viewLive").classList.add("active");
      const isSim = name === "simulator";
      $("liveViewTitle").textContent = isSim ? "Virtual Simulator — Live 3D IMU Test" : "Live Hardware IMU Test";
      $("simControlsPanel").classList.toggle("hidden", !isSim);
      $("liveTransportWrap").classList.toggle("hidden", isSim);
      updateWebSerialNotice();
    }
  }

  function updateWebSerialNotice() {
    const notice = $("webSerialNotice");
    if (activeMode !== "live") {
      notice.classList.add("hidden");
      return;
    }
    const transport = $("liveTransportSelect").value;
    if (transport === "webserial" && !window.GyroWebSerial.WebSerialIMUClient.isSupported()) {
      notice.textContent = "Web Serial API is not supported in this browser. Open in desktop Chrome or Edge over HTTPS or localhost, or switch to Simulator.";
      notice.classList.remove("hidden");
    } else {
      notice.classList.add("hidden");
    }
  }

  // ---------------- SETUP & VALID COMBINATIONS ----------------
  async function loadSetup() {
    const res = await fetch("/api/setup");
    setupMeta = await res.json();
    isVercelOnline = Boolean(setupMeta.is_vercel) || !isLocalHost();
    esp32WifiAllowed = !isVercelOnline && Boolean(setupMeta.esp32_wifi_allowed);
    esp32WifiReason = setupMeta.esp32_wifi_disabled_reason || (
      "ESP32 Wi-Fi mode is disabled online (HTTPS/Vercel) because cloud deployments cannot reach local 192.168.x.x LAN devices. Use Custom ESP32 via USB (Web Serial) or run GyroCheck locally."
    );

    $("envBadge").textContent = isVercelOnline ? "Env: Vercel / Online (Web Serial)" : "Env: Local (Web Serial + Local USB/Wi-Fi)";

    // Configure transport options
    const trSel = $("liveTransportSelect");
    const optLocal = Array.from(trSel.options).find(o => o.value === "local_ws");
    if (optLocal) optLocal.disabled = isVercelOnline;
    if (isVercelOnline) trSel.value = "webserial";

    const localSaved = localStorage.getItem(SETUP_KEY);
    let setup = setupMeta.setup;
    if (localSaved) {
      try { setup = { ...setup, ...JSON.parse(localSaved) }; } catch (_) {}
    }
    if (!esp32WifiAllowed && setup.connection === "wifi") {
      setup.connection = "usb";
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
    optNone.textContent = isVercelOnline
      ? "Port selected in browser via Web Serial"
      : (ports.length ? "-- Select Local Port --" : "No local serial ports detected");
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
      const allowRule = rules.connections.includes(opt.value);
      const allowWifiHere = opt.value !== "wifi" || esp32WifiAllowed;
      opt.disabled = !(allowRule && allowWifiHere);
    }
    if (connSel.options[connSel.selectedIndex]?.disabled) {
      connSel.value = rules.connections.find(c => c !== "wifi" || esp32WifiAllowed) || "usb";
    }

    // Show clear explanation whenever Custom ESP32 is selected online
    const wifiWarn = $("wifiDisabledOnlineBanner");
    if (fw === "custom_esp32" && !esp32WifiAllowed) {
      wifiWarn.textContent = esp32WifiReason;
      wifiWarn.classList.remove("hidden");
    } else {
      wifiWarn.classList.add("hidden");
    }

    const isWifi = connSel.value === "wifi";
    $("setupUsbBlock").classList.toggle("hidden", isWifi);
    $("setupWifiBlock").classList.toggle("hidden", !isWifi);
    $("setupServerPortWrap").classList.toggle("hidden", isVercelOnline);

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
    $("setupConnection").value = (!esp32WifiAllowed && setup.connection === "wifi") ? "usb" : (setup.connection === "simulator" ? "usb" : (setup.connection || "usb"));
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
    const ep = setup.connection === "wifi"
      ? `${setup.wifi_host}:${setup.wifi_port}`
      : (isVercelOnline ? "Browser Web Serial" : (setup.port || "Web Serial / Local USB"));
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
    localStorage.setItem(SETUP_KEY, JSON.stringify(data.setup));
    updateSetupSummary(data.setup);
    $("setupModal").classList.add("hidden");
    return true;
  }

  // ---------------- LIVE TELEMETRY INGESTION (UNIFIED UI UPDATER) ----------------
  function handleIncomingSample(s) {
    lastSampleWallMs = performance.now();
    if (disconnectNotified) {
      disconnectNotified = false;
      $("disconnectBanner").classList.add("hidden");
    }
    setBadge($("wsLiveIndicator"), "green", "Streaming");

    drone3d.setAttitude(s.roll_deg, s.pitch_deg, s.yaw_deg);
    $("valRoll").textContent = `${s.roll_deg.toFixed(1)}°`;
    $("valPitch").textContent = `${s.pitch_deg.toFixed(1)}°`;
    $("valYaw").textContent = `${s.yaw_deg.toFixed(1)}°`;
    $("valGyro").textContent = `${s.gx.toFixed(1)}, ${s.gy.toFixed(1)}, ${s.gz.toFixed(1)}`;
    $("valAccel").textContent = `${s.ax.toFixed(2)}, ${s.ay.toFixed(2)}, ${s.az.toFixed(2)}`;

    liveHistory.push(s);
    if (liveHistory.length > 400) liveHistory.shift();
    window.GyroCharts.drawLiveSparkline($("liveSparkCanvas"), liveHistory.slice(-180));

    if (guidedCaptureActive) {
      guidedCaptureSamples.push(s);
    }

    if (browserAngleTracker && (activeEngine === "browser_sim" || activeEngine === "webserial")) {
      const at = browserAngleTracker.update(s);
      updateAngleHoldUI(at);
    }
  }

  function updateAngleHoldUI(at) {
    const pct = Math.min(100, (at.gyro_hold_s / at.hold_seconds) * 100);
    $("angleHoldBar").style.width = `${pct}%`;
    $("angleMeasuredLive").textContent = `Gyro: ${at.gyro_measured_deg}° | Accel: ${at.accel_measured_deg}°`;
    $("angleHoldStatus").textContent = at.gyro_passed
      ? "HOLD TARGET REACHED! Press Finish / Check to save."
      : `Hold ${at.axis} at ${at.target_deg}° ± ${at.tolerance_deg}° (${at.gyro_hold_s.toFixed(1)}/${at.hold_seconds.toFixed(1)}s)`;
    setBadge($("angleGyroBadge"), at.gyro_outcome.status);
    $("angleGyroMsg").textContent = at.gyro_outcome.message;
    setBadge($("angleAccelBadge"), at.accel_outcome.status);
    $("angleAccelMsg").textContent = at.accel_outcome.message;
  }

  function triggerDisconnectAlert(msg) {
    disconnectNotified = true;
    $("disconnectText").textContent = msg;
    $("disconnectBanner").classList.remove("hidden");
    setBadge($("wsLiveIndicator"), "red", "Disconnected");
  }

  function startWatchdog() {
    stopWatchdog();
    lastSampleWallMs = performance.now();
    disconnectNotified = false;
    watchdogTimer = setInterval(() => {
      if (!isConnected) return;
      const elapsedS = (performance.now() - lastSampleWallMs) / 1000.0;
      if (elapsedS >= 1.5 && !disconnectNotified) {
        triggerDisconnectAlert(`DISCONNECT WARNING: No telemetry packets received for ${elapsedS.toFixed(1)}s!`);
      }
    }, 250);
  }

  function stopWatchdog() {
    if (watchdogTimer) { clearInterval(watchdogTimer); watchdogTimer = null; }
  }

  function startLocalBackendWebSocket() {
    if (liveWs) { try { liveWs.close(); } catch (_) {} }
    const proto = location.protocol === "https:" ? "wss" : "ws";
    liveWs = new WebSocket(`${proto}://${location.host}/ws/live`);
    liveWs.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.type === "telemetry") {
        handleIncomingSample(msg.sample);
        if (msg.angle_test) updateAngleHoldUI(msg.angle_test);
      } else if (msg.type === "disconnect_warning") {
        triggerDisconnectAlert(msg.message);
      }
    };
    liveWs.onclose = () => {
      if (isConnected && activeEngine === "local_ws") {
        triggerDisconnectAlert("DISCONNECT WARNING: WebSocket connection to local backend lost.");
      }
    };
  }

  async function connectLive() {
    $("mismatchBanner").classList.add("hidden");
    $("disconnectBanner").classList.add("hidden");
    const setup = gatherSetupFromModal();
    liveHistory = [];
    guidedCaptureSamples = [];
    guidedCaptureActive = false;
    browserAngleTracker = null;
    browserCalibration = { calibrated: false, gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
    liveSessionSummary = createEmptyLiveSummary(setup);

    if (activeMode === "simulator") {
      activeEngine = "browser_sim";
      browserSim = new window.GyroLiveEngine.BrowserSimulator(setup.firmware, setup.simulated_firmware_override, 50.0);
      const probe = browserSim.connect();
      if (!probe.connected || probe.blocked) {
        isConnected = false;
        $("mismatchText").textContent = probe.details;
        $("mismatchBanner").classList.remove("hidden");
        $("liveConnectionStatus").textContent = `Blocked: ${probe.details}`;
        setBadge($("wsLiveIndicator"), "red", "Blocked");
        return;
      }
      isConnected = true;
      $("liveConnectionStatus").textContent = probe.details;
      $("btnLiveConnect").classList.add("hidden");
      $("btnLiveDisconnect").classList.remove("hidden");
      startWatchdog();
      browserSimTimer = setInterval(() => {
        const s = browserSim?.readSample();
        if (s) handleIncomingSample(s);
      }, 20);
      return;
    }

    // Live Hardware Mode: choose Browser Web Serial vs Local Backend
    const transport = $("liveTransportSelect").value;
    if (transport === "webserial" && setup.connection !== "wifi") {
      activeEngine = "webserial";
      webSerialClient = new window.GyroWebSerial.WebSerialIMUClient({
        firmware: setup.firmware,
        baudRate: setup.baudrate || 115200,
        onSample: handleIncomingSample,
        onDisconnect: triggerDisconnectAlert,
      });
      const probe = await webSerialClient.connect();
      if (!probe.connected || probe.blocked) {
        isConnected = false;
        $("mismatchText").textContent = probe.details;
        $("mismatchBanner").classList.remove("hidden");
        $("liveConnectionStatus").textContent = `Blocked: ${probe.details}`;
        setBadge($("wsLiveIndicator"), "red", "Blocked");
        return;
      }
      isConnected = true;
      $("liveConnectionStatus").textContent = probe.details;
      $("btnLiveConnect").classList.add("hidden");
      $("btnLiveDisconnect").classList.remove("hidden");
      startWatchdog();
      return;
    }

    // Local Backend Serial / ESP32 Wi-Fi fallback (when running locally)
    activeEngine = "local_ws";
    const res = await fetch("/api/live/connect", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode: "live", setup }),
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
    $("liveConnectionStatus").textContent = data.probe.details;
    $("btnLiveConnect").classList.add("hidden");
    $("btnLiveDisconnect").classList.remove("hidden");
    startLocalBackendWebSocket();
  }

  async function disconnectLive() {
    stopWatchdog();
    if (browserSimTimer) { clearInterval(browserSimTimer); browserSimTimer = null; }
    if (browserSim) { browserSim.disconnect(); browserSim = null; }
    if (webSerialClient) { await webSerialClient.disconnect(); webSerialClient = null; }
    if (liveWs) { try { liveWs.close(); } catch (_) {} liveWs = null; }
    if (activeEngine === "local_ws") {
      try { await fetch("/api/live/disconnect", { method: "POST" }); } catch (_) {}
    }

    if (isConnected && liveSessionSummary) {
      saveBrowserHistoryItem({
        kind: "live",
        timestamp: new Date().toLocaleString(),
        drone_name: liveSessionSummary.drone_name,
        summary: `${activeMode === "simulator" ? "Simulator" : "Live Test"} (${liveSessionSummary.firmware})`,
        detail: `Cal=${liveSessionSummary.calibration_gyro?.status || "none"} · Tilts=${Object.keys(liveSessionSummary.guided_tilt_results).length}`,
        live_summary: liveSessionSummary,
        samples: liveHistory.slice(-250),
      });
    }

    isConnected = false;
    $("btnLiveConnect").classList.remove("hidden");
    $("btnLiveDisconnect").classList.add("hidden");
    $("liveConnectionStatus").textContent = "Disconnected";
    setBadge($("wsLiveIndicator"), "grey", "Idle");
  }

  function pushSimControl() {
    if (activeMode !== "simulator" || !isConnected || !browserSim) return;
    browserSim.setMotion($("simMotionSelect").value, {
      roll: Number($("simPoseRoll").value) || 0,
      pitch: Number($("simPosePitch").value) || 0,
      yaw: Number($("simPoseYaw").value) || 0,
    });
    const fMode = $("simFaultSelect").value;
    browserSim.setFault(fMode);
    if (fMode !== "disconnect") {
      lastSampleWallMs = performance.now();
      disconnectNotified = false;
      $("disconnectBanner").classList.add("hidden");
    }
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

  // ---------------- CSV ANALYSIS (FASTAPI STATELESS) ----------------
  function getActiveThresholdsYaml() {
    return localStorage.getItem(THRESHOLDS_KEY) || "";
  }

  async function runCsvAnalysis(useSample) {
    const fd = new FormData();
    const droneName = $("setupDroneName").value.trim() || "MyQuad-01";
    fd.append("drone_name", droneName);
    const rpm = Number($("csvRpm").value);
    const blades = Number($("csvBlades").value);
    if (rpm > 0) fd.append("rpm", String(rpm));
    if (blades > 0) fd.append("blade_count", String(blades));
    const customYaml = getActiveThresholdsYaml();
    if (customYaml) fd.append("thresholds_yaml", customYaml);

    if (useSample) {
      const scen = $("csvSampleSelect").value;
      const fsHz = $("csvSampleFs").value;
      fd.append("sample_scenario", scen);
      fd.append("fs_hz", fsHz);
      lastCsvRequestState = { useSample: true, sample_scenario: scen, fs_hz: fsHz, rpm, blade_count: blades, drone_name: droneName };
    } else {
      const f = $("csvFileInput").files[0];
      if (!f) { alert("Please select a CSV file or click 'Run Sample'."); return; }
      fd.append("file", f);
      lastCsvRequestState = { useSample: false, file: f, rpm, blade_count: blades, drone_name: droneName };
    }

    const res = await fetch("/api/csv/analyze", { method: "POST", body: fd });
    const data = await res.json();
    if (!res.ok) { alert(data.detail || "CSV analysis failed."); return; }

    lastCsvReport = data;
    renderCsvReport(data);

    saveBrowserHistoryItem({
      kind: "csv",
      timestamp: new Date().toLocaleString(),
      drone_name: droneName,
      summary: `${data.verdict} (${data.confidence_pct}%)`,
      detail: `${data.dataset_label} · ${data.likely_causes?.[0]?.cause || ""}`,
    });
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

  function triggerBlobDownload(blob, filename) {
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  }

  async function downloadCsvPdfStateless() {
    if (!lastCsvRequestState) { alert("Run a CSV analysis first."); return; }
    const fd = new FormData();
    const droneName = $("setupDroneName").value.trim() || lastCsvRequestState.drone_name || "MyQuad-01";
    fd.append("drone_name", droneName);
    if (lastCsvRequestState.rpm > 0) fd.append("rpm", String(lastCsvRequestState.rpm));
    if (lastCsvRequestState.blade_count > 0) fd.append("blade_count", String(lastCsvRequestState.blade_count));
    const customYaml = getActiveThresholdsYaml();
    if (customYaml) fd.append("thresholds_yaml", customYaml);

    if (lastCsvRequestState.useSample) {
      fd.append("sample_scenario", lastCsvRequestState.sample_scenario);
      fd.append("fs_hz", lastCsvRequestState.fs_hz);
    } else if (lastCsvRequestState.file) {
      fd.append("file", lastCsvRequestState.file);
    }

    const res = await fetch("/api/csv/report/pdf", { method: "POST", body: fd });
    if (!res.ok) {
      const err = await res.json();
      alert(err.detail || "Could not generate CSV PDF.");
      return;
    }
    const blob = await res.blob();
    const disp = res.headers.get("Content-Disposition") || "";
    const match = /filename="([^"]+)"/.exec(disp);
    triggerBlobDownload(blob, match ? match[1] : "GyroCheck_CSV_Report.pdf");
  }

  async function downloadLivePdfPayload(summaryObj, sampleList) {
    const summary = summaryObj || liveSessionSummary || createEmptyLiveSummary(gatherSetupFromModal());
    const droneName = summary.drone_name || $("setupDroneName").value.trim() || "MyQuad-01";
    const res = await fetch("/api/live/report/pdf", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        drone_name: droneName,
        live_summary: summary,
        samples: (sampleList || liveHistory).slice(-350),
      }),
    });
    if (!res.ok) {
      const err = await res.json();
      alert(err.detail || "Could not generate Live PDF.");
      return;
    }
    const blob = await res.blob();
    const disp = res.headers.get("Content-Disposition") || "";
    const match = /filename="([^"]+)"/.exec(disp);
    triggerBlobDownload(blob, match ? match[1] : "GyroCheck_Live_Report.pdf");
  }

  // ---------------- EVENT WIRING ----------------
  $("btnNavHome").onclick = () => showView("home");
  $("cardLiveTest").onclick = () => showView("live");
  $("cardUploadCsv").onclick = () => showView("csv");
  $("cardSimulator").onclick = () => showView("simulator");
  $("liveTransportSelect").onchange = updateWebSerialNotice;
  $("btnClearHistory").onclick = () => {
    localStorage.removeItem(HISTORY_KEY);
    renderBrowserHistory();
  };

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
    const applyPose = () => {
      $("simMotionSelect").value = "manual_pose";
      pushSimControl();
    };
    $(id).onchange = applyPose;
    $(id).oninput = applyPose;
  });

  $("btnCalibrate").onclick = async () => {
    if (!isConnected) { alert("Connect to Simulator or Drone IMU first."); return; }
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/calibrate", { method: "POST" });
      const d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
      setBadge($("calGyroBadge"), d.gyro.status); $("calGyroMsg").textContent = d.gyro.message;
      setBadge($("calAccelBadge"), d.accelerometer.status); $("calAccelMsg").textContent = d.accelerometer.message;
      return;
    }

    const recent = liveHistory.slice(-45);
    const cal = window.GyroLiveEngine.evaluateCalibration(recent);
    browserCalibration = cal;
    liveSessionSummary.calibration_gyro = cal.gyro;
    liveSessionSummary.calibration_accel = cal.accelerometer;
    setBadge($("calGyroBadge"), cal.gyro.status);
    $("calGyroMsg").textContent = cal.gyro.message;
    setBadge($("calAccelBadge"), cal.accelerometer.status);
    $("calAccelMsg").textContent = cal.accelerometer.message;
  };

  document.querySelectorAll(".dir-btn").forEach(btn => {
    btn.onclick = () => renderGuidedPrompt(btn.dataset.dir);
  });

  $("btnStartTiltStep").onclick = async () => {
    if (!isConnected) { alert("Connect to Simulator or Drone IMU first."); return; }
    if (activeEngine === "local_ws") {
      const res = await fetch(`/api/live/guided-tilt/start?direction=${selectedTiltDir}`, { method: "POST" });
      if (!res.ok) { alert((await res.json()).detail); return; }
    } else {
      guidedCaptureSamples = [];
      guidedCaptureActive = true;
      if (activeEngine === "browser_sim" && browserSim) {
        browserSim.setMotion(`guided_${selectedTiltDir}`);
      }
    }
    $("btnEvalTiltStep").disabled = false;
    speak(TILT_INFO[selectedTiltDir].label);
  };

  $("btnEvalTiltStep").onclick = async () => {
    let d;
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/guided-tilt/evaluate", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ direction: selectedTiltDir }),
      });
      d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
    } else {
      guidedCaptureActive = false;
      const samples = guidedCaptureSamples.length >= 12 ? guidedCaptureSamples : liveHistory.slice(-60);
      d = window.GyroLiveEngine.evaluateGuidedTilt(selectedTiltDir, samples, browserCalibration);
      liveSessionSummary.guided_tilt_results[selectedTiltDir] = d;
      if (activeEngine === "browser_sim" && browserSim) browserSim.setMotion("still");
    }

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
    if (!isConnected) { alert("Connect to Simulator or Drone IMU first."); return; }
    const axis = $("angleAxis").value;
    const target = Number($("angleTarget").value);
    const tol = Number($("angleTolerance").value);

    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/angle-test/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ axis, target_deg: target, tolerance_deg: tol }),
      });
      const d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
    } else {
      const startSample = liveHistory[liveHistory.length - 1];
      if (!startSample) { alert("Waiting for telemetry samples..."); return; }
      browserAngleTracker = new window.GyroLiveEngine.AngleHoldTracker(
        axis, target, tol, 2.0, browserCalibration, startSample
      );
    }

    $("btnFinishAngleTest").disabled = false;
    $("angleHoldBar").style.width = "0%";
    speak(`Rotate ${axis} to ${target} degrees and hold for 2 seconds`);
  };

  $("btnFinishAngleTest").onclick = async () => {
    let d;
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/angle-test/finish", { method: "POST" });
      d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
    } else if (browserAngleTracker) {
      const lastSnap = browserAngleTracker.update(browserAngleTracker.samples[browserAngleTracker.samples.length - 1]);
      const out = browserAngleTracker.evaluateOutcomes(false, lastSnap.accel_measured_deg);
      d = {
        axis: browserAngleTracker.axis,
        target_deg: browserAngleTracker.targetDeg,
        tolerance_deg: browserAngleTracker.toleranceDeg,
        gyro_measured_deg: Number(browserAngleTracker.gyroRelDeg.toFixed(2)),
        accel_measured_deg: lastSnap.accel_measured_deg,
        gyro_outcome: out.gyro,
        accel_outcome: out.accelerometer,
      };
      liveSessionSummary.angle_test_results.push(d);
      browserAngleTracker = null;
    } else {
      return;
    }
    $("btnFinishAngleTest").disabled = true;
    setBadge($("angleGyroBadge"), d.gyro_outcome.status);
    $("angleGyroMsg").textContent = d.gyro_outcome.message;
    setBadge($("angleAccelBadge"), d.accel_outcome.status);
    $("angleAccelMsg").textContent = d.accel_outcome.message;
  };

  $("btnDownloadLivePdf").onclick = () => downloadLivePdfPayload(liveSessionSummary, liveHistory);
  $("btnDownloadCsvPdf").onclick = downloadCsvPdfStateless;

  $("btnAnalyzeCsv").onclick = () => runCsvAnalysis(false);
  $("btnAnalyzeSample").onclick = () => runCsvAnalysis(true);

  $("btnToggleThresholds").onclick = async () => {
    const p = $("thresholdsEditorPanel");
    p.classList.toggle("hidden");
    if (!p.classList.contains("hidden")) {
      const stored = localStorage.getItem(THRESHOLDS_KEY);
      if (stored) {
        $("thresholdsYamlText").value = stored;
      } else {
        const res = await fetch("/api/config");
        const d = await res.json();
        $("thresholdsYamlText").value = d.yaml_text;
      }
    }
  };

  $("btnSaveThresholds").onclick = async () => {
    const yamlText = $("thresholdsYamlText").value;
    const res = await fetch("/api/config", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ yaml_text: yamlText }),
    });
    const d = await res.json();
    if (res.ok) {
      localStorage.setItem(THRESHOLDS_KEY, yamlText);
      $("thresholdsSaveStatus").textContent = d.persisted === "browser_only"
        ? "Thresholds validated and saved in browser storage (read-only serverless environment)."
        : "Thresholds saved to browser storage and config/thresholds.yaml.";
    } else {
      $("thresholdsSaveStatus").textContent = d.detail || "Save failed";
    }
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
  renderBrowserHistory();
  loadSetup();
})();
